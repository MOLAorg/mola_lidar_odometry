/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/
/**
 * @file   RayCorrection.cpp
 * @brief  Correction of the points of a LiDAR along and across their rays
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/RayCorrection.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
#include <vector>

namespace mola
{
bool RayCorrection::empty() const
{
  return elevation == 0 && std::all_of(
                             range_offsets.begin(), range_offsets.end(),
                             [](const RangeOffset & r) { return r.offset == 0; });
}

double RayCorrection::rangeOffsetAt(const double range) const
{
  if (range_offsets.empty()) {
    return 0;
  }
  const auto next = std::upper_bound(
    range_offsets.begin(), range_offsets.end(), range,
    [](const double r, const RangeOffset & o) { return r < o.range; });
  if (next == range_offsets.begin()) {
    return next->offset;
  }
  const auto prev = next - 1;
  if (next == range_offsets.end()) {
    return prev->offset;
  }
  const double t = (range - prev->range) / (next->range - prev->range);
  return prev->offset + t * (next->offset - prev->offset);
}

void RayCorrection::setRangeOffsets(const std::string & text)
{
  std::vector<RangeOffset> table;
  std::istringstream items(text);
  std::string item;
  while (std::getline(items, item, ',')) {
    std::istringstream is(item);
    RangeOffset r;
    char colon = 0;
    std::string rest;
    is >> r.range >> colon >> r.offset;
    ASSERTMSG_(
      !is.fail() && colon == ':' && !(is >> rest),
      mrpt::format("'%s' is not a 'range:offset' pair", item.c_str()));
    ASSERTMSG_(
      table.empty() || r.range > table.back().range,
      mrpt::format("The ranges of '%s' must increase", text.c_str()));
    table.push_back(r);
  }
  range_offsets = std::move(table);
}

std::string RayCorrection::rangeOffsetsAsString() const
{
  std::string s;
  for (const auto & r : range_offsets) {
    s += mrpt::format("%s%.2f:%.4f", s.empty() ? "" : ",", r.range, r.offset);
  }
  return s;
}

std::optional<bool> hasFixedElevations(
  const mrpt::maps::CPointsMap & rawPoints, const mrpt::poses::CPose3D & sensorPose)
{
  // How many pairs of points share a fine bin of elevation, among those that share a
  // coarse one. With rings, many more than by chance, even if there are 128 of them:
  constexpr double FINE = 0.02;  // [deg]
  constexpr std::size_t FINE_IN_COARSE = 50;
  constexpr double MAX_ELEVATION = 90.0;  // [deg]
  constexpr double MIN_RANGE = 5.0;       // [m] The beams do not start at the origin
  constexpr double MIN_POINTS = 2000;
  constexpr double MIN_RATIO = 2.0;

  std::vector<double> bins(static_cast<std::size_t>(2 * MAX_ELEVATION / FINE) + 1, 0.0);
  double n = 0;
  for (std::size_t i = 0; i < rawPoints.size(); i++) {
    mrpt::math::TPoint3Df p;
    rawPoints.getPointFast(i, p.x, p.y, p.z);
    const auto q = sensorPose.inverseComposePoint(mrpt::math::TPoint3D(p));
    if (!(q.norm() > MIN_RANGE) || !std::isfinite(q.norm())) {
      continue;
    }
    const double elevation = mrpt::RAD2DEG(std::atan2(q.z, std::hypot(q.x, q.y)));
    bins[static_cast<std::size_t>((elevation + MAX_ELEVATION) / FINE)]++;
    n++;
  }
  if (n < MIN_POINTS) {
    return {};
  }
  double fine = 0;
  double coarse = 0;
  for (std::size_t i = 0; i < bins.size(); i += FINE_IN_COARSE) {
    double inCoarse = 0;
    for (std::size_t j = i; j < std::min(i + FINE_IN_COARSE, bins.size()); j++) {
      fine += bins[j] * (bins[j] - 1);
      inCoarse += bins[j];
    }
    coarse += inCoarse * (inCoarse - 1);
  }
  return fine * static_cast<double>(FINE_IN_COARSE) > MIN_RATIO * coarse;
}

mrpt::math::TPoint3D undoRayCorrection(
  const mrpt::math::TPoint3D & corrected, const RayCorrection & correction)
{
  const double horizontal = std::hypot(corrected.x, corrected.y);
  const double range = std::hypot(horizontal, corrected.z);
  if (correction.empty() || horizontal == 0) {
    return corrected;
  }
  // The offset is that of the measured range:
  double measured = range;
  constexpr int ITERATIONS = 3;
  for (int i = 0; i < ITERATIONS; i++) {
    measured = range + correction.rangeOffsetAt(measured);
  }
  const double elevation = std::atan2(corrected.z, horizontal) - correction.elevation;
  const double k = measured * std::cos(elevation) / horizontal;
  return {k * corrected.x, k * corrected.y, measured * std::sin(elevation)};
}

void applyRayCorrection(
  mrpt::maps::CPointsMap & points, const mrpt::poses::CPose3D & sensorPose,
  const RayCorrection & correction)
{
  if (correction.empty()) {
    return;
  }
  const std::size_t n = points.size();
  const double c = std::cos(correction.elevation);
  const double s = std::sin(correction.elevation);

  // View vectors (unit, from each point to the sensor), if any, follow the points:
  auto * vx = points.getPointsBufferRef_float_field("view_x");
  auto * vy = points.getPointsBufferRef_float_field("view_y");
  auto * vz = points.getPointsBufferRef_float_field("view_z");
  const bool hasView = vx && vy && vz && vx->size() == n && vy->size() == n && vz->size() == n;

  for (std::size_t i = 0; i < n; i++) {
    mrpt::math::TPoint3Df p;
    points.getPointFast(i, p.x, p.y, p.z);
    if (p.x == 0 && p.y == 0 && p.z == 0) {
      continue;
    }
    auto q = sensorPose.inverseComposePoint(mrpt::math::TPoint3D(p));
    const double horizontal = std::hypot(q.x, q.y);
    const double range = std::hypot(horizontal, q.z);
    if (horizontal == 0) {
      continue;  // no azimuth
    }
    const double along = (range - correction.rangeOffsetAt(range)) / range;
    const double across = (horizontal * c - q.z * s) / horizontal;
    q.z = along * (horizontal * s + q.z * c);
    q.x *= along * across;
    q.y *= along * across;
    const auto corrected = sensorPose.composePoint(q);
    points.setPointFast(
      i, static_cast<float>(corrected.x), static_cast<float>(corrected.y),
      static_cast<float>(corrected.z));
    if (hasView) {
      const auto v = (sensorPose.translation() - corrected).unitarize();
      (*vx)[i] = static_cast<float>(v.x);
      (*vy)[i] = static_cast<float>(v.y);
      (*vz)[i] = static_cast<float>(v.z);
    }
  }
  points.mark_as_modified();
}

}  // namespace mola
