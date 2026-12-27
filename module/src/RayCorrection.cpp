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

double RayCorrection::measuredRange(const double corrected) const
{
  if (range_offsets.empty()) {
    return corrected;
  }
  const auto correctedOf = [](const RangeOffset & o) { return o.range - o.offset; };
  const auto next = std::upper_bound(
    range_offsets.begin(), range_offsets.end(), corrected,
    [&](const double r, const RangeOffset & o) { return r < correctedOf(o); });
  if (next == range_offsets.begin()) {
    return corrected + next->offset;
  }
  const auto prev = next - 1;
  if (next == range_offsets.end()) {
    return corrected + prev->offset;
  }
  const double t = (corrected - correctedOf(*prev)) / (correctedOf(*next) - correctedOf(*prev));
  return prev->range + t * (next->range - prev->range);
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
    // The corrected ranges must increase too, also with a table that is enlarged later:
    constexpr double MAX_SLOPE = 0.5;
    ASSERTMSG_(
      table.empty() || r.offset - table.back().offset < MAX_SLOPE * (r.range - table.back().range),
      mrpt::format("The offsets of '%s' grow too fast with the range", text.c_str()));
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
  const double measured = correction.measuredRange(range);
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
  const bool hasTable = !correction.range_offsets.empty();

  auto & xs = *points.getPointsBufferRef_float_field("x");
  auto & ys = *points.getPointsBufferRef_float_field("y");
  auto & zs = *points.getPointsBufferRef_float_field("z");

  // View vectors (unit, from each point to the sensor), if any, follow the points:
  auto * vx = points.getPointsBufferRef_float_field("view_x");
  auto * vy = points.getPointsBufferRef_float_field("view_y");
  auto * vz = points.getPointsBufferRef_float_field("view_z");
  const bool hasView = vx && vy && vz && vx->size() == n && vy->size() == n && vz->size() == n;

  // The pose, out of the loop: this runs over all the points of a raw scan.
  const auto & R = sensorPose.getRotationMatrix();
  const double r00 = R(0, 0);
  const double r01 = R(0, 1);
  const double r02 = R(0, 2);
  const double r10 = R(1, 0);
  const double r11 = R(1, 1);
  const double r12 = R(1, 2);
  const double r20 = R(2, 0);
  const double r21 = R(2, 1);
  const double r22 = R(2, 2);
  const double tx = sensorPose.x();
  const double ty = sensorPose.y();
  const double tz = sensorPose.z();

  for (std::size_t i = 0; i < n; i++) {
    if (xs[i] == 0 && ys[i] == 0 && zs[i] == 0) {
      continue;
    }
    // In the sensor frame:
    const double dx = xs[i] - tx;
    const double dy = ys[i] - ty;
    const double dz = zs[i] - tz;
    const double qx = r00 * dx + r10 * dy + r20 * dz;
    const double qy = r01 * dx + r11 * dy + r21 * dz;
    const double qz = r02 * dx + r12 * dy + r22 * dz;

    const double horizontal2 = qx * qx + qy * qy;
    if (horizontal2 == 0) {
      continue;  // no azimuth
    }
    const double horizontal = std::sqrt(horizontal2);
    double along = 1.0;
    if (hasTable) {
      const double range = std::sqrt(horizontal2 + qz * qz);
      along = (range - correction.rangeOffsetAt(range)) / range;
    }
    const double across = (horizontal * c - qz * s) / horizontal;
    const double cx = along * across * qx;
    const double cy = along * across * qy;
    const double cz = along * (horizontal * s + qz * c);

    const mrpt::math::TPoint3D corrected(
      r00 * cx + r01 * cy + r02 * cz + tx, r10 * cx + r11 * cy + r12 * cz + ty,
      r20 * cx + r21 * cy + r22 * cz + tz);
    xs[i] = static_cast<float>(corrected.x);
    ys[i] = static_cast<float>(corrected.y);
    zs[i] = static_cast<float>(corrected.z);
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
