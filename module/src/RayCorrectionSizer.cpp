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
 * @file   RayCorrectionSizer.cpp
 * @brief  Decides how much of a ray correction to apply, from the bend of the path
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/RayCorrectionSizer.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/format.h>

#include <algorithm>
#include <cmath>

namespace
{
constexpr double MIN_OFFSET = 0.010;  // Mean one of a table, less is none [m]

double meanOffset(const mola::RayCorrection & c)
{
  // At the ranges of the first meters:
  constexpr double NEAR = 2.5;
  constexpr double FAR = 5.5;
  constexpr int SAMPLES = 4;
  double sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += c.rangeOffsetAt(NEAR + (FAR - NEAR) * i / (SAMPLES - 1));
  }
  return sum / SAMPLES;
}

mola::BendMeter::Reading fuse(
  const mola::BendMeter::Reading & a, const mola::BendMeter::Reading & b)
{
  const double wa = 1.0 / mrpt::square(a.sigma);
  const double wb = 1.0 / mrpt::square(b.sigma);
  return {(wa * a.value + wb * b.value) / (wa + wb), std::sqrt(1.0 / (wa + wb))};
}

void approach(double & applied, const double target, const double maxStep)
{
  applied += std::clamp(target - applied, -maxStep, maxStep);
}
}  // namespace

namespace mola
{
void RayCorrectionSizer::update(
  const BendMeter & meter, const RayCorrection & learned, const bool confirmed, const double axis)
{
  const double advance = meter.path() - path_;
  path_ = meter.path();
  bend_ = meter.bend();

  if (usesTable(learned)) {
    const double offset = meanOffset(learned);
    auto needed = meter.neededOffset();
    needed.value /= offset;
    needed.sigma /= std::abs(offset);
    size_ = fuse({1.0, params_.size_sigma}, needed);
    const double maxSize = confirmed ? params_.max_size : 1.0;
    approach(applied_size_, std::clamp(size_.value, 0.0, maxSize), params_.size_speed * advance);
    return;
  }

  elevation_ = fuse({0.0, params_.elevation_sigma}, meter.neededElevation());
  if (axis < 0) {
    elevation_.value = -elevation_.value;
  }
  const bool isClear = path_ > params_.min_path && bend_.sigma < params_.max_bend_sigma &&
                       std::abs(axis) > params_.min_axis;
  if (!decides_elevation_) {
    applied_elevation_ = mrpt::RAD2DEG(learned.elevation);
    decides_elevation_ = isClear;
  }
  if (elevation_taken_ && elevation_.value * applied_elevation_ < 0) {
    // It was a false start, and the opposite one is another elevation:
    elevation_taken_ = false;
    elevation_rejected_ = true;
  }
  if (isClear && !elevation_taken_ && !elevation_rejected_ && path_ < params_.last_start) {
    elevation_taken_ =
      learned.elevation != 0 || std::abs(bend_.value) > params_.min_sigmas * bend_.sigma;
  }
  if (decides_elevation_) {
    approach(
      applied_elevation_,
      elevation_taken_ ? std::clamp(elevation_.value, -params_.max_elevation, params_.max_elevation)
                       : 0.0,
      params_.elevation_speed * advance);
  }
}

bool RayCorrectionSizer::usesTable(const RayCorrection & learned) const
{
  return !elevation_taken_ && std::abs(meanOffset(learned)) > MIN_OFFSET;
}

RayCorrection RayCorrectionSizer::apply(const RayCorrection & learned) const
{
  RayCorrection c = learned;
  if (elevation_taken_) {
    c.range_offsets.clear();
  }
  for (auto & r : c.range_offsets) {
    r.offset *= applied_size_;
  }
  if (decides_elevation_ && !usesTable(learned)) {
    c.elevation = mrpt::DEG2RAD(applied_elevation_);
  }
  return c;
}

BendMeter::Correction RayCorrectionSizer::asBendCorrection(
  const RayCorrection & used, const double axis)
{
  return {axis * mrpt::RAD2DEG(used.elevation), meanOffset(used)};
}

std::string RayCorrectionSizer::asString(const RayCorrection & learned) const
{
  return mrpt::format(
    "path_m=%.0f bend_deg_per_100m=%+.2f+-%.2f size=%.2f+-%.2f applied_size=%.2f "
    "elevation_deg=%+.3f+-%.3f applied_elevation_deg=%+.3f",
    path_, bend_.value, bend_.sigma, size_.value, size_.sigma,
    usesTable(learned) ? applied_size_ : 0.0, elevation_.value, elevation_.sigma,
    mrpt::RAD2DEG(apply(learned).elevation));
}

}  // namespace mola
