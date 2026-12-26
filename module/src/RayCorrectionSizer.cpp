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
 * @brief  Adjusts the size of a ray correction so that the path does not bend
 *         against gravity
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/RayCorrectionSizer.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/format.h>

#include <algorithm>
#include <cmath>

namespace
{
/// Of the bend of one stretch, before there are enough of them [deg per 100 m]
constexpr double PRIOR_BEND_SIGMA = 0.45;
constexpr double PRIOR_SAMPLES = 3.0;
}  // namespace

namespace mola
{
void RayCorrectionSizer::Filter::update(
  const double measured, const double measuredSigma, const double minSigma)
{
  const double var = mrpt::square(sigma);
  const double gain = var / (var + mrpt::square(measuredSigma));
  value += gain * (measured - value);
  sigma = std::max(minSigma, std::sqrt((1.0 - gain) * var));
}

void RayCorrectionSizer::Filter::moveApplied(
  const double lowest, const double highest, const double maxStep)
{
  const double target = std::clamp(value, lowest, highest);
  applied += std::clamp(target - applied, -maxStep, maxStep);
}

double RayCorrectionSizer::meanOffset(const RayCorrection & c)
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

void RayCorrectionSizer::add(const BendMeter::Stretch & s, const RayCorrection & learned)
{
  if (last_bend_) {
    sum_sqr_ += 0.5 * mrpt::square(s.bend - *last_bend_);
    samples_++;
  }
  last_bend_ = s.bend;
  const double sigma = std::sqrt(
    (sum_sqr_ + PRIOR_SAMPLES * mrpt::square(PRIOR_BEND_SIGMA)) / (samples_ + PRIOR_SAMPLES));

  // Which size would have left no bend:
  constexpr double MIN_OFFSET = 0.010;  // [m]
  const double offset = meanOffset(learned);
  if (std::abs(offset) > MIN_OFFSET) {
    const double gain = params_.bend_per_offset * offset;
    size_.update(size_.applied + s.bend / gain, sigma / std::abs(gain), params_.min_size_sigma);
    size_.moveApplied(0.0, params_.max_size, params_.max_size_step);
  } else {
    const double gain = params_.bend_per_elevation;
    const double inUse = mrpt::RAD2DEG(apply(learned).elevation);
    elevation_.update(inUse - s.bend / gain, sigma / gain, params_.min_elevation_sigma);
    elevation_.moveApplied(
      -params_.max_elevation, params_.max_elevation, params_.max_elevation_step);
    constexpr double MIN_SIGMAS = 2.0;
    const bool clear = elevation_.sigma < params_.confident_elevation_sigma &&
                       std::abs(elevation_.value) > MIN_SIGMAS * elevation_.sigma;
    // Also one from the start, or from the ground, must come early:
    elevation_taken_ =
      elevation_taken_ || ((clear || learned.elevation != 0) && s.path < params_.last_start);
  }
}

RayCorrection RayCorrectionSizer::apply(const RayCorrection & learned) const
{
  RayCorrection c = learned;
  for (auto & r : c.range_offsets) {
    r.offset *= size_.applied;
  }
  // Once gravity knows, it has the last word on an elevation:
  if (
    std::abs(meanOffset(learned)) < 1e-6 && elevation_.sigma < params_.confident_elevation_sigma) {
    c.elevation = elevation_taken_ ? mrpt::DEG2RAD(elevation_.applied) : 0.0;
  }
  return c;
}

std::string RayCorrectionSizer::asString() const
{
  return mrpt::format(
    "size=%.3f+-%.3f applied_size=%.3f elevation_deg=%+.4f+-%.4f applied_elevation_deg=%+.4f "
    "bend_deg_per_100m=%+.2f+-%.2f",
    size_.value, size_.sigma, size_.applied, elevation_.value, elevation_.sigma, elevation_.applied,
    last_bend_.value_or(0.0),
    std::sqrt(
      (sum_sqr_ + PRIOR_SAMPLES * mrpt::square(PRIOR_BEND_SIGMA)) / (samples_ + PRIOR_SAMPLES)));
}

}  // namespace mola
