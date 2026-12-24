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
 * @file   GyroClockCheck.cpp
 * @brief  Online check that the LiDAR and the gyroscope share a clock
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/GyroClockCheck.h>
#include <mrpt/core/exceptions.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
/// Rotations between evaluations of the evidence.
constexpr std::size_t EVALUATION_PERIOD = 5;

/// Consecutive residuals are correlated: independent ones, per rotation added.
constexpr double INDEPENDENT_FRACTION = 0.5;

/// Residuals are clipped at this many times their median norm.
constexpr double CLIP_RATIO = 3.0;

/// [rad/s] Lower bound of the clipping threshold.
constexpr double MIN_CLIP = 2e-5;

/// [rad/s] Residuals smaller than this are as good as an exact fit.
constexpr double EXACT_FIT = 0.1 * MIN_CLIP;

double median(std::vector<double> & v)
{
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}
}  // namespace

mola::GyroClockCheck::GyroClockCheck(const Parameters & p) : params_(p)
{
  ASSERT_GT_(p.delay_step, 0.0);
  ASSERT_GT_(p.max_delay, 0.0);
  ASSERT_GT_(p.search_range, p.max_delay);
  ASSERT_GT_(p.min_rotations, 1U);
  ASSERT_GE_(p.window, p.min_rotations);

  const int n = static_cast<int>(std::lround(p.search_range / p.delay_step));
  for (int i = -n; i <= n; i++) {
    delays_.push_back(i * p.delay_step);
  }
  // Without a delay out of the shared band there is nothing to compare with:
  ASSERT_GT_(delays_.back(), p.max_delay);
}

void mola::GyroClockCheck::add(
  const Eigen::Vector3d & scan, const std::vector<Eigen::Vector3d> & gyro, const double dt)
{
  ASSERT_EQUAL_(gyro.size(), delays_.size());
  if (verdict_ != Verdict::Undecided || dt <= 0) {
    return;
  }

  Eigen::Vector3d lowest = gyro.front();
  Eigen::Vector3d highest = gyro.front();
  for (const auto & g : gyro) {
    lowest = lowest.cwiseMin(g);
    highest = highest.cwiseMax(g);
  }
  if ((highest - lowest).norm() < params_.min_rate_spread * dt) {
    return;
  }

  auto & r = residuals_.emplace_back(gyro.size());
  for (std::size_t i = 0; i < gyro.size(); i++) {
    r[i] = (scan - gyro[i]) / dt;
  }
  if (residuals_.size() > params_.window) {
    residuals_.pop_front();
  }

  added_++;
  if (residuals_.size() >= params_.min_rotations && added_ % EVALUATION_PERIOD == 0) {
    evaluate();
  }
}

void mola::GyroClockCheck::evaluate()
{
  const std::size_t n = residuals_.size();
  const std::size_t nDelays = delays_.size();

  // Norm of the residuals of each delay, without their median (the bias):
  std::vector<std::vector<double>> norms(nDelays, std::vector<double>(n));
  std::vector<double> smallest(n, std::numeric_limits<double>::max());
  std::vector<double> buf(n);
  for (std::size_t d = 0; d < nDelays; d++) {
    Eigen::Vector3d bias;
    for (int axis = 0; axis < 3; axis++) {
      for (std::size_t k = 0; k < n; k++) {
        buf[k] = residuals_[k][d][axis];
      }
      bias[axis] = median(buf);
    }
    for (std::size_t k = 0; k < n; k++) {
      norms[d][k] = (residuals_[k][d] - bias).norm();
      smallest[k] = std::min(smallest[k], norms[d][k]);
    }
  }

  // Clipped sum of squares of each delay, with the same threshold for all:
  const double clip = CLIP_RATIO * median(smallest) + MIN_CLIP;
  double bestShared = std::numeric_limits<double>::max();
  double bestWrong = std::numeric_limits<double>::max();
  for (std::size_t d = 0; d < nDelays; d++) {
    double sum = 0;
    for (const double r : norms[d]) {
      const double c = std::min(r, clip);
      sum += c * c;
    }
    if (sum < std::min(bestShared, bestWrong)) {
      best_delay_ = delays_[d];
    }
    auto & best = std::abs(delays_[d]) <= params_.max_delay ? bestShared : bestWrong;
    best = std::min(best, sum);
  }
  const double smallestSum = static_cast<double>(n) * EXACT_FIT * EXACT_FIT;
  bestShared = std::max(bestShared, smallestSum);
  bestWrong = std::max(bestWrong, smallestSum);

  // Three axes per rotation, with a common and unknown variance:
  evidence_ =
    1.5 * INDEPENDENT_FRACTION * static_cast<double>(n) * std::log(bestWrong / bestShared);

  if (evidence_ > params_.min_evidence) {
    verdict_ = Verdict::SharedClock;
  } else if (evidence_ < -params_.min_evidence) {
    verdict_ = Verdict::WrongClock;
  }
  if (verdict_ != Verdict::Undecided) {
    residuals_.clear();
  }
}
