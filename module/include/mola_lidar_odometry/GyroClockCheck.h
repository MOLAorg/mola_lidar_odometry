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
 * @file   GyroClockCheck.h
 * @brief  Online check that the LiDAR and the gyroscope share a clock
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <deque>
#include <vector>

namespace mola
{
/** Tells whether the stamps of the LiDAR and of the gyroscope agree, from the
 *  rotation between consecutive scans.
 *
 *  The rotation of each scan is compared with that of the gyroscope over the
 *  same interval, moved by each delay of a grid. A constant gyroscope bias is
 *  removed, and residuals are clipped, so single wrong registrations do not
 *  decide. With residuals of unknown scale, the evidence is the log-likelihood
 *  ratio between the best delay within `max_delay` and the best one beyond it.
 *
 *  Only rotations where the gyroscope tells the delays apart count, so a platform
 *  that does not change its angular velocity gives no evidence, and the verdict
 *  stays Undecided. The first verdict is final: once the
 *  registrations follow the gyroscope, the delay cannot be measured any more.
 */
class GyroClockCheck
{
public:
  struct Parameters
  {
    /// [s] Largest delay, in either direction, taken as a shared clock.
    double max_delay = 0.025;
    /// [s] Largest delay tried, in either direction.
    double search_range = 0.20;
    /// [s] Step between delays.
    double delay_step = 0.01;
    /// [rad/s] A rotation counts if the mean angular velocity of the gyroscope
    /// differs by more than this between delays.
    double min_rate_spread = 0.0175;
    /// Rotations used: the most recent ones.
    std::size_t window = 300;
    /// Rotations needed before the first verdict.
    std::size_t min_rotations = 20;
    /// Log-likelihood ratio needed for a verdict.
    double min_evidence = 10.0;
  };

  enum class Verdict
  {
    Undecided,
    SharedClock,
    WrongClock
  };

  GyroClockCheck() : GyroClockCheck(Parameters()) {}
  explicit GyroClockCheck(const Parameters & p);

  /// The delays [s] to provide gyroscope rotations for, in the order of add().
  /// Positive: the gyroscope is read later than the LiDAR stamps tell.
  [[nodiscard]] const std::vector<double> & delays() const { return delays_; }

  /** Adds the rotation between two scans `dt` seconds apart. All are rotation
   *  vectors [rad] in the same body frame: `scan` from the registration, and
   *  `gyro[i]` from the gyroscope over the same interval moved by `delays()[i]`.
   *  Gyroscope readings should be raw: a bias that is estimated and removed
   *  while running is not constant. Ignored once there is a verdict. */
  void add(const Eigen::Vector3d & scan, const std::vector<Eigen::Vector3d> & gyro, double dt);

  [[nodiscard]] Verdict verdict() const { return verdict_; }

  /// [s] The delay with the smallest residual, as of the last evaluation.
  [[nodiscard]] double best_delay() const { return best_delay_; }

  /// Positive for a shared clock, negative for a wrong one.
  [[nodiscard]] double evidence() const { return evidence_; }

private:
  Parameters params_;
  std::vector<double> delays_;
  /// Angular velocity of the scans minus that of the gyroscope, per delay [rad/s].
  std::deque<std::vector<Eigen::Vector3d>> residuals_;
  std::size_t added_ = 0;
  Verdict verdict_ = Verdict::Undecided;
  double best_delay_ = 0;
  double evidence_ = 0;

  void evaluate();
};

}  // namespace mola
