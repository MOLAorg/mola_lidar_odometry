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
 * @file   InitialLevelCheck.h
 * @brief  Gravity in the map frame from the odometry's own motion, to check an
 *         initial leveling taken from an accelerometer average
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mrpt/math/TPoint3D.h>
#include <mrpt/poses/CPose3D.h>

#include <cstddef>
#include <optional>
#include <vector>

namespace mola
{
/** Measures how tilted the map frame is, from the accelerometer and the
 *  odometry's own positions and attitudes over a short window.
 *
 *  An accelerometer average measures gravity only while the platform is still.
 *  A steady acceleration tilts it without raising the dispersion of the
 *  readings, and a start that is never still leaves no window that measures
 *  gravity alone. The odometry knows what the platform's acceleration was:
 *  with the specific force rotated to the map frame by the odometry's attitude
 *  and integrated twice from the first pose, D(t), the positions satisfy
 *
 *      p(t) = p(t0) + v0 (t - t0) + g (t - t0)^2 / 2 + D(t)
 *
 *  whatever the motion. `v0` and the gravity vector `g` are fitted by least
 *  squares, independently on each axis. The angle between `-g` and the map's
 *  `+Z` is how tilted the map frame is.
 *
 *  A constant accelerometer bias enters an accelerometer average and this fit
 *  alike, so on a still platform the two agree exactly: the check measures the
 *  motion that leaked into the average, not the bias.
 */
class InitialLevelCheck
{
public:
  InitialLevelCheck() = default;

  struct Result
  {
    Result() = default;

    /// Fitted gravity in the map frame [m/s^2] (pointing down)
    mrpt::math::TVector3D gravity_in_map{0, 0, 0};

    /// Angle between the map's +Z and the fitted "up" direction [rad]
    double tilt = 0;

    /// Mean norm of the specific force over the window [m/s^2], to check the
    /// fitted gravity magnitude against
    double mean_specific_force = 0;

    /// RMS position residual of the fit [m]
    double residual_rms = 0;

    double span = 0;              //!< Time between the first and the last pose used [s]
    std::size_t poses = 0;        //!< Poses used
    std::size_t imu_samples = 0;  //!< Readings within the poses' time span
  };

  /// Adds an accelerometer reading (specific force) in the vehicle frame [m/s^2].
  void add_specific_force(double t, const mrpt::math::TVector3D & f_vehicle);

  /// Adds an odometry pose of the vehicle in the map frame. Times must increase.
  void add_pose(double t, const mrpt::poses::CPose3D & pose);

  /// Restarts the window at the next pose. To be called if the poses to come do
  /// not continue the motion of those already added.
  void clear_poses() { poses_.clear(); }

  /// Time between the first and the last pose added [s]
  [[nodiscard]] double span() const;

  /// The fit, or nothing with fewer than 3 poses covered by readings, a gap in
  /// the readings inside the window, or a time span too short to separate
  /// velocity from gravity. Readings that go on without poses for over 2 s
  /// restart the window at the next pose.
  [[nodiscard]] std::optional<Result> estimate() const;

private:
  struct Reading
  {
    double t = 0;
    mrpt::math::TVector3D f{0, 0, 0};
  };
  struct StampedPose
  {
    double t = 0;
    mrpt::poses::CPose3D pose;
  };

  std::vector<Reading> imu_;
  std::vector<StampedPose> poses_;
};

}  // namespace mola
