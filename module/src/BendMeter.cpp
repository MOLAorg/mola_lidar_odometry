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
 * @file   BendMeter.cpp
 * @brief  Measures how fast the registered path tilts, against an estimator that
 *         sees gravity
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/BendMeter.h>
#include <mrpt/core/bits_math.h>

#include <algorithm>

namespace mola
{
std::optional<BendMeter::Stretch> BendMeter::add(
  const mrpt::poses::CPose3D & registered, const mrpt::poses::CPose3D & estimated)
{
  constexpr double STEP = 1.0;      // [m]
  constexpr double MAX_STEP = 5.0;  // [m]
  // More than this between two steps is a restart of the estimator:
  const double maxTurn = mrpt::DEG2RAD(0.5);

  const Eigen::Vector2d p(registered.x(), registered.y());
  // The vertical of the estimator, in the frame of the registered poses:
  const Eigen::Vector3d up = registered.getRotationMatrix().asEigen() *
                             estimated.getRotationMatrix().asEigen().transpose() *
                             Eigen::Vector3d::UnitZ();
  const Eigen::Vector2d tilt = -up.head<2>() / up.z();
  if (!p.allFinite() || !tilt.allFinite()) {
    return {};
  }
  stats_.poses++;
  if (!last_position_) {
    last_position_ = p;
    last_tilt_ = tilt;
    return {};
  }
  const Eigen::Vector2d dp = p - *last_position_;
  const double advance = dp.norm();
  if (advance < STEP) {
    return {};
  }
  const Eigen::Vector2d turn = tilt - last_tilt_;
  last_position_ = p;
  last_tilt_ = tilt;
  if (advance > MAX_STEP || turn.norm() > maxTurn) {
    stats_.jumps++;
    return {};
  }
  path_ += advance;
  const bool old = isOldGround(p);
  walked_.push_back({p, path_});
  if (old) {
    stats_.old_ground_poses++;
    return {};
  }
  turned_ += turn.dot(dp) / advance;
  advanced_ += advance;
  if (advanced_ < STRETCH_LENGTH) {
    return {};
  }
  Stretch s;
  s.bend = mrpt::RAD2DEG(turned_ / advanced_) * 100.0;
  s.path = path_;
  turned_ = 0;
  advanced_ = 0;
  return s;
}

void BendMeter::restartStretch()
{
  turned_ = 0;
  advanced_ = 0;
}

void BendMeter::breakPath() { last_position_.reset(); }

void BendMeter::clear()
{
  breakPath();
  walked_.clear();
  restartStretch();
}

bool BendMeter::isOldGround(const Eigen::Vector2d & p) const
{
  constexpr double SAME_PLACE = 8.0;  // [m]
  constexpr double EARLIER = 40.0;    // [m] of path
  return std::any_of(walked_.begin(), walked_.end(), [&](const Point & w) {
    return w.path < path_ - EARLIER && (w.p - p).squaredNorm() < SAME_PLACE * SAME_PLACE;
  });
}

}  // namespace mola
