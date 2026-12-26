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
 * @file   BendMeter.h
 * @brief  Measures how fast the registered path tilts, against an estimator that
 *         sees gravity
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mrpt/poses/CPose3D.h>

#include <Eigen/Dense>
#include <cstddef>
#include <optional>
#include <vector>

namespace mola
{
/** The bend of the registered path: how much its pitch turns, against the vertical
 *  of an estimator that sees gravity, per meter of advance. A LiDAR whose scans
 *  see flat ground as a bowl bends the map, and the path in it, at a steady rate.
 *
 *  The change of the tilt between both attitudes is projected on the direction of
 *  travel, step by step, so paths that turn are measured as straight ones. Places
 *  seen before are left out: there the scans fit the old map, and repeat its bend.
 */
class BendMeter
{
public:
  static constexpr double STRETCH_LENGTH = 20.0;  //!< [m]

  /** Mean over a stretch of path of STRETCH_LENGTH */
  struct Stretch
  {
    double bend = 0;  //!< [deg per 100 m], positive if the path rises like a bowl
    double path = 0;  //!< At its end [m]
  };

  struct Stats
  {
    std::size_t poses = 0;
    std::size_t old_ground_poses = 0;
    std::size_t jumps = 0;
  };

  /** Adds the pose of a scan as registered, and the attitude that the estimator
   *  gives to it, in a frame with a vertical Z axis.
   *  \return A stretch, if this pose completes it. */
  std::optional<Stretch> add(
    const mrpt::poses::CPose3D & registered, const mrpt::poses::CPose3D & estimated);

  /** Starts a new stretch: what was measured in the present one is not used. */
  void restartStretch();

  /** The poses to come do not continue the earlier ones. */
  void breakPath();

  /** Forgets also the places seen, e.g. if the frame of the poses changes. */
  void clear();

  [[nodiscard]] const Stats & stats() const { return stats_; }

private:
  struct Point
  {
    Eigen::Vector2d p;
    double path = 0;
  };
  [[nodiscard]] bool isOldGround(const Eigen::Vector2d & p) const;

  Stats stats_;
  std::optional<Eigen::Vector2d> last_position_;
  Eigen::Vector2d last_tilt_ = Eigen::Vector2d::Zero();  // [rad]
  double path_ = 0;
  double turned_ = 0;    // [rad] in the present stretch
  double advanced_ = 0;  // [m] in the present stretch
  std::vector<Point> walked_;
};

}  // namespace mola
