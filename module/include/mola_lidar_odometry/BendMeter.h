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
 * @brief  Measures how fast the registered path tilts, against gravity
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <mrpt/poses/CPose3D.h>

#include <Eigen/Dense>
#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

namespace mola
{
/** The bend of the registered path: how much it tilts, against gravity, per meter of
 *  advance. A LiDAR whose scans see flat ground as a bowl bends the map, and the path
 *  in it, at a steady rate.
 *
 *  Gravity comes from the accelerometer alone, in windows of a few seconds: the mean of
 *  its readings, turned with the registered attitudes, minus the acceleration of the
 *  registered positions. No state estimator is involved, so there is nothing to settle.
 *
 *  A Kalman filter with one step per window splits the tilt of that vertical in: a bend
 *  times the displacement; a part fixed to the body, which turns with its heading (bias
 *  of the accelerometer, error of its mounting); and a slow random walk. A correction of
 *  the scans changes the bend while it is in use, so the filter also learns by how much,
 *  and hence which correction would leave no bend.
 *
 *  Places seen before give no bend: there the scans fit the old map, and its tilt.
 */
class BendMeter
{
public:
  struct Parameters
  {
    double window = 4.0;  //!< Of the mean of the readings [s]; one step per half of it

    /** Random walk of the tilt of the registered poses [deg / sqrt(s)] */
    double tilt_walk = 0.025;
    /** Noise of the tilt of a window: at the start, and the least one [deg] */
    double initial_noise = 0.04;
    double min_noise = 0.02;

    double bend_sigma = 1.5;  //!< Prior: 0 +- this [deg per 100 m]
    /** It changes with the ground [deg per 100 m, each sqrt(100 m)] */
    double bend_walk = 0.08;
    double body_sigma = 1.5;  //!< Prior of the part fixed to the body: 0 +- this [deg]

    /** Bend added by an elevation [deg per 100 m, per deg] */
    double bend_per_elevation = 5.0;
    double bend_per_elevation_sigma = 1.5;
    /** Bend removed by an offset of the near ranges [deg per 100 m, per m] */
    double bend_per_offset = 24.0;
    double bend_per_offset_sigma = 7.0;
  };

  /** The correction applied to a scan */
  struct Correction
  {
    double elevation = 0;  //!< Added to the rays [deg]
    double offset = 0;     //!< Mean one, taken from the near ranges [m]
  };

  struct Reading
  {
    double value = 0;
    double sigma = 0;
  };

  BendMeter() : BendMeter(Parameters()) {}
  explicit BendMeter(const Parameters & p);

  /** A raw reading of the accelerometer, and where it is, in the vehicle frame. */
  void addSpecificForce(double stamp, const Eigen::Vector3d & f, const Eigen::Vector3d & position);

  /** The registered pose of a scan. All the readings up to it must have been added.
   *  \return true if it completes a window. */
  bool addPose(double stamp, const mrpt::poses::CPose3D & pose, const Correction & inUse);

  /** The poses to come do not continue the earlier ones. */
  void breakPath();

  /** Forgets also the places seen, e.g. if the frame of the poses changes. */
  void clear();

  /** Without any correction [deg per 100 m], positive if the path rises like a bowl. */
  [[nodiscard]] Reading bend() const;
  /** What would leave no bend: an elevation [deg], or a mean offset [m] */
  [[nodiscard]] Reading neededElevation() const;
  [[nodiscard]] Reading neededOffset() const;

  [[nodiscard]] double path() const { return path_; }  //!< Of the windows [m]
  /** Those kept for the windows to come */
  [[nodiscard]] std::size_t storedPoses() const { return poses_.size(); }

private:
  struct Force
  {
    double stamp = 0;
    Eigen::Vector3d f;
  };
  struct Pose
  {
    double stamp = 0;
    Eigen::Vector3d p;
    Eigen::Quaterniond q;
    Correction correction;
    bool old_ground = false;
  };
  struct Place
  {
    Eigen::Vector2d p;
    double path = 0;
  };

  [[nodiscard]] bool isOldGround(const Eigen::Vector2d & p);
  [[nodiscard]] bool hasGaps(double from, double to) const;
  [[nodiscard]] Eigen::Vector3d meanUp(double center) const;
  void predict(double from, double to);
  void correct(const Eigen::Vector2d & tilt, double heading);

  // State: tilt x, y; bend; bend per elevation; bend per offset; fixed to the body x, y
  static constexpr int N = 7;
  using State = Eigen::Matrix<double, N, 1>;
  using Covariance = Eigen::Matrix<double, N, N>;

  Parameters params_;
  State x_ = State::Zero();
  Covariance cov_ = Covariance::Zero();
  double noise_var_ = 0;
  double noise_samples_ = 0;
  std::vector<Eigen::Vector2d> last_tilts_;  //!< Of the last windows in motion

  std::deque<Force> forces_;
  Eigen::Vector3d imu_position_ = Eigen::Vector3d::Zero();
  std::deque<Pose> poses_;
  double next_center_ = 0;
  std::optional<double> last_center_;
  double path_ = 0;

  std::vector<Place> walked_;
  double walked_path_ = 0;
};

}  // namespace mola
