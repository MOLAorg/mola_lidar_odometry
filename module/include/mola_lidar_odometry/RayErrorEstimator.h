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
 * @file   RayErrorEstimator.h
 * @brief  Measures the error that all the beams of a LiDAR share, from the
 *         ground seen by several scans
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mola_lidar_odometry/RayCorrection.h>

#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace mola
{
/** Estimates a RayCorrection while running, from the ground alone: with no map,
 *  no IMU and no flat ground.
 *
 *  A scan sees the ground at a distance `d` from the sensor with a height error
 *  `f(d)`. A spot seen by two scans, a few meters apart, from distances `d1` and
 *  `d2`, differs in height by `f(d2) - f(d1)`, whatever the shape of the ground,
 *  plus a plane: the relative height and tilt of both poses. The profile `f` is
 *  fitted to those differences, piecewise linear, and the plane is thrown away.
 *  From the odometry, only the position in plan and the heading are used.
 *
 *  What cannot be seen in this way is any `a + b d^2`, whose differences are a
 *  plane too. So the profile is not used as it is, but to tell and measure two
 *  errors that have no such part:
 *   - an offset of the elevation: `f = e d`;
 *   - ranges that are too long or too short near the sensor, by an amount that
 *     depends on the range and is zero from `KNOTS.back()` on.
 *  Each is fitted alone, with a prior at zero, so a weak measurement gives a
 *  small value. Only the second one is given as an answer, if it is clear enough.
 *  The first is its rival: natural ground looks like a bowl to any LiDAR, much as
 *  if its elevations were wrong, so the ground is a poor judge of them, but if that
 *  explains what is seen better, then the ranges are not to blame.
 *
 *  Two more things are allowed for. The profile may have an error of its own in every
 *  bin, and another in each stretch of path: the reading changes with the ground, so
 *  many pairs in one place are not worth more than a few in another. And in each sweep
 *  the ground may move and tilt along its time, that is, with the azimuth: by what is
 *  left of its motion, or because the ground is of another kind on each side.
 *
 *  All is done with the points as measured: the correction applied to them is given
 *  with each scan, and undone first. So the answer does not depend on it. The
 *  measurements are kept by stretches of path, so any part of it can be measured
 *  alone.
 */
class RayErrorEstimator
{
public:
  struct Parameters
  {
    double scan_spacing = 0.5;     //!< Path between the scans used [m]
    double scan_min_period = 0.2;  //!< And time [s]
    /** The same, after `dense_path` meters with readings */
    double scan_spacing_later = 1.5;
    double scan_min_period_later = 1.0;
    double dense_path = 50.0;
    /** The scans are paired at these distances, or the closest ones [m] */
    std::vector<double> separations = {3.5, 5.5, 8.0};
    double min_evidence = 5.0;  //!< Logarithm of the evidence against no error
  };

  struct Estimate
  {
    double path = 0;        //!< Length of path it comes from [m]
    std::size_t pairs = 0;  //!< Pairs of scans
    double sensor_height = 0;
    bool range_is_seen = false;  //!< There is ground close enough to measure the ranges
    bool is_clear = false;       //!< There is a clear error in the ranges
    bool is_none = false;        //!< They are seen, and their error is negligible
    /** What removes the error of the ranges, clear or not */
    RayCorrection best;
    /** The same if it is clear, or nothing */
    [[nodiscard]] RayCorrection correction() const { return is_clear ? best : RayCorrection(); }

    // Each error alone, clear or not:
    double elevation_error = 0;  //!< Measured minus true [rad]
    double elevation_sigma = 0;  //!< [rad]
    double elevation_evidence = 0;
    std::vector<double> range_errors;  //!< At KNOTS, but the last [m]
    std::vector<double> range_sigmas;
    double range_evidence = 0;

    /** In the terms of RayCorrection: the elevation to be added, and the range
     *  offsets (measured minus true) at KNOTS */
    [[nodiscard]] std::string asString() const;
  };

  RayErrorEstimator() = default;
  explicit RayErrorEstimator(const Parameters & p) : params_(p) {}

  /** Adds a scan. The work that one gives is spread over the calls until the next
   *  one that is used.
   *  \param points De-skewed, in the vehicle frame.
   *  \param vehiclePose As registered, in a frame whose Z axis must be roughly vertical.
   *  \param applied The correction that the points already have.
   *  \return true if this completed a stretch of path. */
  bool addScan(
    double timestamp, const mrpt::maps::CPointsMap & points,
    const mrpt::poses::CPose3D & vehiclePose, const mrpt::poses::CPose3D & sensorPose,
    const RayCorrection & applied);

  /** The stretches completed so far, of BLOCK_LENGTH each. Those without enough
   *  ground in view do not count. */
  [[nodiscard]] std::size_t blocks() const { return blocks_.empty() ? 0 : blocks_.size() - 1; }

  /** All the path, with readings or not [m] */
  [[nodiscard]] double pathWalked() const { return path_; }

  /** The answer of the stretches `first`, `first + step`... before `end` */
  [[nodiscard]] Estimate measure(std::size_t first, std::size_t end, std::size_t step = 1) const;

  /** Logarithm of the likelihood of the measurements of those stretches, if
   *  `c` is what corrects the raw points. Up to a constant: only the
   *  differences between corrections mean something. */
  [[nodiscard]] double logLikelihood(
    const RayCorrection & c, std::size_t first, std::size_t end, std::size_t step = 1) const;

  /** The poses to come do not continue the earlier ones, or their frame has
   *  changed: they are not paired. What was measured is kept. */
  void forgetScans();

  /** The ranges of the table [m]. The error is zero at the last one. */
  static const std::vector<double> KNOTS;

  static constexpr double BLOCK_LENGTH = 5.0;  //!< [m]

private:
  static constexpr int BINS = 14;
  using Profile = Eigen::Matrix<double, BINS, 1>;
  using ProfileInfo = Eigen::Matrix<double, BINS, BINS>;

  /** Mean of the points on the ground within a cell of the map */
  struct Cell
  {
    int64_t key = 0;
    double x = 0;
    double y = 0;
    double z = 0;
    double d = 0;  //!< Distance to the sensor, along the ground
    double t = 0;  //!< Time within the sweep, from -0.5 to 0.5
  };
  struct Scan
  {
    Eigen::Vector2d sensor = Eigen::Vector2d::Zero();
    double height = 0;  //!< Of the sensor over the ground
    double path = 0;
    std::vector<Cell> cells;  //!< Sorted by key
  };
  /** Normal equations of the profile, for a stretch of path */
  struct Block
  {
    double path = 0;
    ProfileInfo H = ProfileInfo::Zero();
    Profile g = Profile::Zero();
    double sum_height = 0;
    std::size_t pairs = 0;
  };

  [[nodiscard]] std::optional<Scan> groundOf(
    const mrpt::maps::CPointsMap & points, const mrpt::poses::CPose3D & vehiclePose,
    const mrpt::poses::CPose3D & sensorPose, const RayCorrection & applied) const;
  [[nodiscard]] static bool addPair(const Scan & a, const Scan & b, Block & out);
  static void addStretchError(Block & b);
  void choosePairs();
  bool addToStretch(Block found);
  [[nodiscard]] Block total(std::size_t first, std::size_t end, std::size_t step) const;

  Parameters params_;
  std::deque<Scan> scans_;
  std::vector<std::size_t> pending_;  //!< Scans to be paired with the last one
  Block found_;                       //!< What those pairs give
  std::vector<Block> blocks_;
  std::optional<Eigen::Vector2d> last_position_;
  std::optional<double> last_scan_time_;
  double path_ = 0;
  double last_scan_path_ = 0;
};

}  // namespace mola
