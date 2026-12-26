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
 *  Each is fitted alone, with a prior, and with an error of its own in every bin
 *  of the profile. The one with more evidence is taken, if it is clear enough;
 *  otherwise, none.
 */
class RayErrorEstimator
{
public:
  struct Parameters
  {
    double scan_spacing = 0.5;     //!< Path between the scans used [m]
    double scan_min_period = 0.2;  //!< And time [s]
    /** The scans are paired at these distances, or the closest ones [m] */
    std::vector<double> separations = {3.5, 5.5, 8.0};
    double min_path = 10.0;          //!< No answer with less path than this [m]
    double max_path = 80.0;          //!< No more scans are used after this [m]
    double min_evidence = 5.0;       //!< Logarithm of the evidence against no error
    double max_elevation_deg = 0.3;  //!< A larger one is not credible
  };

  enum class Form
  {
    None,
    Elevation,
    Range
  };

  struct Estimate
  {
    double path = 0;        //!< Length of path it comes from [m]
    std::size_t pairs = 0;  //!< Pairs of scans
    double sensor_height = 0;
    Form form = Form::None;  //!< The error that is clear, if any
    /** What removes that error */
    RayCorrection correction;

    // Each error alone, clear or not:
    double elevation_error = 0;  //!< Measured minus true [rad]
    double elevation_sigma = 0;  //!< From how much it changes along the path [rad]
    double elevation_evidence = 0;
    std::vector<double> range_errors;  //!< At KNOTS, but the last [m]
    std::vector<double> range_sigmas;
    double range_evidence = 0;

    [[nodiscard]] std::string asString() const;
  };

  RayErrorEstimator() = default;
  explicit RayErrorEstimator(const Parameters & p) : params_(p) {}

  /** Adds a scan.
   *  \param points De-skewed, in the vehicle frame, whose Z axis must be roughly
   *         vertical.
   *  \param vehiclePose As registered.
   *  \param applied The correction that the points already have.
   *  \return true if there is a new estimate. */
  bool addScan(
    double timestamp, const mrpt::maps::CPointsMap & points,
    const mrpt::poses::CPose3D & vehiclePose, const mrpt::poses::CPose3D & sensorPose,
    const RayCorrection & applied);

  [[nodiscard]] const std::optional<Estimate> & estimate() const { return estimate_; }

  /** The poses to come do not continue the earlier ones, or their frame has
   *  changed: they are not paired. What was measured is kept. */
  void forgetScans();

  /** Enough path has been used: addScan() does nothing else. */
  [[nodiscard]] bool finished() const { return pathUsed() >= params_.max_path; }

  /** The ranges of the table [m]. The error is zero at the last one. */
  static const std::vector<double> KNOTS;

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
  };
  struct Scan
  {
    Eigen::Vector2d sensor = Eigen::Vector2d::Zero();
    double height = 0;  //!< Of the sensor over the ground
    double path = 0;
    std::vector<Cell> cells;            //!< Sorted by key
    Profile applied = Profile::Zero();  //!< Height given by the correction applied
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
  [[nodiscard]] double pathUsed() const;
  void solve();

  Parameters params_;
  std::deque<Scan> scans_;
  std::vector<Block> blocks_;
  std::optional<Estimate> estimate_;
  std::optional<Eigen::Vector2d> last_position_;
  std::optional<double> last_scan_time_;
  double path_ = 0;
  double last_scan_path_ = 0;
};

}  // namespace mola
