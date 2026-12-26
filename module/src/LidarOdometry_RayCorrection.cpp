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
 * @file   LidarOdometry_RayCorrection.cpp
 * @brief  LidarOdometry: correction of the ray errors of a LiDAR, given or
 *         learned while running
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/LidarOdometry.h>
#include <mrpt/core/bits_math.h>

namespace mola
{
void LidarOdometry::applyRayCorrectionTo(
  mp2p_icp::metric_map_t & m, const mrpt::obs::CObservation & o, const RayCorrection & correction)
{
  if (correction.empty()) {
    return;
  }
  const auto sensorPose = o.getSensorPose();
  for (auto * points : pointCloudLayers(m)) {
    applyRayCorrection(*points, sensorPose, correction);
  }
}

void LidarOdometry::learnRayCorrection(
  const mrpt::obs::CSensoryFrame & sf, const mrpt::maps::CPointsMap & deskewed,
  const mrpt::Clock::time_point & scanTime)
{
  auto & estimator = state_.ray_error_estimator;
  if (!estimator || estimator->finished()) {
    return;
  }
  if (sf.size() != 1) {
    MRPT_LOG_ONCE_WARN("ray_correction: cannot be learned with several LiDARs at once.");
    return;
  }
  const ProfilerEntry tle(profiler_, "onLidar.3d.learn_ray_correction");
  const auto sensorPose = sf.getObservationByIndex(0)->getSensorPose();
  if (!estimator->addScan(
        mrpt::Clock::toDouble(scanTime), deskewed, state_.last_lidar_pose.mean, sensorPose,
        state_.ray_correction)) {
    return;
  }

  const auto & e = *estimator->estimate();
  MRPT_LOG_INFO_STREAM("Ray errors: " << e.asString());

  using Learn = Parameters::RayCorrectionParameters::Learn;
  if (params_.ray_correction.learn == Learn::On && e.form != RayErrorEstimator::Form::None) {
    state_.ray_correction = e.correction;
  }
}

void LidarOdometry::logRayCorrectionTotals() const
{
  using Learn = Parameters::RayCorrectionParameters::Learn;
  const auto & c = state_.ray_correction;
  const auto learn = params_.ray_correction.learn;
  if (learn == Learn::Off && c.empty()) {
    return;
  }
  MRPT_LOG_INFO_FMT(
    "Run totals: ray_correction learn=%s applied_elevation_deg=%.4f applied_range_offsets_m=%s",
    learn == Learn::Off ? "off" : (learn == Learn::On ? "on" : "read_only"),
    mrpt::RAD2DEG(c.elevation), c.rangeOffsetsAsString().c_str());
  if (learn == Learn::Off) {
    return;
  }
  const auto & estimator = state_.ray_error_estimator;
  if (estimator && estimator->estimate()) {
    MRPT_LOG_INFO_STREAM("Run totals: ray_errors " << estimator->estimate()->asString());
  } else {
    MRPT_LOG_INFO("Run totals: ray_errors not read: not enough ground seen by several scans");
  }
}

}  // namespace mola
