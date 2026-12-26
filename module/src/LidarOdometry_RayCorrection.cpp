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
#include <mrpt/core/format.h>

#include <fstream>
#include <memory>
#include <utility>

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

void LidarOdometry::initRayCorrection()
{
  const auto & p = params_.ray_correction;
  state_.ray_correction = p;
  state_.ray_correction_tracker.reset();
  state_.ray_correction_log.reset();
  if (p.learn == Parameters::RayCorrectionParameters::Learn::Off) {
    return;
  }
  state_.ray_correction_tracker.emplace(RayCorrectionTracker::Parameters(), p);
  state_.ray_correction_sizer.reset();
  state_.bend_meter.clear();
  if (p.size_from_gravity) {
    state_.ray_correction_sizer.emplace();
    if (p.estimator_tilt_sigma <= 0) {
      MRPT_LOG_WARN(
        "ray_correction: the state estimator is not allowed to turn in tilt with respect to the "
        "registered poses, so it cannot show their bend. Set MOLA_REL_POSE_INCR_SIGMA_TILT (e.g. "
        "1e-4) for the smoother.");
    }
  }
  if (!p.log_file.empty()) {
    state_.ray_correction_log = std::make_shared<std::ofstream>(p.log_file);
    if (!state_.ray_correction_log->is_open()) {
      MRPT_LOG_ERROR_STREAM("ray_correction: cannot write to '" << p.log_file << "'");
    }
    *state_.ray_correction_log << RayCorrectionTracker::logHeader();
  }
}

bool LidarOdometry::learnRayCorrection(
  const mrpt::obs::CSensoryFrame & sf, const mrpt::maps::CPointsMap & deskewed,
  const mrpt::Clock::time_point & scanTime)
{
  auto & tracker = state_.ray_correction_tracker;
  if (!tracker) {
    return false;
  }
  if (sf.size() != 1) {
    MRPT_LOG_ONCE_WARN("ray_correction: cannot be learned with several LiDARs at once.");
    return false;
  }
  const ProfilerEntry tle(profiler_, "onLidar.3d.learn_ray_correction");
  const auto sensorPose = sf.getObservationByIndex(0)->getSensorPose();
  const auto update = tracker->addScan(
    mrpt::Clock::toDouble(scanTime), deskewed, state_.last_lidar_pose.mean, sensorPose,
    state_.ray_correction);
  if (!update) {
    return false;
  }
  if (state_.ray_correction_log) {
    *state_.ray_correction_log << RayCorrectionTracker::logLine(*update) << std::flush;
  }

  using Learn = Parameters::RayCorrectionParameters::Learn;
  const bool applied = params_.ray_correction.learn == Learn::On;
  const bool isFirst = update->decision == "first";
  const bool isDropped = update->decision == "dropped";
  if (isDropped) {
    MRPT_LOG_WARN_FMT(
      "Ray correction%s dropped after %.0f m of path: in the last meters it does more harm than "
      "none "
      "(%.0f). %s",
      applied ? "" : " (not applied)", update->path, update->harm,
      update->measured.asString().c_str());
  } else if (isFirst || update->decision == "new_form") {
    MRPT_LOG_INFO_FMT(
      "Ray correction%s %s after %.0f m of path: %s", applied ? "" : " (not applied)",
      isFirst ? "learned" : "changes its form", update->path, update->measured.asString().c_str());
  }
  if (applied) {
    setLearnedRayCorrection();
  }
  return applied && params_.ray_correction.restart_map && !state_.map_has_been_loaded &&
         (isFirst || isDropped);
}

void LidarOdometry::setLearnedRayCorrection()
{
  const auto & learned = state_.ray_correction_tracker->correction();
  const auto & sizer = state_.ray_correction_sizer;
  state_.ray_correction = sizer ? sizer->apply(learned) : learned;
}

void LidarOdometry::updateBend()
{
  const auto fused = std::exchange(state_.bend_fused_pose, std::nullopt);
  auto & sizer = state_.ray_correction_sizer;
  if (!sizer || !fused) {
    return;
  }
  const auto & [stamp, registered] = *fused;
  const double t = mrpt::Clock::toDouble(stamp);
  // Without an IMU, or with one of another clock, the attitude of the estimator says
  // nothing about gravity:
  constexpr double MAX_IMU_AGE = 1.0;  // [s]
  const bool wrongClock = state_.gyro_clock_check &&
                          state_.gyro_clock_check->verdict() == GyroClockCheck::Verdict::WrongClock;
  if (wrongClock || latest_imu_time_.load() < t - MAX_IMU_AGE) {
    state_.bend_meter.breakPath();
    state_.bend_since.reset();
    return;
  }
  // The estimator starts with the attitude of the registered poses, and takes a while
  // to follow gravity instead:
  constexpr double SETTLING_TIME = 30.0;  // [s]
  if (!state_.bend_since) {
    state_.bend_since = t;
  }
  const auto ns =
    state_.navstate_fuse->estimated_navstate(stamp, params_.ray_correction.estimator_frame);
  if (!ns) {
    return;
  }
  const auto stretch = state_.bend_meter.add(registered, ns->pose.mean);
  if (t < *state_.bend_since + SETTLING_TIME) {
    state_.bend_meter.restartStretch();
    return;
  }
  if (!stretch) {
    return;
  }
  sizer->add(*stretch, state_.ray_correction_tracker->correction());
  if (state_.ray_correction_log) {
    *state_.ray_correction_log << mrpt::format(
                                    "# gravity path_m=%.1f stretch_bend=%+.2f %s\n", stretch->path,
                                    stretch->bend, sizer->asString().c_str())
                               << std::flush;
  }
  if (params_.ray_correction.learn == Parameters::RayCorrectionParameters::Learn::On) {
    setLearnedRayCorrection();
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
  if (state_.ray_correction_sizer) {
    const auto & st = state_.bend_meter.stats();
    MRPT_LOG_INFO_FMT(
      "Run totals: ray_correction gravity %s readings=%zu old_ground=%zu jumps=%zu",
      state_.ray_correction_sizer->asString().c_str(), st.poses, st.old_ground_poses, st.jumps);
  }
  if (state_.ray_correction_tracker) {
    for (const auto & line : state_.ray_correction_tracker->summary()) {
      MRPT_LOG_INFO_STREAM("Run totals: ray_correction " << line);
    }
  }
}

}  // namespace mola
