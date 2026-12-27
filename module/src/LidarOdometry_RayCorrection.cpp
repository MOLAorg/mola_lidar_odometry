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
  RayCorrectionTracker::Parameters trackerParams;
  trackerParams.estimator.only_ranges = p.size_from_gravity;
  state_.ray_correction_tracker.emplace(trackerParams, p);
  state_.ray_correction_sizer.reset();
  state_.bend_meter = BendMeter();
  if (p.size_from_gravity) {
    state_.ray_correction_sizer.emplace();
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

void LidarOdometry::updateBend(const mrpt::Clock::time_point & scanTime)
{
  auto & sizer = state_.ray_correction_sizer;
  const ProfilerEntry tle(profiler_, "onLidar.3d.read_bend");
  if (
    !sizer || !state_.bend_meter.addPose(
                mrpt::Clock::toDouble(scanTime), state_.last_lidar_pose.mean,
                RayCorrectionSizer::asBendCorrection(state_.ray_correction))) {
    return;
  }
  const auto & tracker = *state_.ray_correction_tracker;
  sizer->update(state_.bend_meter, tracker.correction(), tracker.isConfirmed());
  if (state_.ray_correction_log) {
    *state_.ray_correction_log << "# gravity " << sizer->asString() << "\n" << std::flush;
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
    MRPT_LOG_INFO_STREAM(
      "Run totals: ray_correction gravity " << state_.ray_correction_sizer->asString());
  }
  if (state_.ray_correction_tracker) {
    for (const auto & line : state_.ray_correction_tracker->summary()) {
      MRPT_LOG_INFO_STREAM("Run totals: ray_correction " << line);
    }
  }
}

}  // namespace mola
