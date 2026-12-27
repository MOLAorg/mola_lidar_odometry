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
  state_.bend_meter = BendMeter();
  state_.lidar_has_rings.reset();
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

void LidarOdometry::updateRayCorrection(
  const mrpt::obs::CSensoryFrame & sf, const mrpt::maps::CPointsMap::Ptr & deskewed,
  const mrpt::Clock::time_point & scanTime)
{
  if (!state_.ray_correction_tracker || sf.empty()) {
    return;
  }
  if (sf.size() > 1 || params_.multiple_lidars.lidar_count > 1) {
    MRPT_LOG_WARN("ray_correction: it cannot be learned with several LiDARs, only given.");
    state_.ray_correction_tracker.reset();
    state_.ray_correction_sizer.reset();
    state_.ray_correction = params_.ray_correction;
    return;
  }
  // The order matters: the estimator has to undo the correction that the points of this
  // scan have, and updateBend() may change the one in use, for the next scan. So, copy it
  // before:
  const RayCorrection applied = state_.ray_correction;
  updateBend(sf, scanTime);
  if (deskewed) {
    learnRayCorrection(sf, *deskewed, applied, scanTime);
  }
}

void LidarOdometry::learnRayCorrection(
  const mrpt::obs::CSensoryFrame & sf, const mrpt::maps::CPointsMap & deskewed,
  const RayCorrection & appliedToThem, const mrpt::Clock::time_point & scanTime)
{
  auto & tracker = state_.ray_correction_tracker;
  const ProfilerEntry tle(profiler_, "onLidar.3d.learn_ray_correction");
  const auto sensorPose = sf.getObservationByIndex(0)->getSensorPose();
  const auto update = tracker->addScan(
    mrpt::Clock::toDouble(scanTime), deskewed, state_.last_lidar_pose.mean, sensorPose,
    appliedToThem);
  if (!update) {
    return;
  }
  if (state_.ray_correction_log) {
    *state_.ray_correction_log << RayCorrectionTracker::logLine(*update) << std::flush;
  }

  using Learn = Parameters::RayCorrectionParameters::Learn;
  const bool applied = params_.ray_correction.learn == Learn::On;
  if (update->decision == "dropped") {
    MRPT_LOG_WARN_FMT(
      "Ray correction%s dropped after %.0f m of path: in the last meters it does more harm than "
      "none "
      "(%.0f). %s",
      applied ? "" : " (not applied)", update->path, update->harm,
      update->measured.asString().c_str());
  } else if (update->decision == "first") {
    MRPT_LOG_INFO_FMT(
      "Ray correction%s learned after %.0f m of path: %s", applied ? "" : " (not applied)",
      update->path, update->measured.asString().c_str());
  }
  if (applied) {
    setLearnedRayCorrection();
  }
}

void LidarOdometry::setLearnedRayCorrection()
{
  const auto & learned = state_.ray_correction_tracker->correction();
  const auto & sizer = state_.ray_correction_sizer;
  state_.ray_correction = sizer ? sizer->apply(learned) : learned;
}

void LidarOdometry::updateBend(
  const mrpt::obs::CSensoryFrame & sf, const mrpt::Clock::time_point & scanTime)
{
  auto & sizer = state_.ray_correction_sizer;
  const ProfilerEntry tle(profiler_, "onLidar.3d.read_bend");
  if (!sizer) {
    return;
  }
  const auto & pose = state_.last_lidar_pose.mean;
  // Without rings, there is no common error of the elevations to look for:
  const double axis =
    state_.lidar_has_rings.value_or(false)
      ? pose.rotateVector(sf.getObservationByIndex(0)->getSensorPose().rotateVector({0, 0, 1.0})).z
      : 0.0;
  if (!state_.bend_meter.addPose(
        mrpt::Clock::toDouble(scanTime), pose,
        RayCorrectionSizer::asBendCorrection(state_.ray_correction, axis))) {
    return;
  }
  const auto & tracker = *state_.ray_correction_tracker;
  sizer->update(state_.bend_meter, tracker.correction(), tracker.isConfirmed(), axis);
  if (state_.ray_correction_log) {
    *state_.ray_correction_log << "# gravity " << sizer->asString(tracker.correction()) << "\n"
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
    MRPT_LOG_INFO_STREAM(
      "Run totals: ray_correction gravity "
      << state_.ray_correction_sizer->asString(state_.ray_correction_tracker->correction()));
  }
  if (state_.ray_correction_tracker) {
    for (const auto & line : state_.ray_correction_tracker->summary()) {
      MRPT_LOG_INFO_STREAM("Run totals: ray_correction " << line);
    }
  }
}

}  // namespace mola
