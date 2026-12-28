/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 Closed-source licenses available upon request, for this odometry package
 alone or in combination with the complete SLAM system.
*/

/**
 * @file   LidarOdometry_SearchAfterGap.cpp
 * @brief  Search of a scan in the local map after a gap in the scans
 * @author Jose Luis Blanco Claraco
 * @date   Dec 27, 2026
 */

// This module:
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_relocalization/relocalization.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/poses/CPose3D.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>
#include <vector>

namespace
{
using mrpt::math::TPose3D;
using mrpt::math::TVector3D;

/// The points of a layer or, without a layer of that name, those of the first one that has any.
const mrpt::maps::CPointsMap * points_of_layer(
  const mp2p_icp::metric_map_t & m, const std::string & layer)
{
  if (const auto it = m.layers.find(layer); it != m.layers.end()) {
    return mrpt::maps::asPointsMap(*it->second);
  }
  for (const auto & [name, anyLayer] : m.layers) {
    const auto * points = mrpt::maps::asPointsMap(*anyLayer);
    if (points && !points->empty()) {
      return points;
    }
  }
  return nullptr;
}
#if defined(MOLA_RELOCALIZATION_HAS_SCAN_SEARCH)
/// What is known of the pose of a scan after a gap
struct PoseAfterGap
{
  /// The last pose, with the attitude after the gap as far as it is known
  TPose3D still;
  TVector3D motion{0, 0, 0};  //!< [m] Since the last pose, at the velocity before the gap
  double halfYaw = M_PI;      //!< [rad] Uncertainty of its yaw

  /// Another likely value of its pitch and roll, if any
  struct Tilt
  {
    double pitch = 0;
    double roll = 0;
  };
  std::optional<Tilt> otherTilt;

  TPose3D moved(double factor) const
  {
    auto p = still;
    p.x += factor * motion.x;
    p.y += factor * motion.y;
    p.z += factor * motion.z;
    return p;
  }
};

/// Mean velocity in the last part of a path; zero if it can't be told.
TVector3D last_velocity(const mrpt::poses::CPose3DInterpolator & path)
{
  constexpr double WINDOW = 0.5;  // [s]
  if (path.size() < 2) {
    return {0, 0, 0};
  }
  const auto last = path.rbegin();
  auto first = std::next(last);
  while (std::next(first) != path.rend() &&
         mrpt::system::timeDifference(first->first, last->first) < WINDOW) {
    ++first;
  }
  const double dt = mrpt::system::timeDifference(first->first, last->first);
  if (dt <= 0 || dt > 2 * WINDOW) {
    return {0, 0, 0};
  }
  return (last->second.translation() - first->second.translation()) * (1.0 / dt);
}
#endif
}  // namespace

namespace mola
{
std::optional<double> LidarOdometry::gapToSearchAfter(const double scanTime) const
{
  const auto & gs = params_.initial_localization.global_search;
  if (
    !gs.after_gap || !state_.last_lidar_pose_stamp || !state_.local_map ||
    state_.step_counter_post_relocalization > 0) {
    return {};
  }
  const double gap = scanTime - *state_.last_lidar_pose_stamp;
  if (gap <= gs.after_gap_min_time) {
    return {};
  }
  return gap;
}

bool LidarOdometry::isPartialScanAfterGap(
  const mp2p_icp::metric_map_t & observation, const bool afterGap)
{
  constexpr double MIN_SHARE = 0.5;       // of the usual number of points
  constexpr int MAX_CONSECUTIVE = 3;      // the scene may have changed, too
  constexpr double AVERAGE_KEEPS = 0.95;  // running average, per scan

  const auto * points = points_of_layer(observation, params_.observation_radius_layer);
  const double n = points ? static_cast<double>(points->size()) : 0;
  auto & usual = state_.usual_scan_points;

  if (afterGap && n < MIN_SHARE * usual && state_.partial_scans_after_gap < MAX_CONSECUTIVE) {
    state_.partial_scans_after_gap++;
    MRPT_LOG_INFO_FMT("Partial scan after a gap (%.0f points, usually %.0f): not used.", n, usual);
    return true;
  }
  state_.partial_scans_after_gap = 0;
  usual = usual > 0 ? AVERAGE_KEEPS * usual + (1.0 - AVERAGE_KEEPS) * n : n;
  return false;
}

std::optional<mrpt::math::TPose3D> LidarOdometry::searchPoseAfterGap(
  const mp2p_icp::metric_map_t & observation, const double scanTime, const double gap)
{
#if defined(MOLA_RELOCALIZATION_HAS_SCAN_SEARCH)
  const auto & gs = params_.initial_localization.global_search;
  const double tLast = scanTime - gap;

  PoseAfterGap guess;
  guess.still = state_.last_lidar_pose.mean.asTPose();
  guess.motion = last_velocity(state_.estimated_trajectory) * gap;

  // The attitude after the gap: from the gyroscope, if its readings go on. Otherwise, only roll and
  // pitch, from the accelerometer. In motion its error may be larger than the change of tilt, so
  // both are tried, the most likely one first.
  constexpr double MARGIN_YAW_DEG = 10.0;
  {
    constexpr double TILT_WINDOW = 0.3;          // [s]
    constexpr size_t TILT_MIN_SAMPLES = 5;       //
    constexpr double TILT_MIN_CHANGE_DEG = 3.0;  // to try both
    constexpr double TILT_MAX_ERROR_DEG = 10.0;  // of the accelerometer, in motion

    // Until the clocks are checked, not if a delay between them could exceed the margin:
    const auto verdict = params_.gyro_rotation_prior.enabled ? gyroRotationPriorVerdict()
                                                             : GyroClockCheck::Verdict::SharedClock;
    const bool wrongClock =
      verdict == GyroClockCheck::Verdict::WrongClock ||
      (verdict == GyroClockCheck::Verdict::Undecided &&
       gyroRotationDependsOnClock(tLast, scanTime, mrpt::DEG2RAD(MARGIN_YAW_DEG)));

    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    const auto R0 = gyroAttitudeAtLocked(tLast, state_.gyro_attitude);
    const auto R1 = gyroAttitudeAtLocked(scanTime, state_.gyro_attitude);
    // (Constant readings are not those of a working gyroscope)
    const auto & gyro = state_.gyro_attitude;
    const bool working = std::any_of(
      gyro.begin(), gyro.end(), [&](const auto & g) { return (g.w - gyro.front().w).norm() > 0; });
    if (R0 && R1 && working && !wrongClock) {
      mrpt::poses::CPose3D p(guess.still);
      p.setRotationMatrix(mrpt::math::CMatrixDouble33(
        p.getRotationMatrix().asEigen() * R0->asEigen().transpose() * R1->asEigen()));
      guess.still = p.asTPose();
      guess.halfYaw =
        mrpt::DEG2RAD(MARGIN_YAW_DEG + params_.gyro_rotation_prior.sigma_deg_per_s * gap);
    } else {
      guess.halfYaw =
        std::min(M_PI, mrpt::DEG2RAD(MARGIN_YAW_DEG + gs.after_gap_max_yaw_rate_deg * gap));

      TVector3D sum(0, 0, 0);
      size_t n = 0;
      const auto & buf = state_.recent_specific_force;
      for (auto it = buf.rbegin(); it != buf.rend(); ++it) {
        if (it->stamp < buf.back().stamp - TILT_WINDOW || it->stamp < tLast + 0.5 * gap) {
          break;
        }
        sum += it->f;
        n++;
      }
      if (n >= TILT_MIN_SAMPLES && sum.norm() > 0) {
        const auto up = sum.unitarize();
        const auto lastUp = mrpt::poses::CPose3D(guess.still).inverseRotateVector({0, 0, 1});
        const double change = mrpt::RAD2DEG(
          std::acos(std::clamp(up.x * lastUp.x + up.y * lastUp.y + up.z * lastUp.z, -1.0, 1.0)));
        PoseAfterGap::Tilt tilt;
        tilt.pitch = std::asin(std::clamp(-up.x, -1.0, 1.0));
        tilt.roll = std::atan2(up.y, up.z);
        if (change > TILT_MAX_ERROR_DEG) {
          std::swap(guess.still.pitch, tilt.pitch);
          std::swap(guess.still.roll, tilt.roll);
        }
        if (change > TILT_MIN_CHANGE_DEG) {
          guess.otherTilt = tilt;
        }
      }
    }
  }

  // The region: from standing still to 1.5 times the motion before the gap, plus what the platform
  // may speed up meanwhile.
  constexpr double MAX_FACTOR = 1.5;
  constexpr double MARGIN_XY = 0.75;  // [m]
  constexpr double MARGIN_Z = 1.0;    // [m]
  const auto center = guess.moved(0.5 * MAX_FACTOR);

  mola::ScanSearchParameters region;
  region.half_xy = 0.5 * MAX_FACTOR * std::hypot(guess.motion.x, guess.motion.y) + MARGIN_XY +
                   gs.after_gap_speed_change * gap;
  region.half_z = 0.5 * MAX_FACTOR * std::abs(guess.motion.z) + MARGIN_Z;
  region.half_yaw = guess.halfYaw;

  // With places alike, those that need a lower change of speed are more likely. This is what a
  // change of 1 m/s takes from the overlap, and from the quality of the registration:
  constexpr double OVERLAP_LOSS = 0.06;
  constexpr double QUALITY_LOSS = 0.03;
  const auto sameMotion = guess.moved(1.0).translation();
  region.expected_position = sameMotion;
  region.loss_per_meter = OVERLAP_LOSS / gap;

  if (region.half_xy > gs.after_gap_max_half_width_xy) {
    MRPT_LOG_WARN_FMT(
      "Search after a gap of %.2f s: not done, +-%.1f m is too large a region.", gap,
      region.half_xy);
    return {};
  }

  // Coarse stage: overlap of the scan with the map
  const double t0 = mrpt::Clock::nowDouble();
  const auto * scan = points_of_layer(observation, params_.observation_radius_layer);
  if (!scan) {
    MRPT_LOG_WARN("Search after a gap: there is no layer of points in the scan.");
    return {};
  }
  std::vector<mola::ScanSearchResult> places;
  {
    // Some layers build their view as points on demand, also from the threads
    // that show or publish the map:
    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
    std::vector<const mrpt::maps::CPointsMap *> mapPoints;
    for (const auto & [name, layer] : state_.local_map->layers) {
      if (const auto * points = mrpt::maps::asPointsMap(*layer)) {
        mapPoints.push_back(points);
      }
    }
    places = mola::search_scan_in_map(mapPoints, *scan, center, region);
  }
  const double t1 = mrpt::Clock::nowDouble();

  // Starts of the registration: the best places, and the likely poses
  std::vector<TPose3D> starts;
  constexpr size_t MAX_PLACES_WITH_OTHER_TILT = 4;
  for (size_t i = 0; i < places.size(); i++) {
    starts.push_back(places[i].pose);
    if (guess.otherTilt && i < MAX_PLACES_WITH_OTHER_TILT) {
      auto p = places[i].pose;
      p.pitch = guess.otherTilt->pitch;
      p.roll = guess.otherTilt->roll;
      starts.push_back(p);
    }
  }
  starts.push_back(guess.still);
  starts.push_back(guess.moved(1.0));

  // The variables of the pipelines, with the matching thresholds of the search:
  const auto mainVariables = [this]() {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    return state_.parameter_source.getVariableValues();
  }();
  for (const auto & [source, threshold] :
       {std::pair{state_.global_search_param_source.get(), gs.icp_threshold},
        {state_.global_search_refine_param_source.get(), gs.refine_icp_threshold}}) {
    for (const auto & [name, value] : mainVariables) {
      source->updateVariable(name, value);
    }
    source->updateVariable("ADAPTIVE_THRESHOLD_SIGMA", threshold);
  }

  std::vector<mola::RelocalizationICP_SE2::Candidate> candidates;
  for (const auto & start : starts) {
    if (shutdown_cleanup_done_.load()) {
      return {};
    }
    mp2p_icp::Results r;
    state_.global_search_icp->align(
      observation, *state_.local_map, start, state_.global_search_icp_params, r);
    candidates.push_back({r.optimal_tf.mean.asTPose(), r.quality, start});
  }

  // Tell the hypotheses apart with a stricter ICP, which needs more iterations from here:
  mola::CandidateSelectionParameters sp;
  sp.same_mode_max_distance = gs.same_mode_max_distance;
  sp.same_mode_max_yaw = mrpt::DEG2RAD(gs.same_mode_max_yaw_deg);
  sp.min_quality_margin = gs.min_quality_margin;
  auto refineParams = state_.global_search_icp_params;
  refineParams.maxIterations =
    std::max(refineParams.maxIterations, params_.max_icp_iterations_without_motion_model);
  auto refined = mola::refine_relocalization_candidates(
    candidates, observation, *state_.local_map, *state_.global_search_refine_icp, refineParams, sp);
  const auto loss = [&](const TPose3D & p) {
    return QUALITY_LOSS / gap * (p.translation() - sameMotion).norm();
  };
  for (auto & c : refined) {
    c.quality -= loss(c.pose);
  }
  const auto sel = mola::select_relocalization_candidate(refined, sp);

  // The best one is used even if there is another one almost as good (in repetitive scenes): it is
  // right more often than any guess without the map.
  constexpr double MIN_QUALITY = 0.4;
  const double quality = sel.best ? sel.best->quality + loss(sel.best->pose) : 0.0;
  const bool accepted = quality >= MIN_QUALITY;

  MRPT_LOG_INFO_FMT(
    "Search after a gap of %.2f s (+-%.1f m, +-%.0f deg): %zu guesses in %.2f s, %zu hypotheses "
    "(%.2f s): best quality %.3f at %s, runner-up %.3f at %s. Last pose: %s. Used: %s.",
    gap, region.half_xy, mrpt::RAD2DEG(region.half_yaw), starts.size(), t1 - t0, sel.mode_count,
    mrpt::Clock::nowDouble() - t1, quality, sel.best ? sel.best->pose.asString().c_str() : "-",
    sel.runner_up ? sel.runner_up->quality : 0.0,
    sel.runner_up ? sel.runner_up->pose.asString().c_str() : "-", guess.still.asString().c_str(),
    !accepted ? "no" : (sel.unambiguous ? "yes" : "yes, ambiguous"));

  // Without a good place, the same motion as before is a better start than the last pose:
  return accepted ? sel.best->pose : guess.moved(1.0);
#else
  // (Refused at initialization)
  (void)observation;
  (void)scanTime;
  (void)gap;
  return {};
#endif
}

}  // namespace mola
