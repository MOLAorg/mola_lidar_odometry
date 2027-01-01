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
 * @file   LidarOdometry.cpp
 * @brief  Main C++ class exposing LIDAR odometry
 * @author Jose Luis Blanco Claraco
 * @date   Sep 16, 2023
 */

// This module:
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_lidar_odometry/PoseHistory.h>
#include <mola_relocalization/relocalization.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/poses/CPose3D.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace mola
{
namespace
{
// Height of the ground around `center`: a low percentile of the z of the
// points of all layers with points within `radius` (horizontal distance),
// rotated by R. Empty if there are too few points.
std::optional<double> ground_height(
  const mp2p_icp::metric_map_t & m, const mrpt::math::TPoint2D & center, double radius,
  const mrpt::math::CMatrixDouble33 & R)
{
  std::vector<double> zs;
  for (const auto & [name, layer] : m.layers) {
    // Points maps, or any other map with a points view (e.g. keyframe maps):
    const auto * pts = mrpt::maps::asPointsMap(*layer);
    if (!pts) {
      continue;
    }
    const auto & xs = pts->getPointsBufferRef_x();
    const auto & ys = pts->getPointsBufferRef_y();
    const auto & zz = pts->getPointsBufferRef_z();
    for (size_t i = 0; i < xs.size(); i++) {
      if (!std::isfinite(xs[i]) || !std::isfinite(ys[i]) || !std::isfinite(zz[i])) {
        continue;
      }
      const double x = R(0, 0) * xs[i] + R(0, 1) * ys[i] + R(0, 2) * zz[i];
      const double y = R(1, 0) * xs[i] + R(1, 1) * ys[i] + R(1, 2) * zz[i];
      if (std::hypot(x - center.x, y - center.y) > radius) {
        continue;
      }
      zs.push_back(R(2, 0) * xs[i] + R(2, 1) * ys[i] + R(2, 2) * zz[i]);
    }
  }
  constexpr size_t kMinPoints = 20;
  if (zs.size() < kMinPoints) {
    return {};
  }
  // Not the minimum, which a few noisy points below the ground would set:
  const auto low = zs.begin() + zs.size() / 10;
  std::nth_element(zs.begin(), low, zs.end());
  return *low;
}

// Region searched around a prior with this covariance, and its number of
// initial guesses, counted as mola::RelocalizationICP_SE2 builds its lattice.
struct SearchRegion
{
  double half_xy = 0;   // [m]
  double half_yaw = 0;  // [rad]
  size_t initial_guesses = 0;
};

template <class GlobalSearchParams>
SearchRegion search_region(const mrpt::math::CMatrixDouble66 & cov, const GlobalSearchParams & gs)
{
  SearchRegion r;
  const double xySigma = std::sqrt(std::max(cov(0, 0), cov(1, 1)));
  r.half_xy = std::clamp(gs.sigma_factor * xySigma, gs.min_half_width_xy, gs.max_half_width_xy);
  const double yawRange =
    std::max(gs.sigma_factor * std::sqrt(cov(3, 3)), mrpt::DEG2RAD(gs.min_half_width_yaw_deg));
  r.half_yaw = yawRange > mrpt::DEG2RAD(gs.icp_basin_yaw_deg) ? std::min(yawRange, M_PI) : 0.0;

  const auto nXY = static_cast<size_t>(std::floor(2 * r.half_xy / gs.resolution_xy + 1e-6)) + 1;
  const double resYaw = mrpt::DEG2RAD(gs.resolution_yaw_deg);
  size_t nYaw = 0;
  if (2 * r.half_yaw >= 2 * M_PI - 1e-6) {
    nYaw = static_cast<size_t>(std::ceil(2 * M_PI / resYaw - 1e-6));
  } else {
    nYaw = static_cast<size_t>(std::floor(2 * r.half_yaw / resYaw + 1e-6)) + 1;
  }
  r.initial_guesses = nXY * nXY * nYaw;
  return r;
}

/// Angle [rad] between the vertical axes of two attitudes given by pitch and roll.
template <class Calibration>
double angleBetweenVerticals(const Calibration & a, const Calibration & b)
{
  const auto upInVehicle = [](const Calibration & c) {
    return mrpt::poses::CPose3D(0, 0, 0, 0, c.pitch, c.roll).inverseRotateVector({0, 0, 1});
  };
  const auto ua = upInVehicle(a);
  const auto ub = upInVehicle(b);
  return std::acos(std::clamp(ua.x * ub.x + ua.y * ub.y + ua.z * ub.z, -1.0, 1.0));
}
}  // namespace

void LidarOdometry::handleInitialLocalizationDoInitFromPose(
  const mrpt::poses::CPose3DPDFGaussian & initPose, bool resetStateEstimator,
  const std::optional<mrpt::Clock::time_point> & stamp)
{
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
  // The pose chain the rebuild reference and recent scans belong to ends here:
  invalidateLocalMapRebuild();
#endif
  if (resetStateEstimator) {
    ASSERT_(state_.navstate_fuse);
    resetNavState();  // needed after a re-localization to forget the past

    // Fake an evolution to be able to have an initial velocity estimation:
    // Use a tiny time step to let the filter remain with a large uncertainty about twist:
    ASSERT_(stamp.has_value() || state_.last_obs_timestamp.has_value());
    const double t = mrpt::Clock::toDouble(stamp ? *stamp : *state_.last_obs_timestamp);
    const auto t1 = mrpt::Clock::fromDouble(t - 2e-3);
    const auto t2 = mrpt::Clock::fromDouble(t - 1e-3);
    state_.navstate_fuse->fuse_pose(t1, initPose, params_.frameForStateEstimator());
    state_.navstate_fuse->fuse_pose(t2, initPose, params_.frameForStateEstimator());

    // Also skip fusing the next few ICP corrections into the state estimator
    // (same safeguard used by relocalize_near_pose_pdf()/relocalize_from_gnss()):
    // the very first ICP correction after this reset is only a tiny "dt" away
    // from the fake evolution above, so dividing its position delta by that
    // dt can produce a huge, spurious velocity. Skipping a few steps lets ICP
    // re-converge on a stable pose before velocity is derived again.
    state_.step_counter_post_relocalization = std::max(
      params_.initial_localization.additional_uncertainty_after_reloc_how_many_timesteps,
      params_.initial_localization.additional_map_freeze_after_reloc_how_many_timesteps);
  }

  // also, keep it as the last pose for subsequent ICP runs:
  state_.last_lidar_pose = initPose;
  state_.last_lidar_pose_stamp.reset();
  state_.prior_innovation_anchor = initPose;
  state_.prior_innovation_anchor_stamp.reset();
  state_.last_registered_lidar_pose = initPose.mean;
  state_.last_registered_lidar_pose_stamp.reset();
  state_.initial_pose = initPose.mean;
}

void LidarOdometry::createImuInitializer_locked()
{
  const auto & il = params_.initial_localization;

  state_.imu_initializer = mola::imu::ImuInitialCalibrator();
  auto & ip = state_.imu_initializer->parameters;

  ip.max_samples_age = il.imu_initial_calibration_max_age;
  ip.required_samples = il.imu_initial_calibration_sample_count;
  ip.use_imu_orientation = il.use_imu_orientation;

  if (il.imu_initial_calibration_legacy_mode) {
    MRPT_LOG_WARN_FMT(
      "initial_localization.imu_initial_calibration_sample_count is deprecated: it ties the "
      "averaging time to the IMU rate (%u samples is %.2f s at 400 Hz but %.2f s at 100 Hz) "
      "and cannot be reached at all below ~%.0f Hz within "
      "imu_initial_calibration_max_age=%.1f s. Use "
      "imu_initial_calibration_window_seconds instead.",
      static_cast<unsigned>(il.imu_initial_calibration_sample_count),
      il.imu_initial_calibration_sample_count / 400.0,
      il.imu_initial_calibration_sample_count / 100.0,
      il.imu_initial_calibration_sample_count / il.imu_initial_calibration_max_age,
      il.imu_initial_calibration_max_age);
  } else {
    ip.window_seconds = il.imu_initial_calibration_window_seconds;
    ip.required_samples = il.imu_initial_calibration_min_samples;
    ip.max_direction_dispersion = mrpt::DEG2RAD(il.imu_initial_calibration_max_dispersion_deg);
    ip.dispersion_timeout = il.imu_initial_calibration_dispersion_timeout;
  }
}

void LidarOdometry::handleInitialLocalization()
{
  auto & il = params_.initial_localization;

  const auto startAtFixedPose = [&]() {
    mrpt::poses::CPose3DPDFGaussian initPose;
    initPose.mean = mrpt::poses::CPose3D(il.fixed_initial_pose);
    if (!il.initial_pose_cov) {
      initPose.cov.setDiagonal(1e-12);
    } else {
      initPose.cov = *il.initial_pose_cov;
    }

    handleInitialLocalizationDoInitFromPose(initPose, true);
    doRemoveCloudsWithDecay();

    MRPT_LOG_INFO_STREAM("Initial re-localization done with pose: " << initPose.mean);

    state_.initial_localization_done = true;
  };

  auto method = il.method;
  const bool isAuto = method == InitLocalization::Auto;
  if (isAuto) {
    if (!state_.auto_initial_localization) {
      const bool levelWithImu = latest_imu_time_.load() > 0 && !state_.map_has_been_loaded &&
                                il.fixed_initial_pose.pitch == 0 && il.fixed_initial_pose.roll == 0;
      state_.auto_initial_localization =
        levelWithImu ? InitLocalization::PitchAndRollFromIMU : InitLocalization::FixedPose;
    }
    method = *state_.auto_initial_localization;
  }

  switch (method) {
      // FIXED POSE INITIALIZATION
      // ------------------------------
    case mola::InitLocalization::FixedPose: {
      {
        auto lckImu = mrpt::lockHelper(imu_state_mtx_);
        state_.imu_initializer.reset();  // in case of InitLocalization::Auto
      }
      startAtFixedPose();
    } break;

      // INITIALIZATION FROM STATE ESTIMATOR (GNSS, ETC.)
      // ---------------------------------------------------
    case mola::InitLocalization::FromStateEstimator: {
      handleInitialLocalizationStateEstimation();
    } break;

      // INITIALIZATION FROM IMU FOR PITCH & ROLL ONLY
      // ---------------------------------------------------
    case mola::InitLocalization::PitchAndRollFromIMU: {
      // imu_initializer is created here but fed from the LiDAR worker thread:
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);

      if (!state_.imu_initializer) {
        createImuInitializer_locked();
      }

      const auto imuReadiness = state_.imu_initializer->readiness();
      const bool imuIsReady = imuReadiness.ready;

      // Already collected enough samples?
      if (imuIsReady) {
        // Get the average pitch & roll:
        auto imu_calib_opt = state_.imu_initializer->getCalibration();
        ASSERT_(imu_calib_opt);

        // Whether pitch and roll came from the IMU's own orientation:
        bool fromOrientation = false;
        if (il.use_imu_orientation) {
          auto accelOnly = *state_.imu_initializer;
          accelOnly.parameters.use_imu_orientation = false;
          const auto c = accelOnly.getCalibration();
          fromOrientation =
            c && (c->pitch != imu_calib_opt->pitch || c->roll != imu_calib_opt->roll);

          // Some IMUs give it in a world whose z axis points down, or a constant
          // one. Unless the user asked for it, do not start upside down:
          constexpr double MAX_DISAGREEMENT = mrpt::DEG2RAD(30.0);
          if (
            isAuto && fromOrientation &&
            angleBetweenVerticals(*c, *imu_calib_opt) > MAX_DISAGREEMENT) {
            MRPT_LOG_WARN_FMT(
              "The orientation given by the IMU is %.0f deg off its accelerometer: taking the "
              "initial pitch and roll from the latter.",
              mrpt::RAD2DEG(angleBetweenVerticals(*c, *imu_calib_opt)));
            imu_calib_opt = c;
            fromOrientation = false;
          }
        }

        MRPT_LOG_INFO_FMT(
          "IMU initial attitude averaged over %.3f s (%zu samples, dispersion %.2f deg)%s",
          imuReadiness.span, imuReadiness.samples,
          mrpt::RAD2DEG(imuReadiness.dispersion.value_or(0.0)),
          imuReadiness.timed_out ? ", accepted on gate timeout: the platform never became still, "
                                   "so this attitude includes its motion"
                                 : "");

        MRPT_LOG_INFO_STREAM("IMU automatic calibration done: " << imu_calib_opt->asString());

        // Overwrite pitch & roll from the IMU, keeping the configured x/y/z/yaw prior:
        il.fixed_initial_pose.pitch = imu_calib_opt->pitch;
        il.fixed_initial_pose.roll = imu_calib_opt->roll;

        MRPT_LOG_INFO_STREAM(
          "Initial re-localization done from IMU pitch/roll with pose: "
          << il.fixed_initial_pose.asString());

        mrpt::poses::CPose3DPDFGaussian initPose;
        initPose.mean = mrpt::poses::CPose3D(il.fixed_initial_pose);
        initPose.cov.setDiagonal(1e-12);
        handleInitialLocalizationDoInitFromPose(initPose, true);
        doRemoveCloudsWithDecay();

        // Only wipe the local map / simplemap if no preexisting map is
        // loaded (from start-up config, or via a runtime map_load() service
        // call): otherwise this would discard a map inherited from a
        // previous mapping session (multisession/multi-robot mapping).
        if (!state_.map_has_been_loaded) {
          {
            auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
            state_.local_map->clear();
          }
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
          invalidateLocalMapRebuild();
#endif
          ASSERT_(state_.local_map->empty());
          {
            auto lckSM = mrpt::lockHelper(state_simplemap_mtx_);
            state_.reconstructed_simplemap.clear();
          }
        }

        state_.initial_localization_done = true;

        // The average above assumed a still platform. Measure, over the first
        // seconds of odometry, what it actually leveled (see checkInitialLevel()),
        // unless pitch and roll came from the IMU's own orientation: that one is
        // not an accelerometer average, and the check would read the
        // accelerometer bias as tilt.
        if (il.imu_initial_calibration_check_seconds > 0 && !state_.map_has_been_loaded) {
          if (fromOrientation) {
            MRPT_LOG_INFO(
              "Initial leveling check skipped: pitch and roll came from the IMU's own "
              "orientation.");
          } else {
            state_.initial_level_check.emplace();
          }
        }
        state_.imu_initializer.reset();  // no longer needed

      } else if (const double waited = mrpt::system::timeDifference(
                   *state_.first_ever_timestamp, *state_.last_obs_timestamp);
                 imuReadiness.samples == 0 &&
                 ((il.imu_initial_calibration_no_imu_timeout > 0 && pending_imu_.size() == 0 &&
                   waited > il.imu_initial_calibration_no_imu_timeout) ||
                  // An IMU without accelerometer, if the choice was not the user's:
                  (isAuto && pending_imu_.consumed_any() && waited > il.auto_wait_for_imu))) {
        MRPT_LOG_WARN_FMT(
          "No IMU samples %.1f s after the first LiDAR scan: starting without the initial pitch & "
          "roll from the IMU.",
          waited);
        startAtFixedPose();
        state_.imu_initializer.reset();  // no longer needed
      } else {
        MRPT_LOG_THROTTLE_INFO_FMT(
          5.0,
          "Waiting to initialize pitch & roll from the IMU: %s (%zu samples spanning %.3f s, "
          "dispersion %.2f deg, %.1f s elapsed)",
          imuReadiness.reason.c_str(), imuReadiness.samples, imuReadiness.span,
          mrpt::RAD2DEG(imuReadiness.dispersion.value_or(0.0)), imuReadiness.elapsed);
      }
    } break;

    default:
      THROW_EXCEPTION("Unknown value for initial_localization.method");
  };
}

void LidarOdometry::checkInitialLevel(double timestamp, const mrpt::poses::CPose3D & pose)
{
  // Caller holds state_mtx_; the check is fed by the IMU thread too:
  auto lckImu = mrpt::lockHelper(imu_state_mtx_);

  auto & chk = state_.initial_level_check;
  if (!chk) {
    return;
  }
  const auto & il = params_.initial_localization;
  chk->add_pose(timestamp, pose);
  if (chk->span() < il.imu_initial_calibration_check_seconds) {
    return;
  }
  const auto r = chk->estimate();
  chk.reset();  // one decision per session

  if (!r) {
    MRPT_LOG_WARN(
      "Initial leveling check: too few IMU readings along the odometry poses; the map frame is "
      "left as it is.");
    return;
  }

  const double tiltDeg = mrpt::RAD2DEG(r->tilt);
  const double gNorm = r->gravity_in_map.norm();
  MRPT_LOG_INFO_FMT(
    "Initial leveling check: the map frame is tilted %.2f deg (fitted gravity [%.3f %.3f %.3f], "
    "norm %.3f vs mean specific force %.3f m/s^2, residual %.3f m, %zu poses over %.2f s)",
    tiltDeg, r->gravity_in_map.x, r->gravity_in_map.y, r->gravity_in_map.z, gNorm,
    r->mean_specific_force, r->residual_rms, r->poses, r->span);

  // The fit must explain the odometry with a gravity of the magnitude the
  // accelerometer reads: otherwise the readings, their units or the poses are
  // not what this check assumes, and its tilt means nothing.
  // The magnitude must also be gravity's: readings in units of g fit a
  // gravity of ~1 that the first test alone does not catch.
  constexpr double NOMINAL_GRAVITY = 9.81;  // [m/s^2]
  constexpr double MAX_RELATIVE_GRAVITY_MISMATCH = 0.05;
  constexpr double MAX_RESIDUAL_RMS = 0.10;  // [m]
  constexpr double MAX_PLAUSIBLE_TILT_DEG = 45.0;
  if (
    !(std::abs(gNorm - r->mean_specific_force) <=
      MAX_RELATIVE_GRAVITY_MISMATCH * r->mean_specific_force) ||
    !(std::abs(gNorm - NOMINAL_GRAVITY) <= 2 * MAX_RELATIVE_GRAVITY_MISMATCH * NOMINAL_GRAVITY) ||
    !(r->residual_rms <= MAX_RESIDUAL_RMS) || !(tiltDeg <= MAX_PLAUSIBLE_TILT_DEG)) {
    MRPT_LOG_WARN(
      "Initial leveling check: the fit is not consistent with the accelerometer; the map frame "
      "is left as it is.");
    return;
  }

  if (tiltDeg < il.imu_initial_calibration_check_min_tilt_deg) {
    return;
  }

  // Same conditions as any other change of the map frame:
  auto & mg = state_.map_gravity;
  if (
    mg.relevel_decided || state_.map_has_been_loaded || state_.external_georef.has_value() ||
    (state_.local_map && state_.local_map->georeferencing.has_value())) {
    MRPT_LOG_WARN(
      "Initial leveling check: the map frame is already re-leveled, loaded or geo-referenced; it "
      "is left as it is.");
    return;
  }

  mg.relevel_decided = true;
  mg.pending_relevel = mrpt::poses::CPose3D::FromRotationAndTranslation(
    mola::imu::MapGravityEstimator::correction_from_gravity(r->gravity_in_map),
    mrpt::math::TVector3D(0, 0, 0));
}

void LidarOdometry::onExternalMapUpdate(const MapSourceBase::MapUpdate & mu)
{
  // We're interested in geo-referencing updates
  if (!mu.georeferencing.has_value()) {
    return;
  }

  // Not state_mtx_: this may be called back from within a call into the
  // estimator made with state_mtx_ held. Applied before the next scan.
  {
    auto lck = mrpt::lockHelper(received_external_georef_mtx_);
    received_external_georef_ = mu.georeferencing;
  }

  MRPT_LOG_INFO_STREAM(
    "Received external geo-referencing from state estimator: "
    << "lat=" << mu.georeferencing->geo_coord.lat.getAsString()
    << ", lon=" << mu.georeferencing->geo_coord.lon.getAsString()
    << ", T_enu_to_map=" << mu.georeferencing->T_enu_to_map.mean.asString());
}

void LidarOdometry::applyReceivedExternalGeoref()
{
  {
    auto lck = mrpt::lockHelper(received_external_georef_mtx_);
    if (!received_external_georef_) {
      return;
    }
    state_.external_georef = received_external_georef_;
  }

  // If we don't have geo-ref in local map yet, set it:
  if (state_.local_map && !state_.local_map->georeferencing.has_value()) {
    state_.local_map->georeferencing.emplace();
    state_.local_map->georeferencing->geo_coord = state_.external_georef->geo_coord;
    state_.local_map->georeferencing->T_enu_to_map = state_.external_georef->T_enu_to_map;

    state_.mark_local_map_georef_as_updated();
    MRPT_LOG_INFO("Applied external geo-referencing to local map");
  }
}

void LidarOdometry::onExternalLocalizationUpdate(  // NOLINT
  const LocalizationSourceBase::LocalizationUpdate & lu)
{
  // This callback could be used for real-time monitoring of state estimator
  // convergence, but the main check happens in handleInitialLocalization()
  (void)lu;
}

void LidarOdometry::handleInitialLocalizationStateEstimation()
{
  auto & il = params_.initial_localization;

  ASSERT_(state_.navstate_fuse);

  // Track when we started waiting
  if (!state_.waiting_for_state_estimator_since) {
    state_.waiting_for_state_estimator_since = mrpt::Clock::now();
    MRPT_LOG_INFO("Waiting for state estimator to converge (GNSS+IMU fusion)...");
  }

  // Check timeout
  const double elapsed =
    mrpt::system::timeDifference(*state_.waiting_for_state_estimator_since, mrpt::Clock::now());

  const bool hasGeoref = state_.local_map->georeferencing.has_value();

  if (il.from_state_estimator_timeout > 0 && elapsed > il.from_state_estimator_timeout) {
    if (!hasGeoref) {
      // Keep waiting: a map may still be loaded at runtime (map_load service).
      MRPT_LOG_ERROR_FMT(
        "No geo-referencing after %.1f s, so the state estimator pose cannot be used yet. "
        "Load a geo-referenced map (e.g. via the map_load service), or enable geo-reference "
        "estimation in the state estimator. Still waiting.",
        il.from_state_estimator_timeout);
    } else {
      MRPT_LOG_ERROR_FMT(
        "Timeout (%.1f s) waiting for state estimator to converge. "
        "Check GNSS/IMU sensors.",
        il.from_state_estimator_timeout);
    }
    state_.waiting_for_state_estimator_since.reset();
    return;
  }

  // Check if state estimator has converged
  mrpt::poses::CPose3DPDFGaussian estimatedPose;

  // Note: state_mtx_ is already held by the caller (processLidarScan), which
  // has already applied any geo-referencing received from the estimator.
  if (!hasGeoref) {
    MRPT_LOG_THROTTLE_INFO(
      5.0,
      "Waiting for geo-referencing, from a loaded map (at start or via map_load) or from the "
      "state estimator...");
    return;  // Not ready yet
  }

  // Now check if state estimator has converged
  bool converged = state_.navstate_fuse->has_converged_localization(estimatedPose);

  // Additional covariance check with our own thresholds
  const auto & gs = il.global_search;
  bool needsGlobalSearch = false;
  if (converged) {
    const double pos_sigma_max = std::sqrt(
      std::max({estimatedPose.cov(0, 0), estimatedPose.cov(1, 1), estimatedPose.cov(2, 2)}));
    const double ori_sigma_max_deg = mrpt::RAD2DEG(std::sqrt(
      std::max({estimatedPose.cov(3, 3), estimatedPose.cov(4, 4), estimatedPose.cov(5, 5)})));

    // Nothing to search in without a map: initialize directly from the estimator.
    if (gs.enabled && state_.local_map && !state_.local_map->empty()) {
      // Search if the uncertainty region may exceed ICP's convergence basin:
      const double xySigma = std::sqrt(std::max(estimatedPose.cov(0, 0), estimatedPose.cov(1, 1)));
      const double yawSigmaDeg = mrpt::RAD2DEG(std::sqrt(estimatedPose.cov(3, 3)));
      needsGlobalSearch =
        std::max(gs.sigma_factor * xySigma, gs.min_half_width_xy) > gs.icp_basin_xy ||
        std::max(gs.sigma_factor * yawSigmaDeg, gs.min_half_width_yaw_deg) > gs.icp_basin_yaw_deg;
    }

    if (needsGlobalSearch) {
      if (pos_sigma_max > gs.max_position_sigma) {
        converged = false;
        MRPT_LOG_THROTTLE_DEBUG_FMT(
          5.0, "State estimator converged but too uncertain to search around: pos_sigma=%.3f m",
          pos_sigma_max);
      }
    } else if (
      pos_sigma_max > il.from_state_estimator_max_position_sigma ||
      ori_sigma_max_deg > il.from_state_estimator_max_orientation_sigma_deg) {
      converged = false;
      MRPT_LOG_THROTTLE_DEBUG_FMT(
        5.0,
        "State estimator converged but uncertainty too high: "
        "pos_sigma=%.3f m (max=%.3f), ori_sigma=%.2f deg (max=%.2f)",
        pos_sigma_max, il.from_state_estimator_max_position_sigma, ori_sigma_max_deg,
        il.from_state_estimator_max_orientation_sigma_deg);
    }
  }

  if (!converged) {
    MRPT_LOG_THROTTLE_INFO_FMT(
      5.0, "Waiting for state estimator to converge (elapsed: %.1f s)...", elapsed);
    return;  // Not ready yet
  }

  // State estimator has converged - initialize!
  MRPT_LOG_INFO_STREAM(
    "State estimator converged after "
    << elapsed
    << " s. "
       "Initializing LiDAR odometry with pose: "
    << estimatedPose.mean << " (sigmas: " << std::sqrt(estimatedPose.cov(0, 0)) << ", "
    << std::sqrt(estimatedPose.cov(1, 1)) << ", " << std::sqrt(estimatedPose.cov(2, 2)) << " m)");

  if (needsGlobalSearch) {
    // The next scan, once filtered, is matched against the map around this
    // pose (see doGlobalSearchForInitialPose()):
    state_.global_search_prior = estimatedPose;
    state_.last_global_search_attempt.reset();
    MRPT_LOG_INFO("Its uncertainty may exceed ICP's convergence basin: searching around it.");
  } else {
    handleInitialLocalizationDoInitFromPose(estimatedPose, false);
  }
  doRemoveCloudsWithDecay();

  state_.initial_localization_done = true;
  state_.waiting_for_state_estimator_since.reset();

  // Auto-transition into active after convergence:
  {
    auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
    if (!state_.active) {
      state_.active = true;
      MRPT_LOG_INFO("Auto-transitioning to active mode after state estimator convergence.");
    }
  }
}

void LidarOdometry::doGlobalSearchForInitialPose(
  const mp2p_icp::metric_map_t & observation, const mrpt::Clock::time_point & scan_ref_time)
{
  const auto & gs = params_.initial_localization.global_search;
  ASSERT_(state_.global_search_prior);
  ASSERT_(state_.global_search_icp);
  ASSERT_(state_.local_map);

  // Rate limit the attempts, in sensor time (also right for offline datasets):
  ASSERT_(state_.last_obs_timestamp);
  const auto now = *state_.last_obs_timestamp;
  if (
    state_.last_global_search_attempt &&
    mrpt::system::timeDifference(*state_.last_global_search_attempt, now) < gs.retry_period) {
    return;
  }
  state_.last_global_search_attempt = now;

  // Search around the latest state estimator pose, unless it is more
  // uncertain than the prior already kept (the estimator covariance may grow
  // a lot between measurements, e.g. extrapolated with an uncertain velocity,
  // and a needlessly large search may take minutes) while its mean is still
  // within the region of the kept one (otherwise that one is stale).
  auto region = search_region(state_.global_search_prior->cov, gs);
  if (mrpt::poses::CPose3DPDFGaussian latest;
      state_.navstate_fuse->has_converged_localization(latest)) {
    const auto latestRegion = search_region(latest.cov, gs);
    const auto keptMean = state_.global_search_prior->mean.asTPose();
    const auto latestMean = latest.mean.asTPose();
    // The searched XY region is a square:
    const double keptHalfXY = std::max(region.half_xy, gs.icp_basin_xy);
    const bool outsideKept = std::abs(latestMean.x - keptMean.x) > keptHalfXY ||
                             std::abs(latestMean.y - keptMean.y) > keptHalfXY ||
                             std::abs(mrpt::math::wrapToPi(latestMean.yaw - keptMean.yaw)) >
                               std::max(region.half_yaw, mrpt::DEG2RAD(gs.icp_basin_yaw_deg));
    if (latestRegion.initial_guesses <= region.initial_guesses || outsideKept) {
      state_.global_search_prior = latest;
      region = latestRegion;
    }
  }
  const auto & prior = *state_.global_search_prior;
  const double halfXY = region.half_xy;
  const double halfYaw = region.half_yaw;

  // The search can not be interrupted by new scans: do not start one that
  // would take too long.
  if (region.initial_guesses > static_cast<size_t>(gs.max_initial_guesses)) {
    MRPT_LOG_WARN_FMT(
      "Global search around %s (+-%.2f m, +-%.1f deg) would need %zu initial guesses "
      "(max_initial_guesses=%d): waiting for a less uncertain state estimator pose.",
      prior.mean.asString().c_str(), halfXY, mrpt::RAD2DEG(halfYaw), region.initial_guesses,
      gs.max_initial_guesses);
    return;
  }
  MRPT_LOG_INFO_FMT(
    "Global search around %s (+-%.2f m, +-%.1f deg): starting, %zu initial guesses...",
    prior.mean.asString().c_str(), halfXY, mrpt::RAD2DEG(halfYaw), region.initial_guesses);

  mola::RelocalizationICP_SE2::Input in;
  in.reference_map = *state_.local_map;
  in.local_map = observation;
  in.icp_pipeline = {state_.global_search_icp};
  in.icp_parameters = state_.global_search_icp_params;
  in.icp_minimum_quality = gs.min_quality;

  // The search ICPs use the same variables as the regular one, but their own
  // matching thresholds:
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

  const auto p = prior.mean.asTPose();
  auto & lat = in.initial_guess_lattice;
  lat.corner_min = {p.x - halfXY, p.y - halfXY, p.yaw - halfYaw};
  lat.corner_max = {p.x + halfXY, p.y + halfXY, p.yaw + halfYaw};
  lat.resolution_xy = gs.resolution_xy;
  lat.resolution_phi = mrpt::DEG2RAD(gs.resolution_yaw_deg);
  lat.z = p.z;
  lat.pitch = p.pitch;
  lat.roll = p.roll;
  if (gs.z_from_map_radius > 0) {
    // The ground of the scan, with the vehicle attitude (any yaw), and that of
    // the map below the prior:
    const auto R = mrpt::poses::CPose3D::FromYawPitchRoll(0, p.pitch, p.roll).getRotationMatrix();
    const auto zScan = ground_height(observation, {0, 0}, gs.z_from_map_radius, R);
    // Some layers build their view as points on demand, also from the threads
    // that show or publish the map:
    const auto zMap = [&]() {
      auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
      return ground_height(
        *state_.local_map, {p.x, p.y}, gs.z_from_map_radius,
        mrpt::math::CMatrixDouble33::Identity());
    }();
    if (zScan && zMap) {
      lat.z = *zMap - *zScan;
      MRPT_LOG_DEBUG_FMT("Global search: z=%.2f from the map (prior z=%.2f)", lat.z, p.z);
    }
  }

#if defined(MOLA_RELOCALIZATION_HAS_ABORT)
  // Stop at shutdown, instead of keeping the process alive until the end.
  // Not destructor_called_: shutdownCleanup() first waits for the pending
  // scans, queued behind this one, and only then sets it.
  in.abort_requested = [this]() { return shutdown_cleanup_done_.load(); };
#endif

  // The odometry pose at the searched scan, taken now: a long search could
  // outlast the odometry history.
  std::optional<mrpt::poses::CPose3D> odoAtScan;
  if (!gs.motion_odometry_sensor_label.empty()) {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    odoAtScan = globalSearchOdometryAt(mrpt::Clock::toDouble(scan_ref_time));
  }

  const auto out = mola::RelocalizationICP_SE2::run(in);

#if defined(MOLA_RELOCALIZATION_HAS_ABORT)
  if (out.aborted) {
    MRPT_LOG_INFO_FMT("Global search: aborted after %.2f s.", out.time_cost);
    return;
  }
#endif

  // Shutdown may also have started during the last ICP runs: skip refining.
  if (shutdown_cleanup_done_.load()) {
    return;
  }

  mola::CandidateSelectionParameters sp;
  sp.same_mode_max_distance = gs.same_mode_max_distance;
  sp.same_mode_max_yaw = mrpt::DEG2RAD(gs.same_mode_max_yaw_deg);
  sp.min_quality_margin = gs.min_quality_margin;
  // Tell the hypotheses apart with a stricter ICP:
  const double t0 = mrpt::Clock::nowDouble();
  auto refined = mola::refine_relocalization_candidates(
    out.candidates, observation, *state_.local_map, *state_.global_search_refine_icp,
    state_.global_search_icp_params, sp);
  refined.erase(
    std::remove_if(
      refined.begin(), refined.end(),
      [&gs](const mola::RelocalizationICP_SE2::Candidate & c) {
        return c.quality < gs.min_quality;
      }),
    refined.end());
  const auto sel = mola::select_relocalization_candidate(refined, sp);

  MRPT_LOG_INFO_FMT(
    "Global search around %s (+-%.2f m, +-%.1f deg): %zu good ICP results in %zu hypotheses "
    "(%.2f s), refined: best quality %.3f, runner-up %.3f (%.2f s)",
    prior.mean.asString().c_str(), halfXY, mrpt::RAD2DEG(halfYaw), out.candidates.size(),
    refined.size(), out.time_cost, sel.best ? sel.best->quality : 0.0,
    sel.runner_up ? sel.runner_up->quality : 0.0, mrpt::Clock::nowDouble() - t0);

  if (!sel.best) {
    MRPT_LOG_WARN("Global search: no good match in the map. Will try again.");
    return;
  }
  if (!sel.unambiguous) {
    MRPT_LOG_WARN_STREAM(
      "Global search: ambiguous, " << sel.best->pose << " vs " << sel.runner_up->pose
                                   << ". Will try again.");
    return;
  }

  mrpt::poses::CPose3DPDFGaussian found;
  found.mean = mrpt::poses::CPose3D(sel.best->pose);
  found.cov.setDiagonal(std::vector<double>(
    {mrpt::square(0.1), mrpt::square(0.1), mrpt::square(0.1), mrpt::square(mrpt::DEG2RAD(2.0)),
     mrpt::square(mrpt::DEG2RAD(2.0)), mrpt::square(mrpt::DEG2RAD(2.0))}));

  // The scans that arrived during the search were dropped (drop_stale_scans),
  // and the found pose is given at the newest sensor time, so the state
  // estimator does not bridge the search time with a motion model. The
  // vehicle may have moved meanwhile: add the motion measured by a relative
  // odometry source since the searched scan, if one is configured, and the
  // next ICP corrects what remains. Not the state estimator's: before
  // localization its pose follows the absolute inputs (e.g. GNSS), whose noise
  // would be taken as motion.
  const double newestStamp = std::max(latest_obs_time_.load(), mrpt::Clock::toDouble(now));
  const double searchLag = newestStamp - mrpt::Clock::toDouble(scan_ref_time);
  std::optional<mrpt::poses::CPose2D> motion;
  if (!gs.motion_odometry_sensor_label.empty()) {
    std::optional<mrpt::poses::CPose3D> odoAtNewest;
    double odoNewestStamp = 0;
    {
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);
      // Readings around the scan may have arrived during the search:
      odoAtScan = pose_history_refreshed_at(
        state_.global_search_odometry_poses, mrpt::Clock::toDouble(scan_ref_time), odoAtScan,
        GLOBAL_SEARCH_ODOMETRY_MAX_GAP);
      // Up to its newest reading, which may be older than the newest sensor
      // time (a slower or delayed source): the motion until then is still
      // better than none.
      const auto & poses = state_.global_search_odometry_poses;
      if (!poses.empty()) {
        odoNewestStamp = std::min(newestStamp, poses.rbegin()->first);
        odoAtNewest = globalSearchOdometryAt(odoNewestStamp);
      }
    }
    if (odoAtScan && odoAtNewest) {
      // Only its planar part, as in the search, composed in SE(2) to keep the
      // found z, pitch and roll:
      motion = planar_motion(*odoAtScan, *odoAtNewest);
      if (newestStamp - odoNewestStamp > GLOBAL_SEARCH_ODOMETRY_MAX_GAP) {
        MRPT_LOG_WARN_FMT(
          "Global search: odometry '%s' ends %.2f s before the end of the search; its motion "
          "is carried only until then.",
          gs.motion_odometry_sensor_label.c_str(), newestStamp - odoNewestStamp);
      }
    } else {
      MRPT_LOG_WARN_FMT(
        "Global search: odometry '%s' does not cover the searched scan; assuming the vehicle "
        "was still.",
        gs.motion_odometry_sensor_label.c_str());
    }
  }
  if (motion) {
    const auto carried = mrpt::poses::CPose2D(found.mean) + *motion;
    MRPT_LOG_INFO_STREAM(
      "Global search: localized at " << found.mean << " at its scan time; plus the odometry "
                                     << "motion " << *motion << " in the " << searchLag
                                     << " s until the end of the search");
    found.mean.x(carried.x());
    found.mean.y(carried.y());
    found.mean.setYawPitchRoll(carried.phi(), found.mean.pitch(), found.mean.roll());
  } else {
    MRPT_LOG_INFO_STREAM(
      "Global search: localized at "
      << found.mean << " (taken as the pose " << searchLag
      << " s after its scan, at the end of the search: the vehicle is assumed still)");
    // A vehicle that moved meanwhile would start off by that motion:
    constexpr double LONG_SEARCH = 1.0;  // [s]
    if (searchLag > LONG_SEARCH && gs.motion_odometry_sensor_label.empty()) {
      MRPT_LOG_WARN_FMT(
        "Global search: the vehicle is assumed still during the %.1f s search. If it may move "
        "meanwhile, set global_search.motion_odometry_sensor_label "
        "(MOLA_LO_INIT_GLOBAL_SEARCH_MOTION_ODOMETRY) to a relative odometry source, e.g. wheels.",
        searchLag);
    }
  }

  handleInitialLocalizationDoInitFromPose(found, true, mrpt::Clock::fromDouble(newestStamp));
  state_.global_search_prior.reset();
}

}  // namespace mola
