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
#include <mola_lidar_odometry/IcpPrior.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_lidar_odometry/MapFrameRelevel.h>

// mp2p_icp:
#include <mp2p_icp/optimal_tf_gauss_newton.h>
#include <mp2p_icp_filters/FilterDeskew.h>
#include <mp2p_icp_filters/FilterMerge.h>
#if __has_include(<mp2p_icp/keyframe_metadata.h>)
#include <mp2p_icp/keyframe_metadata.h>
#endif

// MRPT:
#include <mrpt/core/get_env.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/obs/CObservationVelodyneScan.h>
#include <mrpt/poses/Lie/SE.h>
#include <mrpt/poses/Lie/SO.h>
#include <mrpt/version.h>

// Eigen (CMatrixFixed::asEigen() products):
#include <unistd.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <ostream>
#include <string>
#include <string_view>

namespace mola
{
namespace
{
/// Whether the observation generators can turn `o` into points: the classes
/// they handle directly, or any other class a points map can insert.
bool isConvertibleToPoints(const mrpt::obs::CObservation & o)
{
  if (const auto * pc = dynamic_cast<const mrpt::obs::CObservationPointCloud *>(&o); pc) {
    return pc->pointcloud != nullptr;
  }
  if (
    dynamic_cast<const mrpt::obs::CObservationRotatingScan *>(&o) != nullptr ||
    dynamic_cast<const mrpt::obs::CObservation2DRangeScan *>(&o) != nullptr ||
    dynamic_cast<const mrpt::obs::CObservation3DRangeScan *>(&o) != nullptr ||
    dynamic_cast<const mrpt::obs::CObservationVelodyneScan *>(&o) != nullptr) {
    return true;
  }
  mrpt::maps::CSimplePointsMap probe;
  return o.insertObservationInto(probe);
}

/** Optional diagnostic: append the local-map insert/skip decision to a TSV
 *  file, one row per scan that reaches the gate.
 *
 *  Enabled only if the environment variable MOLA_LO_MAP_GATE_LOG is set to a
 *  writable path, so it costs one cached lookup when unused. The two keyframe
 *  thresholds are dynamic expressions of the angular rate, so which of the two
 *  branches can fire at all depends on the motion and is not observable from
 *  the trajectory.
 *
 *  Not thread-safe by design: it is for single-threaded diagnostic runs.
 */
std::ostream * mapGateStream()
{
  static std::unique_ptr<std::ofstream> s_file = []() -> std::unique_ptr<std::ofstream> {
    const char * path = ::getenv("MOLA_LO_MAP_GATE_LOG");
    if (!path || !path[0]) {
      return {};
    }
    auto f = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::app);
    if (!f->is_open()) {
      return {};
    }
    *f << "# scan\ttimestamp\tw_norm\tobs_radius\tthr_trans_m\tthr_rot_deg"
          "\tdist_trans_m\tdist_rot_deg\tdecider_create\ticp_good\thas_motion_model"
          "\tmapping_enabled\tfrozen_post_reloc\tupdate_local_map\n";
    if (!f->good()) {
      return {};
    }
    return f;
  }();
  // A write that failed silently would leave a truncated log looking like a
  // complete one, so stop handing out a stream that has already gone bad.
  if (s_file && !s_file->good()) {
    s_file.reset();
  }
  return s_file ? s_file.get() : nullptr;
}

uint64_t mapGateScanCounter = 0;

/** Optional diagnostic: append, for every scan that runs ICP, how far the
 *  registration ended up from the prediction it started from, together with
 *  the statistics a rejection gate could be built on.
 *
 *  Enabled only if MOLA_LO_REG_GATE_LOG names a writable path, following the
 *  same convention as the map-gate log above.
 *
 *  The quality figure alone cannot tell a good registration from a confident
 *  one onto the wrong surface, so the columns here record the size of the
 *  correction as well: in meters, in sigmas of the prediction, and as the
 *  speed it implies. Which of those separates the two cases is exactly what
 *  the log is meant to answer.
 *
 *  Not thread-safe by design: it is for single-threaded diagnostic runs.
 */
std::ostream * regGateStream()
{
  static std::unique_ptr<std::ofstream> s_file = []() -> std::unique_ptr<std::ofstream> {
    const char * path = ::getenv("MOLA_LO_REG_GATE_LOG");
    if (!path || !path[0]) {
      return {};
    }
    auto f = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::app);
    if (!f->is_open()) {
      return {};
    }
    *f << "# scan\ttimestamp\tdt\tquality\titers\thas_motion_model"
          "\tdx\tdy\tdz\td_trans\td_rot_deg\tmahalanobis\tmaha_trans"
          "\timplied_speed\tpred_sigma_xyz\ticp_sigma_xyz\ticp_good\n";
    if (!f->good()) {
      return {};
    }
    return f;
  }();
  if (s_file && !s_file->good()) {
    s_file.reset();
  }
  return s_file ? s_file.get() : nullptr;
}

uint64_t regGateScanCounter = 0;
double regGateLastStamp = 0;

/** Optional diagnostic: append, for every scan that runs ICP, how strong the
 *  motion-model prior was against the pairings inside the registration, and
 *  what the registration reported back. Matrices are written as their upper
 *  triangle, row by row: the prior information and the pairing information in
 *  the solver's SE(3) tangent (translation first), the registration
 *  covariance in [x y z yaw pitch roll].
 *
 *  Enabled only if MOLA_LO_PRIOR_DIAG_LOG names a writable path; "%p" in it
 *  is replaced by the process id.
 *
 *  Not thread-safe by design: it is for single-threaded diagnostic runs.
 */
std::ostream * priorDiagStream()
{
  static std::unique_ptr<std::ofstream> s_file = []() -> std::unique_ptr<std::ofstream> {
    const char * envPath = ::getenv("MOLA_LO_PRIOR_DIAG_LOG");
    if (!envPath || !envPath[0]) {
      return {};
    }
    // "%p" becomes the process id, so concurrent runs can share one setting:
    std::string path = envPath;
    if (const auto pos = path.find("%p"); pos != std::string::npos) {
      path.replace(pos, 2, std::to_string(::getpid()));
    }
    auto f = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::trunc);
    if (!f->is_open()) {
      return {};
    }
    *f << "timestamp,align_kind,gate_pass,model_present,model_xyz_info_min,post_reloc,"
          "prior_present,prior_weight,override_2d,gyro_prior,quality,iters,icp_good,"
          "gn_calls,gn_inner,chi2_cc,n_cc";
    for (const char * c : {"init", "prior", "final"}) {
      for (const char * a : {"x", "y", "z", "yaw", "pitch", "roll"}) {
        *f << "," << c << "_" << a;
      }
    }
    for (int i = 0; i < 6; i++) {
      *f << ",eprior_" << i;
    }
    for (const char * m : {"priorinf", "hmeas", "regcov"}) {
      for (int i = 0; i < 6; i++) {
        for (int j = i; j < 6; j++) {
          *f << "," << m << "_" << i << j;
        }
      }
    }
    *f << "\n";
    if (!f->good()) {
      return {};
    }
    return f;
  }();
  if (s_file && !s_file->good()) {
    s_file.reset();
  }
  return s_file ? s_file.get() : nullptr;
}

void writeUpperTriangle(std::ostream & o, const mrpt::math::CMatrixDouble66 & m)
{
  for (int i = 0; i < 6; i++) {
    for (int j = i; j < 6; j++) {
      o << "," << mrpt::format("%.9g", m(i, j));
    }
  }
}

void writePose(std::ostream & o, const mrpt::poses::CPose3D & p)
{
  o << "," << mrpt::format("%.9g", p.x()) << "," << mrpt::format("%.9g", p.y()) << ","
    << mrpt::format("%.9g", p.z()) << "," << mrpt::format("%.9g", p.yaw()) << ","
    << mrpt::format("%.9g", p.pitch()) << "," << mrpt::format("%.9g", p.roll());
}

/** The Gauss-Newton solver statistics of the last registration (cov2cov chi2),
 *  or empty fields with an mp2p_icp that does not report them. */
void resetSolverDiagnostics()
{
#if defined(MP2P_ICP_HAS_GAUSS_NEWTON_DIAGNOSTICS)
  mp2p_icp::gauss_newton_diagnostics_reset();
#endif
}

void writeSolverDiagnostics(std::ostream & o)
{
#if defined(MP2P_ICP_HAS_GAUSS_NEWTON_DIAGNOSTICS)
  const auto gn = mp2p_icp::gauss_newton_diagnostics();
  o << "," << gn.calls << "," << gn.inner_iterations << "," << gn.last_chi2_cov2cov << ","
    << gn.last_n_cov2cov;
#else
  o << ",,,,";
#endif
}

/** Diagnostic knob: scale of the registration covariance handed downstream
 *  (MOLA_DIAG_REG_COV_SCALE, 1 when unset). It scales the solver's covariance
 *  only: a learned covariance, when enabled and successful, is not scaled. */
double diagRegCovScale()
{
  static const double scale = []() {
    const double s = mrpt::get_env<double>("MOLA_DIAG_REG_COV_SCALE", 1.0);
    ASSERTMSG_(
      std::isfinite(s) && s > 0,
      mrpt::format("MOLA_DIAG_REG_COV_SCALE must be a finite value > 0, got %f", s));
    return s;
  }();
  return scale;
}

/** A vector or pose string ("[x y z]") as a YAML string value, so that it reads
 *  back as that string and not as a sequence. MRPT's YAML printer quotes such
 *  strings itself since 3.7; older ones write them as they are. */
std::string yamlVectorString(const std::string & s)
{
#if MRPT_VERSION >= 0x030700
  return s;
#else
  return "'" + s + "'";
#endif
}

/// Whether the points of a layer have times, and not all of them the same one.
/// A cloud without them is not de-skewed.
bool hasPointTimes(const mp2p_icp::metric_map_t & m, const std::string & layerName)
{
  const auto it = m.layers.find(layerName);
  const auto * pts = it != m.layers.end() ? mp2p_icp::MapToPointsMap(*it->second) : nullptr;
  const auto * ts = pts != nullptr ? pts->getPointsBufferRef_float_field("t") : nullptr;
  return ts != nullptr &&
         std::any_of(ts->begin(), ts->end(), [ts](float t) { return t != ts->front(); });
}

/// Whether the de-skew stage of a pipeline, if any, uses an IMU-based method.
bool deskewsWithImu(const mp2p_icp_filters::FilterPipeline & pipeline)
{
  for (const auto & stage : pipeline) {
    auto deskew = std::dynamic_pointer_cast<mp2p_icp_filters::FilterDeskew>(stage);
    if (!deskew) {
      continue;
    }
    return deskew->method != mp2p_icp_filters::MotionCompensationMethod::None &&
           deskew->method != mp2p_icp_filters::MotionCompensationMethod::Linear;
  }
  return false;
}

/// Whether a pipeline merges scans into a layer that keeps each one as a keyframe.
bool feedsKeyframeMap(
  const mp2p_icp_filters::FilterPipeline & pipeline, const mp2p_icp::metric_map_t & m)
{
  return std::any_of(pipeline.begin(), pipeline.end(), [&m](const auto & filter) {
    const auto merge = std::dynamic_pointer_cast<mp2p_icp_filters::FilterMerge>(filter);
    const auto it = merge ? m.layers.find(merge->params.target_layer) : m.layers.end();
    return it != m.layers.end() && it->second->GetRuntimeClass()->className ==
                                     std::string_view("mola::KeyframePointCloudMap");
  });
}
}  // namespace

bool LidarOdometry::isPipelineUsingIMU() const
{
  auto lckState = mrpt::lockHelper(state_mtx_);
  return isPipelineUsingIMU_locked();
}

bool LidarOdometry::isPipelineUsingIMU_locked() const
{
  if (state_.isPipelinesUsingIMU.has_value()) {
    return *state_.isPipelinesUsingIMU;
  }

  state_.isPipelinesUsingIMU =
    deskewsWithImu(state_.pc_filter1) || deskewsWithImu(state_.pc_filter2) ||
    deskewsWithImu(state_.pc_filter3) || deskewsWithImu(state_.pc_deskew);

  return *state_.isPipelinesUsingIMU;
}

std::vector<mp2p_icp_filters::FilterDeskew::Ptr> LidarOdometry::constantTwistDeskewFilters(
  const std::vector<const mp2p_icp_filters::FilterPipeline *> & pipelines)
{
  std::vector<mp2p_icp_filters::FilterDeskew::Ptr> ret;
  for (const auto * pipeline : pipelines) {
    for (const auto & stage : *pipeline) {
      auto deskew = std::dynamic_pointer_cast<mp2p_icp_filters::FilterDeskew>(stage);
      if (deskew && deskew->method == mp2p_icp_filters::MotionCompensationMethod::Linear) {
        ret.push_back(deskew);
      }
    }
  }
  return ret;
}

void LidarOdometry::switchDeskewToImuIfAvailable_locked()
{
  if (!params_.deskew_with_imu_if_available || state_.deskew_switched_to_imu) {
    return;
  }
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    if (!state_.full_imu_reading_received) {
      return;
    }
  }
  state_.deskew_switched_to_imu = true;

  const auto filters = constantTwistDeskewFilters(
    {&state_.pc_deskew, &state_.pc_filter1, &state_.pc_filter2, &state_.pc_filter3});
  for (const auto & deskew : filters) {
    deskew->method = mp2p_icp_filters::MotionCompensationMethod::IMU;
  }
  if (!filters.empty()) {
    state_.isPipelinesUsingIMU.reset();
    MRPT_LOG_INFO("IMU readings available: scans are de-skewed with them from now on.");
  }
}

uint64_t LidarOdometry::cloudsWithoutDeskew_locked() const
{
  uint64_t count = 0;
#if defined(MP2P_ICP_HAS_DESKEW_SKIP_COUNT)
  for (const auto * pipeline : {&state_.pc_deskew, &state_.pc_filter1, &state_.pc_filter2}) {
    for (const auto & stage : *pipeline) {
      if (const auto deskew = std::dynamic_pointer_cast<mp2p_icp_filters::FilterDeskew>(stage);
          deskew) {
        count += deskew->clouds_without_deskew();
      }
    }
  }
#endif
  return count;
}

bool LidarOdometry::localMapScansAreDeskewed() const
{
  auto lckState = mrpt::lockHelper(state_mtx_);
  return localMapScansAreDeskewed_locked();
}

bool LidarOdometry::localMapScansAreDeskewed_locked() const
{
  // The early de-skew of preprocessScan() runs, and compensates motion:
  if (state_.pc_deskew.empty() || (params_.optimize_twist && !isPipelineUsingIMU_locked())) {
    return false;
  }
  for (const auto & stage : state_.pc_deskew) {
    const auto deskew = std::dynamic_pointer_cast<mp2p_icp_filters::FilterDeskew>(stage);
    if (deskew && deskew->method != mp2p_icp_filters::MotionCompensationMethod::None) {
      return true;
    }
  }
  return false;
}

void LidarOdometry::closeMapGravityInterval(
  double timestamp, const mrpt::poses::CPose3D & pose, const mrpt::math::TTwist3D & twistLocal)
{
  // Caller holds state_mtx_; map_gravity is fed by the IMU thread too:
  auto lckImu = mrpt::lockHelper(imu_state_mtx_);

  auto & mg = state_.map_gravity;

  // Velocity in the MAP frame, which is the frame the estimator works in.
  const auto R = pose.getRotationMatrix();
  const mrpt::math::TVector3D v_map = {
    R(0, 0) * twistLocal.vx + R(0, 1) * twistLocal.vy + R(0, 2) * twistLocal.vz,
    R(1, 0) * twistLocal.vx + R(1, 1) * twistLocal.vy + R(1, 2) * twistLocal.vz,
    R(2, 0) * twistLocal.vx + R(2, 1) * twistLocal.vy + R(2, 2) * twistLocal.vz};

  // Gravity enters as (v_to - v_from - R_from*dV) / dt, so a velocity error eps
  // becomes a gravity error eps/dt: at the scan rate (dt ~ 0.1 s) a 0.1 m/s
  // velocity error is ~1 m/s^2, i.e. ~6 deg of apparent tilt. Accumulate over a
  // longer span before closing an interval so that sensitivity drops as 1/dt.
  const double openSpan = mg.open_t_from.has_value() ? (timestamp - *mg.open_t_from) : 0.0;
  const bool spanLongEnough =
    openSpan >= params_.imu_gravity_correction.map_gravity.min_interval_seconds;

  if (mg.open_t_from.has_value() && spanLongEnough) {
    mola::imu::MapGravityEstimator::Interval iv;
    iv.t_from = *mg.open_t_from;
    iv.t_to = timestamp;
    iv.delta = mg.preintegrator.current_state();
    iv.R_from = mg.open_R_from.getRotationMatrix();
    iv.R_to = R;
    iv.v_from = mg.open_v_from;
    iv.v_to = v_map;

    if (mg.estimator.add_interval(iv)) {
      if (++mg.intervals_since_solve >= params_.imu_gravity_correction.map_gravity.solve_every_n) {
        mg.intervals_since_solve = 0;
        if (mg.estimator.solve()) {
          const auto & r = *mg.estimator.latest_result();

          // The scan timestamp is logged so the estimate can be joined against
          // the trajectory and scored offline (see map_gravity.log_only).
          MRPT_LOG_DEBUG_FMT(
            "MapGravity: t=%.6f g_map=[%.4f %.4f %.4f] tilt=%.3f deg (pitch %.3f+-%.3f, roll "
            "%.3f+-%.3f deg) ba=[%.4f %.4f %.4f] bg=[%.5f %.5f %.5f] intervals=%zu",
            r.timestamp, r.gravity_in_map.x, r.gravity_in_map.y, r.gravity_in_map.z,
            mrpt::RAD2DEG(r.tilt), mrpt::RAD2DEG(r.pitch_correction), mrpt::RAD2DEG(r.pitch_sigma),
            mrpt::RAD2DEG(r.roll_correction), mrpt::RAD2DEG(r.roll_sigma), r.bias_acc.x,
            r.bias_acc.y, r.bias_acc.z, r.bias_gyro.x, r.bias_gyro.y, r.bias_gyro.z,
            r.num_intervals);

          evaluateMapFrameRelevel(r);
        }
      }
    } else {
      MRPT_LOG_DEBUG_STREAM(
        "MapGravity: interval rejected: " << mg.estimator.last_rejection_reason());
    }
  }

  // Only re-open (and drop the accumulated preintegration) once an interval was
  // actually closed; otherwise keep integrating into the still-open one.
  if (!mg.open_t_from.has_value() || spanLongEnough) {
    mg.open_t_from = timestamp;
    mg.open_R_from = pose;
    mg.open_v_from = v_map;
    mg.preintegrator.reset_integration();
  }
}

void LidarOdometry::evaluateMapFrameRelevel(const mola::imu::MapGravityEstimator::Result & r)
{
  // Caller holds state_mtx_ and imu_state_mtx_.
  const auto & p = params_.imu_gravity_correction.map_gravity;
  auto & mg = state_.map_gravity;

  if (!p.relevel_map_frame || p.log_only || mg.relevel_decided) {
    return;
  }

  // Readiness is a data-quantity question, deliberately expressed as an
  // interval count and not as the reported sigmas: those are measured to be
  // roughly an order of magnitude more confident than the estimate is
  // accurate, so gating on them would not mean what it says.
  if (r.num_intervals < p.relevel_min_intervals) {
    return;
  }

  // The map frame is the frame everything else is anchored to, so once
  // anything external has been tied to it, moving it is no longer a private
  // gauge choice:
  if (
    state_.map_has_been_loaded || state_.external_georef.has_value() ||
    (state_.local_map && state_.local_map->georeferencing.has_value())) {
    mg.relevel_decided = true;
    MRPT_LOG_INFO(
      "Map-frame re-leveling stood down: the map frame is already tied to a "
      "loaded or geo-referenced map.");
    return;
  }

  const double tiltDeg = mrpt::RAD2DEG(r.tilt);

  // A tilt this large is not a leaning map, it is a broken estimate; refusing
  // is cheaper than rotating the whole session by it.
  constexpr double MAX_PLAUSIBLE_TILT_DEG = 45.0;
  if (!std::isfinite(tiltDeg) || tiltDeg > MAX_PLAUSIBLE_TILT_DEG) {
    mg.relevel_decided = true;
    MRPT_LOG_WARN_FMT(
      "Map-frame re-leveling stood down: implausible estimated tilt of %.2f deg.", tiltDeg);
    return;
  }

  // The magnitude gate. The estimate carries an error of its own, so applying
  // it to an already-level map frame replaces a small error with a larger one.
  // Only fire when the tilt removed clearly exceeds the error introduced.
  if (tiltDeg < p.relevel_min_tilt_deg) {
    mg.relevel_decided = true;
    MRPT_LOG_INFO_FMT(
      "Map-frame re-leveling stood down: estimated tilt %.2f deg is below "
      "relevel_min_tilt_deg=%.2f deg, so correcting it would not be a net gain "
      "(%zu intervals, t=%.3f).",
      tiltDeg, p.relevel_min_tilt_deg, r.num_intervals, r.timestamp);
    return;
  }

  mg.relevel_decided = true;
  mg.pending_relevel =
    mrpt::poses::CPose3D::FromRotationAndTranslation(r.correction, mrpt::math::TVector3D(0, 0, 0));
}

void LidarOdometry::applyMapFrameRelevel()
{
  // Caller holds state_mtx_ only: the rotation below needs the local-map and
  // simplemap mutexes, and the lock order forbids taking those while holding
  // imu_state_mtx_ (which the solve loop that requested this does hold).
  std::optional<mrpt::poses::CPose3D> pending;
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    std::swap(pending, state_.map_gravity.pending_relevel);
  }
  if (!pending.has_value()) {
    return;
  }

  const auto & b = *pending;
  const ProfilerEntry tle(profiler_, "onLidar.map_frame_relevel");

  // All or nothing: a local map with a layer that cannot change its frame
  // keeps the current one.
  {
    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
    if (state_.local_map && !can_transform_to_new_map_frame(*state_.local_map)) {
      MRPT_LOG_WARN_STREAM(
        "Map-frame re-level by [" << b.asString()
                                  << "] dropped: a layer of the local map cannot change its "
                                     "reference frame. The map frame is left as it is.");
      return;
    }
  }

#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
  // The rebuild reference pose is in the old frame:
  invalidateLocalMapRebuild();
#endif

  // 1/6: the local map contents.
  {
    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
    if (state_.local_map) {
      transform_to_new_map_frame(*state_.local_map, b);
      state_.local_map->metadata["map_frame_relevel_rotation"] = yamlVectorString(b.asString());
    }
  }
  state_.mark_local_map_as_updated(true /*force_republish*/);

  // 2/6: the keyframes already written to the simplemap.
  {
    auto lckSM = mrpt::lockHelper(state_simplemap_mtx_);
    transform_to_new_map_frame(state_.reconstructed_simplemap, b);
  }

  // 3/6: the published trajectory.
  {
    auto lckTraj = mrpt::lockHelper(state_trajectory_mtx_);
    transform_to_new_map_frame(state_.estimated_trajectory, b);
  }
  state_.resetGuiPath();

  // 4/6: cached poses and the keyframe-density bookkeeping. The deciders hold
  // map-frame poses, so leaving them behind would make the next distance check
  // compare frames rather than positions.
  state_.last_lidar_pose.changeCoordinatesReference(b);
  state_.prior_innovation_anchor.changeCoordinatesReference(b);
  // Where a stall recovery or a new map would restart from:
  if (state_.last_registered_lidar_pose) {
    state_.last_registered_lidar_pose = b + *state_.last_registered_lidar_pose;
  }
  if (state_.initial_pose) {
    state_.initial_pose = b + *state_.initial_pose;
  }
  if (state_.ray_correction_tracker) {
    state_.ray_correction_tracker->forgetScans();
  }
  state_.bend_meter.clear();
  if (state_.last_motion_model_output) {
    state_.last_motion_model_output->pose.changeCoordinatesReference(b);
    // `twist` is in the vehicle frame, hence invariant.
  }
  if (state_.kf_decider_local_map) {
    state_.kf_decider_local_map->transform_left_multiply(b);
  }
  for (auto & decider : state_.kf_decider_between_keyframes) {
    decider.transform_left_multiply(b);
  }
  if (state_.kf_decider_simplemap) {
    state_.kf_decider_simplemap->transform_left_multiply(b);
  }
  state_.last_deskewed_scan_for_publishing.reset();

#if defined(MOLA_LO_HAS_MP2P_LEARNED_COVARIANCE)
  // The learned-covariance reference window holds map-frame scan poses too;
  // it refills from the next accepted scans.
  if (state_.learned_cov) {
    state_.learned_cov->clearWindow();
  }
#endif

  // 5/6: the state estimator, whose stored poses are map-frame too.
  if (state_.navstate_fuse) {
    const bool ok = state_.navstate_fuse->transform_frame(b);
    if (!ok) {
      // Without frame support the only consistent option is to drop the
      // estimator state: keeping poses in the old frame would feed the next
      // ICP an initial guess off by the correction.
      MRPT_LOG_WARN(
        "The state estimator cannot re-express its state in a new frame; "
        "resetting it instead. Expect one scan without a motion model.");
      resetNavState();
      state_.last_motion_model_output.reset();
    }
  }

  // 6/6: the map-gravity estimator's window was expressed in the frame just rotated.
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    auto & mg = state_.map_gravity;
    mg.estimator.reset();
    mg.preintegrator.reset_integration();
    mg.open_t_from.reset();
    mg.intervals_since_solve = 0;
    mg.applied_relevel = b;
  }

  MRPT_LOG_INFO_FMT(
    "Map frame re-leveled once, about the map origin, by [%s] (tilt %.3f deg). "
    "All map products from here on are gravity-aligned.",
    b.asString().c_str(),
    mrpt::RAD2DEG(mrpt::poses::Lie::SO<3>::log(b.getRotationMatrix()).norm()));
}

bool LidarOdometry::adaptiveDecimationSkips(
  const CObservation & obs, const std::optional<double> & imuCoverageEndTime)
{
  ::mola::AdaptiveDecimation::Scan scan;
  scan.stamp = mrpt::Clock::toDouble(obs.timestamp);
  // A finite coverage end bounds where the latest gyroscope reading must be:
  if (imuCoverageEndTime && std::isfinite(*imuCoverageEndTime)) {
    scan.sweep_end = *imuCoverageEndTime;
  }
  const auto itLast = state_.last_obs_tim_by_label.find(obs.sensorLabel);
  const auto itStamps = state_.recent_lidar_stamps.find(obs.sensorLabel);
  if (
    itLast != state_.last_obs_tim_by_label.end() && itStamps != state_.recent_lidar_stamps.end() &&
    itStamps->second.size() >= 2) {
    const auto & stamps = itStamps->second;
    scan.gap = mrpt::system::timeDifference(itLast->second, obs.timestamp);
    scan.period = stamps.peek(stamps.size() - 1) - stamps.peek(stamps.size() - 2);
  }
  scan.last_registration_good = state_.last_icp_was_good && !state_.last_pose_from_prediction;
  // Only a motion model the last registration actually used: right after a
  // (re)localization its twist is not an estimate yet.
  if (state_.last_motion_model_output && state_.last_motion_model_used) {
    scan.twist = state_.last_motion_model_output->twist;
  }

  const char * reason = state_.adaptive_decimation.decide(scan, params_.adaptive_decimation);
  if (!reason) {
    ++adaptive_skipped_count_;
    return true;
  }
  adaptive_process_reasons_[reason]++;
  return false;
}

// here happens the main stuff:
void LidarOdometry::processLidarScan(  // NOLINT
  const CObservation::ConstPtr & obs, const std::optional<double> imuCoverageEndTime,
  const uint64_t session)
{
  using namespace std::string_literals;

  // Reports the total per-scan "onLidar" cost (all nested profiler sections
  // included) as a live metric. Declared before tle_global so it destructs
  // right after it, once profiler_ has just recorded the finished "onLidar"
  // entry for this scan.
  struct OnLidarTimeMetricReporter
  {
    // Deleting the copy/move members below makes this a non-aggregate, so it
    // needs an explicit constructor for the brace initialization used at the
    // end of the struct.
    explicit OnLidarTimeMetricReporter(LidarOdometry * s) : self(s) {}

    OnLidarTimeMetricReporter(const OnLidarTimeMetricReporter &) = delete;
    OnLidarTimeMetricReporter & operator=(const OnLidarTimeMetricReporter &) = delete;
    OnLidarTimeMetricReporter(OnLidarTimeMetricReporter &&) = delete;
    OnLidarTimeMetricReporter & operator=(OnLidarTimeMetricReporter &&) = delete;

    ~OnLidarTimeMetricReporter()
    {
      if (!self->visualizer_) {
        return;
      }
      if (!self->metric_onlidar_time_ms_) {
        self->metric_onlidar_time_ms_ =
          self->visualizer_->register_metric("lidar_odom/onLidar_time_ms", "ms");
      }
      self->metric_onlidar_time_ms_->push(1000.0 * self->profiler_.getLastTime("onLidar"));
    }
    LidarOdometry * self;
  } onLidarTimeMetricReporter{this};

  const ProfilerEntry tle_global(profiler_, "onLidar");

  // Check if we need to process any pending async request:
  {
    const ProfilerEntry tle_ur(profiler_, "onLidar.userRequests");
    processPendingUserRequests();
  }

  // make sure data is loaded, if using an offline lazy-load dataset.
  ASSERT_(obs);
  try {
    obs->load();
  } catch (const std::exception & e) {
    throw InvalidInputError(mrpt::format("Cannot load the LiDAR observation: %s", e.what()));
  }
  if (!isConvertibleToPoints(*obs)) {
    throw InvalidInputError(mrpt::format(
      "LiDAR observation of class '%s' cannot be converted into points",
      obs->GetRuntimeClass()->className));
  }
  const auto this_obs_tim = obs->timestamp;

  std::unique_lock<std::mutex> lckState(state_mtx_);

  // Whatever path this scan takes from here, refresh what getters and
  // diagnostics report while state_mtx_ is still held:
  struct StatusSnapshotUpdater
  {
    StatusSnapshotUpdater(LidarOdometry & s, const std::unique_lock<std::mutex> & l)
    : self(s), lck(l)
    {
    }

    LidarOdometry & self;
    const std::unique_lock<std::mutex> & lck;

    StatusSnapshotUpdater(const StatusSnapshotUpdater &) = delete;
    StatusSnapshotUpdater & operator=(const StatusSnapshotUpdater &) = delete;
    StatusSnapshotUpdater(StatusSnapshotUpdater &&) = delete;
    StatusSnapshotUpdater & operator=(StatusSnapshotUpdater &&) = delete;

    ~StatusSnapshotUpdater()
    {
      if (!lck.owns_lock()) {
        return;
      }
      try {
        self.updateStatusSnapshot();
      } catch (const std::exception &) {
        // Keep the previous snapshot.
      }
    }
  } statusSnapshotUpdater{*this, lckState};

  // Discard scans queued before a reset(), whose initialize() may not even
  // be done yet:
  if (session != session_id_.load()) {
    return;
  }
  {
    auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
    if (!state_.initialized) {
      return;
    }
  }

  applyReceivedExternalGeoref();

  // Feed all the IMU data belonging to this scan's time span into the
  // IMU-derived state, in timestamp order, before anything reads it. The scan
  // was held back until that data existed (see sendLidarScanToProcessQueue),
  // so the set of samples consumed here is fixed by the timestamps alone:
  if (imuCoverageEndTime) {
    const ProfilerEntry tleImu(profiler_, "onLidar.0.consume_imu");
    consumePendingImu(*imuCoverageEndTime);
  }

  // for rate stats:
  state_.append_lidar_stamp(obs->sensorLabel, obs->timestamp, *this);

  // Keep timestamps for logging purposes:
  state_.last_obs_timestamp = this_obs_tim;
  state_.last_obs_reception_time = mrpt::Clock::now();
  if (!state_.first_ever_timestamp) {
    state_.first_ever_timestamp = this_obs_tim;
  }

  // Handle initial localization options:
  if (!state_.initial_localization_done) {
    handleInitialLocalization();

    // Methods that need to converge first (e.g. waiting for IMU samples to
    // calibrate pitch/roll, or for the state estimator to converge) leave
    // initial_localization_done as false until then. Do not process this
    // scan (in particular, do not run ICP nor insert it into the map) until
    // we actually have a valid initial pose.
    if (!state_.initial_localization_done) {
      return;
    }
  }

  // Only process pointclouds that are sufficiently apart in time, measured in
  // sensor time from the last processed scan of the same sensor. This is also
  // the intentional decimation knob (keep 1 out of N scans). It runs after
  // consumePendingImu() on purpose: the IMU samples of a skipped scan still
  // reach the IMU-derived state, and only the costly stages are avoided.
  if (state_.last_obs_tim_by_label.count(obs->sensorLabel) != 0) {
    const double lidar_delta_time =
      mrpt::system::timeDifference(state_.last_obs_tim_by_label[obs->sensorLabel], this_obs_tim);

    if (lidar_delta_time < params_.min_time_between_scans) {
      // Drop observation.
      ++min_time_skipped_count_;
      MRPT_LOG_DEBUG_FMT(
        "onLidarImpl: dropping observation, for %f< "
        "`min_time_between_scans`=%f.",
        lidar_delta_time, params_.min_time_between_scans);
      return;
    }
  }

  // Adaptive decimation, driven by the motion since the last processed scan:
  if (
    params_.adaptive_decimation.enabled &&
    gyroRotationPriorVerdict() == GyroClockCheck::Verdict::SharedClock &&
    adaptiveDecimationSkips(*obs, imuCoverageEndTime)) {
    return;
  }

  // Use the observation to update the estimated sensor range:
  if (!state_.estimated_observation_radius.has_value()) {
    doInitializeEstimatedObservationRadius(*obs);

    // An empty scan (e.g. from a driver still spinning up) carries no range
    // information: wait for one that does.
    if (!state_.estimated_observation_radius.has_value()) {
      MRPT_LOG_THROTTLE_WARN(
        5.0, "Skipping LiDAR scan with no valid points: cannot estimate the observation radius.");
      if (params_.adaptive_decimation.enabled) {
        state_.adaptive_decimation.onScanDropped();
      }
      return;
    }
  }

  // The previous scan stamp of this sensor, read before it is replaced:
  std::optional<mrpt::Clock::time_point> last_obs_tim;
  if (auto it = state_.last_obs_tim_by_label.find(obs->sensorLabel);
      it != state_.last_obs_tim_by_label.end()) {
    last_obs_tim = it->second;
  }

  // Only after the scan is known to be usable, so a skipped one does not
  // count for min_time_between_scans:
  state_.last_obs_tim_by_label[obs->sensorLabel] = this_obs_tim;

  // Handle multiple simultaneous LIDARs:
  const mrpt::obs::CSensoryFrame sf = collectRawObservations(obs);
  if (sf.empty()) {
    return;  // not all required LiDARs yet.
  }

  // Cache sensor poses (in vehicle frame) for GUI visualization:
  for (const auto & o : sf) {
    const mrpt::poses::CPose3D sp = o->getSensorPose();
    state_.last_lidar_sensor_poses[o->sensorLabel] = sp;
  }

  // For the scans dropped from here on, without being registered:
  const auto onScanDropped = [&]() {
    // With a single LiDAR, the last registered scan stays the reference of
    // min_time_between_scans, so a dropped one does not stretch the gap
    // between registrations.
    if (sf.size() == 1) {
      if (last_obs_tim) {
        state_.last_obs_tim_by_label[obs->sensorLabel] = *last_obs_tim;
      } else {
        state_.last_obs_tim_by_label.erase(obs->sensorLabel);
      }
    }
    if (params_.adaptive_decimation.enabled) {
      state_.adaptive_decimation.onScanDropped();
    }
  };

  // Stage 1: points, de-skew and filters:
  std::optional<PreprocessedScan> preprocessed = preprocessScan(*obs, sf);
  if (!preprocessed) {
    onScanDropped();
    return;
  }
  // The stages below read and update these:
  auto & observation = preprocessed->observation;
  auto & fullCloudForVizAndPublish = preprocessed->fullCloudForVizAndPublish;

  // The ICP-derived pose corresponds to the vehicle at t=0 of the deskewed
  // cloud, i.e. the local velocity buffer's reference_zero_time (set by
  // Generator to obs.timestamp, then shifted by FilterAdjustTimestamps when
  // configured, e.g. MiddleIsZero -> mid-scan). Use it consistently for any
  // pose-time semantics (state fusion, trajectory, published stamps).
  // With no per-point time adjustment configured this equals obs->timestamp.
  const double scan_ref_time_s = [this]() {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    return state_.parameter_source.localVelocityBuffer.get_reference_zero_time();
  }();
  const auto scan_ref_time =
    scan_ref_time_s > 0 ? mrpt::Clock::fromDouble(scan_ref_time_s) : this_obs_tim;

  // local map: used for LIDAR odometry:
  bool updateLocalMap = false;
  // Only with insert_observation_between_keyframes: the pipelines that top up
  // some layers with this scan.
  std::vector<size_t> updateBetweenKeyframes;

  // Simplemap: an optional map to be saved to disk at the end of the mapping
  // session:
  bool updateSimpleMap = false;
  bool distance_enough_sm = false;

  // A bad ICP right after an empty-map start restarts the map from scratch:
  bool restartFromScratch = false;

  // A stall long enough restarts the local map at the current pose:
  bool recoverFromStallNow = false;
  // The same for a map in its first scans, which do not fit well enough:
  bool restartUnreliableStart = false;

  // Whether this scan's keyframe will be pushed to a central-map backend
  // (e.g. mola_mapper_3d), at the same sparsity as the self-written simplemap
  // but independently of whether params_.simplemap.generate is set:
  bool pushToSharedKeyframeMapNow = false;
  // Built inside the lock, invoked after releasing state_mtx_ (see below):
  std::optional<mola::SharedKeyframeMap::KeyframeInsertRequest> pendingKfReq;
  std::shared_ptr<mola::SharedKeyframeMap> pendingKfSink;
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
  const uint64_t localMapGeneration = local_map_generation_.load();
#endif

  // First time we cannot do ICP since we need at least two pointclouds:
  ASSERT_(state_.local_map);
  createMissingLocalMapLayers();

  // A pending global search for the initial pose. Its scan is not registered
  // afterwards, even if localized: the search may take long, and the next scan
  // continues from the found pose.
  if (state_.global_search_prior) {
    doGlobalSearchForInitialPose(*observation, scan_ref_time);
    return;
  }

  // Request the current pose/twist estimation:
  ProfilerEntry tleMotion(profiler_, "onLidar.2b.estimated_navstate");

  state_.last_motion_model_output =
    state_.navstate_fuse->estimated_navstate(scan_ref_time, params_.frameForStateEstimator());

  bool hasMotionModel = state_.last_motion_model_output.has_value();

  // don't count as a valid motion model if its uncertainty is too large:
  if (hasMotionModel) {
    const auto & cov_inv = state_.last_motion_model_output->pose.cov_inv;

    hasMotionModel = cov_inv(0, 0) >= params_.min_motion_model_xyz_cov_inv &&
                     cov_inv(1, 1) >= params_.min_motion_model_xyz_cov_inv &&
                     cov_inv(2, 2) >= params_.min_motion_model_xyz_cov_inv;

    if (!hasMotionModel) {
      MRPT_LOG_DEBUG_STREAM(
        "Discarding motion model at due to large uncertainty: pose_inv_cov=\n"
        << state_.last_motion_model_output->pose.cov_inv.asString());
    }
  }

  // Nor is its prediction used right after a re-localization (see below):
  if (hasMotionModel && state_.step_counter_post_relocalization > 0) {
    hasMotionModel = false;
  }

  // Nor if it is physically implausible. Registration seeded by a runaway
  // prediction may follow it where the geometry does not constrain the pose,
  // and feed it back to the estimator, so the estimator is reset as well:
  if (hasMotionModel) {
    const auto & tw = state_.last_motion_model_output->twist;
    const double speed = std::sqrt(tw.vx * tw.vx + tw.vy * tw.vy + tw.vz * tw.vz);
    const double scanTime = mrpt::Clock::toDouble(scan_ref_time);
    if (motionModelIsTooFast(scanTime, speed)) {
      hasMotionModel = false;
      state_.last_motion_model_output.reset();
      resetNavStateMotion();
      restartPlausibilityCheck();
      state_.motion_model_implausible++;
    } else if (!motionModelIsPlausible(scanTime, speed)) {
      hasMotionModel = false;
      state_.last_motion_model_output.reset();
      resetNavStateMotion();
      state_.motion_model_implausible++;
    }
  }
  state_.last_motion_model_used = hasMotionModel;

  // After a gap in the scans, the pose may have to be searched (see below), with a whole scan:
  std::optional<double> gapToSearch;
  if (params_.initial_localization.global_search.after_gap) {
    if (!hasMotionModel) {
      gapToSearch = gapToSearchAfter(mrpt::Clock::toDouble(scan_ref_time));
    }
    if (isPartialScanAfterGap(*observation, gapToSearch.has_value())) {
      onScanDropped();
      return;
    }
  }

  tleMotion.stop();

  // Stage 2: the first scan initializes the map; any other is registered with
  // ICP, and the result decides whether it becomes a keyframe:
  if (state_.local_map->empty() && params_.local_map_updates.enabled) {
    // Skip ICP.
    MRPT_LOG_DEBUG("First pointcloud: skipping ICP and directly adding to local map.");

    // Create a first KF at the initial localization pose:
    updateLocalMap = true;
    updateSimpleMap = params_.simplemap.generate;  // and the simplemap, if built
    distance_enough_sm = true;                     // as a KeyFrame with SF
    pushToSharedKeyframeMapNow = static_cast<bool>(state_.shared_keyframe_map_sink);

    startMapAtFirstScan(*obs, scan_ref_time);
  } else {
    // Register point clouds using ICP:
    // ------------------------------------
    profiler_.enter("onLidar.2c.prepare_icp_in");

    // Use velocity model for the initial guess:
    const double dt = last_obs_tim ? mrpt::system::timeDifference(*last_obs_tim, this_obs_tim) : .0;

    ICP_Output out;
    ICP_Input in;

    in.init_guess_local_wrt_global = mrpt::math::TPose3D::Identity();

    // For the optional prior diagnostic log only:
    bool diagOverride2d = false;
    bool diagGyroPrior = false;

    // Right after a re-localization the state estimator is not fed our poses
    // (see additional_uncertainty_after_reloc_how_many_timesteps), so its
    // estimate follows its other sources only (e.g. a GNSS meters off), not the
    // pose we were just re-localized at: start ICP from the latter instead.
    if (state_.last_motion_model_output && state_.step_counter_post_relocalization == 0) {
      // ICP initial pose:
      in.init_guess_local_wrt_global = state_.last_motion_model_output->pose.mean.asTPose();

      // ICP prior term: any information!=0?
      if (state_.last_motion_model_output->pose.cov_inv != mrpt::math::CMatrixDouble66::Zero()) {
        // Send it to the ICP solver. The motion model gives its information in
        // the [x y z yaw pitch roll] layout (as the plausibility gate after ICP
        // reads it), the solver applies it in the SE(3) tangent of the prior
        // mean: see IcpPrior.h, and use set_icp_prior_mean() to move the mean.
        in.prior = icp_prior_from_motion_model(state_.last_motion_model_output->pose);

        // Optionally, its covariance from the prior-free innovations instead:
        if (params_.prior_cov_from_innovation.enabled) {
          const auto info =
            priorInformationFromInnovation(in.prior->mean, mrpt::Clock::toDouble(scan_ref_time));
          if (info.has_value()) {
            in.prior->cov_inv = *info;
          }
        }

        // One prior residual against thousands of pairing residuals is a
        // tie-breaker, not a constraint. Scale it when the motion source is
        // worth more than that.
        if (params_.icp_prior_weight != 1.0) {
          in.prior->cov_inv *= params_.icp_prior_weight;
        }

        // Special case: 2D lidars mean we are working on SE(2):
        if (std::dynamic_pointer_cast<const mrpt::obs::CObservation2DRangeScan>(obs)) {
          // fix: z, pitch (rot_y), roll (rot_x):
          const double large_certainty = 1e6;

          auto m = in.prior->mean;
          m.z(0);
          m.setYawPitchRoll(m.yaw(), .0, .0);
          set_icp_prior_mean(*in.prior, m);

          // The ICP solver applies this information matrix to the residual
          // log(P_prior^-1 * P_cur), i.e. in the SE(3) *Lie* tangent, whose
          // rotation entries are the rotation-vector components
          // [3]=w_x (~roll), [4]=w_y (~pitch), [5]=w_z (~yaw). That is NOT
          // MRPT's (x,y,z,yaw,pitch,roll) Euler ordering: the two swap
          // indices 3 and 5. SE(2) fixes z/pitch/roll, leaving x, y and yaw:
          in.prior->cov_inv(2, 2) = large_certainty;  // dz
          in.prior->cov_inv(3, 3) = large_certainty;  // roll  (w_x)
          in.prior->cov_inv(4, 4) = large_certainty;  // pitch (w_y)
          diagOverride2d = true;
        }

        MRPT_LOG_DEBUG_STREAM("ICP prior=" << *in.prior);
      }

      MRPT_LOG_DEBUG_STREAM(
        "Est.twist=" << (hasMotionModel ? state_.last_motion_model_output->twist.asString()
                                        : "(none)"s)
                     << " dt=" << dt << " s. "
                     << " Est. pose: " << state_.last_motion_model_output->pose.mean
                     << "\nEst. pose cov_inv:\n"
                     << state_.last_motion_model_output->pose.cov_inv.asString());
    } else {
      // Use the last pose without velocity motion model:
      in.init_guess_local_wrt_global = state_.last_lidar_pose.mean.asTPose();

      // (Skip the warning message if we are in the first timestep, since that's totally normal and expected, and the warning becomes confusing):
      if (state_.estimated_trajectory.size() > 1 && state_.step_counter_post_relocalization == 0) {
        MRPT_LOG_THROTTLE_WARN_FMT(
          2.0,
          "Not able to use velocity motion model for this timestep "
          "(pathStep=%zu, timestamp=%s UTC)",
          state_.estimated_trajectory.size(), mrpt::system::dateTimeToString(this_obs_tim).c_str());
      }
    }

    // Rotation since the last registered pose, from the gyroscope:
    if (
      gyroRotationPriorVerdict() != GyroClockCheck::Verdict::WrongClock &&
      state_.last_lidar_pose_stamp.has_value() && state_.step_counter_post_relocalization == 0) {
      diagGyroPrior = applyGyroRotationPrior(in, mrpt::Clock::toDouble(scan_ref_time));
    }

    // If we don't have a valid twist estimation, use a larger ICP
    // correspondence threshold:
    in.align_kind = hasMotionModel ? AlignKind::RegularOdometry : AlignKind::NoMotionModel;

    // After a gap, the scan may be too far from that guess to converge:
    bool startsAfterGap = false;
    if (gapToSearch) {
      const ProfilerEntry tleSearch(profiler_, "onLidar.2d.search_after_gap");
      const auto found =
        searchPoseAfterGap(*observation, mrpt::Clock::toDouble(scan_ref_time), *gapToSearch);
      if (found) {
        in.init_guess_local_wrt_global = *found;
        startsAfterGap = true;
      }
    }

    // Run totals (reported at shutdown). Counted here rather than where the
    // warning is emitted, because that one is throttled.
    state_.registrations_attempted++;
    if (!hasMotionModel) {
      state_.registration_no_motion_model++;
    }

    in.icp_params = params_.icp[in.align_kind].icp_parameters;
    in.last_keyframe_pose = state_.last_lidar_pose.mean;

    if (state_.last_icp_timestamp) {
      in.time_since_last_keyframe =
        mrpt::system::timeDifference(*state_.last_icp_timestamp, this_obs_tim);
      state_.last_observed_scan_period_sec = in.time_since_last_keyframe;
    }
    state_.last_icp_timestamp = this_obs_tim;

    profiler_.leave("onLidar.2c.prepare_icp_in");

    // -----------------------------------------------------
    // Run ICP
    // -----------------------------------------------------
    ProfilerEntry tle_icp(profiler_, "onLidar.3.run_icp");
    const double icp_t0 = mrpt::Clock::nowDouble();

    mrpt::math::TPose3D current_solution = in.init_guess_local_wrt_global;
    size_t twistCorrectionCount = 0;

    auto & icpCase = params_.icp.at(in.align_kind);

    icpCase.icp->setIterationHook([&](const mp2p_icp::ICP::IterationHook_Input & ih) {
      mp2p_icp::ICP::IterationHook_Output ho;

      if (!params_.optimize_twist) {
        return ho;  // not enabled
      }

      if (twistCorrectionCount >= params_.optimize_twist_max_corrections) {
        return ho;
      }

      const auto solutionDelta =
        ih.currentSolution->optimalPose - mrpt::poses::CPose3D(current_solution);

      // check minimum deltas:
      const double deltaTrans = solutionDelta.translation().norm();
      const double deltaRot =
        mrpt::poses::Lie::SO<3>::log(solutionDelta.getRotationMatrix()).norm();

      if (
        deltaTrans > params_.optimize_twist_rerun_min_trans ||
        deltaRot > mrpt::DEG2RAD(params_.optimize_twist_rerun_min_rot_deg)) {
        twistCorrectionCount++;

        MRPT_LOG_DEBUG_STREAM(
          "ICP hook: " << ih.currentIteration << " solutionDelta: trans=" << deltaTrans
                       << " deltaRot=" << mrpt::RAD2DEG(deltaRot));

        // request a restart, saving the new check point:
        ho.request_stop = true;
        current_solution = ih.currentSolution->optimalPose.asTPose();
      }
      return ho;
    });

    mp2p_icp::Results icp_result;
    auto icp_params = in.icp_params;

    if (priorDiagStream() != nullptr) {
      resetSolverDiagnostics();
    }
    size_t remainingIcpIters = icp_params.maxIterations;

    // Debug helper: dump ICP logs to file if quality is under a threshold, or if the timestamp is
    // within a range. Only install the predicate when one of those two triggers is actually
    // configured: mp2p_icp::ICP::align() gives an installed functor unconditional priority over its
    // own `generateDebugFiles`/`MP2P_ICP_GENERATE_DEBUG_FILES` (and that path's `decimationDebugFiles`
    // support), so always installing it here silently shadowed that global switch (see
    // functor_should_generate_debug_file's use in mp2p_icp/src/ICP.cpp).
    thread_local auto MOLA_DEBUG_DUMP_ICP_LOG_FROM_TIMESTAMP =
      mrpt::get_env<double>("MOLA_DEBUG_DUMP_ICP_LOG_FROM_TIMESTAMP", 0);
    thread_local auto MOLA_DEBUG_DUMP_ICP_LOG_TO_TIMESTAMP =
      mrpt::get_env<double>("MOLA_DEBUG_DUMP_ICP_LOG_TO_TIMESTAMP", 0);

    // A half-open or reversed window (TO unset/zero, or earlier than FROM) can never match, so
    // it must not install the functor either: doing so would shadow the native switch without
    // ever dumping anything.
    const bool hasTimestampWindow =
      MOLA_DEBUG_DUMP_ICP_LOG_FROM_TIMESTAMP > 0 &&
      MOLA_DEBUG_DUMP_ICP_LOG_TO_TIMESTAMP >= MOLA_DEBUG_DUMP_ICP_LOG_FROM_TIMESTAMP;

    if (params_.write_debug_icp_log_if_quality_under.has_value() || hasTimestampWindow) {
      icp_params.functor_should_generate_debug_file =
        [this, hasTimestampWindow](const mp2p_icp::LogRecord & log) -> bool {
        const bool cond_1 =
          params_.write_debug_icp_log_if_quality_under.has_value() &&
          log.icpResult.quality < params_.write_debug_icp_log_if_quality_under.value();

        const bool cond_2 =
          (hasTimestampWindow && state_.last_icp_timestamp.has_value() &&
           mrpt::Clock::toDouble(*state_.last_icp_timestamp) >=
             MOLA_DEBUG_DUMP_ICP_LOG_FROM_TIMESTAMP &&
           mrpt::Clock::toDouble(*state_.last_icp_timestamp) <=
             MOLA_DEBUG_DUMP_ICP_LOG_TO_TIMESTAMP);

        return cond_1 || cond_2;
      };
    }

    do {
      icp_params.maxIterations = remainingIcpIters;

      // Skip ICP if we started without map and with mapping disabled:
      if (state_.local_map->empty()) {
        ASSERT_(!params_.local_map_updates.enabled);
        break;
      }

      // Run ICP:
      icpCase.icp->align(
        *observation, *state_.local_map, current_solution, icp_params, icp_result, in.prior);

      // A hook stop leaves the loop before its counter increments, so the
      // stopped iteration is not included in nIterations: count it here, or a
      // stop at the first iteration would never consume the budget.
      const size_t usedIters =
        icp_result.nIterations +
        (icp_result.terminationReason == mp2p_icp::IterTermReason::HookRequest ? 1 : 0);
      if (usedIters <= remainingIcpIters) {
        remainingIcpIters -= usedIters;
      } else {
        remainingIcpIters = 0;
      }

      if (
        icp_result.terminationReason == mp2p_icp::IterTermReason::HookRequest &&
        in.time_since_last_keyframe > 0) {
        // Re-estimate twist:
        const auto incrPose = icp_result.optimal_tf.mean - in.last_keyframe_pose;

        const double At = in.time_since_last_keyframe;

        mrpt::math::TTwist3D tw;
        tw.vx = incrPose.x() / At;
        tw.vy = incrPose.y() / At;
        tw.vz = incrPose.z() / At;
        const auto logRot = mrpt::poses::Lie::SO<3>::log(incrPose.getRotationMatrix());
        tw.wx = logRot[0] / At;
        tw.wy = logRot[1] / At;
        tw.wz = logRot[2] / At;

        MRPT_LOG_DEBUG_STREAM(
          "ICP hook dt=" << At << ":\nnew estimated twist:" << tw.asString() << "\n"
                         << "old estimated twist:"
                         << (state_.last_motion_model_output
                               ? state_.last_motion_model_output->twist.asString()
                               : std::string("(none)"))
                         << "\n");

        // Update twist dynamic variables, then re-run pipelines.
        // One lock for the update AND the realize(): the accessor takes
        // imu_state_mtx_ itself (recursively), but releasing it in between
        // would let the IMU thread run apply_generators() on variables that
        // are updated but not realized yet.
        {
          auto lckImu = mrpt::lockHelper(imu_state_mtx_);
          // An independent de-skew odometry twist stays in charge: replacing it
          // with one derived from this registration would reintroduce the
          // feedback it exists to avoid.
          if (!state_.deskew_twist_from_odometry) {
            updatePipelineTwistVariables(tw);
          }
          // Make all changes effective and evaluate the variables now:
          state_.parameter_source.realize();
        }

        // and re-apply 2nd pass:
        ProfilerEntry tle1c(profiler_, "onLidar.1.filter_2nd");

        mp2p_icp_filters::apply_filter_pipeline(state_.pc_filter2, *observation, profiler_);

        tle1c.stop();

        // for stats:
        profiler_.registerUserMeasure("onLidar.twist_corrections", 1.0);
      }

    } while (icp_result.terminationReason == mp2p_icp::IterTermReason::HookRequest &&
             remainingIcpIters > 0);

    // The hook captures locals of this function by reference:
    icpCase.icp->setIterationHook({});

    out.found_pose_to_wrt_from = icp_result.optimal_tf;
    if (diagRegCovScale() != 1.0) {
      out.found_pose_to_wrt_from.cov *= diagRegCovScale();
    }
    out.goodness = icp_result.quality;
    out.icp_iterations = icp_result.nIterations;

    // Stream ICP metrics to the visualizer's live plot windows, if any
    // (mola_viz_imgui "Plots" menu; no-op on the nanogui backend / when
    // nobody is plotting). Registered lazily since visualizer_ may not be
    // available on the very first calls. Guarded by the feature macro so
    // this module still builds against an older mola_kernel.
    if (visualizer_) {
      if (!metric_icp_time_ms_) {
        metric_icp_time_ms_ = visualizer_->register_metric("lidar_odom/icp_time_ms", "ms");
        metric_icp_goodness_ = visualizer_->register_metric("lidar_odom/icp_goodness", "%");
      }
      metric_icp_time_ms_->push(1000.0 * (mrpt::Clock::nowDouble() - icp_t0));
      metric_icp_goodness_->push(100.0 * out.goodness);
    }

    MRPT_LOG_DEBUG_FMT(
      "ICP (kind=%u): goodness=%.02f%% iters=%u pose=%s "
      "termReason=%s pose_cov diagonal sigmas:{%e %e %e [m] %e %e %e [deg]}",
      static_cast<unsigned int>(in.align_kind), 100.0 * out.goodness,
      static_cast<unsigned int>(icp_result.nIterations),
      out.found_pose_to_wrt_from.getMeanVal().asString().c_str(),
      mrpt::typemeta::enum2str(icp_result.terminationReason).c_str(),
      std::sqrt(out.found_pose_to_wrt_from.cov(0, 0)),
      std::sqrt(out.found_pose_to_wrt_from.cov(1, 1)),
      std::sqrt(out.found_pose_to_wrt_from.cov(2, 2)),
      mrpt::RAD2DEG(std::sqrt(out.found_pose_to_wrt_from.cov(3, 3))),
      mrpt::RAD2DEG(std::sqrt(out.found_pose_to_wrt_from.cov(4, 4))),
      mrpt::RAD2DEG(std::sqrt(out.found_pose_to_wrt_from.cov(5, 5))));

    tle_icp.stop();
    // ------------------------------------------------------
    // (end, run ICP)
    // ------------------------------------------------------

    // How far this registration landed from the prediction it started from.
    // Computed when the diagnostic log is on, and whenever the gate below is
    // armed, since the gate is exactly a threshold on these numbers.
    // The first registrations of a new map may need a higher quality:
    constexpr size_t MAX_POSES_AT_START = 10;
    const bool canRestartMap = params_.local_map_updates.enabled && !state_.map_has_been_loaded;
    const bool isFirstRegistration = canRestartMap && state_.estimated_trajectory.size() == 1;
    const bool isStart = canRestartMap && params_.min_icp_goodness_at_start > 0 &&
                         !hasMotionModel &&
                         state_.estimated_trajectory.size() <= MAX_POSES_AT_START;
    const double minGoodness =
      isStart ? std::max(params_.min_icp_goodness, params_.min_icp_goodness_at_start)
              : params_.min_icp_goodness;

    std::ostream * rgs = regGateStream();
    const bool gateArmed = params_.max_registration_mahalanobis > 0;
    double regMahalanobis = 0;
    if (rgs != nullptr || gateArmed) {
      const double stamp = mrpt::Clock::toDouble(scan_ref_time);
      double scanDt = 0;
      if (regGateLastStamp > 0) {
        scanDt = stamp - regGateLastStamp;
      }
      regGateLastStamp = stamp;

      const auto & found = out.found_pose_to_wrt_from.mean;
      double dx = 0;
      double dy = 0;
      double dz = 0;
      double dRotDeg = 0;
      double maha = 0;
      double mahaTrans = 0;
      double predSigma = 0;

      if (hasMotionModel) {
        const auto & pred = state_.last_motion_model_output->pose.mean;
        const auto & covInv = state_.last_motion_model_output->pose.cov_inv;
        dx = found.x() - pred.x();
        dy = found.y() - pred.y();
        dz = found.z() - pred.z();

        // MRPT parameterizes these covariances as [x y z yaw pitch roll].
        mrpt::math::CVectorFixedDouble<6> v;
        v[0] = dx;
        v[1] = dy;
        v[2] = dz;
        v[3] = mrpt::math::wrapToPi(found.yaw() - pred.yaw());
        v[4] = mrpt::math::wrapToPi(found.pitch() - pred.pitch());
        v[5] = mrpt::math::wrapToPi(found.roll() - pred.roll());
        dRotDeg = mrpt::RAD2DEG(std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5]));

        double q = 0;
        for (int i = 0; i < 6; i++) {
          for (int j = 0; j < 6; j++) {
            q += v[i] * covInv(i, j) * v[j];
          }
        }
        maha = std::sqrt(std::max(0.0, q));

        // Translation-only figure, from the conditional (not marginal) block:
        // cheaper than inverting, and enough to rank scans against each other.
        double qt = 0;
        for (int i = 0; i < 3; i++) {
          for (int j = 0; j < 3; j++) {
            qt += v[i] * covInv(i, j) * v[j];
          }
        }
        mahaTrans = std::sqrt(std::max(0.0, qt));

        for (int i = 0; i < 3; i++) {
          if (covInv(i, i) > 0) {
            predSigma = std::max(predSigma, 1.0 / std::sqrt(covInv(i, i)));
          }
        }
      }

      const double dTrans = std::sqrt(dx * dx + dy * dy + dz * dz);
      const double stepDist =
        (found.translation() - state_.last_lidar_pose.mean.translation()).norm();
      double impliedSpeed = 0;
      if (scanDt > 1e-6) {
        impliedSpeed = stepDist / scanDt;
      }
      double icpSigma = 0;
      for (int i = 0; i < 3; i++) {
        icpSigma = std::max(icpSigma, std::sqrt(out.found_pose_to_wrt_from.cov(i, i)));
      }

      regMahalanobis = maha;

      if (rgs != nullptr) {
        *rgs << regGateScanCounter++ << '\t' << mrpt::format("%.6f", stamp) << '\t'
             << mrpt::format("%.4f", scanDt) << '\t' << mrpt::format("%.4f", out.goodness) << '\t'
             << out.icp_iterations << '\t' << (hasMotionModel ? 1 : 0) << '\t'
             << mrpt::format("%.5f", dx) << '\t' << mrpt::format("%.5f", dy) << '\t'
             << mrpt::format("%.5f", dz) << '\t' << mrpt::format("%.5f", dTrans) << '\t'
             << mrpt::format("%.5f", dRotDeg) << '\t' << mrpt::format("%.4f", maha) << '\t'
             << mrpt::format("%.4f", mahaTrans) << '\t' << mrpt::format("%.4f", impliedSpeed)
             << '\t' << mrpt::format("%.5f", predSigma) << '\t' << mrpt::format("%.5f", icpSigma)
             << '\t' << (out.goodness >= minGoodness ? 1 : 0) << '\n';
      }
    }

    // A registration can be self-consistent and still be wrong: ICP reports a
    // perfect quality when it settles onto a plausible surface that is not the
    // one the robot is on. Quality cannot see that, because it measures how
    // well the pairings agree, not whether the answer is where the vehicle
    // could possibly be. The distance from the prediction can, so an
    // implausible correction is refused here and the existing "bad ICP" path
    // keeps the motion model instead.
    bool registrationPlausible = true;
    if (gateArmed && hasMotionModel && regMahalanobis > params_.max_registration_mahalanobis) {
      registrationPlausible = false;
      state_.registration_gate_rejected++;
      MRPT_LOG_WARN_FMT(
        "Registration refused: %.2f sigmas from the prediction (limit %.2f), ICP quality %.3f.",
        regMahalanobis, params_.max_registration_mahalanobis, out.goodness);
    }

    // Plausibility failures are a distinct rejection reason, tracked via
    // registration_gate_rejected above: they must not count as a bad ICP,
    // since that would also trip the empty-map bootstrap restart below on a
    // registration whose quality was actually fine.
    bool icpQualityGood = out.goodness >= minGoodness;

    // This one does count as a bad ICP: over a surface that does not hold some
    // rotation (e.g. flat ground), the pairings fit whatever the pose is.
    if (
      icpQualityGood && rotatesMoreThanGyroscope(
                          out.found_pose_to_wrt_from.mean, mrpt::Clock::toDouble(scan_ref_time))) {
      icpQualityGood = false;
      state_.registration_gyro_rejected++;
      MRPT_LOG_WARN_FMT(
        "Registration refused: it turns more than the gyroscope allows, ICP quality %.3f.",
        out.goodness);
    }
    const bool icpIsGood = icpQualityGood && registrationPlausible;

    if (std::ostream * pds = priorDiagStream(); pds != nullptr) {
      const auto & mm = state_.last_motion_model_output;
      double xyzInfoMin = 0;
      if (mm) {
        xyzInfoMin =
          std::min({mm->pose.cov_inv(0, 0), mm->pose.cov_inv(1, 1), mm->pose.cov_inv(2, 2)});
      }
      const auto & finalPose = icp_result.optimal_tf.mean;
      mrpt::poses::CPose3D priorMean = mrpt::poses::CPose3D(in.init_guess_local_wrt_global);
      mrpt::math::CMatrixDouble66 priorInf;
      priorInf.setZero();
      if (in.prior.has_value()) {
        priorMean = in.prior->mean;
        priorInf = in.prior->cov_inv;
      }
      // Residual of the prior at the solution, as the solver defines it:
      const auto ePrior = mrpt::poses::Lie::SE<3>::log(finalPose - priorMean);

      std::ostream & o = *pds;
      o << mrpt::format("%.6f", mrpt::Clock::toDouble(scan_ref_time)) << ","
        << static_cast<int>(in.align_kind) << "," << (hasMotionModel ? 1 : 0) << "," << (mm ? 1 : 0)
        << "," << mrpt::format("%.9g", xyzInfoMin) << "," << state_.step_counter_post_relocalization
        << "," << (in.prior.has_value() ? 1 : 0) << "," << params_.icp_prior_weight << ","
        << (diagOverride2d ? 1 : 0) << "," << (diagGyroPrior ? 1 : 0) << "," << out.goodness << ","
        << out.icp_iterations << "," << (icpIsGood ? 1 : 0);
      writeSolverDiagnostics(o);
      writePose(o, mrpt::poses::CPose3D(in.init_guess_local_wrt_global));
      writePose(o, priorMean);
      writePose(o, finalPose);
      for (int i = 0; i < 6; i++) {
        o << "," << mrpt::format("%.9g", ePrior[i]);
      }
      writeUpperTriangle(o, priorInf);
#if defined(MP2P_ICP_HAS_MEASUREMENT_INFORMATION)
      writeUpperTriangle(o, icp_result.measurement_information);
#else
      o << std::string(21, ',');
#endif
      writeUpperTriangle(o, out.found_pose_to_wrt_from.cov);
      o << "\n";
      o.flush();
    }

    state_.last_icp_was_good = icpQualityGood;
    if (!icpQualityGood) {
      state_.registration_icp_rejected++;
    }
    state_.last_icp_quality = out.goodness;
    state_.last_icp_iterations = out.icp_iterations;

    if (params_.adaptive_decimation.enabled) {
      state_.adaptive_decimation.addRegistrationQuality(
        mrpt::Clock::toDouble(this_obs_tim), out.goodness, params_.adaptive_decimation);
    }

    restartFromScratch = !icpQualityGood && isFirstRegistration;

    // A registration that is not accepted, either for its low quality or for
    // being refused, must still advance the pose. Freezing it leaves a hole
    // that any downstream resampling fills by interpolating straight through
    // the interval, which reintroduces the very motion that was rejected and
    // spreads it over the neighbors as well. The motion model's own
    // prediction is the best remaining estimate of where the vehicle went.
    const bool usePrediction = !icpIsGood && hasMotionModel && !restartFromScratch;
    state_.last_pose_from_prediction = usePrediction;

    // Neither registered nor predicted: the pose cannot move. If it persists,
    // no later scan can register either, so restart the local map here:
    if (!icpIsGood && !usePrediction && !restartFromScratch) {
      state_.consecutive_stalled_scans++;
    } else {
      state_.consecutive_stalled_scans = 0;
    }
    recoverFromStallNow =
      params_.stall_recovery.enabled &&
      state_.consecutive_stalled_scans >= params_.stall_recovery.after_n_scans && canRestartMap;
    // Nor is a map worth keeping whose first scans do not fit together:
    restartUnreliableStart = !icpQualityGood && isStart && !restartFromScratch;

    if (icpIsGood && params_.prior_cov_from_innovation.enabled && in.prior.has_value()) {
      updatePriorInnovationStats(in, icp_result, mrpt::Clock::toDouble(scan_ref_time));
    }

    if (icpIsGood) {
      updateGyroClockCheck(out.found_pose_to_wrt_from.mean, mrpt::Clock::toDouble(scan_ref_time));

      state_.last_lidar_pose = out.found_pose_to_wrt_from;
      state_.last_lidar_pose_stamp = mrpt::Clock::toDouble(scan_ref_time);
      state_.last_registered_lidar_pose = state_.last_lidar_pose.mean;
      state_.last_registered_lidar_pose_stamp = state_.last_lidar_pose_stamp;
      if (params_.prior_cov_from_innovation.enabled) {
        state_.prior_innovation_anchor = state_.last_lidar_pose;
        state_.prior_innovation_anchor_stamp = state_.last_lidar_pose_stamp;
      }
    } else if (usePrediction) {
      state_.last_lidar_pose.copyFrom(state_.last_motion_model_output->pose);
      state_.last_lidar_pose_stamp = mrpt::Clock::toDouble(scan_ref_time);
    }

    // Learned covariance of this registration, if enabled: queued before the
    // scan joins the window, so it is evaluated against the previous scans.
    std::optional<std::shared_future<mrpt::math::CMatrixDouble66>> learnedCov;
#if defined(MOLA_LO_HAS_MP2P_LEARNED_COVARIANCE)
    if (state_.learned_cov) {
      ProfilerEntry tle_lc(profiler_, "onLidar.3b.learned_covariance_submit");
      if (icpIsGood) {
        learnedCov =
          submitLearnedCovariance(*observation, in, icp_result, out.found_pose_to_wrt_from);
      }
      if (icpIsGood || usePrediction) {
        pushLearnedCovarianceWindow(*observation, state_.last_lidar_pose.mean);
      }
    }
#endif

    // Update velocity model:
    // Snapshot before it gets decremented below, so the map-freeze check
    // further down still sees this step as part of the recovery window.
    const uint32_t stepCounterPostRelocalization = state_.step_counter_post_relocalization;

    if (icpIsGood) {
      // Good ICP, update state estimation filter with new data from ICP:

      if (startsAfterGap) {
        // The estimator knows nothing of the motion in the gap: do not let it join both sides,
        // whether the start of the registration was a place found in the map or not.
        resetNavStateMotion();
        restartPlausibilityCheck();
      }

      // Skip during post-relocalization, except its last step (unless it is
      // also the first one): the next scan already takes its initial guess
      // from the state estimator, which must then know where we are.
      const auto & il = params_.initial_localization;
      const uint32_t relocWindow = std::max(
        il.additional_uncertainty_after_reloc_how_many_timesteps,
        il.additional_map_freeze_after_reloc_how_many_timesteps);
      if (
        state_.step_counter_post_relocalization == 0 ||
        (state_.step_counter_post_relocalization == 1 && relocWindow > 1)) {
        // Do integrate info:
        if (learnedCov) {
#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_FUSE_POSE_DEFERRED)
          state_.navstate_fuse->fuse_pose_deferred(
            scan_ref_time, out.found_pose_to_wrt_from.mean, *learnedCov,
            params_.frameForStateEstimator());
#else
          // An older mola_kernel: wait for the covariance here.
          state_.navstate_fuse->fuse_pose(
            scan_ref_time,
            mrpt::poses::CPose3DPDFGaussian(out.found_pose_to_wrt_from.mean, learnedCov->get()),
            params_.frameForStateEstimator());
#endif
        } else {
          state_.navstate_fuse->fuse_pose(
            scan_ref_time, out.found_pose_to_wrt_from, params_.frameForStateEstimator());
        }
        state_.last_fused_scan_ref_time = scan_ref_time;
      }
      if (state_.step_counter_post_relocalization > 0) {
        state_.step_counter_post_relocalization--;
      }

    } else {
      // Bad ICP:
      // Was: state_.navstate_fuse->reset();
      // Do not reset state estimation in order to allow it to fuse other sensor sources.
    }

    // Update trajectory too. A rejected registration contributes the prediction
    // instead of nothing: an estimated pose is better than a gap, which the
    // consumer would have to fill by guessing anyway.
    if (icpIsGood || usePrediction) {
      auto lck = mrpt::lockHelper(state_trajectory_mtx_);
      state_.estimated_trajectory.insert(scan_ref_time, state_.last_lidar_pose.mean);
    }

    if (icpIsGood) {
      checkInitialLevel(mrpt::Clock::toDouble(scan_ref_time), state_.last_lidar_pose.mean);
    }

    // Close the preintegration interval at this newly-committed pose. Only on a
    // good ICP: the estimator trusts the odometry's RELATIVE attitude, so a
    // failed registration must not enter the window.
    if (icpIsGood && params_.imu_gravity_correction.map_gravity.enabled && hasMotionModel) {
      closeMapGravityInterval(
        mrpt::Clock::toDouble(scan_ref_time), state_.last_lidar_pose.mean,
        state_.last_motion_model_output->twist);
    }

    // If that solve asked for the map frame to be leveled, do it here: before
    // this scan reaches the local map or the simplemap, so nothing is ever
    // written in the frame that is about to be replaced.
    applyMapFrameRelevel();

    if (icpIsGood) {
      updateRayCorrection(sf, fullCloudForVizAndPublish, scan_ref_time);
    }

    // Update for stats in CSV format:
    {
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);
      state_.parameter_source.updateVariable("icp_iterations", out.icp_iterations);
      state_.parameter_source.updateVariable(
        "twistCorrectionCount", static_cast<double>(twistCorrectionCount));
      state_.parameter_source.updateVariable("icp_quality", state_.last_icp_quality);
    }

    // Adaptive threshold method:
    // Only update on good ICP: a bad ICP may have converged to a local minimum
    // near the initial guess, yielding an artificially small motion model error
    // that would incorrectly shrink the search threshold.
    if (params_.adaptive_threshold.enabled && icpIsGood) {
      doUpdateAdaptiveThreshold();

      MRPT_LOG_DEBUG_STREAM("Adaptive threshold: sigma=" << state_.adapt_thres_sigma);

    }  // end adaptive threshold

    {
      thread_local auto MOLA_LO_DEBUG_ICP_QUALITY =
        mrpt::get_env<bool>("MOLA_LO_DEBUG_ICP_QUALITY", false);
      if (MOLA_LO_DEBUG_ICP_QUALITY) {
        printf(
          "[LidarOdometry] pathStep=%zu timestamp=%s goodness=%.3f minRequired=%.3f "
          "iters=%u termReason=%s isGood=%d adapt_thres_sigma=%.4f consecutive_bad=%d\n",
          state_.estimated_trajectory.size(), mrpt::system::dateTimeToString(this_obs_tim).c_str(),
          out.goodness, minGoodness, out.icp_iterations,
          mrpt::typemeta::enum2str(icp_result.terminationReason).c_str(), icpIsGood ? 1 : 0,
          state_.adapt_thres_sigma, state_.consecutive_bad_icps);
      }
    }

    // Sustained-failure recovery for the adaptive threshold (opt-in).
    // The rule above never updates sigma on a bad ICP, which is correct
    // for isolated failures but creates a deadlock under sustained failure: with
    // sigma frozen small, the matcher window stays tight and ICP cannot find
    // enough correspondences to recover. When enabled, after a streak of bad
    // ICPs we grow sigma multiplicatively (capped at maximum_sigma) to enlarge
    // the correspondence search radius for the next attempt.
    // A plausibility rejection is not an ICP failure and must not feed this
    // rule. ICP found correspondences and converged; the answer was refused
    // for being somewhere the vehicle could not be. Widening the search radius
    // in response is exactly backwards, and counting it as sustained failure
    // drives sigma to its maximum, which is the documented way to lock onto a
    // self-consistent but wrong registration.
    if (icpIsGood || !registrationPlausible) {
      state_.consecutive_bad_icps = 0;
    } else {
      state_.consecutive_bad_icps++;

      if (
        params_.adaptive_threshold.enabled &&
        params_.adaptive_threshold.recover_on_sustained_failure &&
        state_.consecutive_bad_icps >= params_.adaptive_threshold.recover_after_n_bad) {
        if (state_.adapt_thres_sigma == 0) {
          state_.adapt_thres_sigma = params_.adaptive_threshold.initial_sigma;
        }
        const double new_sigma = std::min(
          state_.adapt_thres_sigma * params_.adaptive_threshold.recover_growth_factor,
          params_.adaptive_threshold.maximum_sigma);
        if (new_sigma > state_.adapt_thres_sigma) {
          MRPT_LOG_THROTTLE_WARN_FMT(
            2.0,
            "Sustained ICP failure (n=%d, q=%.2f): widening adaptive threshold "
            "sigma %.3f -> %.3f m to recover correspondences",
            state_.consecutive_bad_icps, state_.last_icp_quality, state_.adapt_thres_sigma,
            new_sigma);
          state_.adapt_thres_sigma = new_sigma;
          // Reset counter so the KISS-ICP EMA has N bad frames of breathing
          // room before the next growth event; without this, every subsequent
          // bad ICP would immediately re-trigger recovery and sigma would lock
          // at maximum_sigma indefinitely.
          state_.consecutive_bad_icps = 0;
        }
      }
    }

    // Create keyframe deciders on first usage:
    if (!state_.kf_decider_local_map) {
      state_.kf_decider_local_map.emplace(params_.local_map_updates);
    }

    if (!state_.kf_decider_simplemap) {
      state_.kf_decider_simplemap.emplace(params_.simplemap);
    }

    // Use the lidar sensor pose (in world frame) as the distance-checker key.
    // This correctly handles moving lidars and non-repetitive scan patterns,
    // since the sensor itself -- not the base_link -- determines coverage.
    const mrpt::poses::CPose3D sensorPoseInVehicle = obs->getSensorPose();
    const mrpt::poses::CPose3D lidarPoseInWorld = state_.last_lidar_pose.mean + sensorPoseInVehicle;

    const double obsTimestamp = mrpt::Clock::toDouble(obs->timestamp);

    // Create a new KF if we are far enough from the existing ones:
    const auto decisionLocalMap =
      state_.kf_decider_local_map->check(params_.local_map_updates, lidarPoseInWorld, obsTimestamp);

    const bool distFarEnoughLocal = decisionLocalMap.create;
    const double euclidean_dist_since_last = decisionLocalMap.translation;
    const double rot_since_last = decisionLocalMap.rotation;

    // Reuse the post-relocalization recovery window/counter (see
    // additional_map_freeze_after_reloc_how_many_timesteps): only actually
    // freezes anything when that parameter is >0, so leaving it at its
    // default of 0 is a no-op regardless of
    // additional_uncertainty_after_reloc_how_many_timesteps's own value.
    // Use the pre-decrement snapshot so the last step of the recovery window
    // (where pose fusion was still suppressed above) also freezes the map.
    const bool mapFrozenPostReloc =
      params_.initial_localization.additional_map_freeze_after_reloc_how_many_timesteps > 0 &&
      stepCounterPostRelocalization > 0;

    // clang-format off
    updateLocalMap =
      (icpIsGood &&
       // Only if we are in mapping mode:
       params_.local_map_updates.enabled &&
       // skip map update for the special ICP alignment without motion model
       hasMotionModel &&
       distFarEnoughLocal &&
       !mapFrozenPostReloc
       );
    // clang-format on

    if (auto * gs = mapGateStream(); gs) {
      double wNorm = 0;
      double obsRadius = 0;
      {
        auto lckImu = mrpt::lockHelper(imu_state_mtx_);
        const auto vars = state_.parameter_source.getVariableValues();
        const auto readVar = [&vars](const char * name) {
          const auto it = vars.find(name);
          return it != vars.end() ? it->second : 0.0;
        };
        const double wx = readVar("wx");
        const double wy = readVar("wy");
        const double wz = readVar("wz");
        wNorm = std::sqrt(wx * wx + wy * wy + wz * wz);
        obsRadius = readVar("ESTIMATED_OBSERVATION_RADIUS");
      }
      *gs << mapGateScanCounter++ << '\t' << obsTimestamp << '\t' << wNorm << '\t' << obsRadius
          << '\t' << params_.local_map_updates.min_translation_between_keyframes << '\t'
          << params_.local_map_updates.min_rotation_between_keyframes << '\t'
          << euclidean_dist_since_last << '\t' << mrpt::RAD2DEG(rot_since_last) << '\t'
          << (distFarEnoughLocal ? 1 : 0) << '\t' << (icpIsGood ? 1 : 0) << '\t'
          << (hasMotionModel ? 1 : 0) << '\t' << (params_.local_map_updates.enabled ? 1 : 0) << '\t'
          << (mapFrozenPostReloc ? 1 : 0) << '\t' << (updateLocalMap ? 1 : 0) << '\n';
    }

    if (updateLocalMap) {
      state_.kf_decider_local_map->insert(lidarPoseInWorld, obsTimestamp);

      if (
        params_.local_map_updates.max_distance_to_keep_keyframes > 0 &&
        (state_.localmap_check_removal_counter++ >=
         params_.local_map_updates.check_for_removal_every_n)) {
        const ProfilerEntry tleCleanup(profiler_, "onLidar.distant_kfs_cleanup");

        state_.localmap_check_removal_counter = 0;

        const auto nInit = state_.kf_decider_local_map->size();

        state_.kf_decider_local_map->removeAllFartherThan(
          lidarPoseInWorld, params_.local_map_updates.max_distance_to_keep_keyframes);

        const auto nFinal = state_.kf_decider_local_map->size();
        MRPT_LOG_DEBUG_STREAM("removeAllFartherThan: " << nInit << " => " << nFinal << " KFs");

        for (auto & decider : state_.kf_decider_between_keyframes) {
          decider.removeAllFartherThan(
            lidarPoseInWorld, params_.local_map_updates.max_distance_to_keep_keyframes);
        }
      }
    }

    // Optional insertions between keyframes, each pipeline with its own
    // distance policy, measured against the keyframes and its own scans:
    const auto & bkAllOpts = params_.local_map_updates.between_keyframes;
    if (state_.kf_decider_between_keyframes.empty()) {
      for (const auto & opts : bkAllOpts) {
        state_.kf_decider_between_keyframes.emplace_back(opts);
      }
    }
    for (size_t i = 0; i < state_.obs2map_merge_between_keyframes.size(); i++) {
      const auto & bkOpts = bkAllOpts.at(i);
      auto & bkDecider = state_.kf_decider_between_keyframes.at(i);
      if (updateLocalMap) {
        bkDecider.insert(lidarPoseInWorld, obsTimestamp);
        continue;
      }
      if (state_.obs2map_merge_between_keyframes.at(i).empty()) {
        continue;
      }
      if (feedsKeyframeMap(state_.obs2map_merge_between_keyframes.at(i), *state_.local_map)) {
        MRPT_LOG_ONCE_INFO(
          "Nothing is inserted between keyframes into a mola::KeyframePointCloudMap, since each "
          "insertion would be one more keyframe.");
        continue;
      }
      // The keyframe conditions, with the other distance test. An empty decider
      // accepts any pose, so the distance that means never is tested apart:
      if (
        icpIsGood && params_.local_map_updates.enabled && hasMotionModel && !mapFrozenPostReloc &&
        bkOpts.min_translation_between_keyframes <
          Parameters::MapUpdateOptions::NEVER_BETWEEN_KEYFRAMES &&
        bkDecider.check(bkOpts, lidarPoseInWorld, obsTimestamp).create) {
        bkDecider.insert(lidarPoseInWorld, obsTimestamp);
        updateBetweenKeyframes.push_back(i);
      }
    }

    // Same shared policy as the local map above, but with the simplemap's own
    // (independently tuned) thresholds and time window:
    const auto decisionSimpleMap =
      state_.kf_decider_simplemap->check(params_.simplemap, lidarPoseInWorld, obsTimestamp);

    distance_enough_sm = decisionSimpleMap.create;

    // clang-format off
    updateSimpleMap =
      params_.simplemap.generate &&
      (icpIsGood &&
       (distance_enough_sm || params_.simplemap.add_non_keyframes_too) &&
       !mapFrozenPostReloc
       );
    // clang-format on

    pushToSharedKeyframeMapNow =
      static_cast<bool>(state_.shared_keyframe_map_sink) && icpIsGood && distance_enough_sm;

    if ((updateSimpleMap || pushToSharedKeyframeMapNow) && distance_enough_sm) {
      // Advance the keyframe-sparsity reference point even when
      // simplemap.generate is disabled, as long as something (the sink)
      // still needs the distance_enough_sm criterion to actually behave as
      // "sparse" instead of always firing (an empty checker reports every
      // pose as "far enough"):
      state_.kf_decider_simplemap->insert(lidarPoseInWorld, obsTimestamp);
    }

    MRPT_LOG_DEBUG_FMT(
      "Since last KF: dist=%5.03f m rotation=%.01f deg updateLocalMap=%s "
      "updateSimpleMap=%s",
      euclidean_dist_since_last, mrpt::RAD2DEG(rot_since_last), updateLocalMap ? "YES" : "NO",
      updateSimpleMap ? "YES" : "NO");

  }  // end: yes, we can do ICP

  // If this was a bad ICP, and we just started with an empty map, re-start again.
  // Do NOT restart if a starting map was loaded (from start-up config, or via
  // a runtime map_load() service call): that would wipe the loaded map.
  if (restartFromScratch || recoverFromStallNow || restartUnreliableStart) {
    // The motion of the refused scans will be missing between the poses before
    // and after:
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    if (state_.initial_level_check) {
      state_.initial_level_check->clear_poses();
    }
  }
  if (restartFromScratch || restartUnreliableStart) {
    // Nor are the keyframes of the refused map to be kept. Nothing was loaded,
    // so all of them are:
    auto lckSM = mrpt::lockHelper(state_simplemap_mtx_);
    state_.reconstructed_simplemap.clear();
    state_.kf_decider_simplemap.reset();
  }
  if (restartFromScratch) {
    restartLocalMapFromScratch();
    updateLocalMap = false;
    updateBetweenKeyframes.clear();
  }

  if (recoverFromStallNow || restartUnreliableStart) {
    if (recoverFromStallNow) {
      recoverFromStall();
    } else {
      MRPT_LOG_WARN_FMT(
        "The first scans do not fit well (ICP quality %.3f), re-starting the local map",
        state_.last_icp_quality);
      restartLocalMapAtLastPose();
    }
    updateLocalMap = false;
    updateBetweenKeyframes.clear();
    updateSimpleMap = false;
  }

  // Stage 3: a new keyframe into the local map, or a top-up of some of its
  // layers between keyframes:
  for (const size_t i : updateBetweenKeyframes) {
    insertScanIntoLocalMap(
      sf, *observation, scan_ref_time, state_.obs2map_merge_between_keyframes.at(i));
  }
  if (updateLocalMap) {
    insertScanIntoLocalMap(sf, *observation, scan_ref_time, state_.obs2map_merge);

#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
    // Kept to insert it again into a rebuilt local map:
    if (local_map_correction_source_) {
      MethodState::LocalMapInsertion ins;
      ins.stamp = scan_ref_time;
      ins.robot_pose = state_.last_lidar_pose.mean;
      ins.sensor_pose = obs->getSensorPose();
      ins.obs_timestamp = mrpt::Clock::toDouble(obs->timestamp);
      ins.observation = *observation;  // shallow copy of the layers
      // Without what the scan does not keep after its ICP (e.g. full clouds):
      mp2p_icp_filters::apply_filter_pipeline(state_.pc_filter3, ins.observation);
      auto & q = state_.recent_local_map_insertions;
      q.push_back(std::move(ins));
      // Bounded, in case the central map stops accepting keyframes. Dropping
      // one that a rebuild needs would leave a gap in it: no rebuild then.
      constexpr std::size_t MAX_RECENT_INSERTIONS = 1000;
      if (q.size() > MAX_RECENT_INSERTIONS) {
        invalidateLocalMapRebuild();
      }
    }
#endif
  }

  // Stage 4: optional simplemap, and shared keyframe map:
  if (updateSimpleMap) {
    doUpdateSimpleMap(
      sf, distance_enough_sm, observation, scan_ref_time, fullCloudForVizAndPublish);
  }

  // The scan inserted into the local map, to whoever observes them. Last, so
  // a failing observer cannot cost this scan its local map or simplemap
  // update; and its failure is not the odometry's.
  if (updateLocalMap && local_map_scan_callback_ && fullCloudForVizAndPublish) {
    try {
      local_map_scan_callback_(
        scan_ref_time, state_.last_lidar_pose.mean, fullCloudForVizAndPublish,
        preprocessed->usedEarlyDeskew && localMapScansAreDeskewed_locked());
    } catch (const std::exception & e) {
      MRPT_LOG_WARN_STREAM("LocalMapScanCallback threw, ignored: " << e.what());
    }
  }

  // Build the keyframe request while holding state_mtx_; the actual sink call
  // is deferred to after all state accesses so state_mtx_ can be released first:
  if (pushToSharedKeyframeMapNow) {
    mola::SharedKeyframeMap::KeyframeInsertRequest req;
    req.timestamp = scan_ref_time;
    // A DEDICATED source_frame_id, distinct from params_.publish_reference_frame:
    // that one is shared by the dense, every-good-ICP-scan fuse_pose() calls (for
    // short-term prediction), which tie every such scan absolutely to
    // F(publish_reference_frame). Reusing the same frame here would let the sink's
    // anchor-once tie collide with that dense, already-present tie on the very
    // same (relocalization-seeded) first keyframe, which produced a
    // gtsam::IndeterminantLinearSystemException at startup in practice.
    req.source_frame_id = params_.publish_reference_frame + "_kf";
    // state_.last_lidar_pose is this instance's own odometry estimate (in its
    // own, possibly drift-prone frame), exactly as written to the self-built
    // simplemap: the sink chains it via *relative* motion, not absolute.
    req.pose_in_source = state_.last_lidar_pose;
    // Enrich the shared keyframe with the same "metadata" comment (bbox + the
    // local velocity buffer) the self-built simplemap carries, so downstream
    // consumers can deskew the raw scan with the per-keyframe velocity window:
    req.observations = sf;
    appendKeyframeMetadataObs(req.observations, scan_ref_time, *observation);
    req.quality = std::clamp(state_.last_icp_quality, 0.0, 1.0);
    pendingKfReq = std::move(req);
    pendingKfSink = state_.shared_keyframe_map_sink;
  }

  // Stage 5: publish, and update the GUI:
  publishScanResults(*preprocessed, scan_ref_time, lckState);

  // All state_ accesses are done; release state_mtx_ before invoking the sink
  // so it no longer blocks other state-mutex users during IPC/slow operations:
  if (pendingKfReq) {
    updateStatusSnapshot();
    lckState.unlock();
    try {
      const auto kfId = pendingKfSink->requestInsertKeyframe(*pendingKfReq);
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
      if (kfId && local_map_correction_source_) {
        lckState.lock();
        onKeyframePushed(
          *kfId, pendingKfReq->timestamp, pendingKfReq->pose_in_source.mean, localMapGeneration);
        lckState.unlock();
      }
#else
      (void)kfId;
#endif
    } catch (const std::exception & e) {
      MRPT_LOG_WARN_STREAM(
        "shared keyframe map push failed at t="
        << mrpt::system::dateTimeToString(pendingKfReq->timestamp) << ": " << e.what());
    } catch (...) {
      MRPT_LOG_WARN_STREAM(
        "shared keyframe map push failed at t="
        << mrpt::system::dateTimeToString(pendingKfReq->timestamp) << " (unknown exception)");
    }
  }
}

void LidarOdometry::applyObservationFilters(
  mp2p_icp::metric_map_t & observation, const bool useEarlyDeskew,
  mrpt::maps::CPointsMap::Ptr & fullCloud)
{
  if (useEarlyDeskew) {
    ProfilerEntry tle1(profiler_, "onLidar.1.deskew_early");
    {
      // FilterDeskew snapshots the localVelocityBuffer that the IMU thread
      // appends to (one collect_samples_around_reference_time() call; the
      // per-point work afterwards runs on that private copy). The lock spans
      // the pipeline because the snapshot happens inside the filter:
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);
      mp2p_icp_filters::apply_filter_pipeline(state_.pc_deskew, observation, profiler_);
    }
    // Now observation has a "deskewed" layer with the full cloud deskewed.
  } else if (const auto it = observation.layers.find("raw"); it != observation.layers.end()) {
    // Fallback. Looked up, not indexed: an observation without a "raw" layer
    // must not get an empty one, nor an empty "deskewed".
    observation.layers["deskewed"] = it->second;
  }

  fullCloud.reset();
  if (observation.layers.count("deskewed") != 0) {
    auto pts = observation.point_layer("deskewed");
    if (pts) {
      fullCloud = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(pts);
    }
  }

  {
    ProfilerEntry tle1(profiler_, "onLidar.1.filter_1st");
    mp2p_icp_filters::apply_filter_pipeline(state_.pc_filter1, observation, profiler_);
  }

  {
    ProfilerEntry tle1(profiler_, "onLidar.1.filter_2nd");
    mp2p_icp_filters::apply_filter_pipeline(state_.pc_filter2, observation, profiler_);
  }
}

std::optional<LidarOdometry::PreprocessedScan> LidarOdometry::preprocessScan(
  const CObservation & obs, const mrpt::obs::CSensoryFrame & sf)
{
  // Refresh dyn. variables used in the mp2p_icp pipelines:
  updatePipelineDynamicVariables(obs.timestamp);

  if (isLoggingLevelVisible(mrpt::system::LVL_DEBUG)) {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    MRPT_LOG_DEBUG_STREAM("Dynamic variables: " << state_.parameter_source.printVariableValues());
  }

  // Extract points from observation:
  auto observation = observationFromRawSensor(sf);

  // Keep a copy of "raw" for visualization in the GUI:
  mp2p_icp::metric_map_t observationRawForViz;
  if (observation->layers.count("raw") != 0) {
    observationRawForViz.layers["raw"] = observation->layers.at("raw");
  }

  // Filter/segment the point cloud (optional, but normally will be present):

  if (!state_.pc_prefilter.empty()) {  // optional pre-filter stage
    ProfilerEntry tle1(profiler_, "onLidar.1.filter_pre");
    mp2p_icp_filters::apply_filter_pipeline(state_.pc_prefilter, *observation, profiler_);
  }

  switchDeskewToImuIfAvailable_locked();

  // Use early deskew?
  const bool use_early_deskew =
    !state_.pc_deskew.empty() && (!params_.optimize_twist || isPipelineUsingIMU_locked());

  // The input of the filters, in case they must run again (shallow copy: the
  // filters write their results into new layers, or clear them first):
  std::optional<mp2p_icp::metric_map_t> observationBeforeFilters;
  if (params_.sparse_scan_refilter.enabled) {
    observationBeforeFilters = *observation;
  }

  // Keep reference to the deskewed or raw cloud for viz/publish:
  // (shallow copy, just the shared_ptr). Never modified after this point:
  // LocalMapScanCallback consumers keep the pointer and read it later.
  mrpt::maps::CPointsMap::Ptr fullCloudForVizAndPublish;

  uint64_t withoutDeskewBefore = cloudsWithoutDeskew_locked();
  applyObservationFilters(*observation, use_early_deskew, fullCloudForVizAndPublish);

  // A scan that left almost nothing to register, e.g. because the sensor
  // suddenly sees only nearby surfaces and the range filter still follows the
  // radius of earlier scans: filter it again with its own radius.
  if (observationBeforeFilters) {
    if (const auto radius = sparseScanRadius(*observation, *observationBeforeFilters); radius) {
      const double radiusBefore = state_.estimated_observation_radius.value_or(0);
      *observation = *observationBeforeFilters;
      {
        auto lckImu = mrpt::lockHelper(imu_state_mtx_);
        for (const char * name :
             {"ESTIMATED_OBSERVATION_RADIUS", "ESTIMATED_SENSOR_MAX_RANGE",
              "INSTANTANEOUS_OBSERVATION_RADIUS", "INSTANTANEOUS_SENSOR_MAX_RANGE"}) {
          state_.parameter_source.updateVariable(name, *radius);
        }
        state_.parameter_source.realize();
      }
      withoutDeskewBefore = cloudsWithoutDeskew_locked();
      applyObservationFilters(*observation, use_early_deskew, fullCloudForVizAndPublish);
      state_.sparse_scan_refilters++;

      MRPT_LOG_THROTTLE_WARN_FMT(
        2.0,
        "Too few points in layer '%s' (< %u): filtered the scan again with its own observation "
        "radius, %.2f m instead of %.2f m.",
        params_.sparse_scan_refilter.check_layer_name.c_str(),
        params_.sparse_scan_refilter.minimum_point_count, *radius, radiusBefore);
    }
  }

  // Counted here because the warning of the filter is throttled:
  const bool motionNotFound = cloudsWithoutDeskew_locked() > withoutDeskewBefore;
  if (motionNotFound) {
    state_.scans_without_deskew++;
  }

  // Scans taken while turning are less reliable if not de-skewed with an IMU, so
  // a pipeline may feed the map less often with them:
  {
    // The final pass is only for the keyframes:
    const bool usesImu = deskewsWithImu(state_.pc_deskew) || deskewsWithImu(state_.pc_filter1) ||
                         deskewsWithImu(state_.pc_filter2);
    const bool deskewedWithImu =
      usesImu && !motionNotFound && hasPointTimes(observationRawForViz, "raw");
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    state_.parameter_source.updateVariable("DESKEW_WITHOUT_IMU", deskewedWithImu ? 0 : 1);
    state_.parameter_source.realize();
  }

  // Update sensor max range from the obs map layers:
  if (!doUpdateEstimatedObservationRadius(*observation)) {
    // Every filtered layer is empty. The range filter is derived from this
    // same radius, so when the scene outgrows it faster than the radius can
    // follow (e.g. a fast climb away from nearby surroundings) all points are
    // cut and the radius would never update again. Recover from the raw scan.
    doUpdateEstimatedObservationRadius(observationRawForViz);
  }

  // check observation validity:
  {
    const ProfilerEntry tleValid(profiler_, "onLidar.2.copy_vars");
    if (const bool obsValid = doCheckIsValidObservation(*observation); !obsValid) {
      MRPT_LOG_WARN_FMT(
        "Observation discarded as non-valid for pathStep=%zu, timestamp=%s UTC",
        state_.estimated_trajectory.size(), mrpt::system::dateTimeToString(obs.timestamp).c_str());

      return std::nullopt;
    }
  }

  if (observation->empty()) {
    MRPT_LOG_WARN_STREAM(
      "Observation of type `" << obs.GetRuntimeClass()->className
                              << "` could not be converted into a "
                                 "pointcloud. Doing nothing.");
    return std::nullopt;
  }

  PreprocessedScan out;
  out.observation = std::move(observation);
  out.observationRawForViz = std::move(observationRawForViz);
  out.fullCloudForVizAndPublish = std::move(fullCloudForVizAndPublish);
  out.usedEarlyDeskew = use_early_deskew;
  return out;
}

void LidarOdometry::startMapAtFirstScan(
  const CObservation & obs, const mrpt::Clock::time_point & scan_ref_time)
{
  const auto firstKfPose = state_.initial_pose.value_or(
    mrpt::poses::CPose3D(params_.initial_localization.fixed_initial_pose));

  // Update trajectory too:
  {
    auto lck = mrpt::lockHelper(state_trajectory_mtx_);
    state_.estimated_trajectory.insert(scan_ref_time, firstKfPose);
  }

  // Define the current robot pose at the first KF with minimal uncertainty
  // (cannot be zero).
  mrpt::poses::CPose3DPDFGaussian initPose;
  initPose.mean = firstKfPose;
  initPose.cov.setDiagonal(1e-12);

  // A pose that came from the state estimator is not fused back into it:
  // it would count the same information twice, with a near-zero covariance.
  if (params_.initial_localization.method != InitLocalization::FromStateEstimator) {
    state_.navstate_fuse->fuse_pose(scan_ref_time, initPose, params_.frameForStateEstimator());
  }

  // Seed last_lidar_pose and the simplemap keyframe decider with the origin
  // so the next scan's distance check starts from here rather than from
  // "empty" (an empty decider asks for a keyframe at every pose, which would
  // spuriously fire a second keyframe on the very next scan):
  state_.last_lidar_pose = initPose;
  state_.last_lidar_pose_stamp = mrpt::Clock::toDouble(scan_ref_time);
  state_.last_registered_lidar_pose = state_.last_lidar_pose.mean;
  state_.last_registered_lidar_pose_stamp = state_.last_lidar_pose_stamp;
  if (params_.prior_cov_from_innovation.enabled) {
    state_.prior_innovation_anchor = initPose;
    state_.prior_innovation_anchor_stamp = state_.last_lidar_pose_stamp;
  }
  if (!state_.kf_decider_simplemap) {
    state_.kf_decider_simplemap.emplace(params_.simplemap);
  }
  {
    const mrpt::poses::CPose3D sensorPoseInVehicle = obs.getSensorPose();
    state_.kf_decider_simplemap->insert(
      state_.last_lidar_pose.mean + sensorPoseInVehicle, mrpt::Clock::toDouble(obs.timestamp));
  }
}

void LidarOdometry::restartLocalMapFromScratch()
{
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
  invalidateLocalMapRebuild();
#endif
  // Re-start the local map:
  {
    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
    state_.local_map->clear();
  }
  {
    auto lckTraj = mrpt::lockHelper(state_trajectory_mtx_);
    state_.estimated_trajectory.clear();
  }
  state_.resetGuiPath();
  state_.last_icp_was_good = true;

  // The vehicle may have moved since the estimator gave the initial pose:
  // ask it again for the new first keyframe.
  if (params_.initial_localization.method == InitLocalization::FromStateEstimator) {
    state_.initial_localization_done = false;
  }

  MRPT_LOG_WARN("Bad first ICP, re-starting from scratch with a new local map");
}

std::optional<mrpt::math::CMatrixDouble33> LidarOdometry::gyroAttitudeAtLocked(
  const double t, const std::deque<MethodState::GyroAttitude> & buf) const
{
  if (
    buf.empty() || t < buf.front().stamp ||
    t > buf.back().stamp + params_.gyro_rotation_prior.max_reading_gap) {
    return std::nullopt;
  }
  auto it = std::upper_bound(
    buf.begin(), buf.end(), t,
    [](const double tt, const MethodState::GyroAttitude & g) { return tt < g.stamp; });
  --it;
  const double dt = t - it->stamp;
  mrpt::math::CVectorFixedDouble<3> v;
  v[0] = it->w.x * dt;
  v[1] = it->w.y * dt;
  v[2] = it->w.z * dt;
  return it->R * mrpt::poses::Lie::SO<3>::exp(v);
}

std::optional<mrpt::math::CMatrixDouble66> LidarOdometry::priorInformationFromInnovation(
  const mrpt::poses::CPose3D & priorMean, const double scanTime) const
{
  const auto & p = params_.prior_cov_from_innovation;
  const auto & stats = state_.prior_innovation;
  if (!stats.ready(p.min_samples) || !state_.prior_innovation_anchor_stamp.has_value()) {
    return {};
  }
  const double dt = scanTime - *state_.prior_innovation_anchor_stamp;

  // Optionally, the anchor (the last registration and its covariance) carried
  // to the prediction and expressed in the same tangent:
  std::optional<Eigen::Matrix<double, 6, 6>> anchorCov;
  if (p.keep_anchor) {
    const auto & anchor = state_.prior_innovation_anchor;
    const mrpt::poses::CPose3DPDFGaussian increment(
      priorMean - anchor.mean, mrpt::math::CMatrixDouble66::Zero());
    const mrpt::poses::CPose3DPDFGaussian carried = anchor + increment;
    mrpt::poses::CPose3DPDFGaussianInf carriedInf;
    carriedInf.mean = carried.mean;
    carriedInf.cov_inv = carried.cov.inverse_LLt();
    anchorCov = icp_prior_from_motion_model(carriedInf).cov_inv.asEigen().inverse();
  }

  return prior_information_from_rates(
    stats.var_rate, dt, p.sigma_floor_lin, p.sigma_floor_ang, anchorCov);
}

void LidarOdometry::updatePriorInnovationStats(
  const ICP_Input & in, const mp2p_icp::Results & icpResult, const double scanTime)
{
#if defined(MP2P_ICP_HAS_MEASUREMENT_INFORMATION)
  const auto & p = params_.prior_cov_from_innovation;
  if (!state_.prior_innovation_anchor_stamp.has_value()) {
    return;
  }
  // Only the pose prior's pull is removed. The rank-2 gravity prior, when
  // set, is not in the pairing information either, but it holds a negligible
  // share of the rotational information next to the pairings.
  const auto innovation = prior_free_innovation(
    icpResult.optimal_tf.mean, in.prior->mean, icpResult.measurement_information.asEigen(),
    in.prior->cov_inv.asEigen());
  if (innovation.has_value()) {
    state_.prior_innovation.add(
      *innovation, scanTime - *state_.prior_innovation_anchor_stamp, p.time_constant,
      p.min_samples);
  }
#else
  // Needs the pairing information of the solver (newer mp2p_icp): inert.
  (void)in;
  (void)icpResult;
  (void)scanTime;
#endif
}

GyroClockCheck::Verdict LidarOdometry::gyroRotationPriorVerdict() const
{
  const auto & gp = params_.gyro_rotation_prior;
  if (!gp.enabled) {
    return GyroClockCheck::Verdict::WrongClock;
  }
  if (!gp.check_clock) {
    return GyroClockCheck::Verdict::SharedClock;
  }
  return state_.gyro_clock_check.has_value() ? state_.gyro_clock_check->verdict()
                                             : GyroClockCheck::Verdict::Undecided;
}

bool LidarOdometry::rotatesMoreThanGyroscope(
  const mrpt::poses::CPose3D & newPose, const double scanTime) const
{
  // [s] The readings considered around the interval, for any likely delay
  // between both clocks.
  constexpr double MARGIN = 1.0;

  const auto & gp = params_.gyro_rotation_prior;
  if (
    gp.max_excess_rotation_deg <= 0 || !state_.last_registered_lidar_pose ||
    !state_.last_registered_lidar_pose_stamp ||
    // Its readings of a turn may come long after the scan (or it is disabled):
    gyroRotationPriorVerdict() == GyroClockCheck::Verdict::WrongClock) {
    return false;
  }
  const double t0 = *state_.last_registered_lidar_pose_stamp;
  const double dt = scanTime - t0;
  if (dt <= 0 || dt > gp.max_interval) {
    return false;
  }

  double slowest = std::numeric_limits<double>::max();
  double fastest = 0;
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    const auto & buf = state_.gyro_attitude;
    if (buf.empty() || buf.front().stamp > t0 || buf.back().stamp < scanTime - gp.max_reading_gap) {
      return false;
    }
    for (const auto & s : buf) {
      if (s.stamp >= t0 - MARGIN && s.stamp <= scanTime + MARGIN) {
        slowest = std::min(slowest, s.w.norm());
        fastest = std::max(fastest, s.w.norm());
      }
    }
  }
  // Without any noise, it is not a working gyroscope:
  if (slowest >= fastest) {
    return false;
  }

  const auto R = (newPose - *state_.last_registered_lidar_pose).getRotationMatrix();
  return mrpt::poses::Lie::SO<3>::log(R).norm() >
         fastest * dt + mrpt::DEG2RAD(gp.max_excess_rotation_deg);
}

bool LidarOdometry::gyroRotationDependsOnClock(
  const double t0, const double t1, const double tolerance) const
{
  // [s] Delays up to this one between both clocks, and step between them.
  constexpr double MAX_DELAY = 1.0;
  constexpr double DELAY_STEP = 0.02;

  auto lckImu = mrpt::lockHelper(imu_state_mtx_);
  const auto & buf = state_.raw_gyro_attitude;

  // A gyroscope that lags does not show yet a motion that has just started, but
  // the last scan does:
  {
    const auto & last = state_.gyro_clock_last_rotation;
    if (!last) {
      return true;
    }
    const auto R0 = gyroAttitudeAtLocked(last->t0, state_.gyro_attitude);
    const auto R1 = gyroAttitudeAtLocked(last->t1, state_.gyro_attitude);
    if (!R0 || !R1) {
      return true;
    }
    const mrpt::math::CMatrixDouble33 error(
      R1->asEigen().transpose() * R0->asEigen() * last->R.asEigen());
    if (mrpt::poses::Lie::SO<3>::log(error).norm() > 2 * tolerance) {
      return true;
    }
  }

  std::optional<mrpt::math::CMatrixDouble33> atStamps;
  for (int i = 0; i * DELAY_STEP <= MAX_DELAY; i++) {
    const auto R0 = gyroAttitudeAtLocked(t0 - i * DELAY_STEP, buf);
    const auto R1 = gyroAttitudeAtLocked(t1 - i * DELAY_STEP, buf);
    if (!R0 || !R1) {
      return true;
    }
    const mrpt::math::CMatrixDouble33 R(R0->asEigen().transpose() * R1->asEigen());
    if (!atStamps) {
      atStamps = R;
      continue;
    }
    const mrpt::math::CMatrixDouble33 change(atStamps->asEigen().transpose() * R.asEigen());
    if (mrpt::poses::Lie::SO<3>::log(change).norm() > tolerance) {
      return true;
    }
  }
  return false;
}

void LidarOdometry::updateGyroClockCheck(
  const mrpt::poses::CPose3D & newPose, const double scanTime)
{
  // [s] Longer intervals mix too much motion to tell the delay.
  constexpr double MAX_SCAN_INTERVAL = 0.25;

  // [s] A rotation waits this long for the readings of the gyroscope.
  constexpr double MAX_WAIT = 5.0;

  const auto & gp = params_.gyro_rotation_prior;
  if (!gp.enabled || !gp.check_clock) {
    return;
  }
  if (!state_.gyro_clock_check.has_value()) {
    GyroClockCheck::Parameters p;
    p.max_delay = gp.max_clock_delay;
    state_.gyro_clock_check.emplace(p);
  }
  auto & check = *state_.gyro_clock_check;
  if (check.verdict() != GyroClockCheck::Verdict::Undecided) {
    return;
  }

  auto & pending = state_.gyro_clock_pending;
  state_.gyro_clock_last_rotation.reset();
  // Between registered poses only: a predicted one may already follow the gyroscope.
  if (
    state_.last_registered_lidar_pose_stamp.has_value() &&
    state_.last_registered_lidar_pose.has_value() && state_.step_counter_post_relocalization == 0) {
    const double t0 = *state_.last_registered_lidar_pose_stamp;
    if (scanTime > t0 && scanTime - t0 < MAX_SCAN_INTERVAL) {
      MethodState::ScanRotation s;
      s.t0 = t0;
      s.t1 = scanTime;
      s.R = (newPose - *state_.last_registered_lidar_pose).getRotationMatrix();
      pending.push_back(s);
      state_.gyro_clock_last_rotation = s;
    }
  }

  while (!pending.empty() && pending.front().t1 < scanTime - MAX_WAIT) {
    pending.pop_front();
  }

  // Each rotation waits until the gyroscope covers the largest delay:
  const auto & delays = check.delays();
  std::vector<Eigen::Vector3d> gyro(delays.size());
  while (!pending.empty()) {
    const auto s = pending.front();
    bool covered = true;
    {
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);
      const auto & buf = state_.raw_gyro_attitude;
      if (buf.empty() || buf.back().stamp < s.t1 + delays.back()) {
        break;
      }
      for (size_t i = 0; i < delays.size() && covered; i++) {
        const auto R0 = gyroAttitudeAtLocked(s.t0 + delays[i], buf);
        const auto R1 = gyroAttitudeAtLocked(s.t1 + delays[i], buf);
        if (!R0 || !R1) {
          covered = false;
          continue;
        }
        gyro[i] = mrpt::poses::Lie::SO<3>::log(
                    mrpt::math::CMatrixDouble33(R0->asEigen().transpose() * R1->asEigen()))
                    .asEigen();
      }
    }
    pending.pop_front();
    if (covered) {
      check.add(mrpt::poses::Lie::SO<3>::log(s.R).asEigen(), gyro, s.t1 - s.t0);
    }
  }

  if (check.verdict() == GyroClockCheck::Verdict::Undecided) {
    return;
  }
  pending.clear();
  if (check.verdict() == GyroClockCheck::Verdict::SharedClock) {
    MRPT_LOG_INFO_FMT(
      "Gyroscope rotation prior: the LiDAR and gyroscope clocks agree within %.0f ms (best "
      "delay: %+.0f ms). In full use from now on.",
      1e3 * gp.max_clock_delay, 1e3 * check.best_delay());
  } else {
    const double delay = check.best_delay();
    const bool atLimit = std::abs(delay) > check.delays().back() - 1e-3;
    MRPT_LOG_WARN_FMT(
      "Gyroscope rotation prior NOT used: the gyroscope and LiDAR stamps disagree by %s %+.0f ms. "
      "Scans are also de-skewed with the wrong part of the IMU signal: correct the stamps of one "
      "of the two sensors.",
      atLimit ? "at least" : "about", 1e3 * delay);
  }
}

bool LidarOdometry::applyGyroRotationPrior(ICP_Input & in, const double scanTime)
{
  const auto & gp = params_.gyro_rotation_prior;
  const double t0 = *state_.last_lidar_pose_stamp;
  const double dt = scanTime - t0;
  if (dt <= 0 || dt > gp.max_interval) {
    return false;
  }
  std::optional<mrpt::math::CMatrixDouble33> R0;
  std::optional<mrpt::math::CMatrixDouble33> R1;
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    R0 = gyroAttitudeAtLocked(t0, state_.gyro_attitude);
    R1 = gyroAttitudeAtLocked(scanTime, state_.gyro_attitude);
  }
  if (!R0 || !R1) {
    return false;
  }

  const double sigma = mrpt::DEG2RAD(gp.sigma_deg + gp.sigma_deg_per_s * dt);

  // Until the clocks are checked, only what does not depend on them (at rest, or
  // in a steady turn):
  if (
    gyroRotationPriorVerdict() == GyroClockCheck::Verdict::Undecided &&
    gyroRotationDependsOnClock(t0, scanTime, sigma)) {
    return false;
  }

  // Rotation: last registered pose plus the gyroscope rotation since then.
  // Translation: the motion model's (or the last pose's), as already guessed.
  const mrpt::math::CMatrixDouble33 R(
    state_.last_lidar_pose.mean.getRotationMatrix().asEigen() * R0->asEigen().transpose() *
    R1->asEigen());
  mrpt::poses::CPose3D mean(in.init_guess_local_wrt_global);
  mean.setRotationMatrix(R);
  in.init_guess_local_wrt_global = mean.asTPose();

  if (!in.prior.has_value()) {
    in.prior.emplace();
    in.prior->mean = mean;
    in.prior->cov_inv = mrpt::math::CMatrixDouble66::Zero();
  } else {
    set_icp_prior_mean(*in.prior, mean);
  }

  // Rotation block of the information, in the SE(3) tangent of the mean
  // (indices 3-5, see IcpPrior.h), replaced by the gyroscope's:
  for (int i = 0; i < 6; i++) {
    for (int j = 3; j < 6; j++) {
      in.prior->cov_inv(i, j) = 0;
      in.prior->cov_inv(j, i) = 0;
    }
  }
  for (int j = 3; j < 6; j++) {
    in.prior->cov_inv(j, j) = 1.0 / (sigma * sigma);
  }
  return true;
}

bool LidarOdometry::motionModelIsTooFast(const double scanTime, const double predictedSpeed)
{
  const double maxSpeed = params_.motion_model_max_speed;
  if (maxSpeed <= 0) {
    return false;
  }
  // The speed of the prediction, and the one implied by its pose since the last pose:
  double impliedSpeed = 0;
  if (state_.last_lidar_pose_stamp && scanTime > *state_.last_lidar_pose_stamp) {
    const auto & predicted = state_.last_motion_model_output->pose.mean;
    const double step =
      (predicted.translation() - state_.last_lidar_pose.mean.translation()).norm();
    impliedSpeed = step / (scanTime - *state_.last_lidar_pose_stamp);
  }
  if (predictedSpeed <= maxSpeed && impliedSpeed <= maxSpeed) {
    return false;
  }
  MRPT_LOG_WARN_FMT(
    "Not using the state estimator prediction, and resetting it: its speed (%.2f m/s, or %.2f "
    "m/s from its pose) exceeds motion_model_max_speed (%.1f m/s)",
    predictedSpeed, impliedSpeed, maxSpeed);
  return true;
}

bool LidarOdometry::motionModelIsPlausible(const double scanTime, const double predictedSpeed)
{
  const auto prev = state_.last_motion_model_speed;
  state_.last_motion_model_speed = {scanTime, predictedSpeed};

  const double margin = params_.motion_model_max_extra_acceleration;
  if (margin <= 0 || !prev) {
    return true;
  }
  const double dt = scanTime - prev->first;
  constexpr double MAX_DT = 1.0;  // [s] older predictions are not comparable
  if (dt <= 0 || dt > MAX_DT) {
    return true;
  }

  // A newly started estimator is still converging to the actual velocity:
  constexpr double SETTLING_TIME = 1.0;  // [s]
  if (!state_.state_estimator_start_stamp) {
    state_.state_estimator_start_stamp = scanTime;
  }
  if (scanTime - *state_.state_estimator_start_stamp < SETTLING_TIME) {
    return true;
  }

  // Velocity change measured by the IMU in the interval: its specific forces,
  // rotated with the attitude of the last odometry pose, plus gravity. The
  // attitude comes from the odometry, not from the estimator under test.
  const auto & lastPose = state_.last_lidar_pose.mean;
  constexpr double GRAVITY = 9.81;  // [m/s^2]
  mrpt::math::TVector3D dv(0, 0, 0);
  size_t nInInterval = 0;
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    const auto & buf = state_.recent_specific_force;
    // Some drivers report accelerations in units of g:
    double sumNorms = 0;
    for (const auto & s : buf) {
      sumNorms += s.f.norm();
    }
    constexpr double MAX_MEAN_NORM_IN_G_UNITS = 3.0;
    const double scale =
      (!buf.empty() && sumNorms / static_cast<double>(buf.size()) < MAX_MEAN_NORM_IN_G_UNITS)
        ? GRAVITY
        : 1.0;
    double tLast = prev->first;
    for (const auto & s : buf) {
      if (s.stamp <= prev->first || s.stamp > scanTime) {
        continue;
      }
      const double h = s.stamp - tLast;
      tLast = s.stamp;
      mrpt::math::TVector3D aWorld = lastPose.rotateVector(s.f * scale - s.acc_bias);
      aWorld.z -= GRAVITY;
      dv += aWorld * h;
      nInInterval++;
    }
  }
  if (nInInterval == 0) {
    return true;  // no IMU readings to compare with
  }

  // The speed cannot change more than the velocity does:
  const double speedChange = std::abs(predictedSpeed - prev->second);
  const double allowed = dv.norm() + margin * dt;
  if (speedChange <= allowed) {
    return true;
  }

  MRPT_LOG_WARN_FMT(
    "Not using the state estimator prediction, and resetting it: its speed changed by %.2f m/s "
    "(%.2f -> %.2f m/s) in %.3f s, but the IMU measured a velocity change of %.2f m/s (margin "
    "%.1f m/s^2)",
    speedChange, prev->second, predictedSpeed, dt, dv.norm(), margin);
  state_.last_motion_model_speed.reset();
  state_.state_estimator_start_stamp = scanTime;
  return false;
}

void LidarOdometry::resetNavStateMotion()
{
#if defined(MOLA_KERNEL_NAVSTATE_FILTER_HAS_RESET_MOTION)
  state_.navstate_fuse->reset_motion();
#else
  state_.navstate_fuse->reset();
#endif
}

void LidarOdometry::resetNavState()
{
  state_.navstate_fuse->reset();
  // Its twist at an earlier fused scan is no longer available:
  state_.last_fused_scan_ref_time.reset();
  state_.bend_meter.breakPath();
  restartPlausibilityCheck();
}

void LidarOdometry::restartPlausibilityCheck()
{
  // A fresh estimator settles again, and its first prediction has no previous
  // one to be compared with:
  state_.last_motion_model_speed.reset();
  state_.state_estimator_start_stamp.reset();
}

void LidarOdometry::recoverFromStall()
{
  const bool atLastPose = params_.stall_recovery.restart_at_last_pose;
  MRPT_LOG_WARN_FMT(
    "Registration stalled for %u scans without a usable prediction: restarting the local map "
    "at the last %s pose and resetting the state estimator",
    state_.consecutive_stalled_scans, atLastPose ? "output" : "registered");
  restartLocalMapAtLastPose();
  state_.stall_recoveries++;
}

void LidarOdometry::restartLocalMapAtLastPose()
{
  const bool atLastPose = params_.stall_recovery.restart_at_last_pose;
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
  invalidateLocalMapRebuild();
#endif
  {
    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
    state_.local_map->clear();
  }
  // The next scan starts the new map at the last registered pose, as a first
  // scan does: poses since then came from predictions, which may have run
  // away. Optionally, at the last output pose instead: predictions that stayed
  // plausible carry the motion made while registration failed. The trajectory
  // is kept:
  state_.initial_pose = atLastPose
                          ? state_.last_lidar_pose.mean
                          : state_.last_registered_lidar_pose.value_or(state_.last_lidar_pose.mean);
  state_.kf_decider_local_map.reset();
  state_.kf_decider_between_keyframes.clear();

  // The estimator may hold a diverged state. The trajectory goes on in the
  // same frame, so an estimator that can keep its frames does:
  resetNavStateMotion();
  restartPlausibilityCheck();

  // The matching threshold restarts as at the beginning of a run:
  state_.adapt_thres_sigma = 0;
  state_.consecutive_bad_icps = 0;
  state_.consecutive_stalled_scans = 0;
}

void LidarOdometry::createMissingLocalMapLayers()
{
  // An empty map gets all its layers with its first scan.
  if (state_.local_map->empty()) {
    return;
  }
  // The first one is the main map: without it there is nothing to register
  // against, and that has to be an error.
  for (size_t i = 1; i < state_.local_map_generators.size(); i++) {
    const auto & generator = state_.local_map_generators[i];
    const auto & layer = generator->params.target_layer;
    if (state_.local_map->layers.count(layer) != 0) {
      continue;
    }
    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
    if (generator->createTargetLayerIfNeeded(*state_.local_map)) {
      state_.mark_local_map_as_updated();
      MRPT_LOG_WARN_STREAM(
        "The loaded local map has no layer '"
        << layer << "', which this pipeline uses: it starts empty. Was the map saved with another "
        << "pipeline?");
    }
  }
}

void LidarOdometry::insertScanIntoLocalMap(
  const mrpt::obs::CSensoryFrame & sf, const mp2p_icp::metric_map_t & observation,
  const mrpt::Clock::time_point & scan_ref_time, const mp2p_icp_filters::FilterPipeline & pipeline)
{
  ProfilerEntry tle2(profiler_, "onLidar.4.update_local_map");

  // The whole block below mutates the local map layers, so it must exclude
  // a concurrent visualization render (see local_map_content_mtx_ docs):
  auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
  local_map_contents_stamp_ = scan_ref_time;

  // If the local map is empty, create it from this first observation:
  if (state_.local_map->empty()) {
    const ProfilerEntry tle3(profiler_, "onLidar.4.update_local_map.create");
    MRPT_LOG_DEBUG("Creating local map since it was empty");

    for (const auto & o : sf) {
      mp2p_icp_filters::apply_generators(state_.local_map_generators, *o, *state_.local_map);
    }
  }

  ProfilerEntry tle3(profiler_, "onLidar.4.update_local_map.insert");

  // Merge "observation_layers_to_merge_local_map" in local map:
  // Input  metric_map_t: observation
  // Output metric_map_t: state_.local_map

  // 1/4: temporarily make a (shallow) copy of the observation layers into
  // the local map:
  for (const auto & [lyName, lyMap] : observation.layers) {
    ASSERTMSG_(
      state_.local_map->layers.count(lyName) == 0,
      mrpt::format(
        "Error: local map layer name '%s' collides with one of the "
        "observation layers, please use different layer names.",
        lyName.c_str()));

    state_.local_map->layers[lyName] = lyMap;  // shallow copy
  }

  // 2/4: Make sure dynamic variables are up-to-date,
  // in particular, [robot_x, ..., robot_roll]:
  // One lock for the update AND the realize(), see the twist update above:
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    updatePipelineDynamicVariablesRobotPoseOnly();
    // Make all changes effective and evaluate the variables now:
    state_.parameter_source.realize();
  }

  // 3/4: Apply pipeline
  mp2p_icp_filters::apply_filter_pipeline(pipeline, *state_.local_map, profiler_);

  // 4/4: remove temporary layers:
  for (const auto & [lyName, lyMap] : observation.layers) {
    state_.local_map->layers.erase(lyName);
  }

  // No more changes to the map contents below:
  lckMapContents.unlock();

  tle3.stop();

  state_.mark_local_map_as_updated();

  tle2.stop();

  // Stream the local-map update cost to the visualizer's live plot
  // windows, mirroring the ICP time/goodness metrics above.
  if (visualizer_) {
    if (!metric_update_local_map_time_ms_) {
      metric_update_local_map_time_ms_ =
        visualizer_->register_metric("lidar_odom/update_local_map_time_ms", "ms");
    }
    metric_update_local_map_time_ms_->push(
      1000.0 * profiler_.getLastTime("onLidar.4.update_local_map"));
  }
}

void LidarOdometry::publishScanResults(
  PreprocessedScan & scan, const mrpt::Clock::time_point & scan_ref_time,
  std::unique_lock<std::mutex> & lckState)
{
  // In any case, publish the vehicle pose, no matter if it's a keyframe or not,
  // either from an accepted ICP or, otherwise, from the motion model prediction:
  if (state_.last_icp_was_good || state_.last_pose_from_prediction) {
    doPublishUpdatedLocalization(scan_ref_time);
  }

  // Prepare deskewed scan for publishing:
  if (
    params_.publish_deskewed_scans && scan.fullCloudForVizAndPublish && state_.last_icp_was_good) {
    ProfilerEntry tleDs(profiler_, "onLidar.5.prepare_deskewed_publish");

    // If we used the early deskew, scan.fullCloudForVizAndPublish is
    // already deskewed. If in fallback path, we need one final deskew:
    if (!scan.usedEarlyDeskew && scan.observation->layers.count("raw") != 0) {
      mp2p_icp::metric_map_t mm;
      mm.layers["raw"] = scan.observation->layers.at("raw");
      mp2p_icp_filters::apply_filter_pipeline(state_.obsDeskewForViz, mm);
      scan.fullCloudForVizAndPublish =
        std::const_pointer_cast<mrpt::maps::CPointsMap>(mm.point_layer("viz"));
    }

    // Transform to global (map) frame:
    // Publish a transformed cloud to avoid imperfect positioning in RViz / FoxGlove due to latency between /tf and scans:
    auto tfCloud = mrpt::maps::CGenericPointsMap::Create();
    tfCloud->insertAnotherMap(scan.fullCloudForVizAndPublish.get(), state_.last_lidar_pose.mean);
    state_.last_deskewed_scan_for_publishing = tfCloud;
  }

  // Publish new local map & deskewed scan for visualization on external systems (ROS):
  doPublishUpdatedLocalMap(scan_ref_time);

  if (state_.last_icp_was_good) {
    doPublishDeskewedScan(scan_ref_time);
  }

  // Optional debug traces to CSV file:
  doWriteDebugTracesFile(scan_ref_time);

  // Optional real-time GUI via MOLA VizInterface:
  if (visualizer_ && state_.local_map) {
    const ProfilerEntry tle(profiler_, "onLidar.6.updateVisualization");

    if (state_.last_icp_was_good) {
      updateVisualization(scan.observationRawForViz, scan.fullCloudForVizAndPublish, lckState);
    } else {
      // On bad ICP: still update the local map display, GUI panel, and text
      // labels. Skipping the full updateVisualization() avoids 3D pose/path
      // updates that would be based on an unreliable ICP result.
      updateVisualizationAlways(lckState);
    }
  }
}

mp2p_icp::metric_map_t::Ptr LidarOdometry::observationFromRawSensor(
  const mrpt::obs::CSensoryFrame & sf)
{
  auto observation = mp2p_icp::metric_map_t::Create();

  ProfilerEntry tle0(profiler_, "onLidar.0.apply_generators");

  ASSERT_(!sf.empty());
  const auto timeOfFirstSFObs = sf.getObservationByIndex(0)->timestamp;

  for (const auto & o : sf) {
    mp2p_icp::metric_map_t thisObs;
    mp2p_icp::metric_map_t * obsTrg = sf.size() == 1 ? observation.get() : &thisObs;

    {
      // Shares obs_generators (and, through them, the localVelocityBuffer whose
      // reference-zero time they set) with the IMU thread's own
      // apply_generators() call:
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);

      mp2p_icp_filters::apply_generators(state_.obs_generators, *o, *obsTrg);
    }

    // Before any use of its per-point times (time adjustment, merging):
    ProfilerEntry tlePto(profiler_, "onLidar.0.point_time_outliers");
    const auto pto = rejectPointTimeOutliers(*o, *obsTrg);
    tlePto.stop();
    if (state_.ray_correction_sizer && !state_.lidar_has_rings) {
      for (const auto * points : pointCloudLayers(*obsTrg)) {
        if (const auto r = hasFixedElevations(*points, o->getSensorPose()); r) {
          state_.lidar_has_rings = r;
        }
      }
    }
    applyRayCorrectionTo(*obsTrg, *o, state_.ray_correction);
    if (pto.rejected > 0) {
      state_.point_time_outlier_scans++;
      state_.point_time_outlier_points += pto.rejected;
    }

    // for multiple LiDAR setups:
    if (obsTrg != observation.get()) {
      // Make per-point times relative to the first observation's stamp:
      shiftPointTimes(thisObs, mrpt::system::timeDifference(timeOfFirstSFObs, o->timestamp));
      observation->merge_with(thisObs);
    }
  }

  if (sf.size() > 1) {
    // Generators set the reference time to each observation's stamp: restore
    // the common one the merged per-point times are now relative to.
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    state_.parameter_source.localVelocityBuffer.set_reference_zero_time(
      mrpt::Clock::toDouble(timeOfFirstSFObs));
  }

  // Adjust all points at once, so they share one time reference:
  mp2p_icp_filters::apply_filter_pipeline(state_.pc_filterAdjustTimes, *observation, profiler_);

  tle0.stop();
  return observation;
}

PointTimeOutlierFilter::Result LidarOdometry::rejectPointTimeOutliers(
  const mrpt::obs::CObservation & o, mp2p_icp::metric_map_t & m)
{
  if (!params_.point_time_outliers.enabled) {
    return {};
  }
  auto it = state_.point_time_filters.find(o.sensorLabel);
  if (it == state_.point_time_filters.end()) {
    it = state_.point_time_filters
           .emplace(o.sensorLabel, PointTimeOutlierFilter(params_.point_time_outliers))
           .first;
  }
  const auto r = it->second.process(pointCloudLayers(m), mrpt::Clock::toDouble(o.timestamp));
  if (r.rejected > 0 && r.accepted) {
    MRPT_LOG_THROTTLE_WARN_FMT(
      2.0,
      "Point time outliers: dropped %zu of %zu points of a '%s' scan, whose per-point times "
      "span [%.3f, %.3f] s while the accepted range is [%.3f, %.3f] s (a jump of the sensor "
      "clock?)",
      r.rejected, r.points, o.sensorLabel.c_str(), r.scan_min, r.scan_max, r.accepted->first,
      r.accepted->second);
  }
  return r;
}

std::vector<mrpt::maps::CPointsMap *> LidarOdometry::pointCloudLayers(mp2p_icp::metric_map_t & m)
{
  std::vector<mrpt::maps::CPointsMap *> clouds;
  for (auto & [name, layer] : m.layers) {
    if (auto * pts = mp2p_icp::MapToPointsMap(*layer); pts != nullptr) {
      clouds.push_back(pts);
    }
  }
  return clouds;
}

void LidarOdometry::shiftPointTimes(mp2p_icp::metric_map_t & m, const double dt)
{
  if (dt == 0) {
    return;
  }
  for (auto & [name, layer] : m.layers) {
    auto * pts = mp2p_icp::MapToPointsMap(*layer);
    if (pts == nullptr) {
      continue;
    }
    auto * Ts = pts->getPointsBufferRef_float_field("t");
    if (Ts == nullptr) {
      continue;
    }
    for (auto & t : *Ts) {
      t += static_cast<float>(dt);
    }
  }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
mrpt::obs::CSensoryFrame LidarOdometry::collectRawObservations(
  const mrpt::obs::CObservation::ConstPtr & obs)
{
  // Helper: build a sensory frame from sync_obs filtered by max_time_offset
  // around ref_tim, emit debug lines and a partial-group warning, then clear
  // sync_obs. Returns the frame and the count of lidar observations added.
  const auto flushSyncObs =
    [this](const mrpt::Clock::time_point & ref_tim) -> std::pair<mrpt::obs::CSensoryFrame, size_t> {
    mrpt::obs::CSensoryFrame out_sf;
    size_t lidar_obs_in_sf = 0;

    for (const auto & [label, o] : state_.sync_obs) {
      const auto dt = std::abs(mrpt::system::timeDifference(o->timestamp, ref_tim));
      if (dt > params_.multiple_lidars.max_time_offset) {
        MRPT_LOG_DEBUG_FMT(
          "[MULTI_LIDAR_SYNC] Sensor '%s': dt=%.04f s > max_time_offset=%.04f s -> DROPPED",
          label.c_str(), dt, params_.multiple_lidars.max_time_offset);
        continue;
      }
      MRPT_LOG_DEBUG_FMT(
        "[MULTI_LIDAR_SYNC] Sensor '%s': dt=%.04f s -> included in sensory frame", label.c_str(),
        dt);
      out_sf += std::const_pointer_cast<mrpt::obs::CObservation>(o);
      lidar_obs_in_sf++;
    }

    state_.sync_obs.clear();

    if (lidar_obs_in_sf > 0 && lidar_obs_in_sf < params_.multiple_lidars.lidar_count) {
      MRPT_LOG_THROTTLE_WARN_FMT(
        2.0,
        "[MULTI_LIDAR_SYNC] Only %zu/%u LiDAR sensors in sensory frame "
        "(max_time_offset=%.04f s). Processing with partial data.",
        lidar_obs_in_sf, params_.multiple_lidars.lidar_count,
        params_.multiple_lidars.max_time_offset);
    }

    if (isLoggingLevelVisible(mrpt::system::LVL_DEBUG)) {
      std::string grouped_labels;
      for (size_t i = 0; i < out_sf.size(); i++) {
        if (!grouped_labels.empty()) {
          grouped_labels += ", ";
        }
        grouped_labels += out_sf.getObservationByIndex(i)->sensorLabel;
      }
      if (lidar_obs_in_sf < params_.multiple_lidars.lidar_count) {
        MRPT_LOG_DEBUG_FMT(
          "[MULTI_LIDAR_SYNC] Partial group: %zu/%u LiDAR sensors included: [%s]", lidar_obs_in_sf,
          params_.multiple_lidars.lidar_count, grouped_labels.c_str());
      } else {
        MRPT_LOG_DEBUG_FMT(
          "[MULTI_LIDAR_SYNC] All %zu/%u LiDAR sensors grouped successfully. Included: [%s]",
          lidar_obs_in_sf, params_.multiple_lidars.lidar_count, grouped_labels.c_str());
      }
    }

    return {out_sf, lidar_obs_in_sf};
  };

  mrpt::obs::CSensoryFrame sf;
  if (params_.multiple_lidars.lidar_count > 1) {
    // Detect a stale incomplete group: if this sensor label is already in
    // sync_obs, a full scan period elapsed without the other sensor(s) arriving.
    // Flush the old group now to get an estimate from partial data rather than
    // discarding it entirely, then start a fresh group with the current obs.
    if (!state_.sync_obs.empty() && state_.sync_obs.count(obs->sensorLabel) != 0) {
      MRPT_LOG_THROTTLE_WARN_FMT(
        2.0,
        "[MULTI_LIDAR_SYNC] Sensor '%s' arrived again before previous group was complete "
        "(%zu/%u sensors). Flushing incomplete group.",
        obs->sensorLabel.c_str(), state_.sync_obs.size(), params_.multiple_lidars.lidar_count);

      // Use the newest timestamp in the stale group as the time-window reference:
      const auto max_it = std::max_element(
        state_.sync_obs.begin(), state_.sync_obs.end(),
        [](const auto & a, const auto & b) { return a.second->timestamp < b.second->timestamp; });
      const mrpt::Clock::time_point ref_tim = max_it->second->timestamp;

      auto [old_sf, old_count] = flushSyncObs(ref_tim);
      // sync_obs is now clear.
      if (old_count > 0) {
        // Start a new group with the current obs before returning the flushed frame:
        state_.sync_obs[obs->sensorLabel] = obs;
        return old_sf;
      }
      // All stale entries were outside the time window (very pathological):
      // fall through and keep waiting with the new group.
    }

    // Add current observation to the accumulation buffer:
    state_.sync_obs[obs->sensorLabel] = obs;

    // [MULTI_LIDAR_SYNC] Log arrival of each sensor and current sync buffer state:
    if (isLoggingLevelVisible(mrpt::system::LVL_DEBUG)) {
      std::string present_sensors;
      for (const auto & [lbl, o] : state_.sync_obs) {
        if (!present_sensors.empty()) {
          present_sensors += ", ";
        }
        present_sensors += lbl;
        present_sensors += mrpt::format("(t=%.04f)", mrpt::Clock::toDouble(o->timestamp));
      }
      MRPT_LOG_DEBUG_FMT(
        "[MULTI_LIDAR_SYNC] Trigger sensor='%s' t=%.06f. Buffer %zu/%u: [%s]",
        obs->sensorLabel.c_str(), mrpt::Clock::toDouble(obs->timestamp), state_.sync_obs.size(),
        params_.multiple_lidars.lidar_count, present_sensors.c_str());
    }

    if (state_.sync_obs.size() < params_.multiple_lidars.lidar_count) {
      MRPT_LOG_DEBUG_FMT(
        "[MULTI_LIDAR_SYNC] Waiting: have %zu/%u sensors. Still missing %zu sensor(s).",
        state_.sync_obs.size(), params_.multiple_lidars.lidar_count,
        params_.multiple_lidars.lidar_count - state_.sync_obs.size());
      return {};
    }

    // All expected sensors arrived: filter by time window and build the sensory frame:
    auto [full_sf, n] = flushSyncObs(obs->timestamp);
    ASSERT_(n > 0);
    sf = std::move(full_sf);
  } else {
    // Single LIDAR:
    sf.insert(std::const_pointer_cast<mrpt::obs::CObservation>(obs));
  }

  return sf;
}

void LidarOdometry::appendKeyframeMetadataObs(
  mrpt::obs::CSensoryFrame & keyframe_obs, const mrpt::Clock::time_point & scan_ref_time,
  const mp2p_icp::metric_map_t & observation)
{
  // The keyframe metadata (see the "MOLA keyframe metadata" docs page):
  mrpt::containers::yaml kf_metadata = mrpt::containers::yaml::Map();
  std::optional<mrpt::math::TBoundingBoxf> bbox;
  for (const auto & [layerName, layerMap] : observation.layers) {
    if (bbox) {
      bbox = bbox->unionWith(layerMap->boundingBox());
    } else {
      bbox = layerMap->boundingBox();
    }
  }
  if (bbox) {
    kf_metadata["frame_bbox_min"] = yamlVectorString(bbox->min.asString());
    kf_metadata["frame_bbox_max"] = yamlVectorString(bbox->max.asString());
  }

  // Store local velocity buffer in the KF metadata so it is possible to deskew
  // the scan later on with precision, and the twist used for the de-skew:
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    kf_metadata["local_velocity_buffer"] = state_.parameter_source.localVelocityBuffer.toYAML();
    const auto & vars = state_.parameter_source.getVariableValues();
    auto twist = mrpt::containers::yaml::Sequence();
    for (const char * name : {"vx", "vy", "vz", "wx", "wy", "wz"}) {
      const auto it = vars.find(name);
      twist.asSequence().emplace_back(it != vars.end() ? it->second : 0.0);
    }
    kf_metadata["deskew_twist"] = twist;
  }
  if (state_.deskew_switched_to_imu) {
    kf_metadata["deskew_with_imu"] = true;  // not what the pipeline file says
  }

  // A map-frame gauge change makes the keyframe poses of this run
  // non-comparable with those of a run without it, so record it where the
  // poses themselves are stored.
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    if (state_.map_gravity.applied_relevel.has_value()) {
      kf_metadata["map_frame_relevel_rotation"] =
        yamlVectorString(state_.map_gravity.applied_relevel->asString());
    }
  }

#if defined(MP2P_ICP_HAS_KEYFRAME_METADATA)
  try {
    mp2p_icp::set_keyframe_metadata(keyframe_obs, kf_metadata, scan_ref_time);
    return;
  } catch (const std::exception & e) {
    // The helper refuses what would not read back as written: the keyframe
    // still gets its metadata, written as it always was.
    MRPT_LOG_THROTTLE_WARN_STREAM(
      10.0, "Keyframe metadata written without verification: " << e.what());
  }
#endif
  auto metadataObs = mrpt::obs::CObservationComment::Create();
  metadataObs->timestamp = scan_ref_time;
  metadataObs->sensorLabel = "metadata";
  std::stringstream ss;
  ss << kf_metadata;
  metadataObs->text = ss.str();
  keyframe_obs.insert(metadataObs);
}

void LidarOdometry::doUpdateSimpleMap(
  const mrpt::obs::CSensoryFrame & sf, const bool distance_enough_sm,
  const mp2p_icp::metric_map_t::Ptr & observation, const mrpt::Clock::time_point & scan_ref_time,
  const mrpt::maps::CPointsMap::Ptr & deskewedCloud)
{
  using namespace std::string_literals;

  auto lck = mrpt::lockHelper(state_simplemap_mtx_);

  auto keyframe_obs = mrpt::obs::CSensoryFrame::Create();
  // Add observations only if this is a real keyframe
  // (the alternative is this is a regular frame, but the option
  //  add_non_keyframes_too is set):
  if (distance_enough_sm) {
    *keyframe_obs += sf;

    if (params_.simplemap.save_deskewed_scans && deskewedCloud) {
      auto od = mrpt::obs::CObservationPointCloud::Create();
      od->timestamp = scan_ref_time;
      auto spc = mrpt::maps::CGenericPointsMap::Create();
      spc->insertAnotherMap(deskewedCloud.get(), {});
      od->pointcloud = spc;
      od->sensorLabel = "deskewed";
      keyframe_obs->insert(od);
    }

    // Observations of other sensors, the one closest in time from each source
    // (GNSS, IMU, simplemap.attach_observations). The IMU is worth storing even
    // though the live run has already consumed the reading: its absolute
    // attitude is the only azimuth observation that offline georeferencing of
    // this simplemap can use, and it cannot be recovered from anything else
    // saved here.
    std::vector<mrpt::obs::CObservation::ConstPtr> attached;
    {
      // Appended to by the sensor-input thread:
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);
      for (auto & src : state_.attach_sources) {
        for (auto & [label, buffer] : src.buffers) {
          if (auto o = buffer.take_closest(scan_ref_time); o) {
            attached.push_back(o);
          }
        }
      }
    }
    for (std::size_t i = 0; i < attached.size(); i++) {
      const auto & o = attached[i];
      // The same observation may match more than one source, or be in `sf`.
      // A keyframe metadata comment of the input is not attached: this
      // keyframe gets its own.
      const bool dup =
        std::find(attached.begin(), attached.begin() + static_cast<std::ptrdiff_t>(i), o) !=
          attached.begin() + static_cast<std::ptrdiff_t>(i) ||
        std::any_of(sf.begin(), sf.end(), [&](const auto & e) { return e == o; });
      const bool inputMetadata = o->sensorLabel == "metadata" &&
                                 dynamic_cast<const mrpt::obs::CObservationComment *>(o.get());
      if (!dup && !inputMetadata) {
        keyframe_obs->insert(keyframeObservation(o));
      }
    }
  } else {
    // Otherwise (we are in here because add_non_keyframes_too).
    // Since we are adding anyway a "comment" observation with the
    // valid timestamp of this frame, it is enough for postprocessing
    // tools.
    ASSERT_(params_.simplemap.add_non_keyframes_too);
  }

  // Add metadata ("comment") observation with bbox + velocity buffer:
  appendKeyframeMetadataObs(*keyframe_obs, scan_ref_time, *observation);

  // Add keyframe to simple map:
  MRPT_LOG_DEBUG_STREAM("New SimpleMap KeyFrame. SF=" << keyframe_obs->size() << " observations.");

  std::optional<mrpt::math::TTwist3D> curTwist;
  if (state_.last_motion_model_output) {
    curTwist = state_.last_motion_model_output->twist;
  }

  state_.reconstructed_simplemap.insert(
    // Pose: mean + covariance
    mrpt::poses::CPose3DPDFGaussian::Create(state_.last_lidar_pose),
    // SensoryFrame: set of observations from this KeyFrame:
    keyframe_obs,
    // twist
    curTwist);

  // Mechanism to free old SFs:
  // We cannot unload them right now, for the case when they are being
  // used in a GUI, etc.
  // (1/2) Add to the list:
  state_.past_simplemaps_observations[scan_ref_time] = keyframe_obs;

  const ProfilerEntry tleUnloadSM(profiler_, "onLidar.5.unload_past_sm_obs");

  // (2/2) Unload old lazy-load observations to save RAM, if applicable:
  constexpr size_t MAX_SIZE_UNLOAD_QUEUE = 100;
  unloadPastSimplemapObservations(MAX_SIZE_UNLOAD_QUEUE, params_.simplemap.save_final_map_to_file);
}

}  // namespace mola
