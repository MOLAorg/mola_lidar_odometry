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

// MP2P_ICP:
#include <mp2p_icp/Solver_GaussNewton.h>
#include <mrpt/config/CConfigFile.h>
#include <mrpt/config/CConfigFileMemory.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/get_env.h>
#include <mrpt/core/initializer.h>
#include <mrpt/io/lazy_load_path.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CRawlog.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/random.h>
#include <mrpt/system/datetime.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/string_utils.h>
#include <mrpt/topography/conversions.h>
#include <mrpt/viz/CAssimpModel.h>
#include <mrpt/viz/CGridPlaneXY.h>
#include <mrpt/viz/CText.h>
#include <mrpt/viz/Scene.h>
#include <mrpt/viz/stock_objects.h>

// STD:
#include <chrono>
#include <limits>
#include <mutex>
#include <thread>

// Portable config path
#include "libcfgpath/cfgpath.h"

// Portable online version check:
#if defined(MOLA_LO_HAS_ONLINE_VERSION_CHECK)
#include <arpa/inet.h>  // for sockaddr_in
#include <netdb.h>      // for gethostbyname(), hostent
#include <unistd.h>     // for close()

#include <cstring>  // for memset
#include <iostream>
#include <sstream>
#include <string>
#endif

namespace mola
{

// arguments: class_name, parent_class, class namespace
IMPLEMENTS_MRPT_OBJECT(LidarOdometry, FrontEndBase, mola)

LidarOdometry::LidarOdometry() = default;

LidarOdometry::~LidarOdometry() { shutdownCleanup(); }

void LidarOdometry::onQuit() { shutdownCleanup(); }

// Drains the worker thread pools and saves outputs to disk. Called from
// onQuit() (while all other MOLA modules are still alive) and again from the
// destructor (idempotent, no-op the second time) for callers that do not go
// through MolaLauncherApp.
//
// onQuit() is invoked by MolaLauncherApp::executor_thread() for every module,
// before any module is destroyed (see ExecutableBase::onQuit() docs). This
// matters because worker_lidar_/worker_viz_/worker_viz_local_map_ may have an
// in-flight task (e.g. onLidar(), or the local-map render) that calls back
// into other modules, e.g.
// BridgeROS2's TF broadcaster via VizInterface/LocalizationSourceBase. If
// that task is still running when another module's destructor runs (which
// previously only happened from ~LidarOdometry(), after other modules may
// have already been destroyed), it can use-after-free that module's
// resources.
void LidarOdometry::shutdownCleanup()
{
  using namespace std::chrono_literals;

  if (shutdown_cleanup_done_.exchange(true)) {
    return;
  }

  try  // must never throw
  {
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
    stopLocalMapRebuild();
#endif

    // Before the workers are told to stop: no further input is coming, so any
    // scan still waiting for IMU data must be processed now or be lost.
    flushPendingLidarScans();

    {
      auto lck = mrpt::lockHelper(is_busy_mtx_);
      destructor_called_ = true;
    }

    while (isBusy()) {
      MRPT_LOG_THROTTLE_WARN(
        2.0, "shutdownCleanup(): waiting for remaining tasks on the worker threads...");
      std::this_thread::sleep_for(100ms);
    }
    worker_lidar_.clear();
    worker_viz_.clear();
    worker_viz_local_map_.clear();
    worker_publish_local_map_.clear();
    worker_viz_rebuild_.clear();
    worker_viz_view_.clear();

    // Run totals, once, in a form a harness can scrape. `no_motion_model` is
    // the number the corpus had no aggregate for: it is the difference between
    // "the state estimator is helping" and "the front end has been registering
    // scans from a zero-motion guess", and until now it surfaced only as a
    // throttled warning line that nothing counted.
    if (state_.registrations_attempted > 0) {
      const double pctNoModel =
        100.0 * state_.registration_no_motion_model / state_.registrations_attempted;
      const double pctRejected =
        100.0 * state_.registration_icp_rejected / state_.registrations_attempted;
      MRPT_LOG_INFO_FMT(
        "Run totals: registrations=%zu no_motion_model=%zu (%.2f%%) icp_rejected=%zu (%.2f%%)",
        state_.registrations_attempted, state_.registration_no_motion_model, pctNoModel,
        state_.registration_icp_rejected, pctRejected);
    }

    logRayCorrectionTotals();

    if (const auto & check = state_.gyro_clock_check; check.has_value()) {
      const auto verdict = check->verdict();
      const char * text = verdict == GyroClockCheck::Verdict::SharedClock  ? "shared"
                          : verdict == GyroClockCheck::Verdict::WrongClock ? "wrong"
                                                                           : "undecided";
      MRPT_LOG_INFO_FMT(
        "Run totals: gyro_clock=%s gyro_clock_delay=%+.3f s evidence=%.1f", text,
        check->best_delay(), check->evidence());
    }

#if defined(MOLA_LO_HAS_IMU_BIAS_SOURCE)
    {
      auto lckImu = mrpt::lockHelper(imu_state_mtx_);
      if (const auto & tot = imu_bias_totals_; tot.readings > 0) {
        const double n = static_cast<double>(tot.readings);
        MRPT_LOG_INFO_FMT(
          "Run totals: imu_bias_readings=%zu gyro_bias_mean=%.4f gyro_bias_max=%.4f deg/s "
          "acc_bias_mean=%.4f acc_bias_max=%.4f acc_bias_last=[%.4f %.4f %.4f] acc_bias_removed=%s",
          tot.readings, mrpt::RAD2DEG(tot.sum_gyro_norm / n), mrpt::RAD2DEG(tot.max_gyro_norm),
          tot.sum_acc_norm / n, tot.max_acc_norm, tot.last_acc.x, tot.last_acc.y, tot.last_acc.z,
          params_.remove_imu_acc_bias ? "true" : "false");
      }
    }
#endif

    if (state_.point_time_outlier_scans > 0) {
      MRPT_LOG_WARN_FMT(
        "Run totals: point_time_outliers: %zu scans, %zu points dropped",
        state_.point_time_outlier_scans, state_.point_time_outlier_points);
    }

    if (state_.motion_model_implausible > 0 || state_.stall_recoveries > 0) {
      MRPT_LOG_WARN_FMT(
        "Run totals: implausible_predictions=%zu stall_recoveries=%zu",
        state_.motion_model_implausible, state_.stall_recoveries);
    }

    if (state_.registration_gyro_rejected > 0) {
      MRPT_LOG_WARN_FMT(
        "Run totals: refused_by_gyroscope=%zu (registrations that turn more than its readings)",
        state_.registration_gyro_rejected);
    }

    if (state_.sparse_scan_refilters > 0) {
      MRPT_LOG_WARN_FMT(
        "Run totals: sparse_scan_refilters=%zu (scans filtered again with their own radius)",
        state_.sparse_scan_refilters);
    }

    if (state_.scans_without_deskew > 0) {
      MRPT_LOG_WARN_FMT(
        "Run totals: scans_without_deskew=%zu (the IMU de-skew method could not reconstruct the "
        "motion)",
        state_.scans_without_deskew);
    }

    if (const auto nInvalid = invalid_input_count_.load(); nInvalid > 0) {
      MRPT_LOG_WARN_FMT("Run totals: %zu observations dropped as invalid input", nInvalid);
    }

    if (const auto nSkipped = min_time_skipped_count_.load(); nSkipped > 0) {
      MRPT_LOG_INFO_FMT(
        "Run totals: %zu LiDAR scans skipped by min_time_between_scans=%.03f s", nSkipped,
        params_.min_time_between_scans);
    }

    if (params_.adaptive_decimation.enabled) {
      std::string reasons;
      for (const auto & [reason, count] : adaptive_process_reasons_) {
        reasons += mrpt::format(" %s=%zu", reason.c_str(), count);
      }
      MRPT_LOG_INFO_FMT(
        "Run totals: %zu LiDAR scans skipped by adaptive_decimation; processed because of:%s",
        adaptive_skipped_count_.load(), reasons.c_str());
    }

    if (params_.simplemap.generate) {
      saveReconstructedMapToFile();
    }

    if (params_.estimated_trajectory.save_to_file) {
      saveEstimatedTrajectoryToFile();
    }
    if (!params_.local_map_updates.save_final_local_map.empty()) {
      saveLocalMapToFile();
    }

    // This must come after save map calls above:
    while (worker_disk_io_.pendingTasks() > 0) {
      MRPT_LOG_THROTTLE_WARN(
        2.0, "shutdownCleanup(): waiting for pending tasks on the lazy-load write thread...");
      std::this_thread::sleep_for(100ms);
    }
    worker_disk_io_.clear();

  } catch (const std::exception & e) {
    std::cerr << "[LidarOdometry::shutdownCleanup] Exception: " << e.what();
  }
}

void LidarOdometry::spinOnce()
{
  MRPT_TRY_START

  const ProfilerEntry tle(profiler_, "spinOnce");

  processPendingUserRequests();

  // Force a refresh of the GUI?
  // Executed here since
  // otherwise the GUI would never show up if inactive, or if the LIDAR
  // observations are misconfigured and are not been fed in.
  // Note the explicit "!gui_.gui_created" check: in localization mode
  // (start_active=true, start_mapping_enabled=false) a prior map is loaded, so
  // the local map is not empty and the module is active. Without this check
  // neither of the other two conditions would hold and the GUI (3D scene and
  // UI controls, both built lazily on the first updateVisualization() call)
  // would never show up until the first LiDAR scan arrives.
  bool guiCreated = false;
  {
    auto lckGuiMtx = mrpt::lockHelper(state_gui_mtx_);
    guiCreated = gui_.gui_created;
  }
  // Evaluated before taking state_mtx_, since it uses state_flags_mtx_:
  const bool isNowActive = isActive();

  if (visualizer_) {
    // updateVisualization() reads state_, so it must be called with state_mtx_
    // held:
    std::unique_lock<std::mutex> lckState(state_mtx_);

    if (
      ((state_.local_map && state_.local_map->empty()) || !isNowActive || !guiCreated) &&
      mrpt::Clock::nowDouble() - gui_.timestampLastUpdateUI > 1.0) {
      updateVisualization({}, {}, lckState);
    }
  }

  // If map loading was deferred (load_map_after_gui_init=true), run it now,
  // after the GUI has had a chance to render at least once:
  if (pending_preload_map_ && guiCreated) {
    doPreloadLocalMap();
  }

  // If SLAM/Localization is disabled, refresh the current map
  // here if needed, since it won't be published until observations arrive.
  {
    auto lckState = mrpt::lockHelper(state_mtx_);

    const auto mapStamp =
      state_.last_obs_timestamp ? *state_.last_obs_timestamp : mrpt::Clock::now();

    doPublishUpdatedLocalMap(mapStamp);
  }

  // Publish optional regular diagnostics:
  if (module_is_time_to_publish_diagnostics()) {
    onPublishDiagnostics();
  }

  MRPT_TRY_END
}

void LidarOdometry::reset()
{
  ASSERTMSG_(!lastInitConfig_.empty(), "initialize() must be called first.");

  // Stop accepting new observations until initialize() is done:
  {
    auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
    state_.initialized = false;
  }

  // Reset the state under the lock, then re-initialize without holding it:
  // initialize() (via initialize_frontend()) takes state_mtx_ itself, and
  // state_mtx_ is a plain (non-recursive) mutex.
  {
    // Replacing state_ wholesale also replaces the parts guarded by their own
    // mutexes, which other threads access without state_mtx_ (IMU-derived
    // state, flags, trajectory, simplemap, busy counters, drop stats).
    // std::scoped_lock acquires them all without deadlock risk:
    std::scoped_lock lck(
      state_mtx_, imu_state_mtx_, state_flags_mtx_, state_trajectory_mtx_, state_simplemap_mtx_,
      is_busy_mtx_, drop_stats_mtx_);
    state_ = MethodState();
    session_id_++;
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
    local_map_generation_++;  // a rebuild in progress belongs to the old state
#endif
    // The compiled parameter formulas in params_ reference variables owned by
    // the parameter source destroyed above: drop them, initialize() declares
    // them again. The rest of params_ is kept, since the input thread may be
    // reading it.
    static_cast<mp2p_icp::Parameterizable &>(params_) = mp2p_icp::Parameterizable();
    pending_imu_.clear();
    latest_imu_time_ = 0;
    no_imu_at_start_ = false;
    latest_obs_time_ = 0;

    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);
    local_map_contents_stamp_ = {};
  }
  {
    // Scans still waiting for IMU belong to the pre-reset session:
    auto lck = mrpt::lockHelper(worker_lidar_wait_for_imu_list_mtx_);
    worker_lidar_wait_for_imu_list_.trim_to(0);
    first_scan_waiting_for_imu_.reset();
  }
  initialize(lastInitConfig_);
}

void LidarOdometry::flushPendingLidarScans(const std::function<void()> & onEachScanDone)
{
  using namespace std::chrono_literals;

  // Releases up to `maxScans` waiting scans, regardless of IMU coverage, and
  // blocks until the worker is idle. Infinity as the coverage time: the scans are
  // waiting for data that will never arrive, so the alternative is to discard
  // them.
  const auto releaseAndWait = [this](std::size_t maxScans) {
    {
      auto fut = releaseLidarScansToWorker(std::numeric_limits<double>::infinity(), maxScans);

      if (fut.valid()) {
        try {
          fut.get();
        } catch (const std::future_error &) {
          // The pool discarded the task under its "keep freshest" policy, which
          // breaks the promise. Nothing to wait for then.
        }
      }
      // The future goes out of scope here: a held future keeps the callable of
      // a discarded task, hence its busy token, alive.
    }

    // Anything else still in flight:
    while (isBusy()) {
      std::this_thread::sleep_for(1ms);
    }
  };

  // Lossless mode processes every waiting scan: one at a time, so the caller
  // can see the state each one leaves.
  if (onEachScanDone && !params_.drop_stale_scans) {
    for (;;) {
      {
        auto lck = mrpt::lockHelper(worker_lidar_wait_for_imu_list_mtx_);
        if (worker_lidar_wait_for_imu_list_.size() == 0) {
          break;
        }
      }
      releaseAndWait(1);
      onEachScanDone();
    }
    return;
  }

  releaseAndWait(std::numeric_limits<std::size_t>::max());

  if (onEachScanDone) {
    onEachScanDone();
  }
}

bool LidarOdometry::isBusy() const { return lidar_tasks_alive_.load() != 0; }

#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
void LidarOdometry::onEndOfInput() { flushPendingLidarScans(); }
#endif

bool LidarOdometry::isActive() const
{
  auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
  return state_.active;
}

bool LidarOdometry::hasFatalError() const
{
  auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
  return state_.fatal_error;
}

void LidarOdometry::setActive(const bool active)
{
  auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
  state_.active = active;
}

mrpt::poses::CPose3DInterpolator LidarOdometry::estimatedTrajectory() const
{
  auto lck = mrpt::lockHelper(state_trajectory_mtx_);
  return state_.estimated_trajectory;
}

std::optional<mrpt::Clock::time_point> LidarOdometry::newestTrajectoryStamp() const
{
  auto lck = mrpt::lockHelper(state_trajectory_mtx_);
  if (state_.estimated_trajectory.empty()) {
    return std::nullopt;
  }
  return state_.estimated_trajectory.rbegin()->first;
}

mrpt::maps::CSimpleMap LidarOdometry::reconstructedMap() const
{
  auto lck = mrpt::lockHelper(state_simplemap_mtx_);
  return state_.reconstructed_simplemap;
}

void LidarOdometry::setLocalMapScanCallback(LocalMapScanCallback cb)
{
  auto lck = mrpt::lockHelper(state_mtx_);
  local_map_scan_callback_ = std::move(cb);
}

std::optional<std::tuple<mrpt::poses::CPose3DPDFGaussian, mrpt::math::TTwist3D>>
LidarOdometry::lastEstimatedState() const
{
  {
    auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
    if (!state_.initialized || state_.fatal_error) {
      return {};
    }
  }

  return statusSnapshot()->estimated_state;
}

double LidarOdometry::lastIcpQuality() const
{
  {
    auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);
    if (!state_.initialized || state_.fatal_error) {
      return 0;
    }
  }

  return statusSnapshot()->icp_quality;
}

std::shared_ptr<const LidarOdometry::StatusSnapshot> LidarOdometry::statusSnapshot() const
{
  auto lck = mrpt::lockHelper(status_snapshot_mtx_);
  return status_snapshot_;
}

void LidarOdometry::updateStatusSnapshot()
{
  auto s = std::make_shared<StatusSnapshot>();

  if (state_.last_motion_model_output) {
    s->estimated_state.emplace(state_.last_lidar_pose, state_.last_motion_model_output->twist);
  }
  s->icp_quality = state_.last_icp_quality;
  s->icp_iterations = state_.last_icp_iterations;
  s->icp_was_good = state_.last_icp_was_good;
  s->last_icp_timestamp = state_.last_icp_timestamp;
  s->last_obs_timestamp = state_.last_obs_timestamp;
  s->last_obs_reception_time = state_.last_obs_reception_time;
  s->scan_period_sec = state_.last_observed_scan_period_sec;
  s->average_process_time = profiler_.getMeanTime("onLidar");
  if (state_.local_map) {
    for (const auto & [layerName, layerMap] : state_.local_map->layers) {
      std::optional<std::size_t> nPoints;
      if (const auto pts = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(layerMap); pts) {
        nPoints = pts->size();
      }
      s->local_map_layer_points.emplace_back(layerName, nPoints);
    }
  }
  s->diagnostics_thresholds = params_.diagnostics;

  auto lck = mrpt::lockHelper(status_snapshot_mtx_);
  status_snapshot_ = std::move(s);
}

void LidarOdometry::saveEstimatedTrajectoryToFile() const
{
  // A queued request may change the file name concurrently:
  std::string fil;
  {
    auto lckState = mrpt::lockHelper(state_mtx_);
    fil = params_.estimated_trajectory.output_file;
  }
  if (fil.empty()) {
    return;
  }

  auto lck = mrpt::lockHelper(state_trajectory_mtx_);

  MRPT_LOG_INFO_STREAM(
    "Saving estimated trajectory with " << state_.estimated_trajectory.size()
                                        << " keyframes to file '" << fil << "' in TUM format...");

  state_.estimated_trajectory.saveToTextFile_TUM(fil);

  MRPT_LOG_INFO("Final trajectory saved.");
}

void LidarOdometry::saveReconstructedMapToFile() const
{
  // A queued request may change the file name concurrently:
  std::string fil;
  {
    auto lckState = mrpt::lockHelper(state_mtx_);
    fil = params_.simplemap.save_final_map_to_file;
  }
  if (fil.empty()) {
    return;
  }

  // make sure the unload queue is empty first,
  // so if we have this feature enabled, all SF entries have been
  // "externalized" to make reading them much faster and less RAM
  // intensive:
  unloadPastSimplemapObservations(0 /* unload until queue is empty */, fil);

  auto lck = mrpt::lockHelper(state_simplemap_mtx_);

  MRPT_LOG_INFO_STREAM(
    "Saving final simplemap with " << state_.reconstructed_simplemap.size()
                                   << " keyframes to file '" << fil << "'...");
  std::cout.flush();

  ASSERTMSG_(state_.reconstructed_simplemap.saveToFile(fil), "Error saving final simplemap file");

  MRPT_LOG_INFO("Final simplemap saved.");
}

void LidarOdometry::saveLocalMapToFile() const
{
  if (params_.local_map_updates.save_final_local_map.empty()) {
    return;
  }

  auto lck = mrpt::lockHelper(state_mtx_);

  const auto fil = params_.local_map_updates.save_final_local_map;

  MRPT_LOG_INFO_STREAM("Saving final metric map to file '" << fil << "'...");
  std::cout.flush();

  const bool saved_ok = state_.local_map->save_to_file(fil);
  if (!saved_ok) {
    MRPT_LOG_ERROR_STREAM("Error saving map to: " << fil);
  } else {
    MRPT_LOG_INFO("Final local metric map saved.");
  }
}

void LidarOdometry::unloadPastSimplemapObservations(
  const size_t maxSizeUnloadQueue, const std::string & simplemapFile) const
{
  auto lck = mrpt::lockHelper(state_simplemap_mtx_);

  auto & pso = state_.past_simplemaps_observations;

  while (pso.size() > maxSizeUnloadQueue) {
    for (auto & o : *pso.begin()->second) {
      handleUnloadSinglePastObservation(o, simplemapFile);
    }

    pso.erase(pso.begin());
  }
}

std::string LidarOdometry::prepareLazyLoadDirectory(
  const std::string & simplemapFile, bool setAsLazyLoadPathBase) const
{
  const std::string out_basedir = mrpt::system::pathJoin(
    {mrpt::system::extractFileDirectory(simplemapFile),
     mrpt::system::extractFileName(simplemapFile) + std::string("_Images")});

  if (!mrpt::system::directoryExists(out_basedir)) {
    const bool dirCreatedOk = mrpt::system::createDirectory(out_basedir);
    ASSERTMSG_(
      dirCreatedOk,
      mrpt::format(
        "Error creating lazy-load directory for output simplemap: '%s'", out_basedir.c_str()));

    MRPT_LOG_INFO_STREAM("Creating lazy-load directory for output .simplemap: " << out_basedir);
  }

  // Establish as reference external path base:
  if (setAsLazyLoadPathBase) {
    mrpt::io::setLazyLoadPathBase(out_basedir);
  }

  return out_basedir;
}

mrpt::obs::CObservation::Ptr LidarOdometry::keyframeObservation(
  const mrpt::obs::CObservation::ConstPtr & o) const
{
  using mrpt::obs::CObservationImage;

  auto img = std::dynamic_pointer_cast<const CObservationImage>(o);
  const auto & file = params_.simplemap.save_final_map_to_file;
  const auto & fmt = params_.simplemap.image_format;
  // Already a file (e.g. from a lazy-load dataset), not 8-bit, or no files
  // requested: stored as is.
  if (
    !img || img->image.isExternallyStored() ||
    img->image.getPixelDepth() != mrpt::img::PixelDepth::D8U || file.empty() || fmt == "inline") {
    return std::const_pointer_cast<mrpt::obs::CObservation>(o);
  }

  // A copy that refers to an image file, written from the original, which is
  // shared with other modules and left untouched. Not the lazy-load path base
  // of the process: nothing loads these images back in this run.
  const auto filename = external_observation_file_name(*img, fmt);
  const auto path = mrpt::system::pathJoin({prepareLazyLoadDirectory(file, false), filename});
  const int quality = params_.simplemap.jpeg_quality;
  const auto fut = this->worker_disk_io_.enqueue([img, path, quality]() {
    try {
      if (!img->image.saveToFile(path, quality)) {
        std::cerr << "[LidarOdometry] Error saving keyframe image to: " << path << "\n";
      }
    } catch (const std::exception & e) {
      std::cerr << "[LidarOdometry] Error saving keyframe image to: " << path << ": " << e.what()
                << "\n";
    }
  });
  (void)fut;
  return external_image_copy(*img, filename);
}

void LidarOdometry::handleUnloadSinglePastObservation(
  mrpt::obs::CObservation::Ptr & o, const std::string & simplemapFile) const
{
  using mrpt::obs::CObservationPointCloud;

  // Generic method first: it will work with datasets providing input
  // observations *already* in lazy-load format:
  o->unload();

  // special case: point cloud
  auto oPts = std::dynamic_pointer_cast<CObservationPointCloud>(o);
  if (!oPts) {
    return;
  }

  if (oPts->isExternallyStored()) {
    return;  // already external, do nothing.
  }

  if (simplemapFile.empty()) {
    return;  // no generation of simplemap requested by the user
  }

  if (!params_.simplemap.generate_lazy_load_scan_files) {
    return;  // feature is disabled
  }

  ASSERT_(oPts->pointcloud);

  const std::string filename = external_observation_file_name(*oPts, "bin");

  prepareLazyLoadDirectory(simplemapFile, true);

  oPts->setAsExternalStorage(
    filename, CObservationPointCloud::ExternalStorageFormat::MRPT_Serialization);

  // Since unload() does the actual saving to disk and it might take some time, let's run it in its own thread.
  const auto fut = this->worker_disk_io_.enqueue([oPts]() {
    try {
      oPts->unload();
    } catch (const std::exception & e) {
      std::cerr << "[LidarOdometry] handleUnloadSinglePastObservation(): Error saving "
                   "observation to disk: "
                << e.what() << "\n";
    }
  });
  (void)fut;
}

void LidarOdometry::enqueue_request(const std::function<void()> & userRequest)
{
  auto lck = mrpt::lockHelper(requests_mtx_);
  requests_.push_back(userRequest);
}

void LidarOdometry::enqueue_locked_request(const std::function<void()> & userRequest)
{
  enqueue_request([this, userRequest]() {
    auto lck = mrpt::lockHelper(state_mtx_);
    userRequest();
  });
}

void LidarOdometry::processPendingUserRequests()
{
  // Swap-and-release pattern:
  //  1) Atomically take ownership of the pending list by swapping it out
  //     under requests_mtx_.
  //  2) Release requests_mtx_ before executing any user lambda.
  // This is required because a request body may legitimately call
  // enqueue_request() (which would self-deadlock on a non-recursive mutex),
  // or take state_mtx_ (a previous version of this function held it here,
  // stalling ROS service threads that called e.g. relocalize_near_pose_pdf).
  std::vector<std::function<void()>> pending;
  {
    auto lck = mrpt::lockHelper(requests_mtx_);
    pending.swap(requests_);
  }

  for (const auto & r : pending) {
    try {
      r();
    } catch (const std::exception & e) {
      MRPT_LOG_ERROR_STREAM("Error processing asynchronous enqueue_request(): " << e.what());
    }
  }
}

#if defined(MOLA_LO_HAS_ONLINE_VERSION_CHECK)
namespace
{
std::string http_get(const std::string & host, const std::string & path = "/")
{
  const int port = 80;

  // Resolve hostname
  hostent * server = gethostbyname(host.c_str());  // NOLINT
  if (server == nullptr) {
    throw std::runtime_error("Error: no such host");
  }

  // Create socket
  int sock = socket(AF_INET, SOCK_STREAM, 0);
  if (sock < 0) {
    throw std::runtime_error("Error: opening socket");
  }

  // Build server address struct
  sockaddr_in serv_addr{};
  serv_addr.sin_family = AF_INET;
  serv_addr.sin_port = htons(port);
  std::memcpy(&serv_addr.sin_addr.s_addr, server->h_addr, server->h_length);

  // Connect
  if (connect(sock, reinterpret_cast<sockaddr *>(&serv_addr), sizeof(serv_addr)) < 0) {  // NOLINT
    close(sock);
    throw std::runtime_error("Error: connecting");
  }

  // Send HTTP request
  std::ostringstream request;
  request << "GET " << path << " HTTP/1.0\r\n"
          << "Host: " << host << "\r\n"
          << "Connection: close\r\n\r\n";

  std::string req_str = request.str();
  send(sock, req_str.c_str(), req_str.size(), 0);

  // Read response
  std::string response;
  std::array<char, 1024> buffer = {};
  ssize_t bytes = 0;
  while ((bytes = recv(sock, buffer.data(), buffer.size() - 1, 0)) > 0) {
    buffer[bytes] = '\0';
    response += std::string(buffer.data());
  }

  close(sock);
  return response;
}
bool parse_http_response(const std::string & response, std::string & body_out)
{
  std::istringstream ss(response);
  std::string line;

  // Parse status line
  if (!std::getline(ss, line)) {
    return false;
  }

  if (line.find("200") == std::string::npos) {
    return false;  // not 200 OK
  }

  // Skip headers
  while (std::getline(ss, line)) {
    if (line == "\r" || line.empty()) {
      break;
    }
  }

  // Read remaining lines as body
  std::ostringstream body;
  while (std::getline(ss, line)) {
    body << line;
    if (!ss.eof()) {
      body << '\n';
    }
  }

  // Trim whitespace
  std::string raw = body.str();

  // Remove leading whitespace
  size_t start = raw.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) {
    body_out.clear();
    return true;
  }

  // Remove trailing whitespace
  size_t end = raw.find_last_not_of(" \t\r\n");

  body_out = raw.substr(start, end - start + 1);
  return true;
}

bool version_greater(const std::string & a, const std::string & b)  // NOLINT
{
  std::istringstream sa(a);
  std::istringstream sb(b);
  int va = 0;
  int vb = 0;
  char dot = 0;

  while (true) {
    if (!(sa >> va)) {
      va = 0;  // default 0 if missing
    }
    if (!(sb >> vb)) {
      vb = 0;
    }

    if (va > vb) {
      return true;
    }
    if (va < vb) {
      return false;
    }

    // consume '.' if present
    if (!(sa >> dot) && !(sb >> dot)) {
      break;  // both ended
    }
  }
  return false;  // equal or smaller
}

void check_new_version(mrpt::config::CConfigFile & cfg)
{
  // Opt-out, e.g. for offline machines or for deterministic test coverage:
  if (mrpt::get_env<bool>("MOLA_LO_DISABLE_VERSION_CHECK", false)) {
    return;
  }

  // Do we need to check today?
  const auto lastTim = cfg.read_double("config", "last_version_check", 0);
  const auto now = mrpt::Clock::nowDouble();
  if (now < lastTim + 24 * 60 * 60) {
    return;
  }
  // Check in a detached thread, which may outlive this module: it must not
  // reference it. Any failure is silently ignored.
  std::thread([]() {
    try {
      auto response = http_get("docs.mola-slam.org", "/latest/mola_lidar_odometry.version");
      std::string body;
      if (parse_http_response(response, body) && version_greater(body, MOLA_LO_VERSION)) {
        std::cerr << mrpt::format(
          "[mola-lidar-odometry] A newer version of mola_lidar_odometry is available: '%s' "
          "(current: '%s')\n",
          body.c_str(), MOLA_LO_VERSION);
      }
    } catch (const std::exception &) {
    }
  }).detach();

  cfg.write("config", "last_version_check", mrpt::format("%f", now));
}
}  // namespace
#endif

void LidarOdometry::onInitializePersistentState()
{
  try {
    // Get user app config file
    char appCfgFile[2048];
    ::get_user_config_file(appCfgFile, sizeof(appCfgFile), "mola-lidar-odometry");
    mrpt::config::CConfigFile appCfg(appCfgFile);

    // Handle persistent values:
    appCfg.write("config", "last_run", mrpt::format("%f", mrpt::Clock::nowDouble()));

    // Handle printing a notice of newer versions available:
#if defined(MOLA_LO_HAS_ONLINE_VERSION_CHECK)
    check_new_version(appCfg);
#endif

  } catch (const std::exception & e) {
    MRPT_LOG_WARN_STREAM("Error initializing persistent config file:\n" << e.what());
  }
}

void LidarOdometry::doWriteDebugTracesFile(const mrpt::Clock::time_point & scan_ref_time)
{
  if (!params_.debug_traces.save_to_file) {
    return;  // disabled
  }

  if (debug_traces_of_ && !debug_traces_of_->is_open()) {
    return;  // apparently, an error creating the file
  }

  bool firstLine = false;
  if (!debug_traces_of_) {
    debug_traces_of_.emplace();
    debug_traces_of_->open(params_.debug_traces.output_file);
    if (debug_traces_of_->is_open()) {
      MRPT_LOG_INFO_STREAM("Writing debug traces to: " << params_.debug_traces.output_file);
      firstLine = true;
    } else {
      MRPT_LOG_ERROR_STREAM(
        "Could not create debug traces file: " << params_.debug_traces.output_file);
      return;
    }
  }

  auto & of = debug_traces_of_.value();

  auto vars = [this]() {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    return state_.parameter_source.getVariableValues();
  }();
  vars["timestamp"] = mrpt::Clock::toDouble(scan_ref_time);
  vars["time_onLidar"] = profiler_.getLastTime("onLidar");

  // The columns are fixed by the first row: a variable missing later leaves
  // its cell empty, and one appearing later is not written.
  if (firstLine) {
    debug_traces_columns_.clear();
    for (const auto & [name, value] : vars) {
      debug_traces_columns_.push_back(name);
      of << "\"" << name << "\",";
    }
    of << "\n";
  }
  std::size_t written = 0;
  for (const auto & name : debug_traces_columns_) {
    if (const auto it = vars.find(name); it != vars.end()) {
      of << mrpt::format("%f", it->second);
      written++;
    }
    of << ",";
  }
  of << "\n";

  if (!debug_traces_new_vars_warned_ && written < vars.size()) {
    debug_traces_new_vars_warned_ = true;
    MRPT_LOG_WARN(
      "Debug traces: some variables appeared after the first row and are not written to the "
      "file.");
  }
}

void LidarOdometry::addDropStats(bool frame_is_dropped)
{
  auto lck = mrpt::lockHelper(drop_stats_mtx_);
  state_.drop_frames_stats_good[state_.drop_frames_stats_next_index] = !frame_is_dropped;
  state_.drop_frames_stats_dropped[state_.drop_frames_stats_next_index] = frame_is_dropped;
  if (++state_.drop_frames_stats_next_index >= MethodState::DROP_STATS_WINDOW_LENGTH) {
    state_.drop_frames_stats_next_index = 0;
  }
}

double LidarOdometry::getDropStats() const
{
  auto lck = mrpt::lockHelper(drop_stats_mtx_);
  const auto good =
    std::count(state_.drop_frames_stats_good.begin(), state_.drop_frames_stats_good.end(), true);
  const auto bad = std::count(
    state_.drop_frames_stats_dropped.begin(), state_.drop_frames_stats_dropped.end(), true);
  const auto total = static_cast<double>(good + bad);
  return total != 0 ? static_cast<double>(bad) / total : .0;
}

}  // namespace mola
