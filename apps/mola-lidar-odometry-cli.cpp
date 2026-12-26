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
 * @file   mola-lidar-odometry-cli.cpp
 * @brief  main() for the cli app running lidar-inertial odometry for
 *         offline datasets.
 * @author Jose Luis Blanco Claraco
 * @date   Sep 22, 2023
 */

#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_kernel/interfaces/LocalizationSourceBase.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/interfaces/RawDataConsumer.h>
#include <mola_kernel/pretty_print_exception.h>
#include <mola_lidar_odometry/GravityLeveler.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_lidar_odometry/SimplemapLeveling.h>
#include <mola_lidar_odometry/WallUpReader.h>
#include <mola_yaml/yaml_helpers.h>
#include <mp2p_icp/metricmap.h>
#include <mrpt/core/Clock.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/get_env.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationRobotPose.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/obs/CObservationVelodyneScan.h>
#include <mrpt/obs/CRawlog.h>
#include <mrpt/poses/CPose3DInterpolator.h>
#include <mrpt/poses/CPose3DPDF.h>
#include <mrpt/rtti/CObject.h>
#include <mrpt/system/COutputLogger.h>
#include <mrpt/system/datetime.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/os.h>
#include <mrpt/system/progress.h>
#include <mrpt/system/string_utils.h>

#include <cmath>
#include <memory>

#if defined(HAVE_MOLA_SE_SIMPLE)
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#endif

#if defined(HAVE_MOLA_INPUT_KITTI)
#include <mola_input_kitti_dataset/KittiOdometryDataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_KITTI360)
#include <mola_input_kitti360_dataset/Kitti360Dataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_MULRAN)
#include <mola_input_mulran_dataset/MulranDataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_RAWLOG)
#include <mola_input_rawlog/RawlogDataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG2)
#include <mola_input_rosbag2/Rosbag2Dataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG1)
#include <mola_input_rosbag1/Rosbag1Dataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_PARIS_LUCO)
#include <mola_input_paris_luco_dataset/ParisLucoDataset.h>
#endif

#if defined(MOLA_LO_CLI_HAS_TBB)
#include <mola_kernel/utils/parallelism.h>
#include <tbb/global_control.h>
#define MOLA_LO_CLI_CAP_THREADS
#endif

#include <CLI/CLI.hpp>
#include <algorithm>
#include <csignal>  // sigaction
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
#include <mola_kernel/utils/OfflineReplay.h>
#else
#include <condition_variable>
#include <deque>
#include <functional>
#include <thread>
#endif

namespace
{

#if !defined(MOLA_LO_HAS_OFFLINE_REPLAY)
// Fallback for mola_kernel versions without mola::OfflineReplay.
/** Reads dataset entries [first, last) in order on a background thread, up to
 *  `depth` entries ahead of the consumer, so reading and decoding overlap with
 *  the odometry. Reads stay sequential and in order, so what each entry
 *  contains does not change. */
class DatasetReadAhead
{
public:
  using Entry = mrpt::obs::CSensoryFrame::Ptr;

  DatasetReadAhead(std::function<Entry(size_t)> read, size_t first, size_t last, size_t depth)
  : read_(std::move(read)), depth_(depth), thread_([this, first, last]() { run(first, last); })
  {
  }

  ~DatasetReadAhead()
  {
    {
      std::lock_guard<std::mutex> lck(mtx_);
      stop_ = true;
    }
    cv_.notify_all();
    thread_.join();
  }

  DatasetReadAhead(const DatasetReadAhead &) = delete;
  DatasetReadAhead & operator=(const DatasetReadAhead &) = delete;
  DatasetReadAhead(DatasetReadAhead &&) = delete;
  DatasetReadAhead & operator=(DatasetReadAhead &&) = delete;

  /// The next entry, in order. Rethrows what reading it threw.
  Entry next()
  {
    std::unique_lock<std::mutex> lck(mtx_);
    cv_.wait(lck, [this]() { return !queue_.empty(); });
    auto [entry, error] = std::move(queue_.front());
    queue_.pop_front();
    lck.unlock();
    cv_.notify_all();
    if (error) {
      std::rethrow_exception(error);
    }
    return entry;
  }

private:
  void run(size_t first, size_t last)
  {
    for (size_t i = first; i < last; i++) {
      {
        std::unique_lock<std::mutex> lck(mtx_);
        cv_.wait(lck, [this]() { return stop_ || queue_.size() < depth_; });
        if (stop_) {
          return;
        }
      }
      Entry entry;
      std::exception_ptr error;
      try {
        entry = read_(i);
      } catch (...) {
        error = std::current_exception();
      }
      {
        std::lock_guard<std::mutex> lck(mtx_);
        queue_.emplace_back(std::move(entry), error);
      }
      cv_.notify_all();
      if (error) {
        return;
      }
    }
  }

  std::function<Entry(size_t)> read_;
  const size_t depth_;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::deque<std::pair<Entry, std::exception_ptr>> queue_;
  bool stop_ = false;
  std::thread thread_;  // last: starts after the rest
};
#endif

// Thin wrapper mimicking TCLAP::ValueArg's isSet()/getValue() so the rest of
// this file (option consumption below) stays a straightforward read.
template <typename T>
struct Opt
{
  T value{};
  CLI::Option * opt = nullptr;

  bool isSet() const { return opt && opt->count() > 0; }
  const T & getValue() const { return value; }
};

struct Cli
{
  // Declare supported cli switches ===========
  CLI::App cmd{"mola-lidar-odometry-cli"};

  Opt<std::string> argYAML;
  Opt<std::string> arg_verbosity_level;
  Opt<std::string> arg_plugins;
  Opt<std::string> arg_stateEstimatorClass;
  Opt<std::string> arg_stateEstimatorParams;
  Opt<std::vector<std::string>> arg_moduleClasses;
  Opt<std::vector<std::string>> arg_moduleParams;
  Opt<std::string> arg_outPath;
  Opt<std::string> arg_outPathFused;
  Opt<std::string> arg_outPathSmoothed;
  Opt<std::string> arg_outEstimatorFrame;
  Opt<bool> arg_levelFused;
  Opt<double> arg_levelFusedDeadband;
  Opt<double> arg_levelFusedRandomWalk;
  Opt<bool> arg_levelFusedWalls;
  Opt<bool> arg_levelFusedWallsOnly;
  Opt<double> arg_levelFusedWallsWindow;
  Opt<double> arg_levelFusedWallsPeriod;
  Opt<double> arg_levelFusedWallsFlatsWeight;
  Opt<double> arg_levelFusedWallsDeadband;
  Opt<double> arg_levelFusedWallsRandomWalk;
  Opt<double> arg_levelFusedWallsMaxTilt;
  Opt<double> arg_levelFusedWallsMaxWallsFloors;
  Opt<double> arg_levelFusedWallsPlaceRadius;
  Opt<double> arg_levelFusedWallsRevisitRadius;
  Opt<double> arg_levelFusedWallsWarmup;
  Opt<bool> arg_levelSimpleMap;
  Opt<std::string> arg_moduleAttitudeLabel;
  Opt<std::string> arg_outTwist;
  Opt<std::string> arg_outSimpleMap;
  Opt<std::string> arg_outGeoRef;
  Opt<int> arg_firstN;
  Opt<int> arg_skipFirstN;
  Opt<std::string> arg_lidarLabel;
  Opt<std::string> arg_imuLabel;
  Opt<std::string> arg_baseLinkName;
  Opt<std::string> arg_tfTopic;
  Opt<std::string> arg_tfStaticTopic;
  Opt<double> arg_progressBarPeriod;

// Input dataset can come from one of these:
// --------------------------------------------
#if defined(HAVE_MOLA_INPUT_RAWLOG)
  Opt<std::string> argRawlog;
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG2)
  Opt<std::string> argRosbag2;
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG1)
  Opt<std::string> argRosbag1;
#endif

#if defined(HAVE_MOLA_INPUT_KITTI)
  Opt<std::string> argKittiSeq;
  Opt<double> argKittiAngleDeg;
#endif

#if defined(HAVE_MOLA_INPUT_KITTI360)
  Opt<std::string> argKitti360Seq;
#endif

#if defined(HAVE_MOLA_INPUT_MULRAN)
  Opt<std::string> argMulranSeq;
#endif

#if defined(HAVE_MOLA_INPUT_PARIS_LUCO)
  Opt<bool> argParisLucoSeq;
#endif

  Cli()
  {
    cmd.set_version_flag("--version", std::string(MOLA_LO_VERSION));

    argYAML.opt =
      cmd
        .add_option(
          "-c,--config", argYAML.value, "Input pipeline YAML config file (required) (*.yml)")
        ->required();

    arg_verbosity_level.opt = cmd.add_option(
      "-v,--verbosity", arg_verbosity_level.value,
      "Verbosity level: ERROR|WARN|INFO|DEBUG {Default: INFO}");

    arg_plugins.opt = cmd
                        .add_option(
                          "-l,--load-plugins", arg_plugins.value,
                          "One or more {comma separated} *.so files to load as plugins")
                        ->option_text("foobar.so");

    arg_stateEstimatorClass.opt =
      cmd
        .add_option(
          "--state-estimator", arg_stateEstimatorClass.value,
          "The C++ class name of the state estimator to use")
        ->option_text("(StateEstimationSimple|StateEstimationSmoother)");

    // No option_text() here: CLI11 only shows the REQUIRED marker in --help
    // when the type name is auto-generated (as --config does), not when
    // option_text() overrides it.
    arg_stateEstimatorParams.opt =
      cmd
        .add_option(
          "--state-estimator-param-file", arg_stateEstimatorParams.value,
          "Path to YAML parameters file to configure the state estimator.")
        ->required();

    // Additional front-ends. Given as two parallel, repeatable options paired
    // up in order, mirroring --state-estimator / --state-estimator-param-file.
    arg_moduleClasses.opt =
      cmd
        .add_option(
          "--module", arg_moduleClasses.value,
          "C++ class name of an additional MOLA module to run alongside the LiDAR odometry, "
          "e.g. a second front-end. Repeatable; each one needs a --module-param-file.")
        ->option_text("mola::TheModuleClass ...");

    arg_moduleAttitudeLabel.opt =
      cmd
        .add_option(
          "--module-pose-as-observation", arg_moduleAttitudeLabel.value,
          "Republish each --module's own localization updates as a CObservationRobotPose under "
          "this sensor label, so the LiDAR odometry can consume them directly (e.g. as "
          "deskew_odometry_sensor_label). Without this the module reaches the odometry only "
          "through the state estimator's motion prior.")
        ->option_text("visual_odom_pose");
    arg_moduleParams.opt = cmd
                             .add_option(
                               "--module-param-file", arg_moduleParams.value,
                               "Path to the YAML parameters file for each --module, in the "
                               "same order.")
                             ->option_text("module-params.yaml ...");

    arg_outPath.opt = cmd
                        .add_option(
                          "--output-tum-path", arg_outPath.value,
                          "Save the estimated path as a TXT file using the TUM file format {see "
                          "evo docs}")
                        ->option_text("output-trajectory.txt");

    arg_outPathFused.opt =
      cmd
        .add_option(
          "--output-tum-path-fused", arg_outPathFused.value,
          "Save the STATE ESTIMATOR's fused trajectory, sampled at each processed scan. "
          "--output-tum-path saves the LiDAR odometry's own registered poses instead, which "
          "carry a second front-end's contribution only through the motion prior.")
        ->option_text("output-fused.txt");

    arg_outEstimatorFrame.opt =
      cmd
        .add_option(
          "--output-estimator-frame", arg_outEstimatorFrame.value,
          "Frame in which --output-tum-path-fused and --output-tum-path-smoothed sample the "
          "state estimator (default: the odometry's publish_reference_frame). The odometry "
          "frame is anchored on the odometry's own poses; the estimator's reference frame "
          "(e.g. 'map') gives its own estimate.")
        ->option_text("map");

    arg_levelFused.opt = cmd.add_flag(
      "--output-fused-gravity-leveled", arg_levelFused.value,
      "Level the trajectory saved by --output-tum-path-fused with the IMU's gravity reading "
      "(mola::GravityLeveler): a causal correction of the frame tilt that only changes what is "
      "written out, never the odometry or the estimator. Only that path changes; the "
      "simplemap too with --output-simplemap-gravity-leveled.");

    arg_levelFusedDeadband.value = mola::GravityLeveler::Parameters{}.deadband;
    arg_levelFusedDeadband.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-deadband", arg_levelFusedDeadband.value,
          "Tilt [deg] that --output-fused-gravity-leveled leaves uncorrected.")
        ->option_text(std::to_string(arg_levelFusedDeadband.value));

    arg_levelFusedRandomWalk.value = mola::GravityLeveler::Parameters{}.tilt_random_walk;
    arg_levelFusedRandomWalk.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-random-walk", arg_levelFusedRandomWalk.value,
          "Random walk of the frame tilt [deg/sqrt(s)] assumed by --output-fused-gravity-leveled.")
        ->option_text(std::to_string(arg_levelFusedRandomWalk.value));

    arg_levelFusedWalls.opt = cmd.add_flag(
      "--output-fused-gravity-leveled-walls", arg_levelFusedWalls.value,
      "Also level the fused path with the up direction of the walls, floors and ceilings in "
      "the registered scans (mola::WallUpReader): plumb and level structure read in the "
      "trajectory frame, without the accelerometer's dynamics. Implies "
      "--output-fused-gravity-leveled. Needs the fused path in the odometry frame.");

    arg_levelFusedWallsOnly.opt = cmd.add_flag(
      "--output-fused-gravity-leveled-walls-only", arg_levelFusedWallsOnly.value,
      "As --output-fused-gravity-leveled-walls, without the accelerometer readings. The "
      "correction then never fades, as no reading takes over when walls are out of view.");

    arg_levelSimpleMap.opt = cmd.add_flag(
      "--output-simplemap-gravity-leveled", arg_levelSimpleMap.value,
      "Move every keyframe of the simplemap saved by --output-simplemap by the correction the "
      "leveled fused path had at its stamp, so the map is leveled too. Needs a leveling "
      "option and the fused path in the odometry frame. Only that simplemap: one the odometry "
      "saves itself (MOLA_SIMPLEMAP_OUTPUT, without --output-simplemap) is not leveled.");

    arg_levelFusedWallsWindow.value = mola::WallUpReader::Parameters{}.window;
    arg_levelFusedWallsWindow.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-window", arg_levelFusedWallsWindow.value,
          "Seconds of registered scans behind each wall reading.")
        ->option_text(std::to_string(arg_levelFusedWallsWindow.value));

    arg_levelFusedWallsPeriod.value = mola::WallUpReader::Parameters{}.period;
    arg_levelFusedWallsPeriod.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-period", arg_levelFusedWallsPeriod.value,
          "Seconds between wall readings (> 0).")
        ->option_text(std::to_string(arg_levelFusedWallsPeriod.value));

    arg_levelFusedWallsFlatsWeight.value = mola::WallUpReader::Parameters{}.flats_weight;
    arg_levelFusedWallsFlatsWeight.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-flats-weight", arg_levelFusedWallsFlatsWeight.value,
          "Weight of floors and ceilings against walls in the wall readings (0: walls only, "
          "for scenes whose floors slope).")
        ->option_text(std::to_string(arg_levelFusedWallsFlatsWeight.value));

    arg_levelFusedWallsDeadband.value = mola::GravityLeveler::Parameters{}.up_reading_deadband;
    arg_levelFusedWallsDeadband.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-deadband", arg_levelFusedWallsDeadband.value,
          "Tilt [deg] left uncorrected while wall readings are recent (the narrower deadband "
          "of precise readings).")
        ->option_text(std::to_string(arg_levelFusedWallsDeadband.value));

    arg_levelFusedWallsRandomWalk.value = mola::GravityLeveler::Parameters{}.up_reading_random_walk;
    arg_levelFusedWallsRandomWalk.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-random-walk", arg_levelFusedWallsRandomWalk.value,
          "Random walk of the frame tilt [deg/sqrt(s)] while wall readings are recent.")
        ->option_text(std::to_string(arg_levelFusedWallsRandomWalk.value));

    arg_levelFusedWallsMaxTilt.value = mola::GravityLeveler::Parameters{}.max_up_tilt;
    arg_levelFusedWallsMaxTilt.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-max-tilt", arg_levelFusedWallsMaxTilt.value,
          "Wall readings that see the trajectory frame tilted beyond this [deg] are ignored. "
          "Beyond the accelerometer's own limit (" +
            std::to_string(mola::GravityLeveler::Parameters{}.max_tilt) +
            " deg) they are taken only while the accelerometer also sees the frame beyond it; "
            "with -walls-only, only if this option is given.")
        ->option_text(std::to_string(arg_levelFusedWallsMaxTilt.value));

    arg_levelFusedWallsMaxWallsFloors.value =
      mola::WallUpReader::Parameters{}.max_walls_floors_angle;
    arg_levelFusedWallsMaxWallsFloors.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-max-walls-floors-deg",
          arg_levelFusedWallsMaxWallsFloors.value,
          "No wall reading from a window whose walls and floors, each on its own, are more than "
          "this apart on up [deg] (sloped ground, leaning walls), nor from one with floors "
          "whose walls alone cannot confirm them (a single facade direction, open ground). "
          "0: no check.")
        ->option_text(std::to_string(arg_levelFusedWallsMaxWallsFloors.value));

    arg_levelFusedWallsPlaceRadius.value =
      mola::GravityLeveler::Parameters{}.up_reading_place_radius;
    arg_levelFusedWallsPlaceRadius.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-place-radius", arg_levelFusedWallsPlaceRadius.value,
          "Level each pose with the accepted wall readings taken within this horizontal distance "
          "[m] of it on the same floor (1.5 m in height), fading into the latest ones toward "
          "their edge: on a revisit the place's own readings come back (0: by time only).")
        ->option_text(std::to_string(arg_levelFusedWallsPlaceRadius.value));

    arg_levelFusedWallsRevisitRadius.value = 1.0;
    arg_levelFusedWallsRevisitRadius.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-revisit-radius",
          arg_levelFusedWallsRevisitRadius.value,
          "On a revisit (the first visit of a place within this distance [m], on the same floor), "
          "take the first visit's correction instead of integrating the current one along the "
          "path, which splits the two visits in height. It is taken up gradually from 5 times "
          "this distance away (0: off).")
        ->option_text(std::to_string(arg_levelFusedWallsRevisitRadius.value));

    arg_levelFusedWallsWarmup.value = mola::GravityLeveler::Parameters{}.up_reading_warmup;
    arg_levelFusedWallsWarmup.opt =
      cmd
        .add_option(
          "--output-fused-gravity-leveled-walls-warmup", arg_levelFusedWallsWarmup.value,
          "Ignore the wall readings of the first seconds [s]: for runs that start level, whose "
          "first places would only add their own error. A run that starts tilted keeps that "
          "tilt for as long.")
        ->option_text(std::to_string(arg_levelFusedWallsWarmup.value));

    arg_outPathSmoothed.opt =
      cmd
        .add_option(
          "--output-tum-path-smoothed", arg_outPathSmoothed.value,
          "Save the state estimator's SMOOTHED trajectory: each keyframe's pose as it left the "
          "optimization window, i.e. its final value, instead of the newest (least optimized) "
          "one. Needs an estimator implementing NavStateFilter::estimated_trajectory(); for the "
          "smoother, set keep_finalized_trajectory (MOLA_SMOOTHER_KEEP_TRAJECTORY=true).")
        ->option_text("output-smoothed.txt");

    arg_outTwist.opt =
      cmd
        .add_option("--output-twist", arg_outTwist.value, "Save the estimated twist as a TXT file")
        ->option_text("output-twist.txt");

    arg_outGeoRef.opt =
      cmd
        .add_option(
          "--output-georef", arg_outGeoRef.value,
          "Save the state estimator's final geo-reference (datum + T_enu_to_map), fixed or "
          "estimated from GNSS, as YAML in the mp2p_icp georeferencing format. Needs an "
          "estimator implementing NavStateFilter::get_geo_reference(). Use "
          "--output-estimator-frame enu to save the trajectories in that ENU frame.")
        ->option_text("output.georef.yaml");

    arg_outSimpleMap.opt = cmd
                             .add_option(
                               "--output-simplemap", arg_outSimpleMap.value,
                               "Enables building and saving the simplemap for the mapping "
                               "session. Note: incompatible with lazy-load simplemaps; for those, "
                               "use MOLA_GENERATE_SIMPLEMAP=true and MOLA_SIMPLEMAP_OUTPUT instead")
                             ->option_text("output-map.simplemap");

    arg_firstN.opt = cmd
                       .add_option(
                         "--only-first-n", arg_firstN.value,
                         "Run for the first N steps only {0=default, not used}")
                       ->check(CLI::NonNegativeNumber);

    arg_skipFirstN.opt = cmd
                           .add_option(
                             "--skip-first-n", arg_skipFirstN.value,
                             "Skip the first N dataset entries {0=default, not used}")
                           ->check(CLI::NonNegativeNumber);

    // The four options below take an environment-variable fallback, spelled
    // exactly as the mola-cli-launchs/*.yaml files already spell it. A single
    // dataset profile (scripts/lib/profiles/*.sh) can then drive this offline
    // CLI and the online launch files from one set of exported variables,
    // instead of each caller keeping its own flags-vs-env translation table.
    // An explicit command-line flag still wins over the environment.
    arg_lidarLabel.value = "lidar1";
    arg_lidarLabel.opt =
      cmd
        .add_option(
          "--lidar-sensor-label", arg_lidarLabel.value,
          "If provided, this supersedes the values in the 'lidar_sensor_labels' "
          "entry of the odometry pipeline, defining the sensorLabel/topic name "
          "to read LIDAR data from. It can be a regular expression {std::regex}, "
          "or a comma-separated list of them for a rig with several lidars, in "
          "which case multiple_lidars.lidar_count follows the number given")
        ->envname("MOLA_LIDAR_TOPIC");

    arg_imuLabel.value = "imu";
    arg_imuLabel.opt = cmd
                         .add_option(
                           "--imu-sensor-label", arg_imuLabel.value,
                           "If provided, this supersedes the values in the 'imu_sensor_label' "
                           "entry of the odometry pipeline, defining the sensorLabel/topic name to "
                           "read IMU data from. It can be a regular expression {std::regex}")
                         ->envname("MOLA_IMU_TOPIC")
                         ->capture_default_str();

    arg_baseLinkName.value = "base_link";
    arg_baseLinkName.opt =
      cmd
        .add_option(
          "--base-link-frame-id", arg_baseLinkName.value,
          "Only for rosbag input sources. This defines the /tf frame_id used as "
          "reference frame for the vehicle or robot. It is used to get sensors poses with "
          "respect to the vehicle from /tf data.")
        ->envname("MOLA_TF_BASE_LINK")
        ->capture_default_str();

    arg_tfTopic.value = "/tf";
    arg_tfTopic.opt =
      cmd
        .add_option(
          "--tf-topic", arg_tfTopic.value,
          "Only for rosbag2 input: /tf topic name in the bag. Override for namespaced bags "
          "(e.g. '/robot1/tf').")
        ->envname("MOLA_TF_TOPIC")
        ->capture_default_str();

    arg_tfStaticTopic.value = "/tf_static";
    arg_tfStaticTopic.opt =
      cmd
        .add_option(
          "--tf-static-topic", arg_tfStaticTopic.value,
          "Only for rosbag2 input: /tf_static topic name in the bag. Override for namespaced "
          "bags (e.g. '/robot1/tf_static').")
        ->envname("MOLA_TF_STATIC_TOPIC")
        ->capture_default_str();

    arg_progressBarPeriod.value = -1.0;
    arg_progressBarPeriod.opt =
      cmd
        .add_option(
          "--progress-bar-period", arg_progressBarPeriod.value,
          "Minimum percentage step, in [0,100], between progress bar printouts. Use 0 to "
          "disable the progress bar entirely. Handy to cut down log verbosity in batch/CI runs "
          "(e.g. Jenkins). {Default: print on (almost) every processed entry}")
        ->check(CLI::Range(0.0, 100.0));

#if defined(HAVE_MOLA_INPUT_RAWLOG)
    argRawlog.opt = cmd
                      .add_option(
                        "--input-rawlog", argRawlog.value,
                        "INPUT DATASET: rawlog. Input dataset in rawlog format {*.rawlog}")
                      ->option_text("dataset.rawlog");
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG2)
    argRosbag2.opt = cmd
                       .add_option(
                         "--input-rosbag2", argRosbag2.value,
                         "INPUT DATASET: rosbag2. Input dataset in rosbag2 format {*.mcap}")
                       ->option_text("dataset.mcap");
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG1)
    argRosbag1.opt = cmd
                       .add_option(
                         "--input-rosbag1", argRosbag1.value,
                         "INPUT DATASET: rosbag1. Input dataset in ROS 1 bag format {*.bag}")
                       ->option_text("dataset.bag");
#endif

#if defined(HAVE_MOLA_INPUT_KITTI)
    argKittiSeq.opt = cmd
                        .add_option(
                          "--input-kitti-seq", argKittiSeq.value,
                          "INPUT DATASET: Use KITTI dataset sequence number 00|01|...")
                        ->option_text("00");

    argKittiAngleDeg.opt = cmd
                             .add_option(
                               "--kitti-correction-angle-deg", argKittiAngleDeg.value,
                               "Correction vertical angle offset {see Deschaud,2018}")
                             ->option_text("0.205 [degrees]");
#endif

#if defined(HAVE_MOLA_INPUT_KITTI360)
    argKitti360Seq.opt =
      cmd
        .add_option(
          "--input-kitti360-seq", argKitti360Seq.value,
          "INPUT DATASET: Use KITTI360 dataset sequence number 00|01|...|test_00|...")
        ->option_text("00");
#endif

#if defined(HAVE_MOLA_INPUT_MULRAN)
    argMulranSeq.opt = cmd
                         .add_option(
                           "--input-mulran-seq", argMulranSeq.value,
                           "INPUT DATASET: Use Mulran dataset sequence KAIST01|KAIST02|...")
                         ->option_text("KAIST01");
#endif

#if defined(HAVE_MOLA_INPUT_PARIS_LUCO)
    argParisLucoSeq.opt = cmd.add_flag(
      "--input-paris-luco", argParisLucoSeq.value,
      "INPUT DATASET: Use Paris Luco dataset (unique sequence=00)");
#endif
  }
};  // end struct "Cli"

#if defined(HAVE_MOLA_INPUT_RAWLOG)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_rawlog(
  const std::string & rawlogFile, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::RawlogDataset>();
  o->setMinLoggingLevel(logLevel);

  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      rawlog_filename: '%s'
      read_all_first: true
)"""",
    rawlogFile.c_str())));

  o->initialize(cfg);

  return o;
}
#endif

#if defined(HAVE_MOLA_INPUT_MULRAN)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_mulran(
  const std::string & mulranSequence, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::MulranDataset>();
  o->setMinLoggingLevel(logLevel);

  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      base_dir: ${MULRAN_BASE_DIR}
      sequence: '%s'
      time_warp_scale: 1.0
      publish_lidar: true
      publish_ground_truth: true
)"""",
    mulranSequence.c_str())));

  o->initialize(cfg);

  return o;
}
#endif

/** Builds the `sensors:` entries for the lidar(s) named by
 *  --lidar-sensor-label, which accepts a comma-separated list so a rig with
 *  several lidars can be replayed as one group. The grouping itself is the
 *  odometry's (see Parameters::MultipleLidarOptions); this only makes the
 *  offline CLI able to expose more than one lidar topic, which the launch
 *  files could already do.
 */
std::vector<std::string> lidar_sensor_labels(const std::string & labels)
{
  std::vector<std::string> parts;
  mrpt::system::tokenize(labels, ",", parts);
  std::vector<std::string> out;
  for (const auto & p : parts) {
    const std::string one = mrpt::system::trim(p);
    // A blank entry would reach the pipeline as an empty topic and the run
    // would start with no lidar input at all, instead of reporting bad input.
    if (one.empty()) {
      THROW_EXCEPTION_FMT("--lidar-sensor-label has a blank entry in '%s'", labels.c_str());
    }
    out.push_back(one);
  }
  if (out.empty()) {
    THROW_EXCEPTION("--lidar-sensor-label is empty");
  }
  return out;
}

// withTimeOffset: only the ROS 1 bag reader supports a per-sensor time_offset.
std::string lidar_sensor_entries(const std::string & labels, bool withTimeOffset = false)
{
  std::string s;
  for (const auto & p : lidar_sensor_labels(labels)) {
    s += "\n        - topic: '" + p + "'";
    s += "\n          type: CObservationPointCloud";
    s += "\n          # If present, this overrides whatever /tf says about the sensor pose.";
    s += "\n          # Note it applies to every lidar listed, so it is only meaningful";
    s += "\n          # for a single-lidar run; with several, rely on /tf.";
    s +=
      "\n          fixed_sensor_pose: \"${LIDAR_POSE_X|0} ${LIDAR_POSE_Y|0} "
      "${LIDAR_POSE_Z|0} ${LIDAR_POSE_YAW|0} ${LIDAR_POSE_PITCH|0} "
      "${LIDAR_POSE_ROLL|0}\"  # 'x y z yaw_deg pitch_deg roll_deg'";
    s += "\n          use_fixed_sensor_pose: ${MOLA_USE_FIXED_LIDAR_POSE|false}";
    if (withTimeOffset) {
      s += "\n          time_offset: ${MOLA_LIDAR_TIME_OFFSET|0.0}";
    }
  }
  return s;
}

#if defined(HAVE_MOLA_INPUT_ROSBAG2)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_rosbag2(
  Cli & cli, const std::string & rosbag2file, const mrpt::system::VerbosityLevel logLevel)
{
  ASSERTMSG_(
    cli.arg_lidarLabel.isSet(),
    "Using a rosbag2 as input requires telling what is the lidar topic "
    "with --lidar-sensor-label <TOPIC_NAME>");

  auto o = std::make_shared<mola::Rosbag2Dataset>();

  // A comma-separated value becomes a YAML sequence, so a recording split
  // across several bag directories (e.g. Oxford Spires keble-college-04, two
  // halves of one continuous recording sharing a base timestamp) is replayed as
  // the single sequence it is. Rosbag2Dataset accepts a scalar or a sequence.
  std::string bagsYaml;
  {
    std::vector<std::string> parts;
    mrpt::system::tokenize(rosbag2file, ",", parts);
    ASSERT_(!parts.empty());
    if (parts.size() == 1) {
      bagsYaml = "'" + mrpt::system::trim(parts[0]) + "'";
    } else {
      for (const auto & bp : parts) {
        bagsYaml += "\n        - '" + mrpt::system::trim(bp) + "'";
      }
    }
  }
  o->setMinLoggingLevel(logLevel);

  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      rosbag_filename: %s
      base_link_frame_id: '%s'
      tf_topic: '%s'
      tf_static_topic: '%s'
      sensors:%s
        - topic: ${MOLA_GNSS_TOPIC|'/gps'}
          sensorLabel: 'gps'
          #type: CObservationGPS  # This will be determined automatically by Rosbag2Dataset
          is_optional: true
          fixed_sensor_pose: "${GNSS_POSE_X|0} ${GNSS_POSE_Y|0} ${GNSS_POSE_Z|0} ${GNSS_POSE_YAW|0} ${GNSS_POSE_PITCH|0} ${GNSS_POSE_ROLL|0}"  # 'x y z yaw_deg pitch_deg roll_deg'
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_GNSS_POSE|false}
        - topic: '%s'
          type: CObservationIMU
          # If present, this will override whatever /tf tells about the sensor pose:
          fixed_sensor_pose: "${IMU_POSE_X|0} ${IMU_POSE_Y|0} ${IMU_POSE_Z|0} ${IMU_POSE_YAW|0} ${IMU_POSE_PITCH|0} ${IMU_POSE_ROLL|0}" # 'x y z yaw_deg pitch_deg roll_deg''
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_IMU_POSE|false}
        # Optional second IMU, only stored into simplemap keyframes (absolute
        # attitude for geo-referencing), see attitude_imu_sensor_label in the
        # pipeline. Disabled unless MOLA_ATTITUDE_IMU_TOPIC is set.
        - topic: ${MOLA_ATTITUDE_IMU_TOPIC|''}
          sensorLabel: ${MOLA_ATTITUDE_IMU_NAME|imu_attitude}
          type: CObservationIMU
          is_optional: true
        # Wheel odometry, disabled unless MOLA_ODOMETRY_TOPIC is set: same
        # name and empty-by-default convention as dataset_from_rosbag1()
        # below and as lidar_odometry_from_rosbag2.yaml, rather than opting
        # every bag carrying a topic named "/odom" into wheel-odom fusion.
        # No fixed_sensor_pose: mrpt::obs::CObservationOdometry cannot carry
        # one, so the wheel-odometry twist must already be expressed in
        # base_link (nav_msgs/Odometry's child_frame_id) -- see the longer
        # note in dataset_from_rosbag1().
        - topic: ${MOLA_ODOMETRY_TOPIC|''}
          sensorLabel: ${MOLA_ODOM_SENSOR_LABEL|odom_wheels}
          # Planar type: (x, y, yaw) plus a 2D twist. For a 3D odometry
          # source set MOLA_ODOMETRY_OBS_CLASS=CObservationRobotPose to keep
          # z, roll, pitch and the source's 6x6 covariance.
          type: ${MOLA_ODOMETRY_OBS_CLASS|CObservationOdometry}
          is_optional: true
        # Camera images, for a second front-end added with --module. Same
        # empty-by-default convention as the wheel-odometry entry above: no
        # image is decoded unless the topics are named explicitly.
        - topic: ${MOLA_CAMERA_TOPIC_0|''}
          sensorLabel: ${MOLA_CAMERA_LABEL_0|image_0}
          type: CObservationImage
          is_optional: true
        - topic: ${MOLA_CAMERA_TOPIC_1|''}
          sensorLabel: ${MOLA_CAMERA_LABEL_1|image_1}
          type: CObservationImage
          is_optional: true
        - topic: ${MOLA_CAMERA_TOPIC_2|''}
          sensorLabel: ${MOLA_CAMERA_LABEL_2|image_2}
          type: CObservationImage
          is_optional: true
)"""",
    bagsYaml.c_str(), cli.arg_baseLinkName.getValue().c_str(), cli.arg_tfTopic.getValue().c_str(),
    cli.arg_tfStaticTopic.getValue().c_str(),
    lidar_sensor_entries(cli.arg_lidarLabel.getValue()).c_str(),
    cli.arg_imuLabel.getValue().c_str())));

  o->initialize(cfg);

  return o;
}
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG1)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_rosbag1(
  Cli & cli, const std::string & rosbag1file, const mrpt::system::VerbosityLevel logLevel)
{
  ASSERTMSG_(
    cli.arg_lidarLabel.isSet(),
    "Using a rosbag1 as input requires telling what is the lidar topic "
    "with --lidar-sensor-label <TOPIC_NAME>");

  auto o = std::make_shared<mola::Rosbag1Dataset>();

  // A comma-separated value becomes a YAML sequence, so a recording split
  // across several bag files is replayed as the single sequence it is.
  // Rosbag1Dataset accepts a scalar or a sequence.
  std::string bagsYaml;
  {
    std::vector<std::string> parts;
    mrpt::system::tokenize(rosbag1file, ",", parts);
    ASSERT_(!parts.empty());
    if (parts.size() == 1) {
      bagsYaml = "'" + mrpt::system::trim(parts[0]) + "'";
    } else {
      for (const auto & bp : parts) {
        bagsYaml += "\n        - '" + mrpt::system::trim(bp) + "'";
      }
    }
  }
  o->setMinLoggingLevel(logLevel);

  // Note: /tf and /tf_static topic names are fixed in Rosbag1Dataset.
  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      rosbag_filename: %s
      base_link_frame_id: '%s'
      sensors:%s
        - topic: ${MOLA_GNSS_TOPIC|'/gps'}
          sensorLabel: 'gps'
          is_optional: true
          fixed_sensor_pose: "${GNSS_POSE_X|0} ${GNSS_POSE_Y|0} ${GNSS_POSE_Z|0} ${GNSS_POSE_YAW|0} ${GNSS_POSE_PITCH|0} ${GNSS_POSE_ROLL|0}"  # 'x y z yaw_deg pitch_deg roll_deg'
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_GNSS_POSE|false}
        - topic: '%s'
          type: CObservationIMU
          # If present, this will override whatever /tf tells about the sensor pose:
          fixed_sensor_pose: "${IMU_POSE_X|0} ${IMU_POSE_Y|0} ${IMU_POSE_Z|0} ${IMU_POSE_YAW|0} ${IMU_POSE_PITCH|0} ${IMU_POSE_ROLL|0}" # 'x y z yaw_deg pitch_deg roll_deg''
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_IMU_POSE|false}
        # Wheel odometry (disabled by default -- an empty topic name means
        # no handler is installed, matching lidar_odometry_from_rosbag1.yaml/
        # rosbag2.yaml's MOLA_ODOMETRY_TOPIC convention exactly, name and
        # empty-by-default alike, rather than opting every dataset whose bag
        # happens to carry a topic literally named "/odom" -- a very common
        # name across unrelated robots/conventions -- into wheel-odom fusion
        # silently). Set MOLA_ODOMETRY_TOPIC explicitly to enable, e.g. for a
        # separate odom_*.bag comma-joined into rosbag_filename above
        # (Rosbag1Dataset merges all listed bags into one topic space).
        # is_optional is set for readability/consistency with the gps entry
        # above, but Rosbag1Dataset doesn't actually implement that key (grep
        # confirms it) -- harmless here regardless, since an empty or absent
        # topic name is simply never seen in the bag, so no handler ever
        # fires; nothing about "optional" behavior is being relied on.
        #
        # No fixed_sensor_pose here, and this is NOT interchangeable with the
        # lidar/imu/gps entries above: mrpt::obs::CObservationOdometry cannot
        # carry a sensor pose at all (getSensorPose()/setSensorPose() are
        # both no-ops in that class), and Rosbag1Dataset::toOdometry() makes
        # no attempt to apply one from config either way. If the wheel-
        # odometry frame has ANY nontrivial rotation relative to base_link,
        # fusing it here injects motion in the wrong frame -- verified this
        # is a real, non-hypothetical trap: lidar_odometry_from_citrusfarm.yaml's
        # odom_wheels entry carries a ~180deg-yaw fixed_sensor_pose (a real
        # calibration value, matching its lidar entry's rotation) that gets
        # silently discarded exactly this way, which is why that dataset's
        # wheel odometry is deliberately NOT enabled anywhere it's actually
        # invoked (plans-mola-server's run-single-test.sh) as of 2026-08-11.
        # Fine for a dataset whose wheel-odometry frame is already
        # (approximately) base_link-aligned, e.g. BotanicGarden's Xsens IMU.
        - topic: ${MOLA_ODOMETRY_TOPIC|''}
          sensorLabel: ${MOLA_ODOM_SENSOR_LABEL|odom_wheels}
          # CObservationOdometry is planar: it can only carry (x, y, yaw)
          # plus a 2D twist. For a 3D odometry source (legged robot, VIO,
          # aerial platform) set MOLA_ODOMETRY_OBS_CLASS=CObservationRobotPose
          # to keep z, roll, pitch and the source's 6x6 covariance. That type
          # DOES honor a sensor pose, so the frame caveat above applies only
          # to the planar default.
          type: ${MOLA_ODOMETRY_OBS_CLASS|CObservationOdometry}
          is_optional: true
        # Camera images, for a second front-end added with --module. Same
        # empty-by-default convention as the wheel-odometry entry above: no
        # image is decoded unless the topics are named explicitly.
        - topic: ${MOLA_CAMERA_TOPIC_0|''}
          sensorLabel: ${MOLA_CAMERA_LABEL_0|image_0}
          type: CObservationImage
          is_optional: true
        - topic: ${MOLA_CAMERA_TOPIC_1|''}
          sensorLabel: ${MOLA_CAMERA_LABEL_1|image_1}
          type: CObservationImage
          is_optional: true
        - topic: ${MOLA_CAMERA_TOPIC_2|''}
          sensorLabel: ${MOLA_CAMERA_LABEL_2|image_2}
          type: CObservationImage
          is_optional: true
)"""",
    bagsYaml.c_str(), cli.arg_baseLinkName.getValue().c_str(),
    lidar_sensor_entries(cli.arg_lidarLabel.getValue(), true).c_str(),
    cli.arg_imuLabel.getValue().c_str())));

  o->initialize(cfg);

  return o;
}
#endif

#if defined(HAVE_MOLA_INPUT_KITTI)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_kitti(
  Cli & cli, const std::string & kittiSeqNumber, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::KittiOdometryDataset>();
  o->setMinLoggingLevel(logLevel);

  // Decoding the stereo pair costs time the LiDAR odometry has no use for, so
  // it stays off unless an additional module was asked for: those are typically
  // the ones that consume the sensors this app otherwise ignores.
  const char * publishImages = cli.arg_moduleClasses.isSet() ? "true" : "false";

  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      base_dir: ${KITTI_BASE_DIR}
      sequence: '%s'
      time_warp_scale: 1.0
      clouds_as_organized_points: false
      publish_lidar: true
      publish_image_0: %s
      publish_image_1: %s
      publish_ground_truth: true
)"""",
    kittiSeqNumber.c_str(), publishImages, publishImages)));

  o->initialize(cfg);

  if (cli.argKittiAngleDeg.isSet()) {
    o->VERTICAL_ANGLE_OFFSET = mrpt::DEG2RAD(cli.argKittiAngleDeg.getValue());
  }

  return o;
}
#endif

#if defined(HAVE_MOLA_INPUT_KITTI360)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_kitti360(
  const std::string & kittiSeqNumber, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::Kitti360Dataset>();
  o->setMinLoggingLevel(logLevel);

  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      base_dir: ${KITTI360_DATASET}
      sequence: '%s'
      time_warp_scale: 1.0
      publish_lidar: true
      publish_image_0: false
      publish_image_1: false
      publish_image_2: false
      publish_image_3: false
      publish_ground_truth: true
)"""",
    kittiSeqNumber.c_str())));

  o->initialize(cfg);

  return o;
}
#endif

#if defined(HAVE_MOLA_INPUT_PARIS_LUCO)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_paris_luco(
  const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::ParisLucoDataset>();
  o->setMinLoggingLevel(logLevel);

  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(
    R""""(
    params:
      base_dir: ${PARIS_LUCO_BASE_DIR}
      sequence: '00'  # There is only one sequence in this dataset
      time_warp_scale: 1.0
)""""));

  o->initialize(cfg);

  return o;
}
#endif

void mola_signal_handler(int s);
void mola_install_signal_handler();

void mola_signal_handler(int s)
{
  std::cerr << "Caught signal " << s << ". Shutting down..."
            << "\n";
  exit(0);  // NOLINT
}

void mola_install_signal_handler()
{
  struct sigaction sigIntHandler
  {
  };

  sigIntHandler.sa_handler = &mola_signal_handler;
  sigemptyset(&sigIntHandler.sa_mask);
  sigIntHandler.sa_flags = 0;

  sigaction(SIGINT, &sigIntHandler, nullptr);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
int main_odometry(Cli & cli)
{
  // Wall readings for the leveled output, fed from the odometry worker.
  // Declared before the odometry, so they outlive it: its destructor may
  // still process queued scans, which reach them through the callback.
  std::optional<mola::WallUpReader> wallReader;
  std::mutex wallReaderMtx;
  bool warnedNotDeskewed = false;

  // Declare main LO module:
  // ------------------------------------------
  auto liodom = mola::LidarOdometry::Create();

  // Declare state estimator module:
  // ------------------------------------------
  mola::NavStateFilter::Ptr stateEstimator;
  if (cli.arg_stateEstimatorClass.isSet()) {
    const auto sClass = cli.arg_stateEstimatorClass.getValue();
    auto o = mrpt::rtti::classFactory(sClass);
    ASSERTMSG_(
      o, mrpt::format(
           "Apparently unknown class name: '%s' (missing plugin .so file?)", sClass.c_str()));
    stateEstimator = std::dynamic_pointer_cast<mola::NavStateFilter>(o);
    ASSERTMSG_(
      stateEstimator,
      mrpt::format(
        "Class '%s' does not implemented the expected interface mola::NavStateFilter",
        sClass.c_str()));
  }

#if defined(HAVE_MOLA_SE_SIMPLE)
  // Default?
  if (!stateEstimator) {
    stateEstimator = mola::state_estimation_simple::StateEstimationSimple::Create();
  }
#endif

  ASSERTMSG_(
    stateEstimator,
    "Either provide an explicit --state-estimator flag or build against "
    "mola::state_estimation_simple");

  // Cast to the interface that accepts raw sensor data:
  // mola::NavStateFilter declares no Ptr of its own, so NavStateFilter::Ptr
  // resolves to the inherited ExecutableBase::Ptr and the static type above is
  // the base. Recover the interface explicitly to query the fused estimate.
  auto stateEstimatorAsNavState = std::dynamic_pointer_cast<mola::NavStateFilter>(stateEstimator);

  auto stateEstimatorAsRawConsumer =
    std::dynamic_pointer_cast<mola::RawDataConsumer>(stateEstimator);
  if (!stateEstimatorAsRawConsumer) {
    std::cerr << "[Warning] The state estimator '" << stateEstimator->GetRuntimeClass()->className
              << "' does not implement the mola::RawDataConsumer interface, so it will not receive "
                 "raw sensor data.\n";
  }

  // This is an OFFLINE batch tool: it consumes the dataset as fast as the
  // pipeline allows, and reproducibility is the whole point of running it.
  // The smoother's shipped YAML defaults `async_backend` to true, which is the
  // right setting for a real-time deployment (queries are served from a
  // lock-free predictor re-anchored on the backend's last completed solve) and
  // the wrong one here twice over: that serving path is non-deterministic, and
  // with no clock pacing the front end outruns the backend by construction, so
  // how stale the anchor is becomes a function of host load rather than of the
  // data.
  //
  // Default it off for this binary, without overwriting an explicit setting
  // (third argument 0), so anyone who really wants the real-time path can still
  // ask for it. Datasets whose YAML does not read this variable are unaffected.
  setenv("MOLA_ASYNC_BACKEND", "false", 0 /* do not overwrite */);

  // Same reasoning for the LiDAR input queue: its "keep only the freshest scan"
  // default trades data for latency, which is the wrong trade offline, where
  // every scan must be processed and two runs over the same data must agree.
  setenv("MOLA_DROP_STALE_SCANS", "false", 0 /* do not overwrite */);

  // The ray correction reads the bend of the path in the attitude of the
  // smoother, which must then be free to follow gravity:
  if (mrpt::get_env<std::string>("MOLA_RAY_CORRECTION_GRAVITY", "false") == "true") {
    setenv("MOLA_REL_POSE_INCR_SIGMA_TILT", "1e-4", 0 /* do not overwrite */);
  }

  // mola::IncrementalPointCloud rebalances its k-d tree on a background thread
  // that nearest-neighbor queries never wait for, so the tree a query sees, and
  // how ties between equidistant neighbors resolve, depend on the scheduler.
  // Fine for real time, but it makes two offline runs disagree. No effect on
  // pipelines using other local map classes.
  setenv("MOLA_INCREMENTAL_MAP_ASYNC_REBUILD", "false", 0 /* do not overwrite */);

  // Publishing the local map deep-copies it and deliberately does not check
  // whether anyone is subscribed, so that a late subscriber still gets a map.
  // Offline that subscriber never arrives, and the copy lands on the critical
  // path: measured at 7% of the run on a large scene. Off by default here,
  // overridable for the case of a --module that does consume the map.
  setenv("MOLA_PUBLISH_LOCAL_MAP", "false", 0 /* do not overwrite */);

  // Naming an attitude-only IMU topic is enough to enable it: give the
  // odometry the same label the rosbag2 input assigns to it.
  if (!mrpt::get_env<std::string>("MOLA_ATTITUDE_IMU_TOPIC", "").empty()) {
    setenv("MOLA_ATTITUDE_IMU_NAME", "imu_attitude", 0 /* do not overwrite */);
  }

  // Declare any additional modules (e.g. a second front-end):
  // ------------------------------------------
  const auto & extraModuleClasses = cli.arg_moduleClasses.getValue();
  const auto & extraModuleParams = cli.arg_moduleParams.getValue();
  ASSERTMSG_(
    extraModuleClasses.size() == extraModuleParams.size(),
    mrpt::format(
      "Got %zu --module option(s) but %zu --module-param-file option(s): each module needs "
      "exactly one parameters file, given in the same order.",
      extraModuleClasses.size(), extraModuleParams.size()));

  std::vector<mola::ExecutableBase::Ptr> extraModules;
  std::vector<mola::RawDataConsumer *> extraModulesAsRawConsumers;
  for (const auto & sClass : extraModuleClasses) {
    auto o = mrpt::rtti::classFactory(sClass);
    ASSERTMSG_(
      o, mrpt::format(
           "Apparently unknown class name: '%s' (missing plugin .so file?)", sClass.c_str()));
    auto mod = std::dynamic_pointer_cast<mola::ExecutableBase>(o);
    ASSERTMSG_(
      mod, mrpt::format(
             "Class '%s' does not implement the expected interface mola::ExecutableBase",
             sClass.c_str()));

    auto * asRawConsumer = dynamic_cast<mola::RawDataConsumer *>(mod.get());
    if (asRawConsumer == nullptr) {
      std::cerr << "[Warning] Module '" << sClass
                << "' does not implement the mola::RawDataConsumer interface, so it will not "
                   "receive raw sensor data.\n";
    } else {
      extraModulesAsRawConsumers.push_back(asRawConsumer);
    }
    extraModules.push_back(mod);
  }

  // Make all modules discoverable to each other. This must happen BEFORE
  // initialize() below, since that is where a module resolves the services it
  // depends on (a front-end looking up the state estimator, for instance).
  // -------------------------------------------------
  std::vector<mola::ExecutableBase::Ptr> allModules = {liodom, stateEstimator};
  allModules.insert(allModules.end(), extraModules.begin(), extraModules.end());
  const mola::MinimalModuleContainer moduleContainer = {allModules};

  // Make mandatory to specify state estimation config file, so defaults and initialize() are not skipped
  {
    const auto seParamsFile = cli.arg_stateEstimatorParams.getValue();
    auto seParams = mrpt::containers::yaml::FromFile(seParamsFile);
    stateEstimator->initialize(mola::parse_yaml(seParams));
  }

  // Bridge each module's localization updates into the odometry's own input, as
  // an observation. Uses only the generic mola_kernel interfaces, so no build
  // dependency on whatever package provides the module.
  if (cli.arg_moduleAttitudeLabel.isSet()) {
    const auto label = cli.arg_moduleAttitudeLabel.getValue();
    size_t nSources = 0;
    for (auto & m : extraModules) {
      auto * asLocSource = dynamic_cast<mola::LocalizationSourceBase *>(m.get());
      if (asLocSource == nullptr) {
        continue;
      }
      nSources++;
      asLocSource->subscribeToLocalizationUpdates(
        [&liodom, label](const mola::LocalizationSourceBase::LocalizationUpdate & lu) {
          auto o = mrpt::obs::CObservationRobotPose::Create();
          o->timestamp = lu.timestamp;
          o->sensorLabel = label;
          o->pose.mean = mrpt::poses::CPose3D(lu.pose);
          if (lu.cov.has_value()) {
            o->pose.cov = *lu.cov;
          } else {
            o->pose.cov.setDiagonal(1e-4);
          }
          liodom->onNewObservation(o);
        });
    }
    ASSERTMSG_(
      nSources > 0,
      "--module-pose-as-observation was given but no --module implements "
      "mola::LocalizationSourceBase");
  }
  for (size_t i = 0; i < extraModules.size(); i++) {
    extraModules[i]->setModuleInstanceName(extraModuleClasses[i]);
    auto modParams = mrpt::containers::yaml::FromFile(extraModuleParams[i]);
    extraModules[i]->initialize(mola::parse_yaml(modParams));
  }

  // Logging level:
  mrpt::system::VerbosityLevel logLevel = liodom->getMinLoggingLevel();
  if (cli.arg_verbosity_level.isSet()) {
    using vl = mrpt::typemeta::TEnumType<mrpt::system::VerbosityLevel>;
    logLevel = vl::name2value(cli.arg_verbosity_level.getValue());
    liodom->setVerbosityLevel(logLevel);
    stateEstimator->setVerbosityLevel(logLevel);
    for (auto & m : extraModules) {
      m->setVerbosityLevel(logLevel);
    }
  }

  // Add a logger hook to detect visible messages to the terminal
  // and avoid overwriting them with the CLI progress bar:
  // The state estimator's own fused trajectory, sampled once per processed
  // scan. Kept separate from the LiDAR odometry's registered poses, which are
  // what --output-tum-path writes: a second front-end reaches those only
  // through the motion prior, so its contribution is largely invisible there.
  std::optional<mrpt::poses::CPose3DInterpolator> outFusedPath;
  std::optional<mrpt::Clock::time_point> lastFusedSampleStamp;
  std::optional<mola::GravityLeveler> fusedLeveler;
  // The fused path before leveling, to move the simplemap keyframes with it:
  std::optional<mrpt::poses::CPose3DInterpolator> fusedPathBeforeLeveling;
  bool levelFusedImu = true;

  bool liodom_emitted_log = false;
  std::mutex liodom_emitted_log_mtx;
  const auto mark_emitted_log = [&]() {
    auto lck = mrpt::lockHelper(liodom_emitted_log_mtx);
    liodom_emitted_log = true;
  };
  const auto has_emitted_log = [&]() -> bool {
    auto lck = mrpt::lockHelper(liodom_emitted_log_mtx);
    return liodom_emitted_log;
  };
  const auto unmark_emitted_log = [&]() {
    auto lck = mrpt::lockHelper(liodom_emitted_log_mtx);
    liodom_emitted_log = false;
  };
  liodom->mrpt::system::COutputLogger::logRegisterCallback(
    [&](
      [[maybe_unused]] std::string_view msg, const mrpt::system::VerbosityLevel level,
      [[maybe_unused]] std::string_view loggerName,
      [[maybe_unused]] const mrpt::Clock::time_point timestamp) {
      if (level < liodom->getMinLoggingLevel()) {
        return;
      }
      mark_emitted_log();
    });

  // Initialize LiDAR Odometry:
  const auto file_yml = cli.argYAML.getValue();
  const auto cfg = mola::load_yaml_file(file_yml);

  // Enable time profiling: // can be enabled via YAML options
  // liodom->profiler_.enable();

  // liodom->initialize_common(cfg); // can be skipped for a non-MOLA system
  liodom->initialize(cfg);

  // Resolved after initialize(), which loads publish_reference_frame:
  const std::string estimatorOutFrame = cli.arg_outEstimatorFrame.isSet()
                                          ? cli.arg_outEstimatorFrame.getValue()
                                          : liodom->params_.publish_reference_frame;

  if (cli.arg_outPathFused.isSet()) {
    ASSERTMSG_(
      stateEstimatorAsNavState,
      "--output-tum-path-fused needs a state estimator implementing mola::NavStateFilter");
    outFusedPath.emplace();
  }
  const bool levelWalls = cli.arg_levelFusedWalls.isSet() || cli.arg_levelFusedWallsOnly.isSet();
  const bool wallsOnly = cli.arg_levelFusedWallsOnly.isSet();
  if (cli.arg_levelFused.isSet() || levelWalls) {
    ASSERTMSG_(
      cli.arg_outPathFused.isSet(),
      levelWalls ? "--output-fused-gravity-leveled-walls(-only) needs --output-tum-path-fused"
                 : "--output-fused-gravity-leveled needs --output-tum-path-fused");
    mola::GravityLeveler::Parameters lp;
    lp.deadband = cli.arg_levelFusedDeadband.getValue();
    lp.tilt_random_walk = cli.arg_levelFusedRandomWalk.getValue();
    lp.up_reading_deadband = cli.arg_levelFusedWallsDeadband.getValue();
    lp.up_reading_random_walk = cli.arg_levelFusedWallsRandomWalk.getValue();
    lp.max_up_tilt = cli.arg_levelFusedWallsMaxTilt.getValue();
    lp.up_reading_place_radius = cli.arg_levelFusedWallsPlaceRadius.getValue();
    if (levelWalls) {
      // Wall readings level by place: so do the positions, or the two visits
      // of a place are split by what the correction did in between.
      lp.revisit_radius = cli.arg_levelFusedWallsRevisitRadius.getValue();
      lp.revisit_fade = 5.0 * lp.revisit_radius;
    }
    lp.up_reading_warmup = cli.arg_levelFusedWallsWarmup.getValue();
    if (wallsOnly && !cli.arg_levelFusedDeadband.isSet()) {
      // No accelerometer: the walls' deadband holds after they leave view
      // too, so the correction does not fade to nothing.
      lp.deadband = lp.up_reading_deadband;
    }
    if (wallsOnly && cli.arg_levelFusedWallsMaxTilt.isSet()) {
      // No accelerometer to agree with: an explicit limit is taken as is.
      lp.max_up_tilt_needs_accelerometer = false;
    }
    fusedLeveler.emplace(lp);
    fusedPathBeforeLeveling.emplace();
    levelFusedImu = !wallsOnly;
  }
  if (cli.arg_levelSimpleMap.isSet()) {
    ASSERTMSG_(
      fusedLeveler,
      "--output-simplemap-gravity-leveled needs --output-fused-gravity-leveled(-walls)(-only)");
    ASSERTMSG_(
      cli.arg_outSimpleMap.isSet(), "--output-simplemap-gravity-leveled needs --output-simplemap");
  }
  if (levelWalls || cli.arg_levelSimpleMap.isSet()) {
    // Wall readings are taken, and keyframes live, in the odometry's frame:
    // the fused path and its correction must be in that frame too.
    ASSERTMSG_(
      estimatorOutFrame == liodom->params_.publish_reference_frame,
      "--output-fused-gravity-leveled-walls and --output-simplemap-gravity-leveled need the "
      "fused path in the odometry frame (--output-estimator-frame unset or equal to "
      "publish_reference_frame)");
  }
  if (levelWalls) {
    ASSERTMSG_(
      cli.arg_levelFusedWallsPeriod.getValue() > 0,
      "--output-fused-gravity-leveled-walls-period must be > 0 s");
    // Raw rotating scans bend their walls with the motion: the readings need
    // the scans de-skewed, and with a pipeline that never does it no reading
    // could ever be taken.
    ASSERTMSG_(
      liodom->localMapScansAreDeskewed(),
      "--output-fused-gravity-leveled-walls needs a pipeline that de-skews its scans before "
      "registration (a deskew stage with motion compensation; with optimize_twist, an IMU one)");
    mola::WallUpReader::Parameters wp;
    wp.window = cli.arg_levelFusedWallsWindow.getValue();
    wp.period = cli.arg_levelFusedWallsPeriod.getValue();
    wp.flats_weight = cli.arg_levelFusedWallsFlatsWeight.getValue();
    wp.max_walls_floors_angle = cli.arg_levelFusedWallsMaxWallsFloors.getValue();
    if (wp.max_walls_floors_angle > 0 && !mola::WallUpReader::checks_walls_against_floors()) {
      std::cerr << "Warning: this build's mp2p_icp cannot check walls against floors: "
                   "--output-fused-gravity-leveled-walls-max-walls-floors-deg is ignored, and "
                   "readings of sloped ground or leaning walls are taken.\n";
    }
    wallReader.emplace(wp);
    liodom->setLocalMapScanCallback(
      [&](
        const mrpt::Clock::time_point & t, const mrpt::poses::CPose3D & pose,
        const mrpt::maps::CPointsMap::ConstPtr & cloud, bool deskewed) {
        auto lck = mrpt::lockHelper(wallReaderMtx);
        if (!deskewed) {
          // A scan the pipeline did not de-skew after all (checked at
          // startup): no reading from it.
          if (!warnedNotDeskewed) {
            warnedNotDeskewed = true;
            std::cerr << "Warning: --output-fused-gravity-leveled-walls ignores scans that are "
                         "not de-skewed.\n";
          }
          return;
        }
        wallReader->add_cloud(mrpt::Clock::toDouble(t), pose, cloud);
      });
  }

  if (cli.arg_outGeoRef.isSet()) {
    ASSERTMSG_(
      stateEstimatorAsNavState,
      "--output-georef needs a state estimator implementing mola::NavStateFilter");
  }

  if (cli.arg_outSimpleMap.isSet()) {
    liodom->params_.simplemap.generate = true;
    // don't save within the LidarOdometry object, we will do it here in
    // this cli app:
    liodom->params_.simplemap.save_final_map_to_file.clear();

    // Lazy-load scan files are written next to save_final_map_to_file, which
    // was just cleared, so the module silently keeps every scan in RAM:
    if (liodom->params_.simplemap.generate_lazy_load_scan_files) {
      std::cerr
        << "[mola-lidar-odometry-cli] Warning: lazy-load simplemap generation "
           "(MOLA_SIMPLEMAP_GENERATE_LAZY_LOAD) is ignored with --output-simplemap: all "
           "scans (and keyframe images) are kept in RAM and saved inside the .simplemap. Use "
           "MOLA_GENERATE_SIMPLEMAP=true and MOLA_SIMPLEMAP_OUTPUT=<file> instead."
        << std::endl;  // NOLINT(performance-avoid-endl)
    }
  }

  if (cli.arg_lidarLabel.isSet()) {
    const auto labels = lidar_sensor_labels(cli.arg_lidarLabel.getValue());
    liodom->params_.lidar_sensor_labels.clear();
    for (const auto & l : labels) {
      liodom->params_.lidar_sensor_labels.emplace_back(l);
    }
    // Several labels only make sense if the odometry is also told to wait for
    // that many observations before treating them as one scan; leaving the
    // count at its default would instead process each lidar as its own scan.
    // An explicit count from the pipeline YAML still wins.
    if (labels.size() > 1 && liodom->params_.multiple_lidars.lidar_count == 1) {
      liodom->params_.multiple_lidars.lidar_count = static_cast<uint32_t>(labels.size());
      std::cout << "[mola-lidar-odometry-cli] " << labels.size()
                << " lidar labels given: setting multiple_lidars.lidar_count to match "
                   "(override with MOLA_LIDAR_COUNT)."
                << std::endl;
    }
  }

  if (cli.arg_imuLabel.isSet()) {
    liodom->params_.imu_sensor_label = std::regex(cli.arg_imuLabel.getValue());
  }

  // Select dataset input:
  std::shared_ptr<mola::OfflineDatasetSource> dataset;

#if defined(HAVE_MOLA_INPUT_RAWLOG)
  if (cli.argRawlog.isSet()) {
    dataset = dataset_from_rawlog(cli.argRawlog.getValue(), logLevel);
  } else
#endif
#if defined(HAVE_MOLA_INPUT_KITTI)
    if (cli.argKittiSeq.isSet()) {
    dataset = dataset_from_kitti(cli, cli.argKittiSeq.getValue(), logLevel);
  } else
#endif
#if defined(HAVE_MOLA_INPUT_KITTI360)
    if (cli.argKitti360Seq.isSet()) {
    dataset = dataset_from_kitti360(cli.argKitti360Seq.getValue(), logLevel);
  } else
#endif
#if defined(HAVE_MOLA_INPUT_MULRAN)
    if (cli.argMulranSeq.isSet()) {
    dataset = dataset_from_mulran(cli.argMulranSeq.getValue(), logLevel);
  } else
#endif
#if defined(HAVE_MOLA_INPUT_ROSBAG2)
    if (cli.argRosbag2.isSet()) {
    dataset = dataset_from_rosbag2(cli, cli.argRosbag2.getValue(), logLevel);
  } else
#endif
#if defined(HAVE_MOLA_INPUT_ROSBAG1)
    if (cli.argRosbag1.isSet()) {
    dataset = dataset_from_rosbag1(cli, cli.argRosbag1.getValue(), logLevel);
  } else
#endif
#if defined(HAVE_MOLA_INPUT_PARIS_LUCO)
    if (cli.argParisLucoSeq.isSet()) {
    dataset = dataset_from_paris_luco(logLevel);
  } else
#endif
  {
    THROW_EXCEPTION(
      "At least one of the dataset input CLI flags must be defined. "
      "Use --help.");
  }
  ASSERT_(dataset);

  // Optional output twist:
  std::optional<mrpt::poses::CPose3DInterpolator> outTwist;
  if (cli.arg_outTwist.isSet()) {
    outTwist.emplace();
  }
  /// Timestamp of the last observation fed, to stamp the twist of the state the
  /// end-of-input flush may still produce:
  std::optional<mrpt::Clock::time_point> lastObsTimestamp;

  // Save GT, if available:
  if (cli.arg_outPath.isSet() && dataset->hasGroundTruthTrajectory()) {
    using namespace std::string_literals;

    const auto gtPath = dataset->getGroundTruthTrajectory();

    const auto gtOutFile = mrpt::system::fileNameChangeExtension(cli.arg_outPath.getValue(), "") +
                           "_gt."s + mrpt::system::extractFileExtension(cli.arg_outPath.getValue());

    std::cout << "Ground truth available. Saving it to: " << gtOutFile << "\n";

    // Written before the run: an unwritable output directory fails here, not
    // after the whole dataset has been processed.
    ASSERTMSG_(
      gtPath.saveToTextFile_TUM(gtOutFile), "Cannot write the ground truth to: " + gtOutFile);
  }

  const double tStart = mrpt::Clock::nowDouble();

  size_t lastDatasetEntry = dataset->datasetSize();
  size_t firstDatasetEntry = 0;

  if (cli.arg_skipFirstN.isSet()) {
    firstDatasetEntry = cli.arg_skipFirstN.getValue();
  }

  if (cli.arg_firstN.isSet()) {
    lastDatasetEntry = firstDatasetEntry + cli.arg_firstN.getValue();
  }

  mrpt::keep_min(lastDatasetEntry, dataset->datasetSize());

  // A skip past the end would otherwise run zero steps and exit successfully
  // with an empty trajectory.
  if (cli.arg_skipFirstN.isSet()) {
    ASSERTMSG_(
      firstDatasetEntry < dataset->datasetSize(),
      mrpt::format(
        "--skip-first-n=%zu is not below the dataset size (%zu entries)", firstDatasetEntry,
        dataset->datasetSize()));
  }

  // Progress bar verbosity: unset => print on (almost) every entry (legacy
  // behavior); 0 => fully disabled; >0 => only every that many percent
  // (useful to cut down log spam in batch/CI runs, e.g. Jenkins).
  const bool progressBarDisabled =
    cli.arg_progressBarPeriod.isSet() && cli.arg_progressBarPeriod.getValue() <= 0;
  // Throttled mode targets batch/CI logs (the point of --progress-bar-period), where
  // in-place VT100 cursor updates don't render sensibly, so each printout gets its own line.
  const bool progressBarThrottled = !progressBarDisabled && cli.arg_progressBarPeriod.isSet();
  const double progressBarPeriodFraction =
    cli.arg_progressBarPeriod.isSet() ? cli.arg_progressBarPeriod.getValue() / 100.0 : 0;
  double lastProgressBarPrintedFraction = -1.0;

  if (!progressBarDisabled && !progressBarThrottled) {
    std::cout << "\n";  // Needed for the VT100 codes below.
  }

  // Appends one sample of the state estimator's fused path at `tSample`, with the
  // optional gravity/wall leveling. `tSample` must be the newest registered scan:
  // the wall reader's window ends there, and some estimators keep only their
  // latest state, so an older stamp would get an extrapolation from it.
  const auto appendFusedPathSample = [&](const mrpt::Clock::time_point & tSample) {
    const auto st = stateEstimatorAsNavState->estimated_navstate(tSample, estimatorOutFrame);
    if (!st.has_value()) {
      return;
    }
    auto p = st->pose.mean;
    if (fusedLeveler) {
      if (wallReader) {
        // A wall reading from the scans up to this pose comes first:
        std::optional<mola::WallUpReader::Reading> wr;
        {
          auto lck = mrpt::lockHelper(wallReaderMtx);
          wr = wallReader->read(mrpt::Clock::toDouble(tSample));
        }
        if (wr) {
          fusedLeveler->add_up_reading(wr->t, wr->up, wr->up_cov, wr->place);
        }
      }
      fusedPathBeforeLeveling->insert(tSample, p.asTPose());
      p = fusedLeveler->add_pose(mrpt::Clock::toDouble(tSample), p);
    }
    outFusedPath->insert(tSample, p.asTPose());
    lastFusedSampleStamp = tSample;
  };
  using mrpt::obs::CObservation2DRangeScan;
  using mrpt::obs::CObservation3DRangeScan;
  using mrpt::obs::CObservationGPS;
  using mrpt::obs::CObservationIMU;
  using mrpt::obs::CObservationOdometry;
  using mrpt::obs::CObservationPointCloud;
  using mrpt::obs::CObservationRobotPose;
  using mrpt::obs::CObservationRotatingScan;
  using mrpt::obs::CObservationVelodyneScan;

  // Accelerometer readings for the fused-path leveling, in the vehicle frame:
  const auto addLevelingImu = [&](const mrpt::obs::CSensoryFrame & sf) {
    for (const auto & anyObs : sf) {
      const auto imu = std::dynamic_pointer_cast<const CObservationIMU>(anyObs);
      if (
        !imu || !imu->has(mrpt::obs::IMU_X_ACC) || !imu->has(mrpt::obs::IMU_Y_ACC) ||
        !imu->has(mrpt::obs::IMU_Z_ACC)) {
        continue;
      }
      const auto & lbl = liodom->params_.imu_sensor_label;
      if (lbl && !std::regex_match(imu->sensorLabel, *lbl)) {
        continue;
      }
      const mrpt::math::TVector3D f(
        imu->get(mrpt::obs::IMU_X_ACC), imu->get(mrpt::obs::IMU_Y_ACC),
        imu->get(mrpt::obs::IMU_Z_ACC));
      fusedLeveler->add_imu(mrpt::Clock::toDouble(imu->timestamp), imu->sensorPose.rotateVector(f));
    }
  };

  // After each dataset entry, once every module is done with it. `obs` is the
  // observation the odometry got from it, and `obsIsLidarScan` whether it is a
  // LiDAR scan: only those make the odometry produce a new pose, so only those
  // are worth sampling the fused estimate at (between two scans the estimator
  // returns a prediction, not a solved state, and scoring those would measure
  // the motion model). Returns false to stop there.
  const auto afterEntry =
    [&](size_t i, const mrpt::obs::CObservation::ConstPtr & obs, bool obsIsLidarScan) -> bool {
    // Show stats:
    const size_t N = (dataset->datasetSize() - 1);
    const double pc = static_cast<double>(i) / static_cast<double>(N);

    const bool isLastEntry = (i + 1 == lastDatasetEntry);
    bool doPrintProgress = false;
    if (progressBarDisabled) {
      doPrintProgress = false;
    } else if (progressBarThrottled) {
      // Reduced-verbosity mode: print only every `progressBarPeriodFraction`.
      if (
        lastProgressBarPrintedFraction < 0 ||
        pc - lastProgressBarPrintedFraction >= progressBarPeriodFraction || isLastEntry) {
        doPrintProgress = true;
        lastProgressBarPrintedFraction = pc;
      }
    } else {
      // Legacy default: print on (almost) every processed entry.
      doPrintProgress = true;
    }

    if (doPrintProgress) {
      const double tNow = mrpt::Clock::nowDouble();
      const double ETA = pc > 0 ? (tNow - tStart) * (1.0 / pc - 1) : .0;
      const double totalTime = ETA + (tNow - tStart);

      if (!progressBarThrottled) {
        // VT100 codes: cursor up and clear line, for an in-place update.
        if (!has_emitted_log()) {
          std::cout << "\033[A\33[2KT\r";
        }
        unmark_emitted_log();
      }

      std::optional<mrpt::poses::CPose3D> lastPose;
      if (const auto optPoseAndTwist = liodom->lastEstimatedState(); optPoseAndTwist) {
        const auto [pose, twist] = *optPoseAndTwist;
        lastPose = pose.mean;
      }

      std::cout << mrpt::system::progress(pc, 30)
                << mrpt::format(
                     " %6zu/%6zu (%.02f%%) ETA=%s/T=%s | Pose=%s | q=%.01f%%\n", i, N, 100 * pc,
                     mrpt::system::formatTimeInterval(ETA).c_str(),
                     mrpt::system::formatTimeInterval(totalTime).c_str(),
                     lastPose.has_value() ? lastPose->asString().c_str() : "(None)",
                     100.0 * liodom->lastIcpQuality());
      std::cout.flush();
    }

    // All further scans would be discarded: stop here, and report it.
    if (liodom->hasFatalError()) {
      return false;
    }

    // Sample the fused estimate for this scan, now that the worker is done and
    // whatever the other front-ends contributed is already in the graph. It is
    // sampled at the stamp of the newest registered pose (the scan's reference
    // time, which may differ from the observation stamp), so that it is the
    // estimator's solved state and not an extrapolation from it:
    if (outFusedPath && obsIsLidarScan) {
      // Some estimators advance their own state on a query (e.g. fusing the
      // buffered IMU readings up to the queried time), so the query at the
      // observation stamp is kept: without it the run would change, not only
      // what is written out.
      (void)stateEstimatorAsNavState->estimated_navstate(obs->timestamp, estimatorOutFrame);

      const auto tSample = liodom->newestTrajectoryStamp().value_or(obs->timestamp);
      if (!lastFusedSampleStamp || tSample > *lastFusedSampleStamp) {
        appendFusedPathSample(tSample);
      }
    }

    // Keep track of vehicle velocities?
    if (outTwist) {
      if (const auto optPoseAndTwist = liodom->lastEstimatedState(); optPoseAndTwist) {
        const auto & [pose, tw] = optPoseAndTwist.value();
        outTwist->insert(
          obs->timestamp, mrpt::math::TPose3D(tw.vx, tw.vy, tw.vz, tw.wz, tw.wy, tw.wx));
      }
      lastObsTimestamp = obs->timestamp;
    }
    return true;
  };

  // Processes the scans still waiting for IMU data. Each scan the flush
  // completes gets its fused-path sample right after it, as in afterEntry(),
  // while the estimator still holds its state:
  const auto flushOdometry = [&]() {
    if (outFusedPath) {
      liodom->flushPendingLidarScans([&]() {
        const auto tNewest = liodom->newestTrajectoryStamp();
        if (tNewest && (!lastFusedSampleStamp || *tNewest > *lastFusedSampleStamp)) {
          appendFusedPathSample(*tNewest);
        }
      });
    } else {
      liodom->flushPendingLidarScans();
    }
  };

#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
  // What the state estimator and the odometry get from each dataset entry: ONE
  // observation, a LiDAR scan if there is any.
  const std::vector<const mrpt::rtti::TRuntimeClassId *> lidarClasses = {
    CLASS_ID(CObservationRotatingScan), CLASS_ID(CObservationPointCloud),
    CLASS_ID(CObservation3DRangeScan), CLASS_ID(CObservation2DRangeScan),
    CLASS_ID(CObservationVelodyneScan)};
  auto pickedClasses = lidarClasses;
  pickedClasses.insert(
    pickedClasses.end(), {CLASS_ID(CObservationGPS), CLASS_ID(CObservationOdometry),
                          // The SE(3) counterpart of CObservationOdometry, for 3D
                          // odometry sources whose z/roll/pitch and covariance the
                          // planar type drops:
                          CLASS_ID(CObservationRobotPose), CLASS_ID(CObservationIMU)});
  const auto pickLidar = mola::select_first_of_classes(lidarClasses);
  const auto pickObservation = mola::select_first_of_classes(pickedClasses);

  // Entries are read, and lazy-loaded, ahead of the odometry, and each one is
  // only delivered once every module is done with the previous one:
  mola::OfflineReplay replay;
  replay.add_source(dataset, firstDatasetEntry, std::max(firstDatasetEntry, lastDatasetEntry));

  // Additional modules get EVERY observation in the frame, not just the one
  // picked: a second front-end typically consumes sensors the LiDAR odometry
  // ignores, such as the images of a camera. Done first so that whatever they
  // contribute to the state estimator is already there when the LiDAR odometry
  // asks it for a motion prior.
  for (auto * consumer : extraModulesAsRawConsumers) {
    replay.add_consumer(consumer);
  }
  // Camera images, only for simplemap keyframes (simplemap.attach_observations):
  if (!liodom->params_.simplemap.attach_observations.empty()) {
    replay.add_consumer(liodom.get(), [](const mrpt::obs::CSensoryFrame & sf) {
      std::vector<mrpt::obs::CObservation::ConstPtr> images;
      for (const auto & o : sf) {
        if (std::dynamic_pointer_cast<const mrpt::obs::CObservationImage>(o)) {
          images.push_back(o);
        }
      }
      return images;
    });
  }
  // The picked observation, to the state estimator and the odometry:
  if (stateEstimatorAsRawConsumer) {
    replay.add_consumer(stateEstimatorAsRawConsumer.get(), pickObservation);
  }
  replay.add_consumer(liodom.get(), pickObservation);

  // Modules doing work in the background must be done with each entry too:
  for (auto & m : allModules) {
    if (auto * bp = dynamic_cast<mola::BusyStatusProvider *>(m.get()); bp) {
      replay.add_busy_provider(bp);
    }
  }

  if (fusedLeveler && levelFusedImu) {
    replay.on_entry = [&](const mola::ReplayStep & step) { addLevelingImu(*step.frame); };
  }

  // After each entry, once every module is idle:
  replay.after_step = [&](const mola::ReplayStep & step) -> bool {
    const auto picked = pickObservation(*step.frame);
    if (picked.empty()) {
      return true;
    }
    return afterEntry(step.entry_index, picked.front(), !pickLidar(*step.frame).empty());
  };

  // The dataset is over, so scans still waiting for IMU data covering their
  // time span will never get it. Process them now, before reading the results
  // below, or the tail of the trajectory is lost. Other modules are flushed in
  // the order they get their input: additional modules first, the estimator
  // last.
  replay.on_end_of_input = [&]() {
    const auto flushModule = [&](const mola::ExecutableBase::Ptr & m) {
      if (auto * bp = dynamic_cast<mola::BusyStatusProvider *>(m.get()); bp) {
        bp->onEndOfInput();
        replay.wait_until_idle();
      }
    };
    for (auto & m : extraModules) {
      flushModule(m);
    }
    flushOdometry();
    flushModule(stateEstimator);
  };

  // Run:
  replay.run();
#else
  // Dataset entries are read, and lazy-loaded, ahead of the odometry:
  constexpr size_t READ_AHEAD_DEPTH = 16;
  const auto readDatasetEntry = [&dataset](size_t idx) {
    auto sf = dataset->datasetGetObservations(idx);
    if (sf) {
      for (const auto & o : *sf) {
        if (o) {
          o->load();
        }
      }
    }
    return sf;
  };
  DatasetReadAhead readAhead(
    readDatasetEntry, firstDatasetEntry, std::max(firstDatasetEntry, lastDatasetEntry),
    READ_AHEAD_DEPTH);

  // Run:
  for (size_t i = firstDatasetEntry; i < lastDatasetEntry; i++) {
    const auto sf = readAhead.next();
    ASSERT_(sf);

    // Additional modules get EVERY observation in the frame, not just the one
    // picked below: a second front-end typically consumes sensors the LiDAR
    // odometry ignores, such as the images of a camera. Done first so that
    // whatever they contribute to the state estimator is already there when the
    // LiDAR odometry asks it for a motion prior.
    for (auto * consumer : extraModulesAsRawConsumers) {
      for (const auto & anyObs : *sf) {
        consumer->onNewObservation(anyObs);
      }
    }

    // Accelerometer readings for the fused-path leveling:
    if (fusedLeveler && levelFusedImu) {
      addLevelingImu(*sf);
    }

    // Camera images, only for simplemap keyframes (simplemap.attach_observations):
    if (!liodom->params_.simplemap.attach_observations.empty()) {
      for (const auto & anyObs : *sf) {
        if (std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(anyObs)) {
          liodom->onNewObservation(anyObs);
        }
      }
    }

    mrpt::obs::CObservation::Ptr obs;
    // Whether the observation picked below is a LiDAR scan, i.e. one that makes
    // the odometry produce a new pose. Only those are worth sampling the fused
    // estimate at: between two scans the estimator returns a prediction, not a
    // solved state, and scoring those would measure the motion model.
    bool obsIsLidarScan = true;
    obs = sf->getObservationByClass<CObservationRotatingScan>();
    if (!obs) {
      obs = sf->getObservationByClass<CObservationPointCloud>();
    }
    if (!obs) {
      obs = sf->getObservationByClass<CObservation3DRangeScan>();
    }
    if (!obs) {
      obs = sf->getObservationByClass<CObservation2DRangeScan>();
    }
    if (!obs) {
      obs = sf->getObservationByClass<CObservationVelodyneScan>();
    }
    if (!obs) {
      obsIsLidarScan = false;
      obs = sf->getObservationByClass<CObservationGPS>();
    }
    if (!obs) {
      obs = sf->getObservationByClass<CObservationOdometry>();
    }
    if (!obs) {
      // The SE(3) counterpart of CObservationOdometry, for 3D odometry
      // sources whose z/roll/pitch and covariance the planar type drops:
      obs = sf->getObservationByClass<CObservationRobotPose>();
    }
    if (!obs) {
      obs = sf->getObservationByClass<CObservationIMU>();
    }
    if (!obs) {
      continue;
    }

    // Send it to the odometry pipeline & the state estimator:
    if (stateEstimatorAsRawConsumer) {
      stateEstimatorAsRawConsumer->onNewObservation(obs);
    }

    liodom->onNewObservation(obs);

    while (liodom->isBusy()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (!afterEntry(i, obs, obsIsLidarScan)) {
      break;
    }
  }

  // The dataset is over, so scans still waiting for IMU data covering their
  // time span will never get it. Process them now, before reading the results
  // below, or the tail of the trajectory is lost:
  flushOdometry();
#endif

  for (auto & m : extraModules) {
    m->onQuit();
  }

  // The flush may have produced one more state, after the loop wrote its last
  // twist entry:
  if (outTwist && lastObsTimestamp) {
    if (const auto optPoseAndTwist = liodom->lastEstimatedState(); optPoseAndTwist) {
      const auto & [pose, tw] = optPoseAndTwist.value();
      outTwist->insert(
        *lastObsTimestamp, mrpt::math::TPose3D(tw.vx, tw.vy, tw.vz, tw.wz, tw.wy, tw.wx));
    }
  }

  // A failed write must not pass silently: every output is still attempted,
  // and the exit code reports any that could not be written.
  bool saveFailed = false;
  const auto checkSaved = [&saveFailed](bool ok, const std::string & fil) {
    if (!ok) {
      std::cerr << "\nERROR: could not write: " << fil << "\n";
      saveFailed = true;
    }
  };
  // An output that could not be produced must not leave a previous run's file
  // behind, where a later step would take it for this run's:
  const auto removeStaleOutput = [&saveFailed](const std::string & fil) {
    if (mrpt::system::fileExists(fil) && !mrpt::system::deleteFile(fil)) {
      std::cerr << "\nERROR: could not remove a stale file: " << fil << "\n";
      saveFailed = true;
    }
  };

  if (cli.arg_outPath.isSet()) {
    const auto fil = cli.arg_outPath.getValue();
    std::cout << "\nSaving estimated path in TUM format to: " << fil
              << std::endl;  // NOLINT(performance-avoid-endl)

    const mrpt::poses::CPose3DInterpolator lastEstimatedTrajectory = liodom->estimatedTrajectory();

    checkSaved(lastEstimatedTrajectory.saveToTextFile_TUM(fil), fil);
  }

  if (fusedLeveler) {
    const auto & st = fusedLeveler->stats();
    const auto tilt = fusedLeveler->tilt();
    std::cout << "\nGravity leveling of the fused path: " << st.imu_readings << " IMU readings, "
              << st.tilt_readings << " tilt readings, " << st.gated_readings << " gated, "
              << st.implausible_readings << " implausible, " << st.restarts << " restarts";
    if (tilt) {
      std::cout << ", final tilt " << mrpt::RAD2DEG(std::atan(std::hypot(tilt->x, tilt->y)))
                << " deg";
    }
    std::cout << "\n";
    if (wallReader) {
      const auto & ws = wallReader->stats();
      std::cout << "Wall readings: " << ws.readings << " taken (" << ws.unobservable
                << " windows not observable, " << ws.too_few_points << " with too few points, "
                << ws.unreliable_cov << " with an unreliable covariance, " << ws.floors_contradicted
                << " where walls contradict floors, " << ws.floors_unconfirmed
                << " with floors the walls cannot confirm, " << ws.no_new_scans
                << " without a new scan), " << st.up_readings << " given to the filter, "
                << st.gated_up_readings << " gated, " << st.implausible_up_readings
                << " implausible, " << st.warmup_up_readings << " in the warmup, " << st.up_restarts
                << " restarts, " << st.place_leveled_poses << " poses leveled by place, "
                << st.revisit_poses << " revisiting a place; cost per window "
                << mrpt::format(
                     "%.3f s mean, %.3f s max",
                     ws.cost_total /
                       static_cast<double>(std::max<std::size_t>(
                         1, ws.readings + ws.unobservable + ws.too_few_points + ws.unreliable_cov +
                              ws.floors_contradicted + ws.floors_unconfirmed)),
                     ws.cost_max)
                << "\n";
    }
    if (st.imu_readings == 0 && levelFusedImu) {
      std::cerr << "Warning: --output-fused-gravity-leveled received no accelerometer readings "
                   "matching the IMU sensor label: the fused path was not leveled.\n";
    }
  }

  if (outFusedPath) {
    const auto fil = cli.arg_outPathFused.getValue();
    std::cout << "\nSaving the state estimator's fused path (" << outFusedPath->size()
              << " poses) in TUM format to: " << fil
              << std::endl;  // NOLINT(performance-avoid-endl)
    checkSaved(outFusedPath->saveToTextFile_TUM(fil), fil);
  }

  if (cli.arg_outPathSmoothed.isSet()) {
    const auto fil = cli.arg_outPathSmoothed.getValue();
    ASSERTMSG_(
      stateEstimatorAsNavState,
      "--output-tum-path-smoothed needs a state estimator implementing mola::NavStateFilter");

    // The whole run: the estimator returns whatever part of it it kept.
    const auto traj = stateEstimatorAsNavState->estimated_trajectory(
      mrpt::Clock::time_point::min(), mrpt::Clock::time_point::max(), estimatorOutFrame);

    if (traj.has_value()) {
      std::cout << "\nSaving the state estimator's smoothed path (" << traj->size()
                << " poses) in TUM format to: " << fil
                << std::endl;  // NOLINT(performance-avoid-endl)
      checkSaved(traj->saveToTextFile_TUM(fil), fil);
    } else {
      std::cerr << "\nWARNING: the state estimator returned no smoothed trajectory; nothing "
                   "written to "
                << fil << ". For the smoother, it must run with keep_finalized_trajectory enabled."
                << std::endl;  // NOLINT(performance-avoid-endl)
    }
  }

  if (cli.arg_outGeoRef.isSet()) {
    const auto fil = cli.arg_outGeoRef.getValue();
    if (const auto g = stateEstimatorAsNavState->get_geo_reference(); g.has_value()) {
      mp2p_icp::metric_map_t::Georeferencing mg;
      mg.geo_coord = g->geo_coord;
      mg.T_enu_to_map = g->T_enu_to_map;
      std::cout << "\nSaving the state estimator's geo-reference to: " << fil
                << std::endl;  // NOLINT(performance-avoid-endl)
      std::ofstream f(fil);
      const bool opened = f.is_open();
      if (opened) {
        f << mp2p_icp::ToYAML(mg);
        f.close();
      }
      checkSaved(opened && !f.fail(), fil);
    } else {
      std::cerr << "\nWARNING: the state estimator has no geo-reference; nothing written to " << fil
                << std::endl;  // NOLINT(performance-avoid-endl)
      removeStaleOutput(fil);
    }
  }

  if (cli.arg_outSimpleMap.isSet()) {
    const auto fil = cli.arg_outSimpleMap.getValue();

    auto sm = liodom->reconstructedMap();

    // With the fused path leveled, the keyframes move with it: each one by the
    // correction the path had at its stamp.
    if (cli.arg_levelSimpleMap.isSet() && fusedPathBeforeLeveling && outFusedPath) {
      const auto n = mola::level_simplemap_keyframes(sm, *fusedPathBeforeLeveling, *outFusedPath);
      std::cout << "\nLeveled " << n << " of " << sm.size()
                << " simplemap keyframes with the fused path's correction.\n";
    }

    std::cout << "\nSaving reconstructed map with " << sm.size() << " keyframes to: " << fil
              << std::endl;  // NOLINT(performance-avoid-endl)

    checkSaved(sm.saveToFile(fil), fil);
  }

  if (outTwist) {
    const auto fil = cli.arg_outTwist.getValue();
    std::cout << "\nSaving estimated twist to: " << fil
              << std::endl;  // NOLINT(performance-avoid-endl)
    checkSaved(outTwist->saveToTextFile(fil), fil);
  }

  if (liodom->hasFatalError()) {
    std::cerr << "\nERROR: the LiDAR odometry stopped after a fatal error (see the log above); "
                 "the outputs only cover the dataset up to that point.\n";
    return 1;
  }

  if (saveFailed) {
    return 1;
  }

  return 0;
}

// Prints the options whose value came from their envname() fallback rather
// than from the command line. CLI11 does not record the provenance, so this
// re-derives it: an option that ended up set, has an env fallback, that
// variable is present, and none of its flag spellings appears in argv.
void report_options_taken_from_env(const CLI::App & cmd, int argc, char ** argv)
{
  const std::vector<std::string> args(argv + 1, argv + argc);

  for (const auto * opt : cmd.get_options()) {
    const auto & envName = opt->get_envname();
    if (envName.empty() || opt->count() == 0) {
      continue;
    }
    if (::getenv(envName.c_str()) == nullptr) {
      continue;
    }
    bool onCommandLine = false;
    for (const auto & name : opt->get_lnames()) {
      const std::string flag = "--" + name;
      for (const auto & a : args) {
        if (a == flag || a.rfind(flag + "=", 0) == 0) {
          onCommandLine = true;
        }
      }
    }
    if (!onCommandLine) {
      std::cout << "Note: " << opt->get_name() << " taken from the environment ($" << envName
                << "): '" << opt->as<std::string>() << "'\n";
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
#if defined(MOLA_LO_CLI_CAP_THREADS)
  // Process-wide cap of the TBB threads (see mola::max_parallel_threads()),
  // alive until main() returns.
  const unsigned int nThreads = mola::max_parallel_threads();
  const tbb::global_control tbbThreads(tbb::global_control::max_allowed_parallelism, nThreads);
  std::cout << "Parallel algorithms use up to " << nThreads
            << " threads (MOLA_MAX_THREADS to change it)\n";
#endif

  try {
    Cli cli;

    // Parse arguments:
    try {
      cli.cmd.parse(argc, argv);
    } catch (const CLI::ParseError & e) {
      return cli.cmd.exit(e);
    }

    // Options that took their value from the environment change what this
    // run does without appearing anywhere in the command line, so say so.
    // Relevant because --lidar-sensor-label / --imu-sensor-label supersede
    // the pipeline YAML for every input source, rosbag or not.
    report_options_taken_from_env(cli.cmd, argc, argv);

    // Load plugins:
    if (cli.arg_plugins.isSet()) {
      std::string errMsg;
      const auto plugins = cli.arg_plugins.getValue();
      std::cout << "Loading plugin(s): " << plugins << "\n";
      if (!mrpt::system::loadPluginModules(plugins, errMsg)) {
        std::cerr << errMsg << std::endl;  // NOLINT(performance-avoid-endl)
        return 1;
      }
    }

    mola_install_signal_handler();

    return main_odometry(cli);
  } catch (std::exception & e) {
    mola::pretty_print_exception(e, "Exit due to exception:");
    return 1;
  }
}
