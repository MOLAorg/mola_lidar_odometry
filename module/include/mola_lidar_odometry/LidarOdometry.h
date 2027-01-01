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
 * @file   LidarOdometry.h
 * @brief  Header for main C++ class exposing LIDAR odometry
 * @author Jose Luis Blanco Claraco
 * @date   Sep 16, 2023
 */
#pragma once

// MOLA interfaces:
#include <mola_kernel/id.h>  // INVALID_ID
#if __has_include(<mola_kernel/utils/OfflineReplay.h>)
#include <mola_kernel/interfaces/BusyStatusProvider.h>
/** Feature macro: mola::OfflineReplay and mola::BusyStatusProvider exist, and
 *  LidarOdometry implements the latter. */
#define MOLA_LO_HAS_OFFLINE_REPLAY 1
#endif
#include <mola_kernel/interfaces/DiagnosticsProvider.h>
#include <mola_kernel/interfaces/FrontEndBase.h>
#include <mola_kernel/interfaces/LocalizationSourceBase.h>
#include <mola_kernel/interfaces/MapServer.h>
#include <mola_kernel/interfaces/MapSourceBase.h>
#include <mola_kernel/interfaces/NavStateFilter.h>
#include <mola_kernel/interfaces/Relocalization.h>
#if __has_include(<mola_kernel/interfaces/ImuBiasSource.h>)
#include <mola_kernel/interfaces/ImuBiasSource.h>
#define MOLA_LO_HAS_IMU_BIAS_SOURCE 1
#endif
#include <mola_kernel/interfaces/SharedKeyframeMap.h>
#if __has_include(<mola_kernel/interfaces/LocalMapCorrectionSource.h>)
#include <mola_kernel/interfaces/LocalMapCorrectionSource.h>
/** Feature macro: the local map can be rebuilt from the corrected keyframes of
 *  a mola::LocalMapCorrectionSource (e.g. a global mapper with loop closures). */
#define MOLA_LO_HAS_LOCAL_MAP_REBUILD 1
#endif
#include <mola_kernel/interfaces/TransformTreeSource.h>
#include <mola_kernel/version.h>

// Other packages:
#include <mola_imu_preintegration/ImuInitialCalibrator.h>
#include <mola_imu_preintegration/MapGravityEstimator.h>
#include <mola_lidar_odometry/AdaptiveDecimation.h>
#include <mola_lidar_odometry/GyroClockCheck.h>
#include <mola_lidar_odometry/ImuScanSync.h>
#include <mola_lidar_odometry/InitialLevelCheck.h>
#include <mola_lidar_odometry/KeyframeAttachments.h>
#include <mola_lidar_odometry/KeyframeDecider.h>
#include <mola_lidar_odometry/MapFrameRelevel.h>
#include <mola_lidar_odometry/PointTimeOutlierFilter.h>
#include <mola_lidar_odometry/PriorInnovation.h>
#include <mola_lidar_odometry/RayCorrection.h>
#include <mola_lidar_odometry/RayCorrectionSizer.h>
#include <mola_lidar_odometry/RayCorrectionTracker.h>

// MP2P_ICP
#include <mp2p_icp/ICP.h>
#include <mp2p_icp/Parameterizable.h>
#include <mp2p_icp_filters/FilterBase.h>
#include <mp2p_icp_filters/FilterDeskew.h>
#include <mp2p_icp_filters/Generator.h>

// Learned registration covariance (optional, recent mp2p_icp only).
#if __has_include(<mp2p_icp/LearnedCovarianceEstimator.h>)
#include <mp2p_icp/LearnedCovarianceEstimator.h>
#define MOLA_LO_HAS_MP2P_LEARNED_COVARIANCE 1
#endif

// MRPT
#include <mrpt/containers/circular_buffer.h>
#include <mrpt/core/WorkerThreadsPool.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/obs/obs_frwds.h>
#include <mrpt/poses/CPose3DInterpolator.h>
#include <mrpt/typemeta/TEnumType.h>
#include <mrpt/viz/CSetOfLines.h>
#include <mrpt/viz/CSetOfObjects.h>

// STD:
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// Forward declarations:
#include <mola_kernel/GuiWidgetDescription.h>

namespace mola
{
template <std::size_t N, typename T>
constexpr std::array<T, N> create_array(const T & value);

enum class InitLocalization : uint8_t
{
  /// Initialize around a given SE(3) pose with covariance:
  FixedPose = 0,
  /// Initialize from the external state estimator, with an optional maximum uncertainty threshold
  FromStateEstimator,
  /// Initialize pitch & roll from a short IMU sequence, assuming sensor is roughly stationary at startup
  PitchAndRollFromIMU,
  /// PitchAndRollFromIMU if there is an IMU, FixedPose if not, if a map was loaded, or if the
  /// fixed pose already has a pitch or a roll. See auto_wait_for_imu.
  Auto,
};

/** LIDAR-inertial odometry based on ICP against a local metric map model.
 */
class LidarOdometry : public mola::FrontEndBase,
                      public mola::LocalizationSourceBase,
                      public mola::MapSourceBase,
                      public mola::MapServer,
                      public mola::Relocalization,
#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
                      public mola::DiagnosticsProvider,
                      public mola::BusyStatusProvider
#else
                      public mola::DiagnosticsProvider
#endif
{
  DEFINE_MRPT_OBJECT(LidarOdometry, mola)

private:
  constexpr static std::size_t IMU_BUFFER_SIZE = 4096;

public:
  LidarOdometry();
  ~LidarOdometry() override;

  // Prevent copying and moving
  LidarOdometry(const LidarOdometry &) = delete;
  LidarOdometry & operator=(const LidarOdometry &) = delete;
  LidarOdometry(LidarOdometry &&) = delete;
  LidarOdometry & operator=(LidarOdometry &&) = delete;

  /** @name Main API
     * @{ */

  // See docs in base class
  void initialize_frontend(const Yaml & cfg) override;
  void spinOnce() override;
  void onNewObservation(const CObservation::ConstPtr & o) override;
  void onQuit() override;

  /** Re-initializes the odometry system. It effectively calls initialize()
     *  once again with the same parameters that were used the first time.
     */
  void reset();

  /** Processes the LiDAR scans still held back waiting for IMU data, using
     *  whatever IMU samples did arrive, and blocks until the worker is idle.
     *
     *  Call it once the input is known to be over (end of a dataset, end of a
     *  rosbag replay): those scans wait for IMU that will never arrive, and
     *  without this they are silently discarded, losing the tail of the
     *  estimated trajectory. shutdownCleanup() calls it as well, so pipelines
     *  going through onQuit() need no explicit call.
     *  As during normal operation, only the freshest pending scan is actually
     *  processed; the older ones are accounted as dropped.
     *
     *  \param onEachScanDone Optional. With drop_stale_scans disabled, every
     *  pending scan is processed, and they are then released one at a time, with
     *  this called after each, once the worker is idle: the caller can read the
     *  state each scan left. Otherwise it is called once, at the end.
     */
  void flushPendingLidarScans(const std::function<void()> & onEachScanDone = {});

  enum class AlignKind : uint8_t
  {
    RegularOdometry = 0,
    NoMotionModel
  };

  struct Parameters : public mp2p_icp::Parameterizable
  {
    /** Loads the keyframe-creation policy shared by the local-map and
         *  simplemap sections. Lives here, and not in KeyframeDecisionOptions
         *  itself, because the two distance thresholds may be formulas and
         *  must register into THIS object's dynamic-parameter pool.
         *  \param section_name Only used in error messages.
         *  \param distances_required Whether the two distance thresholds must
         *         be present in the YAML. Kept per-section for backwards
         *         compatibility: the local-map section demands them, the
         *         simplemap one defaults them.
         */
    void load_keyframe_policy(
      mola::KeyframeDecisionOptions & o, const Yaml & cfg, const char * section_name,
      bool distances_required);

    /** List of sensor labels or regex's to be matched to input observations
         *  to be used as raw lidar observations.
         */
    std::vector<std::regex> lidar_sensor_labels;

    /** Sensor labels or regex to be matched to input observations
         *  to be used as raw IMU observations.
         */
    std::optional<std::regex> imu_sensor_label;

    /** Sensor labels or regex to be matched to input observations
         *  to be used as GNSS (GPS) observations.
         */
    std::optional<std::regex> gnss_sensor_label;

    /** Sensor labels or regex of an IMU whose readings are ONLY stored into
     *  simplemap keyframes (see `simplemap.save_imu_max_age`), typically an
     *  external AHRS providing absolute attitude (azimuth) for offline
     *  geo-referencing. They are never used for de-skew nor the initial leveling,
     *  which keep using `imu_sensor_label`. If set, the keyframes store
     *  readings from this IMU instead of from `imu_sensor_label`.
     *  Empty (default) = disabled.
     */
    std::optional<std::regex> attitude_imu_sensor_label;

    /** If set (non-empty), the linear velocity written to the pipelines'
     *  dynamic variables (vx,vy,vz), which FilterDeskew uses to de-skew scans,
     *  is the mean velocity of this odometry source (CObservationRobotPose or
     *  CObservationOdometry, exact sensor label) over each LiDAR sweep, instead
     *  of the state estimator's. The angular part (wx,wy,wz) stays the
     *  estimator's.
     *
     *  The estimator's twist is derived from this module's own registrations, so
     *  de-skewing with it closes a loop: a de-skew error shifts the registered
     *  pose, which shifts the next velocity. Keeping that loop stable takes a
     *  heavily filtered velocity, which then lags the real motion. An
     *  independent source such as leg or wheel odometry has no such loop.
     *  If the source does not cover a sweep, the estimator's twist is used.
     */
    std::optional<std::string> deskew_odometry_sensor_label;

    /** If true and another module offers IMU bias estimates (mola::ImuBiasSource,
     *  e.g. the state estimator with `imu_bias_tracking`), the gyroscope bias of
     *  each IMU reading is subtracted before using it for IMU-based de-skew.
     *  Readings of IMUs without an estimate yet are used as is.
     */
    bool use_imu_bias_source = true;

    /** If true (and `use_imu_bias_source`), the accelerometer bias of that
     *  source is subtracted too, since the IMU de-skew integrates the
     *  accelerometer over each sweep. A state estimator without bias estimates
     *  (e.g. the constant-velocity one) offers none, so nothing changes there.
     */
    bool remove_imu_acc_bias = true;

    /** Minimum time (seconds) between processed scans of the same sensor
     *  label, in sensor time. Scans closer than this to the last processed
     *  one are skipped before any costly stage. Also usable to process only
     *  1 out of every N scans of a sensor running at F Hz, with a value of
     *  (N - 0.5) / F, which tolerates up to half a period of stamp jitter.
     */
    double min_time_between_scans = 1e-3;

    /** Adaptive scan decimation: skips LiDAR scans while the platform moves
     *  little, and processes every scan when it moves more. See
     *  mola::AdaptiveDecimation for the budgets. Keep max_time_gap well inside
     *  the state estimators' velocity model window. It acts on top of
     *  min_time_between_scans, and is ignored with several LiDARs (groups
     *  must stay in step) or without gyro_rotation_prior (the rotation of a
     *  skipped scan only reaches ICP through that prior). Off by default.
     */
    struct AdaptiveDecimation : public ::mola::AdaptiveDecimation::Budgets
    {
      bool enabled = false;

      void initialize(const Yaml & cfg);
    };
    AdaptiveDecimation adaptive_decimation;

    // Low-pass filter alpha for the EMA of ESTIMATED_OBSERVATION_RADIUS, and
    // the absolute floor for that estimate. Both used to be named *_sensor_*
    // before the observation-radius rename; the old YAML keys still parse.
    double observation_radius_filter_coefficient = 0.999;
    double absolute_minimum_observation_radius = 5.0;  // [m]

    /** Quantile of the per-point norms used as ESTIMATED_OBSERVATION_RADIUS,
     * in (0, 1]. **1.0 means the bounding-box max-norm**, which is what this
     * estimate has always been and remains the default.
     *
     * The max-norm is an outlier statistic, not a scene scale: one far return
     * sets it. Measured on three lidars recorded simultaneously in one room,
     * it reads 13.8, 18.0 and 101.8 m -- a 7.4x disagreement about a fixed
     * scene -- while across every outdoor sequence measured it spans only
     * 69.8-91.2 m. Six shipped parameters are derived from it (`range_min`,
     * `range_max`, the keyframe distances, the local-map extent), so an
     * estimate with that failure mode has almost no leverage where tuning is
     * needed and a great deal of spurious leverage where it is not.
     *
     * A quantile below 1.0 (0.98 is a reasonable choice) reads the same on
     * scenes whose returns really do reach that far, and stops one stray
     * return from setting the scale of a room.
     */
    double observation_radius_quantile = 1.0;

    /** If >0, the radius of a scan is at most this many times the 99.9 %
     * quantile of its point norms: a few stray returns, much farther than the
     * rest of the scan, do not set the scale of the scene, while scenes whose
     * returns thin out gradually keep their farthest one. 0: off. */
    double observation_radius_outlier_ratio = 0.0;

    /** The scan layer whose points define the radius. Empty, or for a scan
     * without it: the first one with points, by name. To be set if a pipeline
     * adds layers that sort before the one that its parameters were tuned for:
     * the denser a layer, the farther its farthest point. */
    std::string observation_radius_layer;

    /** Cap on how many points are sampled to evaluate
     * `observation_radius_quantile`. The quantile needs a distribution, not
     * every point; a strided sample of a few thousand from a 60k-point scan
     * settles it to well under a metre, and keeps this O(sample) rather than
     * O(scan) on every frame. Ignored when the quantile is 1.0.
     */
    uint32_t observation_radius_quantile_max_samples = 8000;

    /** A second filtering pass for a scan that leaves almost nothing to
     * register. The range filter (and anything else derived from
     * ESTIMATED_OBSERVATION_RADIUS) follows the radius of recent scans, so when
     * the sensor suddenly sees only nearby surfaces, the minimum range can cut
     * every point for several scans. If the layer `check_layer_name` comes out
     * of the filters with fewer than `minimum_point_count` points, the scan is
     * filtered again with the radius of this scan alone (the `radius_quantile`
     * of its point norms, at least `absolute_minimum_observation_radius`), if
     * that is smaller. That radius stays in the pipeline variables for the rest
     * of this scan only; the estimate of the radius is updated as usual.
     */
    struct SparseScanRefilter
    {
      bool enabled = true;
      std::string check_layer_name = "decimated_for_icp";
      uint32_t minimum_point_count = 200;
      double radius_quantile = 0.98;

      void initialize(const Yaml & cfg);
    };
    SparseScanRefilter sparse_scan_refilter;

    /** Correction of all the LiDAR points, before the de-skew: an offset of the
     * range against the range, and one of the elevation. None by default. With
     * several LiDARs, all get the same. Optionally, it is learned from the
     * ground while running: see RayCorrectionTracker. */
    struct RayCorrectionParameters : public RayCorrection
    {
      enum class Learn : uint8_t
      {
        Off = 0,
        ReadOnly,  //!< The correction is computed and logged, but not applied
        On         //!< It replaces the given one, once there is a clear reading
      };
      Learn learn = Learn::Off;

      /** Adjust the size of what is learned with gravity: see RayCorrectionSizer.
       * It needs an IMU. */
      bool size_from_gravity = false;

      /** If not empty, a text file with one row per decision. */
      std::string log_file;

      void initialize(const Yaml & cfg);
    };
    RayCorrectionParameters ray_correction;

    /** If enabled (slower), vehicle twist will be optimized during ICP
         *  enabling better and more robust odometry in high dynamics motion.
         */
    bool optimize_twist = false;
    double optimize_twist_rerun_min_trans = 0.1;    // [m]
    double optimize_twist_rerun_min_rot_deg = 0.5;  // [deg]
    size_t optimize_twist_max_corrections = 8;

    /** If the de-skew filters of the pipeline use the constant-twist method (`Linear`), switch
         * them to the `IMU` one as soon as a reading with both accelerometer and gyroscope arrives,
         * so the same pipeline suits setups with and without an IMU. In a pipeline file: `auto` or
         * `true` to enable it, anything else (e.g. the name of a de-skew method) to leave the
         * filters as they are.
         */
    bool deskew_with_imu_if_available = false;

    struct MultipleLidarOptions
    {
      /** If N>1, the system LO system will try to group "N" observations
             * before attempting to use them for localization and map update.
             */
      uint32_t lidar_count = 1;

      /** If using multiple LIDARs, the maximum delay between the first
             * and last one in order to be treated as a "group". In seconds. */
      double max_time_offset = 25e-3;

      void initialize(const Yaml & c, Parameters & parent);
    };

    MultipleLidarOptions multiple_lidars;

    /** Points whose per-point time is far outside the usual range of their
     *  sensor (e.g. after a jump of the LiDAR clock) are removed from each
     *  observation, before its times are adjusted (see PointTimeOutlierFilter).
     *  YAML block `point_time_outliers`, optional. */
    PointTimeOutlierFilter::Parameters point_time_outliers;

    /** Keyframe-creation policy for the LOCAL METRIC MAP. The distance
         * thresholds, the occupancy count and the temporal window all come
         * from mola::KeyframeDecisionOptions, shared with SimpleMapOptions;
         * they stay plain (non-nested) YAML keys of the `local_map_updates`
         * section.
         */
    struct MapUpdateOptions : public mola::KeyframeDecisionOptions
    {
      /** If set to false, the odometry system can be used as
             * localization-only.
             */
      bool enabled = true;

      /** Should match the "remove farther than" option of the local
             * metric map. 0 means deletion of distant keyframes is disabled.
             * In meters.
             */
      double max_distance_to_keep_keyframes = 0;

      /** If  `max_distance_to_keep_keyframes` is not zero, this indicates
             * how often to do the distant keyframes clean up.
             */
      uint32_t check_for_removal_every_n = 100;

      /** Publish updated map via mola::MapSourceBase once every N frames
             */
      uint32_t publish_map_updates_every_n = 5;

      /** If a mola::LocalMapCorrectionSource (e.g. a global mapper) is present
             * and keyframes are pushed to it, rebuild the local map after each
             * of its corrections (loop closures), from its keyframes within
             * max_distance_to_keep_keyframes, including those of earlier visits.
             * The map is anchored at the newest pushed keyframe, so the vehicle
             * pose does not jump.
             */
      bool rebuild_on_corrections = true;

      /** Minimum distance between the keyframes used in a rebuild [m] (the
             * newest ones are kept): denser keyframes mostly repeat points, and
             * each one costs a scan preprocessing. */
      double rebuild_keyframe_spacing = 1.0;

      /** Whether to publish the local map at all via mola::MapSourceBase.
             *
             * Publishing deep-copies the whole local map, which on a large
             * scene costs a noticeable fraction of the per-scan budget, and
             * it is done unconditionally: there is deliberately no check for
             * whether anyone is subscribed, so that a subscriber arriving
             * late still receives a map. That trade is right for a live node
             * and wrong for a batch run, where no subscriber will ever
             * appear, so the offline CLI defaults this off.
             */
      bool publish_local_map = true;

      /** If non-empty, the local map will be loaded from the given `*.mm`
             * file instead of generating it from scratch.
             * This can be used for multi-session SLAM, or for
             * localization-only.
             */
      std::string load_existing_local_map;

      /** If not empty, saves the final local metric map to a ".mm" file */
      std::string save_final_local_map;

      /** If true, map loading from file is deferred until after the GUI is
             * first rendered, so the GUI appears before the (potentially long)
             * file I/O. Can also be enabled via the env var
             * MOLA_LO_LOAD_MAP_AFTER_GUI=1.
             */
      bool load_map_after_gui_init = false;

      /** Keyframe policy of each optional `insert_observation_between_keyframes`
             * pipeline, which tops up some local map layers between keyframes
             * (e.g. a map of cell statistics, whose update is cheap). YAML
             * subsection `between_keyframes`, required with that pipeline; more
             * pipelines and policies take the consecutive suffixes `_2`, `_3`...
             * The distances of each are measured against the keyframes and the
             * scans inserted by that pipeline (the nearest one, unless
             * measure_from_last_kf_only). A pipeline does not act while its
             * minimum translation is NEVER_BETWEEN_KEYFRAMES or more.
             *
             * A deque, not a vector: the parameter source keeps the address of
             * each distance, so a policy must not move when more are read.
             */
      std::deque<mola::KeyframeDecisionOptions> between_keyframes;

      /// See between_keyframes [m]
      static constexpr double NEVER_BETWEEN_KEYFRAMES = 1e6;

      /// The keys `base`, `base_2`, `base_3`... of a YAML map. Null ones count
      /// as missing, and any other after a missing one is an error.
      static std::vector<std::string> numberedKeys(const Yaml & c, const std::string & base);

      void initialize(const Yaml & c, Parameters & parent);
    };

    MapUpdateOptions local_map_updates;

    /** Minimum ICP "goodness" (in the range [0,1]) for a new KeyFrame to be
         * accepted during regular lidar odometry & mapping */
    double min_icp_goodness = 0.4;

    /** The same, if larger, for the first registrations of a new map, until there is
         * a motion model or ten poses. All the map ahead depends on them, while
         * starting it again with the next scan costs little. 0: min_icp_goodness.
         * If it is the very first one that fails, the trajectory begins again too. */
    double min_icp_goodness_at_start = 0;

    /** Minimum ICP iterations for the scans without a motion model (e.g. after a hole
         * in the recording), whose first guess may be far away. 0: the same as
         * in the rest of scans. Not used if `icp_settings_without_vel` is
         * defined, which has its own number. */
    uint32_t max_icp_iterations_without_motion_model = 0;

    /** For the scans without a motion model, use the first ICP matcher only.
         * For pipelines whose other matchers need a first guess closer than the
         * motion between two scans, e.g. those against the cells of a map: a few
         * wrong pairings with a high weight would hold the scan where it starts.
         * Not used if `icp_settings_without_vel` is defined. */
    bool only_first_matcher_without_motion_model = false;

    /** Multiplies the information matrix of the pose prior handed to the ICP
         * solver. The prior contributes ONE residual against as many residuals
         * as there are pairings, so at unit weight it acts as a tie-breaker
         * rather than a constraint: a registration can settle far from the
         * prediction while the prior barely resists. Raising this makes the
         * prediction an actual constraint on where the registration may land,
         * which is what a platform with a trustworthy motion source wants.
         * 1.0, the default, changes nothing. */
    double icp_prior_weight = 1.0;

    /** Largest distance, in sigmas of the motion-model prediction, that a
         * registration may sit from that prediction and still be accepted.
         * ICP quality only measures how well the pairings agree, so a
         * registration that settles on a plausible but wrong surface scores
         * perfectly; this bounds how far the answer may move instead.
         * Zero disables the check. */
    double max_registration_mahalanobis = 0;

    /** If defined, .icplog files will be saved if ICP quality drops below the given threshold */
    std::optional<double> write_debug_icp_log_if_quality_under;

    bool pipeline_profiler_enabled = false;
    bool icp_profiler_enabled = false;
    bool icp_profiler_full_history = false;

    struct Visualization
    {
      float current_observation_alpha = 0.20f;

      float background_color_gray_level = 0.3f;

      float current_pose_corner_size = 1.5f;  //! [m]
      float sensor_poses_corner_size = 0.5f;  //! [m], 0 to disable

      /** Whether to render the current-pose XYZ corner at all (independently
             * of current_pose_corner_size). Useful to turn off from a
             * first-person camera, where the corner ends up filling the whole
             * view. Can also be changed at runtime via
             * setCurrentPoseCornerVisualization().
             */
      bool show_current_pose_corner = true;

      // --- Robot /tf tree ---
      /** Draws the subtree of coordinate frames below tf_tree_root_frame
       * (e.g. a legged robot's joints) as it moves. Opt-in: it requires the
       * data source to implement mola::TransformTreeSource, and costs one
       * subtree snapshot per visualization update. */
      bool show_tf_tree = false;

      /** Subtree root. Empty (default) means "ask the data source" (its
       * base_link_frame_id, via TransformTreeSource). */
      std::string tf_tree_root_frame;

      float tf_tree_corner_size = 0.1f;  //! [m]

      /** Draws a link from each frame to its parent. Rendered as thin
       * cylinders rather than GL lines, which MRPT cannot draw with a
       * configurable thickness and are barely visible. */
      bool tf_tree_show_links = true;

      /** Radius of the tf_tree_show_links cylinders. */
      float tf_tree_link_radius = 0.02f;  //! [m]

      /** Draws each frame's name next to it. */
      bool tf_tree_show_names = false;

      /** Comma-separated frame names to leave out, together with their own
       * subtrees. Datasets do publish inverted edges (e.g. "base -> odom"
       * instead of "odom -> base"), which would otherwise drag a whole
       * unrelated, far-away subtree into the robot's own tree. */
      std::string tf_tree_exclude_frames;

      // --- Ground grid ---
      bool show_ground_grid = true;
      float ground_grid_spacing = 5.0f;

      // --- Trajectory ---
      bool show_trajectory = true;
      std::vector<float> trajectory_rgba = {0.1f, 0.1f, 0.1f, 1.0f};

      // --- Current scan observation ---
      bool show_current_observation = false;  // Show the incoming raw lidar scan observation
      float current_observation_point_size = 3.0f;
      mrpt::img::TColormap current_observation_colormap = mrpt::img::TColormap::cmJET;
      /// Can be any pointcloud field name. Will change to "z" for simple XYZ clouds.
      std::string current_observation_color_by_field = "intensity";

      // --- Deskewed decaying scans ---
      /// Show a sliding window of decaying past observations to visualize a "dense local map"
      bool show_last_deskewed_observations_decay = true;
      double observations_decay_seconds = 5.0;
      float observations_initial_alpha = 0.10f;
      float last_deskewed_observations_point_size = 1.0f;
      mrpt::img::TColormap last_deskewed_observations_colormap = mrpt::img::TColormap::cmJET;
      /// Can be any pointcloud field name. Will change to "z" for simple XYZ clouds.
      std::string last_deskewed_observations_color_by_field = "intensity";

      // --- Local map ---
      /// Show the (decimated) underlying local map used to register observations
      /// to (less dense than `show_last_deskewed_observations_decay`).
      bool show_localmap = false;
      /// Layers of the local map not to be drawn, separated by commas. Drawing one
      /// copies it, while the map cannot be updated.
      std::string local_map_hidden_layers;
      float local_map_point_size = 3.0f;
      bool local_map_render_voxelmap_free_space = false;
      /// Hide points seen from behind (local map, current and deskewed
      /// observations), using their normal_{x,y,z} or, otherwise,
      /// view_{x,y,z} point fields.
      bool hide_back_facing_points = false;
      /// Max angle (deg) between a point direction and the direction towards
      /// the camera for it to be visible, for normals and view vectors.
      float back_facing_max_angle_normals_deg = 90.0f;
      float back_facing_max_angle_view_deg = 100.0f;

      mrpt::img::TColormap local_map_colormap = mrpt::img::TColormap::cmJET;
      /// Can be any pointcloud field name. Will change to "z" for simple XYZ clouds.
      std::string local_map_colormap_color_by_field = "intensity";

      /// Fraction of points at each end of the colored field (e.g. intensity,
      /// z) left out of the colormap range, in the local map and the
      /// observation clouds: a few outliers (retroreflectors, tree tops)
      /// would otherwise squeeze almost all points into one color. 0: full range.
      float colormap_outliers_percentile = 0.05f;
      /// Fixed colormap limits for the local map (e.g. a z range). If both are
      /// set (min < max), they replace the automatic range above.
      std::optional<float> local_map_colormap_min, local_map_colormap_max;

      /// If show_localmap==true, how many frames to wait to update the visualization of the
      /// map, which is a costly operation.
      int map_update_decimation = 10;

      /// Draw the local map in a 3D view of its own (a separate window, if
      /// the visualizer has them), in this odometry's own frame, instead of
      /// in the main view: with the vehicle and the last scan, and after each
      /// local map rebuild (see MapUpdateOptions::rebuild_on_corrections)
      /// the map as it was before it, tinted.
      bool local_map_view = false;
      /// In that view, show the local map before the last rebuild.
      bool local_map_view_show_before_rebuild = true;

      bool gui_subwindow_starts_hidden = false;

      // --- Tab visibility ---
      bool show_tab_status = true;
      bool show_tab_control = true;
      bool show_tab_view = true;

      // --- camera control ---
      bool camera_follows_vehicle = true;
      bool camera_rotates_with_vehicle = false;
      bool camera_orthographic = false;
      bool show_gravity_align_vector = false;

      /// If true (and a movable-frame-capable visualizer is present), all 3D
      /// objects are drawn as children of a movable scene frame node named
      /// `publish_reference_frame` instead of the viewport root. A central
      /// backend such as mola_mapper_3d then repositions that frame as it
      /// estimates `T_map_to_{odom}`, so this odometry's dense clouds / local
      /// map stay correctly placed in {map} without being re-rendered. When no
      /// such backend is present the frame stays at the identity pose, so the
      /// behavior is identical to drawing at the root (standalone runs).
      bool render_in_movable_frame = true;

      /** If not empty, an optional 3D model (.DAE, etc) to load for
       * visualizing the robot/vehicle pose */
      struct ModelPart
      {
        std::string file;
        mrpt::math::TPose3D tf;  /// Optional 3D model offset/rotation
        double scale = 1.0;
      };
      std::vector<ModelPart> model;

      void initialize(const Yaml & c);

    private:
      void initializeModelPart(const Yaml & c);
    };
    Visualization visualization;

    // Adaptive threshold method based purely on ICP quality
    struct AdaptiveThreshold
    {
      bool enabled = true;
      double initial_sigma = 0.5;    // Units: [m]
      double maximum_sigma = 3.0;    // Units: [m]
      double min_motion = 0.10;      // Units: [m]
      double max_sigma_step = 0.05;  // Units: [m]
      double kp = 5.0;
      double alpha = 0.99;
      double icp_quality_controller_setpoint = 0.85;  // Range: [0,1]

      // Sustained-failure recovery (opt-in).
      // Updates sigma on good ICP, so a streak of bad ICPs
      // freezes sigma at its last (typically small) value. With a small
      // matcher window the system cannot recover from a perturbation that
      // exceeds 2*sigma. When enabled, sigma is multiplicatively grown
      // toward maximum_sigma after recover_after_n_bad consecutive failures.
      bool recover_on_sustained_failure = false;
      int recover_after_n_bad = 5;
      double recover_growth_factor = 1.5;

      void initialize(const Yaml & c);
    };
    AdaptiveThreshold adaptive_threshold;

    /** Thresholds for REP-107 diagnostics levels. */
    struct Diagnostics
    {
      double icp_quality_warn = 0.30;
      double icp_quality_error = 0.10;

      /// Input considered stale if no observation received for this many seconds
      double input_stale_sec = 3.0;

      /// Fatal-level staleness (no data for this many seconds)
      double input_error_sec = 5.0;

      /// Warn when dropped-frames ratio exceeds this value
      double dropped_ratio_warn = 0.20;
      double dropped_ratio_error = 0.50;

      /// Warn when average process time exceeds this fraction of sensor period
      double timing_utilization_warn = 0.80;

      void initialize(const Yaml & c);
    };
    Diagnostics diagnostics;

    /** Optional learned registration covariance: a model trained offline
     *  (mp2p_icp::LearnedCovarianceEstimator) predicts the covariance of each
     *  accepted registration, on a worker thread. The state estimator gets
     *  the pose at once and the covariance when it is ready, through
     *  NavStateFilter::fuse_pose_deferred(); the solver's own covariance is
     *  what it gets if no learned one can be computed. */
    struct LearnedCovariance
    {
      /// Model file; empty disables the feature.
      std::string model_file;

      /// Observation layer with the full-resolution, de-skewed scan.
      std::string scan_layer = "deskewed";

      /// Past scans forming the reference cloud of the feature evaluator.
      /// Must match the model's training.
      uint32_t window_scans = 25;

      /// Context labels the model was trained with (framework_name, sensor,
      /// mode); unknown ones contribute nothing.
      std::map<std::string, std::string> context = {
        {"framework_name", "mp2p_gicp"}, {"mode", "s2m"}};

      bool enabled() const { return !model_file.empty(); }

      void initialize(const Yaml & c);
    };
    LearnedCovariance learned_covariance;

    /** ICP parameters for the case of having, or not, a good velocity
         * model that works a good prior. Each entry in the vector is an
         * "ICP stage", to be run as a sequence of coarser to finer detail
         */
    struct ICP_case
    {
      mp2p_icp::ICP::Ptr icp;
      mp2p_icp::Parameters icp_parameters;
    };

    std::map<AlignKind, ICP_case> icp;

    // === SIMPLEMAP GENERATION ====
    /** Keyframe-creation policy for the SIMPLEMAP, which is also the one
         * pushed to a mola::SharedKeyframeMap sink (the central mapper's
         * keyframe backbone). Same shared policy as MapUpdateOptions, but
         * tuned independently: unlike the local map, this one feeds loop
         * closure, so it is the one that usually wants
         * `nearby_keyframe_time_window` enabled.
         */
    struct SimpleMapOptions : public mola::KeyframeDecisionOptions
    {
      bool generate = false;

      /** If not empty, the final simple map will be dumped to a file at
             * destruction time */
      std::string save_final_map_to_file;

      /** If enabled, all frames are stored in the simplemap, but
             * non-keyframes will be without associated observations. */
      bool add_non_keyframes_too = false;

      /** If !=0, storing the latest GNSS observation together with the
             * Lidar observation in the simplemap CSensoryFrame (SF)
             * ("keyframe") will be enabled. This parameter sets the maximum age
             * in seconds for a GNSS (GPS) observation to be considered valid to
             * be stored in the SF.
             */
      double save_gnss_max_age = 1.0;  // [s]

      /** Same as `save_gnss_max_age`, for the IMU: the IMU observation
        * closest in time to the keyframe is stored in the simplemap
        * CSensoryFrame, and this is the maximum age (seconds) for which
        * one is still considered valid.
        *
        * Only the IMU *absolute attitude* observes the map azimuth
        * independently of GNSS, and it is the simplemap, not the live
        * run, that offline tools such as `mola-sm-georeferencing` see.
        * Without it, the georeferenced yaw rests entirely on the GNSS
        * position spread, which is ill-conditioned for short or noisy
        * trajectories. The stored observation is a few hundred bytes
        * next to a keyframe's point cloud.
        */
      double save_imu_max_age = 0.1;  // [s]

      /** Observations of other sensors (e.g. camera images) to store in
       *  each keyframe, with the same "closest in time" rule as GNSS and IMU
       *  above, among the observations received by the time the keyframe is
       *  created (mola_mapper and mola-sm-attach-from-rosbag1/2, which can wait
       *  for later ones, attach more). One entry per sensor or group of
       *  sensors: a regex matching several cameras stores one image of each
       *  in every keyframe. YAML:
       *  \code
       *  attach_observations:
       *    - sensor_label: 'camera_left'  # regex; empty: entry ignored
       *      max_age: 0.5                 # [s]
       *      attach_once: true            # never the same one in two keyframes
       *      queue_max_size: 10
       *  \endcode
       */
      struct AttachedObservation
      {
        std::string sensor_label;
        double max_age = 0.5;  // [s]
        bool attach_once = true;
        uint32_t queue_max_size = 10;
      };
      std::vector<AttachedObservation> attach_observations;

      /** How images (CObservationImage) stored in keyframes are saved: "jpg"
       *  or "png" files in the `<map>_Images/` directory next to
       *  `save_final_map_to_file`, or "inline" (pixels inside the
       *  .simplemap). Files are written as keyframes are created, only if
       *  save_final_map_to_file is set; else images stay inline. Images that
       *  are already files, or not 8-bit, are stored as they are. */
      std::string image_format = "jpg";

      /// Quality [1-100] of "jpg" keyframe images.
      int jpeg_quality = 95;

      /** If enabled, a directory will be create alongside the .simplemap
             *  and pointclouds will be externally serialized there, for much
             * faster loading and processing of simplemaps.
             */
      bool generate_lazy_load_scan_files = false;

      /** If non-empty, the simple map will be loaded from the given
             * `*.simplemap` file instead of generating it from scratch. This
             * can be used for multi-session SLAM, or for localization-only.
             */
      std::string load_existing_simple_map;

      /** If enabled, saved keyframes will contain an additional 'deskewed' observation with the motion-compensated cloud. */
      bool save_deskewed_scans = false;

      void initialize(const Yaml & c, Parameters & parent);
    };

    SimpleMapOptions simplemap;

    // === INPUT QUEUE ====
    /** When a new scan arrives while the worker is still busy, the default is to
     *  keep only the freshest one. That is the right behavior on a robot, where
     *  a stale scan is worth less than keeping up with the world, and the wrong
     *  one for an offline batch run, whose whole point is that every scan gets
     *  processed and the result is reproducible: how many scans are dropped then
     *  depends on the replay rate and on whatever else the machine happens to be
     *  doing, so two runs over the same data are not comparable.
     *
     *  Setting this to false makes the producer block until the worker is free,
     *  instead of the queue evicting the older scan. The replay is then lossless
     *  at any replay rate. Nothing else changes: the pipeline itself is
     *  untouched, and the run simply takes as long as it takes.
     */
    bool drop_stale_scans = true;

    // === OUTPUT TRAJECTORY ====
    struct TrajectoryOutputOptions
    {
      bool save_to_file = false;

      /** If save_to_file==true, the final estimated trajectory will be
             * dumped to a file at destruction time */
      std::string output_file = "output.txt";

      void initialize(const Yaml & c);
    };

    TrajectoryOutputOptions estimated_trajectory;

    // === TRACE LOG GENERATION ====
    struct TraceOutputOptions
    {
      bool save_to_file = false;

      /** If save_to_file==true, all internal variables will be saved to a
             * csv file */
      std::string output_file = "mola-lo-traces.csv";

      void initialize(const Yaml & c);
    };

    TraceOutputOptions debug_traces;

    struct InitialLocalizationOptions
    {
      InitialLocalizationOptions() = default;

      InitLocalization method = InitLocalization::FixedPose;

      mrpt::math::TPose3D fixed_initial_pose;
      std::optional<mrpt::math::CMatrixDouble66> initial_pose_cov;

      // Right after a re-localization, do not update the pose state estimator for a few iterations
      uint32_t additional_uncertainty_after_reloc_how_many_timesteps = 5;

      // Right after a re-localization (or initial localization), also do not
      // update the local map nor the simplemap for this many timesteps.
      // 0 (default) disables this and preserves pre-existing behavior:
      // map updates are independent of the re-localization recovery window.
      // Shares the same recovery-window counter as
      // additional_uncertainty_after_reloc_how_many_timesteps (the window
      // becomes the max of the two when both are set).
      uint32_t additional_map_freeze_after_reloc_how_many_timesteps = 0;

      /// Seconds of accelerometer data to average while stationary to estimate Pitch & Roll.
      /// This is the knob that actually determines accuracy: the error is dominated by platform
      /// motion during the window, not by sensor noise, so what matters is the DURATION and not
      /// how many samples the sensor happens to deliver in it.
      double imu_initial_calibration_window_seconds = 1.0;

      /// Minimum number of samples inside the window above. A sanity floor to reject a
      /// degenerate handful of samples; it is not what sets the averaging time.
      uint32_t imu_initial_calibration_min_samples = 20;

      /// Maximum RMS angular dispersion [deg] of the accelerometer directions in the window for
      /// it to be accepted as measuring gravity. While it is exceeded, initialization is
      /// deferred and retried with a fresher window, instead of freezing an attitude taken while
      /// the platform was being jostled. 0 disables the gate.
      double imu_initial_calibration_max_dispersion_deg = 1.5;

      /// How long [s] the dispersion gate above may defer initialization before accepting the
      /// most recent window anyway, so a permanently dynamic start still initializes.
      /// Measured in sensor time from the first IMU sample fed to the initial calibrator. LiDAR
      /// scans are dropped while initialization is deferred, so this also bounds the trajectory
      /// lost on a start where no window passes the gate.
      /// 0 waits indefinitely for a quiet window.
      double imu_initial_calibration_dispersion_timeout = 3.0;

      /// If no IMU sample arrives within this long [s, in sensor time from the first LiDAR
      /// scan], give up on the initial Pitch & Roll and start at `fixed_initial_pose`, as
      /// InitLocalization::FixedPose does. 0 (default) waits for the IMU indefinitely.
      double imu_initial_calibration_no_imu_timeout = 0;

      /// InitLocalization::Auto: how long [s, in sensor time from the first LiDAR scan] to wait
      /// for the first IMU reading before deciding that there is none. The scans received
      /// meanwhile are kept, and processed once that is decided.
      double auto_wait_for_imu = 1.0;

      /// After the initial pitch & roll were taken from the IMU, measure over this many seconds
      /// of odometry how tilted the map frame came out (see mola::InitialLevelCheck): the
      /// accelerometer average is also tilted by any acceleration of the platform during it,
      /// which its dispersion does not reveal when the acceleration is steady. 0 disables it.
      double imu_initial_calibration_check_seconds = 3.0;

      /// Minimum tilt [deg] found by that check for the map frame to be re-leveled, once and
      /// about its origin (a gauge change, as map_gravity.relevel_map_frame does). Below it the
      /// map frame is left as it is.
      double imu_initial_calibration_check_min_tilt_deg = 1.0;

      /// DEPRECATED, use imu_initial_calibration_window_seconds instead.
      /// Number of IMU (accelerometer) samples to accumulate to estimate Pitch & Roll. Couples
      /// the averaging time to the sensor rate, and cannot be satisfied at all by a low-rate IMU
      /// if the samples do not fit within imu_initial_calibration_max_age. Only honored when it
      /// is set in the YAML and imu_initial_calibration_window_seconds is not.
      uint32_t imu_initial_calibration_sample_count = 50;

      /// Maximum time span (in seconds) for the "imu_initial_calibration_sample_count" IMU
      /// samples. Only used by that deprecated path: in time-window mode the buffer horizon is
      /// the window itself.
      double imu_initial_calibration_max_age = 0.75;

      /// Set by initialize() when only the deprecated sample-count parameter is present in the
      /// YAML, in which case the legacy readiness rule is preserved as-is.
      bool imu_initial_calibration_legacy_mode = false;

      /// If provided by the IMU, prefer gravity-aligned orientation from the sensor instead of accelerometer data.
      bool use_imu_orientation = true;

      /// Maximum position sigma (m) to accept state estimator as converged
      /// Used when method == FromStateEstimator
      double from_state_estimator_max_position_sigma = 0.5;  // [m]

      /// Maximum orientation sigma (deg) to accept state estimator as converged
      /// Used when method == FromStateEstimator
      double from_state_estimator_max_orientation_sigma_deg = 3.0;  // [deg]

      /// Timeout (seconds) waiting for state estimator to converge
      /// If <=0, wait indefinitely
      double from_state_estimator_timeout = 60.0;  // [s]

      /// Used when method == FromStateEstimator. A state estimator pose may be
      /// too uncertain for ICP to converge from it (e.g. plain GNSS, or no
      /// heading at all). Then, search for the pose in the map around it, and
      /// only accept an unambiguous match.
      /// Intended for starting with the vehicle still: a search may take
      /// seconds, the scans arriving meanwhile are dropped, and the found pose
      /// is taken as the pose at the end of the search.
      struct GlobalSearch
      {
        bool enabled = false;

        /// The state estimator pose is used directly if its uncertainty
        /// region (sigma_factor sigmas) fits inside ICP's convergence basin:
        double icp_basin_xy = 0.5;        //!< half-width [m]
        double icp_basin_yaw_deg = 10.0;  //!< half-width [deg]
        double sigma_factor = 3.0;

        /// Half-width of the searched XY region: sigma_factor sigmas, within
        /// these limits. The minimum covers biases the estimator doesn't
        /// model (e.g. GNSS multipath).
        double min_half_width_xy = 0.0;   // [m]
        double max_half_width_xy = 20.0;  // [m]

        /// Minimum half-width of the searched yaw range. It covers the bias of
        /// a heading source that the estimator takes as independent readings
        /// (e.g. a magnetometer), whose sigma shrinks over time. 0: none.
        double min_half_width_yaw_deg = 0.0;  // [deg]

        /// While searching, accept state estimator poses up to this position
        /// sigma, instead of from_state_estimator_max_position_sigma. Its
        /// orientation sigma is not checked: yaw is searched if needed.
        double max_position_sigma = 5.0;  // [m]

        /// Spacing of the initial guesses
        double resolution_xy = 1.0;        // [m]
        double resolution_yaw_deg = 30.0;  // [deg]

        /// A search with more initial guesses than this (one ICP each) is
        /// not run, but retried later, when the state estimator may be less
        /// uncertain: a search can not be interrupted by new scans.
        int max_initial_guesses = 5000;

        /// The z of the prior (e.g. a GNSS altitude, often meters off) is
        /// replaced by the one that puts the ground of the scan, below the
        /// vehicle, on the ground of the map, below the prior (x,y): the
        /// lowest points within this horizontal radius. 0: keep the prior z.
        double z_from_map_radius = 5.0;  // [m]

        /// Value of ADAPTIVE_THRESHOLD_SIGMA for the ICP runs of the search
        /// (which use the "icp_settings_without_vel" pipeline)
        double icp_threshold = 1.0;  // [m]

        /// The best result of each pose hypothesis is refined with a
        /// stricter ICP (this ADAPTIVE_THRESHOLD_SIGMA), whose quality tells
        /// nearby hypotheses apart
        double refine_icp_threshold = 0.2;  // [m]

        /// ICP results below this quality are discarded
        double min_quality = 0.5;

        /// Results closer than this are the same pose hypothesis (mode)
        double same_mode_max_distance = 1.0;  // [m]
        double same_mode_max_yaw_deg = 15.0;  // [deg]

        /// The best mode must beat any other one by this quality margin
        double min_quality_margin = 0.1;

        /// After an ambiguous or failed search, wait this long (sensor time) to try again
        double retry_period = 2.0;  // [s]

        /// Odometry source (CObservationRobotPose or CObservationOdometry,
        /// exact sensor label) whose planar motion between the searched scan
        /// and the end of the search is added to the found pose, for a vehicle
        /// that moves while a long search runs. It must be a relative source
        /// such as wheel odometry: the state estimator pose is no good, since
        /// before localization it follows the absolute inputs (e.g. GNSS),
        /// whose noise would be taken as motion. Empty (default) or "none":
        /// the vehicle is assumed still during the search.
        std::string motion_odometry_sensor_label;

        /// Also search for the pose of a scan that comes after a gap in the
        /// scans, if the state estimator has no usable prediction for it (e.g.
        /// all the sensors stopped, or for longer than it can predict): in the
        /// local map, around the last pose. The result is only the start of
        /// the regular registration of that scan. The motion of the state
        /// estimator starts again there. It does not depend on `enabled` above.
        bool after_gap = false;

        /// Gaps shorter than this are not searched
        double after_gap_min_time = 0.3;  // [s]

        /// What the platform can do in the gap, for the size of the region:
        /// yaw rate (not used if the gyroscope measured the rotation), and
        /// change of speed (mean over the gap)
        double after_gap_max_yaw_rate_deg = 60.0;  // [deg/s]
        double after_gap_speed_change = 1.0;       // [m/s]

        /// A larger region is not searched, and the registration starts at
        /// the last pose, as without this option
        double after_gap_max_half_width_xy = 50.0;  // [m]

        void initialize(const Yaml & c);
      };
      GlobalSearch global_search;

      void initialize(const Yaml & c);
    };

    InitialLocalizationOptions initial_localization;

    struct ObservationValidityChecks
    {
      ObservationValidityChecks() = default;

      bool enabled = false;
      std::string check_layer_name = "raw";
      uint32_t minimum_point_count = 1000;

      void initialize(const Yaml & c);
    };

    ObservationValidityChecks observation_validity_checks;

    /// Online estimation of gravity in the map frame. Older versions also had
    /// an IMU verticality constraint in the registration here (`enabled`,
    /// `sigma_deg`, ...): those keys are ignored with a warning.
    struct IMUGravityCorrection
    {
      /// Estimate the map-frame gravity direction online with
      /// mola::imu::MapGravityEstimator, which solves for gravity in the map
      /// frame (plus IMU biases) from preintegrated IMU and this odometry's own
      /// relative attitudes and velocities, so platform acceleration cancels and
      /// no quasi-static window is needed. Its estimate is logged and, with
      /// `relevel_map_frame`, used once to level the map frame.
      struct MapGravity
      {
        bool enabled = false;

        /// Run a solve() every N closed intervals (a solve is a small
        /// Gauss-Newton over the window, but not free).
        uint32_t solve_every_n = 5;

        /// Minimum wall-clock span [s] of one interval. Gravity is recovered as
        /// (v_to - v_from - R_from*dV)/dt, so a velocity error eps shows up as
        /// a gravity error eps/dt: closing an interval every scan (dt ~ 0.1 s)
        /// turns a 0.1 m/s velocity error into ~6 deg of apparent tilt.
        double min_interval_seconds = 1.0;

        /// Run the estimator and log its result, but never re-level the map
        /// frame with it, so the trajectory comes out identical to a run with
        /// `enabled: false` and the estimate can be scored against ground truth.
        bool log_only = false;

        /// Rotate the MAP FRAME itself, once, so that it becomes
        /// gravity-aligned. The map frame is the initial body frame, so on a
        /// platform that starts tilted the whole map leans by that tilt for the
        /// rest of the run.
        ///
        /// This is a GAUGE change, not a state update: the local map, the
        /// simplemap, the trajectory, the state estimator and the published
        /// `odom` frame are all rotated together about the map origin, so
        /// every relative quantity is preserved exactly. It happens at most
        /// once per session, and never after a map has been loaded or
        /// geo-referenced.
        ///
        /// Off by default: it changes the frame every product of the run is
        /// expressed in.
        bool relevel_map_frame = false;

        /// Number of intervals the estimator must hold before its estimate is
        /// used to re-level the map frame. Deliberately NOT the estimator's own
        /// `min_intervals_for_convergence`: for leveling the map once, the
        /// estimate is at its best at the FIRST solve and slowly degrades
        /// afterwards, so waiting is harmful. The default corresponds to that
        /// first solve under the shipped `solve_every_n`.
        uint32_t relevel_min_intervals = 5;

        /// Minimum estimated tilt [deg] for the re-level to be worth doing.
        /// Mandatory, and not a formality: the estimate carries an error of its
        /// own, so correcting a map frame that is already level replaces a
        /// small error with a larger one.
        ///
        /// The gate is applied to the ESTIMATE, but the quantity that has to be
        /// large is the TRUE tilt, and the two differ by that same error. So
        /// the threshold is set at about twice the measured p90 error of the
        /// estimate at its firing point, not at one times it. Below the
        /// threshold the correction is permanently stood down (and logged),
        /// rather than retried later.
        double relevel_min_tilt_deg = 3.0;

        /// Options forwarded verbatim to mola::imu::MapGravityEstimator, so its
        /// parameters do not have to be mirrored here. Note that its own
        /// defaults are tuned for a different use: `window_size` in particular
        /// wants to be much larger here (100+ rather than 20), since the whole
        /// point is that verticality information accumulates.
        mrpt::containers::yaml estimator_params;

        void initialize(const Yaml & c);
      };

      MapGravity map_gravity;

      void initialize(const Yaml & c);
    };

    IMUGravityCorrection imu_gravity_correction;

    bool start_active = true;

    /** Under overload, incoming scans are processed with a "drop stale, keep
     *  freshest" policy: the single worker thread always advances to the newest
     *  ready scan, dropping older ones, so latency stays near one processing
     *  period regardless of this value. This parameter only bounds the auxiliary
     *  wait list used while a scan waits for its IMU data (IMU de-skew pipelines):
     *  if IMU delivery lags, no more than this many scans are kept waiting before
     *  the oldest are dropped. */
    uint32_t max_lidar_queue_before_drop = 15;

    /** How long [s] a LiDAR scan may be held waiting for the IMU data covering
     *  its time span before it is processed without it. Measured in *sensor*
     *  time: the newest timestamp received on any input, not the wall clock,
     *  so a given input always yields the same trajectory whatever the machine
     *  load, offline or online.
     *
     *  Without this bound, an IMU that stops mid-run stalls the odometry
     *  permanently, since the scans behind it never become ready. With it, the
     *  odometry degrades to LiDAR-only after the timeout and recovers by itself
     *  when IMU data comes back. Set to 0 to disable and wait indefinitely. */
    double max_time_to_wait_for_imu = 0.5;

    uint32_t gnss_queue_max_size = 100;

    uint32_t imu_queue_max_size = 500;

    ///  Minimum inverse covariance in (X,Y,Z) for a valid motion model
    double min_motion_model_xyz_cov_inv = 1.0;

    /** [m/s^2] Plausibility margin for the state estimator's prediction. The
     * IMU accelerations between two scans, rotated with the odometry attitude
     * and without gravity, give the velocity change of the vehicle. If the
     * predicted speed changes by more than that, plus this margin times the
     * interval, the prediction is not used and the estimator is reset. A
     * reset also discards what a healthy estimator knows, so the margin is
     * wide. Needs an IMU; 0 disables the check. */
    double motion_model_max_extra_acceleration = 50.0;

    /** [m/s] A state estimator prediction faster than this, or whose pose is
     * farther from the last pose than this speed allows, is never used, not
     * even while the estimator settles after a start or reset; the estimator
     * is reset. 0 disables it. */
    double motion_model_max_speed = 100.0;

    /** Recovery from a stall: registration failed and the state estimator gave
     * no usable prediction, so the pose cannot move. After `after_n_scans` such
     * consecutive scans, the local map restarts at the last registered pose
     * (the last good ICP, or the start of the map) and the state estimator is
     * reset, so registration resumes. Never applied to a loaded
     * map or with local map updates disabled. */
    struct StallRecovery
    {
      bool enabled = true;
      uint32_t after_n_scans = 5;

      /** If true (default), the local map restarts at the last output pose
       * instead of the last registered one. That pose may come from
       * predictions: it helps when registration was lost while the predictions
       * stayed plausible (they carry the motion made meanwhile), and it hurts if
       * they ran away. */
      bool restart_at_last_pose = true;

      void initialize(const Yaml & cfg);
    };
    StallRecovery stall_recovery;

    /** ICP pose prior rotation from the gyroscope: the last registered pose
     * rotated by the gyroscope rotation since then, with sigma `sigma_deg` plus
     * `sigma_deg_per_s` times the interval (gyroscope bias). It replaces the
     * rotation part of the motion-model prior, whose information is the
     * absolute uncertainty of the predicted pose (a tie-breaker against the
     * pairings). This relative one constrains the rotations the scene does not
     * (e.g. yaw with few distinctive structures in view, where ICP slides and
     * the slide enters the local map), while the pairings still win where the
     * scene is well conditioned. Needs an IMU with angular velocity; off by
     * default. */
    struct GyroRotationPrior
    {
      bool enabled = false;
      double sigma_deg = 0.05;
      double sigma_deg_per_s = 0.5;
      /// [s] A larger gap between gyroscope readings restarts the integration.
      double max_reading_gap = 0.1;
      /// [s] Longest interval since the last registered pose to use it.
      double max_interval = 2.0;
      /// Check that the LiDAR and the gyroscope share a clock (GyroClockCheck.h):
      /// if not, the prior is not used. Until it is known, it is only used where
      /// the delay between both does not matter: at rest or in a steady turn.
      bool check_clock = true;
      /// [s] Largest delay between both taken as a shared clock.
      double max_clock_delay = 0.025;
      /// [deg] A registration that turns, since the last one, this much more than
      /// the fastest reading around those instants allows is refused, whatever
      /// its quality (0: off). Not used once its clock is found to be wrong.
      double max_excess_rotation_deg = 0;

      void initialize(const Yaml & cfg);
    };
    GyroRotationPrior gyro_rotation_prior;

    /** Optional replacement for the covariance of the ICP prior. By default it
     *  is the state estimator's prediction covariance. Enabled, it is built
     *  from the running statistics of the prior-free innovation instead (see
     *  PriorInnovation.h): the registration the pairings alone would give
     *  relative to the prediction, per axis of the solver tangent, as a rate
     *  per squared second. Unlike residuals of the solution itself, these do
     *  not shrink when the prior pulls the solution toward the prediction, so
     *  the prior strength does not depend on the scale of the registration
     *  covariance. Off by default. */
    struct PriorCovFromInnovation
    {
      bool enabled = false;
      /// Add the last registration covariance, carried to the prediction.
      bool keep_anchor = false;
      /// [s] Time constant of the running mean of the squared rates.
      double time_constant = 10.0;
      /// Innovations collected (their per-axis median seeds the mean) before use.
      uint32_t min_samples = 10;
      /// [m], [rad] Flat sigmas added to the translation and rotation blocks.
      double sigma_floor_lin = 0.02;
      double sigma_floor_ang = 0.005;

      void initialize(const Yaml & cfg);
    };
    PriorCovFromInnovation prior_cov_from_innovation;

    /** When publishing pose updates, the reference frame for both, estimated robot poses, and the local map.*/
    std::string publish_reference_frame = "odom";

    /** Name of the frame of the LiDAR poses for the state estimator. If empty (default),
         * `publish_reference_frame`. A smoother takes poses in its own reference frame as absolute
         * ones, and those in any other frame as an odometry, i.e. by their increments. With
         * `publish_reference_frame` equal to the former, another name here makes the estimator
         * take them as the odometry that they are, without changing what is published.
         */
    std::string state_estimator_frame;

    /// The frame of the LiDAR poses for the state estimator.
    [[nodiscard]] const std::string & frameForStateEstimator() const
    {
      return state_estimator_frame.empty() ? publish_reference_frame : state_estimator_frame;
    }

    /** When publishing pose updates, the vehicle frame name.*/
    std::string publish_vehicle_frame = "base_link";

    /* If enabled, deskewed scans will be published (so, they will be available as ROS2 messages), mostly for visualization.
   * This may slow-down the system, so it is disabled by default. */
    bool publish_deskewed_scans = false;
  };

  /** Algorithm parameters */
  Parameters params_;

  /** True while a LiDAR scan is queued or being processed. Scans held back
   *  waiting for IMU data do not count: see flushPendingLidarScans(). */
#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
  bool isBusy() const override;

  /** No more input will come: processes the scans held back waiting for IMU
   *  data (flushPendingLidarScans()). */
  void onEndOfInput() override;
#else
  bool isBusy() const;
#endif

  /** Thrown by input checks. The offending observation is dropped with a
   *  throttled error, instead of being a fatal error that stops the odometry.
   *  Only for checks done before any state has been modified.
   */
  class InvalidInputError : public std::runtime_error
  {
  public:
    using std::runtime_error::runtime_error;
  };

  /** Number of observations dropped as invalid input since construction.
   *  Multi-thread safe to call. */
  std::size_t invalidInputCount() const { return invalid_input_count_.load(); }

  /** Drains the worker thread pools and saves the simplemap/trajectory/local
   *  map to disk, if so configured. Idempotent: safe to call from onQuit()
   *  and then again from the destructor.
   *
   *  Must run to completion (and thus stop calling back into other modules,
   *  e.g. via VizInterface or BridgeROS2's TF broadcaster) before any other
   *  module of the running MOLA system is destroyed. onQuit() is invoked by
   *  MolaLauncherApp for that exact purpose, before any module destructor
   *  runs.
   */
  void shutdownCleanup();
  std::atomic_bool shutdown_cleanup_done_{false};

  bool isActive() const;
  void setActive(bool active);

  /** True once an unexpected exception has stopped the processing of new
   *  observations (they are discarded from then on). Multi-thread safe. */
  bool hasFatalError() const;

  /** Returns a copy of the estimated trajectory, with timestamps for each
     * lidar observation.
     * Multi-thread safe to call.
     */
  mrpt::poses::CPose3DInterpolator estimatedTrajectory() const;

  /** Timestamp of the newest pose in estimatedTrajectory(), or std::nullopt
   *  if it is still empty. Multi-thread safe to call; it copies nothing else.
   */
  std::optional<mrpt::Clock::time_point> newestTrajectoryStamp() const;

  /** Returns the last estimated kinematic state: pose of the vehicle in the LiDAR odometry
   *  frame, and its estimated local (body-frame) twist vector.
   *  It does not wait for a scan being processed: it returns the state as of the last processed one.
   *  It will return std::nullopt if pose information is not available yet, e.g. still initializing.
   */
  std::optional<std::tuple<mrpt::poses::CPose3DPDFGaussian, mrpt::math::TTwist3D>>
  lastEstimatedState() const;

  /** Number of local map rebuilds from the corrected keyframes of a
   *  mola::LocalMapCorrectionSource (see MapUpdateOptions::rebuild_on_corrections). */
  [[nodiscard]] std::size_t localMapRebuildCount() const { return local_map_rebuilds_.load(); }

  /** Returns the ICP quality (range: [0,1]) of the last registered scan. Only valid if lastEstimatedState() returns non-empty. */
  double lastIcpQuality() const;

  /** Returns a copy of the estimated simplemap.
     * Multi-thread safe to call.
     */
  mrpt::maps::CSimpleMap reconstructedMap() const;

  /** Called by the odometry worker, under its state lock, for every keyframe
   *  inserted into the local map (not for the scans an optional
   *  `insert_observation_between_keyframes` list adds to some of its layers
   *  in between), once that scan is done (local map and
   *  simplemap updated): the scan's reference time, the vehicle pose, the
   *  scan's whole cloud in the vehicle frame, and whether that cloud is
   *  de-skewed (false when the pipeline has no early de-skew, e.g. twist
   *  optimization without an IMU: the raw cloud is passed then).
   *  For consumers of the registered scans, e.g. WallUpReader. Keep it quick
   *  (hold the cloud pointer, process it elsewhere) and do not call back into
   *  this object. Nothing in the odometry depends on it: an exception thrown
   *  by it is logged and ignored.
   */
  using LocalMapScanCallback = std::function<void(
    const mrpt::Clock::time_point &, const mrpt::poses::CPose3D &,
    const mrpt::maps::CPointsMap::ConstPtr &, bool)>;

  /** Sets, or clears with an empty function, the LocalMapScanCallback. */
  void setLocalMapScanCallback(LocalMapScanCallback cb);

  /** Whether the scans passed to the LocalMapScanCallback are de-skewed: the
   *  pipeline has an early de-skew stage that compensates motion, and runs it
   *  (not with twist optimization unless the de-skew uses the IMU). A
   *  property of the configuration, known after initialize().
   */
  [[nodiscard]] bool localMapScansAreDeskewed() const;

  void saveEstimatedTrajectoryToFile() const;
  void saveReconstructedMapToFile() const;
  void saveLocalMapToFile() const;

  /** Enqueue a custom user request, to be executed by the next spinOnce() or
     *  by the LiDAR worker before its next scan, whichever comes first.
     *
     *  This method is safe to be called from any other thread. The request
     *  itself runs without any lock held, possibly while the other of those two
     *  threads is processing a scan.
     */
  void enqueue_request(const std::function<void()> & userRequest);

  /** Like enqueue_request(), but the request runs with the internal state
     *  mutex held. Any request that writes params_ must use this one.
     *  The request must not call reset(), relocalize_*() or any other method
     *  that takes the state mutex itself.
     */
  void enqueue_locked_request(const std::function<void()> & userRequest);

  /** @} */

  /** @name Runtime visualization coloring overrides
     *  All setters are thread-safe: the change is applied under the state
     *  lock via a queued request (see enqueue_request()), so they may be
     *  called from any thread (e.g. a host GUI) at any time.
     *{ */

  /** Sets the colormap and color-by-field used to render the live deskewed
     *  scan streams (the incoming current observation and the decaying
     *  "dense local map" of past observations). Pass cmNONE as \a colormap to
     *  keep the point cloud's own RGB colors (no recoloring). */
  void setDeskewedColoring(mrpt::img::TColormap colormap, const std::string & colorByField);

  /** Sets the colormap and color-by-field used to render the local map cloud
     *  (e.g. cmGRAYSCALE for a grayscale global map). */
  void setLocalMapColoring(mrpt::img::TColormap colormap, const std::string & colorByField);

  /** Sets estimated-trajectory line visibility and, if \a rgba has size 4,
     *  its RGBA color (each component in [0,1]). Lets a host own the
     *  trajectory appearance instead of toggling the scene object externally. */
  void setTrajectoryVisualization(bool show, const std::vector<float> & rgba);

  /** Shows or hides the current-pose XYZ corner opengl object. Useful for a
     *  host using a first-person camera placed at the vehicle pose, where the
     *  corner would otherwise fill the whole view. */
  void setCurrentPoseCornerVisualization(bool show);

  /** @} */

  /** @name Virtual interface of Relocalization
     *{ */

  /** Re-localize near this pose, including uncertainty.
     *  \param[in] pose The pose, in the local map frame.
     *  There is no return value from this method.
     *
     *  Thread-safe: may be called from any thread. The actual work is
     *  dispatched asynchronously to the internal lidar worker thread via
     *  enqueue_request(), so this call does not block on state_mtx_ and
     *  cannot be involved in any deadlock with the main processing loop.
     */
  void relocalize_near_pose_pdf(const mrpt::poses::CPose3DPDFGaussian & p) override;

  /** Re-localize with the next incoming GNSS message.
     *  There is no return value from this method.
     *
     *  Thread-safe and non-blocking; see relocalize_near_pose_pdf() for details.
     */
  void relocalize_from_gnss() override;

  /** @} */

  /** @name Virtual interface of MapServer
     *{ */

  /** Loads a map from file(s) and sets it as active current map.
     * Different implementations may use one or more files to store map as
     * files.
     *
     *  \param[in] path File name(s) prefix for the map to load. Do not add file
     * extension.
     *
     *  Thread-safe: the load work is dispatched to the internal lidar worker
     *  thread via enqueue_request() and this call blocks on an std::future
     *  until the work completes. The caller holds no internal mutex while
     *  waiting, so it cannot contribute to deadlock with the processing loop.
     */
  MapServer::ReturnStatus map_load(const std::string & path) override;

  /** Saves a map from file(s) and sets it as active current map.
     * Different implementations may use one or more files to store map as
     * files.
     *
     *  \param[in] path File name(s) prefix for the map to save. Do not add file
     * extension.
     *
     *  Thread-safe; see map_load() for details on the async dispatch.
     */
  MapServer::ReturnStatus map_save(const std::string & path) override;

  /** @} */

protected:
  // See docs in base class.
  void onParameterUpdate(const mrpt::containers::yaml & names_values) override;
  void onExposeParameters();  // called after initialization

  void publishMetricMapGeoreferencingData();

private:
  struct ICP_Input
  {
    using Ptr = std::shared_ptr<ICP_Input>;

    mrpt::poses::CPose3D last_keyframe_pose;
    std::optional<mrpt::poses::CPose3DPDFGaussianInf> prior;
    id_t global_id = mola::INVALID_ID;
    id_t local_id = mola::INVALID_ID;
    double time_since_last_keyframe = 0;
    mp2p_icp::metric_map_t::Ptr global_pc, local_pc;
    mrpt::math::TPose3D init_guess_local_wrt_global;
    mp2p_icp::Parameters icp_params;
    AlignKind align_kind = AlignKind::RegularOdometry;
  };
  struct ICP_Output
  {
    ICP_Output() = default;

    mrpt::poses::CPose3DPDFGaussian found_pose_to_wrt_from;
    double goodness = .0;
    uint32_t icp_iterations = 0;
  };

  /** All variables that hold the algorithm state */
  struct MethodState
  {
    MethodState() = default;

    // ------ these flags are protected by state_flags_mtx_  ---------
    bool initialized = false;
    bool fatal_error = false;
    bool active = true;  //!< whether to process or ignore incoming sensors
    // ------ ^^^ end of these flags are protected ^^^^      ---------

    // ------ these vars are protected by is_busy_mtx_  ---------
    // worker_tasks_lidar is 1 while onLidar() is actively executing a scan, 0
    // otherwise (queued-but-not-yet-running scans are tracked separately, by
    // worker_lidar_.pendingTasks()).
    int worker_tasks_lidar = 0;
    // ------ ^^^ end of these flags are protected ^^^^      ---------

    // ------ these vars are protected by drop_stats_mtx_  ---------
    static constexpr std::size_t DROP_STATS_WINDOW_LENGTH = 128;
    std::array<bool, DROP_STATS_WINDOW_LENGTH> drop_frames_stats_good =
      create_array<DROP_STATS_WINDOW_LENGTH>(true);
    std::array<bool, DROP_STATS_WINDOW_LENGTH> drop_frames_stats_dropped =
      create_array<DROP_STATS_WINDOW_LENGTH>(false);
    std::size_t drop_frames_stats_next_index = 0;
    // ------ ^^^ end of these flags are protected ^^^^      ---------

    // All other fields are protected by state_mtx_, EXCEPT the ones marked
    // below as protected by imu_state_mtx_ (the IMU-derived state; see that
    // mutex's docs for the full list and the lock order).

    // will be true after the first incoming LiDAR frame and re-localization is enabled and run
    bool initial_localization_done = false;

    /// The method chosen by InitLocalization::Auto.
    std::optional<InitLocalization> auto_initial_localization;

    /// Whether any reading with both accelerometer and gyroscope has arrived.
    /// Protected by imu_state_mtx_.
    bool full_imu_reading_received = false;

    /// Whether the de-skew filters were already switched to the IMU method.
    bool deskew_switched_to_imu = false;

    /// Used for pitch & roll initialization.
    /// Protected by imu_state_mtx_.
    std::optional<mola::imu::ImuInitialCalibrator> imu_initializer;

    /// Check of the map frame's leveling, from the initialization from the IMU until it has
    /// imu_initial_calibration_check_seconds of odometry. Protected by imu_state_mtx_.
    std::optional<InitialLevelCheck> initial_level_check;

    /// Accumulates recent accelerometer readings and provides a smoothed
    /// pitch/roll estimate from the gravity direction, for the GUI.
    struct GravityEstimator
    {
      /// Number of samples kept and averaged, the minimum to show a direction
      /// (low enough for a low-rate IMU within the age limit), and the maximum
      /// age [s] of the samples used.
      static constexpr uint32_t AVERAGING_SAMPLES = 20;
      static constexpr uint32_t MIN_SAMPLES = 5;
      static constexpr double MAX_AGE_SECONDS = 2.0;

      struct TimestampedAcc
      {
        double timestamp = 0;
        std::array<double, 3> acc = {0, 0, 0};
      };

      mrpt::containers::circular_buffer<TimestampedAcc> acc_buffer{IMU_BUFFER_SIZE};
      mrpt::poses::CPose3D imu_sensor_pose;  ///< last known IMU extrinsics
      double imu_sensor_pose_timestamp = 0;  ///< timestamp of last sensor pose update

      void add(const mrpt::obs::CObservationIMU & imu, uint32_t max_samples);

      /// Returns estimated (pitch, roll) in radians from averaged
      /// accelerometer data in the vehicle frame, or nullopt if not enough data.
      /// max_age_seconds <= 0 means no age filtering.
      std::optional<std::pair<double, double>> estimatedPitchRoll(
        uint32_t required_samples, double max_age_seconds) const;
    };

    /// Protected by imu_state_mtx_.
    GravityEstimator gravity_estimator;

    /// Online estimate of gravity in the MAP frame (plus IMU biases), when
    /// `imu_gravity_correction.map_gravity.enabled`, and the map-frame re-level
    /// bookkeeping shared with the initial leveling check.
    struct MapGravityState
    {
      mola::imu::MapGravityEstimator estimator;
      mola::imu::ImuPreintegrator preintegrator;

      /// Wall-clock stamp of the last IMU sample fed to the preintegrator, to
      /// derive dt for the next one.
      std::optional<double> last_imu_time;

      /// Open interval start: stamp, attitude and map-frame velocity captured
      /// when the previous scan was committed.
      std::optional<double> open_t_from;
      mrpt::poses::CPose3D open_R_from;
      mrpt::math::TVector3D open_v_from{0, 0, 0};

      uint32_t intervals_since_solve = 0;

      /// Correction awaiting application to the map frame, set by the solve
      /// loop and consumed (once) by applyMapFrameRelevel(). The solve runs
      /// under imu_state_mtx_, while rotating the map needs the local-map and
      /// simplemap mutexes, which the lock order forbids taking from there.
      std::optional<mrpt::poses::CPose3D> pending_relevel;

      /// Set once the re-level decision has been taken, whichever way it went:
      /// the map frame is a gauge, and changing it more than once per session
      /// would make the run's own output non-comparable with itself.
      bool relevel_decided = false;

      /// The rotation actually applied to the map frame, if any. Recorded in
      /// the map and keyframe metadata so a run stays auditable.
      std::optional<mrpt::poses::CPose3D> applied_relevel;
    };

    /// Protected by imu_state_mtx_.
    MapGravityState map_gravity;

    /// Recent poses of the `deskew_odometry_sensor_label` source, keyed by
    /// timestamp [s]. Protected by imu_state_mtx_.
    std::map<double, mrpt::poses::CPose3D> deskew_odometry_poses;

    /// Recent poses of the `global_search.motion_odometry_sensor_label` source,
    /// keyed by timestamp [s]. Protected by imu_state_mtx_.
    std::map<double, mrpt::poses::CPose3D> global_search_odometry_poses;

    /// Timestamp [s] of the previous scan, to estimate the sweep duration used
    /// with `deskew_odometry_sensor_label`. Protected by imu_state_mtx_.
    std::optional<double> deskew_prev_scan_stamp;

    /// Whether the current scan's twist variables came from the de-skew
    /// odometry source. Protected by imu_state_mtx_.
    bool deskew_twist_from_odometry = false;

    /// Reference time of the scan whose pose was just fused into the state
    /// estimator. The next scan's de-skew queries the twist at this instant,
    /// stores it in the velocity buffer with this stamp, and clears it.
    /// Protected by state_mtx_.
    std::optional<mrpt::Clock::time_point> last_fused_scan_ref_time;

    /// The correction in use: that of the parameters, or the one learned.
    /// Protected by state_mtx_, as the estimator.
    RayCorrection ray_correction;
    std::optional<RayCorrectionTracker> ray_correction_tracker;
    std::shared_ptr<std::ofstream> ray_correction_log;
    std::optional<RayCorrectionSizer> ray_correction_sizer;
    BendMeter bend_meter;
    /// Whether the LiDAR has rings, once known.
    std::optional<bool> lidar_has_rings;

    mrpt::poses::CPose3DPDFGaussian last_lidar_pose;  //!< in local map

    /// The last pose registered by a good ICP, or where the map started: the
    /// stall recovery restarts here, not at a pose that came from predictions.
    std::optional<mrpt::poses::CPose3D> last_registered_lidar_pose;
    /// Reference time [s] of the scan of `last_registered_lidar_pose`, if any.
    std::optional<double> last_registered_lidar_pose_stamp;

    /// The instant `last_lidar_pose` refers to [s], if known (the reference
    /// time of the scan it was registered or predicted for).
    std::optional<double> last_lidar_pose_stamp;

    /// global_search.after_gap: running average of the number of points of the
    /// scans, and how many partial ones have been skipped in a row.
    double usual_scan_points = 0;
    int partial_scans_after_gap = 0;

    /// Parameters::prior_cov_from_innovation: per-axis running mean of the
    /// squared prior-free innovation rates, in the solver tangent order.
    PriorInnovationRates prior_innovation;
    /// Parameters::prior_cov_from_innovation: the last accepted registration
    /// (or initial pose) and its stamp. A prediction standing in for a rejected
    /// scan is not one: it does not reset the prediction error.
    mrpt::poses::CPose3DPDFGaussian prior_innovation_anchor;
    std::optional<double> prior_innovation_anchor_stamp;

    /// Pose set by the last initial localization, whatever its method. The
    /// first keyframe of an empty local map is placed here.
    std::optional<mrpt::poses::CPose3D> initial_pose;

    std::map<std::string, mrpt::Clock::time_point> last_obs_tim_by_label;
    std::map<std::string, mrpt::poses::CPose3D> last_lidar_sensor_poses;  //!< sensor pose per label
    bool last_icp_was_good = true;
    double last_icp_quality = .0;
    /// True if last_lidar_pose is the motion model prediction, since the
    /// registration was not accepted:
    bool last_pose_from_prediction = false;
    /// The last registration used the motion model's prediction.
    bool last_motion_model_used = false;
    std::size_t last_icp_iterations = 0;

    std::optional<mrpt::Clock::time_point> first_ever_timestamp;
    std::optional<mrpt::Clock::time_point> last_obs_timestamp;
    std::optional<mrpt::Clock::time_point> last_icp_timestamp;
    /// Wall-clock time when the last observation was received (used for
    /// staleness checks, avoids relying on sensor hardware clocks).
    std::optional<mrpt::Clock::time_point> last_obs_reception_time;
    double last_observed_scan_period_sec = 0.0;  //!< seconds between last two processed scans

    /// Timestamp when we started waiting for state estimator convergence
    std::optional<mrpt::Clock::time_point> waiting_for_state_estimator_since;

    /// Received georeferencing from external state estimator
    std::optional<mola::Georeferencing> external_georef;

    /// Cache for multiple LIDAR synchronization:
    std::map<std::string /*label*/, mrpt::obs::CObservation::ConstPtr> sync_obs;

    // navstate_fuse to merge pose estimates, IMU, odom, estimate twist.
    std::shared_ptr<mola::NavStateFilter> navstate_fuse;

    // Central-map backend (e.g. mola_mapper_3d) accepting keyframe-insertion
    // requests, if any is present in the running MOLA system. Detected the
    // same way as navstate_fuse, but optional: nullptr if none is found.
    std::shared_ptr<mola::SharedKeyframeMap> shared_keyframe_map_sink;

    // Data source exposing a /tf tree (dataset reader or live ROS bridge), if
    // any is present in the running MOLA system. Optional: nullptr if none is
    // found, in which case the /tf tree visualization stays empty.
    // Not owned: that module usually also holds this one (e.g. BridgeROS2
    // subscribes to its localization and map), and owning it back would form a
    // reference cycle keeping both alive, and running, after the system ends.
    std::weak_ptr<mola::TransformTreeSource> transform_tree_source;

    std::optional<NavState> last_motion_model_output;

    /// The source of "dynamic variables" in ICP pipelines.
    /// Protected by imu_state_mtx_: besides the variable map and the realize()
    /// flags, it owns the localVelocityBuffer that IMU samples write and the
    /// LiDAR deskew stage reads.
    mp2p_icp::ParameterSource parameter_source;

    // KISS-ICP-like adaptive threshold method:
    double adapt_thres_sigma = 0;  // 0: initial

    // Counter of consecutive bad ICPs; drives the optional sustained-failure
    // recovery in AdaptiveThreshold.
    int consecutive_bad_icps = 0;

    /// Consecutive scans neither registered nor predicted (see StallRecovery).
    uint32_t consecutive_stalled_scans = 0;

    /// Stamp [s] and speed [m/s] of the last accepted state estimator prediction.
    std::optional<std::pair<double, double>> last_motion_model_speed;

    /// Stamp [s] of the start or last reset of the state estimator: its
    /// predictions are not checked until it has settled.
    std::optional<double> state_estimator_start_stamp;

    /// One IMU specific force reading, in the vehicle frame.
    struct SpecificForce
    {
      double stamp = 0;                ///< [s]
      mrpt::math::TVector3D f;         ///< as read (m/s^2 or units of g)
      mrpt::math::TVector3D acc_bias;  ///< [m/s^2] from an ImuBiasSource, or zero
    };
    /// Recent IMU specific forces. Protected by imu_state_mtx_.
    std::deque<SpecificForce> recent_specific_force;

    /// Gyroscope readings integrated into an attitude, in the vehicle frame.
    struct GyroAttitude
    {
      double stamp = 0;               ///< [s]
      mrpt::math::CMatrixDouble33 R;  ///< attitude since the integration start
      mrpt::math::TVector3D w;        ///< [rad/s] angular velocity
    };
    /// Recent integrated gyroscope attitudes (Parameters::gyro_rotation_prior),
    /// cleared on a gap. Protected by imu_state_mtx_.
    std::deque<GyroAttitude> gyro_attitude;
    /// The same without removing the bias, for GyroRotationPrior::check_clock.
    std::deque<GyroAttitude> raw_gyro_attitude;

    /// Rotation between two registered scans, not compared with the gyroscope yet.
    struct ScanRotation
    {
      double t0 = 0;                  ///< [s]
      double t1 = 0;                  ///< [s]
      mrpt::math::CMatrixDouble33 R;  ///< in the vehicle frame at `t0`
    };
    /// GyroRotationPrior::check_clock. Only used by the LiDAR worker, with
    /// state_mtx_ held.
    std::optional<GyroClockCheck> gyro_clock_check;
    std::deque<ScanRotation> gyro_clock_pending;
    std::optional<ScanRotation> gyro_clock_last_rotation;

    /// Parameters::adaptive_decimation: motion since the last processed scan.
    /// Only used by the LiDAR worker, with state_mtx_ held.
    ::mola::AdaptiveDecimation adaptive_decimation;

    /// Run totals, reported once at shutdown. `registration_no_motion_model` is
    /// the one that had no aggregate before: the front end already logs a
    /// throttled warning when the state estimator returns nothing (or returns a
    /// prediction too uncertain to use) and falls back to a zero-motion initial
    /// guess, but a throttled line cannot be counted, so an estimator that was
    /// silently failing on 1 scan in 20 looked identical to one that never
    /// failed. Both counters exclude the very first scan, which has no motion
    /// model by definition.
    size_t registrations_attempted = 0;
    size_t registration_no_motion_model = 0;
    size_t registration_icp_rejected = 0;
    size_t registration_gate_rejected = 0;
    size_t registration_gyro_rejected = 0;
    size_t motion_model_implausible = 0;
    size_t stall_recoveries = 0;
    /// Scans filtered again for leaving too few points (sparse_scan_refilter):
    size_t sparse_scan_refilters = 0;
    /// Scans that an IMU de-skew method left as they were, since it could not
    /// reconstruct the motion (see FilterDeskew::clouds_without_deskew()):
    size_t scans_without_deskew = 0;
    /// Scans with per-point time outliers, and points removed for that:
    size_t point_time_outlier_scans = 0;
    size_t point_time_outlier_points = 0;

    /// One per LiDAR sensor label (see Parameters::point_time_outliers).
    std::map<std::string, PointTimeOutlierFilter> point_time_filters;

    // Automatic estimation of the observation bounding-radius (measured from
    // base_link, not from the sensor; see ESTIMATED_OBSERVATION_RADIUS docs):
    std::optional<double> estimated_observation_radius;
    std::optional<double> instantaneous_observation_radius;

    /// Invocations are protected by imu_state_mtx_: apply_generators() on an
    /// IMU observation appends to parameter_source.localVelocityBuffer.
    mp2p_icp_filters::GeneratorSet obs_generators;
    mp2p_icp_filters::FilterPipeline pc_filterAdjustTimes;
    mp2p_icp_filters::FilterPipeline pc_prefilter;
    mp2p_icp_filters::FilterPipeline pc_deskew;
    mp2p_icp_filters::FilterPipeline pc_filter1, pc_filter2, pc_filter3;
    mp2p_icp_filters::GeneratorSet local_map_generators;
    mp2p_icp::metric_map_t::Ptr local_map = mp2p_icp::metric_map_t::Create();
    mp2p_icp_filters::FilterPipeline obs2map_merge;
    /// Optional: `insert_observation_between_keyframes`, `..._2`, etc.
    std::vector<mp2p_icp_filters::FilterPipeline> obs2map_merge_between_keyframes;

    /// Set to true whenever a preexisting map is loaded into local_map /
    /// reconstructed_simplemap, either at start-up (doPreloadLocalMap()) or
    /// via a runtime map_load() service call. Used to avoid discarding an
    /// inherited map (multisession/multi-robot mapping) on later events that
    /// would otherwise assume a brand new, empty map (e.g. IMU-based initial
    /// re-localization).
    bool map_has_been_loaded = false;

    // fallback only for when not using IMU and optimize_twist is enabled:
    mp2p_icp_filters::FilterPipeline obsDeskewForViz;

    mutable std::optional<bool> isPipelinesUsingIMU;  //!< See isPipelineUsingIMU()

    mrpt::poses::CPose3DInterpolator estimated_trajectory;
    mrpt::maps::CSimpleMap reconstructed_simplemap;

    // to check for map updates. Defined as optional<> so we enforce
    // setting their type in the ctor:
    std::optional<KeyframeDecider> kf_decider_local_map;
    std::optional<KeyframeDecider> kf_decider_simplemap;
    /// One per pipeline of obs2map_merge_between_keyframes: the keyframes and
    /// the scans inserted by that pipeline.
    std::vector<KeyframeDecider> kf_decider_between_keyframes;

    /// See check_for_removal_every_n
    uint32_t localmap_check_removal_counter = 0;

#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
    /// The newest keyframe accepted by shared_keyframe_map_sink, with its pose
    /// in the odometry frame: the reference of the next local map rebuild.
    struct PushedKeyframe
    {
      mola::SharedKeyframeMap::KeyFrameID id = 0;
      mrpt::Clock::time_point stamp;
      mrpt::poses::CPose3D pose;
    };
    std::optional<PushedKeyframe> last_pushed_keyframe;

    /// A scan inserted into the local map, kept to insert it again into a
    /// rebuilt one (the central map may not have it as a keyframe yet).
    struct LocalMapInsertion
    {
      mrpt::Clock::time_point stamp;
      mrpt::poses::CPose3D robot_pose;
      mrpt::poses::CPose3D sensor_pose;  ///< in the vehicle frame
      double obs_timestamp = 0;          ///< for the keyframe decider [s]
      mp2p_icp::metric_map_t observation;
    };
    /// Insertions newer than last_pushed_keyframe, or than the reference of a
    /// rebuild in progress (local_map_rebuild_reference).
    std::deque<LocalMapInsertion> recent_local_map_insertions;
    std::optional<mrpt::Clock::time_point> local_map_rebuild_reference;
#endif
    uint32_t localmap_advertise_updates_counter = std::numeric_limits<uint32_t>::max();

    /// To update the map in the viz only if really needed
    bool local_map_needs_viz_update = true;
    bool local_map_needs_publish = true;
    bool local_map_georef_needs_publish = true;

    std::optional<double> last_yaw_for_viz_camera;

    void mark_local_map_as_updated(bool force_republish = false)
    {
      local_map_needs_viz_update = true;
      local_map_needs_publish = true;
      if (force_republish) {
        localmap_advertise_updates_counter = std::numeric_limits<uint32_t>::max();
      }
    }

    void mark_local_map_georef_as_updated() { local_map_georef_needs_publish = true; }

    /// For visualization on ROS: a decaying "cloud" of the last deskewed scans.
    mrpt::maps::CPointsMap::ConstPtr last_deskewed_scan_for_publishing;

    /// To handle post-re-localization. >0 means we are "recovering" from a request to re-localize:
    uint32_t step_counter_post_relocalization = 0;

    /// State estimator pose to search around, while a global search for the
    /// initial pose is pending (see InitialLocalizationOptions::GlobalSearch)
    std::optional<mrpt::poses::CPose3DPDFGaussian> global_search_prior;
    std::optional<mrpt::Clock::time_point> last_global_search_attempt;
    mp2p_icp::ICP::Ptr global_search_icp;
    mp2p_icp::Parameters global_search_icp_params;
    /// Own variables for global_search_icp (ICP writes into its source)
    std::shared_ptr<mp2p_icp::ParameterSource> global_search_param_source;
    mp2p_icp::ICP::Ptr global_search_refine_icp;
    std::shared_ptr<mp2p_icp::ParameterSource> global_search_refine_param_source;

    // Recent observations to attach to simplemap keyframes, the one closest
    // in time to each: GNSS and IMU (fed by onGPS() and the IMU callbacks,
    // after validation), and one per simplemap.attach_observations entry (fed
    // by sensor label, with one buffer per label: a regex matching several
    // cameras stores one image of each). The IMU one is independent of
    // pending_imu_, which the LiDAR worker drains as it consumes readings.
    // Guarded by imu_state_mtx_.
    struct AttachSource
    {
      KeyframeAttachmentBuffer::Options options;
      /// Sensor label regex of simplemap.attach_observations entries.
      std::optional<std::regex> sensor_label;
      /// By sensor label (a single one, "", for GNSS and IMU).
      std::map<std::string, KeyframeAttachmentBuffer> buffers;

      void add(const mrpt::obs::CObservation::ConstPtr & o)
      {
        const std::string key = sensor_label ? o->sensorLabel : std::string();
        buffers.try_emplace(key, options).first->second.add(o);
      }
    };
    std::vector<AttachSource> attach_sources;
    std::optional<std::size_t> attach_source_gnss;
    std::optional<std::size_t> attach_source_imu;

    // Visualization:
    // Cache only the *expensive*, read-only-after-load vehicle model
    // children (typically CAssimpModel). Each update builds a fresh
    // CSetOfObjects around them and hands it to MolaViz, so we never
    // share a long-lived, mutable object pointer with the GUI thread.
    // glVehicleCachedBuilt tracks whether loading has already happened.
    std::vector<mrpt::viz::CVisualObject::Ptr> glVehicleModels;
    bool glVehicleModelsLoaded = false;
    /// GUI path of the estimated trajectory, in chunks of lines. Full chunks
    /// never change again, so they are handed to the GUI thread as they are;
    /// only the last one grows, and it is cloned for each update.
    std::vector<mrpt::viz::CSetOfLines::Ptr> glEstimatedPathChunks;
    /// Trajectory poses already in glEstimatedPathChunks, the last one, and
    /// the color they were drawn with.
    std::size_t glEstimatedPathPoses = 0;
    mrpt::math::TPoint3D glEstimatedPathLastPoint;
    std::vector<float> glEstimatedPathRgba;
    /// Whether the path / local map were last sent to the GUI as hidden, so
    /// hiding them is only sent once.
    bool glPathHidden = false;
    bool glLocalMapHidden = false;

    /// Call whenever estimated_trajectory is cleared or transformed.
    void resetGuiPath()
    {
      glEstimatedPathChunks.clear();
      glEstimatedPathPoses = 0;
    }
    /// Decimation counter for the local map visualization. Saturating (never
    /// wraps around), so its maximum value means "refresh at the next chance".
    unsigned int mapUpdateCnt = std::numeric_limits<unsigned int>::max();

    // List of old observations to be unload()'ed, to save RAM if:
    // 1) building a simplemap, and
    // 2) Using a dataset source that supports lazy-load:
    mutable std::map<mrpt::Clock::time_point, mrpt::obs::CSensoryFrame::Ptr>
      past_simplemaps_observations;

    /// Used to estimate sensor rate, mapped by sensorLabel
    std::map<std::string, mrpt::containers::circular_buffer<double>> recent_lidar_stamps;

    /// Used to estimate sensor rate
    /// Protected by imu_state_mtx_.
    mrpt::containers::circular_buffer<double> recent_imu_stamps{1500};

    /// Used to estimate GNSS sensor rate
    mrpt::containers::circular_buffer<double> recent_gnss_stamps{100};

    /// Returns the rates (Hz) of incoming LiDAR, IMU, and GNSS sensors
    /// for the past few seconds. A rate of 0.0 means no data or stale data.
    std::tuple<double, double, double> get_sensor_rates();

    void append_lidar_stamp(
      const std::string & sensorLabel, const mrpt::Clock::time_point & stamp,
      const mrpt::system::COutputLogger & logger);
    void append_imu_stamp(
      const mrpt::Clock::time_point & stamp, const mrpt::system::COutputLogger & logger);
    void append_gnss_stamp(
      const mrpt::Clock::time_point & stamp, const mrpt::system::COutputLogger & logger);

#if defined(MOLA_LO_HAS_MP2P_LEARNED_COVARIANCE)
    /// Created in initialize() if Parameters::learned_covariance is enabled.
    std::shared_ptr<mp2p_icp::LearnedCovarianceEstimator> learned_cov;
#endif

  };  // end of MethodState

  /// Number of scans enqueued on worker_lidar_ that have neither finished
  /// nor been dropped by the pool. Unlike pendingTasks() plus the running
  /// flag, it has no gap between a task being dequeued and starting to run.
  /// Declared before worker_lidar_, whose queued tasks reference it.
  std::atomic<int> lidar_tasks_alive_{0};

  /// Incremented by reset() under state_mtx_: scans enqueued before a reset
  /// carry an older value and are discarded.
  std::atomic<uint64_t> session_id_{0};

  /** The worker thread pool with 1 thread for processing incoming observations.
   *  Uses POLICY_DROP_OLD: when a new scan is enqueued while one is already
   *  waiting (the worker thread being busy with a previous one), the pool
   *  itself discards the older, not-yet-started scan, so the worker always
   *  resumes on the freshest available one instead of grinding through a deep
   *  backlog ("drop stale, keep freshest"). Running tasks are never aborted. */
  mrpt::WorkerThreadsPool worker_lidar_{
    1 /*num threads*/, mrpt::WorkerThreadsPool::POLICY_DROP_OLD, "worker_lidar"};

  ScanImuWaitList worker_lidar_wait_for_imu_list_;
  std::mutex worker_lidar_wait_for_imu_list_mtx_;

  /// Serializes the whole wait-then-enqueue sequence used when
  /// Parameters::drop_stale_scans is false. onNewObservation() is not
  /// serialized by the framework, so the LiDAR and the IMU callback can reach
  /// the submit path from two threads at once: both would see an empty queue,
  /// both would enqueue, and POLICY_DROP_OLD would evict one of them, which is
  /// the very drop this mode exists to prevent. Held across a whole release
  /// batch, so submission order matches the scans' own order as well. Unused in
  /// the default mode, where the pool's policy is the intended behavior.
  std::mutex lossless_submit_mtx_;

  /// Newest timestamp (seconds, sensor clock) present in pending_imu_. A
  /// waiting scan may only be released to the worker once this reaches the
  /// scan's own IMU coverage end time, i.e. once every IMU sample the scan will
  /// consume has actually been received. Kept as an atomic so the wait list can
  /// be drained (see releaseReadyLidarScansToWorker) from the sensor-input
  /// thread too, without waiting for the LiDAR worker to become free.
  std::atomic<double> latest_imu_time_{0};

  /// InitLocalization::Auto: set when no IMU reading arrived in time, so scans
  /// are no longer kept waiting for it.
  std::atomic<bool> no_imu_at_start_{false};
  /// Sensor time [s] of the first scan kept waiting for the first IMU reading.
  /// Protected by worker_lidar_wait_for_imu_list_mtx_.
  std::optional<double> first_scan_waiting_for_imu_;

  /// Newest timestamp (seconds, sensor clock) seen on *any* input: the system's
  /// notion of "now" in sensor time. It is what bounds how long a scan may wait
  /// for IMU data (params_.max_time_to_wait_for_imu). Taking it from the
  /// observation stream instead of the wall clock is what keeps the outcome
  /// reproducible: the same input always leads to the same decisions.
  std::atomic<double> latest_obs_time_{0};

  /// IMU observations received but not consumed yet. They are consumed by
  /// consumePendingImu(), from the LiDAR worker thread, right before the scan
  /// that needs them is processed, so which samples enter the IMU-derived state
  /// depends on timestamps only and not on how the sensor callbacks interleave.
  /// Protected by imu_state_mtx_.
  PendingImuBuffer pending_imu_;

  /// Estimate of a LiDAR's scan period [s], from consecutive scan *arrival*
  /// (sensor) timestamps rather than the processed-scan rate: under heavy
  /// dropping the processed rate collapses, which would otherwise inflate this
  /// period and make scans wait for far more IMU than they actually need,
  /// needlessly deepening the wait list.
  struct ScanPeriodEstimate
  {
    double period = 0.1;            //!< [s]
    double last_arrival_stamp = 0;  //!< [s], 0 = none yet
  };
  /// One estimate per LiDAR sensor label: with several LiDARs, consecutive
  /// arrivals of different sensors would underestimate each sensor's period.
  /// Guarded by the wait-list mutex.
  std::map<std::string, ScanPeriodEstimate> lidar_scan_periods_;

  /// Stores a pose of the `deskew_odometry_sensor_label` source. Called inline
  /// from onNewObservation(), like onIMU(), so what a scan sees depends only on
  /// the input sequence.
  void onDeskewOdometry(const mrpt::obs::CObservation::ConstPtr & o);

  /// Stores a pose of the `global_search.motion_odometry_sensor_label`
  /// source. Called inline from onNewObservation(), like onDeskewOdometry().
  void onGlobalSearchOdometry(const mrpt::obs::CObservation::ConstPtr & o);

  /// A query of the global search odometry this close past either end of its
  /// history takes that end's pose; and a history ending this much earlier
  /// than the end of a search is reported. [s]
  static constexpr double GLOBAL_SEARCH_ODOMETRY_MAX_GAP = 0.5;

  /// Pose of the `global_search.motion_odometry_sensor_label` source at time
  /// t [s], interpolated, or nullopt if it does not cover t. Caller must hold
  /// imu_state_mtx_.
  [[nodiscard]] std::optional<mrpt::poses::CPose3D> globalSearchOdometryAt(double t) const;

  /// Mean motion of the de-skew odometry source over an interval.
  struct DeskewOdometryTwist
  {
    /// Mean twist, in the vehicle frame at the start of the interval.
    mrpt::math::TTwist3D twist;
    /// Mean linear velocity, in the vehicle frame at the middle of the interval.
    mrpt::math::TVector3D velocity_at_middle;
    /// The middle of the interval [s], the instant the mean refers to.
    double middle_stamp = 0;
  };

  /// Mean motion of the de-skew odometry source over [t0, t0+span], or over
  /// its available part if it covers at least half of it. Caller must hold
  /// imu_state_mtx_.
  [[nodiscard]] std::optional<DeskewOdometryTwist> deskewTwistFromOdometry(
    double t0, double span) const;

  /// Feeds one IMU observation into the map-gravity preintegrator, in the
  /// vehicle frame. Caller must hold state_mtx_.
  void accumulateImuForMapGravity(const mrpt::obs::CObservationIMU & imu);

  /// Closes the currently open preintegration interval at the just-committed
  /// scan pose, appends it to the map-gravity estimator, and periodically
  /// re-solves. Caller must hold state_mtx_.
  void closeMapGravityInterval(
    double timestamp, const mrpt::poses::CPose3D & pose, const mrpt::math::TTwist3D & twistLocal);

  /// Decides, at most once per session, whether the latest map-gravity
  /// estimate should re-level the map frame, and if so leaves the rotation in
  /// `map_gravity.pending_relevel`. Caller must hold state_mtx_ and
  /// imu_state_mtx_.
  void evaluateMapFrameRelevel(const mola::imu::MapGravityEstimator::Result & r);

  /// Feeds a just-committed scan pose to the initial leveling check, and once
  /// it spans long enough, decides (once) whether to re-level the map frame,
  /// leaving the rotation in `map_gravity.pending_relevel`. Caller must hold
  /// state_mtx_ and no other state mutex.
  void checkInitialLevel(double timestamp, const mrpt::poses::CPose3D & pose);

  /// Applies a pending map-frame re-level: rotates the local map, the
  /// simplemap, the trajectory, the keyframe deciders, the state estimator and
  /// the cached poses about the map origin, then resets the map-gravity
  /// estimator. No-op if nothing is pending.
  /// Caller must hold state_mtx_ and NO other state mutex.
  void applyMapFrameRelevel();

  /** The worker thread pool with 1 thread for processing saving lazy-load observations to disk */
  mutable mrpt::WorkerThreadsPool worker_disk_io_{
    1 /*num threads*/, mrpt::WorkerThreadsPool::POLICY_FIFO, "worker_disk"};

  /** Runs colorization tasks for clouds to be shown in the gui */
  // Single thread: POLICY_DROP_OLD skips stale frames while 1 thread ensures
  // serial ordering so a newer clear cannot be overwritten by an older frame's lambda.
  mrpt::WorkerThreadsPool worker_viz_{1, mrpt::WorkerThreadsPool::POLICY_DROP_OLD, "worker_viz"};

  /** Renders the local map for the gui. Same 1-thread POLICY_DROP_OLD rationale
   *  as worker_viz_, but a pool of its own: with one thread, POLICY_DROP_OLD
   *  caps the queue at a single pending task, so sharing worker_viz_ would let
   *  the per-scan current-observation frames drop the (much rarer) local map
   *  render before it ever runs, and would serialize the two renders.
   *
   *  Its task holds raw pointers into `*this` (the profiler and
   *  local_map_content_mtx_, both declared *after* this pool and therefore
   *  destroyed *before* it). That is safe only because shutdownCleanup() calls
   *  clear() on this pool, which joins its thread, and shutdownCleanup() runs
   *  from the destructor body, i.e. before any member is destroyed. Keep it in
   *  that list if the shutdown path is ever reworked.
   *  A still-*pending* render is dropped there rather than waited for: it would
   *  delay shutdown by a full render to draw a frame nobody will see. */
  mrpt::WorkerThreadsPool worker_viz_local_map_{
    1, mrpt::WorkerThreadsPool::POLICY_DROP_OLD, "worker_viz_map"};

  /** Copies the local map out for advertiseUpdatedMap(): an O(map size) job
   *  kept off the LiDAR worker and out of state_mtx_. Drop-old, since only the
   *  newest pending copy matters. Its tasks use `*this`, under the same
   *  lifetime rules as worker_viz_local_map_ above. */
  mrpt::WorkerThreadsPool worker_publish_local_map_{
    1, mrpt::WorkerThreadsPool::POLICY_DROP_OLD, "worker_pub_map"};

  /** Draws the local map before each rebuild in the local map view. FIFO, so
   *  the GUI checkbox tasks are never dropped; the rebuild tasks only draw the
   *  newest pending map (before_rebuild_pending_). Its tasks use `*this`,
   *  under the same lifetime rules as worker_viz_local_map_ above. */
  mrpt::WorkerThreadsPool worker_viz_rebuild_{
    0 /*started with the view*/, mrpt::WorkerThreadsPool::POLICY_FIFO, "worker_viz_rbld"};

  /** Draws the last scan in the local map view. A pool of its own, as
   *  worker_viz_local_map_: in worker_viz_, the next frame's task would drop it. */
  mrpt::WorkerThreadsPool worker_viz_view_{
    0 /*started with the view*/, mrpt::WorkerThreadsPool::POLICY_DROP_OLD, "worker_viz_view"};

  /** The local map view (visualization.local_map_view): its name, set once in
   *  internalBuildGUI() before local_map_view_active_ is raised. */
  std::string local_map_view_name_;
  std::atomic_bool local_map_view_active_{false};

  /** The last "before the rebuild" rendering, shown again when re-enabled
   *  from the GUI. Only used from worker_viz_rebuild_. */
  mrpt::viz::CSetOfObjects::Ptr gl_local_map_before_rebuild_;

  /** The newest replaced local map not drawn yet: each task draws only this
   *  one, so slow renders never pile up behind frequent rebuilds. */
  mp2p_icp::metric_map_t::Ptr before_rebuild_pending_;
  /** Bumped by each clear: a task queued before it never takes a map
   *  submitted after it, which is left for its own task. */
  uint64_t before_rebuild_epoch_ = 0;
  std::mutex before_rebuild_pending_mtx_;  //!< Protects the two above

  /** Mirrors visualization.local_map_view_show_before_rebuild for the
   *  rendering tasks, which read it when they run. */
  std::atomic_bool local_map_view_show_before_{true};

  MethodState state_;

#if defined(MOLA_LO_HAS_MP2P_LEARNED_COVARIANCE)
  /** Queues the learned covariance of an accepted registration, against the
   *  window of the previous scans. Returns the covariance (MRPT's
   *  CPose3DPDFGaussian convention) as a future, or nothing if this
   *  observation has no usable scan layer. */
  std::optional<std::shared_future<mrpt::math::CMatrixDouble66>> submitLearnedCovariance(
    const mp2p_icp::metric_map_t & observation, const ICP_Input & in, const mp2p_icp::Results & res,
    const mrpt::poses::CPose3DPDFGaussian & pose);

  /// Appends the scan to the evaluator's reference window.
  void pushLearnedCovarianceWindow(
    const mp2p_icp::metric_map_t & observation, const mrpt::poses::CPose3D & pose);
#endif
  const MethodState & state() const { return state_; }
  MethodState stateCopy() const { return state_; }

  /** Metric plot channels (mola_viz_imgui "Plots" menu); lazily registered
   *  from the first onLidarImpl() call, once visualizer_ is available.
   *  Guarded by the feature macro so this module still builds against an
   *  older mola_kernel that predates register_metric()/push_metric(). */
  MetricChannel::Ptr metric_icp_time_ms_;
  MetricChannel::Ptr metric_icp_goodness_;
  MetricChannel::Ptr metric_onlidar_time_ms_;
  MetricChannel::Ptr metric_update_local_map_time_ms_;

  // Accessing this struct in gui_ requires acquiring state_gui_mtx_
  struct StateUI
  {
    StateUI() = default;

    double timestampLastUpdateUI = 0;
    bool was_waiting_for_lidar_data = true;

    bool gui_created = false;
    mola::gui::LiveString::Ptr lbIcpQuality;
    mola::gui::LiveString::Ptr lbSensorRates;
    mola::gui::LiveString::Ptr lbSensorRange;
    mola::gui::LiveString::Ptr lbTime;
    mola::gui::LiveString::Ptr lbSpeed;
    mola::gui::LiveString::Ptr lbLidarQueue;
    mola::gui::LiveString::Ptr lbMapStats;
    std::array<mola::gui::LiveString::Ptr, 3> lbImuBias;
  };

  // Accessing this struct in gui_ requires acquiring state_gui_mtx_
  StateUI gui_;

  /// The configuration used in the last call to initialize()
  Yaml lastInitConfig_;

  /// See localMapRebuildCount()
  std::atomic<std::size_t> local_map_rebuilds_{0};

#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
  /** @name Local map rebuild from a mola::LocalMapCorrectionSource
   * (LidarOdometry_LocalMapRebuild.cpp). Kept outside state_, so they survive
   * reset().
   * @{ */
  std::shared_ptr<mola::LocalMapCorrectionSource> local_map_correction_source_;
  mola::LocalMapCorrectionSource::subscription_id_t local_map_correction_subscription_ = 0;
  std::thread local_map_rebuild_thread_;
  /// Guards the two flags below. A leaf lock.
  std::mutex local_map_rebuild_mtx_;
  std::condition_variable local_map_rebuild_cv_;
  bool local_map_rebuild_requested_ = false;
  bool local_map_rebuild_exit_ = false;
  /// Stops a rebuild in progress (shutdown).
  std::atomic<bool> local_map_rebuild_cancel_{false};
  /// A correction not applied yet: retried after the next pushed keyframe.
  std::atomic<bool> local_map_rebuild_pending_{false};
  /// lastInitConfig_ when the rebuild started (the pipelines are built from it).
  Yaml rebuild_config_;

  /** Changed whenever the local map or the odometry frame change other than by
   *  a scan insertion (restart, map load, re-leveling, reset): a rebuild that
   *  started before is discarded. */
  std::atomic<uint64_t> local_map_generation_{0};

  /** The scan preprocessing and map insertion pipelines, again, attached to
   *  their own parameter source, so the rebuild thread does not share them
   *  with the scan thread. Only used by the rebuild thread. */
  struct RebuildPipelines
  {
    mp2p_icp::ParameterSource parameter_source;
    mp2p_icp_filters::GeneratorSet obs_generators;
    mp2p_icp_filters::FilterPipeline adjust_timestamps;
    mp2p_icp_filters::FilterPipeline prefilter;
    mp2p_icp_filters::FilterPipeline deskew;
    mp2p_icp_filters::FilterPipeline filter1;
    mp2p_icp_filters::FilterPipeline filter2;
    mp2p_icp_filters::FilterPipeline final_pass;
    mp2p_icp_filters::GeneratorSet local_map_generators;
    mp2p_icp_filters::FilterPipeline obs2map_merge;
    /// With Parameters::deskew_with_imu_if_available, those whose method is the
    /// one that each keyframe had.
    std::vector<mp2p_icp_filters::FilterDeskew::Ptr> auto_deskew;
    /// Copies of the scan thread filters (one per LiDAR sensor label), taken
    /// at each rebuild: old keyframes are checked against them, not learned.
    std::map<std::string, PointTimeOutlierFilter> point_time_filters;
    /// The correction in use when the rebuild started.
    RayCorrection ray_correction;
  };
  std::unique_ptr<RebuildPipelines> rebuild_pipelines_;

  /// Subscribes to the correction source, if any (from initialize()).
  void startLocalMapRebuild();
  /// Unsubscribes and joins the rebuild thread (from shutdownCleanup()).
  void stopLocalMapRebuild();
  void localMapRebuildThreadLoop();
  /// False if it could not be done now and should be retried later.
  bool rebuildLocalMap();
  /// The keyframe observations, as a scan would be before its ICP.
  [[nodiscard]] std::optional<mp2p_icp::metric_map_t> preprocessKeyframeForRebuild(
    const mrpt::obs::CSensoryFrame & sf, const mrpt::Clock::time_point & stamp,
    const std::vector<std::regex> & lidarLabels, bool earlyDeskew);
  /** Discards the reference and the buffered insertions of a rebuild, and any
   *  rebuild in progress. Caller holds state_mtx_. */
  void invalidateLocalMapRebuild();
  /// Called after a keyframe push accepted by the central map, with state_mtx_.
  void onKeyframePushed(
    mola::SharedKeyframeMap::KeyFrameID id, const mrpt::Clock::time_point & stamp,
    const mrpt::poses::CPose3D & pose, uint64_t generation);
  /** @} */
#endif

  /// Set once the state estimator callbacks are registered, so a reset()
  /// does not register them again.
  bool estimator_subscriptions_done_ = false;

  /// Latest geo-referencing received from the state estimator. The estimator
  /// may deliver it from inside a call LO makes with state_mtx_ held, so the
  /// callback takes only this leaf mutex. Kept outside state_ so it survives
  /// reset(): the estimator does not necessarily publish it again.
  std::optional<mola::Georeferencing> received_external_georef_;
  std::mutex received_external_georef_mtx_;

  bool destructor_called_ = false;
  mutable std::mutex is_busy_mtx_;
  /// Guards MethodState::drop_frames_stats_* (see addDropStats()/getDropStats()).
  mutable std::mutex drop_stats_mtx_;
  mutable std::mutex state_flags_mtx_;
  mutable std::mutex state_mtx_;
  /// Guarded by state_mtx_
  LocalMapScanCallback local_map_scan_callback_;

  /// Guards the IMU-derived state, which the sensor-input thread appends to
  /// (pending_imu_, recent_imu_stamps) while the LiDAR worker thread consumes
  /// it, so the former no longer has to wait on state_mtx_, which
  /// processLidarScan() holds for its whole body (filters, ICP, map update,
  /// visualization). At 200 Hz IMU / 10 Hz LiDAR that made the input thread
  /// block for essentially the entire duration of every scan, and since
  /// releaseReadyLidarScansToWorker() runs at the end of onIMU(), that wait fed
  /// straight back into scan submission latency.
  ///
  /// Covers pending_imu_ and, in MethodState: imu_initializer, initial_level_check,
  /// gravity_estimator, map_gravity, recent_imu_stamps, attach_sources,
  /// recent_gnss_stamps, deskew_odometry_poses, global_search_odometry_poses,
  /// parameter_source (its variable map, the realize()
  /// "evaluated" flags, and localVelocityBuffer), and any *invocation* of
  /// obs_generators (which writes the velocity buffer and reads those flags).
  ///
  /// Lock order: state_mtx_ -> local_map_content_mtx_ -> imu_state_mtx_; never
  /// the reverse. The sensor-input thread takes only this one (and never the
  /// local map), so it cannot invert the order.
  ///
  /// Recursive because the accessors that take it compose (e.g.
  /// updatePipelineDynamicVariables() -> updatePipelineTwistVariables());
  /// locking at accessor
  /// granularity is what keeps the ownership rule above reviewable, rather than
  /// threading a lock object through a dozen signatures.
  mutable std::recursive_mutex imu_state_mtx_;

#if defined(MOLA_LO_HAS_IMU_BIAS_SOURCE)
  /// IMU bias providers (use_imu_bias_source), guarded by imu_state_mtx_.
  std::vector<std::shared_ptr<mola::ImuBiasSource>> imu_bias_sources_;
  bool imu_bias_first_use_logged_ = false;

  /// Bias estimates applied to the IMU readings, reported at shutdown
  /// (imu_state_mtx_).
  struct ImuBiasTotals
  {
    size_t readings = 0;
    double sum_gyro_norm = 0;  //!< [rad/s]
    double max_gyro_norm = 0;  //!< [rad/s]
    double sum_acc_norm = 0;   //!< in the units of the readings
    double max_acc_norm = 0;   //!< in the units of the readings
    mrpt::math::TVector3D last_acc = {0, 0, 0};
  };
  ImuBiasTotals imu_bias_totals_;
  /// Label and stamp of the newest IMU reading received, for the GUI (imu_state_mtx_).
  std::string imu_bias_gui_label_;
  std::optional<mrpt::Clock::time_point> imu_bias_gui_stamp_;
#endif

  /// Guards the *contents* (layers) of MethodState::local_map.
  /// Rendering the map is O(map size) and would stall every other user of
  /// state_mtx_ (dataset reader, sensor input, executor thread) if done under it,
  /// so the render runs on worker_viz_local_map_ and takes only this one.
  /// Lock order: a thread that needs both must take state_mtx_ first; it must
  /// never be held while acquiring state_mtx_.
  mutable std::mutex local_map_content_mtx_;
  /// Stamp of the scan last inserted into the local map. Guarded by
  /// local_map_content_mtx_, so a copy of the map can carry its own stamp.
  mrpt::Clock::time_point local_map_contents_stamp_{};

  mutable std::mutex state_trajectory_mtx_;
  mutable std::recursive_mutex state_simplemap_mtx_;
  mutable std::mutex state_gui_mtx_;

  /// The list of pending tasks from enqueue_request().
  /// Protected exclusively by requests_mtx_. Must never be accessed while
  /// holding state_mtx_ to avoid lock-order inversions.
  std::vector<std::function<void()>> requests_;
  std::mutex requests_mtx_;

  // --- Synchronous bodies for the public async API entry points. ---
  // These run on the internal lidar worker thread (or spin thread) after
  // being enqueued. They take whatever state_/simplemap_/... locks they need
  // themselves, so their *callers* (ROS service threads, GUI threads)
  // never touch these mutexes directly.
  void relocalize_near_pose_pdf_impl(const mrpt::poses::CPose3DPDFGaussian & p);
  void relocalize_from_gnss_impl();

  /// Runs the pending global search for the initial pose with this
  /// (filtered) observation, whose reference time is scan_ref_time. Once
  /// localized, the found pose is carried to the newest sensor time with the
  /// vehicle motion during the search measured by
  /// `global_search.motion_odometry_sensor_label`, if set (else the vehicle is
  /// assumed still).
  void doGlobalSearchForInitialPose(
    const mp2p_icp::metric_map_t & observation, const mrpt::Clock::time_point & scan_ref_time);

  /// global_search.after_gap: the time [s] since the last pose, if it is a gap
  /// after which the pose of a scan has to be searched. Only meaningful for
  /// scans without a motion model.
  std::optional<double> gapToSearchAfter(double scanTime) const;

  /// global_search.after_gap: whether this scan, the first one after a gap, has
  /// too few points, so it is better to wait for the next one: a partial scan
  /// may fit in many places. To be called for all the scans.
  bool isPartialScanAfterGap(const mp2p_icp::metric_map_t & observation, bool afterGap);

  /// global_search.after_gap: searches for the pose of a (filtered) scan in the
  /// local map, `gap` seconds after the last pose. If it fits well nowhere,
  /// that of the same motion as before the gap. Empty if there was no search.
  std::optional<mrpt::math::TPose3D> searchPoseAfterGap(
    const mp2p_icp::metric_map_t & observation, double scanTime, double gap);

  MapServer::ReturnStatus map_load_impl(const std::string & path);
  MapServer::ReturnStatus map_save_impl(const std::string & path);

  /// Locks drop_stats_mtx_ internally to update the drop-stats window.
  void addDropStats(bool frame_is_dropped);

  /// Returns the ratio [0,1] of lidar frames dropped due to slow processing in the last few seconds.
  double getDropStats() const;

  // Process requests_(), at the spinOnce() rate.
  void processPendingUserRequests();

  /// `readyTimestamp` is when the scan became ready for processing (used to
  /// report the "delay_onNewObs_to_process" queueing-delay metric); it cannot
  /// be measured via profiler_.enter()/leave() here since worker_lidar_'s
  /// POLICY_DROP_OLD may discard a queued scan before it ever runs onLidar().
  void onLidar(
    const CObservation::ConstPtr & o, double readyTimestamp,
    std::optional<double> imuCoverageEndTime, uint64_t session);
  void processLidarScan(
    const CObservation::ConstPtr & obs, std::optional<double> imuCoverageEndTime, uint64_t session);

  /** The output of preprocessScan(), the first stage of processLidarScan().
   *
   * processLidarScan() runs these stages in order, with state_mtx_ held:
   *  1. preprocessScan(): points from the raw observation(s), de-skew, filters;
   *  2. the first-scan map initialization, or ICP against the local map and
   *     the keyframe decision;
   *  3. insertScanIntoLocalMap(), for a new keyframe;
   *  4. the simplemap and shared keyframe-map updates;
   *  5. publishScanResults().
   */
  struct PreprocessedScan
  {
    /// The filtered observation layers: the ICP and local-map input.
    mp2p_icp::metric_map_t::Ptr observation;
    /// Only the "raw" layer, for the GUI.
    mp2p_icp::metric_map_t observationRawForViz;
    /// The whole de-skewed cloud (or the raw one, without de-skew), for the GUI
    /// and for publishing.
    mrpt::maps::CPointsMap::Ptr fullCloudForVizAndPublish;
    /// Whether the early de-skew ran.
    bool usedEarlyDeskew = false;
  };

  /// Returns nothing if the scan must be discarded. Caller must hold state_mtx_.
  std::optional<PreprocessedScan> preprocessScan(
    const CObservation & obs, const mrpt::obs::CSensoryFrame & sf);

  /// The de-skew (if `useEarlyDeskew`) and the two filter passes of
  /// preprocessScan(), in place. `fullCloud` gets the whole de-skewed cloud,
  /// if any.
  void applyObservationFilters(
    mp2p_icp::metric_map_t & observation, bool useEarlyDeskew,
    mrpt::maps::CPointsMap::Ptr & fullCloud);

  /// Parameters::sparse_scan_refilter: the observation radius to filter this
  /// scan again with, or nothing if its filtered layers have enough points or a
  /// smaller radius would not help. `unfiltered` holds the input of the filters.
  std::optional<double> sparseScanRadius(
    const mp2p_icp::metric_map_t & filtered, const mp2p_icp::metric_map_t & unfiltered) const;

  /// Puts the first keyframe at the initial pose: trajectory, state estimator,
  /// and the simplemap keyframe decider. The caller
  /// marks the scan for the map updates. Caller must hold state_mtx_.
  void startMapAtFirstScan(const CObservation & obs, const mrpt::Clock::time_point & scan_ref_time);

  /// Clears the local map and trajectory after a bad ICP right after an
  /// empty-map start. Caller must hold state_mtx_.
  void restartLocalMapFromScratch();

  /// Whether the prediction (last_motion_model_output) moves faster than
  /// motion_model_max_speed, by its twist or its pose. Caller must hold state_mtx_.
  bool motionModelIsTooFast(double scanTime, double predictedSpeed);

  /// Whether the change of the predicted speed since the previous scan agrees
  /// with the IMU. Caller must hold state_mtx_.
  bool motionModelIsPlausible(double scanTime, double predictedSpeed);

  /** Gyroscope attitude at `t`, or nothing if the readings do not cover it.
   * Caller holds imu_state_mtx_. */
  std::optional<mrpt::math::CMatrixDouble33> gyroAttitudeAtLocked(
    double t, const std::deque<MethodState::GyroAttitude> & buf) const;

  /** Parameters::gyro_rotation_prior: sets the rotation of the ICP
   * initial guess and prior from the last registered pose and the gyroscope.
   * Returns false (and changes nothing) when the interval or the gyroscope
   * readings do not allow it. Caller holds state_mtx_. */
  bool applyGyroRotationPrior(ICP_Input & in, double scanTime);

  /** Whether the gyroscope can be used in the ICP prior: WrongClock if it cannot
   * (or Parameters::gyro_rotation_prior is disabled), Undecided if its clock is
   * not checked yet. Caller holds state_mtx_. */
  GyroClockCheck::Verdict gyroRotationPriorVerdict() const;

  /** Whether the gyroscope rotation between two instants would change by more than
   * `tolerance` [rad] if its clock had some delay, judging by its readings so far and
   * by the last scan (or they do not cover it). Caller holds state_mtx_. */
  bool gyroRotationDependsOnClock(double t0, double t1, double tolerance) const;

  /** GyroRotationPrior::max_excess_rotation_deg: whether this new pose turns more
   * than the gyroscope allows since the last registered one. False if its readings
   * do not cover that interval. Caller holds state_mtx_. */
  bool rotatesMoreThanGyroscope(const mrpt::poses::CPose3D & newPose, double scanTime) const;

  /** GyroRotationPrior::check_clock: feeds the check with the rotation from the
   * last registered pose to this new one. Caller holds state_mtx_. */
  void updateGyroClockCheck(const mrpt::poses::CPose3D & newPose, double scanTime);

  /** Parameters::prior_cov_from_innovation: the information of the ICP prior
   * (solver tangent at `priorMean`) from the prior-free innovation statistics,
   * or nothing while they are not ready. Caller holds state_mtx_. */
  std::optional<mrpt::math::CMatrixDouble66> priorInformationFromInnovation(
    const mrpt::poses::CPose3D & priorMean, double scanTime) const;

  /** Parameters::prior_cov_from_innovation: adds the prior-free innovation of
   * a registration that used a prior. Call before `prior_innovation_anchor` moves to
   * the new registration. Caller holds state_mtx_. */
  void updatePriorInnovationStats(
    const ICP_Input & in, const mp2p_icp::Results & icpResult, double scanTime);

  /** Integrates one gyroscope reading into a buffer of attitudes. Caller holds
   * imu_state_mtx_. */
  void integrateGyroAttitude(
    const mrpt::obs::CObservationIMU & imu, std::deque<MethodState::GyroAttitude> & buf) const;

  /// Restarts the local map at the current pose and resets the state
  /// estimator, keeping the trajectory. Caller must hold state_mtx_.
  void recoverFromStall();
  void restartLocalMapAtLastPose();

  /// Resets the state estimator's motion but keeps its frames (where the
  /// estimator overrides reset_motion(); otherwise, a full reset). Caller must
  /// hold state_mtx_.
  void resetNavStateMotion();

  /// A full reset of the state estimator, which may redefine its frames, and
  /// a restart of the prediction plausibility check. Caller must hold
  /// state_mtx_.
  void resetNavState();

  /// The plausibility check starts over: settling time, no previous speed.
  void restartPlausibilityCheck();

  /// Creates, empty, the layers of `localmap_generator` that a loaded map does
  /// not have (e.g. saved with another pipeline), except the first one, the
  /// main map. Caller must hold state_mtx_.
  void createMissingLocalMapLayers();

  /// Merges the observation layers into the local map with `pipeline`
  /// (obs2map_merge for a keyframe), creating it from the raw observations if
  /// empty. Caller must hold state_mtx_.
  void insertScanIntoLocalMap(
    const mrpt::obs::CSensoryFrame & sf, const mp2p_icp::metric_map_t & observation,
    const mrpt::Clock::time_point & scan_ref_time,
    const mp2p_icp_filters::FilterPipeline & pipeline);

  /// Publishes the pose, the de-skewed scan and the local map, writes the
  /// debug traces, and updates the GUI. Caller must hold state_mtx_ via
  /// lckState.
  void publishScanResults(
    PreprocessedScan & scan, const mrpt::Clock::time_point & scan_ref_time,
    std::unique_lock<std::mutex> & lckState);

  void onIMU(const CObservation::ConstPtr & o);
  void onIMUImpl(const CObservation::ConstPtr & o);

  /** Handles an observation from `attitude_imu_sensor_label`: only keeps it
   *  for simplemap keyframes. Inline on the caller's thread, like onIMU(). */
  void onAttitudeIMU(const CObservation::ConstPtr & o);

  /** Keeps `imu` for simplemap keyframes, if enabled.
   *  Caller must hold imu_state_mtx_. */
  void storeImuForSimplemap(const mrpt::obs::CObservationIMU::ConstPtr & imu);

  /** Creates state_.attach_sources from the parameters (GNSS, IMU and the
   *  simplemap.attach_observations entries). */
  void createKeyframeAttachSources();

  /** Keeps `o` for simplemap keyframes in the attach_observations buffers
   *  whose sensor label matches. Caller must hold imu_state_mtx_. */
  void storeForSimplemapByLabel(const CObservation::ConstPtr & o);

  /** Feeds every pending IMU observation with a timestamp not newer than
   *  `upToTime` into the IMU-derived state (de-skew velocity buffer, initial
   *  pitch/roll calibrator, gravity estimators), in timestamp order, and drops
   *  them from pending_imu_.
   *  Caller must hold state_mtx_. */
  void consumePendingImu(double upToTime);

  /** The reading with its gyroscope bias (and its accelerometer bias, if
   *  `remove_imu_acc_bias`) removed, if a mola::ImuBiasSource has an estimate
   *  for it; else the same one. If given, `accBias` gets that estimate's
   *  accelerometer bias (zero if none). Caller holds imu_state_mtx_. */
  [[nodiscard]] mrpt::obs::CObservationIMU::ConstPtr imuBiasCorrected(
    const mrpt::obs::CObservationIMU::ConstPtr & imu, mrpt::math::TVector3D * accBias = nullptr);

  void onGPS(const CObservation::ConstPtr & o);
  void onGPSImpl(const CObservation::ConstPtr & o);

  /// Counts and reports (throttled) an observation dropped as invalid input.
  void dropInvalidInput(const CObservation & o, const InvalidInputError & e);
  std::atomic<std::size_t> invalid_input_count_{0};

  /// Scans skipped by Parameters::min_time_between_scans since construction.
  std::atomic<std::size_t> min_time_skipped_count_{0};

  /// Scans skipped by Parameters::adaptive_decimation since construction.
  std::atomic<std::size_t> adaptive_skipped_count_{0};
  /// Why the others were processed, by reason, since construction. Protected
  /// by state_mtx_.
  std::map<std::string, std::size_t> adaptive_process_reasons_;

  /// Parameters::adaptive_decimation: whether to skip this scan. Called with
  /// state_mtx_ held, after the scan's IMU readings were consumed up to
  /// `imuCoverageEndTime`.
  bool adaptiveDecimationSkips(
    const mrpt::obs::CObservation & obs, const std::optional<double> & imuCoverageEndTime);

  // Adaptive threshold method:
  void doUpdateAdaptiveThreshold();

  void doInitializeEstimatedObservationRadius(const mrpt::obs::CObservation & o);
  /// Returns false if there is no initial radius yet, or no layer of `m` had
  /// usable points, so nothing was updated.
  bool doUpdateEstimatedObservationRadius(const mp2p_icp::metric_map_t & m);

  /// Returns false if the scan/observation is not valid:
  bool doCheckIsValidObservation(const mp2p_icp::metric_map_t & m);

  void updatePipelineDynamicVariables(const mrpt::Clock::time_point & stamp);
  void updatePipelineTwistVariables(const mrpt::math::TTwist3D & tw);
  void updatePipelineDynamicVariablesRobotPoseOnly();

  /// All these methods read state_, so the caller must own state_mtx_ and pass
  /// its lock object down, which they assert on entry.
  void updateVisualization(
    const mp2p_icp::metric_map_t & currentObservation,
    const mrpt::maps::CPointsMap::Ptr & deskewedCloud, std::unique_lock<std::mutex> & lckState);

  void updateVisualizationInitVehFrame();
  void updateVisualizationCurrentObservation(
    const mp2p_icp::metric_map_t & currentObservation,
    const mrpt::maps::CPointsMap::Ptr & deskewedCloud);
  /// Only decides *whether* to refresh the local map view and snapshots what
  /// that takes; the O(map size) render itself is enqueued on
  /// worker_viz_local_map_ (see local_map_content_mtx_).
  void updateVisualizationLocalMap();

  /** The vehicle, the last scan and the camera of the local map view. */
  void updateVisualizationLocalMapView(
    const mrpt::maps::CPointsMap::Ptr & deskewedCloud,
    const mrpt::viz::CSetOfObjects::Ptr & glVehicle,
    std::vector<std::function<void()>> & updateTasks);

  /** Draws a local map just replaced by a rebuild in the local map view, if
   *  that is enabled (kept for the GUI checkbox). */
  void showLocalMapBeforeRebuild(const mp2p_icp::metric_map_t::Ptr & oldMap, float pointSize);

  /** Removes it, when the local map changes frame (see invalidateLocalMapRebuild()). */
  void clearLocalMapBeforeRebuild();

  /** Enqueues a task on a viz pool, unless shutting down (then it would throw). */
  bool vizEnqueue(mrpt::WorkerThreadsPool & pool, std::function<void()> task);
  void updateVisualizationPath(std::vector<std::function<void()>> & updateTasks);

  /// Renders the /tf subtree below the configured root frame, as a child of
  /// the vehicle frame (its poses are relative to the robot body). A no-op
  /// unless enabled AND a mola::TransformTreeSource was found at init.
  void updateVisualizationTfTree(
    std::vector<std::function<void()>> & updateTasks, const std::string & vizFrame);
  void updateVisualizationGravityVector(std::vector<std::function<void()>> & updateTasks);
  void updateVisualizationTextLabels();
  void updateVisualizationAlways(std::unique_lock<std::mutex> & lckState);

  void internalBuildGUI();
  mola::gui::Tab buildTabStatus();
  mola::gui::Tab buildTabControl();
  mola::gui::Tab buildTabView();

  void doRemoveCloudsWithDecay();

  /// Movable scene-frame name to draw 3D objects under (see
  /// Visualization::render_in_movable_frame). Empty => draw at the viewport
  /// root (standalone / older mola_kernel).
  [[nodiscard]] std::string vizParentFrame() const;

  void onExternalMapUpdate(const MapSourceBase::MapUpdate & mu);

  /// Applies the latest geo-referencing received by onExternalMapUpdate() to
  /// state_ and, if it has none yet, to the local map. Call with state_mtx_ held.
  void applyReceivedExternalGeoref();
  void onExternalLocalizationUpdate(const LocalizationSourceBase::LocalizationUpdate & lu);

  void doPublishUpdatedLocalization(const mrpt::Clock::time_point & scan_ref_time);

  void doPublishUpdatedLocalMap(const mrpt::Clock::time_point & scan_ref_time);

  /// Runs on worker_publish_local_map_: snapshots `localMap` under
  /// local_map_content_mtx_ and advertises its layers and metadata.
  void publishLocalMapLayers(
    const mp2p_icp::metric_map_t::Ptr & localMap, const std::string & referenceFrame,
    const mrpt::Clock::time_point & stamp);

  /** A deep copy of the map layers, cheap enough to make while holding
   *  local_map_content_mtx_, so that O(map size) work on it (render, publish)
   *  can run outside that mutex. */
  static mp2p_icp::metric_map_t cheapLayerSnapshot(const mp2p_icp::metric_map_t & m);

  /** What the getters and diagnostics report, refreshed at the end of each
   *  scan, so they never wait for state_mtx_, which is held for a whole scan
   *  (seconds during a global search or a map load). */
  struct StatusSnapshot
  {
    std::optional<std::tuple<mrpt::poses::CPose3DPDFGaussian, mrpt::math::TTwist3D>>
      estimated_state;
    double icp_quality = .0;
    std::size_t icp_iterations = 0;
    bool icp_was_good = true;
    std::optional<mrpt::Clock::time_point> last_icp_timestamp;
    std::optional<mrpt::Clock::time_point> last_obs_timestamp;
    std::optional<mrpt::Clock::time_point> last_obs_reception_time;
    double scan_period_sec = .0;
    double average_process_time = .0;
    /// Points per local map layer, or nullopt for layers that are not points
    /// maps (e.g. keyframe maps), whose size has no cheap generic query.
    std::vector<std::pair<std::string, std::optional<std::size_t>>> local_map_layer_points;
    Parameters::Diagnostics diagnostics_thresholds;
  };

  /// Caller must hold state_mtx_.
  void updateStatusSnapshot();
  [[nodiscard]] std::shared_ptr<const StatusSnapshot> statusSnapshot() const;

  std::shared_ptr<const StatusSnapshot> status_snapshot_ = std::make_shared<StatusSnapshot>();
  /// Guards status_snapshot_ (the pointer only: snapshots are immutable).
  mutable std::mutex status_snapshot_mtx_;

  void doPublishDeskewedScan(const mrpt::Clock::time_point & scan_ref_time);

  void doWriteDebugTracesFile(const mrpt::Clock::time_point & scan_ref_time);
  std::optional<std::ofstream> debug_traces_of_;
  /// Columns of debug_traces_of_, fixed by its first row.
  std::vector<std::string> debug_traces_columns_;
  bool debug_traces_new_vars_warned_ = false;

  /// \param simplemapFile Copy of simplemap.save_final_map_to_file, read by
  ///        the caller under state_mtx_.
  void unloadPastSimplemapObservations(
    size_t maxSizeUnloadQueue, const std::string & simplemapFile) const;

  void handleUnloadSinglePastObservation(
    CObservation::Ptr & o, const std::string & simplemapFile) const;

  /** The lazy-load directory of `simplemapFile` ("<map>_Images"), created if
   *  needed, and optionally set as mrpt::io::setLazyLoadPathBase(). */
  std::string prepareLazyLoadDirectory(
    const std::string & simplemapFile, bool setAsLazyLoadPathBase) const;

  /** The observation to store in a simplemap keyframe for `o`: for images, a
   *  copy that refers to an image file (see simplemap.image_format), queued
   *  to be written; else `o` itself. Caller must hold state_mtx_. */
  mrpt::obs::CObservation::Ptr keyframeObservation(
    const mrpt::obs::CObservation::ConstPtr & o) const;

  void onPublishDiagnostics();

  /// REP-107 structured diagnostics, collected by BridgeROS2 at ~1 Hz.
  void getDiagnostics(std::vector<mola::DiagnosticStatusMsg> & status) override;
  void handleInitialLocalization();
  void handleInitialLocalizationStateEstimation();
  /// `stamp`: the time of initPose, if resetting the state estimator
  /// (default: the latest scan).
  void handleInitialLocalizationDoInitFromPose(
    const mrpt::poses::CPose3DPDFGaussian & initPose, bool resetStateEstimator,
    const std::optional<mrpt::Clock::time_point> & stamp = std::nullopt);

  bool isPipelineUsingIMU() const;
  /// Same as isPipelineUsingIMU(), but assumes state_mtx_ is already held by the caller.
  bool isPipelineUsingIMU_locked() const;

  /// Creates the averager of the initial pitch and roll. Requires imu_state_mtx_ to be held.
  void createImuInitializer_locked();

  /// The de-skew filters in some pipelines that use the constant-twist method.
  static std::vector<mp2p_icp_filters::FilterDeskew::Ptr> constantTwistDeskewFilters(
    const std::vector<const mp2p_icp_filters::FilterPipeline *> & pipelines);

  /// See Parameters::deskew_with_imu_if_available. Requires state_mtx_ to be held.
  void switchDeskewToImuIfAvailable_locked();

  /// Clouds that the de-skew filters of the scan pipelines have passed through
  /// without de-skew so far (0 if mp2p_icp does not count them).
  /// \pre state_mtx_ is held by the caller.
  uint64_t cloudsWithoutDeskew_locked() const;
  bool localMapScansAreDeskewed_locked() const;
  void sendLidarScanToProcessQueue(const CObservation::ConstPtr & o);

  /** Hands a LiDAR scan that is ready for processing (i.e. already has the IMU
   *  data it needs for de-skew, when applicable) to the single worker thread.
   *  worker_lidar_'s POLICY_DROP_OLD implements the "drop stale, keep freshest"
   *  policy itself: if the worker is idle the scan starts right away; if it is
   *  busy, this call replaces any older not-yet-started scan still queued
   *  behind it. This method only adds the drop-stats bookkeeping the pool
   *  itself doesn't provide. Safe to call from any thread.
   *  \return The enqueued task's future, so a caller that must not race the
   *          worker (flushPendingLidarScans) can wait on this very scan rather
   *          than on sampled busy counters. */
  std::future<void> submitReadyLidarScanToWorker(
    const CObservation::ConstPtr & o, std::optional<double> imuCoverageEndTime);

  /** The Parameters::drop_stale_scans==false path of the above: waits for the
   *  worker queue to drain, then enqueues, so nothing is ever evicted.
   *  \note The caller must already hold lossless_submit_mtx_. */
  std::future<void> submitLidarScanLossless_locked(
    const CObservation::ConstPtr & o, std::optional<double> imuCoverageEndTime);

  /// Blocks until no scan is waiting in worker_lidar_. Returns false on shutdown.
  bool waitForLidarQueueToDrain();

  /// Enqueues a scan on worker_lidar_, tracked by lidar_tasks_alive_.
  std::future<void> enqueueLidarScan(
    const CObservation::ConstPtr & o, std::optional<double> imuCoverageEndTime);

  /// Number of LiDAR scans currently running or queued on worker_lidar_ (0, 1, or 2).
  int pendingLidarScanCount() const;

  /** Releases to the worker every LiDAR scan on worker_lidar_wait_for_imu_list_
   *  whose whole time span is already covered by received IMU data (i.e.
   *  latest_imu_time_ has reached the scan's own IMU coverage end time).
   *  On an IMU catch-up burst several scans can qualify at
   *  once; only the freshest is submitted (the pool would drop the rest anyway).
   *  Takes no heavy locks (only the wait-list mutex + atomics), so it can run on
   *  the sensor-input thread while onLidar holds state_mtx_; this decouples scan
   *  release from IMU-worker processing latency. No-op for LO (empty wait list). */
  void releaseReadyLidarScansToWorker();

  /** With InitLocalization::Auto, whether a scan must be kept until the first
   *  IMU reading arrives. Once the wait is over without any, releases the scans
   *  kept so far. */
  [[nodiscard]] bool keepScanUntilFirstImu(double scanTime);

  /** Common implementation of releaseReadyLidarScansToWorker() and
   *  flushPendingLidarScans(): releases every waiting scan whose IMU coverage
   *  end time is not beyond \a upToImuTime, the oldest \a maxScans of them at
   *  most. Passing infinity releases them all, which is what "no more input is
   *  coming" means.
   *  \return The submitted scan's future, or an invalid future if none was. */
  std::future<void> releaseLidarScansToWorker(
    double upToImuTime, std::size_t maxScans = std::numeric_limits<std::size_t>::max());
  mp2p_icp::metric_map_t::Ptr observationFromRawSensor(const mrpt::obs::CSensoryFrame & sf);

  /** Adds \a dt [s] to the per-point times ("t") of every point layer that
   *  has them. Used to bring the clouds of several LiDARs to a common
   *  reference time before merging them. */
  static void shiftPointTimes(mp2p_icp::metric_map_t & m, double dt);

  /** Applies the per-point time outlier filter of the observation's sensor
   *  (created on first use in state_.point_time_filters, which learns from it)
   *  to the point layers of `m`, the points of that observation alone. */
  PointTimeOutlierFilter::Result rejectPointTimeOutliers(
    const mrpt::obs::CObservation & o, mp2p_icp::metric_map_t & m);

  /// The point cloud layers of `m`.
  static std::vector<mrpt::maps::CPointsMap *> pointCloudLayers(mp2p_icp::metric_map_t & m);

  /** Applies a correction to the points of observation `o`, in `m`. */
  static void applyRayCorrectionTo(
    mp2p_icp::metric_map_t & m, const mrpt::obs::CObservation & o,
    const RayCorrection & correction);

  void initRayCorrection();

  /** After a registered scan, if the ray correction is to be learned. With several
   * LiDARs it is not: each one has its own error. Caller holds state_mtx_.
   * \param deskewed Its points, if any. */
  void updateRayCorrection(
    const mrpt::obs::CSensoryFrame & sf, const mrpt::maps::CPointsMap::Ptr & deskewed,
    const mrpt::Clock::time_point & scanTime);

  /** Gives the registered pose of this scan to the meter of the bend, to adjust
   * the size of the correction. Caller holds state_mtx_. */
  void updateBend(const mrpt::obs::CSensoryFrame & sf, const mrpt::Clock::time_point & scanTime);

  /** Sets the correction in use from what is learned. */
  void setLearnedRayCorrection();

  /** Gives a registered scan to the tracker of the ray errors, and takes its
   * correction. Caller holds state_mtx_. */
  void learnRayCorrection(
    const mrpt::obs::CSensoryFrame & sf, const mrpt::maps::CPointsMap & deskewed,
    const RayCorrection & appliedToThem, const mrpt::Clock::time_point & scanTime);

  void logRayCorrectionTotals() const;

  mrpt::obs::CSensoryFrame collectRawObservations(const mrpt::obs::CObservation::ConstPtr & obs);

  void onInitializePersistentState();

  /** Loads the local map (and optional simplemap) from the paths stored in
   *  params_.local_map_updates.load_existing_local_map and
   *  params_.simplemap.load_existing_simple_map.
   *  Safe to call from initialize_frontend() (startup) or from spinOnce()
   *  (deferred). Acquires its own locks internally.
   */
  void doPreloadLocalMap();

  /// True when map loading has been deferred to spinOnce() via load_map_after_gui_init.
  std::atomic_bool pending_preload_map_{false};

  void doUpdateSimpleMap(
    const mrpt::obs::CSensoryFrame & sf, bool distance_enough_sm,
    const mp2p_icp::metric_map_t::Ptr & observation, const mrpt::Clock::time_point & scan_ref_time,
    const mrpt::maps::CPointsMap::Ptr & deskewedCloud);

  /** Sets the odometry's entries of the keyframe metadata (frame bbox, the
   *  local velocity buffer and twist needed for a precise later de-skew) in
   *  the "metadata" CObservationComment of a keyframe's sensory frame, which
   *  is added if it has none. Shared by the self-built simplemap and the
   *  shared-keyframe-map push so both carry the same per-keyframe velocity
   *  window. */
  void appendKeyframeMetadataObs(
    mrpt::obs::CSensoryFrame & keyframe_obs, const mrpt::Clock::time_point & scan_ref_time,
    const mp2p_icp::metric_map_t & observation);
};

namespace detail
{
template <typename T, std::size_t... Is>
constexpr std::array<T, sizeof...(Is)> create_array(
  T value, [[maybe_unused]] std::index_sequence<Is...> seq)
{
  // cast Is to void to remove the warning: unused value
  return {{(static_cast<void>(Is), value)...}};
}
}  // namespace detail

template <std::size_t N, typename T>
constexpr std::array<T, N> create_array(const T & value)
{
  return detail::create_array(value, std::make_index_sequence<N>());
}
}  // namespace mola

/** Feature macro: LidarOdometry::setLocalMapScanCallback() is available */
#define MOLA_LO_HAS_LOCAL_MAP_SCAN_CALLBACK 1

MRPT_ENUM_TYPE_BEGIN_NAMESPACE(mola, mola::InitLocalization)
MRPT_FILL_ENUM(InitLocalization::FixedPose);
MRPT_FILL_ENUM(InitLocalization::FromStateEstimator);
MRPT_FILL_ENUM(InitLocalization::PitchAndRollFromIMU);
MRPT_FILL_ENUM(InitLocalization::Auto);
MRPT_ENUM_TYPE_END()
