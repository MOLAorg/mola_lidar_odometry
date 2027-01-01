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

// MOLA:
#include <mola_relocalization/relocalization.h>
#include <mola_yaml/yaml_helpers.h>

// MP2P_ICP:
#include <mp2p_icp/IcpPrepareCapable.h>
#include <mp2p_icp/Results.h>
#include <mp2p_icp/icp_pipeline_from_yaml.h>
#include <mp2p_icp_filters/FilterMerge.h>

// MRPT:
#include <mrpt/core/get_env.h>
#include <mrpt/system/filesystem.h>

// Std:
#include <algorithm>
#include <array>
#include <sstream>
#include <utility>

namespace mola
{

namespace
{
void load_icp_set_of_params(
  LidarOdometry::Parameters::ICP_case & out, const mrpt::containers::yaml & cfg)
{
  const auto [icp, params] = mp2p_icp::icp_pipeline_from_yaml(cfg);

  out.icp = icp;
  out.icp_parameters = params;
}
}  // namespace

void LidarOdometry::initialize_frontend(const Yaml & c)
{
  MRPT_TRY_START

  this->setLoggerName("LidarOdometry");

  // make a copy of the initialization, for use in reset()
  lastInitConfig_ = c;

  {
    auto lckState = mrpt::lockHelper(state_mtx_);
    // This block builds the generators/pipelines and attaches them to the
    // parameter source, all of which the sensor-input thread reaches without
    // state_mtx_ (sensors may already be feeding by now):
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);

    // One-shot deprecation warning for the legacy *_sensor_* names. Aliases
    // are still honored (dynamic variables are double-published; the *_sensor_*
    // YAML param keys fall back via cfg.getOrDefault below), so old pipelines
    // keep working, but we nudge users to migrate. Scope-limited substring scan
    // over the serialized config covers embedded pipeline blocks
    // (observations_deskew_pass, localmap_generator, etc.) without parsing
    // them again.
    {
      std::stringstream ss;
      ss << c;
      const std::string serialized = ss.str();
      const auto found = [&](const char * needle) {
        return serialized.find(needle) != std::string::npos;
      };
      if (
        found("ESTIMATED_SENSOR_MAX_RANGE") || found("INSTANTANEOUS_SENSOR_MAX_RANGE") ||
        found("max_sensor_range_filter_coefficient") || found("absolute_minimum_sensor_range")) {
        MRPT_LOG_WARN(
          "Your YAML pipeline references one or more deprecated *_sensor_* "
          "names (ESTIMATED_SENSOR_MAX_RANGE, INSTANTANEOUS_SENSOR_MAX_RANGE, "
          "max_sensor_range_filter_coefficient, absolute_minimum_sensor_range). "
          "They are aliases of ESTIMATED_OBSERVATION_RADIUS, "
          "INSTANTANEOUS_OBSERVATION_RADIUS, observation_radius_filter_coefficient, "
          "absolute_minimum_observation_radius respectively (all measured from "
          "base_link, not from the sensor) and will be removed in a future "
          "release. Please rename references in your pipeline files.");
      }
    }

    // Environment variables that no shipped pipeline reads any more: a value
    // left in the environment would otherwise have no effect and no feedback.
    // A custom pipeline may still read them, hence a warning only.
    {
      const std::array<std::pair<const char *, const char *>, 4> retiredVars = {{
        {"MOLA_CLOUD_DECIMATION_VOXEL_SIZE",
         "use MOLA_CLOUD_DECIMATION_VOXEL_SIZE_MAP and MOLA_CLOUD_DECIMATION_VOXEL_SIZE_ICP"},
        {"MOLA_LO_ROBUST_KERNEL_PARAM",
         "use MOLA_LO_ROBUST_KERNEL_SCALE, which is the square root of the old value"},
        {"MOLA_MAP_MODE",
         "set MOLA_ODOMETRY_PIPELINE_YAML to lidar3d-gicp.yaml for the point map alone"},
        {"MOLA_ICP_POINTS",
         "use MOLA_CLOUD_DECIMATION_VOXEL_SIZE_ICP and MOLA_DECIMATE_METHOD_ICP"},
      }};
      for (const auto & [name, hint] : retiredVars) {
        if (!mrpt::get_env<std::string>(name, "").empty()) {
          MRPT_LOG_WARN_STREAM(
            "Environment variable "
            << name << " is set, but no shipped pipeline reads it any more: " << hint << ".");
        }
      }
    }

    // Load params:
    const auto cfg = c["params"];
    MRPT_LOG_DEBUG_STREAM("Loading these params:\n" << cfg);

    if (auto pipelineName = cfg.getOrDefault<std::string>("pipeline_name", "");
        !pipelineName.empty()) {
      MRPT_LOG_INFO_FMT(
        "\n"
        "┌──────────────────────────────────────────────────────────────┐\n"
        "│              USING THIS LIDAR-ODOMETRY PIPELINE              │\n"
        "├──────────────────────────────────────────────────────────────┤\n"
        "│  %59s │\n"
        "└──────────────────────────────────────────────────────────────┘\n",
        pipelineName.c_str());
    }

    ENSURE_YAML_ENTRY_EXISTS(cfg, "lidar_sensor_labels");
    std::vector<std::regex> lidarLabels;
    if (cfg["lidar_sensor_labels"].isSequence()) {
      const auto lsl = cfg["lidar_sensor_labels"].asSequenceRange();
      for (const auto & sl : lsl) {
        const auto s = sl.as<std::string>();
        MRPT_LOG_DEBUG_STREAM("Adding as input lidar sensor label: " << s);
        lidarLabels.emplace_back(s);
      }
    } else {
      ASSERT_(cfg["lidar_sensor_labels"].isScalar());
      const auto s = cfg["lidar_sensor_labels"].as<std::string>();
      MRPT_LOG_DEBUG_STREAM("Adding as input lidar sensor label: " << s);
      lidarLabels.emplace_back(s);
    }
    ASSERT_(!lidarLabels.empty());
    // reset() runs this again with the same configuration: keep the list
    // then, since the input thread may be iterating over it.
    if (params_.lidar_sensor_labels.empty()) {
      params_.lidar_sensor_labels = std::move(lidarLabels);
    }

    // Obs2map merge pipeline:
    ASSERT_(c["insert_observation_into_local_map"].isSequence());
    // Create, and copy my own verbosity level:
    state_.obs2map_merge = mp2p_icp_filters::filter_pipeline_from_yaml(
      c["insert_observation_into_local_map"], this->getMinLoggingLevel());

    // Attach to the parameter source for dynamic parameters:
    mp2p_icp::AttachToParameterSource(state_.obs2map_merge, state_.parameter_source);

    ASSERT_(!state_.obs2map_merge.empty());

    // Optional: more insertion pipelines between keyframes, each with its own
    // distance policy:
    auto & between = state_.obs2map_merge_between_keyframes;
    between.clear();
    for (const auto & key :
         Parameters::MapUpdateOptions::numberedKeys(c, "insert_observation_between_keyframes")) {
      // Its policy: `between_keyframes`, `between_keyframes_2`...
      const std::string policy = key.substr(std::string("insert_observation_").size());
      ASSERT_(c[key].isSequence());
      ASSERTMSG_(
        cfg.has("local_map_updates") && cfg["local_map_updates"].has(policy) &&
          !cfg["local_map_updates"][policy].isNullNode(),
        "`" + key + "` needs `params.local_map_updates." + policy + "`");
#if !defined(MP2P_ICP_HAS_MERGE_MIN_DISTANCE)
      // FilterMerge would ignore that parameter, and insert the scans whole:
      const auto filters = c[key].asSequence();
      if (std::any_of(filters.begin(), filters.end(), [](const auto & f) {
            const mrpt::containers::yaml filter(f);
            return filter["params"].has("min_distance_to_target");
          })) {
        MRPT_LOG_WARN_STREAM(
          "`" << key << "` is not used: it needs a newer mp2p_icp, whose FilterMerge has "
              << "`min_distance_to_target`");
        between.emplace_back();
        continue;
      }
#endif
      between.push_back(
        mp2p_icp_filters::filter_pipeline_from_yaml(c[key], this->getMinLoggingLevel()));
      mp2p_icp::AttachToParameterSource(between.back(), state_.parameter_source);
    }

    // Deskew for visualization in fallback mode (see gicp.yaml comments)
    // If not specified, the "raw" cloud will be shown instead of the de-skewed one.
    if (c.has("observations_filter_deskew_for_visualization")) {
      ASSERT_(c["observations_filter_deskew_for_visualization"].isSequence());
      // Create, and copy my own verbosity level:
      state_.obsDeskewForViz = mp2p_icp_filters::filter_pipeline_from_yaml(
        c["observations_filter_deskew_for_visualization"], this->getMinLoggingLevel());

      // Attach to the parameter source for dynamic parameters and IMU-velocities:
      mp2p_icp::AttachToParameterSource(state_.obsDeskewForViz, state_.parameter_source);

      ASSERT_(!state_.obsDeskewForViz.empty());
    }

    // Other sensors:
    if (cfg.has("imu_sensor_label")) {
      params_.imu_sensor_label = cfg["imu_sensor_label"].as<std::string>();
    }

    if (cfg.has("gnss_sensor_label")) {
      params_.gnss_sensor_label = cfg["gnss_sensor_label"].as<std::string>();
    }

    if (cfg.has("attitude_imu_sensor_label")) {
      const auto label = cfg["attitude_imu_sensor_label"].as<std::string>();
      if (!label.empty()) {
        params_.attitude_imu_sensor_label = label;
      }
    }

    if (cfg.has("use_imu_bias_source")) {
      params_.use_imu_bias_source = cfg["use_imu_bias_source"].as<bool>();
    }
    if (cfg.has("remove_imu_acc_bias")) {
      params_.remove_imu_acc_bias = cfg["remove_imu_acc_bias"].as<bool>();
    }

    if (cfg.has("deskew_odometry_sensor_label")) {
      const auto label = cfg["deskew_odometry_sensor_label"].as<std::string>();
      if (!label.empty()) {
        params_.deskew_odometry_sensor_label = label;
      }
    }

    ASSERT_(cfg.has("local_map_updates"));
    params_.local_map_updates.initialize(cfg["local_map_updates"], params_);

    if (cfg.has("multiple_lidars")) {
      params_.multiple_lidars.initialize(cfg["multiple_lidars"], params_);
    }

    if (cfg.has("point_time_outliers")) {
      const auto & pto = cfg["point_time_outliers"];
      auto & p = params_.point_time_outliers;
      p.enabled = pto.getOrDefault("enabled", p.enabled);
      p.window_length = pto.getOrDefault("window_length", p.window_length);
      p.min_window_length = pto.getOrDefault("min_window_length", p.min_window_length);
      p.margin_ratio = pto.getOrDefault("margin_ratio", p.margin_ratio);
      p.min_margin = pto.getOrDefault("min_margin", p.min_margin);
      p.validate();
    }

    // this one is std::optional
    {
      const std::string key = "write_debug_icp_log_if_quality_under";
      if (cfg.has(key) && !cfg[key].isNullNode() && !cfg[key].as<std::string>().empty()) {
        params_.write_debug_icp_log_if_quality_under.emplace(cfg[key].as<double>());
      }
    }

    YAML_LOAD_OPT(params_, min_time_between_scans, double);
    YAML_LOAD_REQ(params_, min_icp_goodness, double);
    YAML_LOAD_OPT(params_, min_icp_goodness_at_start, double);
    YAML_LOAD_OPT(params_, max_icp_iterations_without_motion_model, uint32_t);
    YAML_LOAD_OPT(params_, only_first_matcher_without_motion_model, bool);
    YAML_LOAD_OPT(params_, icp_prior_weight, double);
    YAML_LOAD_OPT(params_, max_registration_mahalanobis, double);
    // Accept the deprecated *_sensor_* keys as fallbacks before reading the new
    // canonical names, so a YAML that only sets the old key keeps working and a
    // YAML that sets both lets the new key win.
    params_.observation_radius_filter_coefficient = cfg.getOrDefault<double>(
      "max_sensor_range_filter_coefficient", params_.observation_radius_filter_coefficient);
    params_.absolute_minimum_observation_radius = cfg.getOrDefault<double>(
      "absolute_minimum_sensor_range", params_.absolute_minimum_observation_radius);
    YAML_LOAD_OPT(params_, observation_radius_filter_coefficient, double);
    YAML_LOAD_OPT(params_, absolute_minimum_observation_radius, double);
    YAML_LOAD_OPT(params_, observation_radius_quantile, double);
    YAML_LOAD_OPT(params_, observation_radius_quantile_max_samples, uint32_t);
    ASSERT_GT_(params_.observation_radius_quantile, 0.0);
    ASSERT_LE_(params_.observation_radius_quantile, 1.0);
    YAML_LOAD_OPT(params_, observation_radius_outlier_ratio, double);
    ASSERT_GE_(params_.observation_radius_outlier_ratio, 0.0);
    YAML_LOAD_OPT(params_, observation_radius_layer, std::string);
    if (cfg.has("sparse_scan_refilter")) {
      params_.sparse_scan_refilter.initialize(cfg["sparse_scan_refilter"]);
    }
    if (cfg.has("ray_correction")) {
      params_.ray_correction.initialize(cfg["ray_correction"]);
    }
    YAML_LOAD_OPT(params_, start_active, bool);

    YAML_LOAD_OPT(params_, max_lidar_queue_before_drop, uint32_t);
    YAML_LOAD_OPT(params_, max_time_to_wait_for_imu, double);
    YAML_LOAD_OPT(params_, gnss_queue_max_size, uint32_t);
    YAML_LOAD_OPT(params_, imu_queue_max_size, uint32_t);
    YAML_LOAD_OPT(params_, min_motion_model_xyz_cov_inv, double);
    YAML_LOAD_OPT(params_, motion_model_max_extra_acceleration, double);
    YAML_LOAD_OPT(params_, motion_model_max_speed, double);

    YAML_LOAD_OPT(params_, optimize_twist, bool);
    YAML_LOAD_OPT(params_, optimize_twist_rerun_min_trans, double);
    YAML_LOAD_OPT(params_, optimize_twist_rerun_min_rot_deg, double);
    YAML_LOAD_OPT(params_, optimize_twist_max_corrections, size_t);

    if (cfg.has("deskew_with_imu_if_available")) {
      const auto v = cfg["deskew_with_imu_if_available"].as<std::string>();
      params_.deskew_with_imu_if_available = v == "auto" || v == "true";
    }

    YAML_LOAD_OPT(params_, publish_reference_frame, std::string);
    YAML_LOAD_OPT(params_, state_estimator_frame, std::string);
    YAML_LOAD_OPT(params_, publish_vehicle_frame, std::string);
    YAML_LOAD_OPT(params_, publish_deskewed_scans, bool);

    if (cfg.has("adaptive_threshold")) {
      auto & at = params_.adaptive_threshold;
      at.initialize(cfg["adaptive_threshold"]);

      // The controller saturates sigma into [min_motion, maximum_sigma] at
      // its first update anyway: start inside the bounds too.
      const double clampedInitialSigma =
        std::clamp(at.initial_sigma, at.min_motion, at.maximum_sigma);
      if (clampedInitialSigma != at.initial_sigma) {
        MRPT_LOG_WARN_FMT(
          "adaptive_threshold: initial_sigma (%.3f) is outside [min_motion, maximum_sigma] = "
          "[%.3f, %.3f], using %.3f instead.",
          at.initial_sigma, at.min_motion, at.maximum_sigma, clampedInitialSigma);
        at.initial_sigma = clampedInitialSigma;
      }
    }

    if (cfg.has("stall_recovery")) {
      params_.stall_recovery.initialize(cfg["stall_recovery"]);
    }

    if (cfg.has("gyro_rotation_prior")) {
      params_.gyro_rotation_prior.initialize(cfg["gyro_rotation_prior"]);
    }

    if (cfg.has("prior_cov_from_innovation")) {
      params_.prior_cov_from_innovation.initialize(cfg["prior_cov_from_innovation"]);
#if !defined(MP2P_ICP_HAS_MEASUREMENT_INFORMATION)
      if (params_.prior_cov_from_innovation.enabled) {
        MRPT_LOG_WARN(
          "prior_cov_from_innovation: this mp2p_icp does not report the pairing information; "
          "the option has no effect.");
      }
#endif
    }

    if (cfg.has("adaptive_decimation")) {
      params_.adaptive_decimation.initialize(cfg["adaptive_decimation"]);
    }
    if (params_.adaptive_decimation.enabled && params_.multiple_lidars.lidar_count > 1) {
      MRPT_LOG_WARN(
        "adaptive_decimation is ignored with multiple_lidars.lidar_count > 1: per-sensor "
        "decisions could break the LiDAR groups.");
      params_.adaptive_decimation.enabled = false;
    }
    if (params_.adaptive_decimation.enabled && !params_.gyro_rotation_prior.enabled) {
      MRPT_LOG_WARN(
        "adaptive_decimation is ignored without gyro_rotation_prior: the rotation of the skipped "
        "scans would not reach the registration.");
      params_.adaptive_decimation.enabled = false;
    }

    if (cfg.has("diagnostics")) {
      params_.diagnostics.initialize(cfg["diagnostics"]);
    }

    if (cfg.has("learned_covariance")) {
      params_.learned_covariance.initialize(cfg["learned_covariance"]);
    }
    if (params_.learned_covariance.enabled()) {
#if defined(MOLA_LO_HAS_MP2P_LEARNED_COVARIANCE)
      const auto & lc = params_.learned_covariance;
      mp2p_icp::LearnedCovarianceEstimator::Parameters lcp;
      lcp.model_file = lc.model_file;
      lcp.window_scans = lc.window_scans;
      lcp.context = lc.context;
      state_.learned_cov = std::make_shared<mp2p_icp::LearnedCovarianceEstimator>(lcp);
      MRPT_LOG_INFO_STREAM(
        "Learned registration covariance: " << state_.learned_cov->model().numMembers()
                                            << " members from '" << lc.model_file << "' ("
                                            << state_.learned_cov->model().note() << ")");
#else
      THROW_EXCEPTION(
        "learned_covariance.model_file is set, but this build of mp2p_icp has no "
        "LearnedCovarianceEstimator");
#endif
    }

    if (cfg.has("visualization")) {
      params_.visualization.initialize(cfg["visualization"]);
    }

    YAML_LOAD_OPT(params_, pipeline_profiler_enabled, bool);
    YAML_LOAD_OPT(params_, icp_profiler_enabled, bool);
    YAML_LOAD_OPT(params_, icp_profiler_full_history, bool);
    YAML_LOAD_OPT(params_, drop_stale_scans, bool);

    if (!params_.drop_stale_scans) {
      MRPT_LOG_INFO(
        "drop_stale_scans=false: the input queue will BLOCK instead of keeping only the "
        "freshest scan. Intended for offline batch runs, where a lossless, reproducible "
        "replay matters more than keeping up with the clock.");
    }

    if (cfg.has("simplemap")) {
      params_.simplemap.initialize(cfg["simplemap"], params_);
    }
    createKeyframeAttachSources();

    if (cfg.has("estimated_trajectory")) {
      params_.estimated_trajectory.initialize(cfg["estimated_trajectory"]);
    }

    if (cfg.has("debug_traces")) {
      params_.debug_traces.initialize(cfg["debug_traces"]);
    }

    if (cfg.has("observation_validity_checks")) {
      params_.observation_validity_checks.initialize(cfg["observation_validity_checks"]);
    }

    if (cfg.has("imu_gravity_correction")) {
      const auto & igc = cfg["imu_gravity_correction"];

      // The IMU verticality constraint of the registration was removed. Its
      // keys are accepted, so that older pipeline files still load, but ignored:
      if (igc.isMap()) {
        std::string ignored;
        for (const auto & [k, v] : igc.asMapRange()) {
          if (const auto key = k.as<std::string>(); key != "map_gravity") {
            ignored += (ignored.empty() ? "" : ", ") + key;
          }
        }
        if (!ignored.empty()) {
          MRPT_LOG_WARN_STREAM(
            "imu_gravity_correction: ignoring the removed parameter(s) "
            << ignored
            << ": the registration has no IMU verticality constraint any more. "
               "Remove them from the pipeline file.");
        }
      }

      params_.imu_gravity_correction.initialize(igc);

      if (params_.imu_gravity_correction.map_gravity.enabled) {
        state_.map_gravity.estimator.parameters.load_from(
          params_.imu_gravity_correction.map_gravity.estimator_params);
        const auto & mg = params_.imu_gravity_correction.map_gravity;
        MRPT_LOG_INFO_FMT(
          "imu_gravity_correction.map_gravity enabled (log_only=%s, relevel_map_frame=%s).",
          mg.log_only ? "true" : "false", mg.relevel_map_frame ? "true" : "false");
      }
    }

    if (c.has("initial_localization")) {
      params_.initial_localization.initialize(c["initial_localization"]);
    }

    // Watch for legacy (mola_lidar_odometry version <0.5.0) organization:
    if (c.has("navstate_fuse_params")) {
      THROW_EXCEPTION(
        "It seems you are using a legacy mola_lo pipeline config file. Please, refer to release "
        "notes for mola_lidar_odometry 0.5.0");
    }

    ENSURE_YAML_ENTRY_EXISTS(c, "icp_settings_with_vel");
    load_icp_set_of_params(params_.icp[AlignKind::RegularOdometry], c["icp_settings_with_vel"]);

    if (c.has("icp_settings_without_vel")) {
      load_icp_set_of_params(params_.icp[AlignKind::NoMotionModel], c["icp_settings_without_vel"]);
    } else {
      // Default: use the regular ICP settings, maybe with more iterations and
      // without the secondary matchers:
      auto & icpCase = params_.icp[AlignKind::NoMotionModel];
      icpCase = params_.icp[AlignKind::RegularOdometry];
      if (params_.only_first_matcher_without_motion_model) {
        load_icp_set_of_params(icpCase, c["icp_settings_with_vel"]);
        auto & matchers = icpCase.icp->matchers();
        for (size_t i = 1; i < matchers.size(); i++) {
          matchers[i]->enabled = false;
        }
      }
      icpCase.icp_parameters.maxIterations = std::max(
        icpCase.icp_parameters.maxIterations, params_.max_icp_iterations_without_motion_model);
    }

#if !defined(MOLA_RELOCALIZATION_HAS_SCAN_SEARCH)
    ASSERTMSG_(
      !params_.initial_localization.global_search.after_gap,
      "initial_localization.global_search.after_gap needs a newer version of mola_relocalization");
#endif

    // Own ICP pipeline instances for the global searches of the pose:
    if (
      params_.initial_localization.global_search.enabled ||
      params_.initial_localization.global_search.after_gap) {
      const auto & icpCfg = c.has("icp_settings_without_vel") ? c["icp_settings_without_vel"]
                                                              : c["icp_settings_with_vel"];
      const auto [icp, icpParams] = mp2p_icp::icp_pipeline_from_yaml(icpCfg);
      state_.global_search_icp = icp;
      state_.global_search_icp_params = icpParams;
      state_.global_search_param_source = std::make_shared<mp2p_icp::ParameterSource>();
      icp->attachToParameterSource(*state_.global_search_param_source);

      const auto [refineIcp, refineIcpParams] = mp2p_icp::icp_pipeline_from_yaml(icpCfg);
      (void)refineIcpParams;
      state_.global_search_refine_icp = refineIcp;
      state_.global_search_refine_param_source = std::make_shared<mp2p_icp::ParameterSource>();
      refineIcp->attachToParameterSource(*state_.global_search_refine_param_source);
    }

    for (auto & [kind, icpCase] : params_.icp) {
      icpCase.icp->profiler().enable(params_.icp_profiler_enabled);
      icpCase.icp->profiler().enableKeepWholeHistory(params_.icp_profiler_full_history);

      // Attach all ICP instances to the parameter source for dynamic
      // parameters:
      icpCase.icp->attachToParameterSource(state_.parameter_source);

      // Attach final filter pipeline:
      // (mostly to save space & CPU when logging to disk)
      icpCase.icp_parameters.functor_before_logging_local = [this](mp2p_icp::metric_map_t & m) {
        const ProfilerEntry tle(profiler_, "icp_functor_before_logging");

        mp2p_icp_filters::apply_filter_pipeline(state_.pc_filter3, m, profiler_);
      };
    }
    // system-wide profiler:
    profiler_.enable(params_.pipeline_profiler_enabled);

    // Create lidar segmentation algorithm:
    {
      const ProfilerEntry tle(profiler_, "filterPointCloud_initialize");

      // Observation -> map generator:
      if (c.has("observations_generator") && !c["observations_generator"].isNullNode()) {
        // Create, and copy my own verbosity level:
        state_.obs_generators = mp2p_icp_filters::generators_from_yaml(
          c["observations_generator"], this->getMinLoggingLevel());
      } else {
        MRPT_LOG_WARN(
          "Using default mp2p_icp_filters::Generator for "
          "observations since no YAML 'observations_generator' entry "
          "was given");

        auto defaultGen = mp2p_icp_filters::Generator::Create();
        defaultGen->initialize({});
        state_.obs_generators.push_back(defaultGen);
      }

      // Attach to the parameter source for dynamic parameters:
      mp2p_icp::AttachToParameterSource(state_.obs_generators, state_.parameter_source);

      if (c.has("observations_filter_adjust_timestamps")) {
        // Create, and copy my own verbosity level:
        state_.pc_filterAdjustTimes = mp2p_icp_filters::filter_pipeline_from_yaml(
          c["observations_filter_adjust_timestamps"], this->getMinLoggingLevel());

        // Attach to the parameter source for dynamic parameters:
        mp2p_icp::AttachToParameterSource(state_.pc_filterAdjustTimes, state_.parameter_source);
      } else {
        MRPT_LOG_WARN(
          "No YAML entry 'observations_filter_adjust_timestamps', this "
          "filter stage will have no effect.");
      }

      if (c.has("observations_prefilter_file")) {
        if (const auto prefilterFile = c["observations_prefilter_file"].as<std::string>();
            !prefilterFile.empty()) {
          ASSERT_FILE_EXISTS_(prefilterFile);

          const auto prefilterYaml = mrpt::containers::yaml::FromFile(prefilterFile);

          // Create, and copy my own verbosity level:
          state_.pc_prefilter =
            mp2p_icp_filters::filter_pipeline_from_yaml(prefilterYaml, this->getMinLoggingLevel());

          // Attach to the parameter source for dynamic parameters:
          mp2p_icp::AttachToParameterSource(state_.pc_prefilter, state_.parameter_source);
        }
      }

      // Early deskew pass:
      if (c.has("observations_deskew_pass")) {
        state_.pc_deskew = mp2p_icp_filters::filter_pipeline_from_yaml(
          c["observations_deskew_pass"], this->getMinLoggingLevel());
        mp2p_icp::AttachToParameterSource(state_.pc_deskew, state_.parameter_source);
      } else {
        MRPT_LOG_WARN(
          "No YAML entry 'observations_deskew_pass', this "
          "filter stage will have no effect.");
      }

      if (c.has("observations_filter_1st_pass")) {
        // Create, and copy my own verbosity level:
        state_.pc_filter1 = mp2p_icp_filters::filter_pipeline_from_yaml(
          c["observations_filter_1st_pass"], this->getMinLoggingLevel());

        // Attach to the parameter source for dynamic parameters:
        mp2p_icp::AttachToParameterSource(state_.pc_filter1, state_.parameter_source);
      } else {
        MRPT_LOG_WARN(
          "No YAML entry 'observations_filter_1st_pass', this "
          "filter stage will have no effect.");
      }

      if (c.has("observations_filter_2nd_pass")) {
        // Create, and copy my own verbosity level:
        state_.pc_filter2 = mp2p_icp_filters::filter_pipeline_from_yaml(
          c["observations_filter_2nd_pass"], this->getMinLoggingLevel());

        // Attach to the parameter source for dynamic parameters:
        mp2p_icp::AttachToParameterSource(state_.pc_filter2, state_.parameter_source);
      } else {
        MRPT_LOG_WARN(
          "No YAML entry 'observations_filter_2nd_pass', this "
          "filter stage will have no effect.");
      }

      if (c.has("observations_filter_final_pass")) {
        // Create, and copy my own verbosity level:
        state_.pc_filter3 = mp2p_icp_filters::filter_pipeline_from_yaml(
          c["observations_filter_final_pass"], this->getMinLoggingLevel());

        // Attach to the parameter source for dynamic parameters:
        mp2p_icp::AttachToParameterSource(state_.pc_filter3, state_.parameter_source);
      } else {
        MRPT_LOG_WARN(
          "No YAML entry 'observations_filter_final_pass', this "
          "filter stage will have no effect.");
      }

      // Local map generator:
      if (c.has("localmap_generator") && !c["localmap_generator"].isNullNode()) {
        // Create, and copy my own verbosity level:
        state_.local_map_generators = mp2p_icp_filters::generators_from_yaml(
          c["localmap_generator"], this->getMinLoggingLevel());
      } else {
        std::cout << "[warning] Using default mp2p_icp_filters::Generator "
                     "for the local map since no YAML 'localmap_generator' "
                     "entry was given\n";

        auto defaultGen = mp2p_icp_filters::Generator::Create();
        defaultGen->initialize({});
        state_.local_map_generators.push_back(defaultGen);
      }
      // Attach to the parameter source for dynamic parameters:
      mp2p_icp::AttachToParameterSource(state_.local_map_generators, state_.parameter_source);
    }

    // Parameterizable values in params_:
    params_.attachToParameterSource(state_.parameter_source);

  }  // end of state_mtx_ scope -- release before file I/O below

  // Preload maps (multisession SLAM or localization-only):
  if (
    !params_.local_map_updates.load_existing_local_map.empty() ||
    !params_.simplemap.load_existing_simple_map.empty()) {
    if (params_.local_map_updates.load_map_after_gui_init) {
      MRPT_LOG_INFO(
        "Map loading deferred until after GUI is initialized "
        "(load_map_after_gui_init=true).");
      pending_preload_map_ = true;
    } else {
      doPreloadLocalMap();
    }
  } else if (!params_.local_map_updates.enabled) {
    // Mapping disabled (localization-only) but no preexisting map was configured
    // to load: the local map will remain empty, which will make the first ICP
    // attempt run against an unprepared, empty map instead of building one online.
    MRPT_LOG_ERROR(
      "Mapping is disabled (mapping_enabled=false, localization-only mode) but no "
      "'local_map_updates.load_existing_local_map' (nor a simplemap) was configured to "
      "preload. The local map will remain empty: localization will very likely fail or "
      "crash on the first LiDAR scan. Either provide a map to load, or enable mapping.");
  }

  // Services found in other modules. Under state_mtx_, since a scan queued
  // before a reset() may be processed concurrently:
  auto lckServices = mrpt::lockHelper(state_mtx_);

  // Attach to the state estimation module, which since MOLA-LO v0.5.0,
  // must run as a separate MOLA module:
  {
    auto mods = findService<mola::NavStateFilter>();
    ASSERTMSG_(
      mods.size() == 1,
      "No state estimation MOLA module (mola::NavStateFilter) was found. Please, check your MOLA "
      "system .yaml file");
    state_.navstate_fuse = std::dynamic_pointer_cast<NavStateFilter>(mods[0]);
    ASSERT_(state_.navstate_fuse);
    MRPT_LOG_DEBUG("Attached to the state estimation module");
  }

  initRayCorrection();

  // Optional: a central-map backend (e.g. mola_mapper_3d) accepting
  // keyframe-insertion requests. Unlike navstate_fuse, this is NOT required:
  // most systems still write their own local .simplemap only.
  {
    auto sinks = findService<mola::SharedKeyframeMap>();
    if (!sinks.empty()) {
      state_.shared_keyframe_map_sink = std::dynamic_pointer_cast<SharedKeyframeMap>(sinks[0]);
      MRPT_LOG_DEBUG("Detected a SharedKeyframeMap sink: will push central-map keyframes to it.");
    }
  }
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
  startLocalMapRebuild();
#endif

#if defined(MOLA_LO_HAS_IMU_BIAS_SOURCE)
  // Optional: IMU bias estimates from another module (e.g. the state estimator).
  {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    imu_bias_sources_.clear();
    imu_bias_gui_label_.clear();
    imu_bias_gui_stamp_.reset();
  }
  if (params_.use_imu_bias_source) {
    auto lckImu = mrpt::lockHelper(imu_state_mtx_);
    for (const auto & m : findService<mola::ImuBiasSource>()) {
      if (auto src = std::dynamic_pointer_cast<mola::ImuBiasSource>(m); src) {
        imu_bias_sources_.push_back(src);
      }
    }
    if (!imu_bias_sources_.empty()) {
      MRPT_LOG_DEBUG_STREAM(
        "Detected " << imu_bias_sources_.size() << " IMU bias source(s): gyroscope"
                    << (params_.remove_imu_acc_bias ? " and accelerometer" : "")
                    << " biases will be removed from IMU readings.");
    }
  }
#endif

  // Optional: a data source exposing a /tf tree, used only by the (opt-in)
  // tf-tree visualization. Absent in datasets without /tf, which is fine.
  {
    auto srcs = findService<mola::TransformTreeSource>();
    if (!srcs.empty()) {
      state_.transform_tree_source = std::dynamic_pointer_cast<TransformTreeSource>(srcs[0]);
      MRPT_LOG_DEBUG("Detected a TransformTreeSource: /tf tree visualization is available.");
    } else if (params_.visualization.show_tf_tree) {
      MRPT_LOG_WARN(
        "visualization.show_tf_tree is enabled, but no module in this system provides a "
        "mola::TransformTreeSource: nothing will be drawn.");
    }
  }

  const auto navStateFuse = state_.navstate_fuse;
  lckServices.unlock();

  // If using FromStateEstimator initialization, also subscribe to map updates
  // from the state estimator to receive geo-referencing information.
  // Only once: the callbacks outlive a reset(), which calls initialize() again.
  if (
    params_.initial_localization.method == InitLocalization::FromStateEstimator &&
    !estimator_subscriptions_done_) {
    estimator_subscriptions_done_ = true;

    // The state estimator may also be a MapSourceBase (for geo-ref publishing)
    if (auto mapSrc = std::dynamic_pointer_cast<MapSourceBase>(navStateFuse); mapSrc) {
      mapSrc->subscribeToMapUpdates(
        [this](const MapSourceBase::MapUpdate & mu) { onExternalMapUpdate(mu); });
      MRPT_LOG_DEBUG("Subscribed to state estimator's map updates for geo-referencing");
    }

    // Also subscribe to localization updates for pose convergence checking
    if (auto locSrc = std::dynamic_pointer_cast<LocalizationSourceBase>(navStateFuse); locSrc) {
      locSrc->subscribeToLocalizationUpdates(
        [this](const LocalizationSourceBase::LocalizationUpdate & lu) {
          onExternalLocalizationUpdate(lu);
        });
      MRPT_LOG_DEBUG("Subscribed to state estimator's localization updates");
    }
  }

  {
    auto lckState = mrpt::lockHelper(state_mtx_);
    updateStatusSnapshot();
  }

  // end of initialization:
  {
    auto lckStateFlags = mrpt::lockHelper(state_flags_mtx_);

    state_.initialized = true;
    state_.active = params_.start_active;
  }

  // Make runtime params exposed:
  onExposeParameters();

  // Handle any optional persistent state/settings:
  onInitializePersistentState();

  MRPT_TRY_END
}

void LidarOdometry::doPreloadLocalMap()
{
  // May run deferred from spinOnce(), while the LiDAR worker is running:
  auto lckState = mrpt::lockHelper(state_mtx_);

  if (!params_.local_map_updates.load_existing_local_map.empty()) {
    MRPT_LOG_INFO_STREAM(
      "Loading map from file: '" << params_.local_map_updates.load_existing_local_map << "'...");

    // Guards the map contents against a concurrent visualization render,
    // which runs without state_mtx_ (see local_map_content_mtx_ docs):
    auto lckMapContents = mrpt::lockHelper(local_map_content_mtx_);

    const bool loadOk =
      state_.local_map->load_from_file(params_.local_map_updates.load_existing_local_map);
    ASSERTMSG_(
      loadOk, mrpt::format(
                "Error loading local map: '%s'",
                params_.local_map_updates.load_existing_local_map.c_str()));

    state_.mark_local_map_as_updated(true);
    state_.mark_local_map_georef_as_updated();
#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)
    invalidateLocalMapRebuild();
#endif

    // Pre-warm ICP search structures for each layer that supports it.
    //
    // Without this, the very first call to mp2p_icp::ICP::align() for a freshly loaded
    // map does the prepare-global work (per-keyframe global-frame cloud materialization,
    // merged submap construction, KD-tree build) on the lidar worker thread. For a
    // non-trivial map this can stall the first scan for many seconds, during which the
    // bag-feed backs up and the GUI stops updating. Doing it here moves the cost to
    // mola-cli startup, alongside the cost of load_from_file the user already pays.
    //
    // The ref point used for selection is the configured initial pose (defaults to
    // origin). If the actual first ICP estimate ends up being far away, the search
    // submap will be transparently rebuilt then, but the per-keyframe heavy data is
    // already materialized and that rebuild is cheap.
    {
      const ProfilerEntry tle(profiler_, "initialize.prewarm_icp_search");
      const auto initial_pose =
        mrpt::poses::CPose3D(params_.initial_localization.fixed_initial_pose);
      std::size_t prepared_layers = 0;
      for (const auto & [layer_name, layer_map] : state_.local_map->layers) {
        const auto * prep = dynamic_cast<const mp2p_icp::IcpPrepareCapable *>(layer_map.get());
        if (prep == nullptr) {
          continue;
        }
        prep->icp_get_prepared_as_global(initial_pose);
        ++prepared_layers;
      }
      MRPT_LOG_INFO_STREAM(
        "Pre-warmed ICP search structures for "
        << prepared_layers << " of " << state_.local_map->layers.size() << " local-map layer(s).");
    }

    MRPT_LOG_INFO("Map loaded successfully.");
  }

  if (!params_.simplemap.load_existing_simple_map.empty()) {
    MRPT_LOG_INFO_STREAM(
      "Loading simple map from file: '" << params_.simplemap.load_existing_simple_map << "'...");

    auto lckSM = mrpt::lockHelper(state_simplemap_mtx_);

    const bool loadOk =
      state_.reconstructed_simplemap.loadFromFile(params_.simplemap.load_existing_simple_map);
    ASSERTMSG_(
      loadOk,
      mrpt::format(
        "Error loading simple map: '%s'", params_.simplemap.load_existing_simple_map.c_str()));

    MRPT_LOG_INFO("Simple map loaded successfully.");
  }

  state_.map_has_been_loaded = true;
  pending_preload_map_ = false;

  // Same guard as above, but here it also catches a configured map file that
  // turned out to load empty (e.g. an empty or corrupt map), which the checks
  // in initialize() above cannot see since they run before loading happens.
  if (!params_.local_map_updates.enabled && state_.local_map->empty()) {
    MRPT_LOG_ERROR(
      "Mapping is disabled (mapping_enabled=false, localization-only mode) but the "
      "local map is empty after the preload step. Localization will very likely fail "
      "or crash on the first LiDAR scan. Check that "
      "'local_map_updates.load_existing_local_map' points to a valid, non-empty map.");
  }

  // It may run deferred, with no scan afterwards to refresh the status:
  updateStatusSnapshot();
}

}  // namespace mola
