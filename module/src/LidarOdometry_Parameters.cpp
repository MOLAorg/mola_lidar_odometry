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
#include <mola_yaml/yaml_helpers.h>

// MRPT:
#include <mrpt/system/string_utils.h>

#include <algorithm>

namespace mola
{

void LidarOdometry::Parameters::LearnedCovariance::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(model_file, std::string);
  YAML_LOAD_OPT(scan_layer, std::string);
  YAML_LOAD_OPT(window_scans, uint32_t);
  ASSERT_GT_(window_scans, 0U);
  if (cfg.has("context")) {
    ASSERT_(cfg["context"].isMap());
    for (const auto & [k, v] : cfg["context"].asMapRange()) {
      context[k.as<std::string>()] = v.as<std::string>();
    }
  }
}

void LidarOdometry::Parameters::Diagnostics::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(icp_quality_warn, double);
  YAML_LOAD_OPT(icp_quality_error, double);
  YAML_LOAD_OPT(input_stale_sec, double);
  YAML_LOAD_OPT(input_error_sec, double);
  YAML_LOAD_OPT(dropped_ratio_warn, double);
  YAML_LOAD_OPT(dropped_ratio_error, double);
  YAML_LOAD_OPT(timing_utilization_warn, double);

  // Validate thresholds so misconfiguration cannot silently invert severities.
  ASSERTMSG_(
    icp_quality_warn >= 0 && icp_quality_error >= 0,
    mrpt::format(
      "diagnostics: icp_quality_warn (%.3f) and icp_quality_error (%.3f) must be >= 0",
      icp_quality_warn, icp_quality_error));
  ASSERTMSG_(
    icp_quality_error < icp_quality_warn,
    mrpt::format(
      "diagnostics: icp_quality_error (%.3f) must be < icp_quality_warn (%.3f)", icp_quality_error,
      icp_quality_warn));

  ASSERTMSG_(
    input_stale_sec >= 0 && input_error_sec >= 0,
    mrpt::format(
      "diagnostics: input_stale_sec (%.3f) and input_error_sec (%.3f) must be >= 0",
      input_stale_sec, input_error_sec));
  ASSERTMSG_(
    input_stale_sec < input_error_sec,
    mrpt::format(
      "diagnostics: input_stale_sec (%.3f) must be < input_error_sec (%.3f)", input_stale_sec,
      input_error_sec));

  ASSERTMSG_(
    dropped_ratio_warn >= 0 && dropped_ratio_warn <= 1 && dropped_ratio_error >= 0 &&
      dropped_ratio_error <= 1,
    mrpt::format(
      "diagnostics: dropped_ratio_warn (%.3f) and dropped_ratio_error (%.3f) must be in [0,1]",
      dropped_ratio_warn, dropped_ratio_error));
  ASSERTMSG_(
    dropped_ratio_warn < dropped_ratio_error,
    mrpt::format(
      "diagnostics: dropped_ratio_warn (%.3f) must be < dropped_ratio_error (%.3f)",
      dropped_ratio_warn, dropped_ratio_error));

  ASSERTMSG_(
    timing_utilization_warn >= 0 && timing_utilization_warn <= 1,
    mrpt::format(
      "diagnostics: timing_utilization_warn (%.3f) must be in [0,1]", timing_utilization_warn));
}

void LidarOdometry::Parameters::AdaptiveThreshold::initialize(const Yaml & cfg)
{
  YAML_LOAD_REQ(enabled, bool);
  YAML_LOAD_REQ(initial_sigma, double);
  YAML_LOAD_REQ(min_motion, double);
  YAML_LOAD_REQ(kp, double);
  YAML_LOAD_REQ(alpha, double);
  YAML_LOAD_OPT(maximum_sigma, double);
  YAML_LOAD_OPT(icp_quality_controller_setpoint, double);
  YAML_LOAD_OPT(max_sigma_step, double);

  YAML_LOAD_OPT(recover_on_sustained_failure, bool);
  YAML_LOAD_OPT(recover_after_n_bad, int);
  YAML_LOAD_OPT(recover_growth_factor, double);

  ASSERTMSG_(
    min_motion <= maximum_sigma,
    mrpt::format(
      "adaptive_threshold: min_motion (%f) must not exceed maximum_sigma (%f)", min_motion,
      maximum_sigma));
  ASSERTMSG_(
    alpha >= 0.0 && alpha < 1.0,
    mrpt::format("adaptive_threshold: alpha (%f) must be in [0,1)", alpha));
  ASSERTMSG_(kp > 0.0, mrpt::format("adaptive_threshold: kp (%f) must be > 0", kp));
  ASSERTMSG_(
    max_sigma_step >= 0.0,
    mrpt::format("adaptive_threshold: max_sigma_step (%f) must be >= 0", max_sigma_step));
  ASSERTMSG_(
    icp_quality_controller_setpoint >= 0.0 && icp_quality_controller_setpoint <= 1.0,
    mrpt::format(
      "adaptive_threshold: icp_quality_controller_setpoint (%f) must be in [0,1]",
      icp_quality_controller_setpoint));
  ASSERTMSG_(
    recover_after_n_bad >= 1,
    mrpt::format("adaptive_threshold: recover_after_n_bad (%d) must be >= 1", recover_after_n_bad));
  ASSERTMSG_(
    recover_growth_factor > 1.0,
    mrpt::format(
      "adaptive_threshold: recover_growth_factor (%.3f) must be > 1.0", recover_growth_factor));
}

void LidarOdometry::Parameters::StallRecovery::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(after_n_scans, uint32_t);
  YAML_LOAD_OPT(restart_at_last_pose, bool);

  ASSERTMSG_(
    after_n_scans >= 1,
    mrpt::format("stall_recovery: after_n_scans (%u) must be >= 1", after_n_scans));
}

void LidarOdometry::Parameters::SparseScanRefilter::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(check_layer_name, std::string);
  YAML_LOAD_OPT(minimum_point_count, uint32_t);
  YAML_LOAD_OPT(radius_quantile, double);

  ASSERTMSG_(
    radius_quantile > 0.0 && radius_quantile <= 1.0,
    mrpt::format(
      "sparse_scan_refilter: radius_quantile (%.3f) must be in (0, 1]", radius_quantile));
}

void LidarOdometry::Parameters::RayCorrectionParameters::initialize(const Yaml & cfg)
{
  elevation = mrpt::DEG2RAD(cfg.getOrDefault<double>("elevation_deg", mrpt::RAD2DEG(elevation)));
  if (cfg.has("range_offsets")) {
    setRangeOffsets(cfg["range_offsets"].as<std::string>());
  }
  if (cfg.has("learn")) {
    // YAML reads the words off and on as booleans:
    const std::map<std::string, Learn> modes = {
      {"off", Learn::Off},
      {"false", Learn::Off},
      {"read_only", Learn::ReadOnly},
      {"on", Learn::On},
      {"true", Learn::On}};
    const auto name = cfg["learn"].as<std::string>();
    const auto it = modes.find(name);
    ASSERTMSG_(
      it != modes.end(),
      mrpt::format("ray_correction: learn '%s' must be off, read_only or on", name.c_str()));
    learn = it->second;
  }
  YAML_LOAD_OPT(size_from_gravity, bool);
  YAML_LOAD_OPT(log_file, std::string);
}

void LidarOdometry::Parameters::PriorCovFromInnovation::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(keep_anchor, bool);
  YAML_LOAD_OPT(time_constant, double);
  YAML_LOAD_OPT(min_samples, uint32_t);
  YAML_LOAD_OPT(sigma_floor_lin, double);
  YAML_LOAD_OPT(sigma_floor_ang, double);

  ASSERTMSG_(
    time_constant > 0,
    mrpt::format("prior_cov_from_innovation: time_constant (%f) must be > 0", time_constant));
  ASSERTMSG_(min_samples > 0, "prior_cov_from_innovation: min_samples must be > 0");
  ASSERTMSG_(
    sigma_floor_lin >= 0 && sigma_floor_ang >= 0,
    "prior_cov_from_innovation: sigma floors must be >= 0");
}

void LidarOdometry::Parameters::GyroRotationPrior::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(sigma_deg, double);
  YAML_LOAD_OPT(sigma_deg_per_s, double);
  YAML_LOAD_OPT(max_reading_gap, double);
  YAML_LOAD_OPT(max_interval, double);
  YAML_LOAD_OPT(check_clock, bool);
  YAML_LOAD_OPT(max_clock_delay, double);
  YAML_LOAD_OPT(max_excess_rotation_deg, double);

  ASSERTMSG_(
    sigma_deg > 0, mrpt::format("gyro_rotation_prior: sigma_deg (%f) must be > 0", sigma_deg));
  ASSERTMSG_(
    sigma_deg_per_s >= 0,
    mrpt::format("gyro_rotation_prior: sigma_deg_per_s (%f) must be >= 0", sigma_deg_per_s));
  ASSERTMSG_(
    max_reading_gap > 0,
    mrpt::format("gyro_rotation_prior: max_reading_gap (%f) must be > 0", max_reading_gap));
  ASSERTMSG_(
    max_interval > 0,
    mrpt::format("gyro_rotation_prior: max_interval (%f) must be > 0", max_interval));
  const double searchRange = GyroClockCheck::Parameters().search_range;
  ASSERTMSG_(
    max_clock_delay > 0 && max_clock_delay < searchRange,
    mrpt::format(
      "gyro_rotation_prior: max_clock_delay (%f) must be in (0, %.02f)", max_clock_delay,
      searchRange));
}

void LidarOdometry::Parameters::AdaptiveDecimation::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(max_skipped_scans, uint32_t);
  YAML_LOAD_OPT(max_rotation_deg, double);
  YAML_LOAD_OPT(max_distance, double);
  YAML_LOAD_OPT(max_time_gap, double);
  YAML_LOAD_OPT(require_gyro, bool);
  YAML_LOAD_OPT(min_quality_ratio, double);
  YAML_LOAD_OPT(quality_hold_time, double);

  ASSERTMSG_(
    max_rotation_deg > 0,
    mrpt::format("adaptive_decimation: max_rotation_deg (%f) must be > 0", max_rotation_deg));
  ASSERTMSG_(
    max_distance > 0,
    mrpt::format("adaptive_decimation: max_distance (%f) must be > 0", max_distance));
  ASSERTMSG_(
    max_time_gap > 0,
    mrpt::format("adaptive_decimation: max_time_gap (%f) must be > 0", max_time_gap));
  ASSERTMSG_(
    min_quality_ratio >= 0 && min_quality_ratio <= 1,
    mrpt::format(
      "adaptive_decimation: min_quality_ratio (%f) must be in [0, 1]", min_quality_ratio));
  ASSERTMSG_(
    quality_hold_time >= 0,
    mrpt::format("adaptive_decimation: quality_hold_time (%f) must be >= 0", quality_hold_time));
}

void LidarOdometry::Parameters::Visualization::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(map_update_decimation, int);
  YAML_LOAD_OPT(background_color_gray_level, float);
  YAML_LOAD_OPT(show_trajectory, bool);

  if (cfg.has("trajectory_rgba")) {
    ASSERT_(cfg["trajectory_rgba"].isSequence() && cfg["trajectory_rgba"].asSequence().size() == 4);
    trajectory_rgba = cfg["trajectory_rgba"].toStdVector<float>();
  }

  YAML_LOAD_OPT(show_current_observation, bool);
  YAML_LOAD_OPT(show_last_deskewed_observations_decay, bool);
  YAML_LOAD_OPT(show_localmap, bool);
  YAML_LOAD_OPT(local_map_view, bool);
  YAML_LOAD_OPT(local_map_view_show_before_rebuild, bool);
  YAML_LOAD_OPT(observations_decay_seconds, double);
  YAML_LOAD_OPT(observations_initial_alpha, float);
  YAML_LOAD_OPT(current_observation_alpha, float);
  YAML_LOAD_OPT(show_ground_grid, bool);
  YAML_LOAD_OPT(ground_grid_spacing, float);
  YAML_LOAD_OPT(current_pose_corner_size, float);
  YAML_LOAD_OPT(sensor_poses_corner_size, float);
  YAML_LOAD_OPT(show_current_pose_corner, bool);
  YAML_LOAD_OPT(show_tf_tree, bool);
  YAML_LOAD_OPT(tf_tree_root_frame, std::string);
  YAML_LOAD_OPT(tf_tree_corner_size, float);
  YAML_LOAD_OPT(tf_tree_show_links, bool);
  YAML_LOAD_OPT(tf_tree_link_radius, float);
  YAML_LOAD_OPT(tf_tree_show_names, bool);
  YAML_LOAD_OPT(tf_tree_exclude_frames, std::string);
  YAML_LOAD_OPT(local_map_hidden_layers, std::string);
  YAML_LOAD_OPT(local_map_point_size, float);
  YAML_LOAD_OPT(hide_back_facing_points, bool);
  YAML_LOAD_OPT(back_facing_max_angle_normals_deg, float);
  YAML_LOAD_OPT(back_facing_max_angle_view_deg, float);
  YAML_LOAD_OPT(current_observation_point_size, float);
  YAML_LOAD_OPT(last_deskewed_observations_point_size, float);
  YAML_LOAD_OPT(local_map_render_voxelmap_free_space, bool);

  MCP_LOAD_OPT(cfg, current_observation_colormap);
  MCP_LOAD_OPT(cfg, current_observation_color_by_field);

  MCP_LOAD_OPT(cfg, last_deskewed_observations_colormap);
  MCP_LOAD_OPT(cfg, last_deskewed_observations_color_by_field);

  MCP_LOAD_OPT(cfg, local_map_colormap);
  MCP_LOAD_OPT(cfg, local_map_colormap_color_by_field);
  MCP_LOAD_OPT(cfg, colormap_outliers_percentile);
  if (const auto mn = cfg.getOrDefault<std::string>("local_map_colormap_min", ""); !mn.empty()) {
    local_map_colormap_min = std::stof(mn);
  }
  if (const auto mx = cfg.getOrDefault<std::string>("local_map_colormap_max", ""); !mx.empty()) {
    local_map_colormap_max = std::stof(mx);
  }

  YAML_LOAD_OPT(gui_subwindow_starts_hidden, bool);
  YAML_LOAD_OPT(show_tab_status, bool);
  YAML_LOAD_OPT(show_tab_control, bool);
  YAML_LOAD_OPT(show_tab_view, bool);
  YAML_LOAD_OPT(camera_follows_vehicle, bool);
  YAML_LOAD_OPT(camera_rotates_with_vehicle, bool);
  YAML_LOAD_OPT(camera_orthographic, bool);
  YAML_LOAD_OPT(show_gravity_align_vector, bool);
  YAML_LOAD_OPT(render_in_movable_frame, bool);

  initializeModelPart(cfg);
}

void LidarOdometry::Parameters::Visualization::initializeModelPart(const Yaml & cfg)
{
  if (!cfg.has("model")) {
    return;
  }

  ASSERT_(cfg["model"].isSequence());
  const auto models = cfg["model"].asSequenceRange();
  for (const auto & e : models) {
    ASSERT_(e.isMap());
    const mrpt::containers::yaml c(e);
    auto & m = model.emplace_back();
    ASSERT_(c.has("file"));
    m.file = c["file"].as<std::string>();

    if (m.file.empty()) {
      model.erase(--model.end());
      continue;
    }

    if (c.has("tf.x")) {
      m.tf.x = c["tf.x"].as<float>();
    }
    if (c.has("tf.y")) {
      m.tf.y = c["tf.y"].as<float>();
    }
    if (c.has("tf.z")) {
      m.tf.z = c["tf.z"].as<float>();
    }
    if (c.has("tf.yaw")) {
      m.tf.yaw = mrpt::DEG2RAD(c["tf.yaw"].as<float>());
    }
    if (c.has("tf.pitch")) {
      m.tf.pitch = mrpt::DEG2RAD(c["tf.pitch"].as<float>());
    }
    if (c.has("tf.roll")) {
      m.tf.roll = mrpt::DEG2RAD(c["tf.roll"].as<float>());
    }
    if (c.has("scale")) {
      m.scale = c["scale"].as<float>();
    }
  }
}

void LidarOdometry::Parameters::load_keyframe_policy(
  mola::KeyframeDecisionOptions & o, const Yaml & cfg, const char * section_name,
  bool distances_required)
{
  // The two distance thresholds may be formulas (e.g. shrinking with angular
  // velocity), so they are declared as dynamic parameters re-evaluated per
  // scan, not read once. The DECLARE_PARAMETER_IN_* macros are expanded by
  // hand here because they derive the YAML key from the variable name, which
  // does not survive being passed in as a reference.
  auto declareDistance = [&](const char * key, double & target) {
    if (distances_required && !cfg.has(key)) {
      throw std::invalid_argument(
        mrpt::format("Required parameter `%s.%s` not found in configuration.", section_name, key));
    }
    parseAndDeclareParameter(cfg.getOrDefault<std::string>(key, std::to_string(target)), target);
  };

  declareDistance("min_translation_between_keyframes", o.min_translation_between_keyframes);
  declareDistance("min_rotation_between_keyframes", o.min_rotation_between_keyframes);

  o.measure_from_last_kf_only =
    cfg.getOrDefault<bool>("measure_from_last_kf_only", o.measure_from_last_kf_only);
  o.min_nearby_poses_occupied =
    cfg.getOrDefault<uint32_t>("min_nearby_poses_occupied", o.min_nearby_poses_occupied);
  o.nearby_keyframe_time_window =
    cfg.getOrDefault<double>("nearby_keyframe_time_window", o.nearby_keyframe_time_window);

  ASSERTMSG_(
    o.min_nearby_poses_occupied >= 1,
    mrpt::format(
      "%s.min_nearby_poses_occupied=%u must be >= 1", section_name,
      static_cast<unsigned>(o.min_nearby_poses_occupied)));

  ASSERTMSG_(
    o.nearby_keyframe_time_window >= 0, mrpt::format(
                                          "%s.nearby_keyframe_time_window=%f must be >= 0",
                                          section_name, o.nearby_keyframe_time_window));
}

void LidarOdometry::Parameters::SimpleMapOptions::initialize(const Yaml & cfg, Parameters & parent)
{
  YAML_LOAD_OPT(generate, bool);
  parent.load_keyframe_policy(*this, cfg, "simplemap", false /*distances_required*/);
  YAML_LOAD_OPT(save_final_map_to_file, std::string);
  YAML_LOAD_OPT(add_non_keyframes_too, bool);
  YAML_LOAD_OPT(generate_lazy_load_scan_files, bool);
  YAML_LOAD_OPT(save_gnss_max_age, double);
  YAML_LOAD_OPT(save_imu_max_age, double);
  YAML_LOAD_OPT(save_deskewed_scans, bool);
  YAML_LOAD_OPT(image_format, std::string);
  YAML_LOAD_OPT(jpeg_quality, int);
  ASSERTMSG_(
    is_valid_keyframe_image_format(image_format),
    "simplemap.image_format must be one of: jpg, png, inline. Got: '" + image_format + "'");
  ASSERTMSG_(
    jpeg_quality >= 1 && jpeg_quality <= 100,
    mrpt::format("simplemap.jpeg_quality must be in [1,100], got %d", jpeg_quality));

  attach_observations.clear();
  if (cfg.has("attach_observations") && !cfg["attach_observations"].isNullNode()) {
    ASSERTMSG_(
      cfg["attach_observations"].isSequence(), "simplemap.attach_observations must be a sequence");
    const auto entries = cfg["attach_observations"].asSequence();
    for (const auto & e : entries) {
      const auto entry = Yaml(e);
      AttachedObservation a;
      a.sensor_label = entry.getOrDefault<std::string>("sensor_label", a.sensor_label);
      a.max_age = entry.getOrDefault<double>("max_age", a.max_age);
      a.attach_once = entry.getOrDefault<bool>("attach_once", a.attach_once);
      a.queue_max_size = entry.getOrDefault<uint32_t>("queue_max_size", a.queue_max_size);
      // An empty label disables the entry, so a YAML can leave it to an
      // environment variable:
      if (!a.sensor_label.empty()) {
        ASSERTMSG_(
          a.max_age >= 0 && a.queue_max_size > 0,
          "simplemap.attach_observations: max_age must be >= 0 and queue_max_size > 0 ('" +
            a.sensor_label + "')");
        attach_observations.push_back(a);
      }
    }
  }
}

void LidarOdometry::Parameters::MultipleLidarOptions::initialize(
  const Yaml & cfg, Parameters & parent)
{
  DECLARE_PARAMETER_IN_REQ(cfg, max_time_offset, parent);
  YAML_LOAD_REQ(lidar_count, uint32_t);
}

void LidarOdometry::Parameters::MapUpdateOptions::initialize(const Yaml & cfg, Parameters & parent)
{
  YAML_LOAD_OPT(enabled, bool);
  parent.load_keyframe_policy(*this, cfg, "local_map_updates", true /*distances_required*/);
  DECLARE_PARAMETER_IN_OPT(cfg, max_distance_to_keep_keyframes, parent);
  DECLARE_PARAMETER_IN_OPT(cfg, check_for_removal_every_n, parent);
  DECLARE_PARAMETER_IN_OPT(cfg, publish_map_updates_every_n, parent);
  YAML_LOAD_OPT(publish_local_map, bool);
  YAML_LOAD_OPT(rebuild_on_corrections, bool);
  YAML_LOAD_OPT(rebuild_keyframe_spacing, double);
  YAML_LOAD_OPT(load_existing_local_map, std::string);
  YAML_LOAD_OPT(save_final_local_map, std::string);

  YAML_LOAD_OPT(load_map_after_gui_init, bool);

  between_keyframes.clear();
  for (const auto & key : numberedKeys(cfg, "between_keyframes")) {
    parent.load_keyframe_policy(
      between_keyframes.emplace_back(), cfg[key], ("local_map_updates." + key).c_str(),
      true /*distances_required*/);
  }
}

std::vector<std::string> LidarOdometry::Parameters::MapUpdateOptions::numberedKeys(
  const Yaml & c, const std::string & base)
{
  std::vector<std::string> keys;
  for (std::string key = base; c.has(key) && !c[key].isNullNode();
       key = base + "_" + std::to_string(keys.size() + 1)) {
    keys.push_back(key);
  }
  for (const auto & [k, value] : c.asMapRange()) {
    const auto key = k.as<std::string>();
    const bool read = std::find(keys.begin(), keys.end(), key) != keys.end();
    ASSERTMSG_(
      read || value.isNullNode() || key.rfind(base, 0) != 0,
      "`" + key + "` would be ignored: the numbers must be consecutive, `" + base + "`, `" + base +
        "_2`, `" + base + "_3`...");
  }
  return keys;
}

void LidarOdometry::Parameters::TrajectoryOutputOptions::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(save_to_file, bool);
  YAML_LOAD_OPT(output_file, std::string);
}

void LidarOdometry::Parameters::TraceOutputOptions::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(save_to_file, bool);
  YAML_LOAD_OPT(output_file, std::string);
}

void LidarOdometry::Parameters::InitialLocalizationOptions::initialize(const Yaml & cfg)
{
  MCP_LOAD_OPT(cfg, method);

  YAML_LOAD_OPT(additional_uncertainty_after_reloc_how_many_timesteps, uint32_t);
  YAML_LOAD_OPT(additional_map_freeze_after_reloc_how_many_timesteps, uint32_t);
  YAML_LOAD_OPT(imu_initial_calibration_window_seconds, double);
  YAML_LOAD_OPT(imu_initial_calibration_min_samples, uint32_t);
  YAML_LOAD_OPT(imu_initial_calibration_max_dispersion_deg, double);
  YAML_LOAD_OPT(imu_initial_calibration_dispersion_timeout, double);
  YAML_LOAD_OPT(imu_initial_calibration_no_imu_timeout, double);
  YAML_LOAD_OPT(auto_wait_for_imu, double);
  YAML_LOAD_OPT(imu_initial_calibration_check_seconds, double);
  YAML_LOAD_OPT(imu_initial_calibration_check_min_tilt_deg, double);
  YAML_LOAD_OPT(imu_initial_calibration_sample_count, uint32_t);
  YAML_LOAD_OPT(imu_initial_calibration_max_age, double);

  // Backwards compatibility: a configuration written for the sample-count knob alone keeps its
  // exact former behavior, so upgrading does not silently change what it averages. As soon as
  // the time window is named in the YAML, it is the one in charge and the sample count is
  // ignored (a fixed sample count cannot be met inside a fixed window at an arbitrary rate).
  imu_initial_calibration_legacy_mode = cfg.has("imu_initial_calibration_sample_count") &&
                                        !cfg.has("imu_initial_calibration_window_seconds");

  ASSERT_(imu_initial_calibration_window_seconds > 0 || imu_initial_calibration_legacy_mode);
  YAML_LOAD_OPT(use_imu_orientation, bool);
  YAML_LOAD_OPT(from_state_estimator_max_position_sigma, double);
  YAML_LOAD_OPT(from_state_estimator_max_orientation_sigma_deg, double);
  YAML_LOAD_OPT(from_state_estimator_timeout, double);

  if (cfg.has("global_search")) {
    global_search.initialize(cfg["global_search"]);
  }

  if (cfg.has("fixed_initial_pose")) {
    ASSERT_(
      cfg["fixed_initial_pose"].isSequence() && cfg["fixed_initial_pose"].asSequence().size() == 6);

    auto & p = fixed_initial_pose;
    const auto seq = cfg["fixed_initial_pose"].asSequenceRange();
    for (size_t i = 0; i < 6; i++) {
      const double v = seq.at(i).as<double>();
      // x, y, z are in meters; yaw, pitch, roll (indices 3-5) are in degrees in the YAML.
      p[i] = (i < 3) ? v : mrpt::DEG2RAD(v);
    }
  }
}

void LidarOdometry::Parameters::InitialLocalizationOptions::GlobalSearch::initialize(
  const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(icp_basin_xy, double);
  YAML_LOAD_OPT(icp_basin_yaw_deg, double);
  YAML_LOAD_OPT(sigma_factor, double);
  YAML_LOAD_OPT(min_half_width_xy, double);
  YAML_LOAD_OPT(max_half_width_xy, double);
  YAML_LOAD_OPT(min_half_width_yaw_deg, double);
  YAML_LOAD_OPT(max_position_sigma, double);
  YAML_LOAD_OPT(resolution_xy, double);
  YAML_LOAD_OPT(resolution_yaw_deg, double);
  YAML_LOAD_OPT(max_initial_guesses, int);
  YAML_LOAD_OPT(z_from_map_radius, double);
  ASSERT_GE_(z_from_map_radius, 0.0);
  YAML_LOAD_OPT(icp_threshold, double);
  YAML_LOAD_OPT(refine_icp_threshold, double);
  YAML_LOAD_OPT(min_quality, double);
  YAML_LOAD_OPT(same_mode_max_distance, double);
  YAML_LOAD_OPT(same_mode_max_yaw_deg, double);
  YAML_LOAD_OPT(min_quality_margin, double);
  YAML_LOAD_OPT(retry_period, double);
  YAML_LOAD_OPT(motion_odometry_sensor_label, std::string);
  YAML_LOAD_OPT(after_gap, bool);
  YAML_LOAD_OPT(after_gap_min_time, double);
  YAML_LOAD_OPT(after_gap_max_yaw_rate_deg, double);
  YAML_LOAD_OPT(after_gap_speed_change, double);
  YAML_LOAD_OPT(after_gap_max_half_width_xy, double);
  if (mrpt::system::lowerCase(mrpt::system::trim(motion_odometry_sensor_label)) == "none") {
    motion_odometry_sensor_label.clear();
  }

  ASSERT_GT_(resolution_xy, 0);
  ASSERT_GT_(resolution_yaw_deg, 0);
  ASSERT_GT_(max_initial_guesses, 0);
  ASSERT_LE_(min_half_width_xy, max_half_width_xy);
  ASSERT_GE_(min_half_width_yaw_deg, 0.0);
}

void LidarOdometry::Parameters::ObservationValidityChecks::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(check_layer_name, std::string);
  YAML_LOAD_OPT(minimum_point_count, uint32_t);
}

void LidarOdometry::Parameters::IMUGravityCorrection::initialize(const Yaml & cfg)
{
  if (cfg.has("map_gravity")) {
    map_gravity.initialize(cfg["map_gravity"]);
  }
}

void LidarOdometry::Parameters::IMUGravityCorrection::MapGravity::initialize(const Yaml & cfg)
{
  YAML_LOAD_OPT(enabled, bool);
  YAML_LOAD_OPT(solve_every_n, uint32_t);
  ASSERT_(solve_every_n >= 1);
  YAML_LOAD_OPT(log_only, bool);
  YAML_LOAD_OPT(relevel_map_frame, bool);
  YAML_LOAD_OPT(relevel_min_intervals, uint32_t);
  ASSERT_(relevel_min_intervals >= 1);
  YAML_LOAD_OPT(relevel_min_tilt_deg, double);
  ASSERTMSG_(
    relevel_min_tilt_deg > 0,
    mrpt::format(
      "imu_gravity_correction.map_gravity.relevel_min_tilt_deg=%.4f must be > 0",
      relevel_min_tilt_deg));
  YAML_LOAD_OPT(min_interval_seconds, double);
  ASSERTMSG_(
    min_interval_seconds > 0,
    mrpt::format(
      "imu_gravity_correction.map_gravity.min_interval_seconds=%.4f must be > 0",
      min_interval_seconds));

  // Everything else is forwarded verbatim to mola::imu::MapGravityEstimator,
  // so its options do not have to be mirrored here.
  estimator_params = mrpt::containers::yaml::Map();
  for (const auto & [k, v] : cfg.asMapRange()) {
    const auto key = k.as<std::string>();
    if (
      key == "enabled" || key == "solve_every_n" || key == "min_interval_seconds" ||
      key == "log_only" || key == "relevel_map_frame" || key == "relevel_min_intervals" ||
      key == "relevel_min_tilt_deg") {
      continue;
    }
    estimator_params[key] = v;
  }
}

void LidarOdometry::onParameterUpdate(const mrpt::containers::yaml & names_values)
{
  if (names_values.isNullNode() || names_values.empty()) {
    return;
  }

  ASSERT_(names_values.isMap());

  // Load parameters:
  setActive(names_values.getOrDefault("active", isActive()));

  // Applied by a queued request, not here: the caller (e.g. the ROS executor)
  // must not wait for the scan being processed.
  enqueue_locked_request([this, names_values]() {
    params_.local_map_updates.enabled =
      names_values.getOrDefault("mapping_enabled", params_.local_map_updates.enabled);
    params_.simplemap.generate =
      names_values.getOrDefault("generate_simplemap", params_.simplemap.generate);
  });

  // Special triggering reset "variable":
  if (names_values.getOrDefault("reset_state", false)) {
    this->enqueue_request([this]() {
      MRPT_LOG_INFO("Received a reset() command via parameters update.");
      reset();
    });
  }
}

void LidarOdometry::onExposeParameters()
{
  mrpt::containers::yaml nv = mrpt::containers::yaml::Map();
  nv["active"] = isActive();
  nv["mapping_enabled"] = params_.local_map_updates.enabled;
  nv["generate_simplemap"] = params_.simplemap.generate;
  nv["reset_state"] = false;

  this->exposeParameters(nv);
}

}  // namespace mola
