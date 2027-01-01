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
 * @file   test_pipelines_load.cpp
 * @brief  Every shipped pipeline must resolve (blocks included) to a complete
 *         configuration, and a pipeline block must be replaceable via its
 *         environment variable.
 * @author Jose Luis Blanco Claraco
 */

#include <gtest/gtest.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/get_env.h>
#include <mrpt/expr/CRuntimeCompiledExpression.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{
namespace fs = std::filesystem;

fs::path pipelinesDir()
{
  const auto dir = mrpt::get_env<std::string>("LO_PIPELINES_DIR");
  EXPECT_FALSE(dir.empty()) << "LO_PIPELINES_DIR is not set";
  return dir;
}

std::vector<fs::path> shippedPipelines()
{
  std::vector<fs::path> files;
  for (const auto & sub : {fs::path(""), fs::path("extras")}) {
    for (const auto & e : fs::directory_iterator(pipelinesDir() / sub)) {
      if (e.path().extension() == ".yaml") {
        files.push_back(e.path());
      }
    }
  }
  return files;
}

void setEnv(const std::string & name, const std::string & value)
{
#ifdef _WIN32
  _putenv_s(name.c_str(), value.c_str());
#else
  ::setenv(name.c_str(), value.c_str(), 1);  // NOLINT(concurrency-mt-unsafe)
#endif
}

void unsetEnv(const std::string & name)
{
#ifdef _WIN32
  _putenv_s(name.c_str(), "");
#else
  ::unsetenv(name.c_str());                  // NOLINT(concurrency-mt-unsafe)
#endif
}

// The half side of a local map layer's eviction cube (the creation or insertion
// option `key` of a local map generator of `pipeline`), as resolved with the current
// environment, for an observation radius:
double mapWindow(const std::string & pipeline, const std::string & key, double observationRadius)
{
  const auto cfg = mola::load_yaml_file((pipelinesDir() / pipeline).string());
  std::string f;
  for (const auto & node : cfg["localmap_generator"].asSequence()) {
    const auto g = mrpt::containers::yaml(node);
    if (!g.has("params") || !g["params"].has("metric_map_definition")) {
      continue;
    }
    const auto & def = g["params"]["metric_map_definition"];
    for (const char * section : {"creationOpts", "insertOpts"}) {
      if (def.has(section) && def[section].isMap() && def[section].has(key)) {
        f = def[section][key].as<std::string>();
      }
    }
  }
  EXPECT_GE(f.size(), 4U) << key << " not found in " << pipeline;
  if (f.size() < 4) {
    return -1;
  }
  EXPECT_EQ(f.substr(0, 3), "$f{");
  EXPECT_EQ(f.back(), '}');
  // The expression binds the variables by reference: they must outlive it.
  const std::map<std::string, double> vars = {{"ESTIMATED_OBSERVATION_RADIUS", observationRadius}};
  mrpt::expr::CRuntimeCompiledExpression expr;
  expr.compile(f.substr(3, f.size() - 4), vars);
  return expr.eval();
}

// The parameter `thin_cell_rings` of the cell matcher of a pipeline, or -1 if it
// has no such matcher or parameter:
int thinCellRings(const std::string & pipeline)
{
  const auto cfg = mola::load_yaml_file((pipelinesDir() / pipeline).string());
  for (const auto & node : cfg["icp_settings_with_vel"]["matchers"].asSequence()) {
    const auto m = mrpt::containers::yaml(node);
    if (m["class"].as<std::string>() == "mp2p_icp::Matcher_VoxelCell") {
      return m["params"].has("thin_cell_rings") ? m["params"]["thin_cell_rings"].as<int>() : -1;
    }
  }
  return -1;
}

// An option of the local map layer of a given class in a pipeline, or an empty
// string if it has no such layer:
std::string localMapOption(
  const std::string & pipeline, const std::string & mapClass, const std::string & section,
  const std::string & key)
{
  const auto cfg = mola::load_yaml_file((pipelinesDir() / pipeline).string());
  for (const auto & node : cfg["localmap_generator"].asSequence()) {
    const auto g = mrpt::containers::yaml(node);
    if (!g.has("params") || !g["params"].has("metric_map_definition")) {
      continue;
    }
    const auto & def = g["params"]["metric_map_definition"];
    if (def["class"].as<std::string>() == mapClass) {
      return def[section][key].as<std::string>();
    }
  }
  return {};
}

// What a pipeline does with the cells of its map fed by too few scan lines:
std::string lowSupportPolicy(const std::string & pipeline)
{
  return localMapOption(pipeline, "mola::VoxelStatsMap", "insertOpts", "low_support_policy");
}

// How many scan lines those cells need:
std::string lowSupportMinRings(const std::string & pipeline)
{
  return localMapOption(pipeline, "mola::VoxelStatsMap", "insertOpts", "low_support_min_rings");
}

// The factor for what the pairs of a point map say along the surface:
double pairInPlaneWeight(const std::string & pipeline)
{
  return std::stod(localMapOption(
    pipeline, "mola::IncrementalPointCloud", "creationOpts", "pair_in_plane_weight"));
}

double incrementalMapWindow(double observationRadius)
{
  return mapWindow("lidar3d-gicp.yaml", "remove_points_farther_than", observationRadius);
}
}  // namespace

TEST(Pipelines, AllResolveToCompleteConfig)
{
  const auto files = shippedPipelines();
  ASSERT_GE(files.size(), 5U);

  for (const auto & f : files) {
    SCOPED_TRACE(f.string());
    const auto cfg = mola::load_yaml_file(f.string());

    ASSERT_TRUE(cfg.has("params"));
    ASSERT_TRUE(cfg.has("icp_settings_with_vel"));
    ASSERT_TRUE(cfg.has("localmap_generator"));
    ASSERT_TRUE(cfg.has("observations_generator"));
    ASSERT_TRUE(cfg.has("observations_filter_1st_pass"));
    ASSERT_TRUE(cfg.has("insert_observation_into_local_map"));
    ASSERT_TRUE(cfg["params"].has("min_icp_goodness"));
    ASSERT_TRUE(cfg["params"].has("local_map_updates"));
  }
}

TEST(Pipelines, BlockIsReplaceableFromEnvironment)
{
  // A user block that imports the stock one and changes a single entry:
  const fs::path userBlock = fs::temp_directory_path() / "mola_lo_test_user_block.yaml";
  {
    std::ofstream o(userBlock);
    o << "$import: " << (pipelinesDir() / "blocks" / "adaptive-threshold.yaml").string() << "\n"
      << "params:\n"
      << "  adaptive_threshold:\n"
      << "    kp: 123.0\n";
  }

  const auto file = (pipelinesDir() / "lidar3d-gicp.yaml").string();
  const auto stock = mola::load_yaml_file(file);

  setEnv("MOLA_LO_BLOCK_ADAPTIVE_THRESHOLD", userBlock.string());
  const auto custom = mola::load_yaml_file(file);
  unsetEnv("MOLA_LO_BLOCK_ADAPTIVE_THRESHOLD");
  fs::remove(userBlock);

  const auto & at = custom["params"]["adaptive_threshold"];
  EXPECT_DOUBLE_EQ(at["kp"].as<double>(), 123.0);
  // The rest of the stock block is kept:
  EXPECT_DOUBLE_EQ(
    at["initial_sigma"].as<double>(),
    stock["params"]["adaptive_threshold"]["initial_sigma"].as<double>());
  EXPECT_NE(stock["params"]["adaptive_threshold"]["kp"].as<double>(), 123.0);
}

TEST(Pipelines, IncrementalMapWindowRule)
{
  unsetEnv("MOLA_INCREMENTAL_MAP_MAX_SIZE");
  unsetEnv("MOLA_INCREMENTAL_MAP_MIN_SIZE");

  // Default: max(200, R)
  EXPECT_DOUBLE_EQ(incrementalMapWindow(67.0), 200.0);
  EXPECT_DOUBLE_EQ(incrementalMapWindow(250.0), 250.0);

  // A floor of 100 m gives the rule before the floor variable existed:
  setEnv("MOLA_INCREMENTAL_MAP_MIN_SIZE", "100");
  EXPECT_DOUBLE_EQ(incrementalMapWindow(67.0), 100.0);
  EXPECT_DOUBLE_EQ(incrementalMapWindow(250.0), 250.0);
  unsetEnv("MOLA_INCREMENTAL_MAP_MIN_SIZE");

  // The full override keeps its meaning, 0 and negative values included (no eviction):
  setEnv("MOLA_INCREMENTAL_MAP_MAX_SIZE", "30");
  EXPECT_DOUBLE_EQ(incrementalMapWindow(67.0), 30.0);
  EXPECT_DOUBLE_EQ(incrementalMapWindow(250.0), 30.0);
  setEnv("MOLA_INCREMENTAL_MAP_MAX_SIZE", "0");
  EXPECT_DOUBLE_EQ(incrementalMapWindow(67.0), 0.0);
  setEnv("MOLA_INCREMENTAL_MAP_MAX_SIZE", "-1");
  EXPECT_DOUBLE_EQ(incrementalMapWindow(67.0), -1.0);
  unsetEnv("MOLA_INCREMENTAL_MAP_MAX_SIZE");
}

namespace
{
/** Sets (or, with nullptr, unsets) environment variables for a scope, and
 *  restores their previous values on exit. */
class ScopedEnv
{
public:
  ScopedEnv(std::initializer_list<std::pair<const char *, const char *>> vars)
  {
    for (const auto & [name, value] : vars) {
      const char * prev = std::getenv(name);  // NOLINT(concurrency-mt-unsafe)
      saved_.emplace_back(name, prev ? std::optional<std::string>(prev) : std::nullopt);
      if (value) {
        setEnv(name, value);
      } else {
        unsetEnv(name);
      }
    }
  }
  ~ScopedEnv()
  {
    for (const auto & [name, prev] : saved_) {
      if (prev) {
        setEnv(name, *prev);
      } else {
        unsetEnv(name);
      }
    }
  }
  ScopedEnv(const ScopedEnv &) = delete;
  ScopedEnv & operator=(const ScopedEnv &) = delete;

private:
  std::vector<std::pair<std::string, std::optional<std::string>>> saved_;
};
}  // namespace

TEST(Pipelines, DualCellsBlocksFromEnvironment)
{
  const auto file = (pipelinesDir() / "lidar3d-gicp-dual-cells.yaml").string();

  const ScopedEnv defaults(
    {{"MOLA_CELLS_FEED", nullptr},
     {"MOLA_CELLS_SCAN_SIDE", nullptr},
     {"MOLA_CELLS_MAP_INPUT_LAYER", nullptr},
     {"MOLA_CELLS_MIN_XYZ_BETWEEN_UPDATES", nullptr},
     {"MOLA_CELLS_MIN_ROT_BETWEEN_UPDATES", nullptr},
     {"MOLA_POINTS_MIN_DISTANCE_TO_MAP", nullptr}});

  // The cells are fed from their own scan layer, whatever is matched to them:
  const auto cellsMapInput = [](const mrpt::containers::yaml & cfg, const char * pipeline) {
    const auto last = mrpt::containers::yaml(cfg[pipeline].asSequence().back());
    return last["params"]["input_pointcloud_layer"].as<std::string>();
  };

  // Keyframes only, plain scan points.
  {
    const auto cfg = [&file]() {
      const ScopedEnv variant(
        {{"MOLA_CELLS_FEED", "keyframes"}, {"MOLA_CELLS_SCAN_SIDE", "points"}});
      return mola::load_yaml_file(file);
    }();
    EXPECT_EQ(cellsMapInput(cfg, "insert_observation_into_local_map"), "cells_keypoints_fine");
    EXPECT_FALSE(cfg.has("insert_observation_between_keyframes"));
    EXPECT_FALSE(cfg["params"]["local_map_updates"].has("between_keyframes"));
    const auto & m = cfg["icp_settings_with_vel"]["matchers"].asSequence();
    ASSERT_EQ(m.size(), 2U);
    const auto cells = mrpt::containers::yaml(m.at(1));
    EXPECT_EQ(cells["params"]["scan_side"].as<std::string>(), "points");
    EXPECT_EQ(cfg["insert_observation_into_local_map"].asSequence().size(), 2U);
  }

  // Keypoints (default): the cell matcher gets a scan layer of its own, built at
  // the end of the first pass, while GICP keeps decimated_for_icp.
  {
    const auto kp = mola::load_yaml_file(file);
    const auto & m = kp["icp_settings_with_vel"]["matchers"].asSequence();
    ASSERT_EQ(m.size(), 2U);
    const auto cells = mrpt::containers::yaml(m.at(1));
    EXPECT_EQ(cells["params"]["scan_side"].as<std::string>(), "points");
    const auto & lm = cells["params"]["layerMatches"].asSequence();
    ASSERT_EQ(lm.size(), 1U);
    EXPECT_EQ(mrpt::containers::yaml(lm.at(0))["local"].as<std::string>(), "decimated_for_cells");
    const auto & pass1 = kp["observations_filter_1st_pass"].asSequence();
    ASSERT_GE(pass1.size(), 2U);
    EXPECT_EQ(
      mrpt::containers::yaml(pass1.back())["params"]["output_pointcloud_layer"].as<std::string>(),
      "decimated_for_cells");
  }

  // Default feed: that of MOLA_CELLS_FEED=between, plus a second pipeline
  // between keyframes for the point map alone.
  {
    const auto def = mola::load_yaml_file(file);
    const auto between = [&file]() {
      const ScopedEnv variant({{"MOLA_CELLS_FEED", "between"}});
      return mola::load_yaml_file(file);
    }();
    const auto & lmu = def["params"]["local_map_updates"];
    const auto & lmuBetween = between["params"]["local_map_updates"];
    // The same keyframes, and the same rule for the cells:
    for (const char * key :
         {"min_translation_between_keyframes", "min_rotation_between_keyframes"}) {
      EXPECT_EQ(lmu[key].as<std::string>(), lmuBetween[key].as<std::string>()) << key;
      EXPECT_EQ(
        lmu["between_keyframes"][key].as<std::string>(),
        lmuBetween["between_keyframes"][key].as<std::string>())
        << key;
    }
    EXPECT_EQ(def["insert_observation_into_local_map"].asSequence().size(), 2U);
    ASSERT_TRUE(def.has("insert_observation_between_keyframes"));
    EXPECT_EQ(cellsMapInput(def, "insert_observation_between_keyframes"), "cells_keypoints_fine");
    EXPECT_FALSE(between.has("insert_observation_between_keyframes_2"));
    EXPECT_FALSE(lmuBetween.has("between_keyframes_2"));

    // The new pipeline feeds the point map, and only with an IMU de-skew:
    ASSERT_TRUE(def.has("insert_observation_between_keyframes_2"));
    EXPECT_EQ(def["insert_observation_between_keyframes_2"].asSequence().size(), 1U);
    EXPECT_EQ(cellsMapInput(def, "insert_observation_between_keyframes_2"), "decimated_for_map");
    const auto & bk2 = lmu["between_keyframes_2"];
    EXPECT_TRUE(bk2["measure_from_last_kf_only"].as<bool>());
    EXPECT_EQ(
      bk2["min_translation_between_keyframes"].as<std::string>(),
      "if(DESKEW_WITHOUT_IMU > 0.5, 1e6, 0)");
    // Not the whole scan:
    const auto distance = [&file]() {
      const auto cfg = mola::load_yaml_file(file);
      const mrpt::containers::yaml filter(
        cfg["insert_observation_between_keyframes_2"].asSequence().at(0));
      return filter["params"]["min_distance_to_target"].as<double>();
    };
    EXPECT_DOUBLE_EQ(distance(), 0.11);
    const ScopedEnv variant({{"MOLA_POINTS_MIN_DISTANCE_TO_MAP", "0.2"}});
    EXPECT_DOUBLE_EQ(distance(), 0.2);
  }

  const auto cfg = [&file]() {
    const ScopedEnv variant(
      {{"MOLA_CELLS_SCAN_SIDE", "point_covs"}, {"MOLA_CELLS_FEED", "between"}});
    return mola::load_yaml_file(file);
  }();

  // MOLA_CELLS_FEED=between: the cell layer is fed at keyframes and between them:
  EXPECT_EQ(cfg["insert_observation_into_local_map"].asSequence().size(), 2U);
  ASSERT_TRUE(cfg.has("insert_observation_between_keyframes"));
  EXPECT_EQ(cfg["insert_observation_between_keyframes"].asSequence().size(), 1U);
  EXPECT_EQ(cellsMapInput(cfg, "insert_observation_between_keyframes"), "cells_keypoints_fine");
  const auto & bk = cfg["params"]["local_map_updates"]["between_keyframes"];
  EXPECT_DOUBLE_EQ(bk["min_translation_between_keyframes"].as<double>(), 0.5);
  EXPECT_DOUBLE_EQ(bk["min_rotation_between_keyframes"].as<double>(), 10.0);
  // The keyframe policy of the point map is untouched:
  EXPECT_TRUE(cfg["params"]["local_map_updates"].has("min_translation_between_keyframes"));

  const auto & m = cfg["icp_settings_with_vel"]["matchers"].asSequence();
  ASSERT_EQ(m.size(), 2U);
  EXPECT_EQ(mrpt::containers::yaml(m.at(1))["params"]["scan_side"].as<std::string>(), "point_covs");

  // The scan covariances come after the GICP observation layer is filled:
  const auto & pass2 = cfg["observations_filter_2nd_pass"].asSequence();
  ASSERT_GE(pass2.size(), 2U);
  EXPECT_EQ(
    mrpt::containers::yaml(pass2.back())["class_name"].as<std::string>(),
    "mp2p_icp_filters::FilterPointCovariances");
  EXPECT_EQ(
    mrpt::containers::yaml(pass2.at(pass2.size() - 2))["class_name"].as<std::string>(),
    "mp2p_icp_filters::FilterMerge");
}

TEST(Pipelines, DefaultIsTheDualMap)
{
  const ScopedEnv unset(
    {{"MOLA_MINIMUM_ICP_QUALITY", nullptr},
     {"MOLA_GYRO_ROTATION_PRIOR", nullptr},
     {"MOLA_OBSERVATION_RADIUS_OUTLIER_RATIO", nullptr},
     {"MOLA_OBSERVATION_RADIUS_LAYER", nullptr},
     {"MOLA_GUI_LOCAL_MAP_HIDDEN_LAYERS", nullptr},
     {"MOLA_MAXIMUM_RANGE_FILTER", nullptr},
     {"MOLA_MINIMUM_ICP_QUALITY_AT_START", nullptr},
     {"MOLA_MAX_ICP_ITERATIONS_NO_MOTION_MODEL", nullptr},
     {"MOLA_CELLS_COUNT_IN_PAIRED_RATIO", nullptr},
     {"MOLA_ONLY_FIRST_MATCHER_NO_MOTION_MODEL", nullptr},
     {"MOLA_ICP_COV_MAX_PAIR_SIGMA", nullptr}});
  const auto load = [](const char * name) {
    return mola::load_yaml_file((pipelinesDir() / name).string());
  };

  // The dual map comes with defaults of its own:
  {
    const auto cfg = load("lidar3d-default.yaml");
    EXPECT_EQ(cfg["localmap_generator"].asSequence().size(), 2U);
    EXPECT_EQ(cfg["icp_settings_with_vel"]["matchers"].asSequence().size(), 2U);
    const auto & p = cfg["params"];
    EXPECT_DOUBLE_EQ(p["min_icp_goodness"].as<double>(), 0.25);
    EXPECT_DOUBLE_EQ(p["min_icp_goodness_at_start"].as<double>(), 0.55);
    EXPECT_TRUE(p["gyro_rotation_prior"]["enabled"].as<bool>());
    EXPECT_DOUBLE_EQ(p["observation_radius_outlier_ratio"].as<double>(), 10.0);
    EXPECT_EQ(p["max_icp_iterations_without_motion_model"].as<int>(), 50);
    EXPECT_TRUE(p["only_first_matcher_without_motion_model"].as<bool>());
    EXPECT_EQ(p["observation_radius_layer"].as<std::string>(), "decimated_for_icp");
    EXPECT_EQ(p["visualization"]["local_map_hidden_layers"].as<std::string>(), "cells");
    const auto deskew = mrpt::containers::yaml(cfg["observations_deskew_pass"].asSequence().at(0));
    EXPECT_EQ(deskew["params"]["range_max"].as<std::string>(), "1.6*ESTIMATED_OBSERVATION_RADIUS");
    // The ICP quality is that of the points alone:
    const auto cells =
      mrpt::containers::yaml(cfg["icp_settings_with_vel"]["matchers"].asSequence().at(1));
    EXPECT_FALSE(cells["params"]["count_in_paired_ratio"].as<bool>());
    const auto & cov = cfg["icp_settings_with_vel"]["params"]["covariance"];
    EXPECT_NEAR(cov["max_pair_sigma"].as<double>(), std::sqrt(2.0), 1e-3);
  }
  // Which do not change those of the point map:
  {
    const auto cfg = load("lidar3d-gicp.yaml");
    EXPECT_EQ(cfg["localmap_generator"].asSequence().size(), 1U);
    const auto & p = cfg["params"];
    EXPECT_DOUBLE_EQ(p["min_icp_goodness"].as<double>(), 0.50);
    EXPECT_FALSE(p["gyro_rotation_prior"]["enabled"].as<bool>());
    EXPECT_DOUBLE_EQ(p["observation_radius_outlier_ratio"].as<double>(), 0.0);
    EXPECT_EQ(p["max_icp_iterations_without_motion_model"].as<int>(), 0);
  }
  // And the environment wins:
  {
    const ScopedEnv env(
      {{"MOLA_MINIMUM_ICP_QUALITY", "0.4"}, {"MOLA_GYRO_ROTATION_PRIOR", "false"}});
    const auto cfg = load("lidar3d-default.yaml");
    EXPECT_DOUBLE_EQ(cfg["params"]["min_icp_goodness"].as<double>(), 0.4);
    EXPECT_FALSE(cfg["params"]["gyro_rotation_prior"]["enabled"].as<bool>());
  }
}

TEST(Pipelines, CellMapWindowRule)
{
  const auto window = [](double radius) {
    return mapWindow("lidar3d-gicp-dual-cells.yaml", "remove_cells_farther_than", radius);
  };
  {
    // Default: the same as the point map, max(200, R)
    const ScopedEnv env(
      {{"MOLA_CELLS_MAP_EXTENT", nullptr}, {"MOLA_INCREMENTAL_MAP_MIN_SIZE", nullptr}});
    EXPECT_DOUBLE_EQ(window(67.0), 200.0);
    EXPECT_DOUBLE_EQ(window(250.0), 250.0);
  }
  {
    const ScopedEnv env(
      {{"MOLA_CELLS_MAP_EXTENT", nullptr}, {"MOLA_INCREMENTAL_MAP_MIN_SIZE", "100"}});
    EXPECT_DOUBLE_EQ(window(67.0), 100.0);
  }
  {
    // The full override keeps its meaning:
    const ScopedEnv env({{"MOLA_CELLS_MAP_EXTENT", "60"}});
    EXPECT_DOUBLE_EQ(window(250.0), 60.0);
  }
}

namespace
{
/** The decimate_method of the first-pass filter writing the given layer. */
std::string decimationRuleOf(const mrpt::containers::yaml & cfg, const std::string & layer)
{
  for (const auto & f : cfg["observations_filter_1st_pass"].asSequence()) {
    // A named copy: operator[] on a temporary yaml would leave a dangling proxy.
    const mrpt::containers::yaml filter(f);
    const auto & p = filter["params"];
    if (
      p.has("output_pointcloud_layer") && p["output_pointcloud_layer"].as<std::string>() == layer) {
      return p["decimate_method"].as<std::string>();
    }
  }
  return {};
}
}  // namespace

TEST(Pipelines, DecimationRulePerStage)
{
  const auto file = (pipelinesDir() / "lidar3d-gicp.yaml").string();
  const std::string first = "DecimateMethod::FirstPoint";
  const std::string cta = "DecimateMethod::ClosestToAverage";
  unsetEnv("MOLA_DECIMATE_METHOD");
  unsetEnv("MOLA_DECIMATE_METHOD_ICP");

  // Defaults: both stages keep the first point.
  {
    const auto cfg = mola::load_yaml_file(file);
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_map"), first);
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_icp"), first);
  }
  // The shared variable alone still sets both stages:
  {
    setEnv("MOLA_DECIMATE_METHOD", cta);
    const auto cfg = mola::load_yaml_file(file);
    unsetEnv("MOLA_DECIMATE_METHOD");
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_map"), cta);
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_icp"), cta);
  }
  // The ICP variable sets the ICP stage only:
  {
    setEnv("MOLA_DECIMATE_METHOD_ICP", cta);
    const auto cfg = mola::load_yaml_file(file);
    unsetEnv("MOLA_DECIMATE_METHOD_ICP");
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_map"), first);
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_icp"), cta);
  }
  // A pipeline that defines the shared rule sets both stages:
  {
    const auto cfg =
      mola::load_yaml_file((pipelinesDir() / "lidar3d-default-voxelavg.yaml").string());
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_map"), "DecimateMethod::VoxelAverage");
    EXPECT_EQ(decimationRuleOf(cfg, "decimated_for_icp"), "DecimateMethod::VoxelAverage");
  }
}

TEST(Pipelines, ThinCellsDefaults)
{
  const std::string dual = "lidar3d-gicp-dual-cells.yaml";
  for (const char * scanSide : {"points", "point_covs", "keypoints"}) {
    SCOPED_TRACE(scanSide);
    const ScopedEnv env{{"MOLA_CELLS_SCAN_SIDE", scanSide}, {"MOLA_CELLS_THIN_RINGS", nullptr}};
    EXPECT_EQ(thinCellRings(dual), 3);
  }
  const ScopedEnv unset{{"MOLA_CELLS_SCAN_SIDE", nullptr}, {"MOLA_CELLS_THIN_RINGS", nullptr}};
  EXPECT_EQ(thinCellRings("lidar3d-cells.yaml"), 0);
  {
    const ScopedEnv env{{"MOLA_CELLS_THIN_RINGS", "0"}};
    EXPECT_EQ(thinCellRings(dual), 0);
  }
}

TEST(Pipelines, CellsOfFewScanLinesDefaults)
{
  const std::string dual = "lidar3d-gicp-dual-cells.yaml";
  const ScopedEnv unset{
    {"MOLA_CELLS_LOW_SUPPORT", nullptr}, {"MOLA_CELLS_LOW_SUPPORT_MIN_RINGS", nullptr}};
  EXPECT_EQ(lowSupportPolicy(dual), "drop");
  EXPECT_EQ(lowSupportPolicy("lidar3d-cells.yaml"), "none");
  EXPECT_EQ(lowSupportPolicy("lidar3d-gicp.yaml"), "");
  {
    const ScopedEnv env{{"MOLA_CELLS_LOW_SUPPORT", "none"}};
    EXPECT_EQ(lowSupportPolicy(dual), "none");
  }
  for (const auto & pipeline : {dual, std::string("lidar3d-cells.yaml")}) {
    SCOPED_TRACE(pipeline);
    EXPECT_EQ(lowSupportMinRings(pipeline), "3");
    const ScopedEnv env{{"MOLA_CELLS_LOW_SUPPORT_MIN_RINGS", "2"}};
    EXPECT_EQ(lowSupportMinRings(pipeline), "2");
  }
}

TEST(Pipelines, PairInPlaneWeightDefaults)
{
  const ScopedEnv unset{
    {"MOLA_LOCALMAP_PAIR_IN_PLANE_WEIGHT", nullptr}, {"MOLA_LOCALMAP_CLASS", nullptr}};
  for (const char * pipeline : {"lidar3d-gicp.yaml", "lidar3d-gicp-dual-cells.yaml"}) {
    SCOPED_TRACE(pipeline);
    EXPECT_DOUBLE_EQ(pairInPlaneWeight(pipeline), 1e-4);
    const ScopedEnv env{{"MOLA_LOCALMAP_PAIR_IN_PLANE_WEIGHT", "1"}};
    EXPECT_DOUBLE_EQ(pairInPlaneWeight(pipeline), 1.0);
  }
}

TEST(Pipelines, DeskewWindowFromTheWholeSweep)
{
  // Any de-skew whose input is not the raw cloud, which a filter may have
  // reduced to a small part of the sweep, sizes its window after the raw one:
  const ScopedEnv unset{{"MOLA_DESKEW_TIME_SPAN_LAYER", nullptr}};
  size_t checked = 0;
  for (const auto & file : shippedPipelines()) {
    SCOPED_TRACE(file.filename().string());
    const auto cfg = mola::load_yaml_file(file.string());
    for (const char * pass :
         {"observations_deskew_pass", "observations_filter_1st_pass",
          "observations_filter_2nd_pass", "observations_filter_final_pass",
          "observations_filter_deskew_for_visualization"}) {
      if (!cfg.has(pass) || !cfg[pass].isSequence()) {
        continue;
      }
      SCOPED_TRACE(pass);
      for (const auto & f : cfg[pass].asSequence()) {
        const mrpt::containers::yaml filter(f);
        if (filter["class_name"].as<std::string>() != "mp2p_icp_filters::FilterDeskew") {
          continue;
        }
        const mrpt::containers::yaml p = filter["params"];
        if (p["input_pointcloud_layer"].as<std::string>() == "raw") {
          continue;
        }
        EXPECT_EQ(p.getOrDefault<std::string>("time_span_layer", "(none)"), "raw");
        checked++;
      }
    }
  }
  EXPECT_GT(checked, 0U);
}
