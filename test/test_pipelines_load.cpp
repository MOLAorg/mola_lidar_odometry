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

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <optional>
#include <random>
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

/** Whether this mola_yaml resolves `$append` against an `$import`ed list. */
bool yamlResolvesAppend()
{
  // Unique names: several test runs may share the temp directory.
  const std::string tag = std::to_string(std::random_device{}());
  const fs::path dir = fs::temp_directory_path();
  const fs::path base = dir / ("mola_lo_test_append_base_" + tag + ".yaml");
  const fs::path child = dir / ("mola_lo_test_append_child_" + tag + ".yaml");
  {
    std::ofstream(base) << "l: [1]\n";
    std::ofstream(child) << "$import: " << base.string() << "\nl:\n  $append: [2]\n";
  }
  const auto cfg = mola::load_yaml_file(child.string());
  fs::remove(base);
  fs::remove(child);
  return cfg["l"].isSequence() && cfg["l"].asSequence().size() == 2;
}
}  // namespace

TEST(Pipelines, DualCellsBlocksFromEnvironment)
{
  const auto file = (pipelinesDir() / "lidar3d-gicp-dual-cells.yaml").string();

  const ScopedEnv defaults(
    {{"MOLA_CELLS_FEED", nullptr},
     {"MOLA_CELLS_SCAN_SIDE", nullptr},
     {"MOLA_CELLS_MIN_XYZ_BETWEEN_UPDATES", nullptr}});

  // The pipeline edits the imported lists with `$append`, which mola_yaml
  // resolves since 3.4.0 (compatibility gate, see agents.md):
  if (!yamlResolvesAppend()) {
    GTEST_SKIP() << "this mola_yaml does not resolve $append";
  }

  // Defaults: keyframes only, plain scan points.
  {
    const auto cfg = mola::load_yaml_file(file);
    EXPECT_FALSE(cfg.has("insert_observation_between_keyframes"));
    EXPECT_FALSE(cfg["params"]["local_map_updates"].has("between_keyframes"));
    const auto & m = cfg["icp_settings_with_vel"]["matchers"].asSequence();
    ASSERT_EQ(m.size(), 2U);
    const auto cells = mrpt::containers::yaml(m.at(1));
    EXPECT_EQ(cells["params"]["scan_side"].as<std::string>(), "points");
    EXPECT_EQ(cfg["insert_observation_into_local_map"].asSequence().size(), 2U);
  }

  // Keypoints: the cell matcher gets a scan layer of its own, built at the end
  // of the first pass, while GICP keeps decimated_for_icp.
  {
    const auto kp = [&file]() {
      const ScopedEnv variant({{"MOLA_CELLS_SCAN_SIDE", "keypoints"}});
      return mola::load_yaml_file(file);
    }();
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

  const auto cfg = [&file]() {
    const ScopedEnv variant(
      {{"MOLA_CELLS_FEED", "between"}, {"MOLA_CELLS_SCAN_SIDE", "point_covs"}});
    return mola::load_yaml_file(file);
  }();

  // The cell layer is fed at keyframes and between them:
  EXPECT_EQ(cfg["insert_observation_into_local_map"].asSequence().size(), 2U);
  ASSERT_TRUE(cfg.has("insert_observation_between_keyframes"));
  EXPECT_EQ(cfg["insert_observation_between_keyframes"].asSequence().size(), 1U);
  const auto & bk = cfg["params"]["local_map_updates"]["between_keyframes"];
  EXPECT_DOUBLE_EQ(bk["min_translation_between_keyframes"].as<double>(), 0.2);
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
