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
 * @file   test_between_keyframes.cpp
 * @brief  Which scans each layer of the local map takes at keyframes and
 *         between them, with the default pipeline on synthetic data.
 */

#include <gtest/gtest.h>
#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mola_yaml/yaml_helpers.h>
#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterDeskew.h>
#include <mp2p_icp_filters/FilterMerge.h>
#include <mrpt/core/get_env.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/string_utils.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "synthetic_world.h"

namespace
{
using namespace lo_test;
using mrpt::poses::CPose3D;

using Env = std::map<std::string, std::string>;

mrpt::containers::yaml load_pipeline(const Env & env)
{
  for (const auto & [name, value] : env) {
    ::setenv(name.c_str(), value.c_str(), 1);
  }
  const auto cfg = mola::load_yaml_file(mrpt::get_env<std::string>("LO_PIPELINE_YAML"));
  for (const auto & [name, value] : env) {
    ::unsetenv(name.c_str());
  }
  return cfg;
}

/// The local map after a scan.
struct MapState
{
  std::string pointMap;                     ///< Its description
  std::size_t numPoints = 0;                ///< Of the point map, if it is a cloud
  std::size_t cellScans = 0;                ///< Scans inserted into the map of cells
  mrpt::maps::CPointsMap::ConstPtr points;  ///< The point map, if it is a cloud
};

/// A vehicle that goes straight ahead in a hall, 0.2 m per scan.
class Vehicle
{
public:
  explicit Vehicle(const Env & env = {}, const std::string & tracesFile = {})
  {
    mrpt::random::Randomize(1234);

    Env all = {
      {"MOLA_LO_INITIAL_LOCALIZATION_METHOD", "InitLocalization::FixedPose"},
      {"MOLA_INITIAL_X", std::to_string(start_.x())},
      {"MOLA_INITIAL_Y", std::to_string(start_.y())},
      {"MOLA_SAVE_TRAJECTORY", "false"},
      {"MOLA_GENERATE_SIMPLEMAP", "false"},
      {"MOLA_SAVE_DEBUG_TRACES", tracesFile.empty() ? "false" : "true"},
      {"MOLA_DEBUG_TRACES_FILE", tracesFile},
      {"MOLA_DESKEW_METHOD", "MotionCompensationMethod::IMU"},
      {"MOLA_MIN_XYZ_BETWEEN_MAP_UPDATES", "1.5"}};
    for (const auto & [name, value] : env) {
      all[name] = value;
    }
    liodom->setMinLoggingLevel(mrpt::system::LVL_ERROR);
    liodom->initialize(load_pipeline(all));
    stateEstimator_->setMinLoggingLevel(mrpt::system::LVL_ERROR);
    stateEstimator_->initialize(
      mola::load_yaml_file(mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML")));
  }

  /// Feeds the next scans, whose points span `sweep` seconds (0: without times),
  /// and returns the local map after each one.
  std::vector<MapState> drive(int numScans, float sweep = 0.02f)
  {
    std::vector<MapState> states;
    for (int i = 0; i < numScans; i++, next_++) {
      const double t = 0.1 * next_;
      const auto pose = start_ + CPose3D::FromTranslation(2.0 * t, 0, 0);
      // The IMU goes ahead of the scans:
      for (; nextImu_ * IMU_PERIOD < t + 0.15; nextImu_++) {
        auto reading = imu(start_, T0 + (nextImu_ + 0.5) * IMU_PERIOD);
        for (const auto field :
             {mrpt::obs::IMU_WX, mrpt::obs::IMU_WY, mrpt::obs::IMU_WZ, mrpt::obs::IMU_X_ACC,
              mrpt::obs::IMU_Y_ACC}) {
          reading->set(field, 0);
        }
        reading->set(mrpt::obs::IMU_Z_ACC, 9.81);
        liodom->onNewObservation(reading);
      }
      liodom->onNewObservation(odometry(mrpt::poses::CPose2D(pose), T0 + t));
      auto obs = scan(world_, pose, T0 + t);
      liodom->onNewObservation(sweep > 0 ? with_point_times(obs, sweep) : obs);
      wait_idle(*liodom);
      states.push_back(mapState());
    }
    return states;
  }

  mola::LidarOdometry::Ptr liodom = mola::LidarOdometry::Create();

private:
  static constexpr double T0 = 1000.0;         // [s]
  static constexpr double IMU_PERIOD = 0.005;  // [s]

  MapState mapState()
  {
    const auto mm = save_local_map(*liodom);
    MapState s;
    const auto & points = mm.layers.at("localmap");
    s.pointMap = points->asString();
    if (const auto * pts = mp2p_icp::MapToPointsMap(*points); pts != nullptr) {
      s.numPoints = pts->size();
      s.points = std::dynamic_pointer_cast<const mrpt::maps::CPointsMap>(points);
    }
    const auto cells = mm.layers.at("cells")->asString();
    const std::string label = " scans=";
    s.cellScans = std::stoul(cells.substr(cells.rfind(label) + label.size()));
    return s;
  }

  const CPose3D start_ = CPose3D::FromXYZYawPitchRoll(3.0, 14.0, 0, 0, 0, 0);
  const World world_ = unique_hall();
  mola::state_estimation_simple::StateEstimationSimple::Ptr stateEstimator_ =
    mola::state_estimation_simple::StateEstimationSimple::Create();
  mola::MinimalModuleContainer moduleContainer_ = {{liodom, stateEstimator_}};
  int next_ = 0;
  int nextImu_ = 0;
};

/// The scans after which a part of the map is larger than before.
std::vector<int> growth(const std::vector<MapState> & states, std::size_t MapState::*part)
{
  std::vector<int> scans;
  std::size_t last = 0;
  for (std::size_t i = 0; i < states.size(); i++) {
    if (states[i].*part > last) {
      scans.push_back(static_cast<int>(i));
    }
    last = states[i].*part;
  }
  return scans;
}

/// The values of a variable of the pipeline, by scan, from the debug traces.
std::vector<double> traced_variable(const std::string & file, const std::string & name)
{
  std::vector<double> values;
  std::ifstream csv(file);
  std::optional<std::size_t> column;
  for (std::string line; std::getline(csv, line);) {
    std::vector<std::string> cells;
    mrpt::system::tokenize(line, ",", cells);
    if (column) {
      values.push_back(std::stod(cells.at(*column)));
      continue;
    }
    const auto it = std::find(cells.begin(), cells.end(), "\"" + name + "\"");
    column = static_cast<std::size_t>(std::distance(cells.begin(), it));
  }
  return values;
}

// The first scan starts the map, and the estimator has no motion model during the
// next ones. Then, a keyframe every 1.5 m, i.e. 8 scans:
constexpr int FIRST_KEYFRAME = 6;
const std::vector<int> KEYFRAMES = {0, FIRST_KEYFRAME, 14, 22};
// And also every 0.5 m, i.e. 3 scans since the last one of either kind:
const std::vector<int> CELL_SCANS = {0, FIRST_KEYFRAME, 9, 12, 14, 17, 20, 22};
constexpr int NUM_SCANS = 25;

// Whether this mp2p_icp can fill the holes of the point map between keyframes:
#if defined(MP2P_ICP_HAS_MERGE_MIN_DISTANCE)
constexpr bool FILLS_HOLES = true;
#else
constexpr bool FILLS_HOLES = false;
#endif

/// The scans that the point map takes with the default pipeline.
std::vector<int> point_map_scans()
{
  if (!FILLS_HOLES) {
    return KEYFRAMES;
  }
  std::vector<int> scans = {0};
  for (int i = FIRST_KEYFRAME; i < NUM_SCANS; i++) {
    scans.push_back(i);
  }
  return scans;
}
}  // namespace

// The point map takes the holes of every scan, the cells do not, and each layer only
// gets the scans of its own list.
TEST(BetweenKeyframes, EachLayerFollowsItsOwnRule)
{
  const auto states = Vehicle().drive(NUM_SCANS);
  EXPECT_EQ(growth(states, &MapState::numPoints), point_map_scans());
  EXPECT_EQ(growth(states, &MapState::cellScans), CELL_SCANS);
  EXPECT_EQ(states.back().cellScans, CELL_SCANS.size());
}

TEST(BetweenKeyframes, WithoutTheListOfThePointMap)
{
  const Env env = {{"MOLA_CELLS_FEED", "between"}};
  const auto states = Vehicle(env).drive(NUM_SCANS);
  EXPECT_EQ(growth(states, &MapState::numPoints), KEYFRAMES);
  EXPECT_EQ(growth(states, &MapState::cellScans), CELL_SCANS);
}

// Between keyframes, the point map only takes points where it had none.
TEST(BetweenKeyframes, OnlyTheHolesOfThePointMap)
{
  if (!FILLS_HOLES) {
    GTEST_SKIP() << "Not with this mp2p_icp";
  }
  for (const double distance : {0.11, 0.30}) {
    const Env env = {{"MOLA_POINTS_MIN_DISTANCE_TO_MAP", std::to_string(distance)}};
    const auto states = Vehicle(env).drive(NUM_SCANS);
    std::size_t added = 0;
    for (int i = 1; i < NUM_SCANS; i++) {
      const auto & before = *states[i - 1].points;
      const auto & after = *states[i].points;
      const bool isKeyframe = std::find(KEYFRAMES.begin(), KEYFRAMES.end(), i) != KEYFRAMES.end();
      double least = 1e3;
      for (std::size_t k = before.size(); k < after.size(); k++) {
        mrpt::math::TPoint3Df pt;
        after.getPoint(k, pt.x, pt.y, pt.z);
        mrpt::math::TPoint3Df closest;
        float distSqr = 0;
        uint64_t id = 0;
        ASSERT_TRUE(before.nn_single_search(pt, closest, distSqr, id));
        least = std::min(least, std::sqrt(static_cast<double>(distSqr)));
      }
      if (isKeyframe) {
        EXPECT_LT(least, distance) << "scan " << i;
      } else {
        EXPECT_GE(least, distance - 1e-3) << "scan " << i;
        added += after.size() - before.size();
      }
    }
    EXPECT_GT(added, 100U) << distance;
  }
}

// The scans that are not de-skewed with an IMU only feed the point map at keyframes.
TEST(BetweenKeyframes, OnlyScansDeskewedWithImu)
{
  struct Case
  {
    std::string method;
    bool pointTimes = true;
  };
  for (const auto & c : {Case{"IMU"}, Case{"IMU", false}, Case{"Linear"}, Case{"None"}}) {
    SCOPED_TRACE(c.method + (c.pointTimes ? "" : ", without times"));
    const bool withImu = c.method == "IMU" && c.pointTimes;
    const auto traces = mrpt::system::getTempFileName() + "_traces.csv";
    std::vector<MapState> states;
    {
      const Env env = {{"MOLA_DESKEW_METHOD", "MotionCompensationMethod::" + c.method}};
      Vehicle v(env, traces);
      states = v.drive(NUM_SCANS, c.pointTimes ? 0.02f : 0.0f);
    }
    EXPECT_EQ(growth(states, &MapState::numPoints), withImu ? point_map_scans() : KEYFRAMES);
    EXPECT_EQ(growth(states, &MapState::cellScans), CELL_SCANS);

    const auto flag = traced_variable(traces, "DESKEW_WITHOUT_IMU");
    ASSERT_GE(flag.size(), static_cast<std::size_t>(NUM_SCANS - 1));
    for (std::size_t i = FIRST_KEYFRAME; i < flag.size(); i++) {
      EXPECT_EQ(flag[i], withImu ? 0.0 : 1.0) << "scan " << i;
    }
  }
}

// It is decided for each scan by itself, not by the one before.
TEST(BetweenKeyframes, OneScanNotDeskewed)
{
  if (!FILLS_HOLES) {
    GTEST_SKIP() << "Not with this mp2p_icp";
  }
  std::vector<float> sweeps = {0.0f};
#if defined(MP2P_ICP_HAS_DESKEW_SKIP_COUNT)
  // Too short to have IMU readings, so its motion cannot be found:
  sweeps.push_back(1e-5f);
#endif
  Vehicle v;
  v.drive(FIRST_KEYFRAME + 2);
  for (const float sweep : sweeps) {
    const auto before = v.drive(1).back().numPoints;
    const auto without = v.drive(1, sweep).back().numPoints;
    const auto after = v.drive(1).back().numPoints;
    EXPECT_EQ(without, before) << sweep;
    EXPECT_GT(after, without) << sweep;
  }
}

// Nothing goes into the map after a refused registration, nor without mapping.
TEST(BetweenKeyframes, OnlyWhenAKeyframeCould)
{
  Vehicle v;
  auto & params = v.liodom->params_;
  const auto expectNoGrowth = [&v](const MapState & before) {
    const auto states = v.drive(2);
    EXPECT_EQ(states.back().numPoints, before.numPoints);
    EXPECT_EQ(states.back().cellScans, before.cellScans);
  };
  auto last = v.drive(FIRST_KEYFRAME + 2).back();

  const double minGoodness = params.min_icp_goodness;
  params.min_icp_goodness = 1.1;
  expectNoGrowth(last);
  params.min_icp_goodness = minGoodness;
  last = v.drive(2).back();

  params.local_map_updates.enabled = false;
  expectNoGrowth(last);
  params.local_map_updates.enabled = true;
  EXPECT_GT(v.drive(1).back().numPoints, last.numPoints);
}

// Nor while the map is frozen after the initial localization.
TEST(BetweenKeyframes, FrozenMap)
{
  constexpr int FROZEN = 10;
  const Env env = {{"MOLA_LO_INIT_MAP_FREEZE_STEPS", std::to_string(FROZEN)}};
  Vehicle v(env);
  const auto states = v.drive(FROZEN + 5);
  EXPECT_EQ(states[FROZEN].numPoints, states[0].numPoints);
  EXPECT_EQ(states[FROZEN].cellScans, states[0].cellScans);
  EXPECT_GT(states.back().numPoints, states[0].numPoints);
}

// In a map of keyframes, each insertion is one more keyframe.
TEST(BetweenKeyframes, NotIntoAMapOfKeyframes)
{
  const Env keyframeMap = {{"MOLA_LOCALMAP_CLASS", "mola::KeyframePointCloudMap"}};
  const auto states = Vehicle(keyframeMap).drive(NUM_SCANS);
  const auto expected = "KeyframePointCloudMap: " + std::to_string(KEYFRAMES.size()) + " keyframes";
  EXPECT_EQ(states.back().pointMap.substr(0, expected.size()), expected);
  EXPECT_EQ(growth(states, &MapState::cellScans), CELL_SCANS);
}

// Each list needs its policy, and consecutive numbers.
TEST(BetweenKeyframes, WrongPipelines)
{
  const auto start = [](const mrpt::containers::yaml & cfg) {
    auto lo = mola::LidarOdometry::Create();
    lo->setMinLoggingLevel(mrpt::system::LVL_ERROR);
    lo->initialize(cfg);
  };
  const std::string list = "insert_observation_between_keyframes";
  for (const char * suffix : {"_3", "_4"}) {
    auto cfg = load_pipeline({});
    cfg[list + suffix] = cfg[list];
    try {
      start(cfg);
      FAIL() << suffix;
    } catch (const std::exception & e) {
      EXPECT_NE(std::string(e.what()).find(list + suffix), std::string::npos) << e.what();
    }
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
