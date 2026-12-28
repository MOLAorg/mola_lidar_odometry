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
 * @file   test_search_after_gap.cpp
 * @brief  Recovery of the odometry after a gap in the scans, on synthetic
 *         worlds and sensor data generated on the fly.
 */

#include <gtest/gtest.h>
#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_relocalization/relocalization.h>
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/get_env.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/random/RandomGenerators.h>

#include <cmath>
#include <cstdlib>
#include <functional>
#include <map>
#include <regex>
#include <string>

#include "synthetic_world.h"

namespace
{
using namespace lo_test;

constexpr double GAP_START = 6.0;  // [s]
constexpr double GAP_END = 10.0;
constexpr double DURATION = 13.0;

struct Scenario
{
  World world;
  std::function<mrpt::math::TPose3D(double)> path;  //!< of the vehicle, at each time [s]
  bool searchAfterGap = true;
  bool withGap = true;
  bool withImu = false;          //!< its readings do not stop in the gap
  double imuDelay = 0;           //!< [s] of its readings
  int partialScansAfterGap = 0;  //!< with only a sector of the points
  bool nameOfLayer = true;       //!< if false, the pipeline does not tell which layer to use
  double maxHalfWidthXY = 50.0;
};

using Path = std::map<double, mrpt::poses::CPose3D>;

mrpt::obs::CObservationIMU::Ptr gyro_and_accelerometer(const Scenario & sc, double t)
{
  auto & rng = mrpt::random::getRandomGenerator();
  constexpr double H = 1e-3;
  const double tm = t - sc.imuDelay;
  const double rate = mrpt::math::wrapToPi(sc.path(tm + H).yaw - sc.path(tm - H).yaw) / (2 * H);

  auto obs = mrpt::obs::CObservationIMU::Create();
  obs->sensorLabel = "imu";
  obs->timestamp = mrpt::Clock::fromDouble(1000.0 + t);
  obs->set(mrpt::obs::IMU_WX, rng.drawGaussian1D(0, 1e-3));
  obs->set(mrpt::obs::IMU_WY, rng.drawGaussian1D(0, 1e-3));
  obs->set(mrpt::obs::IMU_WZ, rate + rng.drawGaussian1D(0, 1e-3));
  obs->set(mrpt::obs::IMU_X_ACC, rng.drawGaussian1D(0, 1e-2));
  obs->set(mrpt::obs::IMU_Y_ACC, rng.drawGaussian1D(0, 1e-2));
  obs->set(mrpt::obs::IMU_Z_ACC, 9.81 + rng.drawGaussian1D(0, 1e-2));
  return obs;
}

/// Runs the odometry, from the true initial pose, and returns its path.
Path run(const Scenario & sc)
{
  mrpt::random::getRandomGenerator().randomize(1234);

  const auto set_env = [](const std::string & name, const std::string & value) {
    ::setenv(name.c_str(), value.c_str(), 1);
  };
  const auto p0 = sc.path(0);
  set_env("MOLA_LO_INITIAL_LOCALIZATION_METHOD", "InitLocalization::FixedPose");
  set_env("MOLA_INITIAL_X", std::to_string(p0.x));
  set_env("MOLA_INITIAL_Y", std::to_string(p0.y));
  set_env("MOLA_INITIAL_YAW", std::to_string(mrpt::RAD2DEG(p0.yaw)));
  set_env("MOLA_LO_SEARCH_AFTER_GAP", sc.searchAfterGap ? "true" : "false");
  set_env("MOLA_LO_SEARCH_AFTER_GAP_MAX_XY", std::to_string(sc.maxHalfWidthXY));

  auto liodom = mola::LidarOdometry::Create();
  auto stateEstimator = mola::state_estimation_simple::StateEstimationSimple::Create();
  mola::MinimalModuleContainer moduleContainer = {{liodom, stateEstimator}};

  liodom->setMinLoggingLevel(mrpt::system::LVL_INFO);
  liodom->initialize(mola::load_yaml_file(mrpt::get_env<std::string>("LO_PIPELINE_YAML")));
  liodom->params_.simplemap.generate = false;
  liodom->params_.estimated_trajectory.output_file.clear();
  liodom->params_.lidar_sensor_labels.assign(1, std::regex("lidar"));
  liodom->params_.imu_sensor_label = std::regex("imu");
  if (!sc.nameOfLayer) {
    liodom->params_.observation_radius_layer.clear();
  }

  stateEstimator->setMinLoggingLevel(mrpt::system::LVL_WARN);
  stateEstimator->initialize(
    mola::load_yaml_file(mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML")));

  int partialScans = sc.partialScansAfterGap;
  for (int i = 0; i < static_cast<int>(DURATION * 100); i++) {
    const double t = 0.01 * i;
    if (sc.withImu) {
      const auto obs = gyro_and_accelerometer(sc, t);
      stateEstimator->fuse_imu(*obs);
      liodom->onNewObservation(obs);
    }
    const bool inGap = sc.withGap && t > GAP_START && t < GAP_END;
    if (i % 10 != 0 || inGap) {
      continue;
    }
    auto obs = scan(sc.world, mrpt::poses::CPose3D(sc.path(t)), 1000.0 + t);
    if (t >= GAP_END && partialScans > 0) {
      partialScans--;
      auto sector = mrpt::maps::CSimplePointsMap::Create();
      for (size_t k = 0; k < obs->pointcloud->size(); k++) {
        mrpt::math::TPoint3Df p;
        obs->pointcloud->getPointFast(k, p.x, p.y, p.z);
        if (std::abs(std::atan2(p.y, p.x)) < mrpt::DEG2RAD(25.0)) {
          sector->insertPointFast(p.x, p.y, p.z);
        }
      }
      obs->pointcloud = sector;
    }
    liodom->onNewObservation(obs);
    wait_idle(*liodom);
    liodom->spinOnce();
  }

  // (with an IMU, a scan waits for its readings)
  wait_idle(*liodom);

  Path out;
  for (const auto & [t, p] : liodom->estimatedTrajectory()) {
    // (rounded to the period of the scans)
    out[0.1 * std::round(10.0 * (mrpt::Clock::toDouble(t) - 1000.0))] = mrpt::poses::CPose3D(p);
  }
  return out;
}

struct Error
{
  double xy = 0;       // [m]
  double yaw_deg = 0;  // [deg]
};

Error error_at_end(const Scenario & sc, const Path & path)
{
  if (path.empty()) {
    ADD_FAILURE() << "Empty path";
    return {};
  }
  const auto & [t, p] = *path.rbegin();
  EXPECT_GT(t, DURATION - 0.25);
  const auto truth = sc.path(t);
  Error e;
  e.xy = std::hypot(p.x() - truth.x, p.y() - truth.y);
  e.yaw_deg = mrpt::RAD2DEG(std::abs(mrpt::math::wrapToPi(p.yaw() - truth.yaw)));
  return e;
}

/// Along the hall at 1 m/s, with a turn of 120 deg during the gap.
mrpt::math::TPose3D path_with_turn(double t)
{
  const double k = std::clamp((t - GAP_START) / (GAP_END - GAP_START), 0.0, 1.0);
  return {4.0 + 1.0 * t, 14.5, 0, mrpt::DEG2RAD(120.0) * k, 0, 0};
}

/// The same, but turning faster: the turn ends half a second before the gap does.
mrpt::math::TPose3D path_with_fast_turn(double t)
{
  const double k = std::clamp(t - (GAP_END - 1.5), 0.0, 1.0);
  return {4.0 + 1.0 * t, 14.5, 0, mrpt::DEG2RAD(120.0) * k, 0, 0};
}

/// At rest until the gap; at 1.2 m/s, and with a turn of 90 deg, since it starts.
mrpt::math::TPose3D path_starting_in_gap(double t)
{
  const double dt = std::max(0.0, t - GAP_START);
  return {9.0 + 1.2 * dt, 14.5, 0, mrpt::DEG2RAD(90.0) * std::min(1.0, dt / 4.0), 0, 0};
}

/// The hall, with furniture: walls alone say little about the position along them.
World furnished_hall()
{
  auto w = unique_hall();
  for (const auto & [x, y, half] : std::vector<mrpt::math::TPoint3D>{
         {4, 21, 0.8},
         {9, 10.5, 0.6},
         {12, 18.5, 1.0},
         {17, 10, 0.5},
         {19, 22, 1.2},
         {22, 17, 0.6},
         {25, 11, 1.0},
         {28, 22, 0.7},
         {33, 12, 0.8}}) {
    add_box(w, x, y, half);
  }
  return w;
}

Scenario hall()
{
  Scenario sc;
  sc.world = furnished_hall();
  sc.path = path_with_turn;
  return sc;
}

class SearchAfterGap : public ::testing::Test
{
protected:
  void SetUp() override
  {
#if !defined(MOLA_RELOCALIZATION_HAS_SCAN_SEARCH)
    GTEST_SKIP() << "It needs a newer version of mola_relocalization";
#endif
  }
};
}  // namespace

// What the option is for: too far, and too turned, for the registration to converge.
TEST_F(SearchAfterGap, WithoutItThePoseIsLost)
{
  auto sc = hall();
  sc.searchAfterGap = false;
  const auto e = error_at_end(sc, run(sc));
  EXPECT_GT(e.xy + e.yaw_deg / 20.0, 1.0);
}

TEST_F(SearchAfterGap, RecoversThePose)
{
  const auto sc = hall();
  const auto e = error_at_end(sc, run(sc));
  EXPECT_LT(e.xy, 0.1);
  EXPECT_LT(e.yaw_deg, 1.0);
}

TEST_F(SearchAfterGap, RecoversThePoseWithTheImuGoingOn)
{
  auto sc = hall();
  sc.withImu = true;
  const auto e = error_at_end(sc, run(sc));
  EXPECT_LT(e.xy, 0.1);
  EXPECT_LT(e.yaw_deg, 1.0);
}

// The clocks can't be compared before the first turn, which is the one of the gap: when it ends,
// the readings show only half of it.
TEST_F(SearchAfterGap, RecoversThePoseWithTheClockOfTheImuNotCheckedYet)
{
  auto sc = hall();
  sc.path = path_with_fast_turn;
  sc.withImu = true;
  sc.imuDelay = 1.0;
  const auto e = error_at_end(sc, run(sc));
  EXPECT_LT(e.xy, 0.1);
  EXPECT_LT(e.yaw_deg, 1.0);
}

TEST_F(SearchAfterGap, RecoversThePoseWithoutTheNameOfTheLayer)
{
  auto sc = hall();
  sc.nameOfLayer = false;
  const auto e = error_at_end(sc, run(sc));
  EXPECT_LT(e.xy, 0.1);
  EXPECT_LT(e.yaw_deg, 1.0);
}

TEST_F(SearchAfterGap, RecoversThePoseIfItStartsToMoveInTheGap)
{
  auto sc = hall();
  sc.path = path_starting_in_gap;
  const auto e = error_at_end(sc, run(sc));
  EXPECT_LT(e.xy, 0.1);
  EXPECT_LT(e.yaw_deg, 1.0);
}

// A first scan with only a sector of the points is not used.
TEST_F(SearchAfterGap, WaitsForAWholeScan)
{
  auto sc = hall();
  sc.partialScansAfterGap = 2;
  const auto path = run(sc);
  EXPECT_EQ(path.count(0.1 * std::round(10 * GAP_END)), 0u);
  const auto e = error_at_end(sc, path);
  EXPECT_LT(e.xy, 0.1);
  EXPECT_LT(e.yaw_deg, 1.0);
}

// ...but not forever, in case it is the scene what has changed.
TEST_F(SearchAfterGap, DoesNotWaitForever)
{
  auto sc = hall();
  sc.path = [](double) { return mrpt::math::TPose3D(9.0, 14.5, 0, 0, 0, 0); };
  sc.partialScansAfterGap = 1000;
  const auto e = error_at_end(sc, run(sc));
  EXPECT_LT(e.xy, 0.1);
}

// A scene that repeats itself, with the vehicle at rest: it must not jump to the next row.
TEST_F(SearchAfterGap, StaysInARepetitiveScene)
{
  Scenario sc;
  sc.world = endless_rows(3.0);
  sc.path = [](double) { return mrpt::math::TPose3D(0, 1.5, 0, 0, 0, 0); };
  const auto e = error_at_end(sc, run(sc));
  EXPECT_LT(e.xy, 0.1);
  EXPECT_LT(e.yaw_deg, 1.0);
}

TEST_F(SearchAfterGap, NothingChangesWithoutAGap)
{
  auto sc = hall();
  sc.withGap = false;
  sc.withImu = true;
  const auto with = run(sc);
  sc.searchAfterGap = false;
  const auto without = run(sc);
  ASSERT_EQ(with.size(), without.size());
  for (const auto & [t, p] : with) {
    EXPECT_EQ(p.asTPose(), without.at(t).asTPose()) << "t=" << t;
  }
}

// Nor if the region would be larger than the limit: as without the option.
TEST_F(SearchAfterGap, TooLargeARegionIsNotSearched)
{
  auto sc = hall();
  sc.maxHalfWidthXY = 2.0;
  const auto with = run(sc);
  sc.searchAfterGap = false;
  const auto without = run(sc);
  ASSERT_FALSE(with.empty());
  ASSERT_EQ(with.size(), without.size());
  EXPECT_EQ(with.rbegin()->second.asTPose(), without.rbegin()->second.asTPose());
}
