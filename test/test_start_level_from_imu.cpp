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
 * @file   test_start_level_from_imu.cpp
 * @brief  Start with pitch & roll from the IMU, also if there is no IMU after all
 * @author Jose Luis Blanco Claraco
 */

#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/get_env.h>

#include <memory>
#include <optional>

#include "synthetic_world.h"

using namespace lo_test;

namespace
{
constexpr double DURATION = 4.0;        // [s]
constexpr double SCAN_PERIOD = 0.1;     // [s]
constexpr double IMU_PERIOD = 0.01;     // [s]
constexpr double NO_IMU_TIMEOUT = 1.0;  // [s]
constexpr double PITCH_DEG = 10.0;      // of the vehicle, at rest
constexpr double ROLL_DEG = -5.0;
constexpr double MAX_ERROR_DEG = 0.5;

mrpt::obs::CObservationIMU::Ptr accelerometer(const mrpt::poses::CPose3D & vehicle, double t)
{
  const auto acc = vehicle.inverseRotateVector({0, 0, 9.81});
  auto obs = mrpt::obs::CObservationIMU::Create();
  obs->sensorLabel = "imu";
  obs->timestamp = mrpt::Clock::fromDouble(t);
  obs->set(mrpt::obs::IMU_X_ACC, acc.x);
  obs->set(mrpt::obs::IMU_Y_ACC, acc.y);
  obs->set(mrpt::obs::IMU_Z_ACC, acc.z);
  obs->set(mrpt::obs::IMU_WX, 0.0);
  obs->set(mrpt::obs::IMU_WY, 0.0);
  obs->set(mrpt::obs::IMU_WZ, 0.0);
  return obs;
}

struct FirstPose
{
  double time = 0;  // [s] since the first scan
  double pitch_deg = 0;
  double roll_deg = 0;
  size_t num_poses = 0;  // of the whole trajectory
};

// Runs LO on a tilted vehicle at rest, with an IMU from `imuStart` on, if any, whose
// readings arrive this long [s] before the scans of the same time. The clock of the
// LiDAR is 100 s ahead during the first `scansAhead` scans.
std::optional<FirstPose> run(
  double noImuTimeout, const std::optional<double> & imuStart, double imuLead = 0,
  mola::InitLocalization method = mola::InitLocalization::PitchAndRollFromIMU,
  bool zDownOrientation = false, int scansAhead = 0)
{
  auto liodom = mola::LidarOdometry::Create();
  auto stateEstimator = mola::state_estimation_simple::StateEstimationSimple::Create();
  mola::MinimalModuleContainer moduleContainer = {{liodom, stateEstimator}};

  liodom->setMinLoggingLevel(mrpt::system::LVL_ERROR);
  liodom->initialize(mola::load_yaml_file(mrpt::get_env<std::string>("LO_PIPELINE_YAML")));
  liodom->params_.simplemap.generate = false;
  liodom->params_.estimated_trajectory.output_file.clear();
  liodom->params_.lidar_sensor_labels.assign(1, std::regex("lidar"));
  liodom->params_.imu_sensor_label = std::regex("imu");
  auto & il = liodom->params_.initial_localization;
  il.method = method;
  // Less than the scans received while waiting for an IMU, none of which may be lost:
  liodom->params_.max_lidar_queue_before_drop = 5;
  il.imu_initial_calibration_no_imu_timeout = noImuTimeout;

  stateEstimator->setMinLoggingLevel(mrpt::system::LVL_ERROR);
  stateEstimator->initialize(
    mola::load_yaml_file(mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML")));

  const auto world = unique_hall();
  const auto vehicle = mrpt::poses::CPose3D::FromXYZYawPitchRoll(
    12, 12, 0, 0, mrpt::DEG2RAD(PITCH_DEG), mrpt::DEG2RAD(ROLL_DEG));

  const double t0 = 1000.0;
  const auto imuPerScan = static_cast<int>(SCAN_PERIOD / IMU_PERIOD + 0.5);
  const auto numScans = static_cast<int>(DURATION / SCAN_PERIOD);
  for (int i = 0; i < numScans; i++) {
    const double t = i * SCAN_PERIOD;
    liodom->onNewObservation(scan(world, vehicle, t0 + t + (i < scansAhead ? 100.0 : 0.0)));
    wait_idle(*liodom);
    for (int j = 1; j <= imuPerScan; j++) {
      const double tImu = t + j * IMU_PERIOD + imuLead;
      if (imuStart && tImu >= *imuStart) {
        const auto obs = accelerometer(vehicle, t0 + tImu);
        if (zDownOrientation) {
          mrpt::math::CQuaternionDouble q;
          (mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 0, 0, 0, 0, M_PI) + vehicle)
            .getAsQuaternion(q);
          obs->set(mrpt::obs::IMU_ORI_QUAT_W, q.r());
          obs->set(mrpt::obs::IMU_ORI_QUAT_X, q.x());
          obs->set(mrpt::obs::IMU_ORI_QUAT_Y, q.y());
          obs->set(mrpt::obs::IMU_ORI_QUAT_Z, q.z());
        }
        liodom->onNewObservation(obs);
      }
    }
    wait_idle(*liodom);
  }

  liodom->flushPendingLidarScans();
  const auto path = liodom->estimatedTrajectory();
  if (path.empty()) {
    return {};
  }
  const auto & [stamp, pose] = *path.begin();
  FirstPose f;
  f.time = mrpt::Clock::toDouble(stamp) - t0;
  f.pitch_deg = mrpt::RAD2DEG(pose.pitch);
  f.roll_deg = mrpt::RAD2DEG(pose.roll);
  f.num_poses = path.size();
  return f;
}
}  // namespace

TEST(StartLevelFromImu, LevelsTheFirstPose)
{
  const auto f = run(NO_IMU_TIMEOUT, 0.0);
  ASSERT_TRUE(f.has_value());
  EXPECT_NEAR(f->pitch_deg, PITCH_DEG, MAX_ERROR_DEG);
  EXPECT_NEAR(f->roll_deg, ROLL_DEG, MAX_ERROR_DEG);
}

// An IMU that starts later than the LiDAR, but within the limit, is waited for
// even if its first second of data ends after it:
TEST(StartLevelFromImu, WaitsForALateImu)
{
  const auto f = run(NO_IMU_TIMEOUT, 0.8 * NO_IMU_TIMEOUT);
  ASSERT_TRUE(f.has_value());
  EXPECT_GT(f->time, NO_IMU_TIMEOUT);
  EXPECT_NEAR(f->pitch_deg, PITCH_DEG, MAX_ERROR_DEG);
  EXPECT_NEAR(f->roll_deg, ROLL_DEG, MAX_ERROR_DEG);
}

// Readings already received, but newer than the scan being processed, also tell
// that there is an IMU:
TEST(StartLevelFromImu, WaitsForReadingsNotConsumedYet)
{
  const double imuLead = 0.5;
  const auto f = run(NO_IMU_TIMEOUT, NO_IMU_TIMEOUT + 0.4, imuLead);
  ASSERT_TRUE(f.has_value());
  EXPECT_NEAR(f->pitch_deg, PITCH_DEG, MAX_ERROR_DEG);
  EXPECT_NEAR(f->roll_deg, ROLL_DEG, MAX_ERROR_DEG);
}

TEST(StartLevelFromImu, StartsWithoutImuAfterTheLimit)
{
  const auto f = run(NO_IMU_TIMEOUT, {});
  ASSERT_TRUE(f.has_value());
  EXPECT_GT(f->time, NO_IMU_TIMEOUT);
  EXPECT_LT(f->time, NO_IMU_TIMEOUT + 3 * SCAN_PERIOD);
  EXPECT_NEAR(f->pitch_deg, 0.0, MAX_ERROR_DEG);
  EXPECT_NEAR(f->roll_deg, 0.0, MAX_ERROR_DEG);
}

TEST(StartLevelFromImu, WaitsForeverByDefault)
{
  EXPECT_EQ(
    mola::LidarOdometry::Create()
      ->params_.initial_localization.imu_initial_calibration_no_imu_timeout,
    0.0);
  EXPECT_FALSE(run(0.0, {}).has_value());
}

// InitLocalization::Auto with an IMU is the same as PitchAndRollFromIMU:
TEST(StartLevelFromImu, AutoLevelsWithAnImu)
{
  for (const double imuStart : {0.0, 0.5}) {
    const auto f = run(0.0, imuStart, 0, mola::InitLocalization::Auto);
    const auto expected = run(0.0, imuStart);
    ASSERT_TRUE(f.has_value());
    ASSERT_TRUE(expected.has_value());
    EXPECT_NEAR(f->pitch_deg, PITCH_DEG, MAX_ERROR_DEG);
    EXPECT_NEAR(f->roll_deg, ROLL_DEG, MAX_ERROR_DEG);
    EXPECT_EQ(f->time, expected->time);
    EXPECT_EQ(f->num_poses, expected->num_poses);
  }
}

// ... and without one it starts at the fixed pose, with the first scan: those
// received while it waited are not lost.
TEST(StartLevelFromImu, AutoWithoutAnImuKeepsAllScans)
{
  const auto f = run(0.0, {}, 0, mola::InitLocalization::Auto);
  const auto expected = run(0.0, {}, 0, mola::InitLocalization::FixedPose);
  ASSERT_TRUE(f.has_value());
  ASSERT_TRUE(expected.has_value());
  EXPECT_NEAR(f->time, 0.0, 1e-6);
  EXPECT_EQ(f->num_poses, expected->num_poses);
  EXPECT_NEAR(f->pitch_deg, 0.0, MAX_ERROR_DEG);
  EXPECT_NEAR(f->roll_deg, 0.0, MAX_ERROR_DEG);
}

// An IMU whose own orientation has the z axis of the world pointing down:
TEST(StartLevelFromImu, AutoIgnoresAnUpsideDownOrientation)
{
  const auto f = run(0.0, 0.0, 0, mola::InitLocalization::Auto, true);
  ASSERT_TRUE(f.has_value());
  EXPECT_NEAR(f->pitch_deg, PITCH_DEG, MAX_ERROR_DEG);
  EXPECT_NEAR(f->roll_deg, ROLL_DEG, MAX_ERROR_DEG);
}

// The clock of the LiDAR is set back while waiting for an IMU that there is not:
TEST(StartLevelFromImu, AutoStartsAfterAClockJump)
{
  constexpr int SCANS_AHEAD = 3;
  const auto f = run(0.0, {}, 0, mola::InitLocalization::Auto, false, SCANS_AHEAD);
  ASSERT_TRUE(f.has_value());
  EXPECT_NEAR(f->time, SCANS_AHEAD * SCAN_PERIOD, 1e-6);
  EXPECT_EQ(f->num_poses, static_cast<size_t>(DURATION / SCAN_PERIOD) - SCANS_AHEAD);
}
