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
 * @file   test_initial_level_check.cpp
 * @brief  Tilt of the map frame from the odometry's motion and the accelerometer
 * @author Jose Luis Blanco Claraco
 */

#include <gtest/gtest.h>
#include <mola_imu_preintegration/MapGravityEstimator.h>
#include <mola_lidar_odometry/InitialLevelCheck.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/poses/CPose3D.h>

#include <cmath>
#include <functional>

namespace
{
constexpr double G = 9.81;
constexpr double IMU_RATE = 250.0;  // [Hz]
constexpr double SCAN_RATE = 10.0;  // [Hz]

// Motion of the vehicle in a level world frame: position, its second
// derivative, and attitude (world <- vehicle), as functions of time.
struct Motion
{
  std::function<mrpt::math::TVector3D(double)> p;
  std::function<mrpt::math::TVector3D(double)> a;
  std::function<mrpt::poses::CPose3D(double)> R;
};

// Feeds the check with the readings and poses of `m` over [0, duration],
// with poses expressed in a map frame given by `mapFromWorld` (a rotation),
// and a constant accelerometer bias in the vehicle frame.
mola::InitialLevelCheck simulate(
  const Motion & m, const mrpt::poses::CPose3D & mapFromWorld, double duration,
  const mrpt::math::TVector3D & bias = {0, 0, 0})
{
  mola::InitialLevelCheck chk;
  const auto nImu = static_cast<int>(duration * IMU_RATE);
  const auto nScans = static_cast<int>(duration * SCAN_RATE);
  int nextScan = 0;
  for (int i = 0; i <= nImu; i++) {
    const double t = i / IMU_RATE;
    // Specific force: f = R^T (a - g), with g = (0, 0, -G) in the world.
    const auto a = m.a(t);
    const auto fVehicle =
      m.R(t).inverseComposePoint(mrpt::math::TPoint3D(a.x, a.y, a.z + G)) + bias;
    chk.add_specific_force(t, fVehicle);
    while (nextScan <= nScans && nextScan / SCAN_RATE <= t) {
      const double ts = nextScan / SCAN_RATE;
      const auto p = m.p(ts);
      const auto poseWorld = mrpt::poses::CPose3D::FromRotationAndTranslation(
        m.R(ts).getRotationMatrix(), mrpt::math::TVector3D(p.x, p.y, p.z));
      chk.add_pose(ts, mapFromWorld + poseWorld);
      nextScan++;
    }
  }
  return chk;
}

double tiltOf(const mrpt::poses::CPose3D & rot)
{
  const auto up = rot.rotateVector(mrpt::math::TVector3D(0, 0, 1));
  return std::atan2(std::hypot(up.x, up.y), up.z);
}

// Accelerating and turning, on a slope that changes:
Motion acceleratingTurn()
{
  Motion m;
  m.p = [](double t) {
    return mrpt::math::TVector3D(2.0 * t + 0.9 * t * t, 0.4 * t * t, 0.2 * std::sin(1.3 * t));
  };
  m.a = [](double t) {
    return mrpt::math::TVector3D(1.8, 0.8, -0.2 * 1.3 * 1.3 * std::sin(1.3 * t));
  };
  m.R = [](double t) {
    return mrpt::poses::CPose3D::FromYawPitchRoll(
      0.15 * t * t, 0.04 * std::sin(1.3 * t), 0.06 * std::sin(0.7 * t));
  };
  return m;
}
}  // namespace

TEST(InitialLevelCheck, RecoversTheMapFrameTiltWhileAccelerating)
{
  const auto mapFromWorld =
    mrpt::poses::CPose3D::FromYawPitchRoll(0.3, mrpt::DEG2RAD(9.0), mrpt::DEG2RAD(-6.0));

  const auto chk = simulate(acceleratingTurn(), mapFromWorld, 3.0);
  EXPECT_NEAR(chk.span(), 3.0, 1e-9);

  const auto r = chk.estimate();
  ASSERT_TRUE(r.has_value());
  EXPECT_NEAR(mrpt::RAD2DEG(r->tilt), mrpt::RAD2DEG(tiltOf(mapFromWorld)), 0.02);
  EXPECT_NEAR(r->gravity_in_map.norm(), G, 0.01);
  EXPECT_LT(r->residual_rms, 1e-3);

  // The correction built from it levels the map frame:
  const auto correction =
    mrpt::poses::CPose3D::FromRotationAndTranslation(
      mola::imu::MapGravityEstimator::correction_from_gravity(r->gravity_in_map),
      mrpt::math::TVector3D(0, 0, 0)) +
    mapFromWorld;
  EXPECT_LT(mrpt::RAD2DEG(tiltOf(correction)), 0.02);
}

TEST(InitialLevelCheck, SteadyAccelerationThatAnAverageTakesForTilt)
{
  // Straight and level, accelerating steadily: an accelerometer average reads
  // a pitch of atan(a / g) with no dispersion at all, and a map frame leveled
  // from it is tilted by that much.
  constexpr double acc = 1.7;  // [m/s^2]
  Motion m;
  m.p = [](double t) { return mrpt::math::TVector3D(1.0 * t + 0.5 * acc * t * t, 0, 0); };
  m.a = [](double) { return mrpt::math::TVector3D(acc, 0, 0); };
  m.R = [](double) { return mrpt::poses::CPose3D(); };

  // Leveled from the average specific force (acc, 0, G):
  const auto mapFromWorld = mrpt::poses::CPose3D::FromRotationAndTranslation(
    mola::imu::MapGravityEstimator::correction_from_gravity(mrpt::math::TVector3D(-acc, 0, -G)),
    mrpt::math::TVector3D(0, 0, 0));
  EXPECT_NEAR(tiltOf(mapFromWorld), std::atan2(acc, G), 1e-9);

  const auto r = simulate(m, mapFromWorld, 3.0).estimate();
  ASSERT_TRUE(r.has_value());
  EXPECT_NEAR(r->tilt, std::atan2(acc, G), mrpt::DEG2RAD(0.02));
}

TEST(InitialLevelCheck, StillPlatformWithBiasShowsNoTilt)
{
  // A map frame leveled from the average of a biased accelerometer at rest:
  // the bias tilts the average and this fit alike, so no tilt is reported.
  const mrpt::math::TVector3D bias(0.08, -0.05, 0.02);
  Motion m;
  m.p = [](double) { return mrpt::math::TVector3D(0, 0, 0); };
  m.a = [](double) { return mrpt::math::TVector3D(0, 0, 0); };
  m.R = [](double) { return mrpt::poses::CPose3D(); };

  const auto fAtRest = mrpt::math::TVector3D(0, 0, G) + bias;
  const auto mapFromWorld = mrpt::poses::CPose3D::FromRotationAndTranslation(
    mola::imu::MapGravityEstimator::correction_from_gravity(-fAtRest),
    mrpt::math::TVector3D(0, 0, 0));
  ASSERT_GT(mrpt::RAD2DEG(tiltOf(mapFromWorld)), 0.3);

  const auto r = simulate(m, mapFromWorld, 3.0, bias).estimate();
  ASSERT_TRUE(r.has_value());
  EXPECT_LT(mrpt::RAD2DEG(r->tilt), 1e-3);
}

TEST(InitialLevelCheck, NoEstimateWithoutEnoughData)
{
  mola::InitialLevelCheck empty;
  EXPECT_FALSE(empty.estimate().has_value());

  // Too short a span to tell velocity from gravity:
  const auto shortRun = simulate(acceleratingTurn(), mrpt::poses::CPose3D(), 0.3);
  EXPECT_FALSE(shortRun.estimate().has_value());

  // Poses but no readings covering them:
  mola::InitialLevelCheck noImu;
  for (int i = 0; i < 30; i++) {
    noImu.add_pose(i * 0.1, mrpt::poses::CPose3D());
  }
  EXPECT_FALSE(noImu.estimate().has_value());
}

TEST(InitialLevelCheck, NoEstimateAcrossAGapInTheReadings)
{
  // The same run as above, with 0.3 s of readings missing in the middle: the
  // acceleration during the gap was never observed, so no estimate.
  const auto m = acceleratingTurn();
  mola::InitialLevelCheck chk;
  for (int i = 0; i <= static_cast<int>(3.0 * IMU_RATE); i++) {
    const double t = i / IMU_RATE;
    if (t > 1.2 && t < 1.5) {
      continue;
    }
    const auto a = m.a(t);
    chk.add_specific_force(t, m.R(t).inverseComposePoint(mrpt::math::TPoint3D(a.x, a.y, a.z + G)));
  }
  for (int k = 0; k <= 30; k++) {
    const double t = k / SCAN_RATE;
    const auto p = m.p(t);
    chk.add_pose(
      t, mrpt::poses::CPose3D::FromRotationAndTranslation(
           m.R(t).getRotationMatrix(), mrpt::math::TVector3D(p.x, p.y, p.z)));
  }
  EXPECT_FALSE(chk.estimate().has_value());
}

// The odometry starts again after a second, where it was some scans before: the
// step in its poses is not a motion.
TEST(InitialLevelCheck, WindowRestartsOnDemand)
{
  const auto mapFromWorld = mrpt::poses::CPose3D::FromYawPitchRoll(0, mrpt::DEG2RAD(15.0), 0);
  const auto m = acceleratingTurn();

  for (const bool clear : {false, true}) {
    mola::InitialLevelCheck chk;
    mrpt::math::TPoint3D step(0, 0, 0);
    int nextScan = 0;
    for (int i = 0; i <= static_cast<int>(4.0 * IMU_RATE); i++) {
      const double t = i / IMU_RATE;
      const auto a = m.a(t);
      chk.add_specific_force(
        t, m.R(t).inverseComposePoint(mrpt::math::TPoint3D(a.x, a.y, a.z + G)));
      if (nextScan / SCAN_RATE > t) {
        continue;
      }
      const double ts = nextScan / SCAN_RATE;
      nextScan++;
      const auto p = m.p(ts);
      if (nextScan == 11) {
        const auto before = m.p(ts - 0.3);
        step = {p.x - before.x, p.y - before.y, p.z - before.z};
        if (clear) {
          chk.clear_poses();
        }
      }
      chk.add_pose(
        ts, mapFromWorld + mrpt::poses::CPose3D::FromRotationAndTranslation(
                             m.R(ts).getRotationMatrix(),
                             mrpt::math::TVector3D(p.x - step.x, p.y - step.y, p.z - step.z)));
    }
    EXPECT_NEAR(chk.span(), clear ? 3.0 : 4.0, 1e-9);
    const auto r = chk.estimate();
    ASSERT_TRUE(r.has_value());
    if (clear) {
      EXPECT_NEAR(mrpt::RAD2DEG(r->tilt), 15.0, 0.02);
      EXPECT_LT(r->residual_rms, 1e-3);
    } else {
      EXPECT_GT(r->residual_rms, 0.1);
    }
  }
}

TEST(InitialLevelCheck, WindowRestartsWhenPosesStop)
{
  // One pose, then readings with no poses for longer than a second: the
  // readings do not pile up, and the window starts again at the next pose.
  mola::InitialLevelCheck chk;
  chk.add_pose(0.0, mrpt::poses::CPose3D());
  for (int i = 0; i <= static_cast<int>(10.0 * IMU_RATE); i++) {
    chk.add_specific_force(i / IMU_RATE, mrpt::math::TVector3D(0, 0, G));
  }
  EXPECT_DOUBLE_EQ(chk.span(), 0.0);
  for (int k = 0; k <= 10; k++) {
    chk.add_pose(10.0 + k / SCAN_RATE, mrpt::poses::CPose3D());
  }
  EXPECT_NEAR(chk.span(), 1.0, 1e-9);
}
