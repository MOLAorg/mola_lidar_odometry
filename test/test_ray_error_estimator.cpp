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
 * @file   test_ray_error_estimator.cpp
 * @brief  Unit tests for the estimation of the ray errors of a LiDAR from the
 *         ground seen by several scans
 */

#include <gtest/gtest.h>
#include <mola_lidar_odometry/RayErrorEstimator.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/maps/CSimplePointsMap.h>

#include <cmath>
#include <functional>
#include <random>
#include <string>

namespace
{
using Form = mola::RayErrorEstimator::Form;
using mola::RayCorrection;
using mola::RayErrorEstimator;
using mrpt::DEG2RAD;
using mrpt::RAD2DEG;
using mrpt::poses::CPose3D;

/** A sensor carried over rolling ground, with ray errors, by an odometry that
 *  drifts in height and tilt. */
class World
{
public:
  RayCorrection error;  //!< What a perfect estimator would answer
  double noise = 0.01;  //!< Of the ranges [m]
  double steepest_deg = 50;
  double drift_deg = 0;  //!< Tilt of the registered poses, per 10 m
  double sensor_height = 1.7;
  double hills = 0.15;  //!< Height of the waves of the ground [m]
  double slope = 0;     //!< Mean slope of the ground
  std::mt19937 rng{42};

  [[nodiscard]] double ground(const double x, const double y) const
  {
    return slope * x + hills * (std::sin(0.5 * x + 0.3 * y) + std::sin(0.9 * y - 0.35 * x));
  }

  /// Walks along X, feeding the estimator, and stops at its first answer
  /// after `length` meters.
  void walk(RayErrorEstimator & est, const double length, const RayCorrection & applied = {})
  {
    constexpr double STEP = 0.55;
    constexpr double PERIOD = 0.5;
    const auto sensorPose = CPose3D::FromXYZYawPitchRoll(0.1, 0, 0.3, DEG2RAD(180.0), 0, 0);
    const double start = x_;
    for (; x_ < start + length; x_ += STEP, t_ += PERIOD) {
      const auto truth = CPose3D::FromXYZYawPitchRoll(
        x_, 0.5 * std::sin(0.2 * x_), ground(x_, 0) + sensor_height - 0.3, 0.1 * std::sin(0.2 * x_),
        DEG2RAD(3.0) * std::sin(0.7 * x_), DEG2RAD(3.0) * std::cos(0.5 * x_));
      auto points = scan(truth, sensorPose);
      mola::applyRayCorrection(points, sensorPose, applied);
      const auto registered =
        CPose3D::FromXYZYawPitchRoll(0, 0, 0.02 * x_, 0, DEG2RAD(0.1 * drift_deg * x_), 0) + truth;
      est.addScan(t_, points, registered, sensorPose, applied);
    }
  }

private:
  [[nodiscard]] mrpt::maps::CSimplePointsMap scan(
    const CPose3D & vehicle, const CPose3D & sensorPose)
  {
    const auto sensor = vehicle + sensorPose;
    std::normal_distribution<double> gauss(0, noise);
    mrpt::maps::CSimplePointsMap m;
    constexpr int RINGS = 40;
    constexpr int COLUMNS = 720;
    for (int r = 0; r < RINGS; r++) {
      const double elevation = -DEG2RAD(3.0 + (steepest_deg - 3.0) * r / (RINGS - 1));
      for (int c = 0; c < COLUMNS; c++) {
        const double azimuth = DEG2RAD(0.5 * c);
        const auto ray = [&](const double range, const double e) {
          return mrpt::math::TPoint3D(
            range * std::cos(e) * std::cos(azimuth), range * std::cos(e) * std::sin(azimuth),
            range * std::sin(e));
        };
        // Where the ray meets the ground:
        double range = -sensor_height / std::sin(elevation);
        bool hit = false;
        for (int it = 0; it < 30 && range < 60; it++) {
          const auto p = sensor.composePoint(ray(range, elevation));
          const double above = p.z - ground(p.x, p.y);
          hit = std::abs(above) < 1e-4;
          if (hit) {
            break;
          }
          range += 0.8 * above / std::sin(-elevation);
          if (range < 0.5) {
            break;
          }
        }
        if (!hit || range > 60) {
          continue;
        }
        const double measured = range + error.rangeOffsetAt(range) + gauss(rng);
        m.insertPoint(sensorPose.composePoint(ray(measured, elevation - error.elevation)));
      }
    }
    return m;
  }

  double x_ = 0;
  double t_ = 100;
};

const char * DISH = "2.5:0.06,3.25:0.05,4.25:0.04,5.5:0.025,7:0";
}  // namespace

TEST(RayErrorEstimator, NearRangeError)
{
  World w;
  w.error.setRangeOffsets(DISH);
  w.drift_deg = 0.2;
  RayErrorEstimator est;
  w.walk(est, 9);
  EXPECT_FALSE(est.estimate().has_value());
  w.walk(est, 20);
  ASSERT_TRUE(est.estimate().has_value());
  const auto & e = *est.estimate();
  EXPECT_EQ(e.form, Form::Range) << e.asString();
  EXPECT_LE(e.path, 25);
  ASSERT_EQ(e.correction.range_offsets.size(), RayErrorEstimator::KNOTS.size());
  for (const double r : {2.5, 3.25, 4.25, 5.5, 7.0, 30.0}) {
    EXPECT_NEAR(e.correction.rangeOffsetAt(r), w.error.rangeOffsetAt(r), 0.012) << e.asString();
  }
  EXPECT_EQ(e.correction.elevation, 0);
  EXPECT_NEAR(e.sensor_height, 1.7, 0.1);
}

TEST(RayErrorEstimator, ElevationOffset)
{
  for (const double offset : {0.2, -0.15}) {
    World w;
    w.error.elevation = DEG2RAD(-offset);
    RayErrorEstimator est;
    w.walk(est, 60);
    ASSERT_TRUE(est.estimate().has_value());
    const auto & e = *est.estimate();
    EXPECT_EQ(e.form, Form::Elevation) << e.asString();
    EXPECT_NEAR(RAD2DEG(e.correction.elevation), -offset, 0.06) << e.asString();
    EXPECT_TRUE(e.correction.range_offsets.empty());
  }
}

TEST(RayErrorEstimator, NoErrorNoCorrection)
{
  for (const double drift : {0.0, 0.3}) {
    for (const double slope : {0.0, 0.15}) {
      World w;
      w.drift_deg = drift;
      w.slope = slope;
      RayErrorEstimator est;
      w.walk(est, 60);
      ASSERT_TRUE(est.estimate().has_value());
      const auto & e = *est.estimate();
      EXPECT_EQ(e.form, Form::None) << e.asString();
      EXPECT_TRUE(e.correction.empty());
    }
  }
}

TEST(RayErrorEstimator, TheAnswerDoesNotDependOnTheCorrectionInUse)
{
  RayCorrection applied;
  applied.setRangeOffsets("2.5:0.03,4:0.02,7:0");
  std::vector<std::vector<double>> answers;
  for (const auto & c : {RayCorrection(), applied}) {
    World w;
    w.error.setRangeOffsets(DISH);
    RayErrorEstimator est;
    w.walk(est, 25, c);
    ASSERT_TRUE(est.estimate().has_value());
    EXPECT_EQ(est.estimate()->form, Form::Range);
    answers.push_back(est.estimate()->range_errors);
  }
  for (size_t i = 0; i < answers[0].size(); i++) {
    EXPECT_NEAR(answers[0][i], answers[1][i], 0.006);
  }
}

TEST(RayErrorEstimator, NothingIsReadWithoutGround)
{
  World w;
  w.sensor_height = 0.4;  // too close to it
  w.hills = 0;
  RayErrorEstimator est;
  w.walk(est, 30);
  EXPECT_FALSE(est.estimate().has_value());
}

TEST(RayErrorEstimator, NearRangesNotSeenAreNotCorrected)
{
  // The ground is not seen closer than 5.7 m of range:
  World w;
  w.steepest_deg = 17;
  w.error.setRangeOffsets(DISH);
  RayErrorEstimator est;
  w.walk(est, 40);
  ASSERT_TRUE(est.estimate().has_value());
  EXPECT_NE(est.estimate()->form, Form::Range) << est.estimate()->asString();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
