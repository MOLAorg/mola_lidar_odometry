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
 * @file   test_ray_correction_sizer.cpp
 * @brief  Unit tests for the size of a ray correction, from the bend of the path
 *         against gravity
 */

#include <gtest/gtest.h>
#include <mola_lidar_odometry/BendMeter.h>
#include <mola_lidar_odometry/RayCorrectionSizer.h>
#include <mrpt/core/bits_math.h>

#include <cmath>
#include <functional>
#include <random>

namespace
{
using mola::BendMeter;
using mola::RayCorrection;
using mola::RayCorrectionSizer;
using mrpt::DEG2RAD;
using mrpt::RAD2DEG;

/** A vehicle on hills and turns, with an accelerometer, and an odometry whose path
 *  bends at a given rate. */
class BendingDrive
{
public:
  double speed = 5.0;                              //!< [m/s]
  double turns = 0.5;                              //!< Of the heading, to both sides [rad]
  Eigen::Vector2d body = Eigen::Vector2d::Zero();  //!< Error of the mounting [deg]
  double noise = 0.005;                            //!< Of the registered positions [m]

  /** \param bend For the correction in use [deg per 100 m]
   *  \param onUpdate After each window of the meter */
  void drive(
    BendMeter & meter, const double seconds, const std::function<double()> & bend,
    const std::function<BendMeter::Correction()> & inUse, const std::function<void()> & onUpdate)
  {
    constexpr double DT = 0.01;
    constexpr double GRAVITY = 9.81;
    const Eigen::Vector3d imuAt(0.3, 0.1, 0.5);
    std::normal_distribution<double> gauss(0, noise);
    for (const double end = t_ + seconds; t_ < end; t_ += DT) {
      // Stands, and then starts to move:
      const double v = speed * std::clamp((t_ - 3.0) / 5.0, 0.0, 1.0);
      const double yaw = turns * std::sin(0.2 * t_);
      const auto attitude = [&](const double t) {
        return Eigen::Quaterniond(
          Eigen::AngleAxisd(turns * std::sin(0.2 * t), Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(0.05 * std::sin(0.7 * t), Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(0.03 * std::sin(1.1 * t), Eigen::Vector3d::UnitX()));
      };
      const Eigen::Vector3d velocity(v * std::cos(yaw), v * std::sin(yaw), 0);
      const auto imuOffset = [&](const double t) { return attitude(t) * imuAt; };
      const Eigen::Vector3d acceleration =
        (velocity - last_velocity_) / DT +
        (imuOffset(t_ + DT) - 2.0 * imuOffset(t_) + imuOffset(t_ - DT)) / (DT * DT);

      const Eigen::Quaterniond tilt = Eigen::Quaterniond::FromTwoVectors(
        Eigen::Vector3d::UnitZ(),
        Eigen::Vector3d(-DEG2RAD(tilt_.x()), -DEG2RAD(tilt_.y()), 1.0).normalized());
      tilt_ += bend() / 100.0 * velocity.head<2>() * DT;
      registered_velocity_ += tilt * (velocity - last_velocity_);
      p_ += registered_velocity_ * DT;
      last_velocity_ = velocity;

      const Eigen::Quaterniond mounting(
        Eigen::AngleAxisd(DEG2RAD(body.x()), Eigen::Vector3d::UnitX()) *
        Eigen::AngleAxisd(DEG2RAD(body.y()), Eigen::Vector3d::UnitY()));
      const Eigen::Vector3d up = acceleration + GRAVITY * Eigen::Vector3d::UnitZ();
      meter.addSpecificForce(t_, mounting * (attitude(t_).conjugate() * up), imuAt);

      if (steps_++ % 10 == 0) {
        mrpt::math::CMatrixDouble33 R;
        R.asEigen() = (tilt * attitude(t_)).toRotationMatrix();
        const mrpt::poses::CPose3D pose(
          R,
          mrpt::math::TPoint3D(p_.x() + gauss(rng_), p_.y() + gauss(rng_), p_.z() + gauss(rng_)));
        if (meter.addPose(t_, pose, inUse())) {
          onUpdate();
        }
      }
    }
  }

private:
  std::mt19937 rng_{7};
  double t_ = 0;
  std::size_t steps_ = 0;
  Eigen::Vector2d tilt_ = Eigen::Vector2d::Zero();  // [deg]
  Eigen::Vector3d p_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_velocity_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d registered_velocity_ = Eigen::Vector3d::Zero();
};

BendMeter::Reading readBend(BendingDrive drive, const double bend, const double seconds)
{
  BendMeter meter;
  drive.drive(
    meter, seconds, [&]() { return bend; }, []() { return BendMeter::Correction(); }, []() {});
  return meter.bend();
}

RayCorrection table()
{
  RayCorrection c;
  c.setRangeOffsets("2.5:0.06,3.25:0.05,4.25:0.04,5.5:0.03,7:0");
  return c;
}

/// The loop: with() is the bend of the path with a correction.
RayCorrection loop(
  const std::function<double(const RayCorrection &)> & with, const RayCorrection & learned,
  const double seconds)
{
  BendMeter meter;
  RayCorrectionSizer sizer;
  RayCorrection used = learned;
  BendingDrive drive;
  drive.drive(
    meter, seconds, [&]() { return with(used); },
    [&]() { return RayCorrectionSizer::asBendCorrection(used); },
    [&]() {
      sizer.update(meter, learned, true);
      used = sizer.apply(learned);
    });
  return used;
}
}  // namespace

TEST(BendMeter, MeasuresTheBendWithTurnsAndHills)
{
  for (const double bend : {1.0, -0.4, 0.0}) {
    const auto r = readBend({}, bend, 60);
    EXPECT_NEAR(r.value, bend, 0.1);
    EXPECT_LT(r.sigma, 0.2);
  }
}

TEST(BendMeter, WhatIsFixedToTheBodyIsNotABend)
{
  BendingDrive d;
  d.body = {1.0, -1.0};
  for (const double turns : {0.0, 0.5, 1.5}) {
    d.turns = turns;
    const auto r = readBend(d, 0.5, 60);
    EXPECT_NEAR(r.value, 0.5, 0.15) << turns;
  }
}

TEST(BendMeter, NothingIsKnownWithoutMotion)
{
  BendingDrive d;
  d.speed = 0;
  const auto r = readBend(d, 1.0, 60);
  EXPECT_GT(r.sigma, 1.0);
}

TEST(BendMeter, NothingIsReadWithoutInertialData)
{
  BendMeter meter;
  for (int i = 0; i < 1000; i++) {
    EXPECT_FALSE(meter.addPose(0.1 * i, mrpt::poses::CPose3D(0.5 * i, 0, 0, 0, 0, 0), {}));
  }
  EXPECT_EQ(meter.bend().value, 0);
}

/// Straight and level, with exact times.
class LevelDrive
{
public:
  double speed = 4.0;         //!< [m/s]
  double force_rate = 128.0;  //!< [Hz]
  bool forces = true;

  /// \return The windows completed
  int drive(BendMeter & meter, const double seconds)
  {
    constexpr double POSE_PERIOD = 0.125;
    int windows = 0;
    for (const double end = t_ + seconds; t_ < end; t_ += POSE_PERIOD) {
      for (double t = t_ - POSE_PERIOD; forces && t < t_; t += 1.0 / force_rate) {
        meter.addSpecificForce(t + 1.0 / force_rate, {0, 0, 9.81}, {0, 0, 0});
      }
      windows += meter.addPose(t_, mrpt::poses::CPose3D(speed * t_, 0, 0, 0, 0, 0), {}) ? 1 : 0;
    }
    return windows;
  }

private:
  double t_ = 0;
};

TEST(BendMeter, ThePathIsCountedOnce)
{
  BendMeter meter;
  LevelDrive d;
  // Centers each 2 s, from 2 s on:
  EXPECT_EQ(d.drive(meter, 60.0 + 0.125), 29);
  EXPECT_NEAR(meter.path(), d.speed * (58.0 - 2.0), 1e-3);
}

TEST(BendMeter, AWindowWithoutItsFirstForcesIsNotUsed)
{
  BendMeter meter;
  LevelDrive d;
  EXPECT_EQ(d.drive(meter, 0.25), 0);
  d.forces = false;
  EXPECT_EQ(d.drive(meter, 5.5), 0);
  // The window from 2 to 6 s lacks nearly all of them, and so does the next one:
  d.forces = true;
  EXPECT_EQ(d.drive(meter, 3.0), 0);
  EXPECT_GT(d.drive(meter, 6.0), 0);
}

TEST(BendMeter, NothingIsKeptForeverIfTheForcesAreTooSparse)
{
  BendMeter meter;
  LevelDrive d;
  EXPECT_GT(d.drive(meter, 20.0), 0);
  d.force_rate = 8.0;
  EXPECT_EQ(d.drive(meter, 1000.0), 0);
  EXPECT_LT(meter.storedPoses(), 1000U);
  // The path walked meanwhile still counts:
  EXPECT_GT(meter.path(), 3000.0);
}

TEST(RayCorrectionSizer, NothingToChangeIfTheTableIsRight)
{
  const auto c =
    loop([](const RayCorrection & x) { return 1.2 - 20.0 * x.rangeOffsetAt(2.5); }, table(), 90);
  EXPECT_NEAR(c.rangeOffsetAt(2.5), 0.06, 0.010);
}

TEST(RayCorrectionSizer, FindsTheSizeOfATableThatIsTooStrongOrTooWeak)
{
  for (const double right : {0.6, 1.3}) {
    // Also if the bend that the table removes is not the nominal one:
    for (const double gain : {0.7, 1.3}) {
      const auto c = loop(
        [&](const RayCorrection & x) { return gain * (right - x.rangeOffsetAt(2.5) / 0.06); },
        table(), 120);
      EXPECT_NEAR(c.rangeOffsetAt(2.5) / 0.06, right, 0.15) << right << " " << gain;
      EXPECT_EQ(c.elevation, 0);
    }
  }
}

TEST(RayCorrectionSizer, FindsAnElevationIfThereIsNoTable)
{
  for (const double right : {0.1, -0.2}) {
    for (const double gain : {4.0, 7.0}) {
      const auto c = loop(
        [&](const RayCorrection & x) { return gain * (RAD2DEG(x.elevation) - right); }, {}, 120);
      EXPECT_NEAR(RAD2DEG(c.elevation), right, 0.03) << gain;
      EXPECT_EQ(c.rangeOffsetAt(2.5), 0);
    }
  }
}

TEST(RayCorrectionSizer, TheAxisOfTheSensorCounts)
{
  // Its elevations are the opposite ones if it hangs upside down, and do not bend the
  // path in this way if it is held on its side:
  for (const double axis : {-1.0, 0.3}) {
    BendMeter meter;
    RayCorrectionSizer sizer;
    RayCorrection used;
    BendingDrive drive;
    drive.drive(
      meter, 120, [&]() { return 5.0 * (axis * RAD2DEG(used.elevation) - 0.1); },
      [&]() { return RayCorrectionSizer::asBendCorrection(used, axis); },
      [&]() {
        sizer.update(meter, {}, false, axis);
        used = sizer.apply({});
      });
    EXPECT_NEAR(RAD2DEG(used.elevation), axis < 0 ? -0.1 : 0.0, 0.03) << axis;
  }
}

TEST(RayCorrectionSizer, NoBendNoElevation)
{
  const auto c = loop([](const RayCorrection & x) { return 5.0 * RAD2DEG(x.elevation); }, {}, 120);
  EXPECT_LT(std::abs(RAD2DEG(c.elevation)), 0.03);
}

TEST(RayCorrectionSizer, AWrongElevationIsDenied)
{
  RayCorrection wrong;
  wrong.elevation = DEG2RAD(0.15);
  const auto c =
    loop([](const RayCorrection & x) { return 7.0 * RAD2DEG(x.elevation); }, wrong, 120);
  EXPECT_LT(std::abs(RAD2DEG(c.elevation)), 0.04);
}

TEST(RayCorrectionSizer, ATableDoesNotReplaceAnElevation)
{
  // Whichever comes first, but a table that comes first may also go:
  for (const bool tableFirst : {false, true}) {
    BendMeter meter;
    RayCorrectionSizer sizer;
    RayCorrection learned;
    RayCorrection used;
    BendingDrive drive;
    const auto during = [&](const double seconds) {
      drive.drive(
        meter, seconds, [&]() { return 5.0 * (RAD2DEG(used.elevation) - 0.12); },
        [&]() { return RayCorrectionSizer::asBendCorrection(used); },
        [&]() {
          sizer.update(meter, learned, true);
          used = sizer.apply(learned);
        });
    };
    if (tableFirst) {
      learned = table();
      during(12);
      EXPECT_FALSE(used.range_offsets.empty());
      EXPECT_EQ(used.elevation, 0);
      learned = {};
    }
    during(60);
    EXPECT_NEAR(RAD2DEG(used.elevation), 0.12, 0.04);
    learned = table();
    during(60);
    EXPECT_NEAR(RAD2DEG(used.elevation), 0.12, 0.04);
    EXPECT_TRUE(used.range_offsets.empty());
    EXPECT_NE(sizer.asString(learned).find("applied_size=0.00"), std::string::npos);
  }
}

TEST(RayCorrectionSizer, AFalseStartIsDroppedAndNotTurnedAround)
{
  // The path bends one way in the first 100 m, and then the other way:
  BendMeter meter;
  RayCorrectionSizer sizer;
  RayCorrection used;
  BendingDrive drive;
  double none = -1.5;
  double largest = 0;
  for (const double seconds : {25.0, 250.0}) {
    drive.drive(
      meter, seconds, [&]() { return none + 5.0 * RAD2DEG(used.elevation); },
      [&]() { return RayCorrectionSizer::asBendCorrection(used); },
      [&]() {
        sizer.update(meter, {}, false);
        used = sizer.apply({});
        largest = std::max(largest, RAD2DEG(used.elevation));
        EXPECT_GE(used.elevation, 0);
      });
    none = 0.6;
  }
  EXPECT_GT(largest, 0.05);
  EXPECT_NEAR(RAD2DEG(used.elevation), 0, 0.01);
}

TEST(RayCorrectionSizer, NorIfTheOppositeOneIsClearEarly)
{
  BendMeter meter;
  RayCorrectionSizer sizer;
  RayCorrection used;
  BendingDrive drive;
  drive.speed = 2.0;
  double none = -4.0;
  double largest = 0;
  for (const double seconds : {25.0, 200.0}) {
    drive.drive(
      meter, seconds, [&]() { return none + 5.0 * RAD2DEG(used.elevation); },
      [&]() { return RayCorrectionSizer::asBendCorrection(used); },
      [&]() {
        sizer.update(meter, {}, false);
        used = sizer.apply({});
        largest = std::max(largest, RAD2DEG(used.elevation));
        EXPECT_GE(used.elevation, 0);
      });
    none = 6.0;
  }
  EXPECT_GT(largest, 0.02);
  EXPECT_GT(meter.bend().value, 2.5 * meter.bend().sigma);
  EXPECT_NEAR(RAD2DEG(used.elevation), 0, 0.01);
}

TEST(RayCorrectionSizer, NoElevationLateInThePath)
{
  // A straight path that starts to bend after some 350 m:
  BendMeter meter;
  RayCorrectionSizer sizer;
  BendingDrive drive;
  const auto none = []() { return BendMeter::Correction(); };
  for (const double bend : {0.0, -0.8}) {
    drive.drive(
      meter, 80, [&]() { return bend; }, none, [&]() { sizer.update(meter, {}, false); });
  }
  EXPECT_LT(meter.bend().value, -0.2);
  EXPECT_EQ(sizer.apply({}).elevation, 0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
