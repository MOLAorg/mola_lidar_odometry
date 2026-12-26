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
#include <vector>

namespace
{
using mola::BendMeter;
using mola::RayCorrection;
using mola::RayCorrectionSizer;
using mrpt::DEG2RAD;
using mrpt::RAD2DEG;
using mrpt::poses::CPose3D;

/** An odometry whose path bends at a given rate on new ground. */
class BendingPath
{
public:
  double bend = 0;    //!< [deg per 100 m]
  double wander = 0;  //!< Of the attitude of the estimator [deg / sqrt(m)]
  std::mt19937 rng{7};

  std::vector<BendMeter::Stretch> walk(BendMeter & meter, const Eigen::Vector2d & to)
  {
    constexpr double STEP = 0.2;
    std::vector<BendMeter::Stretch> out;
    const Eigen::Vector2d from = p_;
    const int n = static_cast<int>((to - from).norm() / STEP);
    std::normal_distribution<double> gauss(0, wander * std::sqrt(STEP));
    for (int i = 1; i <= n; i++) {
      const Eigen::Vector2d next = from + (to - from) * (static_cast<double>(i) / n);
      tilt_ += bend / 100.0 * (next - p_);
      wander_ += Eigen::Vector2d(gauss(rng), gauss(rng));
      p_ = next;
      // On hills, with any heading:
      const auto truth =
        CPose3D::FromYawPitchRoll(0.05 * p_.x(), 0.1 * std::sin(0.1 * p_.x()), 0.05);
      if (const auto s = meter.add(turned(tilt_, truth), turned(wander_, truth)); s) {
        out.push_back(*s);
      }
    }
    return out;
  }

private:
  [[nodiscard]] CPose3D turned(const Eigen::Vector2d & tiltDeg, const CPose3D & truth) const
  {
    const Eigen::Vector3d up =
      Eigen::Vector3d(-DEG2RAD(tiltDeg.x()), -DEG2RAD(tiltDeg.y()), 1.0).normalized();
    mrpt::math::CMatrixDouble33 R;
    R.asEigen() = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), up) *
                  truth.getRotationMatrix().asEigen();
    return CPose3D(R, mrpt::math::TPoint3D(p_.x(), p_.y(), 0));
  }

  Eigen::Vector2d p_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d tilt_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d wander_ = Eigen::Vector2d::Zero();
};

RayCorrection table()
{
  RayCorrection c;
  c.setRangeOffsets("2.5:0.06,3.25:0.05,4.25:0.04,5.5:0.03,7:0");
  return c;
}

/// The loop: the path bends by `none` without correction, and `removed` is what the
/// whole table, or a degree of elevation, takes from it.
RayCorrection loop(
  const double none, const std::function<double(const RayCorrection &)> & removed,
  const RayCorrection & learned, const double length)
{
  BendingPath path;
  path.wander = 0.01;
  BendMeter meter;
  RayCorrectionSizer sizer;
  for (double x = 5; x < length; x += 5) {
    path.bend = none - removed(sizer.apply(learned));
    for (const auto & s : path.walk(meter, {x, 0})) {
      sizer.add(s, learned);
    }
  }
  return sizer.apply(learned);
}
}  // namespace

TEST(BendMeter, MeasuresTheBendOnAnyPath)
{
  for (const double bend : {1.0, -0.5}) {
    BendingPath path;
    path.bend = bend;
    BendMeter meter;
    std::vector<BendMeter::Stretch> all;
    for (const auto & to : std::vector<Eigen::Vector2d>{{60, 0}, {60, 50}, {-20, 50}, {-20, 100}}) {
      const auto s = path.walk(meter, to);
      all.insert(all.end(), s.begin(), s.end());
    }
    EXPECT_GE(all.size(), 10U);
    for (const auto & s : all) {
      EXPECT_NEAR(s.bend, bend, 0.05);
    }
  }
}

TEST(BendMeter, OldGroundIsNotUsed)
{
  BendingPath path;
  BendMeter meter;
  path.walk(meter, {100, 0});
  EXPECT_TRUE(path.walk(meter, {45, 0}).size() <= 2);
  EXPECT_GT(meter.stats().old_ground_poses, 10U);
}

TEST(RayCorrectionSizer, NothingToChangeIfTheTableIsRight)
{
  const auto c = loop(
    1.2, [](const RayCorrection & x) { return 20.0 * x.rangeOffsetAt(2.5); }, table(), 400);
  EXPECT_NEAR(c.rangeOffsetAt(2.5), 0.06, 0.010);
}

TEST(RayCorrectionSizer, FindsTheSizeOfATableThatIsTooStrongOrTooWeak)
{
  for (const double right : {0.6, 1.3}) {
    // Also if the bend that the table removes is not the nominal one:
    for (const double gain : {0.7, 1.3}) {
      const auto c = loop(
        gain * right, [&](const RayCorrection & x) { return gain * x.rangeOffsetAt(2.5) / 0.06; },
        table(), 500);
      EXPECT_NEAR(c.rangeOffsetAt(2.5) / 0.06, right, 0.2) << right << " " << gain;
      EXPECT_EQ(c.elevation, 0);
    }
  }
}

TEST(RayCorrectionSizer, FindsAnElevationIfThereIsNoTable)
{
  for (const double right : {0.1, -0.2}) {
    const auto c = loop(
      -7.0 * right, [](const RayCorrection & x) { return -7.0 * RAD2DEG(x.elevation); }, {}, 600);
    EXPECT_NEAR(RAD2DEG(c.elevation), right, 0.05);
    EXPECT_EQ(c.rangeOffsetAt(2.5), 0);
  }
}

TEST(RayCorrectionSizer, NoBendNoElevation)
{
  const auto c = loop(
    0, [](const RayCorrection &) { return 0.0; }, {}, 400);
  EXPECT_LT(std::abs(RAD2DEG(c.elevation)), 0.08);
}

TEST(RayCorrectionSizer, AWrongElevationIsDenied)
{
  RayCorrection wrong;
  wrong.elevation = DEG2RAD(0.15);
  const auto c = loop(
    0, [](const RayCorrection & x) { return -7.0 * RAD2DEG(x.elevation); }, wrong, 500);
  EXPECT_LT(std::abs(RAD2DEG(c.elevation)), 0.06);
}

TEST(RayCorrectionSizer, NoElevationLateInThePath)
{
  // The same bend, seen from 20 m of path on, or only after 400 m:
  for (const double start : {0.0, 400.0}) {
    RayCorrectionSizer sizer;
    for (double path = 20; path < 900; path += 20) {
      sizer.add({path < start ? 0.0 : -0.8, path}, {});
    }
    EXPECT_EQ(sizer.apply({}).elevation != 0, start == 0.0);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
