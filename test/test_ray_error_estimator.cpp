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
#include <mola_lidar_odometry/RayCorrectionTracker.h>
#include <mola_lidar_odometry/RayErrorEstimator.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace
{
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
  double step = 0.55;   //!< Between scans [m]
  double slope = 0;     //!< Mean slope of the ground
  /** Standard deviations of how much the end of each sweep is moved up [m] and
   *  tilted [rad], with its start as reference */
  double sweep_error = 0;
  double speed = 0;        //!< Along X, during each sweep of 0.1 s [m/s]
  bool nan_times = false;  //!< Some points have no time
  /** How the vehicle frame is held, with respect to a level one; the sensor is not
   *  affected */
  CPose3D held;
  std::mt19937 rng{42};

  [[nodiscard]] double ground(const double x, const double y) const
  {
    return slope * x + hills * (std::sin(0.5 * x + 0.3 * y) + std::sin(0.9 * y - 0.35 * x));
  }

  /// Walks along X for `length` meters. The scans go to `use`, which has the
  /// arguments of RayErrorEstimator::addScan() but the last one.
  template <class USE>
  void walk(const double length, const RayCorrection & applied, const USE & use)
  {
    constexpr double PERIOD = 1.0;
    const auto level = CPose3D::FromXYZYawPitchRoll(0.1, 0, 0.3, DEG2RAD(180.0), 0, 0);
    const auto sensorPose = (-held) + level;
    const double end = x_ + length;
    for (; x_ < end; x_ += step, t_ += PERIOD) {
      const auto truth = CPose3D::FromXYZYawPitchRoll(
                           x_, 0.5 * std::sin(0.2 * x_), ground(x_, 0) + sensor_height - 0.3,
                           0.1 * std::sin(0.2 * x_), DEG2RAD(3.0) * std::sin(0.7 * x_),
                           DEG2RAD(3.0) * std::cos(0.5 * x_)) +
                         held;
      auto points = scan(truth, sensorPose);
      mola::applyRayCorrection(points, sensorPose, applied);
      deskew(points);
      const auto registered =
        CPose3D::FromXYZYawPitchRoll(0, 0, 0.02 * x_, 0, DEG2RAD(0.1 * drift_deg * x_), 0) + truth;
      use(t_, points, registered, sensorPose);
    }
  }

  /// The answer of an estimator to a walk
  RayErrorEstimator::Estimate measure(const double length, const RayCorrection & applied = {})
  {
    RayErrorEstimator est;
    walk(length, applied, [&](auto t, const auto & points, const auto & pose, const auto & sensor) {
      est.addScan(t, points, pose, sensor, applied);
    });
    return est.measure(0, est.blocks());
  }

  /// The loop of the odometry module, for a walk
  std::vector<std::string> track(mola::RayCorrectionTracker & tracker, const double length)
  {
    std::vector<std::string> decisions;
    const double end = x_ + length;
    while (x_ < end) {
      const RayCorrection applied = tracker.correction();
      walk(0.5, applied, [&](auto t, const auto & points, const auto & pose, const auto & sensor) {
        if (const auto u = tracker.addScan(t, points, pose, sensor, applied); u) {
          decisions.push_back(u->decision);
        }
      });
    }
    return decisions;
  }

private:
  static constexpr double SWEEP = 0.1;  // [s]

  void deskew(mrpt::maps::CGenericPointsMap & m) const
  {
    auto & ts = *m.getPointsBufferRef_float_field("t");
    for (std::size_t i = 0; i < m.size(); i++) {
      mrpt::math::TPoint3Df p;
      m.getPointFast(i, p.x, p.y, p.z);
      m.setPointFast(i, p.x + static_cast<float>(speed * (ts[i] - 0.5 * SWEEP)), p.y, p.z);
      if (nan_times && i % 10 == 0) {
        ts[i] = std::numeric_limits<float>::quiet_NaN();
      }
    }
  }

  /// As measured: each point from where the vehicle was at its time.
  [[nodiscard]] mrpt::maps::CGenericPointsMap scan(
    const CPose3D & vehicle, const CPose3D & sensorPose)
  {
    std::normal_distribution<double> gauss(0, noise);
    mrpt::maps::CGenericPointsMap m;
    m.registerField_float("t");
    std::normal_distribution<double> gaussMotion(0, std::max(sweep_error, 1e-9));
    const double rise = gaussMotion(rng);
    const double pitch = gaussMotion(rng);
    const double roll = gaussMotion(rng);
    constexpr int RINGS = 40;
    constexpr int COLUMNS = 720;
    std::vector<CPose3D> sensors;
    for (int c = 0; c < COLUMNS; c++) {
      const double x = speed * SWEEP * (static_cast<double>(c) / COLUMNS - 0.5);
      sensors.push_back(vehicle + CPose3D::FromTranslation(x, 0, 0) + sensorPose);
    }
    for (int r = 0; r < RINGS; r++) {
      const double elevation = -DEG2RAD(3.0 + (steepest_deg - 3.0) * r / (RINGS - 1));
      for (int c = 0; c < COLUMNS; c++) {
        const double azimuth = DEG2RAD(360.0 / COLUMNS * c);
        const auto ray = [&](const double range, const double e) {
          return mrpt::math::TPoint3D(
            range * std::cos(e) * std::cos(azimuth), range * std::cos(e) * std::sin(azimuth),
            range * std::sin(e));
        };
        // Where the ray meets the ground:
        double range = -sensor_height / std::sin(elevation);
        bool hit = false;
        for (int it = 0; it < 30 && range < 60; it++) {
          const auto p = sensors[c].composePoint(ray(range, elevation));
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
        auto p = sensorPose.composePoint(ray(measured, elevation - error.elevation));
        const double t = static_cast<double>(c) / COLUMNS;
        p.z += t * (rise + pitch * p.x + roll * p.y);
        m.insertPoint(p);
        m.insertPointField_float("t", static_cast<float>(SWEEP * t));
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
  const auto e = w.measure(29);
  ASSERT_GT(e.pairs, 0U);
  EXPECT_TRUE(e.is_clear) << e.asString();
  EXPECT_LE(e.path, 25);
  ASSERT_EQ(e.correction().range_offsets.size(), RayErrorEstimator::KNOTS.size());
  for (const double r : {2.5, 3.25, 4.25, 5.5, 7.0, 30.0}) {
    EXPECT_NEAR(e.correction().rangeOffsetAt(r), w.error.rangeOffsetAt(r), 0.012) << e.asString();
  }
  EXPECT_EQ(e.correction().elevation, 0);
  EXPECT_NEAR(e.sensor_height, 1.7, 0.1);
}

TEST(RayErrorEstimator, TheVehicleFrameMayBeHeldAtAnyAngle)
{
  for (const auto & held :
       {CPose3D::FromYawPitchRoll(0.3, DEG2RAD(50.0), 0), CPose3D::FromYawPitchRoll(0, 0, M_PI)}) {
    World w;
    w.error.setRangeOffsets(DISH);
    w.held = held;
    const auto e = w.measure(29);
    EXPECT_TRUE(e.is_clear) << e.asString();
    EXPECT_NEAR(e.correction().rangeOffsetAt(2.5), 0.06, 0.015) << e.asString();
    EXPECT_NEAR(e.sensor_height, 1.7, 0.1);
  }
}

TEST(RayErrorEstimator, GroundThatMovesWithinTheSweeps)
{
  World w;
  w.error.setRangeOffsets(DISH);
  w.sweep_error = 0.01;
  const auto e = w.measure(29);
  EXPECT_TRUE(e.is_clear) << e.asString();
  for (const double r : {2.5, 3.25, 4.25, 5.5, 7.0, 30.0}) {
    EXPECT_NEAR(e.correction().rangeOffsetAt(r), w.error.rangeOffsetAt(r), 0.015) << e.asString();
  }
}

TEST(RayErrorEstimator, AnElevationOffsetIsNotTakenForAnErrorOfTheRanges)
{
  // As from the roof of a car, with the ground in view from 4 m on; and from close:
  for (const double steepest : {22.0, 50.0}) {
    World w;
    w.steepest_deg = steepest;
    w.error.elevation = DEG2RAD(-0.2);
    const auto e = w.measure(60);
    ASSERT_GT(e.pairs, 0U);
    EXPECT_FALSE(e.is_clear) << e.asString();
    EXPECT_TRUE(e.correction().empty());
  }
}

TEST(RayErrorEstimator, NoErrorNoCorrection)
{
  // On a level floor, and on a slope with poses that drift:
  for (const bool hard : {false, true}) {
    World w;
    w.drift_deg = hard ? 0.3 : 0.0;
    w.slope = hard ? 0.15 : 0.0;
    const auto e = w.measure(40);
    ASSERT_GT(e.pairs, 0U);
    EXPECT_FALSE(e.is_clear) << e.asString();
    EXPECT_TRUE(e.correction().empty());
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
    const auto e = w.measure(25, c);
    EXPECT_TRUE(e.is_clear) << e.asString();
    answers.push_back(e.range_errors);
  }
  for (size_t i = 0; i < answers[0].size(); i++) {
    EXPECT_NEAR(answers[0][i], answers[1][i], 0.001);
  }
}

TEST(RayErrorEstimator, NorInMotion)
{
  // The correction is undone from where the sensor is at the time of the scan, and not
  // of each point, so here the answer changes a little:
  RayCorrection applied;
  applied.setRangeOffsets(DISH);
  for (const double speed : {1.5, 8.0}) {
    std::vector<std::vector<double>> answers;
    for (const auto & c : {RayCorrection(), applied}) {
      World w;
      w.error.setRangeOffsets(DISH);
      w.speed = speed;
      answers.push_back(w.measure(25, c).range_errors);
      ASSERT_EQ(answers.back().size(), RayErrorEstimator::KNOTS.size() - 1);
      EXPECT_GT(answers.back().front(), 0.04);
    }
    for (size_t i = 0; i < answers[0].size(); i++) {
      EXPECT_NEAR(answers[0][i], answers[1][i], 0.001) << speed << " m/s";
    }
  }
}

TEST(RayErrorEstimator, PointsWithoutTime)
{
  World w;
  w.error.setRangeOffsets(DISH);
  w.nan_times = true;
  const auto e = w.measure(29);
  EXPECT_TRUE(e.is_clear) << e.asString();
  EXPECT_NEAR(e.correction().rangeOffsetAt(2.5), 0.06, 0.012) << e.asString();
}

TEST(RayErrorEstimator, NothingIsReadWithoutGround)
{
  World w;
  w.sensor_height = 0.4;  // too close to it
  w.hills = 0;
  EXPECT_EQ(w.measure(30).pairs, 0U);
}

TEST(RayErrorEstimator, NearRangesNotSeenAreNotCorrected)
{
  // The ground is not seen closer than 5.7 m of range:
  World w;
  w.steepest_deg = 17;
  w.error.setRangeOffsets(DISH);
  const auto e = w.measure(40);
  EXPECT_FALSE(e.is_clear) << e.asString();
}

TEST(RayCorrectionTracker, LearnsTheErrorAndKeepsIt)
{
  World w;
  w.error.setRangeOffsets(DISH);
  mola::RayCorrectionTracker tracker({}, {});
  w.track(tracker, 12);
  EXPECT_TRUE(tracker.correction().empty());
  w.track(tracker, 18);
  EXPECT_NEAR(tracker.correction().rangeOffsetAt(2.5), 0.06, 0.012);
  const auto later = w.track(tracker, 40);
  EXPECT_EQ(std::count(later.begin(), later.end(), "dropped"), 0);
  EXPECT_NEAR(tracker.correction().rangeOffsetAt(2.5), 0.06, 0.010);
  EXPECT_NEAR(tracker.correction().rangeOffsetAt(4.25), 0.04, 0.010);
  EXPECT_EQ(tracker.correction().rangeOffsetAt(20), 0);
}

TEST(RayCorrectionTracker, AWrongStartIsCorrected)
{
  RayCorrection opposite;
  opposite.setRangeOffsets("2.5:-0.06,3.25:-0.05,4.25:-0.04,5.5:-0.025,7:0");
  RayCorrection twice;
  twice.setRangeOffsets("2.5:0.12,3.25:0.10,4.25:0.08,5.5:0.05,7:0");
  RayCorrection otherForm;
  otherForm.elevation = DEG2RAD(0.107);
  for (const auto & wrong : {opposite, twice, otherForm}) {
    World w;
    w.error.setRangeOffsets(DISH);
    mola::RayCorrectionTracker tracker({}, wrong);
    w.track(tracker, 55);
    EXPECT_NEAR(tracker.correction().rangeOffsetAt(2.5), 0.06, 0.012);
    EXPECT_NEAR(tracker.correction().elevation, 0, DEG2RAD(0.01));
  }
}

TEST(RayCorrectionTracker, AnErrorThatIsNotThereIsDropped)
{
  RayCorrection wrong;
  wrong.setRangeOffsets(DISH);
  World w;
  mola::RayCorrectionTracker tracker({}, wrong);
  w.track(tracker, 50);
  EXPECT_NEAR(tracker.correction().rangeOffsetAt(2.5), 0, 0.005);
}

TEST(RayCorrectionTracker, AValueThatNothingConfirmsFades)
{
  // The ground is only seen from 6 m on, so it says nothing of the near ranges:
  RayCorrection wrong;
  wrong.setRangeOffsets(DISH);
  World w;
  w.steepest_deg = 16;
  w.step = 2.0;
  mola::RayCorrectionTracker tracker({}, wrong);
  w.track(tracker, 250);
  EXPECT_LT(std::abs(tracker.correction().rangeOffsetAt(2.5)), 0.03);
}

TEST(RayCorrectionTracker, AnUnclearReadingIsNotAReadingOfNoError)
{
  RayCorrection right;
  right.setRangeOffsets(DISH);
  mola::RayCorrectionTracker::Parameters p;
  p.estimator.min_evidence = 1e9;  // nothing is ever clear
  World w;
  w.error.setRangeOffsets(DISH);
  mola::RayCorrectionTracker tracker(p, right);
  for (const auto & decision : w.track(tracker, 40)) {
    EXPECT_EQ(decision, "not_clear");
  }
  EXPECT_EQ(tracker.correction().rangeOffsetAt(2.5), 0.06);
}

TEST(RayCorrectionTracker, AValueFadesAlsoWithoutAnyGround)
{
  RayCorrection wrong;
  wrong.setRangeOffsets(DISH);
  World w;
  w.sensor_height = 0.4;  // too close to it
  w.hills = 0;
  w.step = 2.0;
  mola::RayCorrectionTracker tracker({}, wrong);
  double path = 0;
  while (path < 150) {
    const RayCorrection applied = tracker.correction();
    w.walk(2.0, applied, [&](auto t, const auto & points, const auto & pose, const auto & sensor) {
      const auto u = tracker.addScan(t, points, pose, sensor, applied);
      if (!u) {
        return;
      }
      EXPECT_EQ(u->decision, "no_ground");
      path = u->path;
      // 5 % each 5 m, after the first 50 m:
      const double fades = std::max(path - 50.0, 0.0);
      EXPECT_NEAR(
        tracker.correction().rangeOffsetAt(2.5), 0.06 * std::pow(0.95, fades / 5.0), 1e-6);
    });
  }
}

TEST(RayCorrectionTracker, RangesWithoutErrorDoNotMoveTheElevation)
{
  for (const double deg : {-0.1, 0.1}) {
    RayCorrection right;
    right.elevation = DEG2RAD(deg);
    World w;
    w.error = right;
    mola::RayCorrectionTracker tracker({}, right);
    const auto decisions = w.track(tracker, 45);
    EXPECT_GT(std::count(decisions.begin(), decisions.end(), "follow"), 0);
    EXPECT_NEAR(RAD2DEG(tracker.correction().elevation), deg, 1e-6);
  }
}

TEST(RayCorrectionTracker, EachMeterFadesOnce)
{
  // Ground that is seen only at times, and that never says anything clear:
  RayCorrection start;
  start.setRangeOffsets(DISH);
  mola::RayCorrectionTracker::Parameters p;
  p.estimator.min_evidence = 1e9;
  p.min_harm = 1e9;
  World w;
  w.error = start;
  mola::RayCorrectionTracker tracker(p, start);
  double path = 0;
  int unclear = 0;
  int withoutGround = 0;
  while (path < 150) {
    w.sensor_height = std::fmod(path, 40.0) < 20.0 ? 1.7 : 0.4;
    const RayCorrection applied = tracker.correction();
    w.walk(1.0, applied, [&](auto t, const auto & points, const auto & pose, const auto & sensor) {
      const auto u = tracker.addScan(t, points, pose, sensor, applied);
      if (!u) {
        return;
      }
      path = u->path;
      unclear += u->decision == "unconfirmed" ? 1 : 0;
      withoutGround += u->decision == "no_ground" ? 1 : 0;
      const double fades = std::max(path - 50.0, 0.0);
      EXPECT_NEAR(
        tracker.correction().rangeOffsetAt(2.5), 0.06 * std::pow(0.95, fades / 5.0), 1e-6);
    });
  }
  EXPECT_GT(unclear, 0);
  EXPECT_GT(withoutGround, 0);
}

TEST(RayCorrectionTracker, ATableWithOtherRangesIsFollowedSlowly)
{
  RayCorrection peak;
  peak.setRangeOffsets("2.5:0,3:0.06,3.25:0,7:0");
  World w;
  mola::RayCorrectionTracker tracker({}, peak);
  std::vector<std::string> decisions;
  while (std::count(decisions.begin(), decisions.end(), "follow") == 0 && decisions.size() < 20) {
    const auto d = w.track(tracker, 0.5);
    decisions.insert(decisions.end(), d.begin(), d.end());
  }
  ASSERT_FALSE(decisions.empty());
  ASSERT_EQ(decisions.back(), "follow");
  // At most 2 mm per meter, in stretches of 5 m:
  EXPECT_NEAR(tracker.correction().rangeOffsetAt(3.0), 0.05, 1e-6);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
