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
 * @file   test_gyro_clock_check.cpp
 * @brief  Unit tests for the check of the LiDAR and gyroscope clocks
 * @author Jose Luis Blanco Claraco
 */

#include <gtest/gtest.h>
#include <mola_lidar_odometry/GyroClockCheck.h>

#include <Eigen/Geometry>
#include <cmath>
#include <functional>
#include <random>
#include <vector>

using mola::GyroClockCheck;
using Verdict = mola::GyroClockCheck::Verdict;

namespace
{
constexpr double SCAN_PERIOD = 0.1;                     // [s]
constexpr double DEG = 3.14159265358979323846 / 180.0;  // [rad]

using AngularVelocity = std::function<Eigen::Vector3d(double)>;

/// A hand-held sensor: up to some tens of deg/s, changing within a second.
Eigen::Vector3d handHeld(const double t)
{
  return DEG * Eigen::Vector3d(
                 12 * std::sin(3.1 * t), 9 * std::sin(4.3 * t + 1.0),
                 25 * std::sin(1.7 * t) + 8 * std::sin(5.2 * t + 0.5));
}

Eigen::Vector3d rotationBetween(const AngularVelocity & w, const double t0, const double t1)
{
  constexpr int STEPS = 20;
  const double dt = (t1 - t0) / STEPS;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  for (int i = 0; i < STEPS; i++) {
    const Eigen::Vector3d v = w(t0 + (i + 0.5) * dt) * dt;
    const double angle = v.norm();
    if (angle > 0) {
      q = q * Eigen::Quaterniond(Eigen::AngleAxisd(angle, v / angle));
    }
  }
  const Eigen::AngleAxisd aa(q);
  return aa.angle() * aa.axis();
}

struct Simulation
{
  AngularVelocity w = handHeld;
  double delay = 0;             // [s] LiDAR stamp t was measured at gyroscope time t + delay
  double bias = 0;              // [rad/s] on each axis of the gyroscope
  double scan_noise = 0.1;      // [deg] per axis and scan
  double outlier_fraction = 0;  // of the scans, wrong by some degrees
};

/// Feeds `n` scans, or until there is a verdict. Returns how many were used.
int run(GyroClockCheck & check, const Simulation & sim, const int n)
{
  std::mt19937 rng(1234);
  std::normal_distribution<double> noise(0.0, 1.0);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  const Eigen::Vector3d bias = Eigen::Vector3d::Constant(sim.bias);
  const auto & delays = check.delays();
  std::vector<Eigen::Vector3d> gyro(delays.size());

  for (int k = 0; k < n; k++) {
    const double t0 = 1.0 + k * SCAN_PERIOD;
    const double t1 = t0 + SCAN_PERIOD;
    const double sigma = uniform(rng) < sim.outlier_fraction ? 5.0 : sim.scan_noise;
    Eigen::Vector3d scan = rotationBetween(sim.w, t0 + sim.delay, t1 + sim.delay);
    scan += DEG * sigma * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    for (std::size_t i = 0; i < delays.size(); i++) {
      gyro[i] = rotationBetween(sim.w, t0 + delays[i], t1 + delays[i]) + bias * SCAN_PERIOD;
    }
    check.add(scan, gyro, SCAN_PERIOD);
    if (check.verdict() != Verdict::Undecided) {
      return k + 1;
    }
  }
  return n;
}
}  // namespace

TEST(GyroClockCheck, SharedClock)
{
  for (const double delay : {0.0, 0.01, -0.01}) {
    GyroClockCheck check;
    Simulation sim;
    sim.delay = delay;
    const int used = run(check, sim, 300);
    EXPECT_EQ(check.verdict(), Verdict::SharedClock) << "delay: " << delay;
    EXPECT_GE(used, 20);
    EXPECT_NEAR(check.best_delay(), delay, 0.0101);
  }
}

TEST(GyroClockCheck, ExactRotations)
{
  for (const double delay : {0.0, 0.1}) {
    GyroClockCheck check;
    Simulation sim;
    sim.delay = delay;
    sim.scan_noise = 0;
    run(check, sim, 300);
    EXPECT_EQ(check.verdict(), delay == 0 ? Verdict::SharedClock : Verdict::WrongClock)
      << "delay: " << delay;
  }
}

TEST(GyroClockCheck, WrongClock)
{
  for (const double delay : {0.09, -0.09, 0.05, -0.15}) {
    GyroClockCheck check;
    Simulation sim;
    sim.delay = delay;
    run(check, sim, 300);
    EXPECT_EQ(check.verdict(), Verdict::WrongClock) << "delay: " << delay;
    EXPECT_NEAR(check.best_delay(), delay, 0.0101);
  }
}

TEST(GyroClockCheck, BiasAndWrongRegistrationsDoNotChangeTheVerdict)
{
  for (const double delay : {0.0, 0.09}) {
    GyroClockCheck check;
    Simulation sim;
    sim.delay = delay;
    sim.bias = 2.0 * DEG;
    sim.outlier_fraction = 0.1;
    run(check, sim, 600);
    EXPECT_EQ(check.verdict(), delay == 0.0 ? Verdict::SharedClock : Verdict::WrongClock)
      << "delay: " << delay;
  }
}

TEST(GyroClockCheck, NoEvidenceWithoutChangesOfAngularVelocity)
{
  const AngularVelocity still = [](double) -> Eigen::Vector3d { return Eigen::Vector3d::Zero(); };
  const AngularVelocity steadyTurn = [](double) -> Eigen::Vector3d {
    return DEG * Eigen::Vector3d(0, 0, 20);
  };
  for (const auto & w : {still, steadyTurn}) {
    GyroClockCheck check;
    Simulation sim;
    sim.w = w;
    sim.delay = 0.09;
    run(check, sim, 1000);
    EXPECT_EQ(check.verdict(), Verdict::Undecided);
  }
}

TEST(GyroClockCheck, NoEvidenceFromReadingNoiseNorFromABiasStepAtRest)
{
  // At rest, only small errors of the readings make the delays differ:
  GyroClockCheck check;
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 1.0);
  const auto & delays = check.delays();
  std::vector<Eigen::Vector3d> gyro(delays.size());
  for (int k = 0; k < 1000; k++) {
    const double t = k * SCAN_PERIOD;
    const Eigen::Vector3d scan = DEG * 0.01 * Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    for (std::size_t i = 0; i < delays.size(); i++) {
      const double bias = t + delays[i] < 5.0 ? 0.6 : 0.0;  // [deg/s] on each axis
      for (int axis = 0; axis < 3; axis++) {
        gyro[i][axis] = DEG * (bias + 0.05 * noise(rng)) * SCAN_PERIOD;
      }
    }
    check.add(scan, gyro, SCAN_PERIOD);
  }
  EXPECT_EQ(check.verdict(), Verdict::Undecided);
}

TEST(GyroClockCheck, TheFirstVerdictIsFinal)
{
  GyroClockCheck check;
  Simulation sim;
  run(check, sim, 300);
  ASSERT_EQ(check.verdict(), Verdict::SharedClock);

  sim.delay = 0.09;
  run(check, sim, 300);
  EXPECT_EQ(check.verdict(), Verdict::SharedClock);
}

TEST(GyroClockCheck, InvalidParameters)
{
  GyroClockCheck::Parameters p;
  p.max_delay = p.search_range;
  EXPECT_ANY_THROW(GyroClockCheck{p});
  p = GyroClockCheck::Parameters();
  p.delay_step = 0;
  EXPECT_ANY_THROW(GyroClockCheck{p});
  // The step skips every delay out of the shared band:
  p = GyroClockCheck::Parameters();
  p.max_delay = 0.19;
  p.delay_step = 0.06;
  EXPECT_ANY_THROW(GyroClockCheck{p});
}
