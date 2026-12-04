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

#include <gtest/gtest.h>
#include <mola_lidar_odometry/PriorInnovation.h>
#include <mrpt/poses/Lie/SE.h>

#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include <random>

namespace
{
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;

const mrpt::poses::CPose3D PRIOR_MEAN =
  mrpt::poses::CPose3D::FromXYZYawPitchRoll(3.0, -1.0, 0.4, 2.1, 0.12, -0.2);

// The pose at tangent `x` of the prior mean.
mrpt::poses::CPose3D poseAt(const Vec6 & x)
{
  mrpt::math::CVectorFixedDouble<6> v;
  v.asEigen() = x;
  return PRIOR_MEAN + mrpt::poses::Lie::SE<3>::exp(v);
}

// A symmetric positive definite, anisotropic and correlated information matrix.
Mat6 spdInformation(const std::array<double, 6> & sigmas, const double corr)
{
  Mat6 A = Mat6::Zero();
  for (int i = 0; i < 6; i++) {
    A(i, i) = sigmas[static_cast<size_t>(i)];
  }
  A(0, 1) = corr * sigmas[0];
  A(3, 5) = corr * sigmas[3];
  const Mat6 cov = A * A.transpose();
  return cov.inverse();
}

// Minimizer of (x - xm)' H (x - xm) + x' P x: the solution with the prior.
Vec6 solutionWithPrior(const Vec6 & xm, const Mat6 & H, const Mat6 & P)
{
  return (H + P).ldlt().solve(H * xm);
}

Vec6 sampleVec(const std::array<double, 6> & v)
{
  Vec6 x;
  for (int i = 0; i < 6; i++) {
    x[i] = v[static_cast<size_t>(i)];
  }
  return x;
}
}  // namespace

TEST(PriorFreeInnovation, RecoversThePairingsOnlySolution)
{
  const Mat6 H = spdInformation({0.01, 0.2, 0.005, 0.002, 0.001, 0.003}, 0.5);
  const Mat6 P = spdInformation({0.03, 0.05, 0.01, 0.004, 0.004, 0.002}, -0.3);
  const Vec6 xm = sampleVec({0.05, -0.02, 0.01, 0.003, -0.002, 0.004});

  const Vec6 xs = solutionWithPrior(xm, H, P);
  // The prior pulled the solution: the residual at it is not the innovation.
  EXPECT_GT((xs - xm).norm(), 1e-3);

  const auto nu = mola::prior_free_innovation(poseAt(xs), PRIOR_MEAN, H, P);
  ASSERT_TRUE(nu.has_value());
  EXPECT_LT((*nu - xm).norm(), 1e-9) << "nu: " << nu->transpose() << "\nxm: " << xm.transpose();
}

TEST(PriorFreeInnovation, WithoutPriorIsTheResidual)
{
  const Mat6 H = spdInformation({0.01, 0.02, 0.005, 0.002, 0.001, 0.003}, 0.2);
  const Vec6 x = sampleVec({-0.03, 0.01, 0.02, -0.004, 0.001, 0.002});
  const auto nu = mola::prior_free_innovation(poseAt(x), PRIOR_MEAN, H, Mat6::Zero());
  ASSERT_TRUE(nu.has_value());
  EXPECT_LT((*nu - x).norm(), 1e-12);
}

TEST(PriorFreeInnovation, RejectsInvalidPairingInformation)
{
  const Mat6 P = Mat6::Identity();
  const auto pose = poseAt(sampleVec({0.01, 0, 0, 0, 0, 0}));

  Mat6 indefinite = Mat6::Identity();
  indefinite(2, 2) = -1.0;
  EXPECT_FALSE(mola::prior_free_innovation(pose, PRIOR_MEAN, indefinite, P).has_value());

  Mat6 notFinite = Mat6::Identity();
  notFinite(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(mola::prior_free_innovation(pose, PRIOR_MEAN, notFinite, P).has_value());
}

TEST(PriorInnovationRates, WarmupSeedsWithThePerAxisMedian)
{
  constexpr uint32_t minSamples = 5;
  constexpr double dt = 0.1;
  constexpr double tau = 10.0;
  mola::PriorInnovationRates r;

  // Axis 0 sees one gross start-up value; the median ignores it.
  const double x0[minSamples] = {1e-3, 2e-3, 100e-3, 3e-3, 4e-3};
  for (uint32_t k = 0; k < minSamples; k++) {
    EXPECT_FALSE(r.ready(minSamples));
    Vec6 nu = Vec6::Constant(0.01);
    nu[0] = x0[k];
    r.add(nu, dt, tau, minSamples);
  }
  ASSERT_TRUE(r.ready(minSamples));
  EXPECT_TRUE(r.warmup.empty());
  EXPECT_NEAR(r.var_rate[0], std::pow(3e-3 / dt, 2), 1e-15);
  for (size_t i = 1; i < 6; i++) {
    EXPECT_NEAR(r.var_rate[i], std::pow(0.01 / dt, 2), 1e-15);
  }
}

TEST(PriorInnovationRates, RunningMeanClipsGrossErrorsAndSkipsTinyIntervals)
{
  constexpr uint32_t minSamples = 3;
  constexpr double dt = 0.1;
  constexpr double tau = 10.0;
  mola::PriorInnovationRates r;
  for (uint32_t k = 0; k < minSamples; k++) {
    r.add(Vec6::Constant(0.01), dt, tau, minSamples);
  }
  const double v0 = std::pow(0.01 / dt, 2);
  const double alpha = 1.0 - std::exp(-dt / tau);

  // A sample within the clipping threshold: plain exponential mean.
  r.add(Vec6::Constant(0.02), dt, tau, minSamples);
  const double v1 = v0 + alpha * (std::pow(0.02 / dt, 2) - v0);
  EXPECT_NEAR(r.var_rate[0], v1, 1e-12);

  // A gross one counts as MAX_RATIO times the mean:
  r.add(Vec6::Constant(10.0), dt, tau, minSamples);
  const double v2 = v1 + alpha * (mola::PriorInnovationRates::MAX_RATIO * v1 - v1);
  EXPECT_NEAR(r.var_rate[3], v2, 1e-12);

  // Too short an interval is not a rate:
  const auto count = r.count;
  r.add(Vec6::Constant(1.0), 1e-4, tau, minSamples);
  EXPECT_EQ(r.count, count);
  EXPECT_NEAR(r.var_rate[3], v2, 1e-12);
}

TEST(PriorInformationFromRates, RatesPlusFloorsPlusAnchor)
{
  const std::array<double, 6> rates = {0.04, 0.01, 0.0025, 1e-4, 1e-4, 4e-4};
  constexpr double dt = 0.1;
  constexpr double floorLin = 0.02;
  constexpr double floorAng = 0.005;

  const auto info = mola::prior_information_from_rates(rates, dt, floorLin, floorAng);
  ASSERT_TRUE(info.has_value());
  for (int i = 0; i < 6; i++) {
    const double floor = i < 3 ? floorLin : floorAng;
    const double var = rates[static_cast<size_t>(i)] * dt * dt + floor * floor;
    EXPECT_NEAR((*info)(i, i), 1.0 / var, 1e-9 / var);
    for (int j = 0; j < 6; j++) {
      if (j != i) {
        EXPECT_EQ((*info)(i, j), 0.0);
      }
    }
  }

  // With an anchor covariance, the covariances add:
  const Mat6 anchor = spdInformation({0.01, 0.02, 0.005, 0.002, 0.001, 0.003}, 0.4).inverse();
  const auto infoA = mola::prior_information_from_rates(rates, dt, floorLin, floorAng, anchor);
  ASSERT_TRUE(infoA.has_value());
  Mat6 cov = anchor;
  for (int i = 0; i < 6; i++) {
    const double floor = i < 3 ? floorLin : floorAng;
    cov(i, i) += rates[static_cast<size_t>(i)] * dt * dt + floor * floor;
  }
  EXPECT_LT((infoA->asEigen() - cov.inverse()).norm() / cov.inverse().norm(), 1e-9);

  // Not a covariance: nothing.
  EXPECT_FALSE(mola::prior_information_from_rates({}, dt, 0.0, 0.0).has_value());
  EXPECT_FALSE(mola::prior_information_from_rates(rates, 0.0, floorLin, floorAng).has_value());
}

// The point of the prior-free innovation: a prior built from it, and applied to
// the next registrations, does not bias what it learns from them. The solution
// moves toward the prior every scan, yet the learned rates match the spread of
// the registration the pairings alone would give.
TEST(PriorInnovationRates, ClosedLoopLearnsTheTrueSpread)
{
  const std::array<double, 6> sigmas = {0.02, 0.01, 0.005, 0.002, 0.002, 0.004};
  const Mat6 H = spdInformation(sigmas, 0.0);  // pairings as good as the spread
  constexpr double dt = 0.1;
  constexpr double tau = 100.0;
  constexpr uint32_t minSamples = 10;

  std::mt19937 rng(12345);
  std::normal_distribution<double> n01(0.0, 1.0);
  mola::PriorInnovationRates r;
  double pullSum = 0;
  int pullCount = 0;
  for (int k = 0; k < 6000; k++) {
    Mat6 P = Mat6::Zero();
    if (r.ready(minSamples)) {
      const auto info = mola::prior_information_from_rates(r.var_rate, dt, 0.0, 0.0);
      ASSERT_TRUE(info.has_value());
      P = info->asEigen();
    }
    Vec6 xm;
    for (int i = 0; i < 6; i++) {
      xm[i] = sigmas[static_cast<size_t>(i)] * n01(rng);
    }
    const Vec6 xs = solutionWithPrior(xm, H, P);
    if (r.ready(minSamples)) {
      pullSum += xs.squaredNorm() / xm.squaredNorm();
      pullCount++;
    }
    const auto nu = mola::prior_free_innovation(poseAt(xs), PRIOR_MEAN, H, P);
    ASSERT_TRUE(nu.has_value());
    r.add(*nu, dt, tau, minSamples);
  }
  // The prior had authority: the solutions shrank toward it, about halfway.
  EXPECT_LT(pullSum / pullCount, 0.5);
  for (size_t i = 0; i < 6; i++) {
    const double learned = r.var_rate[i] * dt * dt;
    const double truth = sigmas[i] * sigmas[i];
    EXPECT_NEAR(learned / truth, 1.0, 0.15) << "axis " << i;
  }
}
