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
 * @file   PriorInnovation.cpp
 * @brief  ICP prior covariance from the statistics of the prior-free innovation
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/PriorInnovation.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/poses/Lie/SE.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace mola
{
std::optional<Eigen::Matrix<double, 6, 1>> prior_free_innovation(
  const mrpt::poses::CPose3D & solution, const mrpt::poses::CPose3D & priorMean,
  const Eigen::Matrix<double, 6, 6> & H, const Eigen::Matrix<double, 6, 6> & P)
{
  // Prior residual at the solution, and the first-order shift the prior
  // caused: without it, the pairings alone would have settled at the solution
  // plus H^-1 P e.
  if (!H.allFinite() || !P.allFinite()) {
    return {};
  }
  const Eigen::Matrix<double, 6, 1> e =
    mrpt::poses::Lie::SE<3>::log(solution - priorMean).asEigen();
  const auto ldlt = H.ldlt();
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
    return {};
  }
  const Eigen::Matrix<double, 6, 1> innovation = e + ldlt.solve(P * e);
  if (!innovation.allFinite()) {
    return {};
  }
  return innovation;
}

void PriorInnovationRates::add(
  const Eigen::Matrix<double, 6, 1> & innovation, const double dt, const double timeConstant,
  const uint32_t minSamples)
{
  if (dt <= 1e-3) {
    return;
  }
  std::array<double, 6> q{};
  for (size_t i = 0; i < q.size(); i++) {
    q[i] = mrpt::square(innovation[static_cast<Eigen::Index>(i)] / dt);
  }

  if (count < minSamples) {
    warmup.push_back(q);
    count++;
    if (count == minSamples) {
      for (size_t i = 0; i < q.size(); i++) {
        std::vector<double> v;
        v.reserve(warmup.size());
        for (const auto & w : warmup) {
          v.push_back(w[i]);
        }
        const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
        std::nth_element(v.begin(), mid, v.end());
        var_rate[i] = *mid;
      }
      warmup.clear();
    }
    return;
  }

  const double alpha = 1.0 - std::exp(-dt / timeConstant);
  for (size_t i = 0; i < q.size(); i++) {
    const double qi = std::min(q[i], MAX_RATIO * std::max(var_rate[i], MIN_VAR_RATE));
    var_rate[i] += alpha * (qi - var_rate[i]);
  }
  count++;
}

std::optional<mrpt::math::CMatrixDouble66> prior_information_from_rates(
  const std::array<double, 6> & varRate, const double dt, const double floorLin,
  const double floorAng, const std::optional<Eigen::Matrix<double, 6, 6>> & anchorCov)
{
  if (dt <= 0) {
    return {};
  }
  Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
  for (int i = 0; i < 6; i++) {
    cov(i, i) = varRate[static_cast<size_t>(i)] * dt * dt;
  }
  if (anchorCov.has_value()) {
    cov += *anchorCov;
  }
  for (int i = 0; i < 3; i++) {
    cov(i, i) += mrpt::square(floorLin);
    cov(3 + i, 3 + i) += mrpt::square(floorAng);
  }

  const auto llt = cov.llt();
  if (llt.info() != Eigen::Success) {
    return {};
  }
  mrpt::math::CMatrixDouble66 info;
  info.asEigen() = llt.solve(Eigen::Matrix<double, 6, 6>::Identity());
  if (!info.asEigen().allFinite()) {
    return {};
  }
  return info;
}

}  // namespace mola
