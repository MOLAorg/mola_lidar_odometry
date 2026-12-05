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
 * @file   PriorInnovation.h
 * @brief  ICP prior covariance from the statistics of the prior-free innovation
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/poses/CPose3D.h>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace mola
{
/** \defgroup mola_lo_prior_innovation ICP prior covariance from the prior-free innovation
 *
 *  The registration residual against the prediction shrinks when the ICP prior
 *  pulls the solution toward the prediction, so a prior covariance learned from
 *  it confirms itself. The prior-free innovation removes that pull: it is the
 *  registration the pairings alone would give, relative to the prediction. Its
 *  per-axis statistics give a prior covariance that does not depend on how
 *  strong the prior was, nor on the scale of the registration covariance.
 *
 *  Vectors are in the solver tangent of the prior mean: translation, then
 *  rotation-vector components (see IcpPrior.h).
 *  @{ */

/** The prior-free innovation of a registration that used a prior, to first
 *  order: `nu = e + H^-1 P e`, with `e = log(prior^-1 * solution)` the prior
 *  residual at the solution, `H` the information of the pairings and `P` that
 *  of the prior, both in the tangent of the prior mean. Exact when both costs
 *  are quadratic in that tangent. Empty if `H` or `P` are not finite, `H` is
 *  not positive (semi)definite, or the result is not finite. */
std::optional<Eigen::Matrix<double, 6, 1>> prior_free_innovation(
  const mrpt::poses::CPose3D & solution, const mrpt::poses::CPose3D & priorMean,
  const Eigen::Matrix<double, 6, 6> & H, const Eigen::Matrix<double, 6, 6> & P);

/** Per-axis running mean of the squared innovation rates `(nu_i / dt)^2`. */
struct PriorInnovationRates
{
  /// Rate of a sample, relative to the current mean, above which it is clipped.
  static constexpr double MAX_RATIO = 25.0;
  /// Lower bound of the mean in that clipping threshold.
  static constexpr double MIN_VAR_RATE = 1e-6;

  /** Adds the innovation of one registration, `dt` seconds after the previous
   *  one (ignored if `dt` <= 1 ms). The first `minSamples` only collect: their
   *  per-axis median seeds the mean, so a start-up transient cannot set it.
   *  Later samples update an exponential mean with time constant
   *  `timeConstant` [s], each clipped at MAX_RATIO times the current mean. */
  void add(
    const Eigen::Matrix<double, 6, 1> & innovation, double dt, double timeConstant,
    uint32_t minSamples);

  /// Whether the warm-up is over and `var_rate` holds a mean.
  [[nodiscard]] bool ready(uint32_t minSamples) const { return count >= minSamples; }

  std::array<double, 6> var_rate{};           //!< [m^2/s^2] x3, then [rad^2/s^2] x3
  uint32_t count = 0;                         //!< Samples added
  std::vector<std::array<double, 6>> warmup;  //!< Samples kept until the mean is seeded
};

/** The information of the ICP prior for a prediction `dt` seconds after the last
 *  registration: covariance `diag(varRate) dt^2`, plus `anchorCov` if given
 *  (e.g. the last registration covariance carried to the prediction), plus
 *  `floorLin^2` and `floorAng^2` on the translation and rotation diagonals.
 *  Empty if `dt` <= 0 or the covariance cannot be inverted. */
std::optional<mrpt::math::CMatrixDouble66> prior_information_from_rates(
  const std::array<double, 6> & varRate, double dt, double floorLin, double floorAng,
  const std::optional<Eigen::Matrix<double, 6, 6>> & anchorCov = std::nullopt);

/** @} */

}  // namespace mola
