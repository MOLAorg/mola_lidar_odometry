/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/
/**
 * @file   test_parameter_validation.cpp
 * @brief  Out-of-range parameter values must be rejected while loading, not
 *         silently accepted and then produce a degenerate run.
 */

#include <gtest/gtest.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mrpt/containers/yaml.h>

#include <exception>

namespace
{
/** The values shipped by pipelines/blocks/adaptive-threshold.yaml. */
mrpt::containers::yaml validAdaptiveThresholdConfig()
{
  mrpt::containers::yaml cfg = mrpt::containers::yaml::Map();

  cfg["enabled"] = true;
  cfg["initial_sigma"] = 0.50;
  cfg["min_motion"] = 0.50;
  cfg["maximum_sigma"] = 2.00;
  cfg["max_sigma_step"] = 0.05;
  cfg["icp_quality_controller_setpoint"] = 0.85;
  cfg["kp"] = 2.0;
  cfg["alpha"] = 0.90;

  return cfg;
}

void expectRejected(const mrpt::containers::yaml & cfg)
{
  mola::LidarOdometry::Parameters::AdaptiveThreshold params;
  EXPECT_THROW(params.initialize(cfg), std::exception);
}
}  // namespace

TEST(AdaptiveThresholdValidation, AcceptsShippedDefaults)
{
  mola::LidarOdometry::Parameters::AdaptiveThreshold params;
  EXPECT_NO_THROW(params.initialize(validAdaptiveThresholdConfig()));
}

TEST(AdaptiveThresholdValidation, RejectsFloorAboveInitialSigma)
{
  mrpt::containers::yaml cfg = validAdaptiveThresholdConfig();
  cfg["min_motion"] = 0.60;  // > initial_sigma (0.50)
  expectRejected(cfg);
}

TEST(AdaptiveThresholdValidation, RejectsInitialSigmaAboveMaximum)
{
  mrpt::containers::yaml cfg = validAdaptiveThresholdConfig();
  cfg["min_motion"] = 0.30;     // keep min_motion <= maximum_sigma
  cfg["maximum_sigma"] = 0.40;  // < initial_sigma (0.50)
  expectRejected(cfg);
}

TEST(AdaptiveThresholdValidation, RejectsAlphaOutsideUnitInterval)
{
  mrpt::containers::yaml cfg = validAdaptiveThresholdConfig();
  cfg["alpha"] = 1.0;  // the EMA would never update sigma
  expectRejected(cfg);
}

TEST(AdaptiveThresholdValidation, RejectsNonPositiveGain)
{
  mrpt::containers::yaml cfg = validAdaptiveThresholdConfig();
  cfg["kp"] = 0.0;
  expectRejected(cfg);
}