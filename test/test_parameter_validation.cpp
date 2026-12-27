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
#include <string>
#include <utility>
#include <vector>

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

void expectRejected(const std::string & key, const std::vector<double> & values)
{
  for (const double value : values) {
    mrpt::containers::yaml cfg = validAdaptiveThresholdConfig();
    cfg[key] = value;
    mola::LidarOdometry::Parameters::AdaptiveThreshold params;
    EXPECT_THROW(params.initialize(cfg), std::exception) << key << " = " << value;
  }
}
}  // namespace

TEST(AdaptiveThresholdValidation, AcceptsShippedDefaults)
{
  mola::LidarOdometry::Parameters::AdaptiveThreshold params;
  EXPECT_NO_THROW(params.initialize(validAdaptiveThresholdConfig()));

  // lidar2d.yaml uses a lower floor:
  mrpt::containers::yaml cfg = validAdaptiveThresholdConfig();
  cfg["min_motion"] = 0.04;
  EXPECT_NO_THROW(params.initialize(cfg));
}

TEST(AdaptiveThresholdValidation, InitialSigmaOutsideBoundsIsNotFatal)
{
  // LidarOdometry clamps it into [min_motion, maximum_sigma] with a warning,
  // so raising only the floor (or lowering only the cap) keeps working:
  mrpt::containers::yaml cfg = validAdaptiveThresholdConfig();
  cfg["min_motion"] = 1.0;
  mola::LidarOdometry::Parameters::AdaptiveThreshold params;
  EXPECT_NO_THROW(params.initialize(cfg));

  cfg = validAdaptiveThresholdConfig();
  cfg["min_motion"] = 0.1;
  cfg["maximum_sigma"] = 0.3;
  EXPECT_NO_THROW(params.initialize(cfg));
}

TEST(AdaptiveThresholdValidation, RejectsFloorAboveMaximum) { expectRejected("min_motion", {2.5}); }

TEST(AdaptiveThresholdValidation, RejectsAlphaOutsideUnitInterval)
{
  // alpha == 1 would never update sigma:
  expectRejected("alpha", {-0.1, 1.0, 1.5});
}

TEST(AdaptiveThresholdValidation, RejectsNonPositiveGain) { expectRejected("kp", {0.0, -1.0}); }

TEST(AdaptiveThresholdValidation, RejectsNegativeMaxSigmaStep)
{
  expectRejected("max_sigma_step", {-0.01});
}

TEST(AdaptiveThresholdValidation, RejectsSetpointOutsideUnitInterval)
{
  expectRejected("icp_quality_controller_setpoint", {-0.1, 1.1});
}

TEST(RayCorrectionValidation, Values)
{
  using RayCorrection = mola::LidarOdometry::Parameters::RayCorrectionParameters;
  using Learn = RayCorrection::Learn;
  EXPECT_EQ(RayCorrection().learn, Learn::Off);
  EXPECT_TRUE(RayCorrection().empty());

  // Also as YAML gives them, quoted or not:
  const std::vector<std::pair<std::string, Learn>> modes = {
    {"off", Learn::Off}, {"'off'", Learn::Off}, {"read_only", Learn::ReadOnly},
    {"on", Learn::On},   {"'on'", Learn::On},   {"false", Learn::Off},
    {"true", Learn::On}};
  for (const auto & [text, learn] : modes) {
    RayCorrection params;
    params.initialize(mrpt::containers::yaml::FromText("learn: " + text));
    EXPECT_EQ(params.learn, learn) << text;
  }

  RayCorrection params;
  params.initialize(
    mrpt::containers::yaml::FromText("{range_offsets: '2.5:0.04,7:0', elevation_deg: 0.1}"));
  EXPECT_EQ(params.range_offsets.size(), 2U);
  EXPECT_FALSE(params.empty());

  for (const char * text : {"learn: maybe", "range_offsets: '3'", "range_offsets: '3:0.1,2:0'"}) {
    EXPECT_THROW(params.initialize(mrpt::containers::yaml::FromText(text)), std::exception) << text;
  }
}
