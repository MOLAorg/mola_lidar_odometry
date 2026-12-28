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

TEST(BetweenKeyframesPolicies, FollowTheirFormulasAfterTheStart)
{
  // Each pipeline between keyframes has its policy, whose distances may be
  // formulas of variables that change in every scan. The parameter source keeps
  // the address of each distance, so the policies must not move in memory when
  // more of them are read.
  const auto policy = [](const std::string & translation, const std::string & rotation) {
    mrpt::containers::yaml p = mrpt::containers::yaml::Map();
    p["min_translation_between_keyframes"] = translation;
    p["min_rotation_between_keyframes"] = rotation;
    return p;
  };
  mrpt::containers::yaml cfg = policy("1.0*SCALE", "10.0*SCALE");
  cfg["between_keyframes"] = policy("2.0*SCALE", "20.0*SCALE");
  cfg["between_keyframes_2"] = policy("3.0*SCALE", "30.0*SCALE");
  cfg["between_keyframes_3"] = policy("4.0*SCALE", "40.0*SCALE");

  mola::LidarOdometry::Parameters params;
  params.local_map_updates.initialize(cfg, params);
  const auto & lmu = params.local_map_updates;
  ASSERT_EQ(lmu.between_keyframes.size(), 3U);

  mp2p_icp::ParameterSource source;
  params.attachToParameterSource(source);
  for (const double scale : {1.0, 2.5}) {
    source.updateVariable("SCALE", scale);
    source.realize();
    EXPECT_DOUBLE_EQ(lmu.min_translation_between_keyframes, 1.0 * scale);
    EXPECT_DOUBLE_EQ(lmu.min_rotation_between_keyframes, 10.0 * scale);
    for (size_t i = 0; i < lmu.between_keyframes.size(); i++) {
      const auto & bk = lmu.between_keyframes.at(i);
      const auto n = static_cast<double>(i);
      EXPECT_DOUBLE_EQ(bk.min_translation_between_keyframes, (2.0 + n) * scale) << i;
      EXPECT_DOUBLE_EQ(bk.min_rotation_between_keyframes, (20.0 + 10.0 * n) * scale) << i;
    }
  }
}

TEST(BetweenKeyframesPolicies, OneOrNone)
{
  mrpt::containers::yaml cfg = mrpt::containers::yaml::Map();
  cfg["min_translation_between_keyframes"] = 1.0;
  cfg["min_rotation_between_keyframes"] = 15.0;
  {
    mola::LidarOdometry::Parameters params;
    params.local_map_updates.initialize(cfg, params);
    EXPECT_TRUE(params.local_map_updates.between_keyframes.empty());
  }
  mrpt::containers::yaml single = mrpt::containers::yaml::Map();
  single["min_translation_between_keyframes"] = 0.5;
  single["min_rotation_between_keyframes"] = 10.0;
  cfg["between_keyframes"] = single;

  mola::LidarOdometry::Parameters params;
  params.local_map_updates.initialize(cfg, params);
  const auto & lmu = params.local_map_updates;
  ASSERT_EQ(lmu.between_keyframes.size(), 1U);

  mp2p_icp::ParameterSource source;
  params.attachToParameterSource(source);
  source.realize();
  EXPECT_DOUBLE_EQ(lmu.min_translation_between_keyframes, 1.0);
  EXPECT_DOUBLE_EQ(lmu.between_keyframes.front().min_translation_between_keyframes, 0.5);
  EXPECT_DOUBLE_EQ(lmu.between_keyframes.front().min_rotation_between_keyframes, 10.0);
}

TEST(BetweenKeyframesPolicies, NumbersAreConsecutive)
{
  using Options = mola::LidarOdometry::Parameters::MapUpdateOptions;
  const auto keys = [](const std::string & text) {
    return Options::numberedKeys(mrpt::containers::yaml::FromText(text), "list");
  };
  using Keys = std::vector<std::string>;
  EXPECT_EQ(keys("{other: 1}"), Keys());
  EXPECT_EQ(keys("{list: ~, other: 1}"), Keys());
  EXPECT_EQ(keys("{list_2: 1, list: 1, list_3: 1}"), Keys({"list", "list_2", "list_3"}));
  // A pipeline file can remove the last ones of those it imports:
  EXPECT_EQ(keys("{list: 1, list_2: ~, list_3: ~}"), Keys({"list"}));

  // None is ignored silently:
  for (const char * text :
       {"{list_2: 1}", "{list: 1, list_3: 1}", "{list: 1, list_2: ~, list_3: 1}",
        "{list: 1, list_1: 1}", "{list: 1, list_b: 1}"}) {
    EXPECT_THROW(keys(text), std::exception) << text;
  }
}
