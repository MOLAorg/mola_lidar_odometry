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
 * @file   test_ray_correction.cpp
 * @brief  Unit tests for the correction of LiDAR points by range and elevation
 */

#include <gtest/gtest.h>
#include <mola_lidar_odometry/RayCorrection.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>

#if __has_include(<mp2p_icp_filters/FilterBeamCorrection.h>)
#include <mp2p_icp_filters/FilterBeamCorrection.h>
#define HAS_BEAM_CORRECTION_FILTER
#endif

#include <algorithm>
#include <cmath>
#include <random>

using mola::RayCorrection;
using mrpt::DEG2RAD;

TEST(RayCorrection, RangeTable)
{
  RayCorrection c;
  EXPECT_TRUE(c.empty());
  EXPECT_EQ(c.rangeOffsetAt(3.0), 0);

  c.setRangeOffsets("2.5:0.04, 5:0.02,7:0");
  ASSERT_EQ(c.range_offsets.size(), 3U);
  EXPECT_FALSE(c.empty());
  EXPECT_DOUBLE_EQ(c.rangeOffsetAt(1.0), 0.04);
  EXPECT_DOUBLE_EQ(c.rangeOffsetAt(2.5), 0.04);
  EXPECT_DOUBLE_EQ(c.rangeOffsetAt(3.75), 0.03);
  EXPECT_DOUBLE_EQ(c.rangeOffsetAt(6.0), 0.01);
  EXPECT_DOUBLE_EQ(c.rangeOffsetAt(7.0), 0);
  EXPECT_DOUBLE_EQ(c.rangeOffsetAt(80.0), 0);
  EXPECT_EQ(c.rangeOffsetsAsString(), "2.50:0.0400,5.00:0.0200,7.00:0.0000");

  c.setRangeOffsets("");
  EXPECT_TRUE(c.empty());
  for (const char * bad : {"abc", "2.5", "2.5:", "2.5:0.1:3", "5:0.1,2:0.1", "2:0.1,2:0.2"}) {
    EXPECT_THROW(c.setRangeOffsets(bad), std::exception) << bad;
  }
}

TEST(RayCorrection, MovesThePointsAlongTheirRays)
{
  mrpt::maps::CSimplePointsMap m;
  m.insertPoint(3, 0, 0);
  m.insertPoint(0, 20, 5);
  m.insertPoint(0, 0, 0);
  const auto sensorPose = mrpt::poses::CPose3D::FromTranslation(0, 0, 4);
  RayCorrection c;
  c.setRangeOffsets("5:0.05,10:0");
  mola::applyRayCorrection(m, sensorPose, c);

  mrpt::math::TPoint3Df p;
  // 5 m away, 0.05 m too long:
  m.getPointFast(0, p.x, p.y, p.z);
  EXPECT_NEAR(p.x, 3 * 0.99, 1e-6);
  EXPECT_NEAR(p.y, 0, 1e-6);
  EXPECT_NEAR(p.z, 4 - 4 * 0.99, 1e-6);
  // Beyond the table, and a null point:
  m.getPointFast(1, p.x, p.y, p.z);
  EXPECT_NEAR((p - mrpt::math::TPoint3Df(0, 20, 5)).norm(), 0, 1e-5);
  m.getPointFast(2, p.x, p.y, p.z);
  EXPECT_EQ(p.norm(), 0);
}

TEST(RayCorrection, Undo)
{
  RayCorrection c;
  c.elevation = DEG2RAD(0.2);
  c.setRangeOffsets("2.5:0.08,3.25:0.06,4.25:0.05,7:0");
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> u(-6.0F, 6.0F);
  for (int i = 0; i < 200; i++) {
    const mrpt::math::TPoint3D p(u(rng), u(rng), u(rng));
    mrpt::maps::CSimplePointsMap m;
    m.insertPoint(p);
    mola::applyRayCorrection(m, mrpt::poses::CPose3D(), c);
    mrpt::math::TPoint3Df q;
    m.getPointFast(0, q.x, q.y, q.z);
    EXPECT_NEAR((mola::undoRayCorrection(mrpt::math::TPoint3D(q), c) - p).norm(), 0, 1e-5);
  }
}

TEST(RayCorrection, UndoOfASteepTable)
{
  // The offset changes by 0.8 m per meter, and by 4 m per meter:
  for (const char * table : {"2.5:0.04,2.55:0,7:0", "3:0.4,3.1:0"}) {
    RayCorrection c;
    c.setRangeOffsets(table);
    for (double r = 2.0; r < 4.0; r += 0.0125) {
      const double corrected = r - c.rangeOffsetAt(r);
      EXPECT_NEAR(mola::undoRayCorrection({corrected, 0, 0}, c).x, r, 1e-9) << table;
    }
  }
  // Two ranges with the same corrected one, as they are or once enlarged:
  RayCorrection c;
  for (const char * table : {"2:0,2.1:0.2", "2.5:0,2.6:0.09,7:0"}) {
    EXPECT_THROW(c.setRangeOffsets(table), std::exception) << table;
  }
}

#if defined(HAS_BEAM_CORRECTION_FILTER)
TEST(RayCorrection, EqualToTheBeamCorrectionFilter)
{
  const auto sensorPose =
    mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.1, -0.2, 0.5, 3.0, 0.1, -0.05);
  RayCorrection c;
  c.elevation = DEG2RAD(-0.15);
  c.setRangeOffsets("1:-0.02");

  auto points = mrpt::maps::CGenericPointsMap::Create();
  points->registerField_uint16("ring");
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> u(-50.0F, 50.0F);
  for (int i = 0; i < 1000; i++) {
    points->insertPointFast(u(rng), u(rng), 0.2F * u(rng));
    points->insertPointField_uint16("ring", 0);
  }

  mp2p_icp::metric_map_t reference;
  reference.layers["raw"] =
    std::dynamic_pointer_cast<mrpt::maps::CMetricMap>(points->duplicateGetSmartPtr());
  mp2p_icp_filters::FilterBeamCorrection filter;
  filter.params.pointcloud_layer = "raw";
  filter.params.sensor_pose = sensorPose.asTPose();
  filter.params.beams.resize(1);
  filter.params.beams[0].d_elevation = c.elevation;
  filter.params.beams[0].d_range = 0.02;
  filter.params.beams[0].defined = true;
  filter.filter(reference);
  const auto expected = reference.point_layer("raw");

  mola::applyRayCorrection(*points, sensorPose, c);

  ASSERT_EQ(points->size(), expected->size());
  for (size_t i = 0; i < points->size(); i++) {
    mrpt::math::TPoint3Df a;
    mrpt::math::TPoint3Df b;
    points->getPointFast(i, a.x, a.y, a.z);
    expected->getPointFast(i, b.x, b.y, b.z);
    EXPECT_NEAR((a - b).norm(), 0, 2e-5);
  }
}
#endif

TEST(RayCorrection, RingsAreFound)
{
  const auto sensorPose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.2, 0, 1.0, 0.5, 0.3, 0);
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> azimuth(-M_PI, M_PI);
  std::uniform_real_distribution<double> range(3.0, 40.0);
  std::uniform_real_distribution<double> elevation(DEG2RAD(-22.0), DEG2RAD(22.0));
  for (const int rings : {0, 16, 128}) {
    mrpt::maps::CSimplePointsMap m;
    for (int i = 0; i < 20000; i++) {
      const double a = azimuth(rng);
      const double r = range(rng);
      const double e =
        rings == 0 ? elevation(rng) : DEG2RAD(-22.0 + 44.0 * (i % rings) / (rings - 1));
      m.insertPoint(sensorPose.composePoint(mrpt::math::TPoint3D(
        r * std::cos(e) * std::cos(a), r * std::cos(e) * std::sin(a), r * std::sin(e))));
      if (i == 500) {
        EXPECT_FALSE(mola::hasFixedElevations(m, sensorPose).has_value());
      }
    }
    EXPECT_EQ(mola::hasFixedElevations(m, sensorPose), rings > 0);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
