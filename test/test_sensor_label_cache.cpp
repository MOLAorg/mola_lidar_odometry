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
 * @file   test_sensor_label_cache.cpp
 * @brief  A sensor label must be classified once and answer the same way
 *         afterwards, and configuring the cache must replace the patterns.
 * @author Jose Luis Blanco Claraco
 */

#include <gtest/gtest.h>
#include <mola_lidar_odometry/SensorLabelCache.h>

namespace
{
mola::SensorLabelCache::Patterns makePatterns()
{
  mola::SensorLabelCache::Patterns p;
  p.lidar = {std::regex("lidar"), std::regex("^/os1/points$")};
  p.imu = std::regex("imu");
  p.attitude_imu = std::regex("imu_attitude");
  p.gnss = std::regex("gnss|gps");
  p.deskew_odometry = "odom_wheels";
  p.global_search_odometry = "global_odom";
  p.global_search_enabled = true;
  return p;
}
}  // namespace

TEST(SensorLabelCache, ClassifiesEachInputRole)
{
  mola::SensorLabelCache cache;
  cache.configure(makePatterns());

  {
    const auto r = cache.roles("imu");
    EXPECT_TRUE(r.imu);
    EXPECT_FALSE(r.attitude_imu);
    EXPECT_FALSE(r.lidar);
    EXPECT_FALSE(r.gnss);
  }
  {
    const auto r = cache.roles("imu_attitude");
    EXPECT_FALSE(r.imu);
    EXPECT_TRUE(r.attitude_imu);
    EXPECT_FALSE(r.lidar);
  }
  {
    const auto r = cache.roles("lidar");
    EXPECT_TRUE(r.lidar);
    EXPECT_FALSE(r.imu);
  }
  {
    const auto r = cache.roles("/os1/points");
    EXPECT_TRUE(r.lidar);
  }
  {
    const auto r = cache.roles("gnss");
    EXPECT_TRUE(r.gnss);
    EXPECT_FALSE(r.lidar);
  }
  {
    const auto r = cache.roles("odom_wheels");
    EXPECT_TRUE(r.deskew_odometry);
    EXPECT_FALSE(r.global_search_odometry);
    EXPECT_FALSE(r.lidar);
  }
  {
    const auto r = cache.roles("global_odom");
    EXPECT_TRUE(r.global_search_odometry);
    EXPECT_FALSE(r.deskew_odometry);
  }
  {
    // Not a full match of any pattern (a regex labels whole):
    const auto r = cache.roles("lidar_2");
    EXPECT_FALSE(r.lidar);
    EXPECT_FALSE(r.imu);
    EXPECT_FALSE(r.gnss);
    EXPECT_FALSE(r.deskew_odometry);
    EXPECT_FALSE(r.global_search_odometry);
  }
}

TEST(SensorLabelCache, CachedRolesMatchTheFirstLookup)
{
  mola::SensorLabelCache cache;
  cache.configure(makePatterns());

  const auto first = cache.roles("imu_attitude");
  for (int i = 0; i < 5; i++) {
    const auto again = cache.roles("imu_attitude");
    EXPECT_EQ(first.imu, again.imu);
    EXPECT_EQ(first.attitude_imu, again.attitude_imu);
    EXPECT_EQ(first.lidar, again.lidar);
    EXPECT_EQ(first.gnss, again.gnss);
    EXPECT_EQ(first.deskew_odometry, again.deskew_odometry);
    EXPECT_EQ(first.global_search_odometry, again.global_search_odometry);
  }
}

TEST(SensorLabelCache, ReconfigureReplacesPatternsAndCache)
{
  mola::SensorLabelCache cache;
  mola::SensorLabelCache::Patterns first;
  first.lidar = {std::regex("lidar")};
  cache.configure(first);
  EXPECT_TRUE(cache.roles("lidar").lidar);
  EXPECT_FALSE(cache.roles("other").lidar);

  mola::SensorLabelCache::Patterns second;
  second.lidar = {std::regex("other")};
  cache.configure(second);
  EXPECT_FALSE(cache.roles("lidar").lidar);
  EXPECT_TRUE(cache.roles("other").lidar);
}

TEST(SensorLabelCache, GlobalSearchOdometryIsSwitchable)
{
  mola::SensorLabelCache cache;
  auto patterns = makePatterns();
  patterns.global_search_enabled = false;
  cache.configure(patterns);
  EXPECT_FALSE(cache.roles("global_odom").global_search_odometry);

  patterns.global_search_enabled = true;
  patterns.global_search_odometry.clear();
  cache.configure(patterns);
  EXPECT_FALSE(cache.roles("global_odom").global_search_odometry);
}
