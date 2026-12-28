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
 * @file   SensorLabelCache.h
 * @brief  Per-label cache of the input roles of a sensor label
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mutex>
#include <optional>
#include <regex>
#include <string>
#include <unordered_map>
#include <vector>

namespace mola
{
/** Tells which inputs an observation's sensor label matches, and remembers the
 *  answer per label.
 *
 *  onNewObservation() must classify every reading, including a kHz IMU, so
 *  matching the label against the IMU, attitude-IMU, GNSS and LiDAR regexes
 *  again for every reading is wasted work: a sensor label does not change.
 *  The patterns are set once at initialize(), so a lookup only hashes the label
 *  the first time and returns the cached roles afterwards.
 *
 *  The exact-match roles (de-skew odometry and global-search odometry) compare
 *  the label directly, without a regex.
 */
class SensorLabelCache
{
public:
  struct Roles
  {
    bool lidar = false;
    bool imu = false;
    bool attitude_imu = false;
    bool gnss = false;
    bool deskew_odometry = false;
    bool global_search_odometry = false;
  };

  struct Patterns
  {
    std::vector<std::regex> lidar;
    std::optional<std::regex> imu;
    std::optional<std::regex> attitude_imu;
    std::optional<std::regex> gnss;
    std::optional<std::string> deskew_odometry;
    std::string global_search_odometry;
    bool global_search_enabled = false;
  };

  /// Sets the patterns and drops every cached classification. Call it before
  /// observations are processed, or again whenever the patterns change.
  void configure(Patterns patterns)
  {
    std::lock_guard<std::mutex> lck(mtx_);
    patterns_ = std::move(patterns);
    cache_.clear();
  }

  /// The roles of \a sensor_label, matching it the first time and returning
  /// the cached answer afterwards.
  [[nodiscard]] Roles roles(const std::string & sensor_label)
  {
    std::lock_guard<std::mutex> lck(mtx_);

    if (const auto it = cache_.find(sensor_label); it != cache_.end()) {
      return it->second;
    }

    Roles r;
    r.imu = patterns_.imu && std::regex_match(sensor_label, *patterns_.imu);
    r.attitude_imu =
      patterns_.attitude_imu && std::regex_match(sensor_label, *patterns_.attitude_imu);
    r.gnss = patterns_.gnss && std::regex_match(sensor_label, *patterns_.gnss);
    r.deskew_odometry = patterns_.deskew_odometry && sensor_label == *patterns_.deskew_odometry;
    r.global_search_odometry = patterns_.global_search_enabled &&
                               !patterns_.global_search_odometry.empty() &&
                               sensor_label == patterns_.global_search_odometry;
    for (const auto & re : patterns_.lidar) {
      if (std::regex_match(sensor_label, re)) {
        r.lidar = true;
        break;
      }
    }

    cache_.emplace(sensor_label, r);
    return r;
  }

private:
  Patterns patterns_;
  std::unordered_map<std::string, Roles> cache_;
  std::mutex mtx_;
};
}  // namespace mola
