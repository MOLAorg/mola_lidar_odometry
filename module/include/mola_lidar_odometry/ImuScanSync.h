/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 Closed-source licenses available upon request, for this odometry package
 alone or in combination with the complete SLAM system.
*/

/**
 * @file   ImuScanSync.h
 * @brief  Timestamp-based synchronization between the LiDAR and IMU inputs
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CObservationIMU.h>

#include <algorithm>
#include <limits>
#include <map>
#include <optional>
#include <vector>

namespace mola
{
/** Holds IMU observations until the LiDAR scan that needs them is processed.
 *
 *  Which samples a scan gets is decided by their timestamps alone, so it does
 *  not matter on which thread, or in which order, the samples were delivered.
 *
 * \ingroup mola_lidar_odometry_grp
 */
class PendingImuBuffer
{
public:
  PendingImuBuffer() = default;

  /** Stores one observation, then drops everything older than `maxAge` seconds
   *  relative to the newest sample held.
   *  A multimap, so that two readings sharing a timestamp are both kept: which
   *  of them is "the" reading for that instant is undecidable, and dropping one
   *  would silently discard data the previous code did use.
   *
   *  A reading that is not newer than what has already been consumed is
   *  discarded: the pipeline has moved past that instant, so feeding it now
   *  would apply IMU data out of chronological order. \return whether it was
   *  stored. */
  bool add(double timestamp, const mrpt::obs::CObservationIMU::ConstPtr & imu, double maxAge)
  {
    if (timestamp <= consumed_up_to_) {
      return false;
    }

    samples_.emplace(timestamp, imu);

    const double oldestToKeep = samples_.rbegin()->first - maxAge;
    samples_.erase(samples_.begin(), samples_.lower_bound(oldestToKeep));
    return true;
  }

  /** Removes and returns every sample with a timestamp not newer than
   *  `upToTime`, in timestamp order. Everything up to `upToTime` counts as
   *  consumed afterwards, including samples that arrive later (see add()). */
  std::vector<mrpt::obs::CObservationIMU::ConstPtr> take_up_to(double upToTime)
  {
    const auto itEnd = samples_.upper_bound(upToTime);

    std::vector<mrpt::obs::CObservationIMU::ConstPtr> ret;
    ret.reserve(static_cast<std::size_t>(std::distance(samples_.begin(), itEnd)));
    for (auto it = samples_.begin(); it != itEnd; ++it) {
      ret.push_back(it->second);
    }
    samples_.erase(samples_.begin(), itEnd);

    consumed_up_to_ = std::max(consumed_up_to_, upToTime);
    return ret;
  }

  void clear()
  {
    samples_.clear();
    consumed_up_to_ = -std::numeric_limits<double>::infinity();
  }

  std::size_t size() const { return samples_.size(); }

private:
  std::multimap<double /*timestamp*/, mrpt::obs::CObservationIMU::ConstPtr> samples_;

  /// Newest instant already handed out by take_up_to().
  double consumed_up_to_ = -std::numeric_limits<double>::infinity();
};

/** Holds LiDAR scans back until the IMU covering their whole time span has been
 *  received, so a scan always runs against a fixed set of IMU samples.
 *
 *  Pure timestamp bookkeeping: no threads, no locks, no clocks.
 *
 * \ingroup mola_lidar_odometry_grp
 */
class ScanImuWaitList
{
public:
  ScanImuWaitList() = default;

  struct Entry
  {
    mrpt::obs::CObservation::ConstPtr obs;
    /// Sensor time [s] up to which this scan needs IMU data, i.e. its estimated
    /// end of sweep. Frozen when the scan enters the list, so release and
    /// consumption always agree on the same window.
    double imu_coverage_end_time = 0;
  };

  void add(double scanTimestamp, const Entry & e) { list_.emplace(scanTimestamp, e); }

  /** Tolerance [s] when comparing the newest IMU time with a coverage end.
   *  The coverage end (scan stamp plus estimated period, as doubles) may land a
   *  few ulps past the IMU reading meant to close it, e.g. the one stamped at
   *  the next scan's start. Above the rounding of sensor times as doubles
   *  (sub-microsecond even for UNIX epoch stamps), below any IMU period. */
  static constexpr double COVERAGE_STAMP_TOLERANCE = 1e-5;

  /** Removes and returns, in timestamp order, every scan whose IMU window is
   *  already covered by data received up to `latestImuTime`, within
   *  COVERAGE_STAMP_TOLERANCE. */
  std::vector<Entry> take_ready(double latestImuTime)
  {
    std::vector<Entry> ret;
    for (auto it = list_.begin(); it != list_.end();) {
      if (latestImuTime + COVERAGE_STAMP_TOLERANCE < it->second.imu_coverage_end_time) {
        // Scans must reach the worker in timestamp order, so a later scan
        // waits for this one even if its own span is already covered (with
        // several LiDARs, each has its own coverage end).
        break;
      }
      ret.push_back(it->second);
      it = list_.erase(it);
    }
    return ret;
  }

  /** Drops the oldest scans until at most `maxSize` remain.
   *  \return How many were dropped. */
  std::size_t trim_to(std::size_t maxSize)
  {
    std::size_t dropped = 0;
    while (list_.size() > maxSize) {
      list_.erase(list_.begin());
      dropped++;
    }
    return dropped;
  }

  std::size_t size() const { return list_.size(); }

  /** Coverage end time of the oldest waiting scan, the next one take_ready()
   *  releases, or nothing if the list is empty. */
  std::optional<double> front_coverage_end_time() const
  {
    if (list_.empty()) {
      return {};
    }
    return list_.begin()->second.imu_coverage_end_time;
  }

private:
  std::multimap<double /*scan timestamp*/, Entry> list_;
};

/** Coverage time up to which waiting scans may be released.
 *
 *  Normally that is how far IMU data has been received, so a scan runs only
 *  once every sample it will consume exists. If the IMU stops, that time stops
 *  advancing and the scans behind it would wait for good, so the wait is
 *  bounded: `maxWaitTime` seconds after a scan's coverage end has passed in
 *  *sensor* time, the scan is released with whatever IMU data did arrive.
 *
 *  \param latestImuTime Newest IMU timestamp received [s].
 *  \param latestObsTime Newest timestamp received on any input [s], i.e. "now"
 *         in sensor time.
 *  \param maxWaitTime Bound on the wait [s]; 0 disables it (wait forever).
 *
 *  Deliberately a function of timestamps only: using the wall clock here would
 *  make the released set depend on machine load, which is what the whole
 *  timestamp-driven synchronization exists to avoid.
 *
 * \ingroup mola_lidar_odometry_grp
 */
inline double imu_scan_release_time(double latestImuTime, double latestObsTime, double maxWaitTime)
{
  if (maxWaitTime <= 0) {
    return latestImuTime;
  }
  return std::max(latestImuTime, latestObsTime - maxWaitTime);
}

}  // namespace mola
