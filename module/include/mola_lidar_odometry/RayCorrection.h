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
 * @file   RayCorrection.h
 * @brief  Correction of the points of a LiDAR along and across their rays
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mrpt/maps/CPointsMap.h>
#include <mrpt/poses/CPose3D.h>

#include <optional>
#include <string>
#include <vector>

namespace mola
{
/** The error of a LiDAR that is common to all its beams: ranges that are too
 *  long or too short depending on the range, and an offset of the elevation. */
struct RayCorrection
{
  struct RangeOffset
  {
    double range = 0;   //!< As measured [m]
    double offset = 0;  //!< Measured minus true [m]
  };

  /** Sorted by range. In between, the offset is interpolated; before the first
   *  one and after the last one, theirs is used. Empty: no correction. */
  std::vector<RangeOffset> range_offsets;

  /** To be added to the measured elevation [rad]. */
  double elevation = 0;

  [[nodiscard]] bool empty() const;

  /** Offset at a given range [m] */
  [[nodiscard]] double rangeOffsetAt(double range) const;

  /** The measured range that is corrected to a given one [m] */
  [[nodiscard]] double measuredRange(double corrected) const;

  /** Reads `range_offsets` from "range:offset" pairs in meters, e.g.
   *  "2.5:0.04, 5:0.02, 7:0". The ranges must increase, and the offsets may not grow
   *  by more than half as much.
   *  \throw std::exception on malformed text. */
  void setRangeOffsets(const std::string & text);

  [[nodiscard]] std::string rangeOffsetsAsString() const;
};

/** Whether the rays of a raw scan have a fixed set of elevations, as in a LiDAR with
 *  rings. Without them, an offset common to all the elevations is not an error to
 *  expect.
 *  \param sensorPose That of the sensor in the frame of the points.
 *  \return Nothing if there are too few points to tell. */
[[nodiscard]] std::optional<bool> hasFixedElevations(
  const mrpt::maps::CPointsMap & rawPoints, const mrpt::poses::CPose3D & sensorPose);

/** The point as measured, from one already corrected, both in the sensor frame. */
[[nodiscard]] mrpt::math::TPoint3D undoRayCorrection(
  const mrpt::math::TPoint3D & corrected, const RayCorrection & correction);

/** Applies a correction, in place, to points given in any frame.
 *  \param sensorPose That of the sensor in the frame of the points.
 *  Null points, the mark of invalid returns, are left as they are. */
void applyRayCorrection(
  mrpt::maps::CPointsMap & points, const mrpt::poses::CPose3D & sensorPose,
  const RayCorrection & correction);

}  // namespace mola
