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
 * @file   MapFrameRelevel.cpp
 * @brief  Re-expresses map-frame data in a new reference frame
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/MapFrameRelevel.h>
#include <mp2p_icp/MetricMapMergeCapable.h>
#include <mrpt/maps/CPointsMap.h>

namespace mola
{
namespace
{
/// Whether transform_to_new_map_frame() can change the frame of this layer.
bool layer_can_change_frame(const mrpt::maps::CMetricMap::Ptr & layer)
{
  return std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(layer) ||
         std::dynamic_pointer_cast<mp2p_icp::MetricMapMergeCapable>(layer);
}
}  // namespace

void transform_to_new_map_frame(
  mrpt::poses::CPose3DInterpolator & trajectory, const mrpt::poses::CPose3D & b)
{
  for (auto & [t, p] : trajectory) {
    p = (b + mrpt::poses::CPose3D(p)).asTPose();
  }
}

void transform_to_new_map_frame(mrpt::maps::CSimpleMap & sm, const mrpt::poses::CPose3D & b)
{
  for (auto & [pose, sf, twist] : sm) {
    // Transforms both the mean and the covariance:
    pose->changeCoordinatesReference(b);
    // `twist` is in the vehicle frame, hence invariant: left as is.
  }
}

void transform_to_new_map_frame(mp2p_icp::metric_map_t & m, const mrpt::poses::CPose3D & b)
{
  ASSERTMSG_(
    !m.georeferencing.has_value(),
    "Cannot change the map frame of a geo-referenced map: the georeferencing "
    "transform would no longer describe it.");

  // Only generic layers are used by the odometry; refuse silently dropping
  // anything else:
  ASSERTMSG_(
    m.lines.empty() && m.planes.empty(),
    "Cannot change the map frame of a map holding lines or planes.");

  // Check every layer before touching any of them: failing half-way would
  // leave the map in a mixture of two reference frames.
  for (const auto & [name, layer] : m.layers) {
    if (!layer_can_change_frame(layer)) {
      THROW_EXCEPTION_FMT(
        "Map layer '%s' (class '%s') does not support changing its reference frame.", name.c_str(),
        layer->GetRuntimeClass()->className);
    }
  }

  for (auto & [name, layer] : m.layers) {
    // The interface first: a class that derives from both a points map and
    // MetricMapMergeCapable can implement the frame change there (e.g. a
    // points map with its own spatial index).
    if (auto mrg = std::dynamic_pointer_cast<mp2p_icp::MetricMapMergeCapable>(layer); mrg) {
      mrg->transform_map_left_multiply(b);
      continue;
    }
    if (auto pts = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(layer); pts) {
      pts->changeCoordinatesReference(b);
      continue;
    }
    THROW_EXCEPTION_FMT(
      "Map layer '%s' (class '%s') does not support changing its reference frame.", name.c_str(),
      layer->GetRuntimeClass()->className);
  }
}

bool can_transform_to_new_map_frame(const mp2p_icp::metric_map_t & m)
{
  if (m.georeferencing.has_value() || !m.lines.empty() || !m.planes.empty()) {
    return false;
  }
  for (const auto & [name, layer] : m.layers) {
    if (!layer_can_change_frame(layer)) {
      return false;
    }
  }
  return true;
}

}  // namespace mola
