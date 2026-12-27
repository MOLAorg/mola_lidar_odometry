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
 * @file   RayCorrectionSizer.h
 * @brief  Decides how much of a ray correction to apply, from the bend of the path
 * @author Jose Luis Blanco Claraco
 */
#pragma once

#include <mola_lidar_odometry/BendMeter.h>
#include <mola_lidar_odometry/RayCorrection.h>

#include <string>

namespace mola
{
/** A second opinion on a ray correction, from gravity.
 *
 *  The ground tells the shape of the error in the first meters of path, but not
 *  always how much of it bends the map. The bend itself, against gravity, does, and
 *  has nothing in common with the errors of the former. So this class only decides the
 *  size of the table of ranges (1: as learned; 0: none). Where there is no table, it
 *  decides an elevation, which causes the same bend. Never both: once an elevation is
 *  taken, a table that the ground gives later on does not replace it.
 */
class RayCorrectionSizer
{
public:
  struct Parameters
  {
    double size_sigma = 0.4;        //!< Prior: 1 +- this
    double elevation_sigma = 0.15;  //!< Prior: 0 +- this [deg]
    double max_size = 1.8;
    double max_elevation = 0.3;  //!< [deg]

    /** When the reading of gravity decides on an elevation: with this path, and this
     *  sigma of the bend. It is used if the bend is over these sigmas. */
    double min_path = 25.0;        //!< [m]
    double max_bend_sigma = 0.35;  //!< [deg per 100 m]
    double min_sigmas = 2.5;
    /** An elevation is only taken within the first meters of path. What was walked
     *  before keeps its bend, and the rest of the path is then level with the tilt that
     *  the bend had reached: on a loop, that is worse than a bend that is the same all
     *  along, which closes. So one that turns out to have the wrong sign is dropped, and
     *  not turned around later [m] */
    double last_start = 200.0;

    /** An elevation only makes a bowl of the ground if the axis of the LiDAR is not far
     *  from vertical: least cosine of that angle */
    double min_axis = 0.85;

    /** Largest changes, per meter of path */
    double size_speed = 0.01;
    double elevation_speed = 0.005;  //!< [deg / m]
  };

  RayCorrectionSizer() = default;
  explicit RayCorrectionSizer(const Parameters & p) : params_(p) {}

  /** To be called after each window of the meter.
   *  \param learned The present correction, before apply().
   *  \param confirmed Whether the ground has ever agreed with it. If not, a table is
   *         not made larger: it may be wrong, and something else bends the path.
   *  \param axis Vertical component of the axis of the LiDAR (Z): 1 upright, -1 if it
   *         hangs upside down. Zero for no elevation at all. */
  void update(
    const BendMeter & meter, const RayCorrection & learned, bool confirmed, double axis = 1.0);

  /** The correction to use */
  [[nodiscard]] RayCorrection apply(const RayCorrection & learned) const;

  /** For BendMeter::addPose() */
  [[nodiscard]] static BendMeter::Correction asBendCorrection(
    const RayCorrection & used, double axis = 1.0);

  /** For the logs: what is needed, with sigmas, and what apply() gives */
  [[nodiscard]] std::string asString(const RayCorrection & learned) const;

private:
  [[nodiscard]] bool usesTable(const RayCorrection & learned) const;

  Parameters params_;
  double path_ = 0;
  BendMeter::Reading bend_;
  BendMeter::Reading size_{1.0, params_.size_sigma};
  double applied_size_ = 1.0;
  BendMeter::Reading elevation_{0.0, params_.elevation_sigma};  // [deg]
  double applied_elevation_ = 0;                                // [deg]
  bool decides_elevation_ = false;
  bool elevation_taken_ = false;
  bool elevation_rejected_ = false;  //!< It was taken with the wrong sign
};

}  // namespace mola
