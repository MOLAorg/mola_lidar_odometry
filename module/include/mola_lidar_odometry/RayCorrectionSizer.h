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
 * @brief  Adjusts the size of a ray correction so that the path does not bend
 *         against gravity
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mola_lidar_odometry/BendMeter.h>
#include <mola_lidar_odometry/RayCorrection.h>

#include <optional>
#include <string>

namespace mola
{
/** A second opinion on a ray correction, from gravity.
 *
 *  The ground tells the shape of the error in the first meters of path, but not
 *  always how much of it bends the map. The bend itself, against gravity, does, and
 *  has nothing in common with the errors of the former, but needs 100 to 200 m. So
 *  this class only decides the size of the table of ranges (1: as learned; 0: none).
 *  Where there is no table, it decides an elevation, which causes the same bend.
 *
 *  Both sizes are followed with a filter each: the bend measured on a stretch of
 *  path, with a known correction applied, tells which one would have made it zero,
 *  with the sigma that the scatter between stretches says.
 */
class RayCorrectionSizer
{
public:
  struct Parameters
  {
    /** Bend removed by a table, per meter of its mean offset [deg per 100 m] */
    double bend_per_offset = 24.0;
    /** And added by an elevation [deg per 100 m, per deg]. The real one changes with
     *  the sensor: both are used in a loop, so they only set its speed. */
    double bend_per_elevation = 8.0;

    double size_sigma = 0.3;       //!< Prior: 1 +- this
    double elevation_sigma = 0.1;  //!< Prior: 0 +- this [deg]
    double max_size = 1.5;
    double max_elevation = 0.3;  //!< [deg]
    /** The filters never become more sure than this, to follow changes */
    double min_size_sigma = 0.08;
    double min_elevation_sigma = 0.02;  //!< [deg]
    /** With a sigma under this, an elevation from the ground is not used [deg] */
    double confident_elevation_sigma = 0.045;
    /** An elevation is only taken within the first meters of path. What was walked
     *  before keeps its bend, and the rest of the path is then level with the tilt that
     *  the bend had reached: on a loop, that is worse than a bend that is the same all
     *  along, which closes [m] */
    double last_start = 300.0;
    /** Largest change with each stretch of path */
    double max_size_step = 0.15;
    double max_elevation_step = 0.05;  //!< [deg]
  };

  RayCorrectionSizer() = default;
  explicit RayCorrectionSizer(const Parameters & p) : params_(p) {}

  /** Takes the bend of a stretch of path.
   *  \param learned The correction, before apply(), that was in use on it. */
  void add(const BendMeter::Stretch & s, const RayCorrection & learned);

  /** The correction to use */
  [[nodiscard]] RayCorrection apply(const RayCorrection & learned) const;

  /** For the logs: sizes, their sigmas, and the last bend with its sigma */
  [[nodiscard]] std::string asString() const;

private:
  struct Filter
  {
    double value = 0;
    double sigma = 0;
    double applied = 0;
    void update(double measured, double measuredSigma, double minSigma);
    void moveApplied(double lowest, double highest, double maxStep);
  };
  [[nodiscard]] static double meanOffset(const RayCorrection & c);

  Parameters params_;
  Filter size_{1.0, params_.size_sigma, 1.0};
  Filter elevation_{0.0, params_.elevation_sigma, 0.0};  // [deg]
  bool elevation_taken_ = false;
  // Scatter of the bends of the stretches, from their differences:
  std::optional<double> last_bend_;
  double sum_sqr_ = 0;
  double samples_ = 0;
};

}  // namespace mola
