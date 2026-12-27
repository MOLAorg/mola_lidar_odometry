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
 * @file   RayCorrectionTracker.h
 * @brief  Learns the correction of the ray errors of a LiDAR, and reviews it
 *         all along the recording
 * @author Jose Luis Blanco Claraco
 */

#pragma once

#include <mola_lidar_odometry/RayErrorEstimator.h>

#include <cstddef>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

namespace mola
{
/** Decides which correction to apply from the measurements of a
 *  RayErrorEstimator. These are always of the raw error, so a wrong correction
 *  in use does not confirm itself.
 *
 *  - The first value is taken as soon as it is clear, if the two halves of the
 *    stretches it comes from agree. Until then, nothing (or the initial value)
 *    is applied.
 *  - From then on, the correction follows the measurement of the last
 *    `window` meters, with a limit per meter of path. If they say clearly that
 *    there is no error, it goes to zero in the same way.
 *  - All that was measured after the first value was taken is a test of it: if it
 *    says, twice in a row and with at least `review` meters, that the correction in
 *    use does more harm than none, it is dropped at once, and learned again from
 *    those meters.
 */
class RayCorrectionTracker
{
public:
  struct Parameters
  {
    double min_path = 10.0;  //!< With readings, for the first value [m]
    double window = 200.0;   //!< [m]
    /** The same if the near ranges are not seen: an elevation is harder to measure,
     *  and does not depend on the ground [m] */
    double window_elevation = 1000.0;
    double review = 20.0;                 //!< [m]
    double max_range_change = 0.002;      //!< Per meter of path
    double max_elevation_change = 0.008;  //!< [deg] per meter of path
    /** Differences of the logarithm of the likelihood: between the halves of the
     *  first measurement, and to drop a correction */
    double max_disagreement = 8.0;
    double min_harm = 5.0;
    /** An initial value that no reading has ever confirmed fades to zero: the part
     *  of it that is lost with each stretch of path, after `unconfirmed_path` */
    double fading = 0.05;
    double unconfirmed_path = 50.0;  //!< [m]
    RayErrorEstimator::Parameters estimator;
  };

  /** What was decided at each stretch of path */
  struct Update
  {
    double path = 0;           //!< Walked so far [m]
    double path_measured = 0;  //!< Of it, with readings used in this decision [m]
    /** "first", "follow", "new_form" (it follows another error than before),
     *  "dropped", or why nothing was changed */
    std::string decision;
    /** How much more likely is what was measured since the correction was taken
     *  without any correction than with the one in use (logarithm): negative if it
     *  is right */
    double harm = 0;
    RayCorrection before;
    RayCorrection after;
    RayErrorEstimator::Estimate measured;
  };

  RayCorrectionTracker() = default;

  /** \param initial The correction to start with, taken as already learned
   *         if it is not empty. */
  RayCorrectionTracker(const Parameters & p, const RayCorrection & initial);

  /** Adds a scan: see RayErrorEstimator::addScan(). `applied` is the correction
   *  that its points have.
   *  \return The decision taken, if a stretch of path ended. */
  std::optional<Update> addScan(
    double timestamp, const mrpt::maps::CPointsMap & points,
    const mrpt::poses::CPose3D & vehiclePose, const mrpt::poses::CPose3D & sensorPose,
    const RayCorrection & applied);

  /** The correction to apply */
  [[nodiscard]] const RayCorrection & correction() const { return correction_; }

  /** Whether some reading has agreed with a correction */
  [[nodiscard]] bool isConfirmed() const { return confirmed_; }

  /** See RayErrorEstimator::forgetScans() */
  void forgetScans() { estimator_.forgetScans(); }

  /** One line per datum, for the run totals: the correction at some lengths of
   *  path, the first, each change of its form, the last, and the largest change. */
  [[nodiscard]] std::vector<std::string> summary() const;

  /** A text file with one row per decision. All values are in the terms of
   *  RayCorrection: elevations to be added [deg], and range offsets (measured
   *  minus true) [mm] at RayErrorEstimator::KNOTS but the last. Columns:
   *  path walked; path with readings behind this decision; pairs of scans in it;
   *  decision (see Update); elevation and offsets before; and after; harm (see
   *  Update); form measured; elevation measured and its sigma; offsets measured and
   *  their sigmas. */
  static std::string logHeader();
  static std::string logLine(const Update & u);

private:
  /// Sets the decision and the correction in `u`.
  void decide(Update & u);
  [[nodiscard]] bool halvesAgree(std::size_t first, std::size_t end) const;
  void follow(const RayCorrection & target);

  Parameters params_;
  RayErrorEstimator estimator_;
  RayCorrection correction_;
  bool learned_ = false;
  bool confirmed_ = false;  //!< By readings, those it comes from or later ones
  RayErrorEstimator::Form form_ = RayErrorEstimator::Form::None;  //!< That is followed
  std::size_t first_block_ = 0;                                   //!< Of the measurements in use
  std::size_t learned_block_ = 0;                                 //!< When the correction was taken
  int contradictions_ = 0;
  double last_update_path_ = 0;

  std::optional<Update> first_;
  std::optional<Update> last_;
  std::vector<Update> forms_;  //!< Each change of the form of the correction
  std::vector<Update> at_;     //!< At the lengths of the summary
  double largest_range_change_ = 0;
  double largest_elevation_change_ = 0;
  double largest_change_path_ = 0;
  std::size_t dropped_ = 0;
};

}  // namespace mola
