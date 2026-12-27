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
 * @file   RayCorrectionTracker.cpp
 * @brief  Learns the correction of the ray errors of a LiDAR, and reviews it
 *         all along the recording
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/RayCorrectionTracker.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/format.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <set>

namespace
{
using mola::RayCorrection;
using mola::RayErrorEstimator;

constexpr double BLOCK = RayErrorEstimator::BLOCK_LENGTH;
constexpr std::array<double, 4> SUMMARY_PATHS = {20, 50, 100, 200};  // [m]

/// The same correction, with its table also at the ranges of the estimator.
RayCorrection withKnots(const RayCorrection & c)
{
  std::set<double> ranges(RayErrorEstimator::KNOTS.begin(), RayErrorEstimator::KNOTS.end());
  for (const auto & r : c.range_offsets) {
    ranges.insert(r.range);
  }
  RayCorrection out;
  out.elevation = c.elevation;
  for (const double r : ranges) {
    out.range_offsets.push_back({r, c.rangeOffsetAt(r)});
  }
  return out;
}

std::string asString(const RayCorrection & c)
{
  std::string s = mrpt::format("%.4f ", mrpt::RAD2DEG(c.elevation));
  for (std::size_t i = 0; i + 1 < RayErrorEstimator::KNOTS.size(); i++) {
    s +=
      mrpt::format("%s%.1f", i == 0 ? "" : ",", 1e3 * c.rangeOffsetAt(RayErrorEstimator::KNOTS[i]));
  }
  return s;
}
}  // namespace

namespace mola
{
RayCorrectionTracker::RayCorrectionTracker(const Parameters & p, const RayCorrection & initial)
: params_(p), estimator_(p.estimator), correction_(initial), learned_(!initial.empty())
{
}

std::optional<RayCorrectionTracker::Update> RayCorrectionTracker::addScan(
  const double timestamp, const mrpt::maps::CPointsMap & points,
  const mrpt::poses::CPose3D & vehiclePose, const mrpt::poses::CPose3D & sensorPose,
  const RayCorrection & applied)
{
  const bool stretchEnded = estimator_.addScan(timestamp, points, vehiclePose, sensorPose, applied);

  Update u;
  u.path = estimator_.pathWalked();
  u.before = correction_;
  if (stretchEnded) {
    decide(u);
  } else if (u.path - last_update_path_ > 2 * BLOCK) {
    u.decision = "no_ground";
    fadeIfUnconfirmed();
  } else {
    return {};
  }
  last_update_path_ = u.path;
  u.after = correction_;

  // For the summary:
  if (u.decision == "first" && !first_) {
    first_ = u;
  }
  if (u.decision == "first" || u.decision == "dropped") {
    changes_.push_back(u);
  }
  if (first_ && u.path > first_->path) {
    double change = 0;
    for (const double r : RayErrorEstimator::KNOTS) {
      change =
        std::max(change, std::abs(u.after.rangeOffsetAt(r) - first_->after.rangeOffsetAt(r)));
    }
    const double elevationChange = std::abs(u.after.elevation - first_->after.elevation);
    if (change > largest_range_change_ || elevationChange > largest_elevation_change_) {
      largest_change_path_ = u.path;
    }
    largest_range_change_ = std::max(largest_range_change_, change);
    largest_elevation_change_ = std::max(largest_elevation_change_, elevationChange);
  }
  while (at_.size() < SUMMARY_PATHS.size() && u.path >= SUMMARY_PATHS[at_.size()]) {
    at_.push_back(u);
  }
  last_ = u;
  return u;
}

void RayCorrectionTracker::decide(Update & u)
{
  const std::size_t end = estimator_.blocks();
  const auto blocksOf = [](const double path) {
    return static_cast<std::size_t>(std::lround(path / BLOCK));
  };
  const auto firstOf = [&](const double window) {
    const std::size_t n = blocksOf(window);
    return std::max(first_block_, end > n ? end - n : 0);
  };
  const std::size_t first = firstOf(params_.window);

  // The correction in use against none, with all that was measured after it was
  // taken, which had no part in it:
  if (learned_ && end >= learned_block_ + blocksOf(params_.review)) {
    const std::size_t since = std::max(learned_block_, first);
    u.harm =
      estimator_.logLikelihood({}, since, end) - estimator_.logLikelihood(correction_, since, end);
    contradictions_ = u.harm > params_.min_harm ? contradictions_ + 1 : 0;
    confirmed_ = confirmed_ || u.harm < -params_.min_harm;
    constexpr int MAX_CONTRADICTIONS = 2;
    if (contradictions_ >= MAX_CONTRADICTIONS) {
      correction_ = {};
      learned_ = false;
      contradictions_ = 0;
      first_block_ = since;
      dropped_++;
      u.measured = estimator_.measure(first_block_, end);
      u.path_measured = u.measured.path;
      u.decision = "dropped";
      return;
    }
  }

  u.measured = estimator_.measure(first, end);
  u.path_measured = u.measured.path;
  const bool clear = u.measured.is_clear;
  if (!learned_) {
    if (u.measured.path < params_.min_path) {
      u.decision = "short_path";
    } else if (!clear) {
      u.decision = "not_clear";
    } else if (!halvesAgree(first, end)) {
      u.decision = "halves_disagree";
    } else {
      correction_ = u.measured.correction();
      learned_ = true;
      confirmed_ = true;
      learned_block_ = end;
      u.decision = "first";
    }
    return;
  }
  auto target = u.measured.correction();
  if (!clear) {
    // Unless the near ranges are seen, and say that there is no error, an unclear
    // reading is not a reason to change what is in use:
    const bool fades = fadeIfUnconfirmed();
    if (!u.measured.is_none) {
      u.decision = fades ? "unconfirmed" : "not_clear";
      return;
    }
    // And they say nothing of the elevation:
    target.elevation = correction_.elevation;
  }
  follow(target);
  u.decision = "follow";
}

bool RayCorrectionTracker::fadeIfUnconfirmed()
{
  // Each meter once, and not the first ones:
  const double fades =
    estimator_.pathWalked() - std::max(last_update_path_, params_.unconfirmed_path);
  if (!learned_ || confirmed_ || fades <= 0) {
    return false;
  }
  const double left = std::pow(1.0 - params_.fading, fades / BLOCK);
  for (auto & r : correction_.range_offsets) {
    r.offset *= left;
  }
  correction_.elevation *= left;
  return true;
}

bool RayCorrectionTracker::halvesAgree(const std::size_t first, const std::size_t end) const
{
  constexpr std::size_t HALVES = 2;
  const auto a = estimator_.measure(first, end, HALVES).best;
  const auto b = estimator_.measure(first + 1, end, HALVES).best;
  // Each half, with its own answer and with that of the other:
  const double lossOfA = estimator_.logLikelihood(a, first, end, HALVES) -
                         estimator_.logLikelihood(b, first, end, HALVES);
  const double lossOfB = estimator_.logLikelihood(b, first + 1, end, HALVES) -
                         estimator_.logLikelihood(a, first + 1, end, HALVES);
  return std::max(lossOfA, lossOfB) < params_.max_disagreement;
}

void RayCorrectionTracker::follow(const RayCorrection & target)
{
  const double maxRange = params_.max_range_change * BLOCK;
  const double maxElevation = mrpt::DEG2RAD(params_.max_elevation_change) * BLOCK;
  auto next = withKnots(correction_);
  for (auto & r : next.range_offsets) {
    r.offset += std::clamp(target.rangeOffsetAt(r.range) - r.offset, -maxRange, maxRange);
  }
  next.elevation +=
    std::clamp(target.elevation - correction_.elevation, -maxElevation, maxElevation);
  correction_ = next;
}

std::string RayCorrectionTracker::logHeader()
{
  return "# path_m path_measured_m pairs decision before_elevation_deg before_offsets_mm "
         "after_elevation_deg after_offsets_mm harm measured_form measured_elevation_deg sigma_deg "
         "measured_offsets_mm sigmas_mm\n";
}

std::string RayCorrectionTracker::logLine(const Update & u)
{
  const auto & m = u.measured;
  std::string ranges;
  std::string sigmas;
  for (std::size_t i = 0; i < m.range_errors.size(); i++) {
    ranges += mrpt::format("%s%.1f", i == 0 ? "" : ",", 1e3 * m.range_errors[i]);
    sigmas += mrpt::format("%s%.1f", i == 0 ? "" : ",", 1e3 * m.range_sigmas[i]);
  }
  return mrpt::format(
    "%.1f %.0f %zu %s %s %s %.1f %s %.4f %.4f %s %s\n", u.path, u.path_measured, m.pairs,
    u.decision.c_str(), asString(u.before).c_str(), asString(u.after).c_str(), u.harm,
    m.is_clear ? "range" : "none", -mrpt::RAD2DEG(m.elevation_error),
    mrpt::RAD2DEG(m.elevation_sigma), ranges.empty() ? "-" : ranges.c_str(),
    sigmas.empty() ? "-" : sigmas.c_str());
}

std::vector<std::string> RayCorrectionTracker::summary() const
{
  std::vector<std::string> out;
  const auto add = [&out](const std::string & name, const Update & u) {
    out.push_back(mrpt::format(
      "%s path_m=%.0f decision=%s applied=[%s] %s", name.c_str(), u.path, u.decision.c_str(),
      asString(u.after).c_str(), u.measured.asString().c_str()));
  };
  for (std::size_t i = 0; i < at_.size(); i++) {
    add(mrpt::format("at_%.0f", SUMMARY_PATHS[i]), at_[i]);
  }
  if (first_) {
    add("first", *first_);
  }
  for (const auto & u : changes_) {
    add("change", u);
  }
  if (last_) {
    add("last", *last_);
  }
  out.push_back(mrpt::format(
    "largest_change_from_first range_mm=%.1f elevation_deg=%.4f path_m=%.0f dropped=%zu",
    1e3 * largest_range_change_, mrpt::RAD2DEG(largest_elevation_change_), largest_change_path_,
    dropped_));
  return out;
}

}  // namespace mola
