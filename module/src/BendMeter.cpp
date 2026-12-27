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
 * @file   BendMeter.cpp
 * @brief  Measures how fast the registered path tilts, against gravity
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/BendMeter.h>
#include <mrpt/core/bits_math.h>

#include <algorithm>
#include <cmath>

namespace
{
constexpr double MAX_POSE_GAP = 0.5;   // [s]
constexpr double MAX_FORCE_GAP = 0.1;  // [s]
constexpr double MAX_HISTORY = 60.0;   // [s]
constexpr int TILT = 0;
constexpr int BEND = 2;
constexpr int PER_ELEVATION = 3;
constexpr int PER_OFFSET = 4;
constexpr int BODY = 5;

/// Index of the first element at or after a time
template <class SAMPLES>
std::size_t firstSince(const SAMPLES & samples, const double t)
{
  const auto it = std::lower_bound(
    samples.begin(), samples.end(), t, [](const auto & s, double v) { return s.stamp < v; });
  return static_cast<std::size_t>(it - samples.begin());
}

/// Index of the first element after a time
template <class SAMPLES>
std::size_t firstAfter(const SAMPLES & samples, const double t)
{
  const auto it = std::upper_bound(
    samples.begin(), samples.end(), t, [](double v, const auto & s) { return v < s.stamp; });
  return static_cast<std::size_t>(it - samples.begin());
}

/// A state divided by another one, with the errors of both
mola::BendMeter::Reading ratio(
  const double a, const double b, const double varA, const double varB, const double covAB)
{
  // The sign of the gains is known:
  const double den = std::max(b, 1.0);
  const double r = a / den;
  const double var = (varA - 2.0 * r * covAB + r * r * varB) / (den * den);
  return {r, std::sqrt(std::max(var, 0.0))};
}
}  // namespace

namespace mola
{
BendMeter::BendMeter(const Parameters & p) : params_(p)
{
  x_[PER_ELEVATION] = p.bend_per_elevation;
  x_[PER_OFFSET] = p.bend_per_offset;
  cov_(BEND, BEND) = mrpt::square(p.bend_sigma);
  cov_(PER_ELEVATION, PER_ELEVATION) = mrpt::square(p.bend_per_elevation_sigma);
  cov_(PER_OFFSET, PER_OFFSET) = mrpt::square(p.bend_per_offset_sigma);
  cov_.bottomRightCorner<2, 2>().diagonal().setConstant(mrpt::square(p.body_sigma));
  noise_var_ = mrpt::square(p.initial_noise);
  noise_samples_ = 5.0;
  breakPath();
}

void BendMeter::addSpecificForce(
  const double stamp, const Eigen::Vector3d & f, const Eigen::Vector3d & position)
{
  if (!f.allFinite() || (!forces_.empty() && stamp <= forces_.back().stamp)) {
    return;
  }
  imu_position_ = position;
  forces_.push_back({stamp, f});
  // More than what a window needs, if no pose comes:
  const double maxAge = 5.0 * params_.window;
  while (forces_.front().stamp < stamp - maxAge) {
    forces_.pop_front();
  }
}

bool BendMeter::addPose(
  const double stamp, const mrpt::poses::CPose3D & pose, const Correction & inUse)
{
  if (!poses_.empty() && stamp <= poses_.back().stamp) {
    return false;
  }
  Pose p;
  p.stamp = stamp;
  p.q = Eigen::Quaterniond(pose.getRotationMatrix().asEigen());
  p.p = Eigen::Vector3d(pose.x(), pose.y(), pose.z());
  p.correction = inUse;
  p.old_ground = isOldGround(p.p.head<2>());
  if (poses_.empty()) {
    next_center_ = stamp + 0.5 * params_.window;
  }
  poses_.push_back(p);

  const double from = next_center_ - 0.5 * params_.window;
  const double to = next_center_ + 0.5 * params_.window;
  if (stamp < to || forces_.empty() || forces_.back().stamp < to) {
    // Wait for the inertial readings, but not forever:
    if (stamp > to + params_.window) {
      breakPath();
    }
    return false;
  }
  const double center = next_center_;
  next_center_ += 0.5 * params_.window;

  bool used = false;
  if (!hasGaps(from, to)) {
    const Eigen::Vector3d up = meanUp(center);
    const Eigen::Vector2d tilt =
      -Eigen::Vector2d(mrpt::RAD2DEG(up.x() / up.z()), mrpt::RAD2DEG(up.y() / up.z()));
    if (up.z() > 0 && tilt.allFinite()) {
      if (last_center_) {
        predict(*last_center_, center);
      } else {
        x_.segment<2>(TILT) = tilt;
      }
      const auto & mid = poses_[std::min(firstSince(poses_, center), poses_.size() - 1)];
      const Eigen::Vector3d ahead = mid.q * Eigen::Vector3d::UnitX();
      correct(tilt, std::atan2(ahead.y(), ahead.x()));
      last_center_ = center;
      used = true;
    }
  }

  // After a long time without any usable window, go on without it, so the poses since
  // the last one do not pile up:
  if (!used && last_center_ && center - *last_center_ > MAX_HISTORY) {
    predict(*last_center_, center);
    last_center_ = center;
  }

  const double oldest = std::min(last_center_.value_or(from), next_center_ - 0.5 * params_.window);
  while (poses_.size() > 2 && poses_[1].stamp < oldest) {
    poses_.pop_front();
  }
  while (forces_.size() > 2 && forces_[1].stamp < oldest) {
    forces_.pop_front();
  }
  return used;
}

bool BendMeter::isOldGround(const Eigen::Vector2d & p)
{
  constexpr double STEP = 1.0;             // [m]
  constexpr double RADIUS = 8.0;           // [m]
  constexpr double MIN_PATH_SINCE = 40.0;  // [m]
  if (!walked_.empty()) {
    const double step = (p - walked_.back().p).norm();
    if (step < STEP) {
      return !poses_.empty() && poses_.back().old_ground;
    }
    walked_path_ += step;
  }
  walked_.push_back({p, walked_path_});
  return std::any_of(walked_.begin(), walked_.end(), [&](const Place & w) {
    return w.path < walked_path_ - MIN_PATH_SINCE && (w.p - p).squaredNorm() < RADIUS * RADIUS;
  });
}

bool BendMeter::hasGaps(const double from, const double to) const
{
  const auto check = [&](const auto & samples, const double maxGap) {
    if (samples.empty() || samples.front().stamp > from + maxGap) {
      return true;
    }
    const std::size_t end = std::min(firstSince(samples, to) + 1, samples.size());
    // Also the interval that goes on at the start of the window:
    for (std::size_t i = std::max<std::size_t>(firstAfter(samples, from), 1); i < end; i++) {
      if (samples[i].stamp - samples[i - 1].stamp > maxGap) {
        return true;
      }
    }
    return false;
  };
  return check(forces_, MAX_FORCE_GAP) || check(poses_, MAX_POSE_GAP);
}

Eigen::Vector3d BendMeter::meanUp(const double center) const
{
  // Weights w(t), of integral one, that are zero at both ends, as their slope. So the mean of
  // the acceleration is the integral of w''(t) p(t), without velocities:
  const double half = 0.5 * params_.window;
  const double k = M_PI / half;
  const auto weight = [&](const double t) { return (1.0 + std::cos(k * t)) / (2.0 * half); };
  const auto weight2 = [&](const double t) { return -k * k * std::cos(k * t) / (2.0 * half); };

  std::size_t next = 1;
  const auto interpolate = [&](const double t, Eigen::Quaterniond & q, Eigen::Vector3d & p) {
    while (next + 1 < poses_.size() && poses_[next].stamp < t) {
      next++;
    }
    const auto & a = poses_[next - 1];
    const auto & b = poses_[next];
    const double r = std::clamp((t - a.stamp) / (b.stamp - a.stamp), 0.0, 1.0);
    q = a.q.slerp(r, b.q);
    p = a.p + r * (b.p - a.p);
  };
  Eigen::Quaterniond q;
  Eigen::Vector3d p;

  Eigen::Vector3d force = Eigen::Vector3d::Zero();
  double total = 0;
  for (std::size_t i = std::max<std::size_t>(firstSince(forces_, center - half), 1);
       i + 1 < forces_.size() && forces_[i].stamp <= center + half; i++) {
    const double dt = 0.5 * (forces_[i + 1].stamp - forces_[i - 1].stamp);
    const double w = weight(forces_[i].stamp - center) * dt;
    interpolate(forces_[i].stamp, q, p);
    force += w * (q * forces_[i].f);
    total += w;
  }

  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
  const Eigen::Vector3d origin = poses_.front().p;
  constexpr int STEPS = 200;
  next = 1;
  for (int i = 0; i <= STEPS; i++) {
    const double t = params_.window * i / STEPS - half;
    const double dt = params_.window / STEPS * (i == 0 || i == STEPS ? 0.5 : 1.0);
    interpolate(center + t, q, p);
    acceleration += weight2(t) * dt * (p - origin + q * imu_position_);
  }
  return force / total - acceleration;
}

void BendMeter::predict(const double from, const double to)
{
  Eigen::Vector2d advance = Eigen::Vector2d::Zero();
  Eigen::Vector2d byElevation = Eigen::Vector2d::Zero();
  Eigen::Vector2d byOffset = Eigen::Vector2d::Zero();
  double length = 0;
  double oldLength = 0;
  // Those that end in (from, to], so each one counts only once:
  for (std::size_t i = std::max<std::size_t>(firstAfter(poses_, from), 1);
       i < poses_.size() && poses_[i].stamp <= to; i++) {
    const Eigen::Vector2d d = (poses_[i].p - poses_[i - 1].p).head<2>();
    length += d.norm();
    if (poses_[i].old_ground) {
      oldLength += d.norm();
      continue;
    }
    advance += d;
    byElevation += poses_[i].correction.elevation * d;
    byOffset += poses_[i].correction.offset * d;
  }
  path_ += length;

  Covariance F = Covariance::Identity();
  F.block<2, 1>(TILT, BEND) = advance / 100.0;
  F.block<2, 1>(TILT, PER_ELEVATION) = byElevation / 100.0;
  F.block<2, 1>(TILT, PER_OFFSET) = -byOffset / 100.0;
  x_ = F * x_;
  cov_ = F * cov_ * F.transpose();

  constexpr double MIN_LENGTH = 0.3;       // [m]
  constexpr double OLD_GROUND_WALK = 0.3;  // [deg / sqrt(m)]
  double tiltVar = mrpt::square(OLD_GROUND_WALK) * oldLength;
  if (length > MIN_LENGTH) {
    tiltVar += mrpt::square(params_.tilt_walk) * (to - from);
  }
  cov_(TILT, TILT) += tiltVar;
  cov_(TILT + 1, TILT + 1) += tiltVar;
  cov_(BEND, BEND) += mrpt::square(params_.bend_walk) * length / 100.0;

  constexpr double MIN_MOTION = 0.5;  // [m]
  if (length < MIN_MOTION) {
    last_tilts_.clear();
  }
}

void BendMeter::correct(const Eigen::Vector2d & tilt, const double heading)
{
  // The noise, from second differences of the readings in motion:
  last_tilts_.push_back(tilt);
  if (last_tilts_.size() > 3) {
    last_tilts_.erase(last_tilts_.begin());
  }
  if (last_tilts_.size() == 3) {
    constexpr double MAX_SAMPLES = 15.0;
    constexpr double SUM_OF_SQUARES = 12.0;  // of {1, -2, 1}, for both axes
    const double var = std::min(
      (last_tilts_[2] - 2.0 * last_tilts_[1] + last_tilts_[0]).squaredNorm() / SUM_OF_SQUARES,
      9.0 * noise_var_);
    noise_var_ = std::max(
      (noise_samples_ * noise_var_ + var) / (noise_samples_ + 1.0),
      mrpt::square(params_.min_noise));
    noise_samples_ = std::min(noise_samples_ + 1.0, MAX_SAMPLES);
  }

  Eigen::Matrix<double, 2, N> H = Eigen::Matrix<double, 2, N>::Zero();
  H.block<2, 2>(0, TILT).setIdentity();
  H.block<2, 2>(0, BODY) = Eigen::Rotation2Dd(heading).toRotationMatrix();

  const Eigen::Vector2d error = tilt - H * x_;
  // Half of each window is also in the next one:
  constexpr double OVERLAP = 1.5;
  const Eigen::Matrix2d R = OVERLAP * noise_var_ * Eigen::Matrix2d::Identity();
  Eigen::Matrix2d S = H * cov_ * H.transpose() + R;
  constexpr double MAX_CHI2 = 9.0;
  const double chi2 = error.dot(S.inverse() * error);
  if (chi2 > MAX_CHI2) {
    S += (chi2 / MAX_CHI2 - 1.0) * R;
  }
  const Eigen::Matrix<double, N, 2> K = cov_ * H.transpose() * S.inverse();
  x_ += K * error;
  cov_ = (Covariance::Identity() - K * H) * cov_;
  cov_ = (0.5 * (cov_ + cov_.transpose())).eval();
}

void BendMeter::breakPath()
{
  poses_.clear();
  last_center_.reset();
  last_tilts_.clear();
  // Any tilt is possible after it:
  constexpr double TILT_SIGMA = 2.0;  // [deg]
  cov_.topRows<2>().setZero();
  cov_.leftCols<2>().setZero();
  cov_.topLeftCorner<2, 2>().diagonal().setConstant(mrpt::square(TILT_SIGMA));
}

void BendMeter::clear()
{
  breakPath();
  walked_.clear();
  walked_path_ = 0;
}

BendMeter::Reading BendMeter::bend() const { return {x_[BEND], std::sqrt(cov_(BEND, BEND))}; }

BendMeter::Reading BendMeter::neededElevation() const
{
  auto r = ratio(
    x_[BEND], x_[PER_ELEVATION], cov_(BEND, BEND), cov_(PER_ELEVATION, PER_ELEVATION),
    cov_(BEND, PER_ELEVATION));
  r.value = -r.value;
  return r;
}

BendMeter::Reading BendMeter::neededOffset() const
{
  return ratio(
    x_[BEND], x_[PER_OFFSET], cov_(BEND, BEND), cov_(PER_OFFSET, PER_OFFSET),
    cov_(BEND, PER_OFFSET));
}

}  // namespace mola
