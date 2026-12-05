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
 * @file   InitialLevelCheck.cpp
 * @brief  Gravity in the map frame from the odometry's own motion, to check an
 *         initial leveling taken from an accelerometer average
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/InitialLevelCheck.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iterator>

namespace mola
{
namespace
{
// Readings kept while no pose has arrived yet [s]:
constexpr double MAX_READINGS_AGE_WITHOUT_POSES = 1.0;

// Readings may stop this short of a pose and still cover it [s]:
constexpr double MAX_COVERAGE_GAP = 0.05;

// Longest interval between consecutive readings inside the window [s]: the
// specific force is not interpolated across an unobserved interval.
constexpr double MAX_READING_GAP = 0.1;

// Without a pose for this long, the window restarts at the next pose [s].
// Above the time between accepted scans plus the readings consumed up to the
// end of a sweep, which arrive before that sweep's pose.
constexpr double MAX_POSE_GAP = 2.0;

// Below this span, velocity and gravity cannot be told apart [s]:
constexpr double MIN_SPAN = 0.5;

Eigen::Vector3d toEigen(const mrpt::math::TVector3D & v) { return {v.x, v.y, v.z}; }
}  // namespace

void InitialLevelCheck::add_specific_force(double t, const mrpt::math::TVector3D & f_vehicle)
{
  if (!imu_.empty() && t <= imu_.back().t) {
    return;
  }
  imu_.push_back({t, f_vehicle});

  // Poses stopped arriving (e.g. registrations failing): start over at the
  // next one, so that readings do not pile up meanwhile.
  if (!poses_.empty() && t - poses_.back().t > MAX_POSE_GAP) {
    poses_.clear();
  }

  // Before the first pose, only the readings just before it are ever needed:
  if (poses_.empty()) {
    const auto firstKept = std::find_if(imu_.begin(), imu_.end(), [&](const Reading & r) {
      return r.t >= t - MAX_READINGS_AGE_WITHOUT_POSES;
    });
    imu_.erase(imu_.begin(), firstKept);
  }
}

void InitialLevelCheck::add_pose(double t, const mrpt::poses::CPose3D & pose)
{
  if (!poses_.empty() && t <= poses_.back().t) {
    return;
  }
  poses_.push_back({t, pose});
}

double InitialLevelCheck::span() const
{
  return poses_.size() < 2 ? 0.0 : poses_.back().t - poses_.front().t;
}

std::optional<InitialLevelCheck::Result> InitialLevelCheck::estimate() const
{
  if (poses_.size() < 3 || imu_.empty()) {
    return {};
  }
  const double t0 = poses_.front().t;
  if (imu_.front().t > t0 + MAX_COVERAGE_GAP) {
    return {};
  }

  // Only the poses the readings reach:
  std::size_t K = poses_.size();
  while (K > 0 && poses_[K - 1].t > imu_.back().t + MAX_COVERAGE_GAP) {
    K--;
  }
  if (K < 3 || poses_[K - 1].t - t0 < MIN_SPAN) {
    return {};
  }

  // Continuous readings over the whole window:
  for (std::size_t i = 1; i < imu_.size(); i++) {
    if (
      imu_[i].t > t0 && imu_[i - 1].t < poses_[K - 1].t &&
      imu_[i].t - imu_[i - 1].t > MAX_READING_GAP) {
      return {};
    }
  }

  // Attitude (map <- vehicle) at any time, interpolated between poses:
  std::vector<Eigen::Quaterniond> q(K);
  for (std::size_t k = 0; k < K; k++) {
    q[k] = Eigen::Quaterniond(poses_[k].pose.getRotationMatrix().asEigen());
  }
  const auto rotationAt = [&](double t) -> Eigen::Matrix3d {
    if (t <= poses_.front().t) {
      return q.front().toRotationMatrix();
    }
    if (t >= poses_[K - 1].t) {
      return q[K - 1].toRotationMatrix();
    }
    const auto it = std::upper_bound(
      poses_.begin(), poses_.begin() + static_cast<std::ptrdiff_t>(K), t,
      [](double tt, const StampedPose & p) { return tt < p.t; });
    const auto i1 = static_cast<std::size_t>(std::distance(poses_.begin(), it));
    const auto i0 = i1 - 1;
    const double s = (t - poses_[i0].t) / (poses_[i1].t - poses_[i0].t);
    return q[i0].slerp(s, q[i1]).toRotationMatrix();
  };

  // Specific force in the vehicle frame, linear between readings:
  const auto forceAt = [&](double t) -> Eigen::Vector3d {
    if (t <= imu_.front().t) {
      return toEigen(imu_.front().f);
    }
    if (t >= imu_.back().t) {
      return toEigen(imu_.back().f);
    }
    const auto it = std::upper_bound(
      imu_.begin(), imu_.end(), t, [](double tt, const Reading & r) { return tt < r.t; });
    const auto & b = *it;
    const auto & a = *std::prev(it);
    const double s = (t - a.t) / (b.t - a.t);
    return (1.0 - s) * toEigen(a.f) + s * toEigen(b.f);
  };

  const auto accelAt = [&](double t) -> Eigen::Vector3d { return rotationAt(t) * forceAt(t); };

  // Double integral D(t) of the map-frame specific force from t0, exact for an
  // acceleration that is linear between consecutive instants:
  std::vector<Eigen::Vector3d> D(K, Eigen::Vector3d::Zero());
  Eigen::Vector3d V = Eigen::Vector3d::Zero();
  Eigen::Vector3d Dc = Eigen::Vector3d::Zero();
  double tPrev = t0;
  Eigen::Vector3d aPrev = accelAt(t0);
  double sumNorm = 0;
  std::size_t numReadings = 0;

  const auto stepTo = [&](double t) {
    const double dt = t - tPrev;
    if (dt <= 0) {
      return;
    }
    const Eigen::Vector3d a = accelAt(t);
    Dc += V * dt + (2.0 * aPrev + a) * (dt * dt / 6.0);
    V += 0.5 * (aPrev + a) * dt;
    tPrev = t;
    aPrev = a;
  };

  auto j = static_cast<std::size_t>(std::distance(
    imu_.begin(), std::upper_bound(imu_.begin(), imu_.end(), t0, [](double tt, const Reading & r) {
      return tt < r.t;
    })));
  for (std::size_t k = 1; k < K; k++) {
    while (j < imu_.size() && imu_[j].t < poses_[k].t) {
      stepTo(imu_[j].t);
      sumNorm += imu_[j].f.norm();
      numReadings++;
      j++;
    }
    stepTo(poses_[k].t);
    D[k] = Dc;
  }
  if (numReadings == 0) {
    return {};
  }

  // Least squares, per axis: y_k = v0 * tau_k + g * tau_k^2 / 2
  const Eigen::Vector3d p0 = toEigen(poses_[0].pose.translation());
  double s11 = 0;
  double s12 = 0;
  double s22 = 0;
  Eigen::Vector3d b1 = Eigen::Vector3d::Zero();
  Eigen::Vector3d b2 = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> y(K, Eigen::Vector3d::Zero());
  for (std::size_t k = 1; k < K; k++) {
    const double tau = poses_[k].t - t0;
    const double phi2 = 0.5 * tau * tau;
    y[k] = toEigen(poses_[k].pose.translation()) - p0 - D[k];
    s11 += tau * tau;
    s12 += tau * phi2;
    s22 += phi2 * phi2;
    b1 += tau * y[k];
    b2 += phi2 * y[k];
  }
  const double det = s11 * s22 - s12 * s12;
  if (!(det > 0)) {
    return {};
  }
  const Eigen::Vector3d v0 = (s22 * b1 - s12 * b2) / det;
  const Eigen::Vector3d g = (s11 * b2 - s12 * b1) / det;

  double sumSqRes = 0;
  for (std::size_t k = 1; k < K; k++) {
    const double tau = poses_[k].t - t0;
    sumSqRes += (y[k] - v0 * tau - g * (0.5 * tau * tau)).squaredNorm();
  }

  Result r;
  r.gravity_in_map = mrpt::math::TVector3D(g.x(), g.y(), g.z());
  const double gn = g.norm();
  if (!(gn > 0) || !std::isfinite(gn)) {
    return {};
  }
  const Eigen::Vector3d up = -g / gn;
  r.tilt = std::atan2(up.cross(Eigen::Vector3d::UnitZ()).norm(), up.z());
  r.mean_specific_force = sumNorm / static_cast<double>(numReadings);
  r.residual_rms = std::sqrt(sumSqRes / static_cast<double>(K - 1));
  r.span = poses_[K - 1].t - t0;
  r.poses = K;
  r.imu_samples = numReadings;
  return r;
}

}  // namespace mola
