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
 * @file   RayErrorEstimator.cpp
 * @brief  Measures the error that all the beams of a LiDAR share, from the
 *         ground seen by several scans
 * @author Jose Luis Blanco Claraco
 */

#include <mola_lidar_odometry/RayErrorEstimator.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/format.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>
#include <utility>

namespace
{
constexpr double CELL_SIZE = 0.25;    // [m]
constexpr double BLOCK_LENGTH = 5.0;  // [m]
constexpr std::size_t MIN_GROUND_POINTS = 500;
constexpr std::size_t MIN_COMMON_CELLS = 200;

/// The ground is used up to 33 m from the sensor (the last of EDGES), but only up to
/// this distance if it is also seen from close: the far one is a poor reference
/// for the first meters.
constexpr double MAX_DISTANCE_WITH_NEAR_GROUND = 20.0;  // [m]
constexpr double NEAR_GROUND = 3.0;                     // [m]

/// Distances in plan where the profile is defined [m]
constexpr std::array<double, 14> EDGES = {1.2, 2.0,  2.75, 3.5,  4.5,  5.5,  7.0,
                                          9.0, 11.5, 14.5, 18.0, 22.0, 27.0, 33.0};

/// Prior sigmas of both errors
const double PRIOR_ELEVATION = mrpt::DEG2RAD(0.15);
constexpr double PRIOR_RANGE = 0.04;             // [m]
constexpr double PRIOR_RANGE_CORRELATION = 4.0;  // [m]

/// The pairs share scans, and the noise of the points is not independent: this
/// is the part of their information that is taken as new.
constexpr double INFORMATION_SHARE = 0.05;

/// The range errors are measured only if the ground is seen from close enough: the
/// largest sigma of the first two of them.
constexpr double MAX_RANGE_SIGMA = 0.020;  // [m]

/// Errors below these are not worth a correction:
constexpr double MIN_RANGE_ERROR = 0.010;  // [m]
const double MIN_ELEVATION_ERROR = mrpt::DEG2RAD(0.03);

/// Sigmas of the height errors that neither of the two forms explains: those of
/// the sensor, always the same, and those of each stretch of path, which change
/// with its ground.
constexpr double SENSOR_SIGMA = 0.002;   // [m]
constexpr double STRETCH_SIGMA = 0.008;  // [m]

/// They grow with the distance to the sensor:
double profileSigma(const double sigmaNear, const double d)
{
  constexpr double SCALE = 15.0;  // [m]
  return sigmaNear * (1.0 + mrpt::square(d / SCALE));
}

/// Indices and weights of a linear interpolation between nodes
struct Interpolation
{
  int i = 0;
  double w0 = 1;
  double w1 = 0;
};

template <class NODES>
Interpolation interpolate(const NODES & nodes, const double v)
{
  const int n = static_cast<int>(nodes.size());
  const int next =
    static_cast<int>(std::upper_bound(nodes.begin(), nodes.end(), v) - nodes.begin());
  Interpolation r;
  r.i = std::clamp(next - 1, 0, n - 2);
  r.w1 = std::clamp((v - nodes[r.i]) / (nodes[r.i + 1] - nodes[r.i]), 0.0, 1.0);
  r.w0 = 1.0 - r.w1;
  return r;
}

double median(std::vector<double> & v)
{
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

int64_t cellKey(const double x, const double y)
{
  constexpr int64_t STRIDE = 1LL << 32;
  return static_cast<int64_t>(std::floor(x / CELL_SIZE)) * STRIDE +
         static_cast<int64_t>(std::floor(y / CELL_SIZE));
}

/// The times of the points, scaled so that the sweep goes from -0.5 to 0.5
class SweepTime
{
public:
  explicit SweepTime(const mrpt::maps::CPointsMap & points)
  : times_(points.getPointsBufferRef_float_field("t"))
  {
    if (times_ == nullptr || times_->size() != points.size() || times_->empty()) {
      times_ = nullptr;
      return;
    }
    const auto [first, last] = std::minmax_element(times_->begin(), times_->end());
    constexpr float MIN_DURATION = 1e-3F;  // [s]
    if (*last - *first < MIN_DURATION) {
      times_ = nullptr;
      return;
    }
    first_ = *first;
    duration_ = *last - *first;
  }

  double at(const std::size_t i) const
  {
    return times_ == nullptr ? 0.0 : ((*times_)[i] - first_) / duration_ - 0.5;
  }

private:
  const mrpt::aligned_std_vector<float> * times_ = nullptr;
  double first_ = 0;
  double duration_ = 1;
};

/// How much a correction moves the ground up, by distance: the error that it
/// removes, with the opposite sign.
Eigen::Matrix<double, 14, 1> profileOf(const mola::RayCorrection & c, const double sensorHeight)
{
  Eigen::Matrix<double, 14, 1> f;
  for (Eigen::Index i = 0; i < f.size(); i++) {
    const double d = EDGES[static_cast<std::size_t>(i)];
    const double r = std::hypot(d, sensorHeight);
    f[i] = c.elevation * d + c.rangeOffsetAt(r) * sensorHeight / r;
  }
  return f;
}

/// Information of the profile about its model.
Eigen::MatrixXd profileInformation(const double sigmaNear = SENSOR_SIGMA)
{
  Eigen::VectorXd w(EDGES.size());
  for (Eigen::Index i = 0; i < w.size(); i++) {
    w[i] = 1.0 / mrpt::square(profileSigma(sigmaNear, EDGES[static_cast<std::size_t>(i)]));
  }
  return w.asDiagonal();
}

/// A linear model of the profile, fitted alone.
struct Fit
{
  Eigen::VectorXd value;
  Eigen::VectorXd sigma;
  double evidence = 0;
};

Fit fitModel(
  const Eigen::MatrixXd & H, const Eigen::VectorXd & g, const Eigen::MatrixXd & model,
  const Eigen::MatrixXd & priorCov)
{
  // The profile is the model plus an error in each bin, which is eliminated:
  const Eigen::MatrixXd W = profileInformation();
  const Eigen::LDLT<Eigen::MatrixXd> S(H + W);
  const Eigen::MatrixXd info = model.transpose() * (W - W * S.solve(W)) * model;
  const Eigen::VectorXd b = model.transpose() * W * S.solve(g);

  const auto n = model.cols();
  const Eigen::MatrixXd cov = (info + priorCov.inverse()).inverse();
  Fit f;
  f.value = cov * b;
  f.sigma = cov.diagonal().cwiseSqrt();
  const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(n, n);
  f.evidence = 0.5 * b.dot(f.value) - 0.5 * std::log((I + priorCov * info).determinant());
  return f;
}
}  // namespace

namespace mola
{
const std::vector<double> RayErrorEstimator::KNOTS = {2.5, 3.25, 4.25, 5.5, 7.0};

std::string RayErrorEstimator::Estimate::asString() const
{
  const char * name = form == Form::None ? "none" : (form == Form::Range ? "range" : "elevation");
  std::string s = mrpt::format(
    "path_m=%.0f pairs=%zu sensor_height_m=%.2f form=%s elevation_correction_deg=%+.3f "
    "elevation_sigma_deg=%.3f elevation_evidence=%.1f range_evidence=%.1f range_offsets_mm=",
    path, pairs, sensor_height, name, -mrpt::RAD2DEG(elevation_error),
    mrpt::RAD2DEG(elevation_sigma), elevation_evidence, range_evidence);
  for (std::size_t i = 0; i < range_errors.size(); i++) {
    s += mrpt::format(
      "%s%.2f:%+.0f+-%.0f", i == 0 ? "" : ",", KNOTS[i], 1e3 * range_errors[i],
      1e3 * range_sigmas[i]);
  }
  return s;
}

bool RayErrorEstimator::addScan(
  const double timestamp, const mrpt::maps::CPointsMap & points,
  const mrpt::poses::CPose3D & vehiclePose, const mrpt::poses::CPose3D & sensorPose,
  const RayCorrection & applied)
{
  constexpr double MAX_ADVANCE = 5.0;  // [m] Between consecutive scans
  const Eigen::Vector2d position(vehiclePose.x(), vehiclePose.y());
  if (last_position_ && (position - *last_position_).norm() > MAX_ADVANCE) {
    forgetScans();
  }
  if (last_position_) {
    path_ += (position - *last_position_).norm();
  }
  last_position_ = position;
  const bool dense = static_cast<double>(blocks()) * BLOCK_LENGTH < params_.dense_path;
  const double spacing = dense ? params_.scan_spacing : params_.scan_spacing_later;
  const double period = dense ? params_.scan_min_period : params_.scan_min_period_later;
  const bool isUsed = !last_scan_time_ || (path_ - last_scan_path_ >= spacing &&
                                           timestamp - *last_scan_time_ >= period);

  // The pairs of the last scan used, a few at a time if possible:
  constexpr int PAIRS_PER_CALL = 2;
  bool completed = false;
  for (int n = 0; !pending_.empty() && (isUsed || n < PAIRS_PER_CALL); n++) {
    [[maybe_unused]] const bool ok = addPair(scans_[pending_.back()], scans_.back(), found_);
    pending_.pop_back();
    if (pending_.empty()) {
      completed = addToStretch(std::exchange(found_, {}));
    }
  }
  if (!isUsed) {
    return completed;
  }
  last_scan_time_ = timestamp;
  last_scan_path_ = path_;

  if (auto scan = groundOf(points, vehiclePose, sensorPose, applied); scan) {
    scan->path = path_;
    const double maxSeparation = 1.5 * params_.separations.back();
    while (!scans_.empty() && path_ - scans_.front().path > 2 * maxSeparation) {
      scans_.pop_front();
    }
    scans_.push_back(std::move(*scan));
    choosePairs();
  }
  return completed;
}

void RayErrorEstimator::choosePairs()
{
  // One pair for each of the separations, with the scan closest to it:
  const double maxSeparation = 1.5 * params_.separations.back();
  for (const double target : params_.separations) {
    std::optional<std::size_t> best;
    double bestError = 0;
    for (std::size_t i = 0; i + 1 < scans_.size(); i++) {
      const double separation = (scans_[i].sensor - scans_.back().sensor).norm();
      const double error = std::abs(separation - target);
      const bool usable =
        separation > 0.8 * params_.separations.front() && separation < maxSeparation;
      if (usable && (!best || error < bestError)) {
        best = i;
        bestError = error;
      }
    }
    if (best && (pending_.empty() || pending_.back() != *best)) {
      pending_.push_back(*best);
    }
  }
}

bool RayErrorEstimator::addToStretch(Block found)
{
  if (found.pairs == 0) {
    return false;
  }
  // By stretches of path with readings:
  if (blocks_.empty() || path_ - blocks_.back().path > BLOCK_LENGTH) {
    // The stretch before this one, if any, is complete:
    const bool completed = !blocks_.empty();
    if (completed) {
      addStretchError(blocks_.back());
    }
    found.path = path_;
    blocks_.push_back(found);
    return completed;
  }
  auto & block = blocks_.back();
  block.H += found.H;
  block.g += found.g;
  block.sum_height += found.sum_height;
  block.pairs += found.pairs;
  return false;
}

void RayErrorEstimator::forgetScans()
{
  scans_.clear();
  pending_.clear();
  found_ = {};
  last_position_.reset();
}

std::optional<RayErrorEstimator::Scan> RayErrorEstimator::groundOf(
  const mrpt::maps::CPointsMap & points, const mrpt::poses::CPose3D & vehiclePose,
  const mrpt::poses::CPose3D & sensorPose, const RayCorrection & applied) const
{
  constexpr double MIN_BELOW_SENSOR = 0.5;
  constexpr double NEAR = 6.0;

  // Points under the sensor, as measured:
  struct Point
  {
    Eigen::Vector3d p;
    double t = 0;
    [[nodiscard]] double distance() const { return p.head<2>().norm(); }
  };
  const Eigen::Vector3d s(sensorPose.x(), sensorPose.y(), sensorPose.z());
  const bool corrected = !applied.empty();
  const SweepTime time(points);
  std::vector<Point> low;
  std::vector<double> nearHeights;
  std::vector<double> heights;
  const auto & xs = points.getPointsBufferRef_x();
  const auto & ys = points.getPointsBufferRef_y();
  const auto & zs = points.getPointsBufferRef_z();
  low.reserve(xs.size() / 2);
  for (std::size_t i = 0; i < xs.size(); i++) {
    Eigen::Vector3d p(xs[i] - s.x(), ys[i] - s.y(), zs[i] - s.z());
    if (corrected) {
      const auto raw = sensorPose.rotateVector(undoRayCorrection(
        sensorPose.inverseRotateVector(mrpt::math::TVector3D(p.x(), p.y(), p.z())), applied));
      p = {raw.x, raw.y, raw.z};
    }
    const double d2 = p.head<2>().squaredNorm();
    if (
      p.z() < -MIN_BELOW_SENSOR && d2 > mrpt::square(EDGES.front()) &&
      d2 < mrpt::square(EDGES.back())) {
      low.push_back({p, time.at(i)});
      heights.push_back(p.z());
      if (d2 < mrpt::square(NEAR)) {
        nearHeights.push_back(p.z());
      }
    }
  }
  constexpr std::ptrdiff_t MIN_NEAR_GROUND_POINTS = 100;
  if (std::count_if(low.begin(), low.end(), [](const Point & p) {
        return p.distance() < NEAR_GROUND;
      }) > MIN_NEAR_GROUND_POINTS) {
    low.erase(
      std::remove_if(
        low.begin(), low.end(),
        [](const Point & p) { return p.distance() > MAX_DISTANCE_WITH_NEAR_GROUND; }),
      low.end());
  }
  if (low.size() < MIN_GROUND_POINTS) {
    return {};
  }

  // The dominant low plane, z = c0 + c1 x + c2 y:
  constexpr std::size_t MIN_NEAR = 50;
  Eigen::Vector3d plane(median(nearHeights.size() > MIN_NEAR ? nearHeights : heights), 0, 0);
  const auto residual = [&plane](const Eigen::Vector3d & p) {
    return p.z() - plane.x() - plane.y() * p.x() - plane.z() * p.y();
  };
  constexpr double GROUND_THICKNESS = 0.06;
  for (const double threshold : {0.35, 0.15, 0.08, GROUND_THICKNESS}) {
    Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    std::size_t n = 0;
    for (const auto & [p, t] : low) {
      if (std::abs(residual(p)) < threshold) {
        const Eigen::Vector3d row(1.0, p.x(), p.y());
        A += row * row.transpose();
        b += row * p.z();
        n++;
      }
    }
    if (n < MIN_GROUND_POINTS) {
      return {};
    }
    plane = A.ldlt().solve(b);
  }

  // Its points, by cells of the map:
  Scan out;
  const Eigen::Vector3d up = Eigen::Vector3d(-plane.y(), -plane.z(), 1.0).normalized();
  out.height = -plane.x() * up.z();
  const Eigen::Matrix3d R = vehiclePose.getRotationMatrix().asEigen();
  const Eigen::Vector3d sensor =
    R * s + Eigen::Vector3d(vehiclePose.x(), vehiclePose.y(), vehiclePose.z());
  out.sensor = sensor.head<2>();
  struct Sum
  {
    Cell c;
    std::size_t n = 0;
  };
  std::unordered_map<int64_t, Sum> cells;
  for (const auto & [p, t] : low) {
    if (std::abs(residual(p)) >= GROUND_THICKNESS) {
      continue;
    }
    const Eigen::Vector3d fromSensor = R * p;
    const Eigen::Vector3d q = sensor + fromSensor;
    auto & sum = cells[cellKey(q.x(), q.y())];
    sum.c.x += q.x();
    sum.c.y += q.y();
    sum.c.z += q.z();
    sum.c.d += (p - p.dot(up) * up).norm();
    sum.c.t += t;
    sum.n++;
  }
  constexpr std::size_t MIN_POINTS_PER_CELL = 2;
  for (auto & [key, sum] : cells) {
    if (sum.n < MIN_POINTS_PER_CELL) {
      continue;
    }
    const double k = 1.0 / static_cast<double>(sum.n);
    out.cells.push_back({key, k * sum.c.x, k * sum.c.y, k * sum.c.z, k * sum.c.d, k * sum.c.t});
  }
  std::sort(out.cells.begin(), out.cells.end(), [](const Cell & a, const Cell & b) {
    return a.key < b.key;
  });

  return out;
}

bool RayErrorEstimator::addPair(const Scan & a, const Scan & b, Block & out)
{
  // Unknowns: a plane, a square of the distance (which cannot be told from
  // another plane), a constant error in the motion of each sweep, which moves
  // and tilts the ground along its time, and the profile.
  constexpr int MOTION = 6;
  constexpr int NUISANCE = 4 + MOTION;
  constexpr int N = NUISANCE + BINS;
  struct Row
  {
    Eigen::Matrix<double, NUISANCE, 1> n;
    Interpolation ia;
    Interpolation ib;
    double y = 0;
    double w = 1;
  };
  std::vector<Row> rows;
  for (auto ia = a.cells.begin(), ib = b.cells.begin();
       ia != a.cells.end() && ib != b.cells.end();) {
    if (ia->key < ib->key) {
      ++ia;
      continue;
    }
    if (ib->key < ia->key) {
      ++ib;
      continue;
    }
    Row r;
    constexpr double SCALE = 0.1;
    const Eigen::Vector2d pa = SCALE * (Eigen::Vector2d(ia->x, ia->y) - a.sensor);
    const Eigen::Vector2d pb = SCALE * (Eigen::Vector2d(ib->x, ib->y) - b.sensor);
    r.n << 1.0, pb, 0.01 * (mrpt::square(ib->d) - mrpt::square(ia->d)), ib->t, ib->t * pb, ia->t,
      ia->t * pa;
    r.ia = interpolate(EDGES, ia->d);
    r.ib = interpolate(EDGES, ib->d);
    r.y = ib->z - ia->z;
    rows.push_back(r);
    ++ia;
    ++ib;
  }
  if (rows.size() < MIN_COMMON_CELLS) {
    return false;
  }

  // Robust least squares, with weights from the scatter of the residuals:
  using MatrixN = Eigen::Matrix<double, N, N>;
  using VectorN = Eigen::Matrix<double, N, 1>;
  const auto jacobian = [](const Row & r) {
    VectorN j = VectorN::Zero();
    j.head<NUISANCE>() = r.n;
    j[NUISANCE + r.ib.i] += r.ib.w0;
    j[NUISANCE + r.ib.i + 1] += r.ib.w1;
    j[NUISANCE + r.ia.i] -= r.ia.w0;
    j[NUISANCE + r.ia.i + 1] -= r.ia.w1;
    return j;
  };
  MatrixN H;
  VectorN g;
  double sigma = 1;
  constexpr int ITERATIONS = 5;
  for (int it = 0; it <= ITERATIONS; it++) {
    H.setZero();
    g.setZero();
    for (const auto & r : rows) {
      const VectorN j = jacobian(r);
      H.selfadjointView<Eigen::Lower>().rankUpdate(j, r.w);
      g += r.w * r.y * j;
    }
    H = H.selfadjointView<Eigen::Lower>();
    // The points may have no times:
    H.diagonal().segment<MOTION>(NUISANCE - MOTION).array() += 0.1;
    if (it == ITERATIONS) {
      break;
    }
    MatrixN damped = H;
    damped.diagonal().tail<BINS>().array() += 0.1;
    damped(NUISANCE - MOTION - 1, NUISANCE - MOTION - 1) += 1e-3;
    const VectorN x = damped.ldlt().solve(g);
    std::vector<double> residuals;
    residuals.reserve(rows.size());
    for (const auto & r : rows) {
      residuals.push_back(std::abs(r.y - jacobian(r).dot(x)));
    }
    auto sorted = residuals;
    constexpr double MAD_TO_SIGMA = 1.4826;
    sigma = MAD_TO_SIGMA * median(sorted) + 1e-4;
    for (std::size_t i = 0; i < rows.size(); i++) {
      rows[i].w = std::min(1.0, 1.5 * sigma / std::max(residuals[i], 1e-9));
    }
  }

  // Without the plane and the motion:
  const Eigen::Matrix<double, NUISANCE, NUISANCE> Hnn = H.topLeftCorner<NUISANCE, NUISANCE>();
  const Eigen::Matrix<double, NUISANCE, BINS> Hnp = H.topRightCorner<NUISANCE, BINS>();
  const Eigen::LDLT<Eigen::Matrix<double, NUISANCE, NUISANCE>> solver(Hnn);
  const double k = INFORMATION_SHARE / mrpt::square(sigma);
  out.H += k * (H.bottomRightCorner<BINS, BINS>() - Hnp.transpose() * solver.solve(Hnp));
  out.g += k * (g.tail<BINS>() - Hnp.transpose() * solver.solve(g.head<NUISANCE>()));
  out.sum_height += b.height;
  out.pairs++;
  return true;
}

void RayErrorEstimator::addStretchError(Block & b)
{
  // The profile of this stretch is that of the sensor plus an error in each bin,
  // which is eliminated. However many pairs it has, it is one sample of it.
  const Eigen::MatrixXd W = profileInformation(STRETCH_SIGMA);
  const Eigen::LDLT<Eigen::MatrixXd> S(Eigen::MatrixXd(b.H + W));
  b.H = W - W * S.solve(W);
  b.g = W * S.solve(Eigen::VectorXd(b.g));
}

RayErrorEstimator::Block RayErrorEstimator::total(
  const std::size_t first, const std::size_t end, const std::size_t step) const
{
  Block sum;
  for (std::size_t i = first; i < std::min(end, blocks()); i += step) {
    sum.H += blocks_[i].H;
    sum.g += blocks_[i].g;
    sum.sum_height += blocks_[i].sum_height;
    sum.pairs += blocks_[i].pairs;
    sum.path += BLOCK_LENGTH;
  }
  return sum;
}

double RayErrorEstimator::logLikelihood(
  const RayCorrection & c, const std::size_t first, const std::size_t end,
  const std::size_t step) const
{
  const auto sum = total(first, end, step);
  if (sum.pairs == 0) {
    return 0;
  }
  // The profile is known up to an error in each bin, as in fitModel():
  const Eigen::VectorXd f = -profileOf(c, sum.sum_height / static_cast<double>(sum.pairs));
  const Eigen::MatrixXd W = profileInformation();
  const Eigen::LDLT<Eigen::MatrixXd> S(Eigen::MatrixXd(sum.H + W));
  const Eigen::VectorXd Wf = W * f;
  return -0.5 * (f.dot(Wf) - Wf.dot(S.solve(Wf))) + Wf.dot(S.solve(Eigen::VectorXd(sum.g)));
}

RayErrorEstimator::Estimate RayErrorEstimator::measure(
  const std::size_t first, const std::size_t end, const std::size_t step) const
{
  const auto sum = total(first, end, step);
  Estimate e;
  e.path = sum.path;
  e.pairs = sum.pairs;
  if (sum.pairs == 0) {
    return e;
  }
  e.sensor_height = sum.sum_height / static_cast<double>(sum.pairs);

  // The elevation alone:
  Eigen::MatrixXd elevationModel(BINS, 1);
  for (int i = 0; i < BINS; i++) {
    elevationModel(i, 0) = EDGES[i];
  }
  Eigen::MatrixXd elevationPrior(1, 1);
  elevationPrior(0, 0) = mrpt::square(PRIOR_ELEVATION);
  const auto elevation = fitModel(sum.H, sum.g, elevationModel, elevationPrior);
  e.elevation_error = elevation.value[0];
  e.elevation_evidence = elevation.evidence;
  // The near ranges alone. A range that is too long puts the ground too low:
  const int nKnots = static_cast<int>(KNOTS.size()) - 1;
  Eigen::MatrixXd rangeModel = Eigen::MatrixXd::Zero(BINS, nKnots);
  for (int i = 0; i < BINS; i++) {
    const double r = std::hypot(EDGES[i], e.sensor_height);
    const auto k = interpolate(KNOTS, r);
    rangeModel(i, k.i) -= k.w0 * e.sensor_height / r;
    if (k.i + 1 < nKnots) {
      rangeModel(i, k.i + 1) -= k.w1 * e.sensor_height / r;
    }
  }
  Eigen::MatrixXd rangePrior(nKnots, nKnots);
  for (int i = 0; i < nKnots; i++) {
    for (int j = 0; j < nKnots; j++) {
      rangePrior(i, j) = mrpt::square(PRIOR_RANGE) *
                         std::exp(-std::abs(KNOTS[i] - KNOTS[j]) / PRIOR_RANGE_CORRELATION);
    }
  }
  const auto range = fitModel(sum.H, sum.g, rangeModel, rangePrior);
  e.range_evidence = range.evidence;
  e.range_errors.assign(range.value.data(), range.value.data() + nKnots);
  e.range_is_seen = range.sigma.head<2>().maxCoeff() < MAX_RANGE_SIGMA;

  e.elevation_sigma = elevation.sigma[0];
  e.range_sigmas.assign(range.sigma.data(), range.sigma.data() + nKnots);

  const bool rangeIsClear = e.range_is_seen && range.evidence > params_.min_evidence &&
                            range.value.cwiseAbs().maxCoeff() > MIN_RANGE_ERROR;
  const bool elevationIsCredible =
    std::abs(e.elevation_error) < mrpt::DEG2RAD(params_.max_elevation_deg);
  const bool elevationIsClear =
    elevationIsCredible && elevation.evidence > params_.min_evidence &&
    std::abs(e.elevation_error) > std::max(MIN_ELEVATION_ERROR, 3 * e.elevation_sigma);
  // Where the near ranges are seen, both forms explain much of the same, and an error
  // of the elevation is taken only if it is clearly better:
  constexpr double ELEVATION_MARGIN = 5.0;
  const bool rangeIsBetter =
    e.range_is_seen &&
    (!elevationIsCredible || range.evidence + ELEVATION_MARGIN > elevation.evidence);

  if (rangeIsBetter) {
    for (int i = 0; i < nKnots; i++) {
      e.best.range_offsets.push_back({KNOTS[i], range.value[i]});
    }
    e.best.range_offsets.push_back({KNOTS.back(), 0.0});
    e.form = rangeIsClear ? Form::Range : Form::None;
  } else {
    if (!params_.only_ranges) {
      e.best.elevation = -e.elevation_error;
    }
    e.form = elevationIsClear && !params_.only_ranges ? Form::Elevation : Form::None;
  }
  if (e.form != Form::None) {
    e.correction = e.best;
  }
  return e;
}

}  // namespace mola
