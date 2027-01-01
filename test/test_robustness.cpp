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
 * @file   test_robustness.cpp
 * @brief  Error and concurrency paths of LidarOdometry on synthetic data:
 *         empty scans, invalid input, reset(), optimize_twist, GNSS input,
 *         map saving, stall recovery and settings changes while scans are
 *         being processed.
 *         Best run under ASan/TSan too.
 */

#include <gtest/gtest.h>
#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mola_yaml/yaml_helpers.h>
#include <mp2p_icp/metricmap.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/get_env.h>
#include <mrpt/io/lazy_load_path.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/string_utils.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <future>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "synthetic_world.h"

namespace
{
using namespace lo_test;

void set_env(const std::string & name, const std::string & value)
{
  ::setenv(name.c_str(), value.c_str(), 1);
}

// A short straight path inside the hall, every 0.2 m, one scan each 0.1 s:
const auto kStartPose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(3.0, 14.0, 0, 0, 0, 0);
constexpr int kNumScans = 25;

mrpt::poses::CPose3D pathPose(int i)
{
  return kStartPose + mrpt::poses::CPose3D::FromTranslation(0.2 * i, 0, 0);
}

double scanTime(int i) { return 1000.0 + 0.1 * i; }

struct Fixture
{
  mola::LidarOdometry::Ptr liodom = mola::LidarOdometry::Create();
  mola::state_estimation_simple::StateEstimationSimple::Ptr stateEstimator =
    mola::state_estimation_simple::StateEstimationSimple::Create();

  // Keeps both modules visible to each other, so LO can find the state estimator:
  mola::MinimalModuleContainer moduleContainer = {{liodom, stateEstimator}};
  World world = unique_hall();
  std::string tmpBase = mrpt::system::getTempFileName();

  explicit Fixture(bool generateSimplemap = false, const std::string & tracesFile = {})
  {
    set_env("MOLA_MAPPING_ENABLED", "true");
    set_env("MOLA_LOAD_MM", "");
    set_env("MOLA_LO_INITIAL_LOCALIZATION_METHOD", "InitLocalization::FixedPose");
    set_env("MOLA_INITIAL_X", std::to_string(kStartPose.x()));
    set_env("MOLA_INITIAL_Y", std::to_string(kStartPose.y()));
    set_env("MOLA_INITIAL_YAW", "0");
    set_env("MOLA_SAVE_TRAJECTORY", "false");
    set_env("MOLA_GENERATE_SIMPLEMAP", generateSimplemap ? "true" : "false");
    set_env("MOLA_SIMPLEMAP_OUTPUT", tmpBase + "_final.simplemap");
    set_env("MOLA_SAVE_DEBUG_TRACES", tracesFile.empty() ? "false" : "true");
    set_env("MOLA_DEBUG_TRACES_FILE", tracesFile);

    liodom->setMinLoggingLevel(mrpt::system::LVL_ERROR);
    liodom->initialize(mola::load_yaml_file(mrpt::get_env<std::string>("LO_PIPELINE_YAML")));

    stateEstimator->setMinLoggingLevel(mrpt::system::LVL_ERROR);
    stateEstimator->initialize(
      mola::load_yaml_file(mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML")));
  }

  void feedScan(int i)
  {
    liodom->onNewObservation(scan(world, pathPose(i), scanTime(i)));
    wait_idle(*liodom);
  }

  void feedScans(int first, int count)
  {
    for (int i = first; i < first + count; i++) {
      feedScan(i);
    }
  }

  void expectTrackedPath(size_t minPoses) const
  {
    const auto traj = liodom->estimatedTrajectory();
    ASSERT_GE(traj.size(), minPoses);
    const auto last = liodom->lastEstimatedState();
    ASSERT_TRUE(last.has_value());
  }
};

// Points well above every wall: nothing in the map to pair them with, so the
// registration fails while the motion model may still predict.
mrpt::obs::CObservationPointCloud::Ptr unmatchableScan(double t)
{
  auto obs = mrpt::obs::CObservationPointCloud::Create();
  obs->sensorLabel = "lidar";
  obs->timestamp = mrpt::Clock::fromDouble(t);
  auto pts = mrpt::maps::CSimplePointsMap::Create();
  constexpr int kNumPoints = 3000;
  for (int i = 0; i < kNumPoints; i++) {
    const double a = 2 * M_PI * i / kNumPoints;
    pts->insertPoint(
      static_cast<float>(10 * std::cos(a)), static_cast<float>(10 * std::sin(a)),
      static_cast<float>(8.0 + (i % 10)));
  }
  obs->pointcloud = pts;
  return obs;
}

// Trajectory pose nearest to a scan time:
mrpt::poses::CPose3D poseAt(const mrpt::poses::CPose3DInterpolator & traj, double t)
{
  std::optional<mrpt::poses::CPose3D> best;
  double bestDt = 0;
  for (const auto & [stamp, pose] : traj) {
    const double dt = std::abs(mrpt::Clock::toDouble(stamp) - t);
    if (!best || dt < bestDt) {
      best = mrpt::poses::CPose3D(pose);
      bestDt = dt;
    }
  }
  EXPECT_TRUE(best.has_value());
  EXPECT_LT(bestDt, 1e-3);
  return best.value_or(mrpt::poses::CPose3D());
}

mrpt::obs::CObservationPointCloud::Ptr emptyScan(double t)
{
  auto obs = mrpt::obs::CObservationPointCloud::Create();
  obs->sensorLabel = "lidar";
  obs->timestamp = mrpt::Clock::fromDouble(t);
  obs->pointcloud = mrpt::maps::CSimplePointsMap::Create();
  return obs;
}

// Values of one variable in a debug traces file, one per scan.
std::vector<double> tracesColumn(const std::string & file, const std::string & name)
{
  std::ifstream csv(file);
  std::string line;
  if (!std::getline(csv, line)) {
    return {};
  }
  std::vector<std::string> columns;
  mrpt::system::tokenize(line, ",", columns);
  const auto it = std::find(columns.begin(), columns.end(), "\"" + name + "\"");
  if (it == columns.end()) {
    return {};
  }
  const auto col = static_cast<size_t>(std::distance(columns.begin(), it));

  // Rows with variables that did not exist yet when the header was written
  // have their columns shifted: skip them.
  std::vector<double> values;
  while (std::getline(csv, line)) {
    std::vector<std::string> cells;
    mrpt::system::tokenize(line, ",", cells);
    if (cells.size() == columns.size()) {
      values.push_back(std::stod(cells[col]));
    }
  }
  return values;
}
}  // namespace

// A first scan without points (e.g. from a driver spinning up) must be
// skipped, not be a fatal error that discards everything that follows.
TEST(Robustness, EmptyFirstScanIsSkipped)
{
  Fixture f;
  f.liodom->onNewObservation(emptyScan(scanTime(0) - 0.1));
  wait_idle(*f.liodom);

  f.feedScans(0, kNumScans);
  f.expectTrackedPath(kNumScans / 2);
}

// A few points with wrong times must not move the stamp of the pose of their
// scan, including the very first ones.
TEST(Robustness, WrongPointTimesDoNotMovePoseStamps)
{
  Fixture f;
  constexpr int kScans = 6;
  for (int i = 0; i < kScans; i++) {
    const size_t numWrong = (i == 0 || i == 3) ? 50 : 0;
    f.liodom->onNewObservation(
      with_point_times(scan(f.world, pathPose(i), scanTime(i)), 0.01f, numWrong, 3.0f));
    wait_idle(*f.liodom);
  }
  const auto traj = f.liodom->estimatedTrajectory();
  EXPECT_EQ(traj.size(), static_cast<size_t>(kScans));
  for (int i = 0; i < kScans; i++) {
    poseAt(traj, scanTime(i));  // checks that there is a pose at that time
  }
}

// With simplemap generation disabled, not even the first scan may add a
// keyframe: it would be written out by map_save and returned by
// reconstructedMap().
TEST(Robustness, NoSimplemapKeyframesWhenDisabled)
{
  Fixture f(false /*simplemap*/);
  f.feedScans(0, 5);
  f.expectTrackedPath(3);
  EXPECT_EQ(f.liodom->reconstructedMap().size(), 0U);
}

// reset() rebuilds everything from the original configuration: it must not
// accumulate configuration entries, nor break scan processing.
TEST(Robustness, ResetTwiceThenProcess)
{
  Fixture f;
  f.feedScans(0, 5);

  const auto numLabels = f.liodom->params_.lidar_sensor_labels.size();
  f.liodom->reset();
  f.liodom->reset();
  EXPECT_EQ(f.liodom->params_.lidar_sensor_labels.size(), numLabels);

  f.feedScans(5, kNumScans);
  f.expectTrackedPath(kNumScans / 2);
}

// With twist optimization requesting a restart on every ICP iteration, the
// number of restarts per scan must respect its configured maximum.
TEST(Robustness, OptimizeTwistRespectsMaxCorrections)
{
  const auto traces = mrpt::system::getTempFileName() + "_traces.csv";
  constexpr size_t maxCorrections = 3;
  {
    Fixture f(false, traces);
    f.liodom->params_.optimize_twist = true;
    f.liodom->params_.optimize_twist_rerun_min_trans = 0;
    f.liodom->params_.optimize_twist_rerun_min_rot_deg = 0;
    f.liodom->params_.optimize_twist_max_corrections = maxCorrections;

    f.feedScans(0, kNumScans);
    f.expectTrackedPath(kNumScans / 2);
  }

  const auto counts = tracesColumn(traces, "twistCorrectionCount");
  double maxSeen = 0;
  for (const double n : counts) {
    EXPECT_LE(n, static_cast<double>(maxCorrections));
    maxSeen = std::max(maxSeen, n);
  }
  EXPECT_FALSE(counts.empty());
  EXPECT_GT(maxSeen, 0.0);
}

// The velocity that de-skews a sweep after braking: the filtered one of the
// state estimator lags, that of the last registered step does not. It is not
// used after a gap, nor with an IMU.
TEST(Robustness, DeskewWithLastStepVelocity)
{
  constexpr double SPEED = 2.0;  // [m/s]
  constexpr int NUM_SCANS_MOVING = 20;
  constexpr int NUM_SCANS_BRAKED = 4;
  constexpr double GAP = 0.8;  // [s]

  struct Result
  {
    double braked = 0;
    double afterGap = 0;
  };

  const auto run = [&](const bool lastStep, const bool withImu) {
    // The same noise in every run:
    mrpt::random::getRandomGenerator().randomize(1);

    const auto traces = mrpt::system::getTempFileName() + "_traces.csv";
    {
      set_env("MOLA_DESKEW_LAST_STEP_VELOCITY", lastStep ? "true" : "false");
      if (withImu) {
        set_env("MOLA_DESKEW_METHOD", "MotionCompensationMethod::IMU");
      }
      Fixture f(false, traces);
      ::unsetenv("MOLA_DESKEW_LAST_STEP_VELOCITY");
      ::unsetenv("MOLA_DESKEW_METHOD");

      // Straight, and then it brakes at once, turning in place:
      const auto feed = [&](const int i, const double t) {
        const double x = 0.1 * SPEED * std::min(i, NUM_SCANS_MOVING);
        const double yaw = mrpt::DEG2RAD(3.0) * std::max(0, i - NUM_SCANS_MOVING);
        const auto pose =
          kStartPose + mrpt::poses::CPose3D::FromXYZYawPitchRoll(x, 0, 0, yaw, 0, 0);
        if (withImu) {
          f.liodom->onNewObservation(imu(pose, t));
        }
        f.liodom->onNewObservation(scan(f.world, pose, t));
        wait_idle(*f.liodom);
      };
      const int last = NUM_SCANS_MOVING + NUM_SCANS_BRAKED;
      for (int i = 0; i <= last; i++) {
        feed(i, scanTime(i));
      }
      feed(last, scanTime(last) + GAP);
    }
    const auto vx = tracesColumn(traces, "vx");
    EXPECT_GE(vx.size(), 2U);
    return vx.size() < 2 ? Result() : Result{vx.at(vx.size() - 2), vx.back()};
  };

  const auto filtered = run(false, false);
  const auto lastStep = run(true, false);
  EXPECT_GT(filtered.braked, 0.5 * SPEED);
  EXPECT_NEAR(lastStep.braked, 0, 0.1 * SPEED);
  EXPECT_NEAR(lastStep.afterGap, filtered.afterGap, 0.02 * SPEED);

  const auto imuOff = run(false, true);
  const auto imuOn = run(true, true);
  EXPECT_EQ(imuOn.braked, imuOff.braked);
  EXPECT_EQ(imuOn.afterGap, imuOff.afterGap);
}

namespace
{
// A scan of the hall plus a ring of returns 100 m away, which keeps the
// observation radius, and with it the minimum range, large:
mrpt::obs::CObservationPointCloud::Ptr scanWithFarRing(const World & world, int i)
{
  auto obs = scan(world, pathPose(i), scanTime(i));
  for (int az = 0; az < 360; az++) {
    const double a = mrpt::DEG2RAD(static_cast<double>(az));
    obs->pointcloud->insertPoint(
      static_cast<float>(100.0 * std::cos(a)), static_cast<float>(100.0 * std::sin(a)), 0.0f);
  }
  return obs;
}

// Only the returns within `maxRange` (L-infinity, vehicle frame) of a scan of
// the hall, as when the sensor suddenly sees only nearby surfaces:
mrpt::obs::CObservationPointCloud::Ptr nearOnlyScan(const World & world, int i, double maxRange)
{
  auto obs = scan(world, pathPose(i), scanTime(i));
  auto near = mrpt::maps::CSimplePointsMap::Create();
  const auto & xs = obs->pointcloud->getPointsBufferRef_x();
  const auto & ys = obs->pointcloud->getPointsBufferRef_y();
  const auto & zs = obs->pointcloud->getPointsBufferRef_z();
  for (size_t k = 0; k < xs.size(); k++) {
    const auto p = obs->sensorPose.composePoint(mrpt::math::TPoint3D(xs[k], ys[k], zs[k]));
    if (std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}) < maxRange) {
      near->insertPoint(xs[k], ys[k], zs[k]);
    }
  }
  obs->pointcloud = near;
  return obs;
}

struct TraceRow
{
  double timestamp = 0;
  double radius = 0;
  double icpQuality = 0;
  double icpIterations = 0;
};

std::vector<TraceRow> readTraces(const std::string & file)
{
  std::vector<TraceRow> rows;
  std::ifstream csv(file);
  std::string line;
  if (!std::getline(csv, line)) {
    return rows;
  }
  std::vector<std::string> columns;
  mrpt::system::tokenize(line, ",", columns);
  const auto column = [&](const char * name) {
    const auto it = std::find(columns.begin(), columns.end(), std::string("\"") + name + "\"");
    return it == columns.end() ? columns.size()
                               : static_cast<size_t>(std::distance(columns.begin(), it));
  };
  const auto cT = column("timestamp");
  const auto cR = column("ESTIMATED_OBSERVATION_RADIUS");
  const auto cQ = column("icp_quality");
  const auto cI = column("icp_iterations");
  if (
    cT == columns.size() || cR == columns.size() || cQ == columns.size() || cI == columns.size()) {
    return rows;
  }
  while (std::getline(csv, line)) {
    std::vector<std::string> cells;
    mrpt::system::tokenize(line, ",", cells);
    if (cells.size() != columns.size()) {
      continue;
    }
    rows.push_back(
      {std::stod(cells[cT]), std::stod(cells[cR]), std::stod(cells[cQ]), std::stod(cells[cI])});
  }
  return rows;
}

// Feeds scans with the far ring, then scans of only the returns inside the
// minimum range that the far ring sets, and returns the traces of the latter.
std::vector<TraceRow> runNearOnlyScans(const bool refilter)
{
  constexpr int kNormalScans = 10;
  constexpr int kNearScans = 4;
  constexpr double kNearRange = 3.5;  // [m] less than the minimum range, about 4 m

  const auto traces = mrpt::system::getTempFileName() + "_traces.csv";
  {
    Fixture f(false, traces);
    f.liodom->params_.sparse_scan_refilter.enabled = refilter;
    for (int i = 0; i < kNormalScans; i++) {
      f.liodom->onNewObservation(scanWithFarRing(f.world, i));
      wait_idle(*f.liodom);
    }
    for (int i = kNormalScans; i < kNormalScans + kNearScans; i++) {
      f.liodom->onNewObservation(nearOnlyScan(f.world, i, kNearRange));
      wait_idle(*f.liodom);
    }
  }
  std::vector<TraceRow> near;
  for (const auto & r : readTraces(traces)) {
    if (r.timestamp >= scanTime(kNormalScans) - 0.05) {
      near.push_back(r);
    }
  }
  return near;
}
}  // namespace

// A scan that sees only nearby surfaces, while the observation radius still
// follows earlier scans of a much larger scene: the minimum range derived from
// that radius removes every point. It must be filtered again with its own
// radius, which leaves points to register.
TEST(Robustness, SparseScanIsFilteredAgainWithItsOwnRadius)
{
  const auto without = runNearOnlyScans(false);
  ASSERT_FALSE(without.empty());
  for (const auto & r : without) {
    EXPECT_GT(r.radius, 50.0);
    EXPECT_EQ(r.icpIterations, 0.0);  // nothing to register
    EXPECT_EQ(r.icpQuality, 0.0);
  }

  const auto with = runNearOnlyScans(true);
  ASSERT_EQ(with.size(), without.size());
  double bestQuality = 0;
  for (const auto & r : with) {
    EXPECT_LT(r.radius, 10.0);
    EXPECT_GT(r.icpIterations, 0.0);
    bestQuality = std::max(bestQuality, r.icpQuality);
  }
  // Floor and one pillar only: the registration may need the search radius
  // to grow first, but it must recover.
  EXPECT_GT(bestQuality, 0.5);
}

// GNSS arriving from another input thread while scans are processed and
// keyframes are added to the simplemap.
TEST(Robustness, GnssWhileBuildingSimplemap)
{
  Fixture f(true /*simplemap*/);
  const auto georef = make_georef();

  // GNSS stamps follow the scan being processed, strictly increasing:
  std::atomic<double> currentScanTime = scanTime(0);
  std::atomic_bool done = false;
  std::thread gnssThread([&]() {
    double lastT = 0;
    while (!done) {
      const double t = std::max(lastT + 1e-4, currentScanTime.load());
      lastT = t;
      f.liodom->onNewObservation(gnss(georef, kStartPose, {0, 0}, 0.1, t));
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });

  for (int i = 0; i < kNumScans; i++) {
    currentScanTime = scanTime(i);
    f.feedScan(i);
  }
  done = true;
  gnssThread.join();
  f.expectTrackedPath(kNumScans / 2);

  const auto sm = f.liodom->reconstructedMap();
  ASSERT_GT(sm.size(), 0U);
  size_t kfsWithGnss = 0;
  for (const auto & kf : sm) {
    if (kf.sf && kf.sf->getObservationByClass<mrpt::obs::CObservationGPS>()) {
      kfsWithGnss++;
    }
  }
  EXPECT_GT(kfsWithGnss, 0U);
}

// Camera images listed in simplemap.attach_observations: each one is stored in
// one keyframe at most, and saved as an image file next to the simplemap,
// while the input observation itself is left untouched.
TEST(Robustness, KeyframeImagesAttachedOnceAndSavedAsFiles)
{
  set_env("MOLA_SIMPLEMAP_ATTACH_LABEL", "camera");
  set_env("MOLA_SIMPLEMAP_IMAGE_FORMAT", "png");
  Fixture f(true /*simplemap*/);
  set_env("MOLA_SIMPLEMAP_ATTACH_LABEL", "");
  set_env("MOLA_SIMPLEMAP_IMAGE_FORMAT", "jpg");

  std::vector<mrpt::obs::CObservationImage::Ptr> images;
  for (int i = 0; i < kNumScans; i++) {
    // One image every 3 scans, slightly before the scan:
    if (i % 3 == 0) {
      auto img = mrpt::obs::CObservationImage::Create();
      img->sensorLabel = "camera";
      img->timestamp = mrpt::Clock::fromDouble(scanTime(i) - 0.01);
      img->image = mrpt::img::CImage(32, 24, mrpt::img::CH_RGB);
      img->image.filledRectangle({0, 0}, {31, 23}, mrpt::img::TColor(10 * i, 100, 200));
      images.push_back(img);
      f.liodom->onNewObservation(img);
    }
    f.feedScan(i);
  }
  f.expectTrackedPath(kNumScans / 2);

  std::set<double> attachedStamps;
  size_t numAttached = 0;
  for (const auto & kf : f.liodom->reconstructedMap()) {
    ASSERT_TRUE(kf.sf);
    for (const auto & o : *kf.sf) {
      if (std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o)) {
        numAttached++;
        attachedStamps.insert(mrpt::Clock::toDouble(o->timestamp));
      }
    }
  }
  EXPECT_GT(numAttached, 0U);
  EXPECT_LE(numAttached, images.size());
  EXPECT_EQ(numAttached, attachedStamps.size()) << "an image was stored in two keyframes";

  f.liodom->saveReconstructedMapToFile();

  const std::string smFile = f.tmpBase + "_final.simplemap";
  const std::string imgDir = f.tmpBase + "_final_Images";
  for (const double t : attachedStamps) {
    const auto file = mrpt::system::pathJoin({imgDir, mrpt::format("camera_%.09f.png", t)});
    // Written by a background thread:
    for (int retry = 0; retry < 200 && !mrpt::system::fileExists(file); retry++) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(mrpt::system::fileExists(file)) << file;
  }

  // The input observations still hold their pixels:
  for (const auto & img : images) {
    EXPECT_FALSE(img->image.isExternallyStored());
    EXPECT_EQ(img->image.getWidth(), 32);
  }

  // Reloaded, the keyframe images come from those files:
  mrpt::maps::CSimpleMap sm;
  ASSERT_TRUE(sm.loadFromFile(smFile));
  mrpt::io::setLazyLoadPathBase(imgDir);
  size_t numReloaded = 0;
  for (const auto & kf : sm) {
    for (const auto & o : *kf.sf) {
      if (auto img = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o); img) {
        EXPECT_TRUE(img->image.isExternallyStored());
        EXPECT_EQ(img->image.getWidth(), 32);
        EXPECT_EQ(img->image.getHeight(), 24);
        numReloaded++;
      }
    }
  }
  EXPECT_EQ(numReloaded, numAttached);
}

// A label regex matching two cameras with synchronized stamps stores one image
// of each camera in a keyframe, never the same image twice.
TEST(Robustness, KeyframeImagesFromTwoCameras)
{
  set_env("MOLA_SIMPLEMAP_ATTACH_LABEL", "camera.*");
  set_env("MOLA_SIMPLEMAP_IMAGE_FORMAT", "inline");
  Fixture f(true /*simplemap*/);
  set_env("MOLA_SIMPLEMAP_ATTACH_LABEL", "");
  set_env("MOLA_SIMPLEMAP_IMAGE_FORMAT", "jpg");

  for (int i = 0; i < kNumScans; i++) {
    if (i % 3 == 0) {
      for (const char * label : {"camera", "camera_1"}) {
        auto img = mrpt::obs::CObservationImage::Create();
        img->sensorLabel = label;
        img->timestamp = mrpt::Clock::fromDouble(scanTime(i) - 0.01);  // same stamp
        img->image = mrpt::img::CImage(8, 6, mrpt::img::CH_RGB);
        f.liodom->onNewObservation(img);
      }
    }
    f.feedScan(i);
  }

  std::map<std::string, std::set<double>> stamps;
  size_t kfsWithBoth = 0;
  for (const auto & kf : f.liodom->reconstructedMap()) {
    std::map<std::string, int> perKf;
    for (const auto & o : *kf.sf) {
      if (std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o)) {
        perKf[o->sensorLabel]++;
        EXPECT_TRUE(stamps[o->sensorLabel].insert(mrpt::Clock::toDouble(o->timestamp)).second)
          << "an image was stored in two keyframes";
      }
    }
    for (const auto & [label, n] : perKf) {
      EXPECT_EQ(n, 1) << label;
    }
    if (perKf.size() == 2) {
      kfsWithBoth++;
    }
  }
  EXPECT_GT(kfsWithBoth, 0U);
  EXPECT_EQ(stamps["camera"], stamps["camera_1"]);
}

// map_save() requests are served from spinOnce() too: saving must not race
// with the map updates of scans being processed meanwhile.
TEST(Robustness, MapSaveWhileProcessing)
{
  Fixture f(true /*simplemap*/);
  f.feedScans(0, 5);

  std::atomic_bool done = false;
  std::thread spinThread([&]() {
    while (!done) {
      f.liodom->spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });

  std::vector<std::future<mola::MapServer::ReturnStatus>> saves;
  for (int k = 0; k < 3; k++) {
    saves.push_back(std::async(std::launch::async, [&f, k]() {
      return f.liodom->map_save(f.tmpBase + "_save" + std::to_string(k));
    }));
  }

  f.feedScans(5, kNumScans);

  for (auto & s : saves) {
    const auto ret = s.get();
    EXPECT_TRUE(ret.success) << ret.error_message;
  }
  done = true;
  spinThread.join();

  for (int k = 0; k < 3; k++) {
    mp2p_icp::metric_map_t mm;
    EXPECT_TRUE(mm.load_from_file(f.tmpBase + "_save" + std::to_string(k) + ".mm"));
    EXPECT_FALSE(mm.empty());
  }
}

namespace
{
// Map requests are served from spinOnce():
template <typename Request>
void whileSpinning(Fixture & f, const Request & request)
{
  auto result = std::async(std::launch::async, request);
  while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
    f.liodom->spinOnce();
  }
  const auto ret = result.get();
  EXPECT_TRUE(ret.success) << ret.error_message;
}
}  // namespace

// A map saved with another pipeline may lack layers that this one uses: they
// start empty, both if mapping continues and in localization-only mode.
TEST(Robustness, LoadedMapWithoutAllTheLayers)
{
  const auto pipeline = mrpt::get_env<std::string>("LO_PIPELINE_YAML");
  const auto pointsOnly = mrpt::system::extractFileDirectory(pipeline) + "/lidar3d-gicp.yaml";

  std::string base;
  {
    set_env("LO_PIPELINE_YAML", pointsOnly);
    Fixture f(true /*simplemap*/);
    set_env("LO_PIPELINE_YAML", pipeline);
    f.feedScans(0, kNumScans);
    base = f.tmpBase + "_points";
    whileSpinning(f, [&]() { return f.liodom->map_save(base); });
  }
  {
    mp2p_icp::metric_map_t mm;
    ASSERT_TRUE(mm.load_from_file(base + ".mm"));
    ASSERT_EQ(mm.layers.size(), 1U);
  }

  for (const bool mapping : {true, false}) {
    Fixture f;
    f.liodom->params_.local_map_updates.enabled = mapping;
    whileSpinning(f, [&]() { return f.liodom->map_load(base); });
    f.feedScans(0, kNumScans);
    f.expectTrackedPath(kNumScans / 2);

    const auto last = f.liodom->estimatedTrajectory().rbegin()->second;
    EXPECT_LT(mrpt::poses::CPose3D(last).distanceTo(pathPose(kNumScans - 1)), 0.05)
      << "mapping=" << mapping;
  }
}

// Without the main map there is nothing to register against: that must be an
// error, not a new empty map that no scan ever matches.
TEST(Robustness, LoadedMapWithoutTheMainLayer)
{
  // Written from the worker thread, and outlives it:
  std::atomic_bool reported = false;
  Fixture f;
  f.liodom->logging_enable_console_output = false;
  f.liodom->logRegisterCallback([&](std::string_view msg, auto, auto, auto) {
    if (msg.find("'localmap' not found") != std::string_view::npos) {
      reported = true;
    }
  });

  const std::string base = f.tmpBase + "_other";
  {
    auto points = mrpt::maps::CSimplePointsMap::Create();
    points->insertPoint(1.0f, 2.0f, 3.0f);
    mp2p_icp::metric_map_t mm;
    mm.layers["points_of_another_pipeline"] = points;
    ASSERT_TRUE(mm.save_to_file(base + ".mm"));
  }
  whileSpinning(f, [&]() { return f.liodom->map_load(base); });
  f.liodom->onNewObservation(scan(f.world, pathPose(0), scanTime(0)));
  for (int i = 0; i < 1000 && !reported; i++) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(reported);
}

// Without a motion model, the pipeline may use its first matcher only.
TEST(Robustness, MatchersWithoutMotionModel)
{
  using Kind = mola::LidarOdometry::AlignKind;
  for (const bool onlyFirst : {false, true}) {
    set_env("MOLA_ONLY_FIRST_MATCHER_NO_MOTION_MODEL", onlyFirst ? "true" : "false");
    Fixture f;
    ::unsetenv("MOLA_ONLY_FIRST_MATCHER_NO_MOTION_MODEL");
    const auto & regular = f.liodom->params_.icp.at(Kind::RegularOdometry).icp->matchers();
    const auto & noModel = f.liodom->params_.icp.at(Kind::NoMotionModel).icp->matchers();
    ASSERT_EQ(regular.size(), noModel.size());
    for (size_t i = 0; i < regular.size(); i++) {
      EXPECT_TRUE(regular[i]->enabled);
      EXPECT_EQ(noModel[i]->enabled, i == 0 || !onlyFirst);
    }
    f.feedScans(0, kNumScans);
    f.expectTrackedPath(kNumScans / 2);
  }
}

// The first registrations of a new map may need a higher quality. If one does not
// have it, the map starts again with the next scan.
TEST(Robustness, QualityAtStart)
{
  Fixture f;
  // Out of reach:
  f.liodom->params_.min_icp_goodness_at_start = 1.1;
  f.feedScans(0, 5);
  EXPECT_LE(f.liodom->estimatedTrajectory().size(), 1U);

  f.liodom->params_.min_icp_goodness_at_start = 0.55;
  f.feedScans(5, kNumScans);
  EXPECT_GE(f.liodom->estimatedTrajectory().size(), static_cast<size_t>(kNumScans - 6));

  // Once started, it does not matter:
  f.liodom->params_.min_icp_goodness_at_start = 1.1;
  const auto before = f.liodom->estimatedTrajectory().size();
  f.feedScans(5 + kNumScans, 5);
  EXPECT_GE(f.liodom->estimatedTrajectory().size(), before + 4);
}

// The same after some good registrations, but still without a motion model. The
// keyframes of the refused maps must not stay in the simplemap: their poses miss
// the motion of the scans refused since then.
TEST(Robustness, RestartedStartLeavesNoKeyframes)
{
  constexpr int GOOD = 3;
  constexpr int REFUSED = 8;

  std::atomic_int restarts = 0;
  Fixture f(true);
  f.liodom->setMinLoggingLevel(mrpt::system::LVL_WARN);
  f.liodom->logging_enable_console_output = false;
  f.liodom->logRegisterCallback([&](std::string_view msg, auto, auto, auto) {
    if (msg.find("first scans do not fit well") != std::string_view::npos) {
      restarts++;
    }
  });
  f.feedScans(0, GOOD);
  f.liodom->params_.min_icp_goodness_at_start = 1.1;
  f.feedScans(GOOD, REFUSED);
  f.liodom->params_.min_icp_goodness_at_start = 0.55;
  f.feedScans(GOOD + REFUSED, kNumScans);
  EXPECT_GT(restarts, 0);
  EXPECT_GE(f.liodom->estimatedTrajectory().size(), static_cast<size_t>(GOOD));

  // All the keyframes are of one map: their distances are those of the path.
  const auto sm = f.liodom->reconstructedMap();
  ASSERT_GE(sm.size(), 2U);
  const auto truePose = [](const mrpt::maps::CSimpleMap::Keyframe & kf) {
    const auto t = mrpt::Clock::toDouble((*kf.sf->begin())->timestamp);
    return pathPose(static_cast<int>(std::lround((t - scanTime(0)) / (scanTime(1) - scanTime(0)))));
  };
  const auto & first = sm.get(0);
  for (size_t i = 1; i < sm.size(); i++) {
    const auto & kf = sm.get(i);
    EXPECT_NEAR(
      kf.pose->getMeanVal().distanceTo(first.pose->getMeanVal()),
      truePose(kf).distanceTo(truePose(first)), 0.05);
  }
}

// More ICP iterations for the scans without a motion model, never fewer.
TEST(Robustness, IterationsWithoutMotionModel)
{
  using Kind = mola::LidarOdometry::AlignKind;
  for (const char * regular : {"16", "100"}) {
    set_env("MOLA_MAX_ICP_ITERATIONS", regular);
    set_env("MOLA_MAX_ICP_ITERATIONS_NO_MOTION_MODEL", "50");
    Fixture f;
    ::unsetenv("MOLA_MAX_ICP_ITERATIONS");
    ::unsetenv("MOLA_MAX_ICP_ITERATIONS_NO_MOTION_MODEL");
    const uint32_t n = static_cast<uint32_t>(std::stoul(regular));
    const auto & icp = f.liodom->params_.icp;
    EXPECT_EQ(icp.at(Kind::RegularOdometry).icp_parameters.maxIterations, n);
    EXPECT_EQ(icp.at(Kind::NoMotionModel).icp_parameters.maxIterations, std::max(n, 50U));
  }
}

// Settings changed from other threads (as a GUI does) apply while the LiDAR
// worker and the executor thread run, and their readers see consistent values.
TEST(Robustness, SettingsChangedWhileProcessing)
{
  Fixture f(true /*simplemap*/);
  f.feedScans(0, 3);

  std::atomic_bool done = false;
  std::thread spinThread([&]() {
    while (!done) {
      f.liodom->spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  std::thread settingsThread([&]() {
    for (int k = 0; !done; k++) {
      const std::string smFile = f.tmpBase + "_sm" + std::to_string(k % 2) + ".simplemap";
      f.liodom->enqueue_locked_request([&f, smFile]() {
        f.liodom->params_.simplemap.save_final_map_to_file = smFile;
        f.liodom->params_.estimated_trajectory.output_file = smFile + ".tum";
      });
      f.liodom->setTrajectoryVisualization(k % 2 == 0, {1.0f, 0.0f, 0.0f, 1.0f});
      f.liodom->setLocalMapColoring(mrpt::img::cmJET, k % 2 == 0 ? "z" : "intensity");
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });
  std::thread saveThread([&]() {
    while (!done) {
      f.liodom->saveEstimatedTrajectoryToFile();
      f.liodom->saveReconstructedMapToFile();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  f.feedScans(3, kNumScans);

  done = true;
  spinThread.join();
  settingsThread.join();
  saveThread.join();

  f.expectTrackedPath(kNumScans / 2);
}

// reset() replaces the whole state while other threads read the trajectory,
// the simplemap and the flags through the public, thread-safe accessors.
TEST(Robustness, ResetWhileReading)
{
  Fixture f(true /*simplemap*/);

  std::atomic_bool done = false;
  std::thread readerThread([&]() {
    while (!done) {
      (void)f.liodom->estimatedTrajectory();
      (void)f.liodom->reconstructedMap();
      (void)f.liodom->isActive();
      (void)f.liodom->isBusy();
    }
  });

  for (int r = 0; r < 3; r++) {
    f.feedScans(0, 5);
    f.liodom->reset();
  }
  f.feedScans(0, kNumScans);

  done = true;
  readerThread.join();

  f.expectTrackedPath(kNumScans / 2);
}

namespace
{
mrpt::obs::CObservationOdometry::Ptr odometryLabeled(const std::string & label, double t)
{
  auto obs = odometry(mrpt::poses::CPose2D(), t);
  obs->sensorLabel = label;
  return obs;
}

// A scan whose lazy-load file does not exist: loading it throws.
mrpt::obs::CObservationPointCloud::Ptr unreadableScan(double t)
{
  auto obs = mrpt::obs::CObservationPointCloud::Create();
  obs->sensorLabel = "lidar";
  obs->timestamp = mrpt::Clock::fromDouble(t);
  obs->setAsExternalStorage(
    "/nonexistent/scan.bin",
    mrpt::obs::CObservationPointCloud::ExternalStorageFormat::KittiBinFile);
  return obs;
}

mrpt::obs::CObservationIMU::Ptr nonFiniteImu(double t)
{
  auto obs = imu(kStartPose, t);
  obs->set(mrpt::obs::IMU_WZ, std::numeric_limits<double>::quiet_NaN());
  return obs;
}

mrpt::obs::CObservationGPS::Ptr nonFiniteCovarianceGnss(double t)
{
  auto obs = gnss(make_georef(), kStartPose, {0, 0}, 0.1, t);
  (*obs->covariance_enu)(0, 1) = std::numeric_limits<double>::quiet_NaN();
  return obs;
}
}  // namespace

// The gyroscope rotation prior is only used in full once the rotations of the
// scans show that both sensors share a clock, and never if they do not.
TEST(Robustness, GyroPriorChecksTheClock)
{
  constexpr double IMU_RATE = 200.0;  // [Hz]
  constexpr int NUM_SCANS = 120;

  // The sensor stays in place and turns back and forth:
  const auto yaw = [](double t) { return 0.35 * std::sin(1.9 * t) + 0.08 * std::sin(5.3 * t); };
  const auto yawRate = [&yaw](double t) { return (yaw(t + 1e-4) - yaw(t - 1e-4)) / 2e-4; };

  for (const double delay : {0.0, 0.1}) {
    // Before the fixture, whose log callback writes to them until its end:
    std::atomic_bool shared = false;
    std::atomic_bool wrong = false;
    std::atomic_int refused = 0;

    set_env("MOLA_GYRO_ROTATION_PRIOR", "true");
    Fixture f;
    ::unsetenv("MOLA_GYRO_ROTATION_PRIOR");

    f.liodom->setMinLoggingLevel(mrpt::system::LVL_INFO);
    f.liodom->logging_enable_console_output = false;
    f.liodom->logRegisterCallback([&](std::string_view msg, auto, auto, auto) {
      if (msg.find("clocks agree") != std::string_view::npos) {
        shared = true;
      }
      if (msg.find("prior NOT used") != std::string_view::npos) {
        wrong = true;
      }
      if (msg.find("more than the gyroscope allows") != std::string_view::npos) {
        refused++;
      }
    });

    const double tStart = scanTime(0);
    int nextImu = 0;
    // The gyroscope goes ahead of the scans, as in a real recording:
    const auto feed = [&](const int i, const double scanYaw, const bool turning) {
      const double tScan = 0.1 * i;
      for (; nextImu / IMU_RATE < tScan + 0.05; nextImu++) {
        const double t = nextImu / IMU_RATE;
        auto reading = imu(kStartPose, tStart + t + delay);
        reading->set(mrpt::obs::IMU_WX, 1e-3 * (nextImu % 3));
        reading->set(mrpt::obs::IMU_WY, 0);
        reading->set(mrpt::obs::IMU_WZ, turning ? yawRate(t) : 0.0);
        f.liodom->onNewObservation(reading);
      }
      const auto pose = kStartPose + mrpt::poses::CPose3D::FromYawPitchRoll(scanYaw, 0, 0);
      f.liodom->onNewObservation(scan(f.world, pose, tStart + tScan));
      wait_idle(*f.liodom);
    };
    int i = 0;
    for (; i < NUM_SCANS && !shared && !wrong; i++) {
      feed(i, yaw(0.1 * i), true);
    }
    EXPECT_EQ(shared, delay == 0) << "delay: " << delay;
    EXPECT_EQ(wrong, delay != 0) << "delay: " << delay;

    // At rest, and then a turn that the gyroscope has not seen: refused, unless
    // its clock is wrong, since its readings of the turn could be yet to come.
    const double lastYaw = yaw(0.1 * (i - 1));
    for (int k = 0; k < 15; k++, i++) {
      feed(i, lastYaw, false);
    }
    feed(i, lastYaw + mrpt::DEG2RAD(7.0), false);
    f.liodom->onQuit();
    EXPECT_EQ(refused > 0, delay == 0) << "delay: " << delay;
  }
}

// A scan that says that the sensor has turned while the gyroscope says that it is
// still must not be registered, however well it fits.
TEST(Robustness, RotationBeyondTheGyroscopeIsRefused)
{
  constexpr double IMU_RATE = 200.0;  // [Hz]
  constexpr int FIRST_TURNED = 10;

  for (const bool gyroTurns : {false, true}) {
    std::atomic_int refused = 0;
    set_env("MOLA_GYRO_ROTATION_PRIOR", "true");
    // Too weak to hold the registration by itself:
    set_env("MOLA_GYRO_ROTATION_PRIOR_SIGMA_DEG", "90");
    Fixture f;
    ::unsetenv("MOLA_GYRO_ROTATION_PRIOR");
    ::unsetenv("MOLA_GYRO_ROTATION_PRIOR_SIGMA_DEG");
    f.liodom->setMinLoggingLevel(mrpt::system::LVL_WARN);
    f.liodom->logging_enable_console_output = false;
    f.liodom->logRegisterCallback([&](std::string_view msg, auto, auto, auto) {
      if (msg.find("more than the gyroscope allows") != std::string_view::npos) {
        refused++;
      }
    });

    // 7 degrees in the 0.1 s before this scan:
    const double turn = mrpt::DEG2RAD(7.0);
    int nextImu = 0;
    for (int i = 0; i <= FIRST_TURNED; i++) {
      const double tScan = 0.1 * i;
      for (; nextImu / IMU_RATE < tScan + 0.05; nextImu++) {
        const double t = nextImu / IMU_RATE;
        const bool turning = gyroTurns && t > 0.1 * (FIRST_TURNED - 1) && t <= 0.1 * FIRST_TURNED;
        auto reading = imu(kStartPose, scanTime(0) + t);
        reading->set(mrpt::obs::IMU_WX, 1e-3 * (nextImu % 3));
        reading->set(mrpt::obs::IMU_WY, 0);
        reading->set(mrpt::obs::IMU_WZ, turning ? turn / 0.1 : 0.0);
        f.liodom->onNewObservation(reading);
      }
      const auto pose = i < FIRST_TURNED
                          ? kStartPose
                          : kStartPose + mrpt::poses::CPose3D::FromYawPitchRoll(turn, 0, 0);
      f.liodom->onNewObservation(scan(f.world, pose, scanTime(0) + tScan));
      wait_idle(*f.liodom);
    }
    // The last scan may still be in process:
    f.liodom->onQuit();
    EXPECT_EQ(refused, gyroTurns ? 0 : 1);
  }
}

// With several LiDARs, no correction of the rays is learned, neither from the ground
// nor from gravity, also in the scans where one of them is missing.
TEST(Robustness, RayCorrectionIsLearnedWithOneLidarOnly)
{
  constexpr int NUM_SCANS = 90;
  constexpr double IMU_PERIOD = 0.02;  // [s]
  struct Case
  {
    int configured = 1;
    int seen = 1;
  };
  for (const auto & c : {Case{1, 1}, Case{2, 2}, Case{2, 1}}) {
    const auto log = mrpt::system::getTempFileName() + "_rays.txt";
    set_env("MOLA_RAY_CORRECTION_LEARN", "on");
    set_env("MOLA_RAY_CORRECTION_GRAVITY", "true");
    set_env("MOLA_RAY_CORRECTION_LOG", log);
    set_env("MOLA_LIDAR_COUNT", std::to_string(c.configured));
    set_env("MOLA_LIDAR_NAME", "lidar.*");
    {
      Fixture f;
      for (int i = 0; i < NUM_SCANS; i++) {
        for (double t = 0; t < 0.1; t += IMU_PERIOD) {
          auto reading = imu(kStartPose, scanTime(i) + t);
          reading->set(mrpt::obs::IMU_X_ACC, 0);
          reading->set(mrpt::obs::IMU_Y_ACC, 0);
          reading->set(mrpt::obs::IMU_Z_ACC, 9.81);
          f.liodom->onNewObservation(reading);
        }
        for (int k = 0; k < c.seen; k++) {
          const auto obs = scan(f.world, kStartPose, scanTime(i));
          obs->sensorLabel = k == 0 ? "lidar" : "lidar2";
          f.liodom->onNewObservation(obs);
        }
        wait_idle(*f.liodom);
      }
      f.liodom->onQuit();
    }
    for (const char * name :
         {"MOLA_RAY_CORRECTION_LEARN", "MOLA_RAY_CORRECTION_GRAVITY", "MOLA_RAY_CORRECTION_LOG",
          "MOLA_LIDAR_COUNT", "MOLA_LIDAR_NAME"}) {
      ::unsetenv(name);
    }
    std::ifstream file(log);
    ASSERT_TRUE(file.is_open());
    int readings = 0;
    for (std::string line; std::getline(file, line);) {
      readings += line.find("# gravity") == 0 ? 1 : 0;
    }
    if (c.configured == 1) {
      EXPECT_GT(readings, 1);
    } else {
      EXPECT_EQ(readings, 0) << c.seen << " LiDARs seen";
    }
  }
}

// Malformed input (an observation of the wrong class for its sensor label, an
// unreadable scan, non-finite readings) must be dropped and counted, not stop
// the odometry.
TEST(Robustness, InvalidInputIsDropped)
{
  Fixture f;
  f.feedScans(0, 5);

  f.liodom->onNewObservation(odometryLabeled("imu", scanTime(5) - 0.05));
  f.liodom->onNewObservation(odometryLabeled("gps", scanTime(5) - 0.04));
  f.liodom->onNewObservation(nonFiniteImu(scanTime(5) - 0.03));
  f.liodom->onNewObservation(nonFiniteCovarianceGnss(scanTime(5) - 0.025));
  f.liodom->onNewObservation(unreadableScan(scanTime(5) - 0.02));
  wait_idle(*f.liodom);  // else the scan worker may drop it, unprocessed, for the next one
  f.liodom->onNewObservation(odometryLabeled("lidar", scanTime(5) - 0.01));
  wait_idle(*f.liodom);
  EXPECT_EQ(f.liodom->invalidInputCount(), 6U);

  f.feedScans(5, kNumScans - 5);
  f.expectTrackedPath(kNumScans / 2);
  ASSERT_GE(f.liodom->estimatedTrajectory().size(), static_cast<size_t>(kNumScans - 5));
}

// The same for the very first scan, before anything has been initialized.
TEST(Robustness, UnreadableFirstScanIsDropped)
{
  Fixture f;
  f.liodom->onNewObservation(unreadableScan(scanTime(0) - 0.1));
  wait_idle(*f.liodom);
  EXPECT_EQ(f.liodom->invalidInputCount(), 1U);

  f.feedScans(0, kNumScans);
  ASSERT_GE(f.liodom->estimatedTrajectory().size(), static_cast<size_t>(kNumScans - 5));
}

// The same checks apply to a dedicated attitude IMU.
TEST(Robustness, InvalidAttitudeImuIsDropped)
{
  set_env("MOLA_ATTITUDE_IMU_NAME", "attitude_imu");
  Fixture f;
  ::unsetenv("MOLA_ATTITUDE_IMU_NAME");

  auto bad = nonFiniteImu(scanTime(0) - 0.1);
  bad->sensorLabel = "attitude_imu";
  f.liodom->onNewObservation(bad);
  f.liodom->onNewObservation(odometryLabeled("attitude_imu", scanTime(0) - 0.05));
  EXPECT_EQ(f.liodom->invalidInputCount(), 2U);

  f.feedScans(0, kNumScans);
  f.expectTrackedPath(kNumScans / 2);
}

// Getters, diagnostics and parameter changes are called from the ROS executor,
// which also serves the sensor subscriptions: they must not wait while a slow
// scan (or a global search, or a map load) holds the state.
TEST(Robustness, StatusDoesNotWaitForSlowScans)
{
  using namespace std::chrono_literals;

  Fixture f;
  f.feedScans(0, 5);
  const auto before = f.liodom->lastEstimatedState();
  ASSERT_TRUE(before.has_value());

  // Holds the state lock for a while, as a slow scan does:
  std::promise<void> started;
  auto startedFut = started.get_future();
  f.liodom->enqueue_locked_request([&started]() {
    started.set_value();
    std::this_thread::sleep_for(2s);
  });
  std::thread spinner([&]() { f.liodom->spinOnce(); });
  startedFut.wait();

  const auto t0 = std::chrono::steady_clock::now();
  const auto st = f.liodom->lastEstimatedState();
  (void)f.liodom->lastIcpQuality();
  std::vector<mola::DiagnosticStatusMsg> diag;
  static_cast<mola::DiagnosticsProvider &>(*f.liodom).getDiagnostics(diag);
  f.liodom->changeParameters(mrpt::containers::yaml::FromText("mapping_enabled: false"));
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  spinner.join();
  EXPECT_LT(std::chrono::duration<double>(elapsed).count(), 0.5);

  ASSERT_TRUE(st.has_value());
  EXPECT_NEAR((std::get<0>(*st).mean - std::get<0>(*before).mean).norm(), 0.0, 1e-9);
  EXPECT_FALSE(diag.empty());

  // The parameter change is applied by the next request drain:
  f.liodom->spinOnce();
  EXPECT_FALSE(f.liodom->params_.local_map_updates.enabled);
}

// The local map is copied out on a worker thread, and only once there is a
// subscriber: until then the update stays pending, not lost.
TEST(Robustness, LocalMapIsPublishedOnceSubscribed)
{
  using namespace std::chrono_literals;

  for (const char * mapClass : {"mola::KeyframePointCloudMap", "mola::IncrementalPointCloud"}) {
    // Declared before the fixture, so they outlive its publishing worker:
    std::mutex mtx;
    std::map<std::string, mrpt::maps::CMetricMap::ConstPtr> received;

    set_env("MOLA_PUBLISH_LOCAL_MAP_UPDATES_EVERY_N", "1");
    set_env("MOLA_LOCALMAP_CLASS", mapClass);
    Fixture f;
    ::unsetenv("MOLA_PUBLISH_LOCAL_MAP_UPDATES_EVERY_N");
    ::unsetenv("MOLA_LOCALMAP_CLASS");

    f.feedScans(0, 10);

    f.liodom->subscribeToMapUpdates([&](const mola::MapSourceBase::MapUpdate & mu) {
      std::lock_guard<std::mutex> lck(mtx);
      received[mu.map_name] = mu.map;
    });
    {
      // Nothing was published without a subscriber, so nothing is replayed:
      std::lock_guard<std::mutex> lck(mtx);
      EXPECT_EQ(received.count("localmap"), 0U) << mapClass;
    }

    f.feedScan(10);

    bool gotMap = false;
    for (int i = 0; i < 500 && !gotMap; i++) {
      {
        std::lock_guard<std::mutex> lck(mtx);
        gotMap = received.count("localmap") != 0;
      }
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(gotMap) << mapClass;
    std::lock_guard<std::mutex> lck(mtx);
    const auto & map = received["localmap"];
    ASSERT_TRUE(map) << mapClass;
    EXPECT_FALSE(map->isEmpty()) << mapClass;
    // Point maps are sent as a plain copy:
    if (const auto pts = std::dynamic_pointer_cast<const mrpt::maps::CPointsMap>(map); pts) {
      EXPECT_GT(pts->size(), 1000U) << mapClass;
    }
  }
}

namespace
{
// Local-map diagnostics of a freshly fed pipeline, as a key to value map.
std::map<std::string, std::string> localMapDiagnostics()
{
  Fixture f;
  f.feedScans(0, 5);

  std::vector<mola::DiagnosticStatusMsg> diag;
  static_cast<mola::DiagnosticsProvider &>(*f.liodom).getDiagnostics(diag);

  const auto it = std::find_if(
    diag.begin(), diag.end(), [](const auto & s) { return s.name == "LidarOdometry: Local Map"; });
  EXPECT_NE(it, diag.end());

  std::map<std::string, std::string> values;
  if (it != diag.end()) {
    for (const auto & kv : it->values) {
      values[kv.key] = kv.value;
    }
  }
  return values;
}
}  // namespace

// A keyframe map is not a points map: its size has no cheap generic query, so
// diagnostics must say so rather than report 0 points.
TEST(Robustness, LocalMapDiagnosticsPointsKeyframeMap)
{
  set_env("MOLA_LOCALMAP_CLASS", "mola::KeyframePointCloudMap");
  const auto values = localMapDiagnostics();
  ::unsetenv("MOLA_LOCALMAP_CLASS");

  EXPECT_EQ(values.at("points.localmap"), "n/a");
  EXPECT_EQ(values.at("total_points"), "n/a");
}

// The default local map is an incremental points map, whose size is known, and
// a map of cells, which holds no points.
TEST(Robustness, LocalMapDiagnosticsPointsDefault)
{
  ::unsetenv("MOLA_LOCALMAP_CLASS");
  const auto values = localMapDiagnostics();

  // Not with a mola older than the map of cells:
  if (const auto cells = values.find("points.cells"); cells != values.end()) {
    EXPECT_EQ(values.at("num_layers"), "2");
    EXPECT_EQ(cells->second, "n/a");
  }
  EXPECT_NE(values.at("points.localmap"), "n/a");
  EXPECT_EQ(values.at("total_points"), values.at("points.localmap"));
}

// Registration is lost while the motion model still predicts; once the
// predictions expire, the stall recovery restarts the local map: with
// restart_at_last_pose (the default), at the last output pose, which keeps the
// motion predicted meanwhile; without it, at the last registered pose.
TEST(Robustness, StallRecoveryRestartPose)
{
  for (const bool atLastPose : {false, true}) {
    SCOPED_TRACE(atLastPose ? "at the last output pose" : "at the last registered pose");
    // Declared before the fixture: the module still logs while destroyed.
    std::atomic_int recoveries = 0;
    Fixture f;
    f.liodom->params_.stall_recovery.restart_at_last_pose = atLastPose;

    f.liodom->setVerbosityLevelForCallbacks(mrpt::system::LVL_WARN);
    f.liodom->logRegisterCallback([&](std::string_view msg, auto, auto, auto) {
      if (msg.find("Registration stalled") != std::string_view::npos) {
        recoveries++;
        EXPECT_NE(
          msg.find(atLastPose ? "at the last output pose" : "at the last registered pose"),
          std::string_view::npos);
      }
    });

    constexpr int kGood = 15;
    f.feedScans(0, kGood);
    const auto lastRegistered = poseAt(f.liodom->estimatedTrajectory(), scanTime(kGood - 1));

    int recoveryScan = -1;
    for (int i = kGood; i < kNumScans + 10 && recoveryScan < 0; i++) {
      f.liodom->onNewObservation(unmatchableScan(scanTime(i)));
      wait_idle(*f.liodom);
      if (recoveries > 0) {
        recoveryScan = i;
      }
    }
    ASSERT_GE(recoveryScan, 0) << "no stall recovery";
    EXPECT_EQ(recoveries, 1);

    // Stalled scans add no pose, so the last output pose is the newest one:
    const auto lastOutput = mrpt::poses::CPose3D(f.liodom->estimatedTrajectory().rbegin()->second);

    // The next scan starts the new map at the restart pose:
    f.feedScan(recoveryScan + 1);
    const auto restart = poseAt(f.liodom->estimatedTrajectory(), scanTime(recoveryScan + 1));

    // The predictions moved the pose before they expired:
    EXPECT_GT(lastOutput.distanceTo(lastRegistered), 0.5);
    const auto & expected = atLastPose ? lastOutput : lastRegistered;
    EXPECT_NEAR(restart.distanceTo(expected), 0.0, 1e-6);
  }
}
