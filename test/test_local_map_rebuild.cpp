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
 * @file   test_local_map_rebuild.cpp
 * @brief  The local map rebuilt from the keyframes of a central map, after one
 *         of its corrections: on a synthetic hall, with a central map that also
 *         has keyframes of an earlier visit to a place this run has not seen,
 *         at poses other than where their scans were taken (as corrected) for
 *         a point cloud local map.
 */

#include <gtest/gtest.h>
#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mola_yaml/yaml_helpers.h>
#include <mp2p_icp/metricmap.h>
#include <mrpt/core/get_env.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/system/filesystem.h>

#include <chrono>
#include <condition_variable>
#include <future>
#include <mutex>
#include <thread>

#include "synthetic_world.h"

#if defined(MOLA_LO_HAS_LOCAL_MAP_REBUILD)

namespace mola
{
/** A central map like a global mapper: it keeps the keyframes pushed by LO,
 *  plus some of an earlier visit, and gives them back with the poses it has,
 *  in its own map frame (offset from LO's). */
class MockCentralMap : public ExecutableBase,
                       public SharedKeyframeMap,
                       public LocalMapCorrectionSource
{
  DEFINE_MRPT_OBJECT(MockCentralMap, mola)

public:
  MockCentralMap() = default;
  ~MockCentralMap() override = default;

  void initialize(const mrpt::containers::yaml &) override {}
  void spinOnce() override {}

  std::optional<KeyFrameID> requestInsertKeyframe(const KeyframeInsertRequest & req) override
  {
    auto lck = mrpt::lockHelper(mtx_);
    kfs_.push_back(
      {req.timestamp, MAP_FROM_ODOM + req.pose_in_source.mean, req.observations,
       req.source_frame_id});
    return kfs_.size() - 1;
  }

  /// A keyframe of an earlier visit, in the same frame as LO's.
  void add_earlier_keyframe(const mrpt::poses::CPose3D & pose, mrpt::obs::CSensoryFrame sf)
  {
    auto lck = mrpt::lockHelper(mtx_);
    earlier_.push_back(
      {mrpt::Clock::fromDouble(1.0), MAP_FROM_ODOM + pose, std::move(sf), "other"});
  }

  [[nodiscard]] std::size_t pushed_count() const
  {
    auto lck = mrpt::lockHelper(mtx_);
    return kfs_.size();
  }

  [[nodiscard]] mrpt::obs::CSensoryFrame pushed_keyframe(std::size_t i) const
  {
    auto lck = mrpt::lockHelper(mtx_);
    return kfs_.at(i).sf;
  }

  void correct()
  {
    LocalMapCorrection c;
    c.new_loop_closures = 1;
    advertise_local_map_correction(c);
  }

  /// From now on, a request for the keyframes waits for release_keyframe_requests().
  void hold_keyframe_requests()
  {
    auto lck = mrpt::lockHelper(hold_mtx_);
    hold_ = true;
  }

  /// Waits for a request for the keyframes to be on hold. False on timeout.
  [[nodiscard]] bool wait_for_held_request(const std::chrono::seconds & timeout)
  {
    std::unique_lock<std::mutex> lck(hold_mtx_);
    return hold_cv_.wait_for(lck, timeout, [this]() { return request_on_hold_; });
  }

  void release_keyframe_requests()
  {
    {
      auto lck = mrpt::lockHelper(hold_mtx_);
      hold_ = false;
    }
    hold_cv_.notify_all();
  }

private:
  struct Kf
  {
    mrpt::Clock::time_point stamp;
    mrpt::poses::CPose3D pose;  ///< in the central map frame
    mrpt::obs::CSensoryFrame sf;
    std::string source;
  };

  /// The central map frame differs from LO's: only relative poses can match.
  inline static const mrpt::poses::CPose3D MAP_FROM_ODOM =
    mrpt::poses::CPose3D::FromXYZYawPitchRoll(50.0, -20.0, 1.0, 0.7, 0.0, 0.0);

  [[nodiscard]] std::optional<std::vector<LocalMapKeyframe>> local_map_keyframes_impl(
    KeyFrameID reference, double radius) const override
  {
    {
      std::unique_lock<std::mutex> lckHold(hold_mtx_);
      if (hold_) {
        request_on_hold_ = true;
        hold_cv_.notify_all();
        hold_cv_.wait(lckHold, [this]() { return !hold_; });
        request_on_hold_ = false;
      }
    }
    auto lck = mrpt::lockHelper(mtx_);
    if (reference >= kfs_.size()) {
      return std::nullopt;
    }
    const auto & ref = kfs_.at(reference).pose;
    std::vector<LocalMapKeyframe> out;
    const auto add = [&](const Kf & kf, KeyFrameID id) {
      if ((kf.pose.translation() - ref.translation()).norm() > radius) {
        return;
      }
      LocalMapKeyframe k;
      k.id = id;
      k.timestamp = kf.stamp;
      k.source_frame_id = kf.source;
      k.pose_from_reference = kf.pose - ref;
      k.observations = kf.sf;
      out.push_back(std::move(k));
    };
    for (std::size_t i = 0; i < earlier_.size(); i++) {
      add(earlier_[i], kfs_.size() + i);
    }
    for (std::size_t i = 0; i < kfs_.size(); i++) {
      add(kfs_[i], i);
    }
    return out;
  }

  mutable std::mutex mtx_;
  std::vector<Kf> kfs_;
  std::vector<Kf> earlier_;

  mutable std::mutex hold_mtx_;
  mutable std::condition_variable hold_cv_;
  bool hold_ = false;
  mutable bool request_on_hold_ = false;
};

IMPLEMENTS_MRPT_OBJECT(MockCentralMap, ExecutableBase, mola)
}  // namespace mola

namespace
{
using namespace lo_test;
using mrpt::poses::CPose3D;

void set_env(const std::string & name, const std::string & value)
{
  ::setenv(name.c_str(), value.c_str(), 1);
}

/// Points of the map within an axis-aligned box.
std::size_t points_in_box(
  const mp2p_icp::metric_map_t & mm, const mrpt::math::TPoint3D & lo,
  const mrpt::math::TPoint3D & hi)
{
  std::size_t n = 0;
  for (const auto & [name, layer] : mm.layers) {
    const auto * pts = mp2p_icp::MapToPointsMap(*layer);
    if (pts == nullptr) {
      continue;
    }
    for (std::size_t i = 0; i < pts->size(); i++) {
      mrpt::math::TPoint3D p;
      pts->getPoint(i, p);
      if (p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z) {
        n++;
      }
    }
  }
  return n;
}

}  // namespace

void reuses_earlier_visit_without_pose_jump(const std::string & pipelineFile, bool pointCloudMap)
{
  // The same sensor noise in every run:
  mrpt::random::Randomize(1234);

  const auto world = unique_hall();
  // A diagonal run, so the reference keyframe is rotated:
  constexpr double YAW_DEG = 20.0;
  const auto p0 = CPose3D::FromXYZYawPitchRoll(3.0, 10.5, 0, mrpt::DEG2RAD(YAW_DEG), 0, 0);

  set_env("MOLA_MAPPING_ENABLED", "true");
  set_env("MOLA_LO_PUBLISH_REF_FRAME", "odom");
  set_env("MOLA_LOAD_MM", "");
  set_env("MOLA_LO_INITIAL_LOCALIZATION_METHOD", "InitLocalization::FixedPose");
  set_env("MOLA_INITIAL_X", std::to_string(p0.x()));
  set_env("MOLA_INITIAL_Y", std::to_string(p0.y()));
  set_env("MOLA_INITIAL_YAW", std::to_string(YAW_DEG));

  auto liodom = mola::LidarOdometry::Create();
  auto stateEstimator = mola::state_estimation_simple::StateEstimationSimple::Create();
  auto central = std::make_shared<mola::MockCentralMap>();
  mola::MinimalModuleContainer moduleContainer = {{liodom, stateEstimator, central}};

  // A pillar side only visible from the north (the run goes south of it). For
  // a point cloud map, the central map has the earlier keyframes 0.3 m north of
  // where their scans were taken, so that side must appear in the rebuilt map
  // 0.3 m north too. Other map classes merge both visits where they overlap,
  // and two copies of the hall 0.3 m apart would pull the odometry between
  // them: for those, the earlier keyframes are where their scans were taken.
  constexpr double PILLAR_X = 35.0;
  constexpr double PILLAR_NORTH_Y = 21.3;
  const double shiftY = pointCloudMap ? 0.3 : 0.0;
  const mrpt::math::TPoint3D trueFaceLo(PILLAR_X - 0.2, PILLAR_NORTH_Y - 0.1, 0.3);
  const mrpt::math::TPoint3D trueFaceHi(PILLAR_X + 0.2, PILLAR_NORTH_Y + 0.1, 2.5);
  const mrpt::math::TPoint3D shiftedFaceLo(PILLAR_X - 0.2, PILLAR_NORTH_Y + shiftY - 0.1, 0.3);
  const mrpt::math::TPoint3D shiftedFaceHi(PILLAR_X + 0.2, PILLAR_NORTH_Y + shiftY + 0.1, 2.5);
  for (const auto & pose :
       {CPose3D::FromXYZYawPitchRoll(37.0, 23.0, 0, M_PI, 0, 0),
        CPose3D::FromXYZYawPitchRoll(33.0, 23.0, 0, M_PI, 0, 0)}) {
    mrpt::obs::CSensoryFrame sf;
    sf.insert(scan(world, pose, 1.0));
    central->add_earlier_keyframe(CPose3D::FromTranslation(0, shiftY, 0) + pose, sf);
  }

  stateEstimator->setMinLoggingLevel(mrpt::system::LVL_WARN);
  stateEstimator->initialize(
    mola::load_yaml_file(mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML")));
  liodom->setMinLoggingLevel(mrpt::system::LVL_WARN);
  liodom->initialize(mola::load_yaml_file(pipelineFile));
  liodom->params_.simplemap.generate = false;
  liodom->params_.estimated_trajectory.output_file.clear();
  liodom->params_.lidar_sensor_labels.assign(1, std::regex("lidar"));

  // Straight ahead at 2 m/s, the wheel odometry being the truth:
  double t = 0;
  auto drive = [&](int steps) {
    for (int i = 0; i < steps; i++) {
      const auto p = p0 + CPose3D::FromTranslation(0.2 * (t * 10), 0, 0);
      liodom->onNewObservation(odometry(mrpt::poses::CPose2D(p), t));
      liodom->onNewObservation(scan(world, p, t));
      wait_idle(*liodom);
      liodom->spinOnce();
      t += 0.1;
    }
  };
  drive(40);
  ASSERT_GT(central->pushed_count(), 2U);

  // The keyframe metadata holds the bounding box as a vector, with no quotes in the string:
  {
    const auto sf = central->pushed_keyframe(0);
    const auto c =
      sf.getObservationBySensorLabelAs<mrpt::obs::CObservationComment::Ptr>("metadata");
    ASSERT_TRUE(c);
    const auto y = mrpt::containers::yaml::FromText(c->text);
    ASSERT_TRUE(y.has("frame_bbox_min"));
    ASSERT_TRUE(y["frame_bbox_min"].isScalar()) << c->text;
    const auto bboxMin = y["frame_bbox_min"].as<std::string>();
    EXPECT_NO_THROW((void)mrpt::math::TPoint3D::FromString(bboxMin)) << bboxMin;
  }

  // LO tracks the vehicle before the rebuild:
  {
    const auto traj = liodom->estimatedTrajectory();
    ASSERT_FALSE(traj.empty());
    const CPose3D last(traj.rbegin()->second);
    const auto truth = p0 + CPose3D::FromTranslation(0.2 * 39, 0, 0);
    const double err = (last.translation() - truth.translation()).norm();
    std::cout << "Position error before the rebuild: " << err << " m\n";
    ASSERT_LT(err, 0.10);
  }

  const auto before = save_local_map(*liodom);
  const auto nTrueBefore = points_in_box(before, trueFaceLo, trueFaceHi);
  const auto nShiftedBefore = points_in_box(before, shiftedFaceLo, shiftedFaceHi);

  // The vehicle goes on while the map is rebuilt in the background. The
  // rebuild waits for its keyframes during a fixed number of scans, so the run
  // does not depend on how fast each thread is:
  constexpr int SCANS_DURING_REBUILD = 3;
  int steps = 40;
  central->hold_keyframe_requests();
  central->correct();
  const bool rebuildStarted = central->wait_for_held_request(std::chrono::seconds(60));
  if (rebuildStarted) {
    drive(SCANS_DURING_REBUILD);
    steps += SCANS_DURING_REBUILD;
  }
  central->release_keyframe_requests();
  ASSERT_TRUE(rebuildStarted);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (liodom->localMapRebuildCount() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(liodom->localMapRebuildCount(), 1U);

  const auto after = save_local_map(*liodom);
  const auto nTrueAfter = points_in_box(after, trueFaceLo, trueFaceHi);
  const auto nShiftedAfter = points_in_box(after, shiftedFaceLo, shiftedFaceHi);
  std::cout << "Local map before the rebuild: " << before.contents_summary()
            << ", hidden pillar side points " << nTrueBefore << " (shifted: " << nShiftedBefore
            << "); after: " << after.contents_summary() << ", " << nTrueAfter << " ("
            << nShiftedAfter << ")\n";
  if (pointCloudMap) {
    EXPECT_EQ(nTrueBefore + nShiftedBefore, 0U);
    EXPECT_EQ(nTrueAfter, 0U);
    EXPECT_GT(nShiftedAfter, 10U);
  }

  // On the rebuilt map, the odometry goes on without a jump:
  drive(30);
  steps += 30;
  const auto traj = liodom->estimatedTrajectory();
  ASSERT_GT(traj.size(), 60U);
  double maxStep = 0;
  std::optional<CPose3D> prev;
  for (const auto & [stamp, pose] : traj) {
    const CPose3D p(pose);
    if (prev) {
      maxStep = std::max(maxStep, (p.translation() - prev->translation()).norm());
    }
    prev = p;
  }
  const auto truthEnd = p0 + CPose3D::FromTranslation(0.2 * (steps - 1), 0, 0);
  const double endErr = (prev->translation() - truthEnd.translation()).norm();
  std::cout << "Max step between scans " << maxStep << " m, end position error " << endErr
            << " m\n";
  EXPECT_LT(maxStep, 0.3);
  EXPECT_LT(endErr, 0.10);
  EXPECT_EQ(liodom->localMapRebuildCount(), 1U);
}

TEST(LocalMapRebuild, ReusesEarlierVisitWithoutPoseJump)
{
  // A point cloud local map (IncrementalPointCloud):
  reuses_earlier_visit_without_pose_jump(mrpt::get_env<std::string>("LO_PIPELINE_YAML"), true);
}

TEST(LocalMapRebuild, RebuildsNdtMapWithoutPoseJump)
{
  // A local map that is not a point cloud (keyframes go in from their own
  // poses), whose points cannot be counted here:
  const auto f =
    mrpt::system::extractFileDirectory(mrpt::get_env<std::string>("LO_PIPELINE_YAML")) +
    "/lidar3d-ndt.yaml";
  reuses_earlier_visit_without_pose_jump(f, false);
}

// The lists that act between keyframes start over with the rebuilt map: that of the cells
// takes the next scan, and that of the point map still none, since there is no IMU.
TEST(LocalMapRebuild, BetweenKeyframesAfterIt)
{
  const auto p0 = CPose3D::FromXYZYawPitchRoll(3.0, 14.0, 0, 0, 0, 0);
  set_env("MOLA_LO_INITIAL_LOCALIZATION_METHOD", "InitLocalization::FixedPose");
  set_env("MOLA_INITIAL_X", std::to_string(p0.x()));
  set_env("MOLA_INITIAL_Y", std::to_string(p0.y()));
  set_env("MOLA_INITIAL_YAW", "0");
  set_env("MOLA_MIN_XYZ_BETWEEN_MAP_UPDATES", "1.5");
  const auto cfg = mola::load_yaml_file(mrpt::get_env<std::string>("LO_PIPELINE_YAML"));
  ::unsetenv("MOLA_MIN_XYZ_BETWEEN_MAP_UPDATES");
  if (!cfg.has("insert_observation_between_keyframes_2")) {
    GTEST_SKIP() << "Nothing between keyframes in this pipeline";
  }
  mrpt::random::Randomize(1234);

  auto liodom = mola::LidarOdometry::Create();
  auto stateEstimator = mola::state_estimation_simple::StateEstimationSimple::Create();
  auto central = std::make_shared<mola::MockCentralMap>();
  mola::MinimalModuleContainer moduleContainer = {{liodom, stateEstimator, central}};
  stateEstimator->initialize(
    mola::load_yaml_file(mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML")));
  liodom->setMinLoggingLevel(mrpt::system::LVL_WARN);
  liodom->initialize(cfg);
  liodom->params_.simplemap.generate = false;
  liodom->params_.estimated_trajectory.output_file.clear();

  const auto world = unique_hall();
  int next = 0;
  const auto drive = [&](int scans) {
    for (int i = 0; i < scans; i++, next++) {
      const auto p = p0 + CPose3D::FromTranslation(0.2 * next, 0, 0);
      liodom->onNewObservation(odometry(mrpt::poses::CPose2D(p), 0.1 * next));
      liodom->onNewObservation(scan(world, p, 0.1 * next));
      wait_idle(*liodom);
      liodom->spinOnce();
    }
  };
  // The points of the point map, and the scans of the cells:
  const auto content = [&]() {
    const auto mm = save_local_map(*liodom);
    const auto cells = mm.layers.at("cells")->asString();
    return std::make_pair(
      mp2p_icp::MapToPointsMap(*mm.layers.at("localmap"))->size(),
      cells.substr(cells.rfind(" scans=")));
  };

  // Until shortly after a keyframe:
  drive(16);
  central->correct();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (liodom->localMapRebuildCount() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(liodom->localMapRebuildCount(), 1U);

  const auto rebuilt = content();
  drive(1);
  const auto first = content();
  EXPECT_EQ(first.first, rebuilt.first);
  EXPECT_NE(first.second, rebuilt.second);
  drive(2);
  EXPECT_EQ(content(), first);
}

#else
TEST(LocalMapRebuild, Skipped) { GTEST_SKIP() << "mola_kernel without LocalMapCorrectionSource"; }
#endif

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
