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
 * @file   test_map_frame_relevel.cpp
 * @brief  The map-frame change must be a pure gauge change
 * @author Jose Luis Blanco Claraco
 */

#include <gtest/gtest.h>
#include <mola_imu_preintegration/MapGravityEstimator.h>
#include <mola_lidar_odometry/KeyframeDecider.h>
#include <mola_lidar_odometry/MapFrameRelevel.h>
#include <mp2p_icp/MetricMapMergeCapable.h>
#include <mrpt/maps/COccupancyGridMap2D.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/Lie/SO.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <random>
#include <type_traits>
#include <vector>

// The cell layer of the dual-layer local map, when this mola provides it:
#if __has_include(<mola_metric_maps/VoxelStatsMap.h>)
#include <mola_metric_maps/VoxelStatsMap.h>
#define MOLA_LO_TEST_HAS_VOXEL_STATS_MAP
#endif

// The other map classes of the shipped pipelines, all in the same package:
#if __has_include(<mola_metric_maps/TSDF.h>)
#include <mola_metric_maps/IncrementalPointCloud.h>
#include <mola_metric_maps/KeyframePointCloudMap.h>
#include <mola_metric_maps/TSDF.h>
#include <mp2p_icp/IcpPrepareCapable.h>
#define MOLA_LO_TEST_HAS_METRIC_MAPS
#endif

namespace
{
/** A moderately curved walk with changing attitude, so that a bug that only
 *  cancels on straight, level motion cannot hide. */
std::vector<mrpt::poses::CPose3D> makeTrajectory()
{
  std::vector<mrpt::poses::CPose3D> out;
  for (int i = 0; i < 25; i++) {
    const double s = 0.1 * i;
    out.push_back(mrpt::poses::CPose3D::FromXYZYawPitchRoll(
      3.0 * s, 1.5 * s * s, 0.4 * std::sin(s), 0.3 * s, 0.05 * std::cos(s), -0.07 * s));
  }
  return out;
}

/** A tilt of ~9 deg with a roll component, i.e. the size of the map lean this
 *  feature exists to remove. */
mrpt::poses::CPose3D theCorrection()
{
  return mrpt::poses::CPose3D::FromYawPitchRoll(0.0, mrpt::DEG2RAD(7.0), mrpt::DEG2RAD(-5.5));
}

double rotAngle(const mrpt::poses::CPose3D & p)
{
  return mrpt::poses::Lie::SO<3>::log(p.getRotationMatrix()).norm();
}

void expectSamePose(const mrpt::poses::CPose3D & a, const mrpt::poses::CPose3D & b, double tol)
{
  const auto d = a - b;
  EXPECT_NEAR(d.translation().norm(), 0.0, tol);
  EXPECT_NEAR(rotAngle(d), 0.0, tol);
}

/** Adds a layer that cannot change its frame to a map with a layer of points,
 *  and checks that the re-level is refused without moving those points. */
void expectRefusedAndUntouched(const mrpt::maps::CMetricMap::Ptr & unsupportedLayer)
{
  const mrpt::math::TPoint3D original(1.0, 2.0, 3.0);
  auto pts = mrpt::maps::CSimplePointsMap::Create();
  pts->insertPoint(original);

  // Layers are visited in alphabetical order, so the points come first:
  mp2p_icp::metric_map_t mm;
  mm.layers["localmap"] = pts;
  mm.layers["zz_unsupported"] = unsupportedLayer;

  EXPECT_FALSE(mola::can_transform_to_new_map_frame(mm));
  EXPECT_THROW(mola::transform_to_new_map_frame(mm, theCorrection()), std::exception);

  ASSERT_EQ(pts->size(), 1U);
  mrpt::math::TPoint3D q;
  pts->getPoint(0, q.x, q.y, q.z);
  EXPECT_EQ(q, original);
}

/** A points map that is also merge-capable, and tells how it was moved. */
class MergeCapablePointsMap : public mrpt::maps::CSimplePointsMap,
                              public mp2p_icp::MetricMapMergeCapable
{
public:
  void merge_with(
    const mp2p_icp::MetricMapMergeCapable &, const std::optional<mrpt::poses::CPose3D> &) override
  {
  }

  void transform_map_left_multiply(const mrpt::poses::CPose3D & b) override
  {
    calls++;
    changeCoordinatesReference(b);
  }

  int calls = 0;
};

#if defined(MOLA_LO_TEST_HAS_METRIC_MAPS)
/** Moves a local map holding one scan, and checks that every point is found at
 *  its new place by the search structures of the map. */
template <class MAP>
void expectSearchFollowsTheFrame(const std::shared_ptr<MAP> & map)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> U(-10.0f, 10.0f);
  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = mrpt::maps::CSimplePointsMap::Create();
  std::vector<mrpt::math::TPoint3D> original;
  for (int i = 0; i < 500; i++) {
    original.emplace_back(U(rng), U(rng), U(rng));
    obs.pointcloud->insertPoint(original.back());
  }
  ASSERT_TRUE(map->insertObservation(obs));

  const auto expectFoundAt = [&](const mrpt::poses::CPose3D & frame) {
    if (auto prep = std::dynamic_pointer_cast<mp2p_icp::IcpPrepareCapable>(map); prep) {
      prep->icp_get_prepared_as_global(mrpt::poses::CPose3D::Identity());
    }
    for (const auto & p : original) {
      mrpt::math::TPoint3Df found;
      float distSqr = 0;
      uint64_t idx = 0;
      ASSERT_TRUE(
        map->nn_single_search(frame.composePoint(p).template cast<float>(), found, distSqr, idx));
      EXPECT_LT(std::sqrt(distSqr), 1e-4f);
    }
  };
  // Searched before the change too, so there is an index of the old frame:
  expectFoundAt(mrpt::poses::CPose3D::Identity());

  mp2p_icp::metric_map_t mm;
  mm.layers["localmap"] = map;
  ASSERT_TRUE(mola::can_transform_to_new_map_frame(mm));
  mola::transform_to_new_map_frame(mm, theCorrection());

  expectFoundAt(theCorrection());
}
#endif
}  // namespace

TEST(MapFrameRelevel, TrajectoryRelativePosesArePreserved)
{
  const auto poses = makeTrajectory();
  const auto b = theCorrection();

  mrpt::poses::CPose3DInterpolator traj;
  for (size_t i = 0; i < poses.size(); i++) {
    traj.insert(mrpt::Clock::fromDouble(1000.0 + 0.1 * i), poses[i].asTPose());
  }

  mola::transform_to_new_map_frame(traj, b);

  ASSERT_EQ(traj.size(), poses.size());

  size_t i = 0;
  std::vector<mrpt::poses::CPose3D> newPoses;
  for (const auto & [t, p] : traj) {
    const mrpt::poses::CPose3D pNew(p);
    // Global poses moved exactly by the gauge rotation:
    expectSamePose(pNew, b + poses[i], 1e-9);
    newPoses.push_back(pNew);
    i++;
  }

  // ... and every relative pose is untouched, which is what "gauge" means:
  for (size_t k = 1; k < poses.size(); k++) {
    expectSamePose(newPoses[k] - newPoses[k - 1], poses[k] - poses[k - 1], 1e-9);
  }
}

TEST(MapFrameRelevel, SimplemapKeyframePosesAndCovariances)
{
  const auto poses = makeTrajectory();
  const auto b = theCorrection();

  mrpt::maps::CSimpleMap sm;
  for (const auto & p : poses) {
    auto pdf = mrpt::poses::CPose3DPDFGaussian::Create();
    pdf->mean = p;
    pdf->cov.setDiagonal(1e-4);
    // A twist in the VEHICLE frame, which a map-frame change must not touch:
    sm.insert(pdf, mrpt::obs::CSensoryFrame::Create(), mrpt::math::TTwist3D(1, 0, 0, 0, 0, 0.2));
  }

  mola::transform_to_new_map_frame(sm, b);

  for (size_t i = 0; i < poses.size(); i++) {
    const auto & [pose, sf, twist] = sm.get(i);
    expectSamePose(pose->getMeanVal(), b + poses[i], 1e-9);
    ASSERT_TRUE(twist.has_value());
    EXPECT_NEAR(twist->vx, 1.0, 1e-12);
    EXPECT_NEAR(twist->wz, 0.2, 1e-12);
  }

  // Relative poses preserved:
  for (size_t k = 1; k < poses.size(); k++) {
    const auto & [pk, sfk, twk] = sm.get(k);
    const auto & [pj, sfj, twj] = sm.get(k - 1);
    expectSamePose(pk->getMeanVal() - pj->getMeanVal(), poses[k] - poses[k - 1], 1e-9);
  }
}

TEST(MapFrameRelevel, MetricMapPointsRotateAndKeepTheirShape)
{
  const auto b = theCorrection();

  mp2p_icp::metric_map_t mm;
  auto pts = mrpt::maps::CSimplePointsMap::Create();
  std::vector<mrpt::math::TPoint3D> original;
  for (int i = 0; i < 50; i++) {
    const mrpt::math::TPoint3D p(0.7 * i, -0.3 * i + 2.0, 0.2 * std::sin(0.3 * i));
    original.push_back(p);
    pts->insertPoint(p);
  }
  mm.layers["localmap"] = pts;

  mola::transform_to_new_map_frame(mm, b);

  auto out = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(mm.layers.at("localmap"));
  ASSERT_TRUE(out);
  ASSERT_EQ(out->size(), original.size());

  for (size_t i = 0; i < original.size(); i++) {
    mrpt::math::TPoint3D q;
    out->getPoint(i, q.x, q.y, q.z);
    const auto expected = b.composePoint(original[i]);
    // Point maps store single-precision coordinates:
    EXPECT_NEAR((q - expected).norm(), 0.0, 1e-4);
  }

  // Inter-point distances (the map's actual content) are untouched:
  for (size_t i = 1; i < original.size(); i++) {
    mrpt::math::TPoint3D q0;
    mrpt::math::TPoint3D q1;
    out->getPoint(i - 1, q0.x, q0.y, q0.z);
    out->getPoint(i, q1.x, q1.y, q1.z);
    EXPECT_NEAR((q1 - q0).norm(), (original[i] - original[i - 1]).norm(), 1e-4);
  }
}

TEST(MapFrameRelevel, MetricMapRefusesGeoreferencedMaps)
{
  mp2p_icp::metric_map_t mm;
  mm.layers["localmap"] = mrpt::maps::CSimplePointsMap::Create();
  mm.georeferencing.emplace();

  EXPECT_THROW(mola::transform_to_new_map_frame(mm, theCorrection()), std::exception);
}

TEST(MapFrameRelevel, CanTransformTellsBeforeTryingIt)
{
  mp2p_icp::metric_map_t mm;
  mm.layers["localmap"] = mrpt::maps::CSimplePointsMap::Create();
  EXPECT_TRUE(mola::can_transform_to_new_map_frame(mm));

  // A layer that is neither a points map nor merge-capable:
  mm.layers["grid"] = mrpt::maps::COccupancyGridMap2D::Create();
  EXPECT_FALSE(mola::can_transform_to_new_map_frame(mm));
  EXPECT_THROW(mola::transform_to_new_map_frame(mm, theCorrection()), std::exception);

  mm.layers.erase("grid");
  mm.georeferencing.emplace();
  EXPECT_FALSE(mola::can_transform_to_new_map_frame(mm));
}

// A transform that cannot move every layer must not move any.
TEST(MapFrameRelevel, RefusesBeforeTouchingAnyLayer)
{
  expectRefusedAndUntouched(mrpt::maps::COccupancyGridMap2D::Create());
}

// CPointsMap::changeCoordinatesReference() is not virtual: a points map that
// implements the interface must be moved through it.
TEST(MapFrameRelevel, MergeCapableInterfaceComesBeforePointsMap)
{
  auto pts = std::make_shared<MergeCapablePointsMap>();
  pts->insertPoint(1.0, 2.0, 3.0);

  mp2p_icp::metric_map_t mm;
  mm.layers["localmap"] = pts;
  ASSERT_TRUE(mola::can_transform_to_new_map_frame(mm));
  mola::transform_to_new_map_frame(mm, theCorrection());

  // Through the interface, and only once:
  EXPECT_EQ(pts->calls, 1);
  mrpt::math::TPoint3D q;
  pts->getPoint(0, q.x, q.y, q.z);
  EXPECT_NEAR((q - theCorrection().composePoint({1.0, 2.0, 3.0})).norm(), 0.0, 1e-5);
}

#if defined(MOLA_LO_TEST_HAS_METRIC_MAPS)
TEST(MapFrameRelevel, TsdfLayerDropsTheWholeRelevel)
{
  expectRefusedAndUntouched(mola::TSDF::Create());
}

TEST(MapFrameRelevel, KeyframeMapSearchFollowsTheFrame)
{
  expectSearchFollowsTheFrame(mola::KeyframePointCloudMap::Create());
}

TEST(MapFrameRelevel, IncrementalMapSearchFollowsTheFrame)
{
  for (const auto type : {mola::PointIndexType::VoxelHash, mola::PointIndexType::KDTree}) {
    auto map = mola::IncrementalPointCloud::Create();
    map->creationOptions.index_type = type;
    map->creationOptions.async_rebuild = false;
    map->compact();  // applies the options above
    expectSearchFollowsTheFrame(map);
  }
}
#endif

// Exercises KeyframeDecider::transform_left_multiply().
TEST(MapFrameRelevel, KeyframeDeciderDecisionsAreUnchanged)
{
  const auto poses = makeTrajectory();
  const auto b = theCorrection();

  mola::KeyframeDecisionOptions opts;
  opts.min_translation_between_keyframes = 1.0;
  opts.min_rotation_between_keyframes = 15.0;

  mola::KeyframeDecider before(opts);
  mola::KeyframeDecider after(opts);

  // Feed both with the same (old-frame) history, then rotate one of them:
  for (size_t i = 0; i < 10; i++) {
    before.insert(poses[i], 100.0 + i);
    after.insert(poses[i], 100.0 + i);
  }
  after.transform_left_multiply(b);

  // Every query, asked in its own frame, must yield the same decision:
  for (size_t i = 10; i < poses.size(); i++) {
    const auto dOld = before.check(opts, poses[i], 100.0 + i);
    const auto dNew = after.check(opts, b + poses[i], 100.0 + i);

    EXPECT_EQ(dOld.create, dNew.create) << " at i=" << i;
    EXPECT_NEAR(dOld.translation, dNew.translation, 1e-9);
    EXPECT_NEAR(dOld.rotation, dNew.rotation, 1e-9);
  }
}

TEST(MapFrameRelevel, MapFrameVelocitiesRotateWithTheFrame)
{
  // The odometry keeps its twist in the VEHICLE frame; the map-frame velocity
  // is derived as R*v. After the gauge change the attitude becomes b*R, so the
  // map-frame velocity must come out rotated by exactly b, with no change in
  // magnitude. This is the invariant the map-gravity estimator relies on.
  const auto b = theCorrection();
  const mrpt::poses::CPose3D R = mrpt::poses::CPose3D::FromYawPitchRoll(0.4, -0.2, 0.15);
  const mrpt::math::TVector3D vLocal(2.0, -0.5, 0.3);

  const auto vMapOld = R.rotateVector(vLocal);
  const auto vMapNew = (b + R).rotateVector(vLocal);

  EXPECT_NEAR((vMapNew - b.rotateVector(vMapOld)).norm(), 0.0, 1e-12);
  EXPECT_NEAR(vMapNew.norm(), vMapOld.norm(), 1e-12);
}

TEST(MapFrameRelevel, TheCorrectionLevelsTheMap)
{
  // End-to-end on the actual quantity consumed: the estimator's `correction`
  // must take the measured map-frame gravity onto -Z, by the smallest possible
  // rotation.
  const mrpt::math::TVector3D gMap(1.21, -0.83, -9.70);

  const auto R = mola::imu::MapGravityEstimator::correction_from_gravity(gMap);
  const mrpt::poses::CPose3D b =
    mrpt::poses::CPose3D::FromRotationAndTranslation(R, mrpt::math::TVector3D(0, 0, 0));

  const auto gLevel = b.rotateVector(gMap);
  EXPECT_NEAR(gLevel.x, 0.0, 1e-9);
  EXPECT_NEAR(gLevel.y, 0.0, 1e-9);
  EXPECT_NEAR(gLevel.z, -gMap.norm(), 1e-9);

  // It is the geodesic (minimal-angle) rotation between the two directions, so
  // its magnitude is exactly the tilt it removes and nothing more. Note that
  // its Euler yaw is NOT identically zero: for a rotation about an axis in the
  // XY plane, the ZYX yaw is a second-order term (here ~0.3 deg for a ~9.5 deg
  // tilt). Yaw is unobservable anyway, so this is another gauge freedom.
  const double tiltBetween = std::acos(std::clamp(-gMap.z / gMap.norm(), -1.0, 1.0));
  EXPECT_NEAR(rotAngle(b), tiltBetween, 1e-9);
}

#if defined(MOLA_LO_TEST_HAS_VOXEL_STATS_MAP)
// The dual-layer local map (points plus a mola::VoxelStatsMap of cells) must
// change its frame as a whole: the cells move with the points, so a scan that
// is registered right after the change still finds them.
TEST(MapFrameRelevel, CellLayerMovesWithThePoints)
{
  if (!std::is_base_of_v<mp2p_icp::MetricMapMergeCapable, mola::VoxelStatsMap>) {
    GTEST_SKIP() << "This mola_metric_maps cannot change the frame of a VoxelStatsMap";
  }

  // A floor and two walls, seen by a few scans:
  std::mt19937 rng(17);
  std::uniform_real_distribution<double> U(-6.0, 6.0);
  std::normal_distribution<double> N(0.0, 0.005);
  auto pts = mrpt::maps::CSimplePointsMap::Create();
  auto cells = mola::VoxelStatsMap::Create(0.5f);
  for (int scan = 0; scan < 6; scan++) {
    mrpt::maps::CSimplePointsMap pc;
    for (int i = 0; i < 6000; i++) {
      const double u = U(rng);
      const double v = U(rng);
      if (i % 3 == 0) {
        pc.insertPoint(u, v, -1.3 + N(rng));
      } else if (i % 3 == 1) {
        pc.insertPoint(4.1 + N(rng), u, 0.25 * (v + 6.0) - 1.3);
      } else {
        pc.insertPoint(u, -3.7 + N(rng), 0.25 * (v + 6.0) - 1.3);
      }
    }
    cells->insertScan(pc, mrpt::poses::CPose3D::Identity(), {0, 0, 0});
    pts->insertAnotherMap(&pc, mrpt::poses::CPose3D::Identity());
  }

  mp2p_icp::metric_map_t mm;
  mm.layers["localmap"] = pts;
  mm.layers["cells"] = cells;
  ASSERT_TRUE(mola::can_transform_to_new_map_frame(mm));

  // How many map points find an active cell:
  const auto countHits = [&](const mrpt::maps::CPointsMap & p) {
    size_t hits = 0;
    for (size_t i = 0; i < p.size(); i++) {
      mrpt::math::TPoint3Df q;
      p.getPoint(i, q.x, q.y, q.z);
      hits += cells->nn_search_cell(q, false).cell != nullptr ? 1 : 0;
    }
    return hits;
  };
  const size_t hitsBefore = countHits(*pts);
  ASSERT_GT(hitsBefore, pts->size() * 9 / 10);

  // A floor cell, to follow:
  const auto floorCell = cells->cellStats(cells->coordToGlobalIdx(0.3, 0.3, -1.3));
  ASSERT_TRUE(floorCell.has_value());
  const auto * floorRef = cells->nn_search_cell(floorCell->mean.cast<float>(), false).cell;
  ASSERT_TRUE(floorRef != nullptr);
  ASSERT_EQ(floorRef->model, mp2p_icp::CellModel::Plane);
  const mrpt::math::TVector3D floorNormal(
    floorRef->normal.x, floorRef->normal.y, floorRef->normal.z);

  uint64_t pointsBefore = 0;
  cells->visitAllCells([&](const auto &, const auto & c) { pointsBefore += c.points; });

  const auto b = theCorrection();
  mola::transform_to_new_map_frame(mm, b);

  // Same object, moved in place:
  ASSERT_EQ(mm.layers.at("cells"), cells);

  // Nothing is lost, and the moved points still land on cells almost as
  // often as before (re-binning merges some cells and leaves gaps elsewhere):
  uint64_t pointsAfter = 0;
  cells->visitAllCells([&](const auto &, const auto & c) { pointsAfter += c.points; });
  EXPECT_EQ(pointsAfter, pointsBefore);
  const size_t hitsAfter = countHits(*pts);
  EXPECT_GT(hitsAfter, hitsBefore * 8 / 10);

  // The floor cell moved with the frame, and its plane turned with it (it may
  // have merged with a neighbor on the same floor, hence the tolerance, much
  // tighter than the rotation itself):
  const auto q = cells->nn_search_cell(b.composePoint(floorCell->mean).cast<float>(), false);
  ASSERT_TRUE(q.cell != nullptr);
  ASSERT_EQ(q.cell->model, mp2p_icp::CellModel::Plane);
  const auto expected = b.rotateVector(floorNormal);
  const mrpt::math::TVector3D n(q.cell->normal.x, q.cell->normal.y, q.cell->normal.z);
  EXPECT_GT(std::abs(n.x * expected.x + n.y * expected.y + n.z * expected.z), 0.999);
  EXPECT_LT(std::abs(n.x * floorNormal.x + n.y * floorNormal.y + n.z * floorNormal.z), 0.995);
}
#endif
