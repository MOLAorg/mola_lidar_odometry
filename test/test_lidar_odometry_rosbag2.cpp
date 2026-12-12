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

#include <gtest/gtest.h>
#include <mola_input_rosbag2/Rosbag2Dataset.h>
#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/pretty_print_exception.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/get_env.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CRawlog.h>
#include <mrpt/poses/Lie/SE.h>
#include <mrpt/rtti/CObject.h>
#include <mrpt/system/CTimeLogger.h>
#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
#include <mola_kernel/utils/OfflineReplay.h>
#endif

#include <map>
#include <set>
#include <string>

namespace
{
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_rosbag2(
  const std::string & rosbag2file, const std::string & lidarTopic,
  const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::Rosbag2Dataset>();
  o->setMinLoggingLevel(logLevel);

  const auto cfg = mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      rosbag_filename: '%s'
      base_link_frame_id: 'base_link'
      sensors:
        - topic: '%s'
          type: CObservationPointCloud
          # If present, this will override whatever /tf tells about the sensor pose:
          fixed_sensor_pose: "0 0 0 0 0 0"  # 'x y z yaw_deg pitch_deg roll_deg'
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_LIDAR_POSE|false}
        - topic: ${MOLA_GNSS_TOPIC|'/gps'}
          sensorLabel: 'gps'
          type: CObservationGPS
          fixed_sensor_pose: "0 0 0 0 0 0"  # 'x y z yaw_deg pitch_deg roll_deg'
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_GNSS_POSE|false}
)"""",
    rosbag2file.c_str(), lidarTopic.c_str())));

  o->initialize(cfg);

  return o;
}

struct RunOutput
{
  mrpt::poses::CPose3DInterpolator trajectory;
  std::size_t local_map_insertions = 0;
  bool scans_deskewed = false;
};

RunOutput run_odometry(
  const std::string & yamlConfigFile, const std::string & stateEstimConfigFile,
  const std::string & rosbag2File, const std::string & lidarTopic,
  const mola::LidarOdometry::LocalMapScanCallback & callback = {})
{
  auto liodom = mola::LidarOdometry::Create();
  auto stateEstimator = mola::state_estimation_simple::StateEstimationSimple::Create();

  // Put both modules together so LO can find the state estimator:
  mola::MinimalModuleContainer moduleContainer = {{liodom, stateEstimator}};

  // Initialize LiDAR Odometry:
  const auto cfg = mola::load_yaml_file(yamlConfigFile);

  // quiet for the unit tests:
  liodom->setMinLoggingLevel(mrpt::system::LVL_ERROR);

  liodom->initialize(cfg);

  liodom->params_.simplemap.generate = false;
  liodom->params_.estimated_trajectory.output_file.clear();

  liodom->params_.lidar_sensor_labels.assign(1, std::regex(lidarTopic));

  // Initialize estimator (default settings):
  stateEstimator->setMinLoggingLevel(mrpt::system::LVL_ERROR);
  const auto cfgEstimator = mola::load_yaml_file(stateEstimConfigFile);
  stateEstimator->initialize(cfgEstimator);

  if (callback) {
    liodom->setLocalMapScanCallback(callback);
  }
  RunOutput out;
  out.scans_deskewed = liodom->localMapScansAreDeskewed();
  // Counts the local-map insertions:
  liodom->profiler_.enable(true);

  // dataset input:
  std::shared_ptr<mola::OfflineDatasetSource> dataset;
  dataset = dataset_from_rosbag2(rosbag2File, lidarTopic, mrpt::system::LVL_ERROR);

#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
  // Run, one observation at a time, waiting for the odometry after each one:
  using mrpt::obs::CObservationOdometry;
  using mrpt::obs::CObservationPointCloud;
  mola::OfflineReplay replay;
  replay.add_source(dataset);
  replay.add_consumer(
    liodom.get(), mola::select_first_of_classes(
                    {CLASS_ID(CObservationPointCloud), CLASS_ID(CObservationOdometry)}));
  replay.run();
#else
  // Run:
  for (size_t i = 0; i < dataset->datasetSize(); i++) {
    // Get observations from the dataset:
    using mrpt::obs::CObservation2DRangeScan;
    using mrpt::obs::CObservation3DRangeScan;
    using mrpt::obs::CObservationGPS;
    using mrpt::obs::CObservationOdometry;
    using mrpt::obs::CObservationPointCloud;
    using mrpt::obs::CObservationRotatingScan;
    using mrpt::obs::CObservationVelodyneScan;

    const auto sf = dataset->datasetGetObservations(i);
    ASSERT_(sf);

    mrpt::obs::CObservation::Ptr obs;
    obs = sf->getObservationByClass<CObservationPointCloud>();
    if (!obs) {
      obs = sf->getObservationByClass<CObservationOdometry>();
    }
    if (!obs) {
      continue;
    }

    // Send it to the odometry pipeline:
    liodom->onNewObservation(obs);

    while (liodom->isBusy()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
#endif

  out.trajectory = liodom->estimatedTrajectory();
  std::map<std::string, mrpt::system::CTimeLogger::TCallStats> stats;
  liodom->profiler_.getStats(stats);
  if (const auto it = stats.find("onLidar.4.update_local_map"); it != stats.end()) {
    out.local_map_insertions = it->second.n_calls;
  }
  liodom->setLocalMapScanCallback({});
  return out;
}

int main_odometry(
  const std::string & yamlConfigFile, const std::string & stateEstimConfigFile,
  const std::string & rosbag2File, const std::string & lidarTopic, const std::string & gtTrajectory)
{
  const auto trajectory =
    run_odometry(yamlConfigFile, stateEstimConfigFile, rosbag2File, lidarTopic).trajectory;

  trajectory.saveToTextFile_TUM("/tmp/gt.tum");

  mrpt::poses::CPose3DInterpolator gt;
  const bool gtLoadOk = gt.loadFromTextFile_TUM(gtTrajectory);
  ASSERT_(gtLoadOk);

  ASSERT_EQUAL_(gt.size(), trajectory.size());

  auto itP = trajectory.cbegin();
  auto itGT = gt.cbegin();

  for (; itP != trajectory.cend(); ++itP, ++itGT) {
    const auto pose = itP->second;
    const auto gt = itGT->second;

    const double err = mrpt::poses::Lie::SE<3>::log(mrpt::poses::CPose3D(gt - pose)).norm();

    std::cout << " LO pose: " << pose << "\n"
              << " GT pose: " << gt << "\n"
              << " error: " << err << "\n\n";

    EXPECT_LT(err, 0.1) << "Estimated trajectory pose mismatch\n";
  }

  return 0;
}

}  // namespace

TEST(RunDataset, FromRosbag2)
{
  const auto yamlConfigFile = mrpt::get_env<std::string>("LO_PIPELINE_YAML");
  const auto yamlEstimatorFile = mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML");
  const auto rosbag2File = mrpt::get_env<std::string>("LO_TEST_ROSBAG2");
  const auto lidarTopic = mrpt::get_env<std::string>("LO_TEST_LIDAR_TOPIC");
  const auto gtTrajectory = mrpt::get_env<std::string>("LO_TEST_GT_TUM");

  main_odometry(yamlConfigFile, yamlEstimatorFile, rosbag2File, lidarTopic, gtTrajectory);
}

TEST(RunDataset, LocalMapScanCallback)
{
  // The callback fires once per scan inserted into the local map, with a
  // cloud, and setting it changes nothing in the odometry.
  const auto yamlConfigFile = mrpt::get_env<std::string>("LO_PIPELINE_YAML");
  const auto yamlEstimatorFile = mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML");
  const auto rosbag2File = mrpt::get_env<std::string>("LO_TEST_ROSBAG2");
  const auto lidarTopic = mrpt::get_env<std::string>("LO_TEST_LIDAR_TOPIC");

  const auto plain = run_odometry(yamlConfigFile, yamlEstimatorFile, rosbag2File, lidarTopic);

  std::size_t calls = 0;
  std::set<mrpt::Clock::time_point> stamps;
  bool all_have_points = true;
  std::set<bool> deskew_flags;
  const auto withCb = run_odometry(
    yamlConfigFile, yamlEstimatorFile, rosbag2File, lidarTopic,
    [&](
      const mrpt::Clock::time_point & t, const mrpt::poses::CPose3D &,
      const mrpt::maps::CPointsMap::ConstPtr & cloud, bool deskewed) {
      calls++;
      deskew_flags.insert(deskewed);
      stamps.insert(t);
      all_have_points = all_have_points && cloud && !cloud->empty();
    });

  EXPECT_GT(calls, 0U);
  EXPECT_EQ(calls, withCb.local_map_insertions);
  EXPECT_EQ(stamps.size(), calls);
  EXPECT_TRUE(all_have_points);
  // Every scan flagged as the configuration says:
  EXPECT_EQ(deskew_flags, std::set<bool>{withCb.scans_deskewed});

  ASSERT_EQ(plain.trajectory.size(), withCb.trajectory.size());
  auto a = plain.trajectory.cbegin();
  auto b = withCb.trajectory.cbegin();
  for (; a != plain.trajectory.cend(); ++a, ++b) {
    EXPECT_EQ(a->first, b->first);
    EXPECT_EQ(a->second, b->second);
  }
}

// The main function running all the tests
int main([[maybe_unused]] int argc, [[maybe_unused]] char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
