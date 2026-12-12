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
#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/pretty_print_exception.h>
#include <mola_lidar_odometry/LidarOdometry.h>
#include <mola_state_estimation_simple/StateEstimationSimple.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/get_env.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CRawlog.h>
#include <mrpt/poses/Lie/SE.h>
#include <mrpt/rtti/CObject.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <string>

#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
#include <mola_kernel/utils/OfflineReplay.h>
#endif

namespace
{
#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
/// A rawlog in memory as a dataset source, one observation per entry.
class RawlogSource : public mola::OfflineDatasetSource
{
public:
  explicit RawlogSource(mrpt::obs::CRawlog rawlog) : rawlog_(std::move(rawlog)) {}

  size_t datasetSize() const override { return rawlog_.size(); }

  mrpt::obs::CSensoryFrame::Ptr datasetGetObservations(size_t i) const override
  {
    auto sf = mrpt::obs::CSensoryFrame::Create();
    sf->insert(rawlog_.getAsObservation(i));
    return sf;
  }

private:
  mutable mrpt::obs::CRawlog rawlog_;
};
#endif

struct OdometryTestParams
{
  std::string yamlConfigFile;
  std::string stateEstimConfigFile;
  std::string rawlogFile;
  std::string gtTrajectory;
  /// If set, the per-registration prior log (MOLA_LO_PRIOR_DIAG_LOG) to check.
  std::string priorDiagLog;
};

// The prior log has rows, all with the header's columns.
void check_prior_diag_log(const std::string & fileSetting, const size_t trajectoryPoses)
{
  // The writer replaces the first "%p" with the process id (this process):
  std::string file = fileSetting;
  if (const auto pos = file.find("%p"); pos != std::string::npos) {
    file.replace(pos, 2, std::to_string(::getpid()));
  }
  std::ifstream f(file);
  ASSERT_(f.is_open());
  std::string header;
  std::getline(f, header);
  ASSERT_EQUAL_(header.rfind("timestamp,align_kind,gate_pass,", 0), 0U);
  const auto columns = std::count(header.begin(), header.end(), ',');
  size_t rows = 0;
  std::string line;
  while (std::getline(f, line)) {
    ASSERT_EQUAL_(std::count(line.begin(), line.end(), ','), columns);
    rows++;
  }
  std::cout << "prior diagnostic log: " << rows << " rows, " << trajectoryPoses
            << " trajectory poses\n";
  // A rejected registration without a prediction writes a row but adds no
  // pose, so the trajectory size is not an upper bound.
  EXPECT_GT(rows, 0U);
}

/// Runs the odometry over the whole rawlog and returns its trajectory.
mrpt::poses::CPose3DInterpolator run_odometry(const OdometryTestParams & p)
{
  const auto & yamlConfigFile = p.yamlConfigFile;
  const auto & stateEstimConfigFile = p.stateEstimConfigFile;
  const auto & rawlogFile = p.rawlogFile;
  auto liodom = mola::LidarOdometry::Create();
  auto stateEstimator = mola::state_estimation_simple::StateEstimationSimple::Create();

  // Put both modules together so LO can find the state estimator:
  mola::MinimalModuleContainer moduleContainer = {{liodom, stateEstimator}};

  // Initialize LiDAR Odometry:
  const auto cfg = mola::load_yaml_file(yamlConfigFile);

  // Verbose, so a failure can be diagnosed from the test log:
  liodom->setMinLoggingLevel(mrpt::system::LVL_DEBUG);

  liodom->initialize(cfg);

  liodom->params_.simplemap.generate = false;
  liodom->params_.estimated_trajectory.output_file.clear();

  liodom->profiler_.enable();

  liodom->params_.lidar_sensor_labels.assign(1, std::regex("lidar"));

  // Initialize estimator (default settings):
  stateEstimator->setMinLoggingLevel(mrpt::system::LVL_DEBUG);
  const auto cfgEstimator = mola::load_yaml_file(stateEstimConfigFile);
  stateEstimator->initialize(cfgEstimator);

  // dataset input:
  mrpt::obs::CRawlog dataset;
  bool datasetReadOk = dataset.loadFromRawLogFile(rawlogFile);
  ASSERT_(datasetReadOk);
  ASSERT_GT_(dataset.size(), 2);

#if defined(MOLA_LO_HAS_OFFLINE_REPLAY)
  // Run, one observation at a time, waiting for the odometry after each one:
  using namespace mrpt::obs;
  mola::OfflineReplay replay;
  replay.add_source(std::make_shared<RawlogSource>(std::move(dataset)));
  replay.add_consumer(
    liodom.get(), mola::select_first_of_classes(
                    {CLASS_ID(CObservationPointCloud), CLASS_ID(CObservationOdometry),
                     CLASS_ID(CObservationIMU)}));
  replay.run();
#else
  // Run:
  for (size_t i = 0; i < dataset.size(); i++) {
    // Get observations from the dataset:
    using namespace mrpt::obs;

    mrpt::obs::CSensoryFrame sf;
    sf.insert(dataset.getAsObservation(i));

    CObservation::Ptr obs;
    if (!obs) {
      obs = sf.getObservationByClass<CObservationPointCloud>();
    }
    if (!obs) {
      obs = sf.getObservationByClass<CObservationOdometry>();
    }
    if (!obs) {
      obs = sf.getObservationByClass<CObservationIMU>();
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

  return liodom->estimatedTrajectory();
}

int main_odometry(const OdometryTestParams & p)
{
  const auto & gtTrajectory = p.gtTrajectory;
  const mrpt::poses::CPose3DInterpolator trajectory = run_odometry(p);

  mrpt::poses::CPose3DInterpolator gt;
  const bool gtLoadOk = gt.loadFromTextFile_TUM(gtTrajectory);
  ASSERT_(gtLoadOk);

  ASSERT_GE_(gt.size(), trajectory.size());
  ASSERT_GE_(trajectory.size(), gt.size() - 1);

  auto itP = trajectory.cbegin();
  auto itGT = gt.cbegin();

  for (; itP != trajectory.cend(); ++itP, ++itGT) {
    const auto pose = itP->second;
    const auto gt = itGT->second;

    const double err = mrpt::poses::Lie::SE<3>::log(mrpt::poses::CPose3D(gt - pose)).norm();

    std::cout << " LO pose: " << pose << "\n"
              << " GT pose: " << gt << "\n"
              << " error: " << err << "\n\n";

    EXPECT_LT(err, 0.50);
  }

  if (!p.priorDiagLog.empty()) {
    check_prior_diag_log(p.priorDiagLog, trajectory.size());
  }

  return 0;
}

OdometryTestParams params_from_env()
{
  OdometryTestParams params;
  params.yamlConfigFile = mrpt::get_env<std::string>("LO_PIPELINE_YAML");
  params.stateEstimConfigFile = mrpt::get_env<std::string>("LO_STATE_ESTIM_YAML");
  params.rawlogFile = mrpt::get_env<std::string>("LO_TEST_RAWLOG");
  params.gtTrajectory = mrpt::get_env<std::string>("LO_TEST_GT_TUM");
  params.priorDiagLog = mrpt::get_env<std::string>("MOLA_LO_PRIOR_DIAG_LOG");
  return params;
}

}  // namespace

TEST(RunDataset, FromRawlog) { main_odometry(params_from_env()); }

// The same input twice, with the settings the offline CLI uses for
// reproducible runs: identical trajectories.
TEST(RunDataset, Repeatable)
{
  const auto params = params_from_env();
  if (!params.priorDiagLog.empty()) {
    GTEST_SKIP() << "Covered by the run without the prior log";
  }
  setenv("MOLA_DROP_STALE_SCANS", "false", 1);
  setenv("MOLA_INCREMENTAL_MAP_ASYNC_REBUILD", "false", 1);

  const auto a = run_odometry(params);
  const auto b = run_odometry(params);
  ASSERT_GT(a.size(), 2U);
  ASSERT_EQ(a.size(), b.size());
  for (auto itA = a.cbegin(), itB = b.cbegin(); itA != a.cend(); ++itA, ++itB) {
    EXPECT_EQ(itA->first, itB->first);
    EXPECT_EQ(itA->second, itB->second);
  }
}

// The main function running all the tests
int main([[maybe_unused]] int argc, [[maybe_unused]] char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
