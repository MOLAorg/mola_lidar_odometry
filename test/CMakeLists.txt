# Unit tests:

ament_add_gtest(test_icp_prior test_icp_prior.cpp)
target_link_libraries(test_icp_prior mola::mola_lidar_odometry)

ament_add_gtest(test_prior_innovation test_prior_innovation.cpp)
target_link_libraries(test_prior_innovation mola::mola_lidar_odometry)

ament_add_gtest(test_ray_correction test_ray_correction.cpp)
target_link_libraries(test_ray_correction mola::mola_lidar_odometry mrpt::mrpt_maps)

# Without optimization (e.g. to measure the coverage) it takes most of an hour, so only
# some of its cases are run by default:
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(RAY_ERROR_ESTIMATOR_ENV ENV
    GTEST_FILTER=*.NearRangeError:*.NothingIsReadWithoutGround:*.AnErrorThatIsNotThereIsDropped)
endif()
ament_add_gtest(test_ray_error_estimator test_ray_error_estimator.cpp TIMEOUT 1200
  ${RAY_ERROR_ESTIMATOR_ENV})
target_link_libraries(test_ray_error_estimator mola::mola_lidar_odometry mrpt::mrpt_maps)

ament_add_gtest(test_ray_correction_sizer test_ray_correction_sizer.cpp TIMEOUT 300)
target_link_libraries(test_ray_correction_sizer mola::mola_lidar_odometry)

ament_add_gtest(test_gyro_clock_check test_gyro_clock_check.cpp)
target_link_libraries(test_gyro_clock_check mola::mola_lidar_odometry)

ament_add_gtest(test_gravity_leveler test_gravity_leveler.cpp)
target_link_libraries(test_gravity_leveler mola::mola_lidar_odometry)

ament_add_gtest(test_wall_up_reader test_wall_up_reader.cpp)
target_link_libraries(test_wall_up_reader mola::mola_lidar_odometry mrpt::mrpt_maps)

ament_add_gtest(test_simplemap_leveling test_simplemap_leveling.cpp)
target_link_libraries(test_simplemap_leveling mola::mola_lidar_odometry mrpt::mrpt_obs mrpt::mrpt_maps)

ament_add_gtest(test_keyframe_decider test_keyframe_decider.cpp)
target_link_libraries(test_keyframe_decider mola::mola_lidar_odometry)

ament_add_gtest(test_initial_level_check test_initial_level_check.cpp)
target_link_libraries(test_initial_level_check mola::mola_lidar_odometry)

ament_add_gtest(test_map_frame_relevel test_map_frame_relevel.cpp)
target_link_libraries(test_map_frame_relevel mola::mola_lidar_odometry mrpt::mrpt_obs mrpt::mrpt_maps)

ament_add_gtest(test_imu_scan_sync test_imu_scan_sync.cpp)
target_link_libraries(test_imu_scan_sync mola::mola_lidar_odometry mrpt::mrpt_obs)

ament_add_gtest(test_pose_history test_pose_history.cpp)
target_link_libraries(test_pose_history mola::mola_lidar_odometry mrpt::mrpt_obs)

ament_add_gtest(test_imu_bias_correction test_imu_bias_correction.cpp)
target_link_libraries(test_imu_bias_correction mola::mola_lidar_odometry mrpt::mrpt_obs)

ament_add_gtest(test_adaptive_decimation test_adaptive_decimation.cpp)
target_link_libraries(test_adaptive_decimation mola::mola_lidar_odometry)

ament_add_gtest(test_point_time_outlier_filter test_point_time_outlier_filter.cpp)
target_link_libraries(test_point_time_outlier_filter mola::mola_lidar_odometry)

# Every shipped pipeline, with its blocks, must resolve to a complete config:
ament_add_gtest(test_pipelines_load test_pipelines_load.cpp
  ENV LO_PIPELINES_DIR=${mola_lidar_odometry_SOURCE_DIR}/pipelines
)
target_link_libraries(test_pipelines_load mola::mola_lidar_odometry mola::mola_yaml)

# Out-of-range parameter values must be rejected at load time:
ament_add_gtest(test_parameter_validation test_parameter_validation.cpp)
target_link_libraries(test_parameter_validation mola::mola_lidar_odometry mola::mola_yaml)

# The launch file's choice of the odometry for the global search motion:
find_package(Python3 REQUIRED COMPONENTS Interpreter)
ament_add_test(test_launch_global_search_motion
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_launch_global_search_motion.py
    ${mola_lidar_odometry_SOURCE_DIR}/ros2-launchs/ros2-lidar-odometry.launch.py
  TIMEOUT 60
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
)

# ... and of how to start with live geo-referencing:
ament_add_test(test_launch_live_georef_start
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_launch_live_georef_start.py
    ${mola_lidar_odometry_SOURCE_DIR}/ros2-launchs/ros2-lidar-odometry.launch.py
  TIMEOUT 60
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
)

# Its choice of the state estimator, and the frame of the LiDAR poses for it:
ament_add_test(test_launch_state_estimator
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_launch_state_estimator.py
    ${mola_lidar_odometry_SOURCE_DIR}/ros2-launchs/ros2-lidar-odometry.launch.py
  TIMEOUT 60
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
)

# The dataset-profile library's choice of state estimator class:
ament_add_test(test_dataset_profile_estimator
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_dataset_profile_estimator.sh
    ${mola_lidar_odometry_SOURCE_DIR}/scripts/lib/dataset-profile.sh
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
)

# ... and of the odometry pipeline, against a caller's own choice:
ament_add_test(test_dataset_profile_pipeline
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_dataset_profile_pipeline.sh
    ${mola_lidar_odometry_SOURCE_DIR}/scripts/lib/dataset-profile.sh
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  TIMEOUT 240
)

# ... and the GUI wrappers' defaults for mola-cli's offline replay mode:
ament_add_test(test_dataset_profile_offline_replay
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test_dataset_profile_offline_replay.sh
    ${mola_lidar_odometry_SOURCE_DIR}/scripts/lib/dataset-profile.sh
  GENERATE_RESULT_FOR_RETURN_CODE_ZERO
)

# -----------------------------------------------------------------------
# Data-dependent integration tests (require optional packages):
# -----------------------------------------------------------------------
find_package(mola_test_datasets)
find_package(mola_metric_maps)
find_package(mola_input_rosbag2)
find_package(mola_state_estimation_simple)

# The default pipeline needs mola::VoxelStatsMap. With an older mola, the tests
# run the pipeline of the point map alone.
set(DEFAULT_PIPELINE_YAML ${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-default.yaml)
if(mola_metric_maps_FOUND AND mola_metric_maps_VERSION VERSION_LESS 3.8.0)
  set(DEFAULT_PIPELINE_YAML ${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-gicp.yaml)
  # The tests that start a launch file, which has its own default:
  set(LAUNCH_PIPELINE_ENV MOLA_ODOMETRY_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML})
endif()

# The re-level of the dual-layer local map, whose cell layer is a
# mola::VoxelStatsMap (the test is compiled out without it):
if(mola_metric_maps_FOUND)
  target_link_libraries(test_map_frame_relevel mola::mola_metric_maps)
endif()

# Test: relocalization requests. Reads no dataset, so it is gated only on what
# it does need: the metric maps the LO pipeline instantiates, and a state
# estimator for LO to attach to.
# ------------------------------------------------------------------------------
if(mola_metric_maps_FOUND AND mola_state_estimation_simple_FOUND)
  ament_add_gtest(test_relocalization_request test_relocalization_request.cpp
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
    ENV MOLA_PROFILER=false
  )
  target_link_libraries(test_relocalization_request
    mola::mola_state_estimation_simple
    mola::mola_lidar_odometry
  )

  ament_add_gtest(test_start_level_from_imu test_start_level_from_imu.cpp
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
    ENV MOLA_PROFILER=false
  )
  target_link_libraries(test_start_level_from_imu
    mrpt::mrpt_obs
    mola::mola_state_estimation_simple
    mola::mola_lidar_odometry
  )
endif()

# Test: no reference cycle between LO and a module that is both its /tf source
# and a subscriber of it (as BridgeROS2 is), so both are freed with the system.
# ------------------------------------------------------------------------------
if(mola_metric_maps_FOUND AND mola_state_estimation_simple_FOUND)
  ament_add_gtest(test_module_lifetime test_module_lifetime.cpp
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
    ENV MOLA_PROFILER=false
  )
  target_link_libraries(test_module_lifetime
    mola::mola_state_estimation_simple
    mola::mola_lidar_odometry
  )
endif()

# Test: error and concurrency paths (empty scans, reset, optimize_twist, GNSS,
# map saving) on synthetic data generated on the fly: no dataset needed.
# ------------------------------------------------------------------------------
if(mola_metric_maps_FOUND AND mola_state_estimation_simple_FOUND)
  ament_add_gtest(test_robustness test_robustness.cpp
    TIMEOUT 600
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
    ENV MOLA_PROFILER=false
  )
  target_link_libraries(test_robustness
    mrpt::mrpt_obs
    mola::mola_state_estimation_simple
    mola::mola_lidar_odometry
  )
endif()

# Test: which scans each layer of the dual map takes, on synthetic data.
# ------------------------------------------------------------------------------
if(mola_metric_maps_FOUND AND mola_state_estimation_simple_FOUND AND
   NOT mola_metric_maps_VERSION VERSION_LESS 3.8.0)
  ament_add_gtest(test_between_keyframes test_between_keyframes.cpp
    TIMEOUT 600
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
    ENV MOLA_PROFILER=false
  )
  target_link_libraries(test_between_keyframes
    mrpt::mrpt_obs
    mola::mola_state_estimation_simple
    mola::mola_lidar_odometry
  )
endif()

# Test: the local map rebuilt from the keyframes of a central map after one of
# its corrections, on synthetic data generated on the fly: no dataset needed.
# ------------------------------------------------------------------------------
if(mola_metric_maps_FOUND AND mola_state_estimation_simple_FOUND)
  # With the default pipeline, and with the map of points alone, whose layers can
  # change their frame of reference:
  foreach(suffix "" _points)
    set(TARGET_NAME test_local_map_rebuild${suffix})
    set(PIPELINE ${DEFAULT_PIPELINE_YAML})
    if(suffix)
      set(PIPELINE ${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-gicp.yaml)
    endif()
    ament_add_gtest(${TARGET_NAME} test_local_map_rebuild.cpp
      TIMEOUT 600
      ENV LO_PIPELINE_YAML=${PIPELINE}
      ENV LO_STATE_ESTIM_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
      ENV MOLA_PROFILER=false
    )
    target_link_libraries(${TARGET_NAME}
      mrpt::mrpt_obs
      mola::mola_state_estimation_simple
      mola::mola_lidar_odometry
    )
  endforeach()
endif()

# Test: recovery after a gap in the scans, on synthetic data generated on the
# fly: no dataset needed.
# ------------------------------------------------------------------------------
if(mola_metric_maps_FOUND AND mola_state_estimation_simple_FOUND)
  ament_add_gtest(test_search_after_gap test_search_after_gap.cpp
    TIMEOUT 600
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
    ENV MOLA_PROFILER=false
  )
  target_link_libraries(test_search_after_gap
    mrpt::mrpt_obs
    mola::mola_state_estimation_simple
    mola::mola_lidar_odometry
    mola::mola_relocalization
  )
endif()

# Test: initial localization from a poor GNSS (with or without IMU), with the
# real smoother and a global search. Synthetic world and sensor data are
# generated on the fly: no dataset needed.
# ------------------------------------------------------------------------------
find_package(mola_state_estimation_smoother QUIET)
if(mola_metric_maps_FOUND AND mola_state_estimation_simple_FOUND AND
   mola_state_estimation_smoother_FOUND)
  # The smoother's exported target names GTSAM by bare name:
  find_package(GTSAM QUIET)
  find_package(GTSAM_UNSTABLE QUIET)
  # Its config may be under lib/<arch>/, so locate its share/ via the ament index:
  ament_index_has_resource(SMOOTHER_PREFIX packages mola_state_estimation_smoother)
  find_file(SMOOTHER_PARAMS_YAML state-estimation-smoother.yaml
    PATHS ${SMOOTHER_PREFIX}/share/mola_state_estimation_smoother/params
          ${mola_state_estimation_smoother_DIR}/../params
    NO_DEFAULT_PATH)
  ament_add_gtest(test_initial_global_search test_initial_global_search.cpp
    TIMEOUT 900
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_SIMPLE_YAML=${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml
    ENV LO_STATE_ESTIM_SMOOTHER_YAML=${SMOOTHER_PARAMS_YAML}
    ENV MOLA_PROFILER=false
  )
  target_link_libraries(test_initial_global_search
    mrpt::mrpt_obs
    mola::mola_state_estimation_simple
    mola::mola_lidar_odometry
    mola::mola_relocalization
  )
  mola_lo_link_plugin_library(test_initial_global_search mola::mola_state_estimation_smoother)
endif()

if((NOT mola_test_datasets_FOUND) OR
   (NOT mola_metric_maps_FOUND) OR
   (NOT mola_input_rosbag2_FOUND) OR
   (NOT mola_state_estimation_simple_FOUND)
  )
  message(STATUS "**********************************************************************")
  message(STATUS " WARNING: Skipping unit tests since test dependencies were not found  ")
  message(STATUS "**********************************************************************")

  # If we are in a ROS build farm, unit tests are MANDATORY, not like in user local builds:
  if (("${BUILD_TESTING}" STREQUAL "1") AND ("$ENV{HOME}" STREQUAL "/home/buildfarm"))
    message(SEND_ERROR "** Requirements for unit tests not found (see messages above). Stopping generation since unit tests are required in build farms **")
  endif()

  return()
endif()

#message(STATUS "mola_test_datasets : ${mola_test_datasets_DIR}")
#message(STATUS "mola_metric_maps   : ${mola_metric_maps_DIR}")

set(DEFAULT_STATE_ESTIMATOR_YAML ${mola_lidar_odometry_SOURCE_DIR}/state-estimator-params/state-estimation-simple.yaml)

# These short fragments start in motion, and their references at the first scan: do not
# wait for an IMU, nor for the vehicle to be still.
set(FIXED_START_ENV MOLA_LO_INITIAL_LOCALIZATION_METHOD=InitLocalization::FixedPose)

# Test: from rawlog file, using KITTI fragment
# ---------------------------------------------------
set(KITTI00_DATASET_FILE "${mola_test_datasets_DIR}/../datasets/kitti/kitti_00_extract.rawlog")
set(KITTI00_GT_TUM ${mola_lidar_odometry_SOURCE_DIR}/test/kitti_00_fragment_gt.tum)

ament_add_gtest(test_lidar_odometry_kitti test_lidar_odometry_rawlog.cpp
  ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
  ENV LO_STATE_ESTIM_YAML=${DEFAULT_STATE_ESTIMATOR_YAML}
  ENV LO_TEST_RAWLOG=${KITTI00_DATASET_FILE}
  ENV LO_TEST_GT_TUM=${KITTI00_GT_TUM}
  ENV ${FIXED_START_ENV}
  ENV MOLA_PROFILER=false
)
target_link_libraries(test_lidar_odometry_kitti
  mrpt::mrpt_obs
  mola::mola_state_estimation_simple
  mola::mola_lidar_odometry
  mola::mola_state_estimation_simple
)

# mola_lo_add_dataset_run(<name> <test target> VAR=value ...)
# One more run of a dataset test with other settings, reusing its executable.
# Repeatability is only checked by the test itself, to keep these runs short.
function(mola_lo_add_dataset_run NAME TARGET)
  set(RESULT_FILE ${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${NAME}.gtest.xml)
  ament_add_test(${NAME}
    COMMAND $<TARGET_FILE:${TARGET}>
      --gtest_filter=-*.Repeatable --gtest_output=xml:${RESULT_FILE}
    RESULT_FILE ${RESULT_FILE}
    TIMEOUT 300
    ENV LO_STATE_ESTIM_YAML=${DEFAULT_STATE_ESTIMATOR_YAML}
      MOLA_PROFILER=false
      ${ARGN}
  )
endfunction()

# The pipeline of the KITTI profile. These clouds have no per-point timestamps,
# so this also covers its path without de-skew:
mola_lo_add_dataset_run(test_lidar_odometry_kitti_icp test_lidar_odometry_kitti
  LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-icp.yaml
  LO_TEST_RAWLOG=${KITTI00_DATASET_FILE}
  LO_TEST_GT_TUM=${KITTI00_GT_TUM}
  ${FIXED_START_ENV}
)

# The same run with the per-registration prior log (and the covariance scale
# knob) enabled: the trajectory must stay within the same bounds.
ament_add_gtest(test_lidar_odometry_kitti_prior_log test_lidar_odometry_rawlog.cpp
  ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
  ENV LO_STATE_ESTIM_YAML=${DEFAULT_STATE_ESTIMATOR_YAML}
  ENV LO_TEST_RAWLOG=${KITTI00_DATASET_FILE}
  ENV LO_TEST_GT_TUM=${KITTI00_GT_TUM}
  ENV ${FIXED_START_ENV}
  ENV MOLA_PROFILER=false
  ENV MOLA_LO_PRIOR_DIAG_LOG=${CMAKE_CURRENT_BINARY_DIR}/kitti_prior_diag_log-%p.csv
  ENV MOLA_DIAG_REG_COV_SCALE=2.0
)
target_link_libraries(test_lidar_odometry_kitti_prior_log
  mrpt::mrpt_obs
  mola::mola_state_estimation_simple
  mola::mola_lidar_odometry
  mola::mola_state_estimation_simple
)


# LIO Test: from rawlog file, using MULRAN fragment (incl IMU,GPS)
# ------------------------------------------------------------------
set(MULRAN_KAIST01_DATASET_FILE "${mola_test_datasets_DIR}/../datasets/mulran/mulran_KAIST01_extract.rawlog")
set(MULRAN_KAIST01_GT_TUM ${mola_lidar_odometry_SOURCE_DIR}/test/mulran_KAIST01_fragment_gt.tum)

if (NOT EXISTS ${MULRAN_KAIST01_DATASET_FILE})
  message(STATUS "**Skipping test**: Mulran dataset not available (temporary situation until mola_test_dataset package is updated)")
else()
# Common to all the runs on this fragment:
set(MULRAN_ENV
  LO_TEST_RAWLOG=${MULRAN_KAIST01_DATASET_FILE}
  LO_TEST_GT_TUM=${MULRAN_KAIST01_GT_TUM}
  MOLA_DESKEW_METHOD=MotionCompensationMethod::IMU
  MOLA_IGNORE_NO_POINT_STAMPS=false # make it fail if no timestamps are found
  ${FIXED_START_ENV}
)

ament_add_gtest(test_lidar_odometry_mulran test_lidar_odometry_rawlog.cpp
  ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
  ENV LO_STATE_ESTIM_YAML=${DEFAULT_STATE_ESTIMATOR_YAML}
  ENV ${MULRAN_ENV}
  ENV MOLA_PROFILER=false
)
target_link_libraries(test_lidar_odometry_mulran
  mrpt::mrpt_obs
  mola::mola_state_estimation_simple
  mola::mola_lidar_odometry
  mola::mola_state_estimation_simple
)

# The other shipped 3D pipelines, with their default local map:
foreach(PIPELINE gicp icp icp-blend ndt ndt-blend gicp-dual-tsdf fastlio-matching
    gicp-single-filter default-voxelavg)
  mola_lo_add_dataset_run(test_lidar_odometry_mulran_${PIPELINE} test_lidar_odometry_mulran
    LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-${PIPELINE}.yaml
    ${MULRAN_ENV}
  )
endforeach()

# The cells-only pipeline needs mola::VoxelStatsMap and its matcher. With an
# older mola_metric_maps the default pipeline falls back to the point map alone
# (see the top of this file), so this run is skipped there too:
if(NOT (mola_metric_maps_FOUND AND mola_metric_maps_VERSION VERSION_LESS 3.8.0))
  mola_lo_add_dataset_run(test_lidar_odometry_mulran_cells test_lidar_odometry_mulran
    LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-cells.yaml
    ${MULRAN_ENV}
  )
endif()

# The KISS-ICP-like profile lives in extras/:
mola_lo_add_dataset_run(test_lidar_odometry_mulran_kissicp_like test_lidar_odometry_mulran
  LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/extras/lidar3d-kissicp-like.yaml
  ${MULRAN_ENV}
)

# The keyframe-based local map, instead of the default IncrementalPointCloud:
mola_lo_add_dataset_run(test_lidar_odometry_mulran_default_kfm test_lidar_odometry_mulran
  LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
  MOLA_LOCALMAP_CLASS=mola::KeyframePointCloudMap
  ${MULRAN_ENV}
)
mola_lo_add_dataset_run(test_lidar_odometry_mulran_gicp_kfm test_lidar_odometry_mulran
  LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-gicp.yaml
  MOLA_LOCALMAP_CLASS=mola::KeyframePointCloudMap
  ${MULRAN_ENV}
)

endif()

# Test: from rosbag2 file, RSLIDAR data with XYZIRT channels
# -----------------------------------------------------------
set(RSLIDAR_DATASET_FILE "${mola_test_datasets_DIR}/../datasets/rslidar_warehouse/rslidar_fragment.mcap")
set(RSLIDAR_GT_TUM ${mola_lidar_odometry_SOURCE_DIR}/test/rslidar_fragment_gt.tum)
set(RSLIDAR_TOPIC "/rslidar_points")

if(EXISTS "${RSLIDAR_DATASET_FILE}")
  ament_add_gtest(test_lidar_odometry_rslidar test_lidar_odometry_rosbag2.cpp
    ENV LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    ENV LO_STATE_ESTIM_YAML=${DEFAULT_STATE_ESTIMATOR_YAML}
    ENV LO_TEST_ROSBAG2=${RSLIDAR_DATASET_FILE}
    ENV LO_TEST_LIDAR_TOPIC=${RSLIDAR_TOPIC}
    ENV LO_TEST_GT_TUM=${RSLIDAR_GT_TUM}
    ENV MOLA_PROFILER=false
    MOLA_USE_FIXED_LIDAR_POSE=true  # so we don't need /tf topic in test dataset
    MOLA_IGNORE_NO_POINT_STAMPS=false # make it fail if no timestamps are found
  )
  target_link_libraries(test_lidar_odometry_rslidar
    mrpt::mrpt_obs
    mola::mola_lidar_odometry
    mola::mola_input_rosbag2
    mola::mola_state_estimation_simple
  )

  # The keyframe-based local map, with LiDAR only (no IMU):
  mola_lo_add_dataset_run(test_lidar_odometry_rslidar_gicp_kfm test_lidar_odometry_rslidar
    LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-gicp.yaml
    MOLA_LOCALMAP_CLASS=mola::KeyframePointCloudMap
    LO_TEST_ROSBAG2=${RSLIDAR_DATASET_FILE}
    LO_TEST_LIDAR_TOPIC=${RSLIDAR_TOPIC}
    LO_TEST_GT_TUM=${RSLIDAR_GT_TUM}
    MOLA_USE_FIXED_LIDAR_POSE=true
    MOLA_IGNORE_NO_POINT_STAMPS=false
  )

  # The other shipped 3D pipelines on the same rosbag2 fragment (the NDT
  # pipelines stay on MulRan: their 0.1 bound is not met on this fragment):
  foreach(PIPELINE gicp icp icp-blend gicp-dual-tsdf fastlio-matching
      gicp-single-filter default-voxelavg)
    mola_lo_add_dataset_run(test_lidar_odometry_rslidar_${PIPELINE} test_lidar_odometry_rslidar
      LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-${PIPELINE}.yaml
      LO_TEST_ROSBAG2=${RSLIDAR_DATASET_FILE}
      LO_TEST_LIDAR_TOPIC=${RSLIDAR_TOPIC}
      LO_TEST_GT_TUM=${RSLIDAR_GT_TUM}
      MOLA_USE_FIXED_LIDAR_POSE=true
      MOLA_IGNORE_NO_POINT_STAMPS=false
    )
  endforeach()

  # The default pipeline with the keyframe-map local map, LiDAR only:
  mola_lo_add_dataset_run(test_lidar_odometry_rslidar_default_kfm test_lidar_odometry_rslidar
    LO_PIPELINE_YAML=${DEFAULT_PIPELINE_YAML}
    MOLA_LOCALMAP_CLASS=mola::KeyframePointCloudMap
    LO_TEST_ROSBAG2=${RSLIDAR_DATASET_FILE}
    LO_TEST_LIDAR_TOPIC=${RSLIDAR_TOPIC}
    LO_TEST_GT_TUM=${RSLIDAR_GT_TUM}
    MOLA_USE_FIXED_LIDAR_POSE=true
    MOLA_IGNORE_NO_POINT_STAMPS=false
  )

  # The cells-only pipeline, gated like the MulRan run:
  if(NOT (mola_metric_maps_FOUND AND mola_metric_maps_VERSION VERSION_LESS 3.8.0))
    mola_lo_add_dataset_run(test_lidar_odometry_rslidar_cells test_lidar_odometry_rslidar
      LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/lidar3d-cells.yaml
      LO_TEST_ROSBAG2=${RSLIDAR_DATASET_FILE}
      LO_TEST_LIDAR_TOPIC=${RSLIDAR_TOPIC}
      LO_TEST_GT_TUM=${RSLIDAR_GT_TUM}
      MOLA_USE_FIXED_LIDAR_POSE=true
      MOLA_IGNORE_NO_POINT_STAMPS=false
    )
  endif()

  # The KISS-ICP-like profile in extras/:
  mola_lo_add_dataset_run(test_lidar_odometry_rslidar_kissicp_like test_lidar_odometry_rslidar
    LO_PIPELINE_YAML=${mola_lidar_odometry_SOURCE_DIR}/pipelines/extras/lidar3d-kissicp-like.yaml
    LO_TEST_ROSBAG2=${RSLIDAR_DATASET_FILE}
    LO_TEST_LIDAR_TOPIC=${RSLIDAR_TOPIC}
    LO_TEST_GT_TUM=${RSLIDAR_GT_TUM}
    MOLA_USE_FIXED_LIDAR_POSE=true
    MOLA_IGNORE_NO_POINT_STAMPS=false
  )
else()
  message(STATUS "Skipping test for missing dataset: ${RSLIDAR_DATASET_FILE}")
endif()

# -----------------------------------------------------------------------------
# Integration tests: complete, headless mola-cli runs of the shipped launch
# files on the datasets above, as a user would launch them. Unlike the tests
# above, these also cover module loading, YAML launch files and their variable
# expansion, the dataset source modules, threading and shutdown.
# -----------------------------------------------------------------------------
find_package(Python3 REQUIRED COMPONENTS Interpreter)
ament_index_has_resource(MOLA_LAUNCHER_PREFIX packages mola_launcher)
find_program(MOLA_CLI_EXECUTABLE mola-cli
  PATHS ${MOLA_LAUNCHER_PREFIX}/bin
  NO_DEFAULT_PATH)

# mola_lo_add_cli_test(<name> <launch yaml> <reference tum> [ENV VAR=value ...])
function(mola_lo_add_cli_test NAME LAUNCH REFERENCE)
  cmake_parse_arguments(ARG "" "" "ENV" ${ARGN})
  ament_add_test(${NAME}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/run_mola_cli_dataset.py
      --mola-cli ${MOLA_CLI_EXECUTABLE}
      --launch ${mola_lidar_odometry_SOURCE_DIR}/mola-cli-launchs/${LAUNCH}
      --reference ${REFERENCE}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    # The module under test, found before any other installed copy of it:
    ENV MOLA_MODULES_LIB_PATH=$<TARGET_FILE_DIR:mola_lidar_odometry>
      ${LAUNCH_PIPELINE_ENV}
      ${ARG_ENV}
  )
endfunction()

if(NOT MOLA_CLI_EXECUTABLE)
  message(STATUS "Skipping mola-cli integration tests: mola-cli not found")
else()
  mola_lo_add_cli_test(test_mola_cli_kitti lidar_odometry_from_rawlog.yaml ${KITTI00_GT_TUM}
    ENV MOLA_INPUT_RAWLOG=${KITTI00_DATASET_FILE}
  )
  if(EXISTS ${MULRAN_KAIST01_DATASET_FILE})
    mola_lo_add_cli_test(test_mola_cli_mulran lidar_odometry_from_rawlog.yaml
      ${MULRAN_KAIST01_GT_TUM}
      ENV MOLA_INPUT_RAWLOG=${MULRAN_KAIST01_DATASET_FILE}
          ${FIXED_START_ENV}
          MOLA_DESKEW_METHOD=MotionCompensationMethod::IMU
    )
  endif()
  if(EXISTS ${RSLIDAR_DATASET_FILE})
    mola_lo_add_cli_test(test_mola_cli_rslidar_mcap lidar_odometry_from_rosbag2.yaml
      ${RSLIDAR_GT_TUM}
      ENV MOLA_INPUT_ROSBAG2=${RSLIDAR_DATASET_FILE}
          MOLA_LIDAR_TOPIC=${RSLIDAR_TOPIC}
          MOLA_USE_FIXED_LIDAR_POSE=true
          MOLA_IGNORE_NO_POINT_STAMPS=false
    )
  endif()
endif()

# Test: real ROS 2 launch with a rosbag2, local map published (or not) as a point cloud
# -----------------------------------------------------------------------------------
find_package(launch_testing_ament_cmake QUIET)
if(launch_testing_ament_cmake_FOUND AND EXISTS ${RSLIDAR_DATASET_FILE})
  add_launch_test(test_ros2_local_map_publishing.py
    TARGET test_ros2_local_map_publishing
    TIMEOUT 400
    ENV ${LAUNCH_PIPELINE_ENV}
    ARGS "rosbag:=${RSLIDAR_DATASET_FILE}"
  )
endif()

# Test: real ROS 2 launch with the smoother, initial localization on a prebuilt
# map (manual pose, or state estimator pose with and without the global search)
# -----------------------------------------------------------------------------------
set(INITIAL_LOCALIZATION_DATASET_DIR "${mola_test_datasets_DIR}/../datasets/ual/husky_benches")
if(launch_testing_ament_cmake_FOUND AND mola_state_estimation_smoother_FOUND AND
   EXISTS ${INITIAL_LOCALIZATION_DATASET_DIR}/dataset.yaml)
  add_launch_test(test_ros2_initial_localization.py
    TARGET test_ros2_initial_localization
    TIMEOUT 1200
    ENV LO_TEST_INITIAL_LOCALIZATION_DIR=${INITIAL_LOCALIZATION_DATASET_DIR}
  )
else()
  message(STATUS "Skipping test_ros2_initial_localization: needs launch_testing, "
    "mola_state_estimation_smoother and ${INITIAL_LOCALIZATION_DATASET_DIR}")
endif()
