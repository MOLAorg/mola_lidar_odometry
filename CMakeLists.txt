# ------------------------------------------------------------------------------
#        A Modular Optimization framework for Localization and mApping
#                               (MOLA)
#
# Copyright (C) 2018-2026, Jose Luis Blanco-Claraco
# All rights reserved.
# Released under GNU GPL v3. See LICENSE file
# ------------------------------------------------------------------------------

# Minimum CMake vesion: limited by CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS
cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+

if("$ENV{ROS_VERSION}" STREQUAL "2")
    set(DETECTED_ROS2 TRUE)
endif()

# Tell CMake we'll use C++ for use in its tests/flags
project(mola_lidar_odometry LANGUAGES CXX)

# MOLA CMake scripts: "mola_xxx()"
find_package(mola_common REQUIRED)

# find dependencies:
find_package(mrpt_maps REQUIRED)
find_package(CLI11 REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(mola_kernel REQUIRED)
find_package(mola_yaml REQUIRED)
find_package(mp2p_icp REQUIRED)
find_package(mp2p_icp_filters REQUIRED)

# The wall leveling of the fused path (WallUpReader) needs mp2p_icp's up
# estimation API: say so at configure time, instead of silently losing it.
set(_up_api_cov FALSE)
set(_up_api_check FALSE)
get_target_property(_mp2p_filters_inc mola::mp2p_icp_filters INTERFACE_INCLUDE_DIRECTORIES)
foreach(_dir ${_mp2p_filters_inc})
  set(_hdr "${_dir}/mp2p_icp_filters/estimate_up_from_normals.h")
  if(EXISTS "${_hdr}")
    file(STRINGS "${_hdr}" _m REGEX "define MP2P_ICP_HAS_ESTIMATE_UP_COVARIANCE")
    if(_m)
      set(_up_api_cov TRUE)
    endif()
    file(STRINGS "${_hdr}" _m REGEX "define MP2P_ICP_HAS_UP_REFERENCES_CHECK")
    if(_m)
      set(_up_api_check TRUE)
    endif()
  endif()
endforeach()
if(NOT _up_api_cov)
  message(WARNING "mp2p_icp ${mp2p_icp_VERSION} has no up covariance API "
    "(MP2P_ICP_HAS_ESTIMATE_UP_COVARIANCE): --output-fused-gravity-leveled-walls will fail "
    "at startup in this build.")
elseif(NOT _up_api_check)
  message(WARNING "mp2p_icp ${mp2p_icp_VERSION} cannot check walls against floors "
    "(MP2P_ICP_HAS_UP_REFERENCES_CHECK): --output-fused-gravity-leveled-walls will take "
    "readings of sloped ground and leaning walls in this build.")
endif()
find_package(mola_pose_list REQUIRED)
find_package(mola_imu_preintegration REQUIRED)
find_package(mola_relocalization REQUIRED)

# -----------------------
# define lib:
set(LIB_SRCS
  module/src/AdaptiveDecimation.cpp
  module/src/BendMeter.cpp
  module/src/GravityLeveler.cpp
  module/src/GyroClockCheck.cpp
  module/src/IcpPrior.cpp
  module/src/InitialLevelCheck.cpp
  module/src/KeyframeAttachments.cpp
  module/src/KeyframeDecider.cpp
  module/src/LidarOdometry_Main.cpp
  module/src/MapFrameRelevel.cpp
  module/src/PointTimeOutlierFilter.cpp
  module/src/PriorInnovation.cpp
  module/src/RayCorrection.cpp
  module/src/RayCorrectionSizer.cpp
  module/src/RayCorrectionTracker.cpp
  module/src/RayErrorEstimator.cpp
  module/src/SimplemapLeveling.cpp
  module/src/WallUpReader.cpp
  module/src/LidarOdometry_Relocalization.cpp
  module/src/LidarOdometry_Parameters.cpp
  module/src/LidarOdometry_Initialize.cpp
  module/src/LidarOdometry_ProcessScan.cpp
  module/src/LidarOdometry_LearnedCovariance.cpp
  module/src/LidarOdometry_AdaptiveVariables.cpp
  module/src/LidarOdometry_LocalMapRebuild.cpp
  module/src/LidarOdometry_RayCorrection.cpp
  module/src/LidarOdometry_MapServer.cpp
  module/src/LidarOdometry_GUI.cpp
  module/src/LidarOdometry_SensorCallbacks.cpp
  module/src/LidarOdometry_Publish.cpp
  module/src/LidarOdometry_InitialLocalization.cpp
  module/src/LidarOdometry_SearchAfterGap.cpp
  # Last:
  module/src/register.cpp
)

set(LIB_PUBLIC_HDRS
  module/include/mola_lidar_odometry/AdaptiveDecimation.h
  module/include/mola_lidar_odometry/BendMeter.h
  module/include/mola_lidar_odometry/GravityLeveler.h
  module/include/mola_lidar_odometry/GyroClockCheck.h
  module/include/mola_lidar_odometry/IcpPrior.h
  module/include/mola_lidar_odometry/InitialLevelCheck.h
  module/include/mola_lidar_odometry/KeyframeAttachments.h
  module/include/mola_lidar_odometry/LidarOdometry.h
  module/include/mola_lidar_odometry/MapFrameRelevel.h
  module/include/mola_lidar_odometry/PointTimeOutlierFilter.h
  module/include/mola_lidar_odometry/PriorInnovation.h
  module/include/mola_lidar_odometry/RayCorrection.h
  module/include/mola_lidar_odometry/RayCorrectionSizer.h
  module/include/mola_lidar_odometry/RayCorrectionTracker.h
  module/include/mola_lidar_odometry/RayErrorEstimator.h
  module/include/mola_lidar_odometry/PoseHistory.h
  module/include/mola_lidar_odometry/SimplemapLeveling.h
  module/include/mola_lidar_odometry/WallUpReader.h
)

mola_add_library(
  TARGET ${PROJECT_NAME}
  SOURCES ${LIB_SRCS} ${LIB_PUBLIC_HDRS}
  PUBLIC_LINK_LIBRARIES
    mrpt::mrpt_maps
    mola::mola_kernel
    mola::mola_yaml
    mola::mp2p_icp
    mola::mp2p_icp_filters
    mola::mola_pose_list
    mola::mola_imu_preintegration
  PRIVATE_LINK_LIBRARIES
    Eigen3::Eigen
    mola::mola_relocalization
  CMAKE_DEPENDENCIES
    mola_kernel
    mola_yaml
    mola_pose_list
    mola_imu_preintegration
    mp2p_icp
    mp2p_icp_filters
    mrpt_maps
)

# libcfgpath (cfgpath.h) uses FSFindFolder()/FSRefMakePath() on macOS:
if(APPLE)
  target_link_libraries(${PROJECT_NAME} PRIVATE "-framework CoreServices")
endif()

# mola_add_library() expects headers under "ROOT/include", so do this manually here:
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/module/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE src
)
install(
  DIRECTORY module/include/
  DESTINATION ${CMAKE_INSTALL_PREFIX}/include
)

mola_version_to_hexadecimal(MP2P_ICP_VERSION_HEX "${mp2p_icp_VERSION}")
target_compile_definitions(${PROJECT_NAME} PRIVATE MP2P_ICP_VERSION=${MP2P_ICP_VERSION_HEX})

get_target_property(MY_VERSION ${PROJECT_NAME} VERSION)
target_compile_definitions(${PROJECT_NAME} PRIVATE MOLA_LO_VERSION=\"${MY_VERSION}\")

option(ENABLE_ONLINE_VERSION_CHECK "Enable checking for new versions" ON)
if(ENABLE_ONLINE_VERSION_CHECK)
    target_compile_definitions(${PROJECT_NAME}  PRIVATE MOLA_LO_HAS_ONLINE_VERSION_CHECK)
endif()

# CLI apps
# ---------------------------------
find_package(mola_input_kitti_dataset) # optional
find_package(mola_input_kitti360_dataset) # optional
find_package(mola_input_mulran_dataset) # optional
find_package(mola_input_rawlog) # optional
find_package(mola_input_rosbag2) # optional
find_package(mola_input_rosbag1) # optional
find_package(mola_input_paris_luco_dataset) # optional
find_package(mola_state_estimation_simple QUIET) # optional
find_package(mola_state_estimation_smoother QUIET) # optional

mola_add_executable(
  TARGET  mola-lidar-odometry-cli
  SOURCES apps/mola-lidar-odometry-cli.cpp
  LINK_LIBRARIES
  ${PROJECT_NAME}
  mrpt::mrpt_maps
  CLI11::CLI11
)
target_compile_definitions(mola-lidar-odometry-cli PRIVATE MOLA_LO_VERSION=\"${MY_VERSION}\")

find_package(TBB QUIET)  # optional: to cap the threads of parallel algorithms
if(TBB_FOUND)
  target_link_libraries(mola-lidar-odometry-cli TBB::tbb)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE MOLA_LO_CLI_HAS_TBB)
endif()

if(mola_state_estimation_simple_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With mola_state_estimation_simple = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_state_estimation_simple)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_SE_SIMPLE)
else()
  message(STATUS "mola-lidar-odometry-cli: With mola_state_estimation_simple = NO")
endif()

# Links a library whose classes are only created by name, through
# mrpt::rtti::classFactory(). No symbol of it is referenced, so the linker
# would drop it unless told to keep it, and its classes would not be
# registered at runtime ("missing plugin .so file?").
function(mola_lo_link_plugin_library TARGET LIB)
  if(APPLE)
    # ld64 already records every dylib, unless -dead_strip_dylibs is used:
    target_link_libraries(${TARGET} ${LIB} "-Wl,-needed_library,$<TARGET_LINKER_FILE:${LIB}>")
  elseif(MSVC)
    target_link_libraries(${TARGET} ${LIB})
  else()
    target_link_libraries(${TARGET}
      "-Wl,--push-state,--no-as-needed"
      ${LIB}
      "-Wl,--pop-state"
    )
  endif()
endfunction()

# The smoother is not a compile-time fallback like the simple estimator above.
# It is selected by class name with --state-estimator, so just keep it linked.
if(mola_state_estimation_smoother_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With mola_state_estimation_smoother = YES")
  # Its exported target names GTSAM by bare name, so the gtsam targets must
  # exist in this scope too:
  find_package(GTSAM QUIET)
  find_package(GTSAM_UNSTABLE QUIET)
  mola_lo_link_plugin_library(mola-lidar-odometry-cli mola::mola_state_estimation_smoother)
else()
  message(STATUS "mola-lidar-odometry-cli: With mola_state_estimation_smoother = NO")
endif()

if(mola_input_kitti_dataset_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With Kitti = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_input_kitti_dataset)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_INPUT_KITTI)
else()
  message(STATUS "mola-lidar-odometry-cli: With Kitti = NO")
endif()

if(mola_input_kitti360_dataset_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With Kitti360 = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_input_kitti360_dataset)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_INPUT_KITTI360)
else()
  message(STATUS "mola-lidar-odometry-cli: With Kitti360 = NO")
endif()

if(mola_input_mulran_dataset_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With Mulran = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_input_mulran_dataset)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_INPUT_MULRAN)
else()
  message(STATUS "mola-lidar-odometry-cli: With Mulran = NO")
endif()

if(mola_input_rawlog_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With Rawlog = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_input_rawlog)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_INPUT_RAWLOG)
else()
  message(STATUS "mola-lidar-odometry-cli: With Rawlog = NO")
endif()

if(mola_input_rosbag2_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With rosbag2 = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_input_rosbag2)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_INPUT_ROSBAG2)
else()
  message(STATUS "mola-lidar-odometry-cli: With rosbag2 = NO")
endif()

if(mola_input_rosbag1_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With rosbag1 = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_input_rosbag1)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_INPUT_ROSBAG1)
else()
  message(STATUS "mola-lidar-odometry-cli: With rosbag1 = NO")
endif()

if(mola_input_paris_luco_dataset_FOUND)
  message(STATUS "mola-lidar-odometry-cli: With paris_luco = YES")
  target_link_libraries(mola-lidar-odometry-cli mola::mola_input_paris_luco_dataset)
  target_compile_definitions(mola-lidar-odometry-cli PRIVATE HAVE_MOLA_INPUT_PARIS_LUCO)
else()
  message(STATUS "mola-lidar-odometry-cli: With paris_luco = NO")
endif()


# Install files:
install(
  DIRECTORY
    config
    mola-cli-launchs
    pipelines
    ros2-launchs
    rviz2
    state-estimator-params
  DESTINATION
    share/${PROJECT_NAME}
)

# The per-dataset knowledge behind all the wrappers below. They locate it
# relative to themselves, so it has to land in share/ under this exact name.
install(
  DIRECTORY
    scripts/lib/
  DESTINATION
    share/${PROJECT_NAME}/scripts-lib
)

# Install the dataset wrappers too. Every dataset gets a "gui" one (online
# replay through mola-cli) and a "cli" one (offline batch through
# mola-lidar-odometry-cli); both are thin front-ends over the same profile in
# scripts-lib/profiles/. Ouster is gui-only: it is a live source, which the
# offline CLI cannot read.
set(MOLA_LO_DATASET_WRAPPERS
    botanicgarden
    citrusfarm
    conslam
    fomo
    geode
    grandtour
    hilti2022
    kitti
    kitti360
    kitti-raw
    mcd
    mulran
    newer-college
    ntu-viral
    odyssey
    oxford-spires
    paris-luco
    rawlog
    rosbag1
    rosbag2
    vbr
    # TIERS records five lidars at once, so it gets one wrapper per sensor
    # rather than one that silently picks a winner:
    tiers-ouster-os0
    tiers-ouster-os1
    tiers-velodyne
    tiers-livox-horizon
    tiers-livox-avia
)

set(MOLA_LO_WRAPPER_PATHS scripts/mola-lo-gui-ouster scripts/mola-lo-gui-ouster-rev8)
foreach(ds ${MOLA_LO_DATASET_WRAPPERS})
  list(APPEND MOLA_LO_WRAPPER_PATHS
       scripts/mola-lo-gui-${ds}
       scripts/mola-lo-cli-${ds})
endforeach()

install(
  PROGRAMS
    ${MOLA_LO_WRAPPER_PATHS}
    scripts/mola-kitti-raw-to-rosbag2
  DESTINATION
    bin
)

# -----------------------------------------------------------------------------
#  ROS2
# -----------------------------------------------------------------------------
if(DETECTED_ROS2)
  # find dependencies
  find_package(ament_cmake REQUIRED)

  if(BUILD_TESTING)
    # Humble's python_cmake_module (via launch_testing_ament_cmake) still uses
    # the FindPythonInterp module removed in CMake >= 3.27.
    if(POLICY CMP0148)
      cmake_policy(SET CMP0148 OLD)
    endif()
    find_package(ament_lint_auto REQUIRED)
    find_package(ament_cmake_gtest REQUIRED)
    ament_lint_auto_find_test_dependencies()

    add_subdirectory(test)
  endif()

  ament_package()
endif()
