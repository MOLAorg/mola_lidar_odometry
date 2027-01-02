#!/usr/bin/env python3
# Copyright (C) 2018-2027 Jose Luis Blanco, University of Almeria, and individual contributors.
# SPDX-License-Identifier: GPL-3.0
"""
The ROS 2 launch file: the use of the IMU by default, and the frame of the LiDAR poses for the
smoother, one of their own only if they are its only source of the pose.
Usage: test_launch_state_estimator.py <ros2-lidar-odometry.launch.py>
"""
import importlib.util
import os
import sys

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.utilities import perform_substitutions

FRAME = 'MOLA_LO_STATE_ESTIMATOR_FRAME'
START = 'MOLA_LO_INITIAL_LOCALIZATION_METHOD'
DESKEW = 'MOLA_DESKEW_METHOD'

spec = importlib.util.spec_from_file_location('lo_launch', sys.argv[1])
lo_launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lo_launch)
lo_launch.get_package_share_directory = lambda name: '/share/' + name
# The parameter file of the smoother is looked for in its package, which may not be installed:
lo_launch.resolve_state_estimator_config = lambda context, *args, **kwargs: []

for name in (FRAME, START, DESKEW):
    os.environ.pop(name, None)


def environment(variables, **kwargs):
    """Returns some variables after the whole launch description, without running its nodes."""
    ctx = LaunchContext()
    ctx.launch_configurations.update({'lidar_topic_name': '/points', **kwargs})
    before = dict(os.environ)

    def visit(entities):
        for e in entities or []:
            if isinstance(e, (DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable)):
                visit(e.visit(ctx))
    try:
        visit(lo_launch.generate_launch_description().entities)
        return tuple(os.environ.get(v) for v in variables)
    finally:
        os.environ.clear()
        os.environ.update(before)


def check(got, expected, what):
    if got != expected:
        print(f'FAIL: {what}: got {got!r}, expected {expected!r}')
        sys.exit(1)
    print(f'OK: {what}: {got!r}')


# The estimator and what is published:
SIMPLE = 'mola::state_estimation_simple::StateEstimationSimple'
SMOOTHER = 'mola::state_estimation_smoother::StateEstimationSmoother'
ESTIMATOR = ('MOLA_STATE_ESTIMATOR', 'MOLA_LOCALIZATION_PUBLISH_TF_SOURCE',
             'MOLA_LOCALIZATION_PUBLISH_ODOM_MSGS_SOURCE', FRAME)
check(environment(ESTIMATOR, imu_topic_name='/imu/data'),
      (SIMPLE, 'lidar_odometry', 'lidar_odometry', None), 'by default, with an IMU')
check(environment(ESTIMATOR, use_state_estimator='True'),
      (SMOOTHER, 'state_estimation', 'state_estimation', 'lidar_odometry'), 'smoother')

# The frame of the LiDAR poses:
for arg, value in (('start_mapping_enabled', 'False'), ('odom_topic_name', '/odom'),
                   ('mola_initial_map_mm_file', '/a/map.mm'),
                   ('mola_initial_map_sm_file', '/a/map.simplemap'),
                   ('gnss_mode', 'live_georef'), ('mola_lo_reference_frame', 'odom_lidar')):
    check(environment([FRAME], use_state_estimator='True', **{arg: value}), (None,),
          f'smoother and {arg}')
os.environ[FRAME] = 'mine'
check(environment([FRAME], use_state_estimator='True'), ('mine',), 'an explicit frame is kept')
del os.environ[FRAME]

# The de-skew and the start:
METHOD = 'MotionCompensationMethod::'
FIXED = 'InitLocalization::FixedPose'
IMU_USE = (DESKEW, START)
check(environment(IMU_USE), (None, None), 'de-skew and start: left to the pipeline')
check(environment(IMU_USE, use_imu_for_lio='True'), (METHOD + 'IMU', None), 'use_imu_for_lio')
check(environment(IMU_USE, use_imu_for_lio='False'), (METHOD + 'Linear', FIXED), 'without the IMU')
check(environment(IMU_USE, enforce_planar_motion='True'), (None, FIXED), 'planar motion')
check(environment(IMU_USE, mola_deskew_method=METHOD + 'None'), (METHOD + 'None', None),
      'de-skew method given')
check(environment([START], use_imu_for_lio='False', initial_localization_method='x'), ('x',),
      'start given')
