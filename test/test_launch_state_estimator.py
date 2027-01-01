#!/usr/bin/env python3
# Copyright (C) 2018-2027 Jose Luis Blanco, University of Almeria, and individual contributors.
# SPDX-License-Identifier: GPL-3.0
"""
The ROS 2 launch file picks the smoother if an IMU topic is given, only when MOLA-LO is used
as an odometry, and then gives it the LiDAR poses in a frame of their own.
Usage: test_launch_state_estimator.py <ros2-lidar-odometry.launch.py>
"""
import importlib.util
import os
import sys

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.utilities import perform_substitutions

FRAME = 'MOLA_LO_STATE_ESTIMATOR_FRAME'

spec = importlib.util.spec_from_file_location('lo_launch', sys.argv[1])
lo_launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lo_launch)
# Whether the package of the smoother is installed is not what is tested here:
installed = True


def get_package_prefix(name):
    if not installed:
        raise lo_launch.PackageNotFoundError(name)
    return '/'


lo_launch.get_package_prefix = get_package_prefix

DEFAULTS = {
    'use_state_estimator': 'auto',
    'imu_topic_name': '',
    'use_imu_for_lio': 'auto',
    'mola_deskew_method': '',
    'initial_localization_method': '',
    'start_mapping_enabled': 'True',
    'lidar_topic_type': 'PointCloud2',
    'enforce_planar_motion': 'False',
    'forward_ros_tf_odom_to_mola': 'False',
    'odom_topic_name': '',
    'gnss_mode': 'none',
    'localization_publish_tf_source': '',
    'mola_initial_map_mm_file': '""',
    'mola_initial_map_sm_file': '""',
    'mola_lo_reference_frame': 'map',
    'mola_state_estimator_reference_frame': 'map',
}


def resolve(**kwargs):
    """Returns the resolved use_state_estimator and the frame of the LiDAR poses, if set."""
    ctx = LaunchContext()
    ctx.launch_configurations.update(DEFAULTS)
    ctx.launch_configurations.update(kwargs)
    for action in lo_launch.resolve_use_state_estimator(ctx):
        action.execute(ctx)
    frames = [perform_substitutions(ctx, a.value) for a in lo_launch.lidar_poses_as_odometry(ctx)
              if perform_substitutions(ctx, a.name) == FRAME]
    return ctx.launch_configurations['use_state_estimator'], *frames


def published(**kwargs):
    """Returns the source of /tf and that of the odometry messages, as set by the choice."""
    ctx = LaunchContext()
    ctx.launch_configurations.update(DEFAULTS)
    ctx.launch_configurations.update(kwargs)
    for action in lo_launch.resolve_use_state_estimator(ctx):
        action.execute(ctx)
    return (ctx.launch_configurations['localization_publish_tf_source'],
            ctx.launch_configurations.get('localization_publish_odom_source', ''))


def check(got, expected, what):
    if got != expected:
        print(f'FAIL: {what}: got {got!r}, expected {expected!r}')
        sys.exit(1)
    print(f'OK: {what}: {got!r}')


os.environ.pop(FRAME, None)
IMU = {'imu_topic_name': '/imu/data'}
check(resolve(), ('False',), 'no IMU topic given')
check(resolve(**IMU), ('True', 'lidar_odometry'), 'an IMU topic')
check(resolve(use_state_estimator='True'), ('True', 'lidar_odometry'), 'the smoother, asked for')
check(resolve(use_state_estimator='False', **IMU), ('False',), 'the simple one, asked for')
check(resolve(lidar_topic_type='LaserScan', **IMU), ('False',), 'an IMU topic and a 2D LiDAR')
check(resolve(enforce_planar_motion='True', **IMU), ('False',), 'an IMU topic and planar motion')
for arg, value in (('start_mapping_enabled', 'False'), ('odom_topic_name', '/odom'),
                   ('mola_initial_map_mm_file', '/a/map.mm'),
                   ('mola_initial_map_sm_file', '/a/map.simplemap')):
    check(resolve(**IMU, **{arg: value}), ('False',), f'an IMU topic and {arg}')
    check(resolve(use_state_estimator='True', **{arg: value}), ('True',),
          f'the smoother and {arg}')
check(resolve(forward_ros_tf_odom_to_mola='True', **IMU), ('False',), 'odometry from /tf')
check(resolve(gnss_mode='live_georef', use_state_estimator='True'), ('True',), 'GNSS')
check(resolve(mola_lo_reference_frame='odom', **IMU), ('True',), 'already another frame')
os.environ[FRAME] = 'mine'
check(resolve(**IMU), ('True',), 'an explicit frame is kept')
os.environ.pop(FRAME)
check(published(**IMU), ('lidar_odometry', 'any'), 'an IMU topic: same /tf, both poses')
check(published(localization_publish_tf_source='x', **IMU), ('x', 'any'), 'source of /tf given')
check(published(use_state_estimator='True', **IMU), ('', ''), 'asked for: published by the smoother')
check(published(), ('', ''), 'no IMU topic: as before')
check(resolve(use_imu_for_lio='True'), ('True', 'lidar_odometry'), 'use_imu_for_lio')
check(resolve(use_imu_for_lio='False', **IMU), ('False',), 'LiDAR-only, with an IMU topic')


def deskew_and_start(**kwargs):
    ctx = LaunchContext()
    ctx.launch_configurations.update({
        'use_imu_for_lio': 'auto', 'mola_deskew_method': '', 'initial_localization_method': '',
        'enforce_planar_motion': 'False'})
    ctx.launch_configurations.update(kwargs)
    values = {perform_substitutions(ctx, a.name): perform_substitutions(ctx, a.value)
              for a in lo_launch.resolve_use_imu_for_lio(ctx)}
    return values.get('MOLA_DESKEW_METHOD'), values.get('MOLA_LO_INITIAL_LOCALIZATION_METHOD')


METHOD = 'MotionCompensationMethod::'
FIXED = 'InitLocalization::FixedPose'
os.environ.pop('MOLA_LO_INITIAL_LOCALIZATION_METHOD', None)
check(deskew_and_start(), (None, None), 'de-skew and start: left to the pipeline')
check(deskew_and_start(use_imu_for_lio='True'), (METHOD + 'IMU', None), 'de-skew: use_imu_for_lio')
check(deskew_and_start(use_imu_for_lio='False'), (METHOD + 'Linear', FIXED), 'de-skew: LiDAR-only')
check(deskew_and_start(enforce_planar_motion='True'), (None, FIXED), 'start: planar motion')
check(deskew_and_start(mola_deskew_method=METHOD + 'None'), (METHOD + 'None', None), 'de-skew: given')
check(deskew_and_start(use_imu_for_lio='False', initial_localization_method='x'),
      (METHOD + 'Linear', None), 'start: given')

installed = False
check(resolve(**IMU), ('False',), 'the smoother is not installed')


# The whole launch description, in its order, without running the nodes:
def environment(**kwargs):
    ctx = LaunchContext()
    ctx.launch_configurations.update({'lidar_topic_name': '/points', **kwargs})
    lo_launch.get_package_share_directory = lambda name: '/share/' + name
    before = dict(os.environ)

    def visit(entities):
        for e in entities or []:
            if isinstance(e, (DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable)) \
                    or type(e).__name__ == 'SetLaunchConfiguration':
                visit(e.visit(ctx))
    try:
        visit(lo_launch.generate_launch_description().entities)
        return {v: os.environ.get(v) for v in (
            'MOLA_STATE_ESTIMATOR', 'MOLA_LOCALIZATION_PUBLISH_TF_SOURCE',
            'MOLA_LOCALIZATION_PUBLISH_ODOM_MSGS_SOURCE', FRAME, 'MOLA_DESKEW_METHOD')}
    finally:
        os.environ.clear()
        os.environ.update(before)


installed = True
SIMPLE = 'mola::state_estimation_simple::StateEstimationSimple'
SMOOTHER = 'mola::state_estimation_smoother::StateEstimationSmoother'
os.environ.pop('MOLA_DESKEW_METHOD', None)
check(tuple(environment().values()), (SIMPLE, 'lidar_odometry', 'lidar_odometry', None, None),
      'environment, LiDAR only')
check(tuple(environment(**IMU).values()), (SMOOTHER, 'lidar_odometry', '', 'lidar_odometry', None),
      'environment, with an IMU')
check(tuple(environment(use_state_estimator='True', **IMU).values()),
      (SMOOTHER, 'state_estimation', 'state_estimation', 'lidar_odometry', None),
      'environment, smoother asked for')
