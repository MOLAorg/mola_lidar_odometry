#!/usr/bin/env python3
# Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria, and individual contributors.
# SPDX-License-Identifier: GPL-3.0
"""
With gnss_mode:=live_georef, the ROS 2 launch file levels the first pose with the
IMU, unless the user chose how to start. The other modes are not affected.
Usage: test_launch_live_georef_start.py <ros2-lidar-odometry.launch.py>
"""
import importlib.util
import os
import sys

from launch import LaunchContext
from launch.utilities import perform_substitutions

METHOD = 'MOLA_LO_INITIAL_LOCALIZATION_METHOD'
TIMEOUT = 'MOLA_LO_INITIAL_IMU_NO_DATA_TIMEOUT'
FROM_IMU = 'InitLocalization::PitchAndRollFromIMU'

spec = importlib.util.spec_from_file_location('lo_launch', sys.argv[1])
lo_launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lo_launch)


def resolve(mode, **kwargs):
    ctx = LaunchContext()
    ctx.launch_configurations.update({
        'gnss_mode': mode,
        'use_state_estimator': 'True',
        'estimate_geo_reference': '',
        'initial_localization_method': '',
        'initial_pose': '',
        'mola_initial_map_mm_file': '""',
        'mola_initial_map_sm_file': '""',
    })
    ctx.launch_configurations.update(kwargs)
    values = {perform_substitutions(ctx, a.name): perform_substitutions(ctx, a.value)
              for a in lo_launch.resolve_gnss_mode(ctx)}
    return values.get(METHOD), values.get(TIMEOUT)


def check(got, expected, what):
    if got != expected:
        print(f'FAIL: {what}: got {got!r}, expected {expected!r}')
        sys.exit(1)
    print(f'OK: {what}: {got!r}')


POSE_VARS = ('MOLA_INITIAL_PITCH', 'MOLA_INITIAL_ROLL')
for var in (METHOD, TIMEOUT, *POSE_VARS):
    os.environ.pop(var, None)
check(resolve('live_georef'), (FROM_IMU, '5.0'), 'live_georef')
check(resolve('none'), (None, None), 'none')
check(resolve('log_only'), (None, None), 'log_only')
check(resolve('relocalize')[0], 'InitLocalization::FromStateEstimator', 'relocalize')
for arg, value in (('initial_localization_method', 'InitLocalization::FixedPose'),
                   ('initial_pose', '[1, 2, 0, 90, 0, 0]'),
                   ('mola_initial_map_mm_file', '/a/map.mm'),
                   ('mola_initial_map_sm_file', '/a/map.simplemap')):
    check(resolve('live_georef', **{arg: value}), (None, None), f'live_georef with {arg}')
for var in POSE_VARS:
    os.environ[var] = '12'
    check(resolve('live_georef'), (None, None), f'live_georef with {var}')
    os.environ.pop(var)
os.environ[TIMEOUT] = '20'
check(resolve('live_georef'), (FROM_IMU, None), 'an explicit time limit is kept')
os.environ[METHOD] = 'InitLocalization::FixedPose'
check(resolve('live_georef'), (None, None), 'an explicit method is kept')
