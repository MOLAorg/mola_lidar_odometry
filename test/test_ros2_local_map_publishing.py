# -----------------------------------------------------------------------------
# Integration test: the ROS 2 launch of MOLA-LO publishes the local map as a
# point cloud when `publish_local_map` is enabled, and does not when disabled.
# The LiDAR scans of a rosbag2 are fed into the regular launch file (headless).
# -----------------------------------------------------------------------------

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import launch
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.util
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from rclpy.serialization import deserialize_message
from rclpy.time import Time
import rosbag2_py
from sensor_msgs.msg import PointCloud2

# The ROS 2 bridge appends "_points" to point cloud topics:
LOCAL_MAP_TOPIC = '/lidar_odometry/localmap_points'
POSE_TOPIC = '/lidar_odometry/pose'
# Only set if the default one cannot run here:
PIPELINE = os.environ.get('MOLA_ODOMETRY_PIPELINE_YAML', '')
LIDAR_TOPIC = '/rslidar_points'


def _skip_reason():
    """The test launches the installed package, which a Debian package build does not have
    yet when it runs the tests: skipped there, run under `colcon test`."""
    try:
        get_package_share_directory('mola_lidar_odometry')
    except PackageNotFoundError:
        return 'mola_lidar_odometry is not installed yet (e.g. a Debian package build)'
    return None


SKIP_REASON = _skip_reason()

# Generous, for slow CI machines:
MAX_WAIT_SECONDS = 90.0
# With publishing disabled, how long to keep listening once LO is running:
QUIET_PERIOD_SECONDS = 10.0
# Scans are sent at this rate, their time stamps this far apart:
SCAN_PERIOD_SECONDS = 0.1


def _read_scans(bag_file):
    """Return all the scans of the bag, in order."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_file, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    # Either one returns (topic, serialized message, ...); the former is deprecated
    # where the latter exists:
    read_next = reader.read_next_ext if hasattr(reader, 'read_next_ext') else reader.read_next
    scans = []
    while reader.has_next():
        topic, data = read_next()[:2]
        if topic == LIDAR_TOPIC:
            scans.append(deserialize_message(data, PointCloud2))
    return scans


@pytest.mark.launch_test
@launch_testing.parametrize('publish_local_map', ['True', 'False'])
def generate_test_description(publish_local_map):
    if SKIP_REASON:
        # nothing to launch: keep the launch alive until the (skipped) tests have run
        return launch.LaunchDescription([
            DeclareLaunchArgument('rosbag', default_value=''),
            launch_testing.util.KeepAliveProc(),
            launch_testing.actions.ReadyToTest(),
        ])
    lo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('mola_lidar_odometry'),
            'ros2-launchs', 'ros2-lidar-odometry.launch.py')),
        launch_arguments={
            'lidar_topic_name': LIDAR_TOPIC,
            # Large clouds: no scan is to be lost on its way in, whatever the machine load.
            'lidar_qos_reliability': 'reliable',
            'ignore_lidar_pose_from_tf': 'True',
            'use_rviz': 'False',
            'use_mola_gui': 'False',
            'use_diagnostic_aggregator': 'False',
            'publish_local_map': publish_local_map,
            **({'mola_lo_pipeline': PIPELINE} if PIPELINE else {}),
        }.items())

    return launch.LaunchDescription([
        DeclareLaunchArgument('rosbag', description='rosbag2 file with LiDAR scans'),
        # Publish on every chance, not only every N scans, to keep the test short:
        SetEnvironmentVariable('MOLA_PUBLISH_LOCAL_MAP_UPDATES_EVERY_N', '1'),
        lo_launch,
        launch_testing.actions.ReadyToTest(),
    ])


class TestLocalMapPublishing(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_local_map_publishing')
        self.local_map_points = []
        self.poses_received = 0
        self.node.create_subscription(
            PointCloud2, LOCAL_MAP_TOPIC,
            lambda msg: self.local_map_points.append(msg.width * msg.height),
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(
            Odometry, POSE_TOPIC, self._on_pose, qos_profile_sensor_data)
        # The scans are sent from here, for as long as the test spins the node:
        self.scans = []
        self.first_stamp = None
        self.scans_sent = 0
        self.scan_publisher = self.node.create_publisher(PointCloud2, LIDAR_TOPIC, 10)
        self.node.create_timer(SCAN_PERIOD_SECONDS, self._send_next_scan)

    def tearDown(self):
        self.node.destroy_node()

    def _on_pose(self, _msg):
        self.poses_received += 1

    def _send_next_scan(self):
        """
        Send one scan, once LO is listening.

        The short bag is replayed back and forth, so the motion has no jumps, and
        with time stamps that always increase: LO drops any scan older than the
        last one it processed, as those of a bag played again from its start.
        """
        if not self.scans or self.scan_publisher.get_subscription_count() == 0:
            return
        last = len(self.scans) - 1
        k = self.scans_sent % (2 * last)
        scan = self.scans[k if k <= last else 2 * last - k]
        stamp = self.first_stamp + Duration(seconds=self.scans_sent * SCAN_PERIOD_SECONDS)
        scan.header.stamp = stamp.to_msg()
        self.scan_publisher.publish(scan)
        self.scans_sent += 1

    def _spin_until(self, condition, timeout):
        end = time.time() + timeout
        while time.time() < end and not condition():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return condition()

    def test_local_map_topic(self, publish_local_map, test_args):
        if SKIP_REASON:
            self.skipTest(SKIP_REASON)
        scans = _read_scans(test_args['rosbag'])
        self.assertGreater(len(scans), 1, f'No scans on {LIDAR_TOPIC} in the rosbag')
        self.first_stamp = Time.from_msg(scans[0].header.stamp)
        self.scans = scans

        # LO must be running and estimating poses in both cases:
        self.assertTrue(
            self._spin_until(lambda: self.poses_received > 0, MAX_WAIT_SECONDS),
            f'No odometry received on {POSE_TOPIC}')

        if publish_local_map == 'True':
            self.assertTrue(
                self._spin_until(
                    lambda: any(n > 0 for n in self.local_map_points), MAX_WAIT_SECONDS),
                f'No non-empty point cloud received on {LOCAL_MAP_TOPIC}')
        else:
            # Listen for a while, and until LO has estimated more poses meanwhile:
            first_poses = self.poses_received
            quiet_end = time.time() + QUIET_PERIOD_SECONDS
            self.assertTrue(
                self._spin_until(
                    lambda: time.time() >= quiet_end and self.poses_received > first_poses,
                    MAX_WAIT_SECONDS),
                f'No more odometry received on {POSE_TOPIC}')
            self.assertEqual(
                self.local_map_points, [],
                f'Local map published on {LOCAL_MAP_TOPIC} despite publish_local_map=False')

