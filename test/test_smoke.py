"""Check the three topics used by the RViz demo on a Livox Avia rosbag2."""
import math
import os
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

BAG = os.path.expanduser(os.environ.get('BATCH_LIO_BAG', '~/batch_lio_ws/bags/quick-shack'))
HAS_BAG = os.path.isfile(os.path.join(BAG, 'metadata.yaml'))
NEED_MESSAGES = 5
PATH_LIMIT = 4


def generate_test_description():
    if not HAS_BAG:
        return launch.LaunchDescription([launch_testing.actions.ReadyToTest()])
    cfg = os.path.join(get_package_share_directory('batch_lio'), 'config', 'avia.yaml')
    mapping = launch_ros.actions.Node(
        package='batch_lio',
        executable='batchlio_mapping',
        name='laserMapping',
        parameters=[cfg, {'publish.path_max_poses': PATH_LIMIT}],
        output='screen',
    )
    player = launch.actions.ExecuteProcess(
        cmd=['ros2', 'bag', 'play', BAG, '--rate', '2.0', '--topics',
             '/livox/lidar', '/livox/imu'],
        output='screen',
    )
    return launch.LaunchDescription([
        mapping,
        launch.actions.TimerAction(period=1.0, actions=[player]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestDemo(unittest.TestCase):
    def test_mapping(self):
        if not HAS_BAG:
            if 'BATCH_LIO_BAG' in os.environ:
                self.fail(f'No metadata.yaml in BATCH_LIO_BAG={BAG}')
            self.skipTest('Set BATCH_LIO_BAG to a converted Livox Avia bag directory')
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = Node('smoke_listener')
        self.addCleanup(node.destroy_node)
        poses, clouds, paths = [], [], []
        node.create_subscription(Odometry, '/aft_mapped_to_init', poses.append, 10)
        node.create_subscription(PointCloud2, '/cloud_registered',
                                 lambda m: clouds.append(m.width * m.height), 5)
        node.create_subscription(Path, '/path', lambda m: paths.append(len(m.poses)), 5)
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
            if len(poses) >= NEED_MESSAGES and len(paths) > PATH_LIMIT and any(clouds):
                break
        self.assertGreaterEqual(len(poses), NEED_MESSAGES)
        self.assertTrue(any(clouds), 'No registered points')
        self.assertGreater(len(paths), PATH_LIMIT)
        self.assertTrue(all(0 < count <= PATH_LIMIT for count in paths))
        last_stamp = -1
        for msg in poses:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            self.assertGreater(stamp, last_stamp)
            last_stamp = stamp
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.assertTrue(all(map(math.isfinite, [p.x, p.y, p.z, q.x, q.y, q.z, q.w])))
