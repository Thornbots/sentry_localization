# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software distributed under the License
# is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and limitations under the License.
"""Kill the real AMCL backend after driving on the shipped map and check where it resumes."""

import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from dji_serial_bridge.msg import RefSysStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
from PIL import Image
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

PACKAGE = Path(__file__).parents[1]
START = np.array([-5.25, -3.0])
DOORWAY = np.array([-5.25, -0.55])
RESOLUTION, ORIGIN = 0.02, np.array([-6.230545, -4.249455])
BEAMS = 240


class Robot:
    """Drives on clean_map with a navigation estimate that drifts from the truth."""

    def __init__(self, run_directory):
        self.run_directory = run_directory
        rclpy.init()
        self.node = rclpy.create_node('amcl_resume_test')
        self.occupied = np.array(Image.open(PACKAGE / 'map/clean_map.pgm'))[::-1] == 0
        self.truth = START.copy()
        self.drift = np.zeros(2)
        self.processes = {}
        self.poses = []  # (error, std-dev) of every /amcl_pose
        self.map_poses = []  # error of every usable /localization/map_odom
        self.referee = self.node.create_publisher(
            RefSysStatus, '/dji_serial_bridge/ref_sys', qos_profile_sensor_data)
        self.tf = self.node.create_publisher(TFMessage, '/tf', 100)
        self.navigation = self.node.create_publisher(Odometry, '/localization/odom', 10)
        self.scan = self.node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.receive, 10)
        self.node.create_subscription(
            Odometry, '/localization/map_odom', self.receive_map, 10)

    def error(self, pose):
        return math.hypot(pose.position.x - self.truth[0], pose.position.y - self.truth[1])

    def receive(self, message):
        self.poses.append((self.error(message.pose.pose), message.pose.covariance[0] ** 0.5))

    def receive_map(self, message):
        if math.isfinite(message.pose.pose.position.x):
            self.map_poses.append(self.error(message.pose.pose))

    def start(self, name, *command):
        self.processes[name] = subprocess.Popen([
            f"{get_package_prefix('sentry_localization')}/lib/sentry_localization/{command[0]}",
            *command[1:]])

    def start_amcl(self):
        self.start(
            'amcl', 'seeded_ekf', '--seed-use-sim-time', 'false', '--backend', 'amcl',
            f'--run-directory={self.run_directory}', '--red-start-x', str(START[0]),
            '--red-start-y', str(START[1]), '--blue-start-x', '5.25', '--blue-start-y', '-3.0',
            '--ros-args', '-r', '__node:=localization_container',
            '--params-file', str(PACKAGE / 'config/amcl.yaml'),
            '-p', f"yaml_filename:={PACKAGE / 'map/clean_map.yaml'}", '-p', 'autostart:=true',
            '-p', "node_names:=['map_server', 'amcl']")

    def start_map_pose(self):
        self.start('map_pose', 'map_pose_publisher', '--ros-args',
                   '-p', 'nomotion_update_service:=/request_nomotion_update',
                   '-p', 'correction_topic:=/localization/map_correction')

    def kill(self, name):
        process = self.processes.pop(name)
        process.kill()
        process.wait(timeout=5)

    def ranges(self):
        angles = np.linspace(-math.pi, math.pi, BEAMS, endpoint=False)
        steps = np.arange(0.1, 12.0, 0.01)
        points = self.truth + steps[None, :, None] * np.stack(
            [np.cos(angles), np.sin(angles)], axis=1)[:, None, :]
        cells = ((points - ORIGIN) / RESOLUTION).astype(int)
        inside = ((cells >= 0) & (cells < np.array(self.occupied.shape)[::-1])).all(axis=2)
        cells[~inside] = 0
        hit = inside & self.occupied[cells[..., 1], cells[..., 0]]
        return np.where(hit.any(axis=1), steps[hit.argmax(axis=1)], np.inf)

    def run(self, seconds, goal=None, speed=1.0):
        """Publish TF and navigation at 50 Hz and scans at 10 Hz, driving to the goal."""
        self.poses.clear()
        self.map_poses.clear()
        end = time.monotonic() + seconds
        tick = 0
        while time.monotonic() < end:
            begun = time.monotonic()
            for process in self.processes.values():
                assert process.poll() is None
            if goal is not None:
                step = goal - self.truth
                distance = np.linalg.norm(step)
                if distance > 0.0:
                    step *= min(1.0, 0.02 * speed / distance)
                    self.truth += step
                    self.drift += 0.03 * step
            stamp = self.node.get_clock().now().to_msg()
            x, y = (self.truth + self.drift).tolist()
            root, lidar = TransformStamped(), TransformStamped()
            for message, parent, child in ((root, 'nav_odom', 'root'), (lidar, 'root', 'lidar')):
                message.header.stamp, message.header.frame_id = stamp, parent
                message.child_frame_id, message.transform.rotation.w = child, 1.0
            root.transform.translation.x, root.transform.translation.y = x, y
            self.tf.publish(TFMessage(transforms=[root, lidar]))
            navigation = Odometry()
            navigation.header.stamp, navigation.header.frame_id = stamp, 'nav_odom'
            navigation.child_frame_id = 'root'
            navigation.pose.pose.position.x, navigation.pose.pose.position.y = x, y
            navigation.pose.pose.orientation.w = 1.0
            self.navigation.publish(navigation)
            if tick % 5 == 0:
                self.referee.publish(RefSysStatus(robot_id=7))
                scan = LaserScan()
                scan.header.stamp, scan.header.frame_id = stamp, 'lidar'
                scan.angle_min, scan.angle_increment = -math.pi, 2 * math.pi / BEAMS
                scan.angle_max = scan.angle_min + (BEAMS - 1) * scan.angle_increment
                scan.range_min, scan.range_max = 0.05, 12.0
                scan.ranges = self.ranges().tolist()
                self.scan.publish(scan)
            tick += 1
            rclpy.spin_once(self.node, timeout_sec=0.0)
            while (left := 0.02 - (time.monotonic() - begun)) > 0:
                rclpy.spin_once(self.node, timeout_sec=left)

    def close(self):
        for name in list(self.processes):
            self.kill(name)
        self.node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def robot(tmp_path):
    robot = Robot(tmp_path)
    robot.start_map_pose()
    robot.start_amcl()
    robot.run(8.0)
    assert robot.poses and robot.poses[-1][0] < 0.15
    robot.run(4.0, goal=DOORWAY)
    assert robot.map_poses and robot.map_poses[-1] < 0.15
    yield robot
    robot.close()


def test_amcl_killed_after_moving_resumes_where_the_robot_is(robot):
    robot.kill('amcl')
    robot.run(2.0, goal=DOORWAY + [2.0, 0.0])  # keeps driving; 2 s is launch's delay
    robot.start_amcl()
    robot.run(6.0, goal=DOORWAY + [2.0, 0.0])
    assert robot.poses, 'AMCL never resumed'
    assert max(error for error, _ in robot.poses) < 0.35, robot.poses
    assert max(robot.map_poses) < 0.35
    robot.run(2.0)
    assert robot.map_poses[-1] < 0.15


@pytest.mark.parametrize('lost', ['too old', 'publisher gone'])
def test_amcl_without_a_recent_map_pose_stays_unlocalized(robot, lost):
    robot.kill('amcl')
    if lost == 'too old':
        robot.run(10.5)
    else:
        robot.kill('map_pose')
        robot.run(1.0)
        robot.start_map_pose()
    robot.start_amcl()
    robot.run(8.0)
    assert robot.poses == [] and robot.map_poses == []

    pose = PoseWithCovarianceStamped()  # the operator's way out
    pose.header.frame_id = 'map'
    pose.header.stamp = robot.node.get_clock().now().to_msg()
    pose.pose.pose.position.x, pose.pose.pose.position.y = (robot.truth + [0.1, 0.1]).tolist()
    pose.pose.pose.orientation.w = 1.0
    pose.pose.covariance[0] = pose.pose.covariance[7] = 0.04
    pose.pose.covariance[35] = 0.001
    robot.initial.publish(pose)
    robot.run(4.0)
    assert robot.map_poses and robot.map_poses[-1] < 0.15
