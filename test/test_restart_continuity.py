# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software distributed under the License
# is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and limitations under the License.
"""Kill real odometry nodes after the robot has moved and check the navigation position."""

from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from dji_serial_bridge.msg import RefSysStatus
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

CONFIG = Path(__file__).parents[1] / 'config'
START = (-5.25, -3.0)
ARGUMENTS = [item for name, value in (
    ('red_start_x', START[0]), ('red_start_y', START[1]),
    ('blue_start_x', 5.25), ('blue_start_y', -3.0)) for item in ('-p', f'{name}:={value}')]
SCAN_NAVIGATION = [
    'passthrough_odom_publisher', '--ros-args', *ARGUMENTS, '-p', 'continue_navigation:=true',
    '-r', '__node:=scan_navigation_publisher', '-r', '/odom:=/scan_odom',
    '-r', '/localization/odom:=/localization/scan_odom',
    '-r', '/localization/anchor_odom:=/localization/odom']


class Robot:
    """Truth, slipping wheels and an rf2o whose origin is raw odometry when it started."""

    SLIP = 1.15  # raw /odom over-reads this much

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('restart_continuity_test')
        self.processes = {}
        self.received = {}
        self.truth = 0.0
        self.history = []  # (ROS seconds, truth)
        self.scan_publisher = None
        self.scan_offset = 0.0
        self.raw_offset = 0.0
        for topic in ('/localization/scan_odom', '/localization/odom'):
            self.node.create_subscription(
                Odometry, topic, lambda m, t=topic: self.received.setdefault(t, []).append(m), 50)
        self.raw = self.node.create_publisher(Odometry, '/odom', 10)
        self.navigation = None
        self.referee = self.node.create_publisher(
            RefSysStatus, '/dji_serial_bridge/ref_sys', qos_profile_sensor_data)

    def start(self, name, command):
        executable = f"{get_package_prefix('sentry_localization')}/lib/sentry_localization/"
        self.processes[name] = subprocess.Popen([executable + command[0], *command[1:]])

    def kill(self, name):
        process = self.processes.pop(name)
        process.kill()
        process.wait(timeout=5)

    def restart_rf2o(self):
        if self.scan_publisher is not None:
            self.node.destroy_publisher(self.scan_publisher)
        self.scan_publisher = self.node.create_publisher(Odometry, '/scan_odom', 5)
        self.scan_offset = self.truth * (self.SLIP - 1.0)

    def message(self, x, y, frame, age=0.0, speed=0.0):
        out = Odometry()
        out.header.stamp = (self.node.get_clock().now() - Duration(seconds=age)).to_msg()
        out.header.frame_id, out.child_frame_id = frame, 'root'
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.w = 1.0
        out.twist.twist.linear.x = speed
        for index in (0, 7, 35):
            out.pose.covariance[index] = out.twist.covariance[index] = 0.0004
        return out

    def run(self, seconds, speed=0.0, until=None, keep=False):
        """Drive along x, publishing at 50 Hz (scans at 12.5 Hz, 90 ms late)."""
        if not keep:
            self.received.clear()
        period = 0.02
        last = time.monotonic() - period
        end = time.monotonic() + seconds
        tick = 0
        while time.monotonic() < end:
            begun = time.monotonic()
            for process in self.processes.values():
                assert process.poll() is None
            self.truth += speed * (begun - last)  # as the EKF integrates it, late ticks too
            last = begun
            self.history.append((self.node.get_clock().now().nanoseconds * 1e-9, self.truth))
            self.referee.publish(RefSysStatus(robot_id=7))
            self.raw.publish(self.message(
                self.truth * self.SLIP + self.raw_offset, 0.0, 'odom', speed=speed * self.SLIP))
            if self.navigation is not None:
                self.navigation.publish(self.message(
                    START[0] + self.truth, START[1], 'nav_odom', speed=speed))
            if self.scan_publisher is not None and tick % 4 == 0:
                self.scan_publisher.publish(self.message(
                    self.truth - 0.09 * speed + self.scan_offset, 0.0, 'nav_odom', age=0.09))
            tick += 1
            while (left := period - (time.monotonic() - begun)) > 0:
                rclpy.spin_once(self.node, timeout_sec=left)
            if until and self.received.get(until):
                return

    def drive(self, distance, speed=2.0):
        """Drive a distance, however slowly a loaded host ticks."""
        goal = self.truth + distance
        while self.truth < goal:
            self.run(0.1, speed=speed)

    def error_at_stamp(self, message):
        """Return a pose's distance from the truth when it was true, so host load is no error."""
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        truth = min(self.history, key=lambda sample: abs(sample[0] - stamp))[1]
        return abs(message.pose.pose.position.x - START[0] - truth)

    def errors(self, topic):
        """Return each received position's distance from the truth, for a parked robot."""
        return [((m.pose.pose.position.x - START[0] - self.truth) ** 2 +
                 (m.pose.pose.position.y - START[1]) ** 2) ** 0.5
                for m in self.received.get(topic, [])]

    def close(self):
        for name in list(self.processes):
            self.kill(name)
        self.node.destroy_node()
        rclpy.shutdown()


@pytest.fixture(params=[[], ['--params-file', str(CONFIG / 'ekf_late_scan.yaml')]],
                ids=['default', 'late_scan'])
def robot(request):
    robot = Robot()
    robot.ekf_arguments = request.param
    yield robot
    robot.close()


def test_scan_position_survives_an_rf2o_and_an_adapter_restart(robot):
    scan = '/localization/scan_odom'
    robot.navigation = robot.node.create_publisher(Odometry, '/localization/odom', 10)
    robot.restart_rf2o()
    robot.start('adapter', SCAN_NAVIGATION)
    robot.run(10.0, until=scan)
    robot.drive(3.5)
    robot.run(1.0)
    assert robot.errors(scan) and robot.errors(scan)[-1] < 0.05

    robot.restart_rf2o()  # about 0.5 m of slip is now in its origin
    assert robot.scan_offset > 0.4
    robot.run(2.0)
    assert robot.errors(scan) and max(robot.errors(scan)) < 0.05

    robot.kill('adapter')
    robot.run(0.5, speed=2.0)
    robot.start('adapter', SCAN_NAVIGATION)
    robot.run(10.0, until=scan)
    robot.run(1.0)
    assert robot.errors(scan) and max(robot.errors(scan)) < 0.05


def start_ekf(robot, run_directory, *extra):
    """Start the real gate and ekf_node with the robot's configuration."""
    robot.start('ekf', [
        'seeded_ekf', '--seed-use-sim-time', 'false', '--require-team',
        '--run-directory', str(run_directory), '--red-start-x', str(START[0]),
        '--red-start-y', str(START[1]), '--blue-start-x', '5.25', '--blue-start-y', '-3.0',
        '--ros-args', '-r', '__node:=ekf_filter_node', '--params-file', str(CONFIG / 'ekf.yaml'),
        *robot.ekf_arguments, '-r', 'odometry/filtered:=/localization/odom', *extra])


def start_localization(robot, run_directory):
    robot.restart_rf2o()
    robot.start('adapter', SCAN_NAVIGATION)
    robot.start('ekf_input', ['ekf_input_publisher'])
    start_ekf(robot, run_directory)
    robot.run(15.0, until='/localization/scan_odom')


def usable(robot):
    """Return the error of every published navigation pose."""
    return robot.errors('/localization/odom')


@pytest.mark.parametrize('back_to_raw_zero', [False, True])
def test_ekf_killed_after_moving_continues_at_the_true_position(robot, tmp_path, back_to_raw_zero):
    start_localization(robot, tmp_path)
    robot.drive(3.5)
    if back_to_raw_zero:
        # Raw /odom reads zero 0.5 m from the start, so it would pass the seed gate.
        raw = robot.truth * robot.SLIP
        robot.raw_offset, robot.SLIP = raw - robot.truth, 1.0  # the way back does not slip
        while robot.truth + robot.raw_offset > 0.1:
            robot.run(0.1, speed=-2.0)
        assert abs(robot.truth + robot.raw_offset) < 0.3 < abs(robot.truth)
    robot.run(1.0)
    assert usable(robot) and usable(robot)[-1] < 0.05

    robot.kill('ekf')
    robot.run(1.0)
    start_ekf(robot, tmp_path)
    robot.run(15.0, until='/localization/odom')
    robot.run(1.0, keep=True)  # the first output counts too
    assert usable(robot) and max(usable(robot)) < 0.05


@pytest.mark.parametrize('inputs_late', [0.0, 3.0])
def test_ekf_restarted_while_driving_publishes_no_stale_position(robot, tmp_path, inputs_late):
    start_localization(robot, tmp_path)
    robot.run(1.0, speed=2.0)
    robot.kill('ekf')
    robot.run(1.0, speed=2.0)
    if inputs_late:
        # On a loaded host the EKF's subscriptions connect seconds after its services do.
        start_ekf(robot, tmp_path, '-r', '/localization/ekf_input:=/late/ekf_input',
                  '-r', '/localization/scan_odom:=/late/scan_odom')
        for topic in ('ekf_input', 'scan_odom'):
            late = robot.node.create_publisher(Odometry, f'/late/{topic}', 10)
            begin = time.monotonic() + inputs_late
            robot.node.create_subscription(
                Odometry, f'/localization/{topic}', lambda m, p=late, begin=begin:
                p.publish(m) if time.monotonic() > begin else None, 10)
    else:
        start_ekf(robot, tmp_path)
    outputs = []
    robot.node.create_subscription(Odometry, '/localization/odom', lambda m: outputs.append(
        (robot.error_at_stamp(m), m.pose.covariance[0] ** 0.5)), 50)
    robot.run(6.0, speed=2.0)
    assert outputs and max(error for error, _ in outputs) < 0.6
    # Normal lag here is about 0.1 m. Until scan position removes the rest, the pose says it
    # is worse than mcb_relay accepts (0.35 m).
    assert all(error < 0.25 or deviation > 0.35 for error, deviation in outputs), outputs[:20]


def test_ekf_and_scan_adapter_both_lost_leaves_navigation_unavailable(robot, tmp_path):
    start_localization(robot, tmp_path)
    robot.run(1.0, speed=2.0)
    robot.kill('ekf')
    robot.kill('adapter')
    robot.run(1.0)
    robot.start('adapter', SCAN_NAVIGATION)
    start_ekf(robot, tmp_path)
    robot.run(6.0)
    assert robot.received.get('/localization/scan_odom') is None
    assert robot.received.get('/localization/odom') is None


def test_restarted_rf2o_backlog_does_not_pull_a_moving_robot_back(robot, tmp_path):
    start_localization(robot, tmp_path)
    robot.drive(1.0)
    robot.node.destroy_publisher(robot.scan_publisher)
    robot.scan_publisher = None
    robot.raw_offset, robot.SLIP = robot.truth * (robot.SLIP - 1.0), 1.0  # no slip from here
    robot.run(2.0, speed=2.0)
    robot.restart_rf2o()
    deadline = time.monotonic() + 10.0
    while not robot.scan_publisher.get_subscription_count():
        assert time.monotonic() < deadline
        robot.run(0.05, speed=2.0)
    outputs = []
    robot.node.create_subscription(Odometry, '/localization/odom', lambda m: outputs.append(
        robot.error_at_stamp(m)), 50)
    for age in (0.6, 0.5, 0.4, 0.3):  # what rf2o queued while it waited for TF
        robot.scan_publisher.publish(robot.message(
            robot.truth - 2.0 * age + robot.scan_offset, 0.0, 'nav_odom', age=age))
    robot.run(2.0, speed=2.0)
    assert outputs and max(outputs) < 0.3  # one scan 0.6 s old is worth 1.2 m
