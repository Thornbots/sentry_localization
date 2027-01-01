# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.time import Time

PACKAGE = Path(__file__).parents[1]
SPEED = 3.0  # m/s
SWEEP = 0.088  # s
DELIVERY = 0.09  # s after the scan stamp
REST = 1.5  # s
RUN = 6.5  # s


@pytest.fixture
def graph(continue_navigation):
    previous = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    rclpy.init()
    adapter = Path(get_package_prefix('sentry_localization')) / (
        'lib/sentry_localization/passthrough_odom_publisher')
    ekf = Path(get_package_prefix('robot_localization')) / 'lib/robot_localization/ekf_node'
    starts = [arg for name in ('red_start_x', 'red_start_y', 'blue_start_x', 'blue_start_y')
              for arg in ('-p', f'{name}:=0.0')]
    processes = [
        subprocess.Popen([
            str(adapter), '--ros-args', *starts, '-p', 'require_team:=false',
            '-p', f'stamp_offset_s:={SWEEP / 2}',
            '-p', f'continue_navigation:={str(continue_navigation).lower()}',
            '-r', '/localization/anchor_odom:=/localization/odom',
            '-r', '/odom:=/scan_odom', '-r', '/localization/odom:=/localization/scan_odom']),
        subprocess.Popen([
            str(ekf), '--ros-args', '-r', '__node:=ekf_filter_node',
            '--params-file', str(PACKAGE / 'config/ekf.yaml'),
            '--params-file', str(PACKAGE / 'config/ekf_late_scan.yaml'),
            '-r', 'odometry/filtered:=/localization/odom',
            '-p', 'initial_state:=[' + ', '.join(['0.0'] * 15) + ']'])]
    node = rclpy.create_node('late_scan_position_test')
    try:
        yield node
    finally:
        for process in processes:
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        if previous is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = previous


@pytest.mark.parametrize('continue_navigation', [False, True])
def test_late_mid_sweep_positions_neither_drag_nor_lead_the_robot(graph):
    node = graph
    outputs = []
    node.create_subscription(Odometry, '/localization/odom', outputs.append, 50)
    wheels = node.create_publisher(Odometry, '/localization/ekf_input', 10)
    scans = node.create_publisher(Odometry, '/scan_odom', 10)
    deadline = time.monotonic() + 15
    while not (wheels.get_subscription_count() and scans.get_subscription_count()
               and node.count_subscribers('/localization/scan_odom')):
        assert time.monotonic() < deadline, 'nodes did not start'
        rclpy.spin_once(node, timeout_sec=0.05)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    start = now() + 0.2

    def truth(at):
        return SPEED * max(0.0, at - REST)

    def message(at, x):
        out = Odometry()
        out.header.stamp = Time(nanoseconds=int((start + at) * 1e9)).to_msg()
        out.header.frame_id, out.child_frame_id = 'nav_odom', 'root'
        out.pose.pose.position.x = x
        out.pose.pose.orientation.w = 1.0
        out.pose.covariance[0] = out.pose.covariance[7] = 0.0004
        out.twist.twist.linear.x = SPEED if at >= REST else 0.0
        out.twist.covariance[0] = out.twist.covariance[7] = 0.0001
        return out

    events = [(i / 90, wheels, message(i / 90, 0.0)) for i in range(int(RUN * 90))]
    events += [(i * SWEEP + DELIVERY, scans, message(i * SWEEP, truth((i + 0.5) * SWEEP)))
               for i in range(int(RUN / SWEEP))]
    for due, publisher, msg in sorted(events, key=lambda event: event[0]):
        while now() < start + due:
            rclpy.spin_once(node, timeout_sec=max(0.0, start + due - now()))
        publisher.publish(msg)

    errors = []
    for msg in outputs:
        at = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 - start
        if at > REST + 2.0:
            errors.append(msg.pose.pose.position.x - truth(at))
    assert len(errors) > 30
    assert abs(sum(errors) / len(errors)) < 0.02
    assert max(abs(error) for error in errors) < 0.04
