# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Time real rf2o on lidar sweeps of a driven robot with scan_timing_test, live and from its bag."""

import math
import os
from pathlib import Path
import re
import subprocess
import threading

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from tf2_msgs.msg import TFMessage

CONFIG = Path(__file__).parents[1] / 'config'
SWEEP = 0.088  # s
RAYS = 720
SPEED, ACCELERATION, DISTANCE, REST = 2.5, 4.0, 2.8, 1.2
LEG = DISTANCE / SPEED + SPEED / ACCELERATION + REST
WHEEL_SCALE, WHEEL_DRIFT = 1.03, 0.01  # /odom over-reads, and creeps (m/s)
LIDAR = (-0.105, -0.193, 0.59)  # in root: x, y, yaw
# Walls and boxes as (x1, y1, x2, y2); the robot drives along x from the origin.
WALLS = np.array([
    (-2.5, -2.2, 5.5, -2.2), (5.5, -2.2, 5.5, 3.1), (5.5, 3.1, -2.5, 3.1), (-2.5, 3.1, -2.5, -2.2),
    (0.5, 1.6, 1.4, 1.6), (0.5, 1.6, 0.5, 2.3), (1.4, 1.6, 1.4, 2.3),
    (3.2, -1.3, 4.1, -1.7), (3.2, -1.3, 3.0, -2.2), (4.1, -1.7, 4.3, -2.2),
    (-1.6, -1.2, -1.1, -1.6), (-1.6, -1.2, -1.9, -2.2), (-1.1, -1.6, -1.0, -2.2)])


def executable(package, name):
    return str(Path(get_package_prefix(package)) / 'lib' / package / name)


def truth(t):
    """Return the distance along x, t seconds after the first leg starts."""
    if t <= 0:
        return 0.0
    leg, u = int(t // LEG), t % LEG
    ramp = SPEED / ACCELERATION
    cruise = DISTANCE / SPEED - ramp
    if u < ramp:
        s = ACCELERATION * u * u / 2
    elif u < ramp + cruise:
        s = SPEED * (u - ramp / 2)
    elif u < 2 * ramp + cruise:
        s = DISTANCE - ACCELERATION * (2 * ramp + cruise - u) ** 2 / 2
    else:
        s = DISTANCE
    return DISTANCE - s if leg % 2 else s


class Robot:
    """
    A driving robot whose lidar measures each ray at its own time.

    The driver stamps the scan delay seconds before mid-sweep. With sweeping False every ray is
    measured at mid-sweep, so the delay to find is exactly that. In a real sweep rf2o's position
    is true when the rays that see walls across the path were measured, not at mid-sweep.
    """

    def __init__(self, delay, sweeping):
        self.stamp_in_sweep = SWEEP / 2 - delay
        self.sweeping = sweeping
        self.scan_path = []  # rf2o's (stamp, x)
        self.leg_start = math.inf  # ROS seconds
        self.stopping = False
        self.random = np.random.default_rng(1)
        rclpy.init()
        # The lidar's node name and parameter, which the tool reads.
        self.node = rclpy.create_node('sllidar_node')
        self.node.declare_parameter('stamp_from_first_sample', True)
        self.odom = self.node.create_publisher(Odometry, '/odom', 10)
        self.scan = self.node.create_publisher(LaserScan, '/scan', 10)
        self.joints = self.node.create_publisher(JointState, '/joint_states', 10)
        self.tf = self.node.create_publisher(TFMessage, '/tf', 100)
        self.node.create_subscription(Odometry, '/scan_odom', self.record, 50)
        self.begin = self.now()
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def stamp(t):
        return Time(nanoseconds=int(t * 1e9)).to_msg()

    def record(self, odom):
        stamp = odom.header.stamp
        self.scan_path.append((stamp.sec + stamp.nanosec * 1e-9, odom.pose.pose.position.x))

    def rf2o_delay(self):
        """Return how long after its stamp rf2o's position was true, from the known path."""
        stamps, x = np.array(self.scan_path).T
        driving = (stamps > self.leg_start - 0.5) & (stamps < self.leg_start + 6 * LEG)
        stamps, x = stamps[driving], x[driving]

        def misfit(delay):
            path = [truth(t + delay - self.leg_start) for t in stamps]
            terms = np.column_stack([np.ones_like(x), path, stamps - stamps[0]])
            return np.sum((x - terms @ np.linalg.lstsq(terms, x, rcond=None)[0]) ** 2)
        return min(np.arange(-0.1, 0.1, 0.00025), key=misfit)

    def publish_odom(self, t):
        at = t - self.leg_start
        odom = Odometry()
        odom.header.stamp = self.stamp(t)
        odom.header.frame_id, odom.child_frame_id = 'odom', 'root'
        odom.pose.pose.position.x = WHEEL_SCALE * truth(at) + WHEEL_DRIFT * (t - self.begin)
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = (
            WHEEL_SCALE * (truth(at + 0.001) - truth(at - 0.001)) / 0.002 + WHEEL_DRIFT)
        for index in (0, 7, 35):
            odom.pose.covariance[index] = odom.twist.covariance[index] = 0.0001
        self.odom.publish(odom)
        joints = JointState(name=['headlink'], position=[0.0])
        joints.header.stamp = odom.header.stamp
        self.joints.publish(joints)
        mount = TransformStamped()
        mount.header.stamp = odom.header.stamp
        mount.header.frame_id, mount.child_frame_id = 'root', 'lidar'
        mount.transform.translation.x, mount.transform.translation.y = LIDAR[:2]
        mount.transform.rotation.z = math.sin(LIDAR[2] / 2)
        mount.transform.rotation.w = math.cos(LIDAR[2] / 2)
        self.tf.publish(TFMessage(transforms=[mount]))

    def publish_scan(self, start):
        """Publish the sweep that began at start; rays are in reverse of measurement order."""
        fraction = np.arange(RAYS)[::-1] / RAYS if self.sweeping else np.full(RAYS, 0.5)
        x = np.array([truth(start + f * SWEEP - self.leg_start) for f in fraction]) + LIDAR[0]
        y = LIDAR[1]
        bearing = -math.pi + 2 * math.pi / RAYS * np.arange(RAYS) + LIDAR[2]
        dx, dy = np.cos(bearing)[:, None], np.sin(bearing)[:, None]
        x1, y1, x2, y2 = WALLS.T
        ex, ey = x2 - x1, y2 - y1
        across = dx * ey - dy * ex
        with np.errstate(divide='ignore', invalid='ignore'):
            distance = ((x1 - x[:, None]) * ey - (y1 - y) * ex) / across
            place = ((x1 - x[:, None]) * dy - (y1 - y) * dx) / across
        distance[(distance <= 0) | (place < 0) | (place > 1) | ~np.isfinite(distance)] = np.inf
        ranges = distance.min(axis=1) + self.random.normal(0, 0.01, RAYS)
        scan = LaserScan(angle_min=-math.pi, angle_max=math.pi - 2 * math.pi / RAYS,
                         angle_increment=2 * math.pi / RAYS, time_increment=SWEEP / RAYS,
                         scan_time=SWEEP, range_min=0.15, range_max=12.0,
                         ranges=ranges.astype(np.float32).tolist())
        scan.header.frame_id = 'lidar'
        scan.header.stamp = self.stamp(start + self.stamp_in_sweep)
        self.scan.publish(scan)

    def run(self):
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        odom_due, sweep = self.begin, self.begin
        while not self.stopping:
            now = self.now()
            if now >= odom_due:
                self.publish_odom(odom_due)
                odom_due += 1 / 90
            elif now >= sweep + SWEEP + 0.001:
                self.publish_scan(sweep)
                sweep += SWEEP
            else:
                executor.spin_once(timeout_sec=0.001)

    def close(self):
        self.stopping = True
        self.thread.join()
        self.node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def stack(request, monkeypatch, tmp_path):
    """Run the robot with real rf2o and the default (fix off) EKF, as the launch does."""
    monkeypatch.setenv('ROS_DOMAIN_ID', str(100 + os.getpid() % 97))
    robot = Robot(*request.param)
    starts = [item for name in ('red_start_x', 'red_start_y', 'blue_start_x', 'blue_start_y')
              for item in ('-p', f'{name}:=0.0')]
    commands = [
        [executable('rf2o_laser_odometry', 'rf2o_laser_odometry_node'), '--ros-args',
         '-r', '__node:=rf2o_laser_odometry', '--params-file', str(CONFIG / 'rf2o.yaml'),
         '-p', 'laser_scan_topic:=/scan', '-p', 'odom_topic:=/scan_odom',
         '-p', 'publish_tf:=false', '-p', 'base_frame_id:=root', '-p', 'odom_frame_id:=nav_odom',
         '-p', 'init_pose_from_topic:=/odom', '-p', 'fixed_heading:=true',
         '-p', 'odom_prior_topic:=/odom'],
        [executable('sentry_localization', 'passthrough_odom_publisher'), '--ros-args', *starts,
         '-p', 'continue_navigation:=true', '-r', '/odom:=/scan_odom',
         '-r', '/localization/odom:=/localization/scan_odom',
         '-r', '/localization/anchor_odom:=/localization/odom'],
        [executable('sentry_localization', 'ekf_input_publisher')],
        [executable('robot_localization', 'ekf_node'), '--ros-args',
         '-r', '__node:=ekf_filter_node', '--params-file', str(CONFIG / 'ekf.yaml'),
         '-r', 'odometry/filtered:=/localization/odom']]
    processes = [subprocess.Popen(command) for command in commands]
    yield robot
    for process in processes:
        process.terminate()
    for process in processes:
        process.wait(timeout=10)
    robot.close()


def tool(*arguments):
    return [executable('sentry_localization', 'scan_timing_test'), *map(str, arguments)]


def offset(output):
    return float(re.search(r'scan_pose_time_offset_s:=(-?[0-9.]+)', output).group(1))


@pytest.mark.parametrize('stack', [
    (0.0, False), (0.022, False), (0.044, False), (0.022, True), (0.044, True)],
    indirect=True, ids=['0ms', '22ms', '44ms', '22ms-swept', '44ms-swept'])
def test_known_delay_is_measured_live_and_again_from_the_bag(stack, tmp_path):
    process = subprocess.Popen(tool('--out', tmp_path / 'run', '--timeout', 90),
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines = []
    for line in process.stdout:
        lines.append(line)
        print(line, end='')
        if line.startswith('All topics arriving'):
            stack.leg_start = stack.now() + 1.0
            published = stack.node.get_publisher_names_and_types_by_node('scan_timing_test', '/')
            assert {name for name, _ in published} <= {'/rosout', '/parameter_events'}
    assert process.wait(timeout=10) == 0, ''.join(lines)
    output = ''.join(lines)
    assert 'stamp_from_first_sample true' in output
    assert 'CHECK FIRST: wheels that slip' in output
    assert 'ONE HEADING: DO NOT USE this number alone.' in output
    assert 'Still needed: 3 forward, 3 back' in output
    delay = middle = SWEEP / 2 - stack.stamp_in_sweep
    if stack.sweeping:
        delay = stack.rf2o_delay()
        print(f'rf2o against the known path: {delay * 1000:.2f} ms')
        assert abs(delay - middle) < SWEEP / 2
    assert offset(output) == pytest.approx(delay, abs=0.005)
    assert set((tmp_path / 'run/result.txt').read_text().splitlines()) <= set(output.splitlines())

    if not stack.sweeping:
        return  # Replaying takes 45 s and does not depend on the delay; the swept cases do it.
    again = subprocess.run(tool('--bag', tmp_path / 'run/bag', '--out', tmp_path / 'again'),
                           capture_output=True, text=True, timeout=120)
    assert again.returncode == 0, again.stdout + again.stderr
    assert offset(again.stdout) == offset(output)

    wrong = subprocess.run(
        tool('--bag', tmp_path / 'run/bag', '--out', tmp_path / 'wrong', '--stamp-mode', 'now'),
        capture_output=True, text=True, timeout=60)
    assert wrong.returncode == 1 and 'FAIL: --stamp-mode now' in wrong.stdout


def rejected(arguments, environment, reason):
    done = subprocess.run(tool(*arguments), capture_output=True, text=True, timeout=60,
                          env={**os.environ, **environment})
    assert done.returncode == 1, done.stdout + done.stderr
    assert re.search('FAIL: .*' + reason, done.stdout), done.stdout
    assert 'scan_pose_time_offset_s:=' not in done.stdout


def test_no_lidar_node_or_bag_or_topics_gives_no_number(tmp_path):
    empty = {'ROS_DOMAIN_ID': str(100 + os.getpid() % 97)}
    rejected(['--out', tmp_path / 'a'], empty, 'cannot read stamp_from_first_sample')
    rejected(['--bag', tmp_path / 'none', '--out', tmp_path / 'b'], empty, 'cannot read')
    # Recorded, but nothing was published.
    rejected(['--out', tmp_path / 'c', '--stamp-mode', 'now', '--timeout', 4], empty,
             'none of the topics|cannot read')


def test_usage_error():
    done = subprocess.run(tool('--legs', 'x'), capture_output=True, text=True, timeout=30)
    assert done.returncode == 2 and 'usage' in done.stderr
