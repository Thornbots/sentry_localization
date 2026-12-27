# Copyright 2026 Thornbots
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Verify stamped composition, one result per odometry input and the lockstep backend wait."""
from contextlib import contextmanager
import math
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace
import uuid

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

# Lockstep mode latches scans and answers: either may precede discovery.
LATCHED = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def private_names():
    """Return a namespace no other test uses, and node arguments that keep the node in it."""
    base = f'/map_pose_test_{uuid.uuid4().hex}'
    return base, ['--ros-args', '-r', f'__ns:={base}', '-r', f'/tf:={base}/tf',
                  '-r', f'/tf_static:={base}/tf_static']


class Handshake:
    """
    Round trips through the node, in place of guesses about discovery and load.

    Create it after the test's subscriptions and call it once: our own matched counts show
    only our side, and a volatile message the node publishes before it has found us is lost.
    Discovery announces one participant's subscriptions in order, so once the client created
    last gets its reply, the node knows the earlier ones.
    """

    def __init__(self, node, base, wait):
        self.wait = wait
        self.client = node.create_client(
            GetParameters, f'{base}/map_pose_publisher/get_parameters')

    def __call__(self):
        self.wait(self.client.service_is_ready)
        futures = []

        def replied():
            if not futures or time.monotonic() - futures[-1][0] > .5:
                futures.append(
                    (time.monotonic(), self.client.call_async(GetParameters.Request())))
            return any(future.done() for _, future in futures)

        self.wait(replied)

    def after(self, publisher):
        """
        Wait until the node has handled everything published.

        It has the messages once they are acknowledged, and its executor runs waiting
        subscriptions before services.
        """
        assert publisher.wait_for_all_acked(Duration(seconds=10))
        self()


def test_stamps_freshness_and_missing_transform():
    rclpy.init()
    base, arguments = private_names()
    node = rclpy.create_node('map_pose_contract_test')
    outputs = []
    refreshes = []

    def refresh(request, response):
        refreshes.append(request)
        return response

    node.create_service(Empty, f'{base}/nomotion_update', refresh)
    subscription = node.create_subscription(Odometry, f'{base}/map_result', outputs.append, 100)
    odom = node.create_publisher(Odometry, f'{base}/local_pose', 10)
    backend = node.create_publisher(PoseWithCovarianceStamped, f'{base}/backend_pose', 10)
    executable = Path(get_package_prefix('sentry_localization')) / (
        'lib/sentry_localization/map_pose_publisher')
    process = subprocess.Popen([str(executable), *arguments,
                                '-p', f'input_topic:={base}/local_pose',
                                '-p', f'output_topic:={base}/map_result',
                                '-p', f'backend_pose_topic:={base}/backend_pose',
                                '-p', 'map_frame:=test_map',
                                '-p', f'nomotion_update_service:={base}/nomotion_update'])

    def wait(predicate):
        end = time.monotonic() + 10
        while not predicate():
            assert process.poll() is None
            assert time.monotonic() < end
            rclpy.spin_once(node, timeout_sec=.01)

    handshake = Handshake(node, base, wait)

    def flush(publisher):
        handshake.after(publisher)
        end = time.monotonic() + .15  # and time for an output that should not come
        wait(lambda: time.monotonic() >= end)

    def sample(seconds, frame='test_nav'):
        message = Odometry()
        message.header.stamp = Time(sec=int(seconds), nanosec=int((seconds % 1)*1e9))
        message.header.frame_id, message.child_frame_id = frame, 'root'
        message.pose.pose.position.x = 2.
        message.pose.pose.orientation.w = 1.
        count = len(outputs)
        odom.publish(message)
        wait(lambda: len(outputs) > count)
        flush(odom)
        assert len(outputs) == count + 1
        result = outputs[-1]
        assert result.header.stamp == message.header.stamp
        assert result.header.frame_id == 'test_map'
        return result

    try:
        wait(lambda: odom.get_subscription_count() and backend.get_subscription_count()
             and subscription.get_publisher_count())
        handshake()
        # Missing backend still produces an invalid result for the relay handshake.
        assert math.isnan(sample(1.).pose.pose.position.x)
        assert math.isnan(sample(2.).pose.pose.position.x)
        # Continue ticks while service discovery completes, as a parked EKF does.
        for _ in range(20):
            if refreshes:
                break
            sample(2.)
        assert refreshes  # recover a missed initial backend publication
        pose = PoseWithCovarianceStamped()
        pose.header.stamp, pose.header.frame_id = Time(sec=1, nanosec=500000000), 'test_map'
        pose.pose.pose.position.x, pose.pose.pose.position.y = 1., 2.
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sqrt(.5), math.sqrt(.5)
        pose.pose.covariance[0], pose.pose.covariance[7], pose.pose.covariance[35] = .04, .09, .01
        backend.publish(pose)
        flush(backend)
        # No global TF has been published: derive correction at backend capture time.
        result = sample(2.1)
        assert abs(result.pose.pose.position.x - 1.) < 1e-9
        assert abs(result.pose.pose.position.y - 2.) < 1e-9
        assert abs(result.pose.covariance[0] - .04) < 1e-9
        assert math.isnan(sample(3.).pose.pose.position.x)  # stale backend covariance
        pose.header.stamp = Time(sec=5)
        backend.publish(pose)
        flush(backend)
        assert math.isnan(sample(4.5).pose.pose.position.x)  # future covariance
        assert math.isnan(sample(.5).pose.pose.position.x)  # clock reset
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


def test_lockstep_backend_results_wait_for_answered_scans():
    rclpy.init()
    base, arguments = private_names()
    node = rclpy.create_node('map_pose_lockstep_test')
    outputs, seen, refreshes = [], [], []
    node.create_service(
        Empty, f'{base}/nomotion_update', lambda req, resp: refreshes.append(req) or resp)
    subscription = node.create_subscription(Odometry, f'{base}/map_result', outputs.append, 100)
    node.create_subscription(Header, f'{base}/scan_seen', seen.append, 100)
    odom = node.create_publisher(Odometry, f'{base}/local_pose', 10)
    results = node.create_publisher(PoseWithCovarianceStamped, f'{base}/scan_result', LATCHED)
    # Lockstep mode reads the scan reliable and transient-local, as the sim latches /scan.
    scans = node.create_publisher(LaserScan, f'{base}/scan', QoSProfile(
        depth=10, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    executable = Path(get_package_prefix('sentry_localization')) / (
        'lib/sentry_localization/map_pose_publisher')
    process = subprocess.Popen([str(executable), *arguments,
                                '-p', f'input_topic:={base}/local_pose',
                                '-p', f'output_topic:={base}/map_result',
                                '-p', 'map_frame:=test_map',
                                '-p', f'nomotion_update_service:={base}/nomotion_update',
                                '-p', f'backend_result_topic:={base}/scan_result',
                                '-p', 'backend_delay_s:=0.05',
                                '-p', f'scan_topic:={base}/scan',
                                '-p', f'scan_seen_topic:={base}/scan_seen'])

    def wait(predicate):
        end = time.monotonic() + 10
        while not predicate():
            assert process.poll() is None
            assert time.monotonic() < end
            rclpy.spin_once(node, timeout_sec=.01)

    handshake = Handshake(node, base, wait)

    def flush(publisher):
        handshake.after(publisher)
        end = time.monotonic() + .15  # and time for an output that should not come
        wait(lambda: time.monotonic() >= end)

    def stamp(seconds):
        return Time(sec=int(seconds), nanosec=int(round((seconds % 1)*1e9)))

    def tick(seconds):
        message = Odometry()
        message.header.stamp = stamp(seconds)
        message.header.frame_id, message.child_frame_id = 'test_nav', 'root'
        message.pose.pose.orientation.w = 1.
        odom.publish(message)

    def result(seconds, x=None):
        message = PoseWithCovarianceStamped()
        message.header.stamp = stamp(seconds)
        if x is not None:
            message.header.frame_id = 'test_map'
            message.pose.pose.position.x = x
            message.pose.pose.orientation.w = 1.
            message.pose.covariance[0] = message.pose.covariance[7] = .01
            message.pose.covariance[35] = .01
        results.publish(message)
        flush(results)

    def scan(seconds):
        message = LaserScan()
        message.header.stamp, message.header.frame_id = stamp(seconds), 'lidar'
        count = len(seen)
        scans.publish(message)
        wait(lambda: len(seen) > count)
        assert seen[-1].stamp == message.header.stamp

    try:
        wait(lambda: odom.get_subscription_count() and results.get_subscription_count()
             and scans.get_subscription_count() and subscription.get_publisher_count())
        handshake()
        result(.9)  # the backend is live: an answer with no pose
        scan(1.)
        tick(1.)
        tick(1.04)  # scan 1.0 is not due until 1.05
        wait(lambda: len(outputs) == 2)
        assert all(math.isnan(o.pose.pose.position.x) for o in outputs)
        tick(1.06)
        flush(odom)
        assert len(outputs) == 2  # waits for the backend's answer to scan 1.0
        result(1., x=3.)
        wait(lambda: len(outputs) == 3)
        assert outputs[2].header.stamp == stamp(1.06)
        assert abs(outputs[2].pose.pose.position.x - 3.) < 1e-9
        scan(1.03)
        result(1.03, x=7.)  # answered early, but not due until 1.08
        tick(1.07)
        wait(lambda: len(outputs) == 4)
        assert abs(outputs[3].pose.pose.position.x - 3.) < 1e-9
        tick(1.08)
        wait(lambda: len(outputs) == 5)
        assert abs(outputs[4].pose.pose.position.x - 7.) < 1e-9
        assert not refreshes  # the backend refreshes itself in this mode
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


def stamp(seconds):
    return Time(sec=int(seconds), nanosec=int(round((seconds % 1)*1e9)))


@contextmanager
def adapter(lockstep=False, **extra):
    """Run map_pose_publisher against this process's publishers."""
    rclpy.init()
    base, arguments = private_names()
    node = rclpy.create_node('map_pose_regression_test')
    outputs, seen = [], []
    subscription = node.create_subscription(Odometry, f'{base}/map_result', outputs.append, 100)
    node.create_subscription(Header, f'{base}/scan_seen', seen.append, 100)
    odom = node.create_publisher(Odometry, f'{base}/local_pose', 10)
    backend_topic = f'{base}/scan_result' if lockstep else f'{base}/backend_pose'
    backend = node.create_publisher(
        PoseWithCovarianceStamped, backend_topic, LATCHED if lockstep else 100)
    scans = node.create_publisher(LaserScan, f'{base}/scan', QoSProfile(
        depth=10, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    executable = Path(get_package_prefix('sentry_localization')) / (
        'lib/sentry_localization/map_pose_publisher')
    params = {'input_topic': f'{base}/local_pose', 'output_topic': f'{base}/map_result',
              'map_frame': 'test_map'}
    if lockstep:
        params.update(backend_result_topic=backend_topic, scan_topic=f'{base}/scan',
                      scan_seen_topic=f'{base}/scan_seen')
    else:
        params.update(backend_pose_topic=backend_topic)
    params.update(extra)
    command = [str(executable), *arguments]
    for name, value in params.items():
        command += ['-p', f'{name}:={value}']
    process = subprocess.Popen(command)

    def wait(predicate):
        end = time.monotonic() + 10
        while not predicate():
            assert process.poll() is None
            assert time.monotonic() < end
            rclpy.spin_once(node, timeout_sec=.01)

    handshake = Handshake(node, base, wait)

    def flush(publisher):
        handshake.after(publisher)
        end = time.monotonic() + .15  # and time for an output that should not come
        wait(lambda: time.monotonic() >= end)

    def tick(seconds, frame='test_nav', x=0., cov=None):
        message = Odometry()
        message.header.stamp = stamp(seconds)
        message.header.frame_id, message.child_frame_id = frame, 'root'
        message.pose.pose.position.x = x
        message.pose.pose.orientation.w = 1.
        for index, value in (cov or {}).items():
            message.pose.covariance[index] = value
        odom.publish(message)
        flush(odom)

    def sample(seconds, **kwargs):
        count = len(outputs)
        tick(seconds, **kwargs)
        wait(lambda: len(outputs) == count + 1)
        result = outputs[-1]
        assert result.header.stamp == stamp(seconds)
        assert result.header.frame_id == 'test_map'
        return result

    def answer(seconds, x=None, y=0., yaw=0., var=.01, orientation=None):
        message = PoseWithCovarianceStamped()
        message.header.stamp = stamp(seconds)
        if x is not None:
            message.header.frame_id = 'test_map'
            message.pose.pose.position.x, message.pose.pose.position.y = x, y
            q = message.pose.pose.orientation
            q.z, q.w = orientation or (math.sin(yaw/2), math.cos(yaw/2))
            message.pose.covariance[0] = message.pose.covariance[7] = var
            message.pose.covariance[35] = var
        backend.publish(message)
        flush(backend)

    def scan(seconds):
        message = LaserScan()
        message.header.stamp, message.header.frame_id = stamp(seconds), 'lidar'
        count = len(seen)
        scans.publish(message)
        wait(lambda: len(seen) > count)

    tf = node.create_publisher(TFMessage, f'{base}/tf', 100)

    def mount(seconds, x, y, yaw):
        message = TransformStamped()
        message.header.stamp, message.header.frame_id = stamp(seconds), 'root'
        message.child_frame_id = 'lidar'
        message.transform.translation.x, message.transform.translation.y = x, y
        message.transform.rotation.z = math.sin(yaw/2)
        message.transform.rotation.w = math.cos(yaw/2)
        tf.publish(TFMessage(transforms=[message]))
        flush(tf)

    try:
        wait(lambda: odom.get_subscription_count() and backend.get_subscription_count()
             and subscription.get_publisher_count()
             and (not extra or tf.get_subscription_count())
             and (not lockstep or scans.get_subscription_count()))
        handshake()
        yield SimpleNamespace(
            outputs=outputs, tick=tick, sample=sample, answer=answer, scan=scan, wait=wait, mount=mount,
            disconnect=lambda: node.destroy_publisher(backend))
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


def assert_unavailable(result):
    assert math.isnan(result.pose.pose.position.x)
    assert math.isnan(result.pose.pose.position.y)
    assert all(math.isinf(result.pose.covariance[i]) for i in (0, 7, 35))


def assert_posed(result, x):
    assert abs(result.pose.pose.position.x - x) < 1e-9
    assert math.isfinite(result.pose.pose.position.y)
    assert all(math.isfinite(value) for value in result.pose.covariance)


def test_nonfinite_backend_pose_is_never_published():
    with adapter() as a:
        assert_unavailable(a.sample(1.))
        a.answer(1., x=1.)
        assert_posed(a.sample(1.1), 1.)
        for t, bad in [(1.2, {'x': math.nan}), (1.3, {'x': math.inf}),
                       (1.4, {'x': 9., 'y': math.nan}), (1.5, {'x': 9., 'y': -math.inf}),
                       (1.6, {'x': 9., 'orientation': (0., math.nan)}),
                       (1.7, {'x': 9., 'orientation': (1., math.inf)})]:
            a.answer(t, **bad)
            assert_posed(a.sample(t), 1.)  # the last good sample stays usable
        assert_unavailable(a.sample(2.5))  # until it ages out
        a.answer(2.5, x=4.)
        assert_posed(a.sample(2.6), 4.)
        # Finite inputs whose correction overflows.
        a.sample(3., x=-1e308)
        a.answer(3., x=1e308)
        assert_unavailable(a.sample(3.1))


def test_first_local_tick_keeps_the_buffered_backend_pose():
    with adapter() as a:
        a.answer(1., x=1.)
        assert_posed(a.sample(1.), 1.)
        assert_posed(a.sample(1.1), 1.)
        assert_unavailable(a.sample(1.2, frame='other_nav'))  # a real frame change
        a.answer(1.2, x=2.)
        assert_posed(a.sample(1.3, frame='other_nav'), 2.)


@pytest.mark.parametrize('answer_first', [True, False])
def test_lockstep_first_due_tick_waits_for_the_first_answer(answer_first):
    with adapter(lockstep=True) as a:
        assert_unavailable(a.sample(.9))  # no scan is due: nothing to wait for
        a.scan(1.)
        if answer_first:
            a.answer(1., x=3.)
        a.tick(1.)
        if not answer_first:
            assert len(a.outputs) == 1
            a.answer(1., x=3.)
        a.wait(lambda: len(a.outputs) == 2)
        assert a.outputs[1].header.stamp == stamp(1.)
        assert_posed(a.outputs[1], 3.)


def test_lockstep_no_pose_answer_and_disconnect_release_ticks():
    with adapter(lockstep=True) as a:
        a.scan(1.)
        a.tick(1.)
        assert not a.outputs
        a.answer(1.)  # first answer, without a pose
        a.wait(lambda: len(a.outputs) == 1)
        assert_unavailable(a.outputs[0])
        a.scan(1.1)
        a.tick(1.1)
        assert len(a.outputs) == 1
        a.disconnect()
        a.wait(lambda: len(a.outputs) == 2)
        assert_unavailable(a.outputs[1])
        a.scan(1.2)
        assert_unavailable(a.sample(1.2))  # already disconnected: no wait


def test_map_covariance_rotates_the_position_yaw_terms():
    with adapter() as a:
        assert_unavailable(a.sample(.9))
        a.answer(1., x=0., yaw=math.pi/2, var=0.)
        result = a.sample(1., cov={0: 4., 5: 1.5, 30: 1.5, 7: 1., 35: 1.})
        expected = {0: 1., 1: 0., 5: 0., 6: 0., 7: 4., 11: 1.5, 30: 0., 31: 1.5, 35: 1.}
        for index, value in expected.items():
            assert abs(result.pose.covariance[index] - value) < 1e-9, index


def lidar_mount(head):
    """Return root->lidar for the default mount on a head at this yaw."""
    x, y, yaw = -.105, -.193, .5907
    c, s = math.cos(head), math.sin(head)
    return c*x - s*y, s*x + c*y, head + yaw


def test_lidar_backend_pose_is_converted_with_the_mount_at_its_stamp():
    with adapter(backend_frame='lidar') as a:
        assert_unavailable(a.sample(.9))
        a.mount(.9, *lidar_mount(0.))
        # The head turns; the robot stays at (5.25, -3) in map with nav_odom at zero.
        at_scan = lidar_mount(.8)
        a.sample(1.)
        a.answer(1., x=5.25 + at_scan[0], y=-3. + at_scan[1], yaw=at_scan[2])
        assert_unavailable(a.sample(1.05))  # TF does not reach the pose's stamp yet
        a.mount(1., *at_scan)
        a.mount(1.1, *lidar_mount(1.2))  # the latest mount is not the one at the stamp
        result = a.sample(1.1, x=1.)
        assert_posed(result, 6.25)
        assert abs(result.pose.pose.position.y + 3.) < 1e-9
        assert abs(result.pose.pose.orientation.z) < 1e-9
        assert abs(result.pose.covariance[0] - .01*(1 + at_scan[1]**2)) < 1e-9
        assert abs(result.pose.covariance[7] - .01*(1 + at_scan[0]**2)) < 1e-9


def run_node(name, *arguments, ros_args, **params):
    executable = Path(get_package_prefix('sentry_localization')) / 'lib/sentry_localization' / name
    command = [str(executable), *arguments, *ros_args]
    for key, value in params.items():
        command += ['-p', f'{key}:={value}']
    return subprocess.Popen(command)


def stop(process):
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5)


def spin_until(node, process, predicate, seconds=10):
    end = time.monotonic() + seconds
    while not predicate():
        assert process.poll() is None
        assert time.monotonic() < end
        rclpy.spin_once(node, timeout_sec=.01)


def test_lockstep_answer_sent_before_the_adapter_matched_is_not_lost():
    """Physics is held for this tick, so no later scan would bring another answer."""
    rclpy.init()
    base, ros_args = private_names()
    node = rclpy.create_node('map_pose_late_match_test')
    outputs, process = [], None
    try:
        node.create_subscription(Odometry, f'{base}/map_result', outputs.append, 100)
        odom = node.create_publisher(Odometry, f'{base}/local_pose', 10)
        scans = node.create_publisher(LaserScan, f'{base}/scan', LATCHED)
        results = node.create_publisher(PoseWithCovarianceStamped, f'{base}/scan_result', LATCHED)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp(1.), 'lidar'
        scans.publish(scan)
        answer = PoseWithCovarianceStamped()  # no pose, like AMCL before start_at_s
        answer.header.stamp = stamp(1.)
        results.publish(answer)
        process = run_node(
            'map_pose_publisher', ros_args=ros_args, input_topic=f'{base}/local_pose',
            output_topic=f'{base}/map_result', map_frame='test_map', scan_topic=f'{base}/scan',
            scan_seen_topic=f'{base}/scan_seen', backend_result_topic=f'{base}/scan_result')
        spin_until(node, process, lambda: odom.get_subscription_count()
                   and results.get_subscription_count() and scans.get_subscription_count())
        # A tick before the latched scan is handled has nothing to wait for: it proves nothing.
        Handshake(node, base, lambda done: spin_until(node, process, done)).after(scans)
        tick = Odometry()
        tick.header.stamp, tick.header.frame_id = stamp(1.1), 'test_nav'
        tick.pose.pose.orientation.w = 1.
        odom.publish(tick)
        spin_until(node, process, lambda: outputs)
        assert outputs[0].header.stamp == tick.header.stamp
        assert_unavailable(outputs[0])
    finally:
        if process:
            stop(process)
        node.destroy_node()
        rclpy.shutdown()


def test_amcl_latches_its_scan_answers():
    """An answer AMCL sent before its reader existed still arrives."""
    rclpy.init()
    base, ros_args = private_names()
    node = rclpy.create_node('amcl_latched_answer_test')
    scans = node.create_publisher(LaserScan, f'{base}/scan', LATCHED)
    scan = LaserScan()
    scan.header.stamp, scan.header.frame_id = stamp(1.), 'lidar'
    scans.publish(scan)
    process = run_node('localization_backend', 'amcl', ros_args=ros_args, scan_topic=f'{base}/scan',
                       scan_result_topic=f'{base}/amcl_result', node_names='[map_server, amcl]')
    try:
        spin_until(node, process, scans.get_subscription_count)
        end = time.monotonic() + 1.
        spin_until(node, process, lambda: time.monotonic() >= end)
        answers = []
        node.create_subscription(
            PoseWithCovarianceStamped, f'{base}/amcl_result', answers.append, LATCHED)
        spin_until(node, process, lambda: answers)
        assert answers[0].header.stamp == scan.header.stamp
        assert not answers[0].header.frame_id  # inactive: answered, with no pose
    finally:
        stop(process)
        node.destroy_node()
        rclpy.shutdown()
