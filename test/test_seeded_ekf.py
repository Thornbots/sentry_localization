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

import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace as NS

from ament_index_python.packages import get_package_prefix
from dji_serial_bridge.msg import RefSysStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile

STARTS = ((-2.7, 0.6), (4.1, -1.2))
START_ARGS = ['--red-start-x', '-2.7', '--red-start-y', '0.6',
              '--blue-start-x', '4.1', '--blue-start-y', '-1.2']
ZEROS = [0.0] * 13
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
WAIT = 'exec sleep 60'
LOOP = 'while :; do sleep 0.02; done'


class Gate:
    """seeded_ekf with a shell script in place of each process it starts."""

    def __init__(self, root):
        self.root = root
        self.executable = Path(get_package_prefix('sentry_localization')) / (
            'lib/sentry_localization/seeded_ekf')
        self.processes = []
        self.node = None
        for package, name in (('robot_localization', 'ekf_node'),
                              ('sentry_localization', 'localization_backend')):
            marker = root / 'share/ament_index/resource_index/packages' / package
            marker.parent.mkdir(parents=True, exist_ok=True)
            marker.touch()
            child = root / 'lib' / package / name
            child.parent.mkdir(parents=True)
            child.write_text(
                f'#!/bin/bash\nprintf "%s\\n" "$0" "$@" > {root}/arguments.new\n'
                f'echo $$ > {root}/pid\nmv {root}/arguments.new {root}/arguments\n'
                'eval "$CHILD"\n')
            child.chmod(0o755)

    def start(self, *arguments, child=WAIT, sim='false'):
        (self.root / 'arguments').unlink(missing_ok=True)
        environment = {
            **os.environ, 'CHILD': child,
            'AMENT_PREFIX_PATH': f"{self.root}:{os.environ['AMENT_PREFIX_PATH']}"}
        self.processes.append(subprocess.Popen(
            [str(self.executable), *START_ARGS, '--seed-use-sim-time', sim, *arguments],
            env=environment, stderr=subprocess.PIPE, text=True))
        return self.processes[-1]

    def finish(self, process, timeout=10):
        _, error = process.communicate(timeout=timeout)
        return process.returncode, error

    def command(self):
        path = self.root / 'arguments'
        return path.read_text().splitlines() if path.exists() else None

    def wait(self, predicate, publish=lambda: None, timeout=10):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < deadline, 'test deadline exceeded'
            publish()
            if self.node is not None:
                rclpy.spin_once(self.node, timeout_sec=0.02)
            else:
                time.sleep(0.02)

    def open_ros(self):
        rclpy.init()
        self.node = rclpy.create_node('seeded_ekf_test')
        self.referee = self.node.create_publisher(
            RefSysStatus, '/dji_serial_bridge/ref_sys', qos_profile_sensor_data)
        self.raw = self.node.create_publisher(Odometry, '/odom', 10)

    def send(self, robot_id, blue, x, y):
        self.referee.publish(RefSysStatus(robot_id=robot_id, is_on_blue_team=blue))
        odom = Odometry()
        odom.header.stamp = self.node.get_clock().now().to_msg()
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        self.raw.publish(odom)

    def close(self):
        for process in self.processes:
            if process.poll() is None:
                process.kill()
                if self.command() and alive(pid := int((self.root / 'pid').read_text())):
                    os.kill(pid, signal.SIGKILL)
            process.communicate()
        if self.node is not None:
            self.node.destroy_node()
            rclpy.shutdown()


@pytest.fixture
def gate(tmp_path):
    previous = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    gate = Gate(tmp_path)
    yield gate
    gate.close()
    if previous is None:
        os.environ.pop('ROS_DOMAIN_ID', None)
    else:
        os.environ['ROS_DOMAIN_ID'] = previous


def alive(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


@pytest.mark.parametrize('blue', [False, True])
def test_known_team_starts_ekf_at_once_with_its_launch_configuration(gate, blue):
    forwarded = ['--ros-args', '--params-file', '/tmp/ekf.yaml', '-r', '__node:=ekf_filter_node']
    process = gate.start('--known-team', 'blue' if blue else 'red', *forwarded, child='', sim='true')
    assert gate.finish(process) == (0, '')
    assert gate.command() == [
        str(gate.root / 'lib/robot_localization/ekf_node'), *forwarded,
        '-p', 'initial_state:=' + json.dumps([*STARTS[blue], *ZEROS])]


@pytest.mark.parametrize('arguments', [
    ['--known-team', 'blue', '--backend', 'amcl'], ['--team', 'green'], ['--known-team'],
    ['--known-team', 'red', '--red-start-x', 'nan']])
def test_bad_command_lines_start_nothing(gate, arguments):
    code, error = gate.finish(gate.start(*arguments))
    assert code == 2
    assert error.startswith('usage: seeded_ekf ') and 'seeded_ekf: error: ' in error
    assert gate.command() is None


@pytest.mark.parametrize('child, expected', [
    ('exit 9', 9), ('kill -TERM $$', -signal.SIGTERM), ('kill -ABRT $$', -signal.SIGABRT),
    ('kill -SEGV $$', -signal.SIGSEGV), ('kill -KILL $$', 1)])
def test_ends_as_its_child_does(gate, child, expected):
    code, _ = gate.finish(gate.start('--known-team', 'red', child=f'ulimit -c 0; {child}'))
    assert code == expected


@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM])
@pytest.mark.parametrize('trap, expected', [
    ('exit 0', 0), ('exit 3', 3), ('kill -ABRT $$', 0), (None, 'signal')])
def test_passes_a_stop_to_the_child_and_absorbs_its_abort(gate, signum, trap, expected):
    name = signal.Signals(signum).name[3:]
    child = WAIT if trap is None else f"trap '{trap}' {name}; touch {gate.root}/ready; {LOOP}"
    process = gate.start('--known-team', 'red', child=child)
    gate.wait(lambda: gate.command() if trap is None else (gate.root / 'ready').exists())
    time.sleep(0.1)
    process.send_signal(signum)
    code, error = gate.finish(process)
    assert code == (-signum if expected == 'signal' else expected)
    assert ('treating the stop as clean' in error) == ('ABRT' in (trap or ''))


def test_the_child_does_not_outlive_a_killed_gate(gate):
    child = f"trap 'touch {gate.root}/interrupted; exit' INT; touch {gate.root}/ready; {LOOP}"
    process = gate.start('--known-team', 'red', child=child)
    gate.wait((gate.root / 'ready').exists)
    pid = int((gate.root / 'pid').read_text())
    process.kill()
    gate.wait(lambda: not alive(pid))
    assert (gate.root / 'interrupted').exists()


@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM])
@pytest.mark.parametrize('arguments', [['--require-team'], ['--backend', 'amcl'], []])
def test_a_stop_before_the_seed_starts_nothing(gate, arguments, signum):
    gate.open_ros()
    process = gate.start(*arguments)
    gate.wait(lambda: gate.raw.get_subscription_count(), lambda: gate.send(0, True, math.nan, 0.0))
    end = time.monotonic() + 1.0
    gate.wait(lambda: time.monotonic() > end, lambda: gate.send(0, True, math.nan, 0.0))
    process.send_signal(signum)
    code, error = gate.finish(process)
    assert code == (0 if signum == signal.SIGINT else 1)
    if signum == signal.SIGINT:
        assert 'stopped before the EKF started' in error
    assert gate.command() is None


@pytest.mark.parametrize('blue', [False, True])
def test_the_ekf_waits_for_the_referee_and_a_position_near_zero(gate, blue):
    gate.open_ros()
    process = gate.start('--require-team', '--ros-args')
    gate.wait(lambda: gate.raw.get_subscription_count(), lambda: gate.send(0, not blue, 0.0, 0.0))
    for robot_id, x in ((0, 0.0), (7, 2.0)):
        end = time.monotonic() + 0.5
        gate.wait(lambda: time.monotonic() > end, lambda: gate.send(robot_id, blue, x, 0.0))
        assert gate.command() is None
    gate.wait(gate.command, lambda: gate.send(7, not blue, 0.2, -0.1))
    assert gate.command()[1:3] == ['--ros-args', '-p']
    seed = json.loads(gate.command()[-1].removeprefix('initial_state:='))
    assert seed == [0.2 + STARTS[blue][0], -0.1 + STARTS[blue][1], *ZEROS]
    process.send_signal(signal.SIGTERM)
    _, error = gate.finish(process)
    assert error.count('NAVIGATION UNAVAILABLE: raw /odom is 2.00 m from zero (limit 0.3 m)') == 1


@pytest.mark.parametrize('backend', ['amcl', 'slam'])
@pytest.mark.parametrize('blue', [False, True])
def test_a_map_backend_waits_only_for_the_referee(gate, backend, blue):
    gate.open_ros()
    gate.start('--backend', backend, '--ros-args')
    x, y = STARTS[blue]
    gate.wait(gate.command, lambda: gate.send(7, blue, 5.0, 0.0))
    prior = (['-p', 'set_initial_pose:=true', '-p', f'initial_pose.x:={x}',
              '-p', f'initial_pose.y:={y}', '-p', 'initial_pose.yaw:=0.0'] if backend == 'amcl'
             else ['-p', 'map_start_pose:=' + json.dumps([x, y, 0.0])])
    assert gate.command() == [
        str(gate.root / 'lib/sentry_localization/localization_backend'), backend,
        '--ros-args', *prior]


def test_missing_odometry_gives_up_after_15_s(gate):
    started = time.monotonic()
    code, error = gate.finish(gate.start(), timeout=25)
    assert code == 1
    assert 15.0 <= time.monotonic() - started < 20.0
    assert error.endswith(
        'seeded_ekf: No fresh raw /odom within 15 s; EKF was not started\n')
    assert gate.command() is None


def stop_child(gate, process):
    os.kill(int((gate.root / 'pid').read_text()), signal.SIGTERM)
    assert gate.finish(process)[0] == -signal.SIGTERM


@pytest.mark.parametrize('published', [False, True])
def test_only_an_ekf_that_published_is_restarted(gate, published):
    gate.open_ros()
    output = gate.node.create_publisher(Odometry, '/localization/odom', 10)
    arguments = ['--team', 'red', '--run-directory', str(gate.root)]
    marker = gate.root / 'ekf_seeded'
    process = gate.start(*arguments)
    gate.wait(gate.command, lambda: gate.send(0, False, 0.0, 0.0))
    gate.wait(output.get_subscription_count)
    assert not marker.exists()
    if published:
        gate.wait(marker.exists, lambda: output.publish(Odometry()))
    stop_child(gate, process)
    assert marker.exists() == published

    process = gate.start(*arguments)
    if not published:
        time.sleep(0.5)
        assert gate.command() is None
        return
    gate.wait(gate.command)  # without raw odometry
    assert gate.command()[2:] == [
        '-p', 'initial_state:=' + json.dumps([0.0] * 15), '-p', 'disabled_at_startup:=true']
    stop_child(gate, process)


@pytest.mark.parametrize('correction', [False, True])
def test_a_restarted_amcl_resumes_from_the_last_correction(gate, correction):
    gate.open_ros()
    pose = gate.node.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', LATCHED)
    pose.publish(PoseWithCovarianceStamped())
    arguments = ['--backend', 'amcl', '--run-directory', str(gate.root)]
    process = gate.start(*arguments)
    gate.wait((gate.root / 'amcl_seeded').exists, lambda: gate.send(7, False, 0.0, 0.0))
    stop_child(gate, process)

    message = PoseWithCovarianceStamped()
    message.header.stamp.sec, message.header.stamp.nanosec = 12, 345
    message.pose.pose.position.x, message.pose.pose.position.y = 1e-5, -2.0
    message.pose.pose.orientation.w = 1.0
    message.pose.covariance[1] = 0.25
    if not correction:
        message.pose.covariance[35] = math.nan
    gate.start(*arguments)
    # A new participant announces itself at once; an old one can take the gate's whole 3 s.
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('last_correction', context=context)
    node.create_publisher(
        PoseWithCovarianceStamped, '/localization/map_correction', LATCHED).publish(message)
    gate.wait(gate.command)
    node.destroy_node()
    rclpy.shutdown(context=context)
    resumed = ['-p', 'resume:=true']
    if correction:
        zero = '0.000000000000'
        resumed += [
            '-p', f'resume_correction:=[0.000010000000, -2.000000000000, {zero}]',
            '-p', f"resume_covariance:=[{zero}, 0.250000000000, {', '.join([zero] * 7)}]",
            '-p', 'resume_stamp_ns:=12000000345']
    assert gate.command()[1:] == ['amcl', '--ros-args', *resumed]


def test_a_restarted_slam_backend_is_refused(gate):
    (gate.root / 'slam_seeded').touch()
    process = gate.start('--backend', 'slam', '--run-directory', str(gate.root))
    code, error = gate.finish(process)
    assert code == 2 and 'only AMCL can resume' in error
    assert gate.command() is None


def load_launch(monkeypatch, path):
    class Action:
        def __init__(self, *args, **kwargs):
            self.args = args
            self.kwargs = kwargs

    class Opaque(Action):
        pass

    modules = {
        'ament_index_python': NS(),
        'ament_index_python.packages': NS(get_package_share_directory=lambda name: '/share/' + name),
        'launch': NS(LaunchDescription=lambda actions: actions),
        'launch.actions': NS(DeclareLaunchArgument=Action, OpaqueFunction=Opaque,
                             IncludeLaunchDescription=Action, EmitEvent=Action,
                             RegisterEventHandler=Action, GroupAction=Action),
        'launch.conditions': NS(IfCondition=Action, UnlessCondition=Action),
        'launch.event_handlers': NS(OnProcessExit=Action),
        'launch.events': NS(Shutdown=Action),
        'launch.launch_description_sources': NS(PythonLaunchDescriptionSource=Action),
        'launch.substitutions': NS(LaunchConfiguration=Action, PythonExpression=Action,
                                  Command=Action, EnvironmentVariable=Action),
        'launch_ros': NS(),
        'launch_ros.actions': NS(Node=Action),
        'launch_ros.parameter_descriptions': NS(ParameterValue=Action),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location('test_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    actions = module.generate_launch_description()
    groups = [a for a in actions if 'actions' in a.kwargs]
    for group in groups:
        actions.extend(group.kwargs['actions'])
    return actions, Opaque


@pytest.mark.parametrize('require_team', [False, True])
def test_launch_gates_amcl_independently_of_room_navigation(monkeypatch, require_team):
    actions, opaque = load_launch(
        monkeypatch, Path(__file__).parents[1] / 'launch/localization.launch.py')
    factory = next(action.kwargs['function'] for action in actions if isinstance(action, opaque))
    shutdown, node = factory(NS(launch_configurations={'use_sim_time': 'true',
        'seed_from_raw_odom': 'false', 'seed_require_team': str(require_team).lower(),
        'initial_x': 'invalid', 'initial_y': 'invalid', 'seed_explicit_team': 'blue'}))
    handler, = shutdown.args
    assert handler.kwargs['target_action'] is node
    assert node.kwargs['executable'] == 'seeded_ekf'
    assert ('--require-team' in node.kwargs['arguments']) == require_team
    if not require_team:
        assert node.kwargs['arguments'][-2:] == ['--team', 'blue']
    assert 'initial_state' not in node.kwargs['parameters'][1]
    amcl = next(a for a in actions if a.kwargs.get('name') == 'localization_container')
    assert amcl.kwargs['executable'] == 'seeded_ekf'
    assert amcl.kwargs['arguments'][-2:] == ['--backend', 'amcl']
    assert not any(key.startswith('initial_pose') for key in amcl.kwargs['parameters'][1])
    scan = next(a for a in actions if a.kwargs.get('name') == 'scan_navigation_publisher')
    remappings = scan.kwargs['remappings']
    assert remappings[0][0] == '/odom'
    assert remappings[0][1].args == ('scan_navigation_odom_topic',)
    assert remappings[1:] == [('/localization/odom', '/localization/scan_odom'),
                              ('/localization/anchor_odom', '/localization/odom')]


@pytest.mark.parametrize('configs, expected', [
    ({}, None),
    ({'ekf_deterministic_order': 'false'}, None),
    ({'ekf_deterministic_order': 'true'},
     'ekf_filter_node:\n  ros__parameters:\n    deterministic_measurement_order: true\n'
     '    publish_queued_stamps: true\n'),
    ({'ekf_deterministic_order': 'true', 'ekf_frequency_hz': '29.4'},
     'ekf_filter_node:\n  ros__parameters:\n    frequency: 29.4\n'
     '    deterministic_measurement_order: true\n    publish_queued_stamps: true\n'),
])
def test_launch_simulation_ekf_overrides_are_opt_in(monkeypatch, configs, expected):
    actions, opaque = load_launch(
        monkeypatch, Path(__file__).parents[1] / 'launch/localization.launch.py')
    factory = next(action.kwargs['function'] for action in actions if isinstance(action, opaque))
    _, node = factory(NS(launch_configurations={'use_sim_time': 'true',
        'seed_require_team': 'true', **configs}))
    overrides = node.kwargs['parameters'][2:]
    if expected is None:
        assert overrides == []
    else:
        text, = (Path(path).read_text() for path in overrides)
        assert text == expected


def test_launch_only_saved_localization_gets_team_map_prior_mapping_keeps_zero(monkeypatch):
    actions, _ = load_launch(
        monkeypatch, Path(__file__).parents[1] / 'launch/localization.launch.py')
    slam = [a for a in actions if a.kwargs.get('name') == 'slam_container']
    assert len(slam) == 3
    localization, loaded_mapping, blank_mapping = slam
    assert localization.kwargs['executable'] == 'seeded_ekf'
    assert localization.kwargs['arguments'][-2:] == ['--backend', 'slam']
    for mapping in (loaded_mapping, blank_mapping):
        assert mapping.kwargs['executable'] == 'localization_backend'
        assert mapping.kwargs['arguments'] == ['slam']
    assert localization.kwargs['parameters'][1]['start_pose_frame'] == 'root'
    for mapping in (loaded_mapping, blank_mapping):
        assert 'start_pose_frame' not in mapping.kwargs['parameters'][1]
    assert loaded_mapping.kwargs['parameters'][1]['map_start_pose'] == [0.0, 0.0, 0.0]
    assert 'map_start_pose' not in blank_mapping.kwargs['parameters'][1]
    assert blank_mapping.kwargs['parameters'][1]['zero_origin_mapping'] is True
    assert loaded_mapping.kwargs['parameters'][1]['zero_origin_mapping'] is False


def test_each_launch_gets_its_own_run_directory(monkeypatch):
    def run_directory():
        actions, _ = load_launch(
            monkeypatch, Path(__file__).parents[1] / 'launch/localization.launch.py')
        amcl = next(a for a in actions if a.kwargs.get('name') == 'localization_container')
        return str([getattr(part, 'args', part) for item in amcl.kwargs['arguments']
                    if isinstance(item, list) for part in item])

    first = run_directory()
    assert 'sentry_localization_' in first and first != run_directory()
