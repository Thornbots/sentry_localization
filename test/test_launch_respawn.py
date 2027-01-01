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
import signal
import subprocess
import time

import pytest
import yaml

PACKAGE = Path(__file__).parents[1]
EXECUTABLES = {
    'rf2o_laser_odometry/rf2o_laser_odometry_node', 'sentry_localization/ekf_input_publisher',
    'sentry_localization/localization_backend', 'sentry_localization/map_autosaver',
    'sentry_localization/map_pose_publisher', 'sentry_localization/passthrough_odom_publisher',
    'sentry_localization/seeded_ekf'}
RESPAWNED = {'rf2o_laser_odometry', 'scan_navigation_publisher', 'ekf_input_publisher',
             'map_pose_publisher', 'ekf_filter_node', 'localization_container'}


class Stack:

    def __init__(self, root, *arguments):
        self.starts_dir = root / 'starts'
        self.starts_dir.mkdir()
        self.log = root / 'launch.log'
        for name in EXECUTABLES:
            executable = root / 'lib' / name
            executable.parent.mkdir(parents=True, exist_ok=True)
            executable.write_text(
                '#!/bin/bash\n[[ "$*" =~ __node:=([a-z0-9_]+) ]]\n'
                f'printf "%s\\n" "$@" > {self.starts_dir}/${{BASH_REMATCH[1]}}.arguments\n'
                f'echo "$FASTRTPS_DEFAULT_PROFILES_FILE $ROS_AUTOMATIC_DISCOVERY_RANGE" '
                f'> {self.starts_dir}/${{BASH_REMATCH[1]}}.transport\n'
                f'echo $$ >> {self.starts_dir}/${{BASH_REMATCH[1]}}\nexec sleep 300\n')
            executable.chmod(0o755)
            package = name.split('/')[0]
            marker = root / 'share/ament_index/resource_index/packages' / package
            marker.parent.mkdir(parents=True, exist_ok=True)
            marker.touch()
            (root / 'share' / package).mkdir(parents=True, exist_ok=True)
        (root / 'share/sentry_localization/config').symlink_to(PACKAGE / 'config')
        environment = {
            **os.environ, 'ROS_LOG_DIR': str(root / 'log'), 'PYTHONDONTWRITEBYTECODE': '1',
            'AMENT_PREFIX_PATH': f"{root}:{os.environ['AMENT_PREFIX_PATH']}"}
        starts = [f'{team}_start_{axis}:=1.0' for team in ('red', 'blue') for axis in 'xy']
        with self.log.open('w') as output:
            self.process = subprocess.Popen(
                ['ros2', 'launch', str(PACKAGE / 'launch/localization.launch.py'),
                 *starts, *arguments],
                stdout=output, stderr=subprocess.STDOUT, env=environment, start_new_session=True)

    def starts(self, name):
        path = self.starts_dir / name
        return [int(pid) for pid in path.read_text().split()] if path.exists() else []

    def parameters(self, name):
        arguments = (self.starts_dir / f'{name}.arguments').read_text().splitlines()
        merged = {}
        for flag, path in zip(arguments, arguments[1:]):
            if flag == '--params-file':
                for node in yaml.safe_load(Path(path).read_text()).values():
                    merged.update(node['ros__parameters'])
        return merged

    def kill(self, name):
        os.kill(self.starts(name)[-1], signal.SIGKILL)

    def wait(self, names, count, timeout=30):
        deadline = time.monotonic() + timeout
        while any(len(self.starts(name)) < count for name in names):
            assert self.process.poll() is None, self.log.read_text()
            assert time.monotonic() < deadline, (
                {name: self.starts(name) for name in names}, self.log.read_text())
            time.sleep(0.1)

    def close(self):
        try:
            os.killpg(self.process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.process.wait()


@pytest.fixture
def start(tmp_path):
    stacks = []

    def run(*arguments):
        stacks.append(Stack(tmp_path, *arguments))
        return stacks[-1]

    yield run
    for stack in stacks:
        stack.close()


def test_killed_nodes_restart_without_ending_the_launch(start):
    stack = start()
    stack.wait(RESPAWNED, 1)
    for name in RESPAWNED:
        stack.kill(name)
    stack.wait(RESPAWNED, 2)
    time.sleep(1)
    assert stack.process.poll() is None

    stack.kill('map_pose_publisher')
    time.sleep(0.5)
    stack.process.send_signal(signal.SIGINT)
    stack.process.wait(timeout=15)
    assert {len(stack.starts(name)) for name in RESPAWNED} == {2}


@pytest.mark.parametrize('remote_dds, profile', [
    ('false', 'fastdds_no_shm_local.xml'), ('true', 'fastdds_no_shm.xml')])
def test_ekf_restart_path_avoids_shared_memory(start, remote_dds, profile):
    names = ['ekf_filter_node', 'scan_navigation_publisher', 'ekf_input_publisher']
    stack = start(f'remote_dds:={remote_dds}')
    stack.wait(names, 1)
    for name in names:
        path, discovery = (stack.starts_dir / f'{name}.transport').read_text().split()
        assert (Path(path).name, discovery) == (profile, 'SYSTEM_DEFAULT')


@pytest.mark.parametrize('use_sim_time', ['false', 'true'])
@pytest.mark.parametrize('arguments, ekf, scan', [
    ([], {}, {}),
    (['scan_pose_time_offset_s:=0.022'],
     {'smooth_lagged_data': True, 'history_length': 2.0}, {'stamp_offset_s': 0.022}),
    (['scan_pose_time_offset_s:=0'],
     {'smooth_lagged_data': True, 'history_length': 2.0}, {'stamp_offset_s': 0.0})])
def test_one_argument_switches_both_halves_of_the_late_scan_fix(
        start, use_sim_time, arguments, ekf, scan):
    stack = start(f'use_sim_time:={use_sim_time}', *arguments)
    stack.wait(['ekf_filter_node', 'scan_navigation_publisher'], 1)
    halves = {'smooth_lagged_data', 'history_length', 'stamp_offset_s'}
    for name, expected in (('ekf_filter_node', ekf), ('scan_navigation_publisher', scan)):
        given = stack.parameters(name)
        assert 'use_sim_time' in given
        assert {key: value for key, value in given.items() if key in halves} == expected


@pytest.mark.parametrize('value', ['nan', '22', 'on'])
def test_a_bad_late_scan_offset_ends_the_launch(start, value):
    stack = start(f'scan_pose_time_offset_s:={value}')
    assert stack.process.wait(timeout=30) != 0
    assert not stack.starts('ekf_filter_node')


def test_passthrough_restarts_but_amcl_does_not_resume_on_it(start):
    stack = start('use_rf2o:=false')
    stack.wait(['passthrough_odom_publisher', 'localization_container'], 1)
    stack.kill('passthrough_odom_publisher')
    stack.kill('localization_container')
    stack.wait(['passthrough_odom_publisher'], 2)
    time.sleep(1)
    assert len(stack.starts('localization_container')) == 1


@pytest.mark.parametrize('mode', ['slam', 'mapping'])
def test_slam_is_left_dead(start, mode):
    stack = start(f'localization_mode:={mode}')
    stack.wait(['slam_container'], 1)
    stack.kill('slam_container')
    time.sleep(3)
    assert stack.process.poll() is None
    assert len(stack.starts('slam_container')) == 1


@pytest.mark.parametrize('name', sorted(RESPAWNED - {'ekf_filter_node'}))
def test_simulation_leaves_a_crashed_node_dead(start, name):
    stack = start('use_sim_time:=true')
    stack.wait([name], 1)
    stack.kill(name)
    time.sleep(3)
    assert stack.process.poll() is None
    assert len(stack.starts(name)) == 1


def test_simulation_ends_when_the_ekf_exits(start):
    stack = start('use_sim_time:=true')
    stack.wait(['ekf_filter_node'], 1)
    stack.kill('ekf_filter_node')
    stack.process.wait(timeout=20)
    assert len(stack.starts('ekf_filter_node')) == 1
