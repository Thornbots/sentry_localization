# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software distributed under the License
# is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and limitations under the License.
"""Run localization.launch.py under ros2 launch with stand-in executables and kill them."""

import os
from pathlib import Path
import signal
import subprocess
import time

import pytest

PACKAGE = Path(__file__).parents[1]
EXECUTABLES = {
    'rf2o_laser_odometry/rf2o_laser_odometry_node', 'sentry_localization/ekf_input_publisher',
    'sentry_localization/localization_backend', 'sentry_localization/map_autosaver',
    'sentry_localization/map_pose_publisher', 'sentry_localization/passthrough_odom_publisher',
    'sentry_localization/seeded_ekf'}
# Node names, as launch passes them.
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
            # Records each start under the node name launch gave it, then waits.
            executable.write_text(
                '#!/bin/bash\n[[ "$*" =~ __node:=([a-z0-9_]+) ]]\n'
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
        """Return the PIDs of every start of one node, oldest first."""
        path = self.starts_dir / name
        return [int(pid) for pid in path.read_text().split()] if path.exists() else []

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

    # A stop during the respawn delay ends the launch and starts nothing.
    stack.kill('map_pose_publisher')
    time.sleep(0.5)
    stack.process.send_signal(signal.SIGINT)
    stack.process.wait(timeout=15)
    assert {len(stack.starts(name)) for name in RESPAWNED} == {2}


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
    # Mapping would restart blank, and slam at the team start.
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
