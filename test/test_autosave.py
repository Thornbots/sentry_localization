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

"""Interrupt the installed saver's periodic pose-graph save; the last one must survive."""

import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from slam_toolbox.srv import SerializePoseGraph


@pytest.fixture
def autosaver(tmp_path):
    """Run periodic saves against a backend that writes like slam_toolbox: in place."""
    previous = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    rclpy.init()
    node = rclpy.create_node('autosave_test')
    calls = []
    behavior = {'mode': 'ok'}

    def serialize(request, response):
        calls.append(behavior['mode'])
        count = len(calls)
        graph, data = (Path(request.filename + suffix) for suffix in ('.posegraph', '.data'))
        response.result = 0
        if behavior['mode'] == 'cut':  # power lost partway through the first file
            graph.write_bytes(b'')
            process.kill()
            process.wait()
            return response
        graph.write_bytes(b'graph %d' % count)
        if behavior['mode'] == 'half':  # reports success without the second file
            return response
        data.write_bytes(b'data %d' % count)
        response.result = 1 if behavior['mode'] == 'error' else 0
        return response

    service = node.create_service(
        SerializePoseGraph, '/slam_toolbox/serialize_map', serialize)
    executable = Path(get_package_prefix('sentry_localization')) / (
        'lib/sentry_localization/map_autosaver')
    process = subprocess.Popen([
        str(executable), '--ros-args', '-p', 'period_s:=0.3', '-p', f'save_dir:={tmp_path}'])

    def wait(predicate, alive=True):
        deadline = time.monotonic() + 15
        while not predicate():
            assert not alive or process.poll() is None, 'saver exited'
            assert time.monotonic() < deadline, 'test deadline exceeded'
            rclpy.spin_once(node, timeout_sec=0.02)

    def saved():
        """Read the pair as load_map:=true map_file:=<dir>/map would."""
        run, = tmp_path.iterdir()
        pair = [run / 'map.posegraph', run / 'map.data']
        return [path.read_bytes() for path in pair] if all(p.exists() for p in pair) else None

    try:
        yield behavior, calls, wait, saved
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        node.destroy_service(service)
        node.destroy_node()
        rclpy.shutdown()
        if previous is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = previous


def matched(pair):
    """Return the save number of a graph and data written by the same call."""
    graph, data = (part.split() for part in pair)
    assert (graph[0], data[0]) == (b'graph', b'data')
    assert graph[1] == data[1]
    return int(graph[1])


def test_each_save_replaces_the_pair_and_drops_the_old_one(autosaver, tmp_path):
    """The newest complete pair is at map.*, and old graphs do not pile up."""
    _, calls, wait, saved = autosaver
    wait(lambda: len(calls) >= 4)
    assert matched(saved()) >= 3
    run, = tmp_path.iterdir()
    assert len(list(run.glob('.graph-*'))) <= 3  # published, in progress, being replaced


def test_power_cut_during_a_save_keeps_the_previous_pair(autosaver):
    """A graph truncated mid-write is never the one load_map reads."""
    behavior, calls, wait, saved = autosaver
    wait(lambda: len(calls) >= 2)
    behavior['mode'] = 'cut'
    wait(lambda: calls[-1] == 'cut', alive=False)
    assert matched(saved()) >= 1


@pytest.mark.parametrize('mode', ['half', 'error'])
def test_failed_save_keeps_the_previous_pair_and_recovers(autosaver, mode):
    """A failed or incomplete serialization publishes nothing; the next good one does."""
    behavior, calls, wait, saved = autosaver
    wait(lambda: len(calls) >= 2)
    good = len(calls)
    behavior['mode'] = mode
    wait(lambda: calls.count(mode) >= 2)
    assert matched(saved()) <= good
    behavior['mode'] = 'ok'
    wait(lambda: matched(saved()) > good + 1)
