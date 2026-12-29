# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software distributed under the License
# is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and limitations under the License.
"""Planning maps: what they block, and that they still match sim's collision mesh."""
import importlib.util
import os
from pathlib import Path

import numpy as np
from PIL import Image
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('planning_map', ROOT / 'tools/planning_map.py')
planning_map = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(planning_map)

TEAMS = planning_map.TEAMS
# FIELD_MAP_WORLD, else the sim checkout beside this one (a workspace or its CI).
WORLD = Path(os.environ.get('FIELD_MAP_WORLD') or ROOT.parent / 'sim/world/ARCC_S2_3v3.sdf')
CONFIG = yaml.safe_load((ROOT / 'map/planning_map.yaml').read_text())
BOX = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 1.0]])


def saved(team):
    """Return the saved occupancy with row zero at lowest y, and its metadata."""
    meta = yaml.safe_load((ROOT / f'map/planning_{team}.yaml').read_text())
    with Image.open(ROOT / 'map' / meta['image']) as image:
        pixels = np.asarray(image)
    assert set(np.unique(pixels)) == {planning_map.OCCUPIED, planning_map.FREE}
    return np.flipud(pixels) == planning_map.OCCUPIED, meta


def blocked(team, x, y):
    grid, meta = saved(team)
    col, row = np.floor((np.array([x, y]) - meta['origin'][:2]) / meta['resolution']).astype(int)
    return bool(grid[row, col])


@pytest.mark.parametrize('team', TEAMS)
@pytest.mark.parametrize('name,x,y', [
    ('central high ground', 0.0, 3.0), ('its ramp', -2.1, 3.0),
    ('side high ground, lower tier', -3.5, -1.5), ('upper tier', -3.5, -2.5),
    ('side wall', -5.0, 0.0), ('central wall base', 0.0, 0.0),
    ('central limbo bar', 0.0, 1.7), ('side limbo bar', -3.5, -3.5),
    ('bucket', 0.0, -3.0), ('scoring area', -5.0, 2.95), ('outside', -6.2, 0.5)])
def test_low_obstacles_and_zones_are_blocked_on_both_halves(team, name, x, y):
    assert blocked(team, x, y), name
    assert blocked(team, -x, y), f'{name}, mirrored'


def test_only_the_opponents_resupply_zone_is_blocked():
    assert blocked('red', 5.25, -3.0) and not blocked('red', -5.25, -3.0)
    assert blocked('blue', -5.25, -3.0) and not blocked('blue', 5.25, -3.0)


@pytest.mark.parametrize('team', TEAMS)
def test_the_doorway_keeps_its_nominal_width(team):
    grid, meta = saved(team)
    # The gap is a line at x = 4: the Side Wall ends where the Side High Ground begins,
    # so only the cell column holding that line shows both.
    corner = -4.01 if team == 'red' else 3.99
    column = int(np.floor((corner - meta['origin'][0]) / meta['resolution']))
    row = int(np.floor((-0.55 - meta['origin'][1]) / meta['resolution']))
    rows = np.flatnonzero(grid[:, column])
    gap = (rows[rows > row].min() - rows[rows < row].max() - 1) * meta['resolution']
    # 0.915 m nominal; whole cells only ever make it narrower.
    assert 0.915 - 2 * meta['resolution'] <= gap <= 0.915


def test_teams_mirror_each_other_within_a_cell():
    red, meta = saved('red')
    blue, _ = saved('blue')
    rows, cols = np.nonzero(red)
    x = -(meta['origin'][0] + (cols + 0.5) * meta['resolution'])
    mirrored = np.floor((x - meta['origin'][0]) / meta['resolution']).astype(int)
    inside = (mirrored > 0) & (mirrored < red.shape[1] - 1)
    rows, mirrored = rows[inside], mirrored[inside]
    assert (blue[rows, mirrored - 1] | blue[rows, mirrored] | blue[rows, mirrored + 1]).all()


def test_projection_covers_only_the_height_band():
    def cells(z_min, z_max):
        grid = planning_map.project([BOX], z_min, z_max, 0.1, np.zeros(2) - 0.05, (12, 12))
        return np.argwhere(grid)

    assert len(cells(1.1, 2.0)) == 0 and len(cells(-2.0, -0.1)) == 0
    # A vertical wall is one row of cells; above 0.5 only its far half remains.
    assert {tuple(cell) for cell in cells(0.0, 1.0)} == {(0, i) for i in range(11)}
    assert {tuple(cell) for cell in cells(0.5, 1.0)} == {(0, i) for i in range(5, 11)}


def test_a_wall_on_a_cell_border_is_not_lost():
    grid = planning_map.project([BOX], 0.0, 1.0, 0.1, np.zeros(2), (12, 12))
    assert grid.any()


def test_a_bad_team_name_is_rejected():
    shape = [{'name': 'zone', 'blocks': 'green', 'disc': [0, 0, 1]}]
    with pytest.raises(ValueError, match='blocks'):
        planning_map.add_shapes(np.zeros((4, 4), bool), shape, 'red', 0.1, np.zeros(2))


@pytest.mark.skipif(not WORLD.exists(), reason='no sim checkout and no FIELD_MAP_WORLD')
@pytest.mark.parametrize('team', TEAMS)
def test_saved_maps_match_sims_collision_mesh(team):
    """On failure rerun tools/planning_map.py and check the diff (README "Planning maps")."""
    grid, meta = saved(team)
    image = planning_map.generate(WORLD, CONFIG, meta, grid.shape)[team]
    np.testing.assert_array_equal(np.flipud(image) == planning_map.OCCUPIED, grid)
