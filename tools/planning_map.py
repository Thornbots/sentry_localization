#!/usr/bin/env python3
# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software distributed under the License
# is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and limitations under the License.
"""Project the field's collision meshes over the robot's height into per-team planning maps."""
import argparse
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from field_map import FREE, load_world_triangles, OCCUPIED, validate_metadata  # noqa: E402

TEAMS = ('red', 'blue')
# A face that only touches a cell's border does not occupy that cell.
TOUCH_M = 1e-6


def clip(polygon, axis, limit, keep_above):
    """Clip a convex polygon to one side of an axis-aligned plane."""
    sign = 1.0 if keep_above else -1.0
    out = []
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        da, db = sign * (a[axis] - limit), sign * (b[axis] - limit)
        if da >= 0:
            out.append(a)
        if da * db < 0:
            out.append(a + da / (da - db) * (b - a))
    return np.asarray(out)


def mark_polygon(grid, polygon, res, origin):
    """Mark every cell the convex xy polygon enters, including a wall seen edge-on."""
    xy = (polygon[:, :2] - origin) / res
    touch = TOUCH_M / res
    low, high = xy.min(axis=0), xy.max(axis=0)
    # A face on a cell border marks the cell above it or to its right, never none.
    bottom = math.floor(low[1] + touch)
    top = max(bottom, math.floor(high[1] - touch))
    for row in range(max(0, bottom), min(grid.shape[0], top + 1)):
        strip = clip(clip(xy, 1, row, True), 1, row + 1, False)
        if len(strip) == 0:
            continue
        first = math.floor(strip[:, 0].min() + touch)
        last = max(first, math.floor(strip[:, 0].max() - touch))
        grid[row, max(0, first):max(0, last + 1)] = True


def project(triangles, z_min, z_max, res, origin, shape):
    """Occupy every cell with collision geometry between z_min and z_max."""
    if not (np.isfinite([z_min, z_max, res]).all() and res > 0 and z_min < z_max):
        raise ValueError('invalid projection parameters')
    grid = np.zeros(shape, bool)
    for triangle in triangles:
        polygon = clip(triangle, 2, z_min, True)
        polygon = clip(polygon, 2, z_max, False) if len(polygon) else polygon
        if len(polygon):
            mark_polygon(grid, polygon, res, origin)
    return grid


def add_shapes(grid, shapes, team, res, origin):
    """Mark the hand-added rectangles and discs that apply to one team."""
    height, width = grid.shape
    left = origin[0] + res * np.arange(width)
    low = origin[1] + res * np.arange(height)[:, None]
    for shape in shapes:
        if shape['blocks'] not in (*TEAMS, 'both'):
            raise ValueError(f"{shape['name']}: blocks must be red, blue or both")
        if shape['blocks'] not in (team, 'both'):
            continue
        if 'rectangle' in shape:
            x0, y0, x1, y1 = shape['rectangle']
            if not (x0 < x1 and y0 < y1):
                raise ValueError(f"{shape['name']}: expected x_min, y_min, x_max, y_max")
            grid |= ((left < x1 - TOUCH_M) & (left + res > x0 + TOUCH_M)
                     & (low < y1 - TOUCH_M) & (low + res > y0 + TOUCH_M))
        else:
            x, y, radius = shape['disc']
            dx = np.maximum(np.maximum(left - x, x - left - res), 0)
            dy = np.maximum(np.maximum(low - y, y - low - res), 0)
            grid |= np.hypot(dx, dy) < radius


def planning_grid(triangles, config, team, res, origin, shape):
    """Occupancy with row zero at lowest y; floor the seed cannot reach is occupied."""
    grid = project(triangles, *config['height_band_m'], res, origin, shape)
    add_shapes(grid, config['added'], team, res, origin)
    row, col = np.floor((np.asarray(config['seed']) - origin) / res).astype(int)[::-1]
    if not (0 <= row < shape[0] and 0 <= col < shape[1]) or grid[row, col]:
        raise ValueError('seed must be a free cell inside the canvas')
    labels, _ = ndimage.label(~grid)
    interior = labels == labels[row, col]
    if interior[0].any() or interior[-1].any() or interior[:, 0].any() or interior[:, -1].any():
        raise ValueError('field interior leaks to canvas boundary')
    return ~interior


def generate(world, config, meta, shape):
    """Return each team's PGM image from the same world sim collides with."""
    validate_metadata(meta)
    triangles = load_world_triangles(world)
    images = {}
    for team in TEAMS:
        occupied = planning_grid(triangles, config, team, meta['resolution'],
                                 np.asarray(meta['origin'][:2]), shape)
        images[team] = np.flipud(np.where(occupied, OCCUPIED, FREE).astype(np.uint8))
    return images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', type=Path, help='field SDF, e.g. sim/world/ARCC_S2_3v3.sdf')
    parser.add_argument('map_dir', type=Path, help='holds planning_map.yaml and the outputs')
    args = parser.parse_args()
    config = yaml.safe_load((args.map_dir / 'planning_map.yaml').read_text())
    meta = yaml.safe_load((args.map_dir / 'planning_red.yaml').read_text())
    width, height = config['canvas_cells']
    for team, image in generate(args.world, config, meta, (height, width)).items():
        path = args.map_dir / f'planning_{team}.pgm'
        Image.fromarray(image).save(path)
        print(f'{path}: {width}x{height}, {(image == FREE).sum()} free cells')


if __name__ == '__main__':
    main()
