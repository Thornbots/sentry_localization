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
import os
from pathlib import Path
import unittest

import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('field_map', ROOT / 'tools/field_map.py')
field_map = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(field_map)


SEED = (0.0, -2.5)


@unittest.skipUnless(os.environ.get('FIELD_MAP_WORLD'), 'FIELD_MAP_WORLD fixture not supplied')
class ActualFieldTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.triangles = field_map.load_world_triangles(Path(os.environ['FIELD_MAP_WORLD']))

    def test_world_frame(self):
        low = self.triangles.min(axis=(0, 1))
        high = self.triangles.max(axis=(0, 1))
        np.testing.assert_allclose(low, [-6.37, -4.37, -.02], atol=1e-6)
        np.testing.assert_allclose(high, [6.37, 4.37, 1.406], atol=1e-6)
        self.assertEqual(len(self.triangles), 748)

    def test_saved_map_reproduces(self):
        meta = yaml.safe_load((ROOT / 'map/clean_map.yaml').read_text())
        field_map.validate_metadata(meta)
        with Image.open(ROOT / 'map' / meta['image']) as image:
            saved = np.asarray(image)
        generated = field_map.rasterize(self.triangles, .357296694, meta['resolution'],
                                        meta['origin'][:2], saved.shape, grow=1, seed=SEED)
        np.testing.assert_array_equal(saved, generated)


if __name__ == '__main__':
    unittest.main()
