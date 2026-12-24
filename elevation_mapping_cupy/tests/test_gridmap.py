#!/usr/bin/env python3
"""haechi_terrain/gridmap.py: numpy only, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v
"""
import os
import sys
import unittest
from types import SimpleNamespace as NS

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain import gridmap  # noqa: E402


class GridMapLayer(unittest.TestCase):
    def test_gridmap_layer(self):
        """The mapper's GridMap layout (index 0 = +x/+y corner) -> row = y, column = x, lower-left origin."""
        h, w, res, cx, cy = 2, 3, 0.1, 10.0, 20.0
        rows, cols = np.mgrid[0:h, 0:w]
        X, Y = cx + (w / 2 - 0.5 - cols) * res, cy + (h / 2 - 0.5 - rows) * res      # terrain_prior_recorder's rule
        layer = NS(layout=NS(dim=[NS(size=h), NS(size=w)]), data=(X + 100.0 * Y).ravel().tolist())
        m = NS(layers=["variance", "elevation"], data=[None, layer],
               info=NS(resolution=res, pose=NS(position=NS(x=cx, y=cy))))
        z, (x0, y0), r = gridmap.gridmap_layer(m, "elevation")
        self.assertAlmostEqual(r, res)
        self.assertAlmostEqual(x0, cx - 0.15)
        self.assertAlmostEqual(y0, cy - 0.10)
        j, i = np.meshgrid(np.arange(w), np.arange(h))
        np.testing.assert_allclose(z, (x0 + (j + 0.5) * res) + 100.0 * (y0 + (i + 0.5) * res), rtol=0, atol=1e-3)
        self.assertIsNone(gridmap.gridmap_layer(m, "drivability"))


if __name__ == "__main__":
    unittest.main()
