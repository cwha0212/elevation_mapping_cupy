#!/usr/bin/env python3
"""Trajectory-only flights (docs/design.md 17.4 and 17.12): stairs_fit.trajectory_flight registers +-traj_lane (0.41 m)
around the walked line with lateral_margin 0, and stairs_raster.rasterise cuts old files (+-0.8 m) to the same strip.
numpy + scipy + matplotlib, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v

Raster checks read cell centres (odd multiples of 0.025 m), 0.015 m or more away from every strip edge.
"""
import math
import os
import sys
import unittest

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    from haechi_terrain import stairs_fit as sf  # noqa: E402
    HAVE_SCIPY = True
except ImportError:
    HAVE_SCIPY = False
try:
    from haechi_terrain.stairs_raster import rasterise  # noqa: E402  (matplotlib.path for the landings)
    HAVE_MPL = True
except ImportError:
    HAVE_MPL = False

RES = 0.05


def flight(l_lo, l_hi, source, **kw):
    """A flight along +x from (0, 0): first riser at 0.3, 6 risers, tread 0.30 -> s 0.3 .. 2.0."""
    f = dict(p0=[0.0, 0.0], axis=[1.0, 0.0], lat=[0.0, 1.0], s0=0.3, n=6, tread=0.30, rise=0.165, z_bot=0.0, z_top=0.99,
             l_lo=l_lo, l_hi=l_hi, width=l_hi - l_lo, source=source)
    f.update(kw)
    return f


def cell(grid, x0, y0, x, y):
    return int(grid[int(math.floor((y - y0) / RES)), int(math.floor((x - x0) / RES))])


@unittest.skipUnless(HAVE_SCIPY, "scipy missing")
class TrajectoryFlight(unittest.TestCase):
    def test_strip_around_the_walked_line(self):
        th = math.radians(30.0)
        p0 = np.array([1.0, 2.0])
        p1 = p0 + 3.0 * np.array([math.cos(th), math.sin(th)])
        logs = []
        f = sf.trajectory_flight(dict(p0=p0.tolist(), p1=p1.tolist()), 0.0, 1.0, sf.cfg(), log=logs.append)
        self.assertEqual((f["l_lo"], f["l_hi"], f["lateral_margin"]), (-0.41, 0.41, 0.0))
        self.assertAlmostEqual(f["width"], 0.82)
        self.assertEqual((f["source"], f["conf"]), ("trajectory", "low"))
        # p0 on the walked line, axis along it, lat = rot90(axis): l = 0 is the line the robot walked
        np.testing.assert_allclose(f["p0"], p0, atol=1e-12)
        np.testing.assert_allclose(f["axis"], [math.cos(th), math.sin(th)], atol=1e-12)
        np.testing.assert_allclose(f["lat"], [-math.sin(th), math.cos(th)], atol=1e-12)
        self.assertTrue(any("lane +-0.41 m" in m for m in logs), logs)

    def test_traj_lane_parameter(self):
        f = sf.trajectory_flight(dict(p0=[0.0, 0.0], p1=[3.0, 0.0]), 0.0, 1.0, sf.cfg(traj_lane=0.5), log=lambda m: None)
        self.assertEqual((f["l_lo"], f["l_hi"]), (-0.5, 0.5))


@unittest.skipUnless(HAVE_MPL, "matplotlib missing")
class Raster(unittest.TestCase):
    def test_old_trajectory_file(self):
        """An old file's trajectory-only flight (+-0.8 m, no lateral_margin key): strip +-0.41 m, no margin."""
        grid, x0, y0, _, _ = rasterise([flight(-0.8, 0.8, "trajectory")], [], res=RES)
        for y, v in ((0.375, 100), (-0.375, 100), (0.425, 0), (-0.425, 0), (0.025, 100)):
            self.assertEqual(cell(grid, x0, y0, 1.025, y), v, msg=y)
        # traj_half 0: the registered width less the default lateral margin (0.25), as before
        grid, x0, y0, _, _ = rasterise([flight(-0.8, 0.8, "trajectory")], [], res=RES, traj_half=0.0)
        self.assertEqual(cell(grid, x0, y0, 1.025, 0.525), 100)
        self.assertEqual(cell(grid, x0, y0, 1.025, 0.575), 0)

    def test_new_trajectory_flight_unchanged(self):
        """A flight written by the new fit (+-0.41, lateral_margin 0) rasterises the same with or without the cut."""
        f = flight(-0.41, 0.41, "trajectory", lateral_margin=0.0)
        a = rasterise([f], [], res=RES)
        b = rasterise([f], [], res=RES, traj_half=0.0)
        np.testing.assert_array_equal(a[0], b[0])
        self.assertEqual(a[1:3], b[1:3])

    def test_points_flight_unchanged(self):
        """A flight fitted from points keeps its registered width and margin."""
        f = flight(-0.8, 0.8, "points")
        a = rasterise([f], [], res=RES)
        b = rasterise([f], [], res=RES, traj_half=0.0)
        np.testing.assert_array_equal(a[0], b[0])
        self.assertEqual(a[1:3], b[1:3])
        self.assertEqual(cell(a[0], a[1], a[2], 1.025, 0.525), 100)
        self.assertEqual(f["l_lo"], -0.8)                 # the caller's flight is not changed
        g = flight(-0.8, 0.8, "trajectory")
        rasterise([g], [], res=RES)
        self.assertEqual((g["l_lo"], g["l_hi"], "lateral_margin" in g), (-0.8, 0.8, False))


if __name__ == "__main__":
    unittest.main()
