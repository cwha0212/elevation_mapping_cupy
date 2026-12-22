#!/usr/bin/env python3
"""Level map (haechi_terrain/levels.py): docs/design.md 17.6.1 and 17.12. numpy only, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v

The live level map (LiveLevelMap) is fed 0.05 m height windows like the elevation map's; level cells are 0.20 m. Heights
are multiples of 1/8 m or random, so float32 storage never decides a spread test.
"""
import os
import sys
import unittest
from types import SimpleNamespace as NS

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain import levels  # noqa: E402

NAN = float("nan")
RES = 0.05


def window(z, w=40, h=40):
    """A w x h height window at 0.05 m (row = y), every cell z."""
    return np.full((h, w), z, np.float32)


def two_floors():
    """terrain_prior-like 0.10 m height grid, 4 x 3 m: floor z 0.0 for x < 2.1, z 0.5 beyond (a vertical edge in the middle
    of the 0.20 m level column 2.0 .. 2.2)."""
    elev = np.full((30, 40), NAN)
    levels.paint(elev, 0.0, 0.0, 0.10, [(0.0, 0.0), (2.1, 0.0), (2.1, 3.0), (0.0, 3.0)], 0.0)
    levels.paint(elev, 0.0, 0.0, 0.10, [(2.1, 0.0), (4.0, 0.0), (4.0, 3.0), (2.1, 3.0)], 0.5)
    return elev


class LiveNormal(unittest.TestCase):
    def test_two_floors_in_two_updates(self):
        """Floor 0.0 seen in one window, floor 0.5 in a later one 1 m beside it: both known, the gap never seen unknown."""
        live = levels.LiveLevelMap()
        self.assertEqual(live.update(window(0.0), (0.0, 0.0), RES), 1600)
        self.assertEqual(live.update(window(0.5), (3.0, 0.0), RES), 1600)
        lm = live.build()
        self.assertAlmostEqual(lm.res, 0.20)
        self.assertAlmostEqual(lm.x0, 0.0)
        self.assertAlmostEqual(lm.y0, 0.0)
        self.assertEqual(lm.z.shape, (10, 25))
        np.testing.assert_array_equal(lm.z[:, :10], 0.0)
        self.assertTrue(np.isnan(lm.z[:, 10:15]).all())
        np.testing.assert_array_equal(lm.z[:, 15:], 0.5)
        self.assertAlmostEqual(levels.query(lm, 1.0, 1.0), 0.0)
        self.assertAlmostEqual(levels.query(lm, 4.0, 1.0), 0.5)
        self.assertIsNone(levels.query(lm, 2.5, 1.0))

    def test_later_update_overwrites(self):
        """A later window overwrites what it measures and keeps the rest; a built cell is rebuilt when it changes."""
        live = levels.LiveLevelMap()
        live.update(window(0.0), (0.0, 0.0), RES)
        self.assertAlmostEqual(levels.query(live.build(), 1.0, 1.0), 0.0)
        later = window(0.375)
        later[:, 20:] = NAN                                  # measures x < 1.0 only
        live.update(later, (0.0, 0.0), RES)
        lm = live.build()
        self.assertAlmostEqual(levels.query(lm, 0.5, 1.0), 0.375)
        self.assertAlmostEqual(levels.query(lm, 1.5, 1.0), 0.0)

    def test_edge_cells_unknown(self):
        """A vertical edge inside a level column: that column unknown, both sides known."""
        a = window(0.0)
        a[:, 22:] = 0.5                                      # x >= 1.1
        live = levels.LiveLevelMap()
        live.update(a, (0.0, 0.0), RES)
        lm = live.build()
        self.assertEqual(lm.z.shape, (10, 10))
        self.assertTrue(np.isnan(lm.z[:, 5]).all())
        np.testing.assert_array_equal(lm.z[:, :5], 0.0)
        np.testing.assert_array_equal(lm.z[:, 6:], 0.5)
        self.assertIsNone(levels.query(lm, 1.1, 1.0))

    def test_same_rule_as_build_level_map(self):
        """The incremental build gives what build_level_map gives on the whole fine grid (noise 0 .. 0.12 m: about half the
        level cells within the 0.10 m spread; overlapping windows 0.25 m apart overwrite each other)."""
        rng = np.random.default_rng(3)
        live = levels.LiveLevelMap()
        for k, (x, y) in enumerate(((0.0, 0.0), (1.3, 0.7), (-2.0, 1.15), (0.6, -1.4))):
            a = rng.uniform(0.0, 0.12, (40, 40)).astype(np.float32) + 0.25 * k
            a[rng.random(a.shape) < 0.3] = NAN
            live.update(a, (x, y), RES)
            got = live.build()
        want = levels.build_level_map(live.fine, live.x0, live.y0, live.res)
        self.assertAlmostEqual(got.x0, want.x0)
        self.assertAlmostEqual(got.y0, want.y0)
        self.assertAlmostEqual(got.res, want.res)
        np.testing.assert_array_equal(np.isnan(got.z), np.isnan(want.z))
        np.testing.assert_allclose(got.z, want.z, equal_nan=True)
        self.assertTrue(np.isfinite(got.z).any() and np.isnan(got.z).any())

    def test_occupancy_values(self):
        """The published data: v = round((z - z0) / 0.10), -1 unknown."""
        live = levels.LiveLevelMap()
        live.update(window(0.0), (0.0, 0.0), RES)
        live.update(window(0.5), (3.0, 0.0), RES)
        v, z0, n_out = levels.quantize(live.build().z)
        self.assertEqual((v.dtype, z0, n_out), (np.int8, 0.0, 0))
        self.assertEqual((int(v[0, 0]), int(v[0, 12]), int(v[0, 20])), (0, -1, 5))


class LiveBoundary(unittest.TestCase):
    def test_growth(self):
        """Windows far away on every side grow the grid; earlier heights stay where they were."""
        live = levels.LiveLevelMap()
        live.update(window(0.0), (0.0, 0.0), RES)
        shape = live.z.shape
        live.update(window(0.75), (-30.0, -20.0), RES)
        live.update(window(1.25), (40.0, 25.0), RES)
        self.assertGreater(live.z.shape[0], shape[0])
        self.assertGreater(live.z.shape[1], shape[1])
        self.assertEqual(live.fine.shape, (live.z.shape[0] * 4, live.z.shape[1] * 4))
        lm = live.build()
        self.assertLessEqual(lm.x0, -30.0 + 1e-6)
        for x, y, z in ((1.0, 1.0, 0.0), (-29.0, -19.0, 0.75), (41.0, 26.0, 1.25)):
            self.assertAlmostEqual(levels.query(lm, x, y), z, msg=(x, y))
        self.assertIsNone(levels.query(lm, 10.0, 10.0))

    def test_cap(self):
        """max_cells 60 (12 m): the first 2 m window makes the grid 60 x 60 cells (x, y -5 .. 7) and it never grows; a
        window 20 m away is ignored, one across the grid's edge (x 6 .. 8) is written up to it (x 6 .. 7); one log line.
        The default cap is 1500 cells a side (300 m)."""
        msgs = []
        live = levels.LiveLevelMap(max_cells=60, log=msgs.append)
        self.assertEqual(live.update(window(0.0), (0.0, 0.0), RES), 1600)
        self.assertEqual(live.z.shape, (60, 60))
        self.assertEqual(live.update(window(0.5), (20.0, 0.0), RES), 0)
        self.assertEqual(live.update(window(0.25), (6.0, 0.0), RES), 800)
        self.assertEqual(live.update(window(0.75), (-20.0, -20.0), RES), 0)
        self.assertEqual(live.z.shape, (60, 60))
        self.assertEqual(live.fine.shape, (240, 240))
        self.assertEqual(live.ignored, 1600 + 800 + 1600)
        self.assertEqual(len(msgs), 1)
        lm = live.build()
        self.assertAlmostEqual(levels.query(lm, 1.0, 1.0), 0.0)
        self.assertAlmostEqual(levels.query(lm, 6.5, 1.0), 0.25)
        self.assertIsNone(levels.query(lm, 7.5, 1.0))
        self.assertEqual(levels.LiveLevelMap().max_cells, 1500)
        self.assertAlmostEqual(levels.MAX_CELLS * levels.CELL, 300.0)
        with self.assertRaises(ValueError):
            levels.LiveLevelMap(max_cells=0)

    def test_spread(self):
        """Sub-cells 0.10 apart: known (median); 0.11 apart: unknown. One valid sub-cell: unknown."""
        lm = levels.build_level_map(np.array([[0.0, 0.10], [NAN, NAN]]), 0.0, 0.0, 0.10)
        self.assertAlmostEqual(lm.z[0, 0], 0.05)
        self.assertIsNone(levels.build_level_map(np.array([[0.0, 0.11], [NAN, NAN]]), 0.0, 0.0, 0.10))
        self.assertIsNone(levels.build_level_map(np.array([[0.3, NAN], [NAN, NAN]]), 0.0, 0.0, 0.10))

    def test_query_known_fraction_at_a_corner(self):
        """Query at a cell corner, radius 0.15: 4 cells. 2 known (50 %) -> value, 1 known -> unknown."""
        lm = levels.LevelMap(0.0, 0.0, 0.20, np.array([[0.3, 0.3], [NAN, NAN]]))
        self.assertAlmostEqual(levels.query(lm, 0.2, 0.2, radius=0.15), 0.3)
        lm = levels.LevelMap(0.0, 0.0, 0.20, np.array([[0.3, NAN], [NAN, NAN]]))
        self.assertIsNone(levels.query(lm, 0.2, 0.2, radius=0.15))

    def test_query_known_fraction_81_cells(self):
        """Radius 1.01 around a cell centre: 81 cells. 41 known (51 %) -> value, 40 known (49 %) -> unknown."""
        jj, ii = np.meshgrid(np.arange(11), np.arange(11))
        d2 = (ii - 5) ** 2 + (jj - 5) ** 2
        order = np.argsort(d2.ravel(), kind="stable")
        self.assertEqual(int((d2 <= 25).sum()), 81)
        for n_known, expect in ((41, 1.0), (40, None)):
            z = np.full(121, NAN)
            z[order[:n_known]] = 1.0
            lm = levels.LevelMap(0.0, 0.0, 0.20, z.reshape(11, 11))
            r = levels.query(lm, 1.1, 1.1, radius=1.01)
            if expect is None:
                self.assertIsNone(r)
            else:
                self.assertAlmostEqual(r, expect)

    def test_query_agreement(self):
        """7 of 10 known cells within 0.10 m of the median: value; 6 of 10: unknown."""
        for n_off, ok in ((3, True), (4, False)):
            z = np.zeros((1, 10))
            z[0, :n_off] = 1.0
            lm = levels.LevelMap(0.0, 0.0, 0.20, z)
            # radius 0.95 at the middle of the one-row grid: its 10 cells (centres within 0.9 m) are the known ones,
            # the rows off the grid count as unknown (min_known 0 lets them pass)
            r = levels.query(lm, 1.0, 0.1, radius=0.95, min_known=0.0)
            self.assertEqual(r is not None, ok, msg="%d off" % n_off)

    def test_heights_beyond_10_m_are_unknown(self):
        v, z0, n_out = levels.quantize(np.array([[0.0, 1.0, 2.0, 12.0, NAN]]))
        self.assertEqual((z0, n_out), (0.0, 1))
        self.assertEqual(v.tolist(), [[0, 10, 20, -1, -1]])


class Static(unittest.TestCase):
    def test_two_floors_and_an_edge(self):
        """build_level_map: both floors known, the column holding the edge unknown."""
        lm = levels.build_level_map(two_floors(), 0.0, 0.0, 0.10)
        self.assertEqual(lm.z.shape, (15, 20))
        self.assertAlmostEqual(lm.res, 0.20)
        self.assertTrue(np.isnan(lm.z[:, 10]).all())
        np.testing.assert_array_equal(lm.z[:, :10], 0.0)
        np.testing.assert_array_equal(lm.z[:, 11:], 0.5)
        self.assertAlmostEqual(levels.query(lm, 1.0, 1.5), 0.0)
        self.assertAlmostEqual(levels.query(lm, 3.0, 1.5), 0.5)
        self.assertIsNone(levels.query(lm, 2.1, 1.5))

    def test_gridmap_layer(self):
        """The mapper's GridMap layout (index 0 = +x/+y corner) -> row = y, column = x, lower-left origin."""
        h, w, res, cx, cy = 2, 3, 0.1, 10.0, 20.0
        rows, cols = np.mgrid[0:h, 0:w]
        X, Y = cx + (w / 2 - 0.5 - cols) * res, cy + (h / 2 - 0.5 - rows) * res      # terrain_prior_recorder's rule
        layer = NS(layout=NS(dim=[NS(size=h), NS(size=w)]), data=(X + 100.0 * Y).ravel().tolist())
        m = NS(layers=["variance", "elevation"], data=[None, layer],
               info=NS(resolution=res, pose=NS(position=NS(x=cx, y=cy))))
        z, (x0, y0), r = levels.gridmap_layer(m, "elevation")
        self.assertAlmostEqual(r, res)
        self.assertAlmostEqual(x0, cx - 0.15)
        self.assertAlmostEqual(y0, cy - 0.10)
        j, i = np.meshgrid(np.arange(w), np.arange(h))
        np.testing.assert_allclose(z, (x0 + (j + 0.5) * res) + 100.0 * (y0 + (i + 0.5) * res), rtol=0, atol=1e-3)
        self.assertIsNone(levels.gridmap_layer(m, "drivability"))


class Invalid(unittest.TestCase):
    def test_nothing_known(self):
        """All NaN: no level map (nothing published)."""
        self.assertIsNone(levels.build_level_map(np.full((10, 10), NAN), 0.0, 0.0, 0.10))
        live = levels.LiveLevelMap()
        self.assertIsNone(live.build())
        self.assertEqual(live.update(window(NAN), (0.0, 0.0), RES), 0)
        self.assertIsNone(live.build())

    def test_resolution(self):
        live = levels.LiveLevelMap()
        with self.assertRaises(ValueError):                 # 0.20 m is not a multiple of 0.03 m
            live.update(window(0.0), (0.0, 0.0), 0.03)
        live.update(window(0.0), (0.0, 0.0), RES)
        with self.assertRaises(ValueError):                 # a later window at another resolution
            live.update(window(0.0), (0.0, 0.0), 0.10)
        with self.assertRaises(ValueError):
            levels.build_level_map(np.zeros((4, 4)), 0.0, 0.0, 0.10, cell=0.25)


class Clear(unittest.TestCase):
    def test_clear(self):
        """clear() (clear_map) forgets every height; the map starts again from the next window."""
        live = levels.LiveLevelMap()
        live.update(window(0.5), (0.0, 0.0), RES)
        self.assertIsNotNone(live.build())
        live.clear()
        self.assertIsNone(live.build())
        live.update(window(0.25), (5.0, 5.0), RES)
        lm = live.build()
        self.assertAlmostEqual(lm.x0, 5.0)
        np.testing.assert_array_equal(lm.z, 0.25)


if __name__ == "__main__":
    unittest.main()
