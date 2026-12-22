#!/usr/bin/env python3
"""Overhead structure against the recorded ground (docs/design.md 17.36): haechi_terrain.ceiling. numpy + scipy, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v

Scene: a record of 40 x 40 cells of 0.1 m with its lower-left corner at (-2, -2). Stairs along +y: the ground is
0.0 for y < 0 and rises 0.2 per 0.3 m of y after that, up to 1.0 (an upper floor) from y = 1.2 on.
"""
import os
import sys
import tempfile
import unittest

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain import ceiling  # noqa: E402

RES, X0, Y0, N = 0.1, -2.0, -2.0, 40


def stairs_ground():
    y = Y0 + (np.arange(N) + 0.5) * RES
    z = np.clip(np.floor(y / 0.3) + 1.0, 0.0, 5.0) * 0.2
    z[y < 0] = 0.0
    return np.repeat(z[:, None], N, axis=1).astype(np.float32)


def write(path, lo, hi_min=None):
    fields = dict(x0=X0, y0=Y0, res=RES, lo=lo.astype(np.float16), hi=lo.astype(np.float16))
    if hi_min is not None:
        fields["hi_min"] = hi_min.astype(np.float16)
    np.savez_compressed(path, **fields)


class Record(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.dir.name, "terrain_height.npz")

    def tearDown(self):
        self.dir.cleanup()

    def test_missing_file_gives_none(self):
        self.assertIsNone(ceiling.load_ground(os.path.join(self.dir.name, "nothing.npz")))
        self.assertIsNone(ceiling.load_ground(""))

    def test_record_without_any_height_gives_none(self):
        write(self.path, np.full((N, N), np.nan))
        self.assertIsNone(ceiling.load_ground(self.path))

    def test_geometry_is_passed_on(self):
        write(self.path, stairs_ground())
        g, x0, y0, res = ceiling.load_ground(self.path, reach=0.0)
        self.assertEqual((x0, y0, res), (X0, Y0, RES))
        self.assertEqual(g.shape, (N, N))
        self.assertAlmostEqual(float(g[5, 7]), 0.0, places=3)          # y -1.45: the lower floor
        self.assertAlmostEqual(float(g[35, 7]), 1.0, places=3)         # y 1.55: the upper floor

    def test_settled_height_is_preferred_to_the_last_view(self):
        # the last view of a cell holds a beam (3 m) seen from above; the settled height is the step under it
        lo = stairs_ground(); lo[10:14, 10:14] = 3.0
        write(self.path, lo, hi_min=stairs_ground())
        g = ceiling.load_ground(self.path, reach=0.0)[0]
        self.assertAlmostEqual(float(g[12, 12]), 0.0, places=3)

    def test_last_view_is_used_where_nothing_settled(self):
        settled = stairs_ground(); settled[30:, :] = np.nan
        write(self.path, stairs_ground(), hi_min=settled)
        g = ceiling.load_ground(self.path, reach=0.0)[0]
        self.assertAlmostEqual(float(g[35, 7]), 1.0, places=3)

    def test_reach_takes_the_highest_ground_nearby(self):
        # a cell on the lower side of a riser, 0.1 m from the upper tread, takes the tread's height
        write(self.path, stairs_ground())
        g0 = ceiling.load_ground(self.path, reach=0.0)[0]
        g2 = ceiling.load_ground(self.path, reach=0.2)[0]
        row = int((0.25 - Y0) / RES)                                   # y 0.25: the step of 0.2, the next one starts at 0.3
        self.assertAlmostEqual(float(g0[row, 7]), 0.2, places=3)
        self.assertAlmostEqual(float(g2[row, 7]), 0.4, places=3)

    def test_reach_fills_cells_beside_recorded_ones_only(self):
        lo = np.full((N, N), np.nan); lo[20, 20] = 0.5
        write(self.path, lo)
        g = ceiling.load_ground(self.path, reach=0.2)[0]
        self.assertAlmostEqual(float(g[22, 22]), 0.5, places=3)
        self.assertTrue(np.isnan(g[23, 20]))
        self.assertTrue(np.isnan(g[0, 0]))


class Keep(unittest.TestCase):
    def setUp(self):
        self.g = stairs_ground()

    def keep(self, pts, clear=1.5):
        return ceiling.keep_mask(np.array(pts, np.float32), self.g, X0, Y0, RES, clear)

    def test_beam_over_the_lower_steps_is_dropped(self):
        # the 1F case: a beam at 3.1 m over steps at 0.2 .. 0.4 m, seen from the upper floor
        self.assertFalse(self.keep([[0.0, 0.15, 3.1], [0.5, 0.45, 3.3]]).any())

    def test_the_steps_themselves_are_kept(self):
        self.assertTrue(self.keep([[0.0, 0.15, 0.2], [0.0, 0.45, 0.4], [0.0, 1.5, 1.0], [0.0, -1.0, 0.0]]).all())

    def test_a_person_on_the_steps_is_kept_up_to_the_limit(self):
        # feet to shoulders stay, so the cell is still an obstacle; only what is above ground + clear goes
        k = self.keep([[0.0, 0.15, 0.3], [0.0, 0.15, 1.0], [0.0, 0.15, 1.6], [0.0, 0.15, 1.75]])
        self.assertEqual(k.tolist(), [True, True, True, False])

    def test_limit_is_measured_from_the_ground_under_the_point(self):
        # 2.4 m is overhead above the lower floor (0.0) and within reach above the upper floor (1.0)
        k = self.keep([[0.0, -1.0, 2.4], [0.0, 1.5, 2.4]])
        self.assertEqual(k.tolist(), [False, True])

    def test_exactly_at_the_limit_is_kept(self):
        self.assertTrue(self.keep([[0.0, -1.0, 1.5]]).all())

    def test_no_recorded_ground_keeps_the_point(self):
        g = self.g.copy(); g[:, :5] = np.nan
        k = ceiling.keep_mask(np.array([[-1.8, -1.0, 9.0], [0.0, -1.0, 9.0]], np.float32), g, X0, Y0, RES, 1.5)
        self.assertEqual(k.tolist(), [True, False])

    def test_outside_the_record_keeps_the_point(self):
        k = self.keep([[-2.5, 0.0, 9.0], [2.5, 0.0, 9.0], [0.0, -2.5, 9.0], [0.0, 2.5, 9.0]])
        self.assertTrue(k.all())

    def test_no_points(self):
        self.assertEqual(self.keep(np.zeros((0, 3))).shape, (0,))

    def test_cell_index_matches_the_record_geometry(self):
        # row = y, column = x: a high patch at x 1.0 .. 1.2, y -1.0 .. -0.8 only shelters points over that patch
        g = self.g.copy(); g[10:12, 30:32] = 2.0
        k = ceiling.keep_mask(np.array([[1.05, -0.95, 3.0], [-0.95, 1.05, 3.0], [1.25, -0.95, 3.0]], np.float32),
                              g, X0, Y0, RES, 1.5)
        self.assertEqual(k.tolist(), [True, False, False])


class OwnLevel(unittest.TestCase):
    """The robot's own standing level: the record holds one height per cell, and it can be the lower of two floors."""

    def setUp(self):
        self.g = np.zeros((N, N), np.float32)            # recorded: the lower floor, everywhere

    def keep(self, pts, stand_z, own=0.5):
        return ceiling.keep_mask(np.array(pts, np.float32), self.g, X0, Y0, RES, 1.5, stand_z=stand_z, own=own)

    def test_the_floor_the_robot_walks_is_kept_over_recorded_lower_ground(self):
        # a gallery at 2.6 m over ground recorded at 0.0: its surface, its edge and a low kerb on it stay
        k = self.keep([[0.0, 0.0, 2.6], [1.5, 0.0, 2.62], [0.5, 0.5, 2.9]], stand_z=2.6)
        self.assertTrue(k.all())

    def test_an_obstacle_on_that_floor_keeps_its_lowest_part(self):
        # a person on the gallery: up to own above the floor stays (still an obstacle), the rest is dropped
        k = self.keep([[1.0, 0.0, 2.7], [1.0, 0.0, 3.1], [1.0, 0.0, 3.2], [1.0, 0.0, 4.0]], stand_z=2.6)
        self.assertEqual(k.tolist(), [True, True, False, False])

    def test_structure_above_the_own_level_is_still_dropped(self):
        # the 1F case: robot on the upper floor at 1.93 m, structure from 2.7 m over ground at 0.0 .. 0.9 m
        self.g[:] = 0.6
        k = self.keep([[0.0, 0.0, 2.7], [0.0, 0.0, 3.1]], stand_z=1.93)
        self.assertFalse(k.any())

    def test_points_within_clear_of_the_ground_are_kept_whatever_the_level(self):
        # the robot far below or far above: the ground test alone decides for points near the ground
        self.assertTrue(self.keep([[0.0, 0.0, 1.4]], stand_z=-3.0).all())
        self.assertTrue(self.keep([[0.0, 0.0, 1.4]], stand_z=5.0).all())

    def test_low_structure_seen_from_high_above_is_kept(self):
        # the stated price: a canopy at 2.1 m over the ground, robot standing 2.0 m above that ground
        self.assertTrue(self.keep([[0.0, 0.0, 2.1]], stand_z=2.0).all())

    def test_without_a_level_only_the_ground_decides(self):
        k = ceiling.keep_mask(np.array([[0.0, 0.0, 2.6]], np.float32), self.g, X0, Y0, RES, 1.5)
        self.assertFalse(k.any())


if __name__ == "__main__":
    unittest.main()
