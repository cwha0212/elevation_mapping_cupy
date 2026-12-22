#!/usr/bin/env python3
"""map_terrain merge (haechi_terrain/terrain_map.py merge_terrain_map): the speckle rule and its edge exception
(docs/design.md 17.25) and the low-step rule on the recorded heights (17.26). numpy + scipy + PIL, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v

The SLAM map is written the way laserMapping writes it (pgm: 0 wall / 254 free / 205 unknown), the terrain prior the way
terrain_prior_recorder bakes it (mode scale). 0.05 m cells.
"""
import os
import sys
import tempfile
import unittest

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain import terrain_map as tm  # noqa: E402

RES = 0.05
N = 80
EDGE_ROW = 40           # rows 40..42: ground the terrain judged not drivable (a platform edge), prior 89


def write_slam(folder, wall):
    """wall (bool HxW, row 0 = bottom) -> map.pgm + map.yaml as laserMapping writes them."""
    from PIL import Image
    img = np.full(wall.shape, 254, np.uint8)
    img[wall] = 0
    Image.fromarray(img[::-1]).save(os.path.join(folder, "map.pgm"))
    with open(os.path.join(folder, "map.yaml"), "w") as f:
        f.write("image: map.pgm\nmode: trinary\nresolution: %.2f\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.25\n" % RES)
    return os.path.join(folder, "map.yaml")


def scene():
    """(wall, prior, named cluster masks): four SLAM clusters on a floor with one not-drivable band."""
    prior = np.zeros((N, N), np.int16)
    prior[EDGE_ROW:EDGE_ROW + 3, 10:70] = 89
    c = {k: np.zeros((N, N), bool) for k in ("face", "floor", "big", "near_miss")}
    c["face"][38, 20:26] = True          # 6 cells, 0.10 m below the band, their own prior 0: a face seen from below
    c["floor"][10, 20:26] = True         # 6 cells on open floor
    c["big"][20, 10:40] = True           # 30 cells: never speckle
    c["near_miss"][36, 50:56] = True     # 6 cells, 0.20 m below the band: outside the 0.15 m reach
    wall = np.zeros((N, N), bool)
    for m in c.values():
        wall |= m
    return wall, prior, c


class SpeckleEdge(unittest.TestCase):
    def merge(self, **kw):
        wall, prior, c = scene()
        with tempfile.TemporaryDirectory() as d:
            map_yaml = write_slam(d, wall)
            tm._write_map(os.path.join(d, "map_terrain_prior"), prior, dict(resolution=RES, origin=[0.0, 0.0, 0.0]))
            logs = []
            stats = tm.merge_terrain_map(map_yaml, os.path.join(d, "map_terrain_prior.yaml"), os.path.join(d, "map_terrain"),
                                         cap=89, log=logs.append, speckle_cells=20, speckle_prior_max=60, swath_r=0.0, speckle_edge_len=2.0, **kw)
            out, _ = tm._read_map(os.path.join(d, "map_terrain.yaml"))
        return out, c, stats, logs

    def test_small_cluster_beside_not_drivable_ground_stays_a_wall(self):
        out, c, stats, logs = self.merge(speckle_edge_r=0.15)
        self.assertTrue((out[c["face"]] == 100).all(), "the face cluster was erased")
        self.assertEqual(stats["speckle_kept_edge"], 6)
        self.assertTrue(any("kept as walls" in m for m in logs))

    def test_floor_speckle_is_still_dropped(self):
        out, c, stats, _ = self.merge(speckle_edge_r=0.15)
        self.assertTrue((out[c["floor"]] == 0).all())
        self.assertTrue((out[c["near_miss"]] == 0).all(), "0.20 m from the band is outside the 0.15 m reach")
        self.assertEqual(stats["speckle_dropped"], 12)

    def test_large_cluster_is_a_wall_either_way(self):
        for r in (0.0, 0.15):
            out, c, _, _ = self.merge(speckle_edge_r=r)
            self.assertTrue((out[c["big"]] == 100).all())

    def test_edge_radius_zero_is_the_old_rule(self):
        out, c, stats, _ = self.merge(speckle_edge_r=0.0)
        self.assertTrue((out[c["face"]] == 0).all())
        self.assertEqual(stats["speckle_dropped"], 18)
        self.assertEqual(stats["speckle_kept_edge"], 0)

    def test_whole_cluster_is_kept_not_only_the_cells_in_reach(self):
        """An L-shaped piece: one end beside the band, the other 0.35 m away. All of it stays."""
        wall, prior, _ = scene()
        piece = np.zeros((N, N), bool)
        piece[33:39, 30] = True
        with tempfile.TemporaryDirectory() as d:
            map_yaml = write_slam(d, piece)
            tm._write_map(os.path.join(d, "map_terrain_prior"), prior, dict(resolution=RES, origin=[0.0, 0.0, 0.0]))
            tm.merge_terrain_map(map_yaml, os.path.join(d, "map_terrain_prior.yaml"), os.path.join(d, "map_terrain"), cap=89,
                                 log=lambda m: None, speckle_cells=20, speckle_prior_max=60, swath_r=0.0, speckle_edge_r=0.15, speckle_edge_len=2.0)
            out, _ = tm._read_map(os.path.join(d, "map_terrain.yaml"))
        self.assertTrue((out[piece] == 100).all())

    def test_short_blob_of_bad_ground_is_not_an_edge(self):
        """A person's trace or clutter: 0.5 m of not-drivable ground beside a small cluster. Still speckle."""
        prior = np.zeros((N, N), np.int16)
        prior[EDGE_ROW:EDGE_ROW + 3, 20:30] = 89                 # 0.5 m x 0.15 m
        piece = np.zeros((N, N), bool)
        piece[38, 20:26] = True
        for edge_len, want in ((2.0, 0), (0.3, 100)):
            with tempfile.TemporaryDirectory() as d:
                map_yaml = write_slam(d, piece)
                tm._write_map(os.path.join(d, "map_terrain_prior"), prior, dict(resolution=RES, origin=[0.0, 0.0, 0.0]))
                tm.merge_terrain_map(map_yaml, os.path.join(d, "map_terrain_prior.yaml"), os.path.join(d, "map_terrain"), cap=89,
                                     log=lambda m: None, speckle_cells=20, speckle_prior_max=60, swath_r=0.0, speckle_edge_r=0.15,
                                     speckle_edge_len=edge_len)
                out, _ = tm._read_map(os.path.join(d, "map_terrain.yaml"))
            self.assertTrue((out[piece] == want).all(), "edge_len %.1f" % edge_len)

    def test_default_comes_from_the_config(self):
        from haechi_terrain import config
        m = config.load("terrain_map_merge")
        self.assertAlmostEqual(float(m["speckle_edge_r"]), 0.15)
        self.assertAlmostEqual(float(m["speckle_edge_len"]), 2.0)


HRES = 0.10             # terrain_height.npz grid (terrain_prior_recorder prior_res), the map is 0.05 m
STEP_ROW = 40           # map row of the wall line; the ground is higher above it (rows >= 40) than below


def write_height(folder, lo, hi, hi_min=None, n_low=None, n_seen=None):
    extra = {} if hi_min is None else dict(hi_min=hi_min.astype(np.float16), n_low=n_low.astype(np.uint16),
                                           n_seen=(n_low + 15 if n_seen is None else n_seen).astype(np.uint16))
    np.savez_compressed(os.path.join(folder, "terrain_height.npz"), x0=0.0, y0=0.0, res=HRES, lo=lo.astype(np.float16), hi=hi.astype(np.float16), **extra)
    return os.path.join(folder, "terrain_height.npz")


def step_heights(step, unseen_above=False):
    """lo, hi on the 0.1 m grid of the 4 m x 4 m map: level ground, `step` higher from y = 2.0 m up."""
    h = np.zeros((N // 2, N // 2), np.float32)
    h[STEP_ROW // 2:, :] = step
    if unseen_above:
        h[STEP_ROW // 2:, :] = np.nan                  # a face seen from below only: the top was never measured
    return h.copy(), h.copy()


class LowStep(unittest.TestCase):
    """A 2 m line of SLAM wall (40 cells: never speckle) along a step in the ground. Only the measured height decides."""

    def setUp(self):
        self.line = np.zeros((N, N), bool)
        self.line[STEP_ROW, 20:60] = True
        self.prior = np.zeros((N, N), np.int16)        # the terrain prior calls all of it drivable

    def merge(self, lo=None, hi=None, prior=None, **kw):
        with tempfile.TemporaryDirectory() as d:
            map_yaml = write_slam(d, self.line)
            tm._write_map(os.path.join(d, "map_terrain_prior"), self.prior if prior is None else prior, dict(resolution=RES, origin=[0.0, 0.0, 0.0]))
            if lo is not None:
                write_height(d, lo, hi, kw.pop("hi_min", None), kw.pop("n_low", None), kw.pop("n_seen", None))
            logs = []
            stats = tm.merge_terrain_map(map_yaml, os.path.join(d, "map_terrain_prior.yaml"), os.path.join(d, "map_terrain"), cap=89,
                                         log=logs.append, speckle_cells=20, speckle_prior_max=60, swath_r=0.0, **kw)
            out, _ = tm._read_map(os.path.join(d, "map_terrain.yaml"))
        return out, stats, logs

    def test_wall_on_a_low_step_is_dropped(self):
        out, stats, logs = self.merge(*step_heights(0.14))
        self.assertTrue((out[self.line] == 0).all(), "the 0.14 m terrace step stayed a wall")
        self.assertEqual(stats["low_step_dropped"], 40)
        self.assertTrue(any("low step" in m for m in logs))

    def test_wall_on_a_real_face_stays(self):
        for step in (0.30, 0.90):
            out, stats, _ = self.merge(*step_heights(step))
            self.assertTrue((out[self.line] == 100).all(), "a %.2f m face was erased" % step)
            self.assertEqual(stats["low_step_dropped"], 0)

    def test_face_seen_from_one_side_only_stays(self):
        """Heights below the line only: the other side was never measured, so nothing is claimed about the step."""
        out, stats, _ = self.merge(*step_heights(0.0, unseen_above=True))
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["low_step_dropped"], 0)

    def test_thin_raised_thing_counts_through_the_highest_height(self):
        """A rail narrower than a height cell: the cell's lowest height is the floor, its highest the rail. Not level."""
        lo, hi = step_heights(0.0)
        hi[STEP_ROW // 2, :] = 0.50
        out, stats, _ = self.merge(lo, hi)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["low_step_dropped"], 0)

    def test_step_limit_zero_is_off(self):
        out, stats, _ = self.merge(*step_heights(0.14), low_step_max=0.0)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["low_step_dropped"], 0)

    def test_without_the_height_file_nothing_changes(self):
        out, stats, logs = self.merge()
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["low_step_dropped"], 0)
        self.assertTrue(any("low-step rule not applied" in m for m in logs))

    def test_dropped_cell_takes_the_prior_cost(self):
        prior = self.prior.copy()
        prior[STEP_ROW, 20:40] = 45                    # the prior charged half of the line (a step it found rough)
        out, _, _ = self.merge(*step_heights(0.14), prior=prior)
        self.assertTrue((np.abs(out[STEP_ROW, 20:40] - 45) <= 1).all())
        self.assertTrue((out[STEP_ROW, 40:60] == 0).all())

    def test_only_the_part_measured_level_is_dropped(self):
        """The line runs on from a low step into a real face (the terrace edge meeting the platform side)."""
        lo, hi = step_heights(0.14)
        lo[:STEP_ROW // 2, 20:] = -0.77; hi[:STEP_ROW // 2, 20:] = -0.77       # from x = 2.0 m on the low side is a drop
        out, stats, _ = self.merge(lo, hi)
        self.assertTrue((out[STEP_ROW, 20:32] == 0).all(), "the low-step part (more than 0.30 m from the drop) stayed a wall")
        self.assertTrue((out[STEP_ROW, 40:60] == 100).all(), "the face part was erased")

    def test_flat_ground_needs_heights_all_round(self):
        lo, hi = step_heights(0.0)
        lo[10, 10] = hi[10, 10] = np.nan               # one unmeasured cell at (1.05, 1.05) m
        with tempfile.TemporaryDirectory() as d:
            flat = tm.flat_ground(write_height(d, lo, hi), (N, N), dict(resolution=RES, origin=[0.0, 0.0, 0.0]), 0.30, 0.20)
        self.assertFalse(flat[21, 21])                 # the hole itself
        self.assertFalse(flat[21, 26])                 # 0.25 m from it
        self.assertTrue(flat[21, 30])                  # 0.45 m from it
        self.assertFalse(flat[1, 40])                  # 0.05 m from the edge of the recorded area

    def test_small_cluster_on_a_measured_step_is_not_speckle(self):
        """6 wall cells on the edge of a gap, prior 0 all round (the old rule erased them); 6 more on open floor."""
        piece = np.zeros((N, N), bool)
        piece[STEP_ROW, 30:36] = True                  # on the step line
        piece[60, 30:36] = True                        # 1 m away, level ground whose surroundings were not all measured
        lo, hi = step_heights(0.50)
        lo[32, 16] = hi[32, 16] = np.nan               # a hole beside the second piece: the level-ground rule passes it by
        self.line = piece
        out, stats, logs = self.merge(lo, hi)
        self.assertTrue((out[STEP_ROW, 30:36] == 100).all(), "the cluster on the measured step was erased as speckle")
        self.assertEqual(stats["speckle_kept_step"], 6)
        self.assertTrue((out[60, 30:36] == 0).all(), "floor speckle must still go")
        out, stats, _ = self.merge(lo, hi, low_step_max=0.0)       # heights not used: the rule as it was
        self.assertTrue((out[STEP_ROW, 30:36] == 0).all())
        self.assertEqual(stats["speckle_kept_step"], 0)

    def test_stepped_needs_two_measured_heights(self):
        lo, hi = step_heights(0.0, unseen_above=True)
        with tempfile.TemporaryDirectory() as d:
            flat, stepped = tm.ground_evidence(write_height(d, lo, hi), (N, N), dict(resolution=RES, origin=[0.0, 0.0, 0.0]), 0.30, 0.20)
        self.assertFalse(stepped.any(), "level heights beside unmeasured ground are not a measured step")
        self.assertFalse(flat[STEP_ROW - 2, 40], "0.10 m from unmeasured ground is not measured level either")

    def speck(self, lo_at=0.0, hi_at=0.0):
        """Level floor, one record cell (y 2.1 m, x 1.6 m) with the given bottom and top, 6 SLAM cells 0.05 m from it."""
        lo = np.zeros((N // 2, N // 2), np.float32); hi = lo.copy()
        lo[21, 16] = lo_at; hi[21, 16] = hi_at
        self.line = np.zeros((N, N), bool); self.line[44, 30:36] = True
        return lo, hi

    def test_one_low_reading_inside_a_cell_is_not_a_step(self):
        """1F map, open floor before the right staircase: one 0.05 m reading 0.15-0.3 m below the floor inside a cell
        whose top is the floor. As a step it kept 46 of the 59 cells of speckle there."""
        lo, hi = self.speck(lo_at=-0.25)
        out, stats, _ = self.merge(lo, hi, step_whole_cell=False)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["speckle_kept_step"], 6)
        out, stats, _ = self.merge(lo, hi, step_whole_cell=True)
        self.assertTrue((out[self.line] == 0).all(), "one low reading inside a cell kept the speckle beside it")
        self.assertEqual((stats["speckle_kept_step"], stats["low_step_dropped"]), (0, 0))

    def test_a_low_level_that_fills_a_cell_is_a_step(self):
        lo, hi = self.speck(lo_at=-0.25, hi_at=-0.25)
        out, stats, _ = self.merge(lo, hi, step_whole_cell=True)
        self.assertTrue((out[self.line] == 100).all(), "a hole a whole cell wide was not a step")
        self.assertEqual(stats["speckle_kept_step"], 6)

    def test_a_post_is_a_step_by_its_top(self):
        lo, hi = self.speck(hi_at=1.0)
        out, stats, _ = self.merge(lo, hi, step_whole_cell=True)
        self.assertTrue((out[self.line] == 100).all(), "a post one reading wide was not a step")
        self.assertEqual(stats["speckle_kept_step"], 6)

    def test_cluster_on_a_step_edge_stays_with_whole_cells(self):
        self.line = np.zeros((N, N), bool); self.line[STEP_ROW, 30:36] = True
        out, stats, _ = self.merge(*step_heights(0.50), step_whole_cell=True)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["speckle_kept_step"], 6)

    def test_default_comes_from_the_config(self):
        from haechi_terrain import config
        m = config.load("terrain_map_merge")
        self.assertAlmostEqual(float(m["low_step_max"]), 0.20)
        self.assertIs(m["step_whole_cell"], True)
        self.assertAlmostEqual(float(m["low_step_r"]), 0.30)


def follower(height=1.2, views=40):
    """The 1F bag case on the 4 m x 4 m map: level floor, and in the LAST view a blob 0.4 m x 0.4 m and `height` high
    around (2.0, 2.0) m: somebody who walked behind the mapping robot. Before that every cell showed the floor for `views`
    views (write_height adds 15 views with the blob to n_seen). Returns lo, hi, hi_min, n_low on the 0.1 m grid."""
    lo = np.zeros((N // 2, N // 2), np.float32); hi = lo.copy()
    hi[18:22, 18:22] = height; lo[19:21, 19:21] = height           # the middle of the blob is covered entirely
    return lo, hi, np.zeros_like(lo), np.full(lo.shape, views, np.uint16)


class Transient(unittest.TestCase):
    """What stood there at the last view of the mapping run and was not always there is not a wall (design.md 17.35)."""

    def setUp(self):
        self.line = np.zeros((N, N), bool)
        self.line[44, 37:43] = True                    # 6 SLAM cells on the far side of the blob (y 2.2 m): speckle size
        self.prior = np.zeros((N, N), np.int16)

    merge = LowStep.merge

    def test_without_the_lowest_top_the_blob_is_a_step(self):
        """A record made before 2026-12-17: the cluster beside the blob is kept as 'on a measured step', as it was."""
        lo, hi, _, _ = follower()
        out, stats, _ = self.merge(lo, hi)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["speckle_kept_step"], 6)
        self.assertEqual(stats["transient_dropped"], 0)

    def test_speckle_beside_what_left_is_dropped(self):
        lo, hi, hi_min, n_low = follower()
        out, stats, logs = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertTrue((out[self.line] == 0).all(), "the trace of a follower kept the speckle beside it as a wall")
        self.assertEqual(stats["transient_dropped"], 6)
        self.assertEqual(stats["settled_cells"], 16)
        self.assertTrue(any("transient" in m for m in logs))

    def test_also_where_the_prior_calls_the_ground_bad(self):
        """Where the person stood long the terrain vote reads not drivable too. The cell takes that cost, not a wall."""
        lo, hi, hi_min, n_low = follower()
        prior = self.prior.copy(); prior[36:46, 36:46] = 89
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low, prior=prior)
        self.assertTrue((np.abs(out[self.line] - 89) <= 1).all())
        self.assertEqual(stats["transient_dropped"], 6)

    def rim(self):
        """follower() with what the 1F map showed around the blob: a rim 0.17 m high (the elevation map had not finished
        lowering those cells) and one cell that reads 0.06 m low. 0.17 + 0.06 is a 0.20 m "step" beside the cluster."""
        lo, hi, hi_min, n_low = follower()
        hi[22:24, 17:23] = 0.17; lo[22:24, 17:23] = 0.17
        lo[24, 20] = -0.06; hi[24, 20] = -0.06; hi_min[24, 20] = -0.06
        return lo, hi, hi_min, n_low

    def test_the_low_rim_of_what_left_goes_with_it(self):
        lo, hi, hi_min, n_low = self.rim()
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertTrue((out[self.line] == 0).all(), "0.17 m left of a follower kept the speckle beside it")
        self.assertEqual((stats["transient_dropped"], stats["settled_cells"]), (6, 28))
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low, transient_fringe=0.0)
        self.assertTrue((out[self.line] == 100).all(), "with the rim off the 0.23 m range is a step")

    def test_a_low_bump_alone_is_not_a_rim(self):
        """The same 0.17 m with nothing beside it that left: nothing is left out, the range stands."""
        lo, hi, hi_min, n_low = self.rim()
        hi[18:22, 18:22] = 0.0; lo[19:21, 19:21] = 0.0
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["settled_cells"], 0)

    def test_the_rim_does_not_reach_beyond_its_distance(self):
        """A 0.17 m band 1 m long joined to the blob: only the first 0.3 m of it goes."""
        lo, hi, hi_min, n_low = follower()
        hi[19:21, 22:32] = 0.17; lo[19:21, 22:32] = 0.17
        _, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertEqual(stats["settled_cells"], 16 + 2 * 3)

    def test_a_low_top_seen_for_a_moment_does_not_count(self):
        lo, hi, hi_min, n_low = follower(views=9)
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertTrue((out[self.line] == 100).all(), "9 views at the low level are below transient_views 10")
        self.assertEqual(stats["settled_cells"], 0)

    def test_a_thin_post_found_late_is_not_a_transient(self):
        """Two height cells (0.02 m2) that showed the floor in 12 views and the post in the 60 after: narrow and there
        most of the time, so the last view stands."""
        lo, hi, hi_min, n_low = follower(views=12)
        hi[:] = 0.0; lo[:] = 0.0; hi[21, 19:21] = 1.2
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low, n_seen=n_low + 60)
        self.assertTrue((out[self.line] == 100).all(), "12 of 72 views at the floor passed for 'not there most of the time'")
        self.assertEqual(stats["settled_cells"], 0)
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low, n_seen=n_low + 60, transient_share=0.1)
        self.assertEqual(stats["transient_dropped"], 6)

    def test_who_stood_long_is_a_transient_by_its_width(self):
        """The same 12 of 72 views, but a blob of 0.16 m2: nothing that wide is missed for a second."""
        lo, hi, hi_min, n_low = follower(views=12)
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low, n_seen=n_low + 60)
        self.assertTrue((out[self.line] == 0).all())
        self.assertEqual((stats["settled_cells"], stats["transient_dropped"]), (16, 6))
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low, n_seen=n_low + 60, transient_area=0.0)
        self.assertTrue((out[self.line] == 100).all(), "with the width test off the share alone decides")

    def test_what_was_always_there_stays(self):
        """A post: the lowest top the cells ever showed is the post."""
        lo, hi, _, n_low = follower()
        out, stats, _ = self.merge(lo, hi, hi_min=hi.copy(), n_low=n_low)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["transient_dropped"], 0)

    def test_the_floor_above_is_not_a_transient(self):
        """A landing 2.6 m above floor that was seen first: more than transient_max, so the last view stands."""
        lo, hi, hi_min, n_low = follower(height=2.6)
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["settled_cells"], 0)

    def test_large_cluster_keeps_the_last_view(self):
        """40 SLAM cells under something 2 m long that the last view shows and the first views did not (a parked cart, or
        the landing over a floor seen first): too large for speckle, so the lowest top does not decide."""
        lo, hi, hi_min, n_low = follower()
        hi[20:24, 8:32] = 1.2
        self.line[:] = False; self.line[44, 20:60] = True
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertTrue((out[self.line] == 100).all(), "a 40-cell cluster was erased on the lowest top alone")
        self.assertEqual(stats["transient_dropped"], 0)

    def test_zero_views_is_off(self):
        lo, hi, hi_min, n_low = follower()
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low, transient_views=0)
        self.assertTrue((out[self.line] == 100).all())
        self.assertEqual(stats["speckle_kept_step"], 6)

    def test_a_real_step_beside_what_left_still_counts(self):
        """The blob stands at the foot of a 0.5 m face: the cluster on the face stays, with or without the blob."""
        lo, hi, hi_min, n_low = follower()
        for a in (lo, hi, hi_min):
            a[23:, :] = a[23:, :] + 0.5                # the ground is 0.5 m higher from y = 2.3 m up
        self.line[:] = False; self.line[46, 37:43] = True
        out, stats, _ = self.merge(lo, hi, hi_min=hi_min, n_low=n_low)
        self.assertTrue((out[self.line] == 100).all(), "a cluster on a real face was erased")
        self.assertEqual(stats["speckle_kept_step"], 6)

    def test_default_comes_from_the_config(self):
        from haechi_terrain import config
        m = config.load("terrain_map_merge")
        self.assertEqual(int(m["transient_views"]), 10)
        self.assertAlmostEqual(float(m["transient_share"]), 0.5)
        self.assertAlmostEqual(float(m["transient_area"]), 0.06)
        self.assertAlmostEqual(float(m["transient_fringe"]), 0.30)
        self.assertAlmostEqual(float(m["transient_max"]), 2.0)


class LowestTop(unittest.TestCase):
    """track_lowest_top: the record terrain_prior_recorder keeps per cell, one view at a time."""

    def run_views(self, tops):
        hi_min = np.full((1, 1), np.nan, np.float32); n_low = np.zeros((1, 1), np.uint16); self.n_seen = np.zeros((1, 1), np.uint16)
        run = np.full((1, 1), np.nan, np.float32); n_run = np.zeros((1, 1), np.uint16)
        for t in tops:
            if t is None:
                tm.track_lowest_top(hi_min, n_low, self.n_seen, run, n_run, np.full((1, 1), -np.inf, np.float32), np.zeros((1, 1), bool))
            else:
                tm.track_lowest_top(hi_min, n_low, self.n_seen, run, n_run, np.full((1, 1), t, np.float32), np.ones((1, 1), bool))
        return float(hi_min[0, 0]), int(n_low[0, 0])

    def test_floor_then_a_person_then_the_floor(self):
        hm, n = self.run_views([0.0] * 20 + [1.4] * 30 + [0.01] * 5)
        self.assertAlmostEqual(hm, 0.0, places=3)
        self.assertEqual(n, 25, "the views at the floor count on both sides of the visit")
        self.assertEqual(int(self.n_seen[0, 0]), 55)

    def test_person_first_then_the_floor(self):
        hm, n = self.run_views([1.4] * 30 + [0.0] * 12)
        self.assertAlmostEqual(hm, 0.0, places=3)
        self.assertEqual(n, 12)

    def test_person_at_the_end(self):
        """The follower: the floor for 40 views, then the person until the cell leaves the view."""
        hm, n = self.run_views([0.0] * 40 + [1.2] * 15)
        self.assertAlmostEqual(hm, 0.0, places=3)
        self.assertEqual(n, 40)

    def test_what_is_always_there_keeps_its_height(self):
        hm, n = self.run_views([0.9, 0.92, 0.88, 0.91] * 10)
        self.assertAlmostEqual(hm, 0.9, places=3)
        self.assertEqual(n, 40)

    def test_stray_low_readings_do_not_take_the_minimum(self):
        """A far cell read low for a view or two (1F map: 15 % of the raised cells lost their floor count that way)."""
        hm, n = self.run_views([0.9] * 30 + [0.2] + [0.9] * 30)
        self.assertAlmostEqual(hm, 0.9, places=3)
        self.assertEqual(n, 61)
        hm, n = self.run_views([-0.3] + [0.0] * 20)
        self.assertAlmostEqual(hm, 0.0, places=3, msg="a low first reading held the minimum")
        self.assertEqual(n, 20)

    def test_a_lower_level_counts_once_it_lasted_five_views(self):
        hm, n = self.run_views([0.9] * 30 + [0.2] * 4 + [0.9] * 3)
        self.assertAlmostEqual(hm, 0.9, places=3)
        hm, n = self.run_views([0.9] * 30 + [0.2] * 5 + [0.9] * 3)
        self.assertAlmostEqual(hm, 0.2, places=3)
        self.assertEqual(n, 5)

    def test_floor_seen_a_little_higher_than_a_low_stretch_still_counts(self):
        """A far cell read 0.12 m low for 6 views, then the floor for 40, then a person: the floor views are 'low'."""
        hm, n = self.run_views([-0.12] * 6 + [0.0] * 40 + [1.2] * 20)
        self.assertAlmostEqual(hm, -0.12, places=3)
        self.assertEqual(n, 46)

    def test_nothing_before_a_level_lasted(self):
        hm, n = self.run_views([0.0, 0.3, 0.0, 0.3])
        self.assertTrue(np.isnan(hm))
        self.assertEqual(n, 0)

    def test_views_without_the_cell_change_nothing(self):
        hm, n = self.run_views([0.0] * 3 + [None] * 10 + [0.0] * 2)
        self.assertEqual(n, 5)
        self.assertEqual(int(self.n_seen[0, 0]), 5)

    def test_count_saturates(self):
        hi_min = np.zeros((1, 1), np.float32); n_low = np.full((1, 1), 65535, np.uint16); n_seen = n_low.copy(); n_run = n_low.copy()
        tm.track_lowest_top(hi_min, n_low, n_seen, np.zeros((1, 1), np.float32), n_run, np.zeros((1, 1), np.float32), np.ones((1, 1), bool))
        self.assertEqual((int(n_low[0, 0]), int(n_seen[0, 0]), int(n_run[0, 0])), (65535, 65535, 65535))


if __name__ == "__main__":
    unittest.main()
