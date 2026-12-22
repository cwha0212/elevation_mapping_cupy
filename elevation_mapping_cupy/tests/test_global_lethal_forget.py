"""terrain_global_node lethal_forget_s: a global-grid cell judged lethal and not judged lethal again for that long falls
back to prior > /map (1F bag 2026-12-13: a person at the foot of a flight stayed lethal for the rest of the run)."""
import importlib.util
import os
import types
import unittest

import numpy as np


def load_mod():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "terrain_global_node.py")
    spec = importlib.util.spec_from_file_location("terrain_global_node", path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def load_cls():
    mod = load_mod()
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, "merged")][0]


H, W, RES = 40, 40, 0.1          # global grid 4 x 4 m at 0.1 m, origin (0, 0)
LRES, LN = 0.05, 40              # local grid 2 x 2 m at 0.05 m
T0 = 100.0                       # node clock at the first grid (0 = the clock is not running yet)


class LethalForget(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import rclpy  # noqa: F401
        except ImportError:
            raise unittest.SkipTest("rclpy not available")
        cls.Node = load_cls()

    def node(self, lethal_forget=30.0, mode="last", prior=None):
        n = self.Node.__new__(self.Node)                    # the merge only: no node, no ROS
        n.map = np.zeros((H, W), np.int8)
        n.prior = prior
        n.terr = np.full((H, W), -1, np.int8); n.seen = np.zeros((H, W)); n.lseen = np.full((H, W), np.nan)
        n.geom = (0.0, 0.0, RES, W, H)
        n.forget, n.lethal_forget, n.mode, n.merge = 0.0, lethal_forget, mode, "override"
        n.lethal_as, n.lethal_votes, n.judge_radius = 99, 2, 0.0
        n.dmem, n.drop_apply, n.drop_last, n.drop_far_cost = None, True, None, 89
        n.skirt = None; n.n_in = 0; n.win = None
        n.keep = None
        n.fobs = None; n.fobs_msg = None; n.frame = "map"
        n.get_logger = lambda: types.SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None)
        n.t = T0; n.now_s = lambda: n.t
        return n

    def grid(self, n, x0, y0, value, cells=(), known=()):
        """One local grid at (x0, y0): all `value`, the local cells `cells` (row, col) lethal (100), `known` free (0)."""
        a = np.full((LN, LN), value, np.int8)
        for r, c in known:
            a[r, c] = 0
        for r, c in cells:
            a[r, c] = 100
        info = types.SimpleNamespace(height=LN, width=LN, resolution=LRES,
                                     origin=types.SimpleNamespace(position=types.SimpleNamespace(x=x0, y=y0)))
        n.on_terrain(types.SimpleNamespace(data=a.ravel().tolist(), info=info))

    # the global cell (row 5, col 5) = x, y 0.5..0.6 = local cells (10..11, 10..11) of a grid at the origin
    BLOCK = ((10, 10), (10, 11), (11, 10), (11, 11))

    def test_lethal_is_forgotten_after_the_time_and_falls_back_to_the_prior(self):
        prior = np.full((H, W), -1, np.int8); prior[5, 5] = 40
        n = self.node(prior=prior)
        self.grid(n, 0.0, 0.0, 0, self.BLOCK)
        self.assertEqual(n.merged()[5, 5], 99)
        n.t = T0 + 29.0; self.assertEqual(n.merged()[5, 5], 99)
        n.t = T0 + 31.0; self.assertEqual(n.merged()[5, 5], 40)         # prior, not the old live value
        self.assertEqual(n.merged()[6, 6], 0)                     # free cells judged with it are kept

    def test_lethal_judged_again_restarts_the_clock(self):
        n = self.node()
        self.grid(n, 0.0, 0.0, 0, self.BLOCK)
        n.t = T0 + 20.0; self.grid(n, 0.0, 0.0, 0, self.BLOCK)
        n.t = T0 + 45.0; self.assertEqual(n.merged()[5, 5], 99)
        n.t = T0 + 51.0; self.assertEqual(n.merged()[5, 5], 0)         # /map free

    def test_free_after_lethal_clears_at_once_as_before(self):
        n = self.node()
        self.grid(n, 0.0, 0.0, 0, self.BLOCK)
        n.t = T0 + 2.0; self.grid(n, 0.0, 0.0, 0)
        self.assertEqual(n.merged()[5, 5], 0)
        n.t = T0 + 100.0; self.assertEqual(n.merged()[5, 5], 0)        # a free judgement is not forgotten (forget_s 0)

    def test_a_lone_speck_is_forgotten_too(self):
        n = self.node()
        self.grid(n, 0.0, 0.0, -1, self.BLOCK[:1], known=((0, 0),))   # one lethal sub-cell, the rest unknown: 89
        self.assertEqual(n.merged()[5, 5], 89)
        n.t = T0 + 31.0; self.assertEqual(n.merged()[5, 5], 0)

    def test_a_lethal_sub_cell_outvoted_by_free_ones_has_no_clock(self):
        n = self.node()
        self.grid(n, 0.0, 0.0, 0, self.BLOCK[:1])                 # one lethal sub-cell of four, three free: free
        self.assertEqual(n.merged()[5, 5], 0)
        self.assertTrue(np.isnan(n.lseen[5, 5]))

    def test_drop_memory_cells_are_kept(self):
        n = self.node()
        conf = np.zeros((H, W), bool); conf[5, 5] = True
        n.dmem = types.SimpleNamespace(confirmed=conf); n.drop_apply = False      # log mode: memory kept, not applied
        self.grid(n, 0.0, 0.0, 0, self.BLOCK + ((30, 30), (30, 31), (31, 30), (31, 31)))
        n.t = T0 + 31.0
        out = n.merged()
        self.assertEqual(out[5, 5], 99)                            # confirmed drop: the live lethal stays
        self.assertEqual(out[15, 15], 0)                           # the other lethal cell is forgotten

    def test_off_and_mode_max_never_forget(self):
        for kw in (dict(lethal_forget=0.0), dict(mode="max")):
            n = self.node(**kw)
            self.grid(n, 0.0, 0.0, 0, self.BLOCK)
            n.t = T0 + 1000.0
            self.assertEqual(n.merged()[5, 5], 99, kw)

    def test_lethal_before_the_clock_runs_is_kept(self):
        n = self.node()
        n.t = 0.0                                                  # sim time before /clock
        self.grid(n, 0.0, 0.0, 0, self.BLOCK)
        self.assertTrue(np.isnan(n.lseen[5, 5]))
        n.t = T0 + 1000.0; self.assertEqual(n.merged()[5, 5], 99)

    def test_a_cost_cell_with_one_lethal_sub_cell_has_no_clock(self):
        n = self.node()
        a_cells = self.BLOCK[:1]                                   # one lethal sub-cell, three at cost 95: cost 95
        self.grid(n, 0.0, 0.0, 95, a_cells)
        self.assertEqual(n.merged()[5, 5], 95)
        self.assertTrue(np.isnan(n.lseen[5, 5]))

    def test_registered_flight_and_its_margin_are_kept(self):
        n = self.node()
        n.keep = np.zeros((H, W), bool); n.keep[0:10, 0:10] = True
        self.grid(n, 0.0, 0.0, 0, self.BLOCK + ((30, 30), (30, 31), (31, 30), (31, 31)))
        n.t = T0 + 31.0
        out = n.merged()
        self.assertEqual(out[5, 5], 99)                            # inside keep: stays
        self.assertEqual(out[15, 15], 0)                           # outside: forgotten

    def test_keep_mask_is_the_flight_plus_the_margin_on_every_side(self):
        try:
            import matplotlib  # noqa: F401  (stairs_raster draws landings with matplotlib.path)
        except ImportError:
            self.skipTest("matplotlib not available")
        import sys
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
        from haechi_terrain import stairs_raster as sr
        # flight along +x from x = 2 to 3.8 (6 treads of 0.3), y from 1.4 to 2.6; grid 8 x 4 m at 0.1 m from (0, 0)
        f = dict(p0=[2.0, 2.0], axis=[1.0, 0.0], lat=[0.0, 1.0], s0=0.0, n=6, tread=0.3, l_lo=-0.6, l_hi=0.6)
        m = load_mod().flight_keep_mask(sr, [f], 0.0, 0.0, (40, 80), 0.1, 1.0)
        cell = lambda x, y: m[int(y / 0.1), int(x / 0.1)]           # noqa: E731
        self.assertTrue(cell(3.0, 2.0))                            # on the flight
        self.assertTrue(cell(3.0, 3.5) and cell(3.0, 0.5))         # 0.9 m beside either side edge
        self.assertFalse(cell(3.0, 3.75) or cell(3.0, 0.25))       # 1.15 m beside: outside
        self.assertTrue(cell(1.15, 2.0) and cell(4.65, 2.0))       # 0.85 m before the foot, after the head
        self.assertFalse(cell(0.85, 2.0) or cell(4.95, 2.0))

    # ---- obstacles on registered flights (docs/design.md 17.27)
    def obstacles(self, n, cells, x0=0.0, y0=0.0, frame="map", shape=(20, 20)):
        """One obstacle grid (0.05 m, lower-left corner x0, y0): the cells (row, col) are obstacles (100)."""
        a = np.zeros(shape, np.int8)
        for r, c in cells:
            a[r, c] = 100
        info = types.SimpleNamespace(height=shape[0], width=shape[1], resolution=LRES,
                                     origin=types.SimpleNamespace(position=types.SimpleNamespace(x=x0, y=y0)))
        n.on_flight_obstacles(types.SimpleNamespace(data=a.ravel().tolist(), info=info,
                                                    header=types.SimpleNamespace(frame_id=frame)))

    def test_obstacle_cells_land_on_the_map_cells_that_hold_them(self):
        a = np.zeros((20, 20), np.int8); a[10, 10] = a[10, 11] = 100; a[0, 0] = 49; a[19, 19] = 100
        m = load_mod().flight_obstacle_cells(a, 0.0, 0.0, LRES, 0.0, 0.0, RES, (H, W))
        self.assertEqual(sorted(zip(*np.nonzero(m))), [(5, 5), (9, 9)])     # 49 is not an obstacle
        m = load_mod().flight_obstacle_cells(a, -0.5, 3.4, LRES, 0.0, 0.0, RES, (H, W))
        self.assertEqual(sorted(zip(*np.nonzero(m))), [(39, 0)])             # (10, 10..11) -> row 39, col 0; the rest is off the map

    def test_obstacle_on_a_flight_is_a_wall_whatever_the_live_grid_says(self):
        n = self.node()
        self.grid(n, 0.0, 0.0, 8)                                  # the flight as the local grid writes it: stairs_cost
        self.obstacles(n, self.BLOCK)
        out = n.merged()
        self.assertEqual(out[5, 5], 100)
        self.assertEqual(out[6, 6], 8)
        self.assertTrue(np.array_equal(n.merged(np.s_[4:7, 4:7]), out[4:7, 4:7]))

    def test_obstacle_gone_takes_its_lethal_live_value_with_it(self):
        n = self.node()
        self.grid(n, 0.0, 0.0, 8, self.BLOCK)                      # the local grid wrote the obstacle cells lethal
        self.obstacles(n, self.BLOCK)
        self.assertEqual(n.merged()[5, 5], 100)
        self.obstacles(n, ())                                      # seen clear (or held long enough): the mark ends
        self.assertEqual(n.terr[5, 5], -1)                         # ... also beyond judge_radius, where nothing rewrites it
        self.assertEqual(n.merged()[5, 5], 0)                      # prior > /map again (here: the free map)
        self.assertEqual(n.merged()[6, 6], 8)

    def test_obstacles_in_another_frame_or_before_the_map_change_nothing(self):
        n = self.node()
        self.obstacles(n, self.BLOCK, frame="odom")
        self.assertIsNone(n.fobs)
        n.map, held = None, n.map
        self.obstacles(n, self.BLOCK)                              # kept for the map that arrives later
        self.assertIsNone(n.fobs)
        self.assertIsNotNone(n.fobs_msg)
        n.map = held
        n.on_flight_obstacles(n.fobs_msg)
        self.assertEqual(n.merged()[5, 5], 100)

    def test_window_unknown_clears_the_clock(self):
        n = self.node()
        self.grid(n, 0.0, 0.0, 0, self.BLOCK)
        n.t = T0 + 5.0; self.grid(n, 0.0, 0.0, -1, known=((0, 0),))     # the window now says unknown there: memory dropped
        self.assertTrue(np.isnan(n.lseen[5, 5]))
        self.assertEqual(n.merged()[5, 5], 0)

    def test_window_update_equals_full_grid_with_forgetting(self):
        rng = np.random.default_rng(5)
        n = self.node()
        n.map = rng.choice(np.array([-1, 0, 100], np.int8), (H, W))
        n.prior = rng.choice(np.array([-1, 30, 89], np.int8), (H, W))
        n.terr = rng.choice(np.array([-1, 0, 40, 99], np.int8), (H, W))
        n.lseen = np.where(n.terr == 99, T0 + rng.choice(np.array([1.0, 50.0]), (H, W)), np.nan)
        n.t = T0 + 60.0
        full = n.merged()
        for r0, r1, c0, c1 in ((0, H, 0, W), (3, 17, 20, 35), (39, 40, 0, 1)):
            self.assertTrue(np.array_equal(n.merged(np.s_[r0:r1, c0:c1]), full[r0:r1, c0:c1]))
        old = (n.lseen == T0 + 1.0) & (n.map < 99)
        self.assertFalse((full[old] == 99).any())                  # 59 s old: forgotten (map walls stay walls)


if __name__ == "__main__":
    unittest.main()
