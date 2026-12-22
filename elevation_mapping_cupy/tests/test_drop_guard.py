#!/usr/bin/env python3
"""Drop guard memory (haechi_terrain/drop_memory.py) and stairs lane (stairs_raster.flight_footprints): docs/design.md
section 11. numpy only, no GPU, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v

Every test point is a drop-grid cell centre (an odd multiple of 0.025 m) and no stamp sits on a window or forget_s
boundary, so float rounding cannot decide a result.
"""
import math
import os
import sys
import unittest

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain.drop_memory import DropMemory, far_live_drops  # noqa: E402

try:
    import matplotlib  # noqa: F401  (stairs_raster draws landings with matplotlib.path)
    HAVE_MPL = True
except ImportError:
    HAVE_MPL = False

RES = 0.05                                                         # drop grid resolution (terrain_grid_node)
N = 200                                                            # 10 m local window
MAP = dict(ox=-20.0, oy=-20.0, res=0.05, width=800, height=800)    # 40 m /map at the drop grid's resolution
P = (1.025, 0.025)                                                 # 1 m ahead of the robot (window centre 0, 0)
Q = (-1.025, 0.525)


def grid(drop=(), level=(), lane=()):
    """Drop grid around (0, 0): int8 N x N (row = y), the given cell centres set to 100 / 0 / 50, -1 elsewhere."""
    g = np.full((N, N), -1, np.int8)
    gox = goy = -0.5 * N * RES
    for pts, v in ((drop, 100), (level, 0), (lane, 50)):
        for x, y in pts:
            g[int(round((y - goy) / RES - 0.5)), int(round((x - gox) / RES - 0.5))] = v
    return g, gox, goy


def feed(mem, t, z=0.0, **cells):
    g, gox, goy = grid(**cells)
    return mem.update(g, gox, goy, RES, z, t)


def cell(mem, x, y):
    return int(math.floor((y - mem.oy) / mem.res)), int(math.floor((x - mem.ox) / mem.res))


def confirmed(mem, x=P[0], y=P[1]):
    return bool(mem.confirmed[cell(mem, x, y)])


def votes(mem, x=P[0], y=P[1]):
    return int(mem.votes[cell(mem, x, y)])


class Normal(unittest.TestCase):
    def setUp(self):
        self.mem = DropMemory(**MAP)

    def confirm_p(self):
        for k in range(5):
            feed(self.mem, 0.1 * k, drop=[P])
        self.assertTrue(confirmed(self.mem))

    def test_five_votes_in_window_confirm_four_do_not(self):
        for k in range(4):
            r = feed(self.mem, 0.4 * k, drop=[P])                  # 0 .. 1.2 s
        self.assertEqual(r["drop"], 1)
        self.assertFalse(confirmed(self.mem))
        r = feed(self.mem, 1.6, drop=[P])                          # 5th vote, 1.6 s after the first
        self.assertTrue(confirmed(self.mem))
        self.assertEqual(r["confirmed_new"], 1)

    def test_five_level_frames_release_four_do_not(self):
        self.confirm_p()
        for k in range(4):
            feed(self.mem, 1.0 + 0.1 * k, level=[P])
        self.assertTrue(confirmed(self.mem))
        self.assertEqual(votes(self.mem), 0)
        r = feed(self.mem, 1.4, level=[P])
        self.assertFalse(confirmed(self.mem))
        self.assertEqual(r["released"], 1)

    def test_drop_evidence_restarts_the_release_count(self):
        self.confirm_p()
        for k in range(4):
            feed(self.mem, 1.0 + 0.1 * k, level=[P])
        feed(self.mem, 1.4, drop=[P])
        for k in range(4):
            feed(self.mem, 1.5 + 0.1 * k, level=[P])
        self.assertTrue(confirmed(self.mem))                       # 4 level frames since the drop
        feed(self.mem, 1.9, level=[P])
        self.assertFalse(confirmed(self.mem))

    def test_crop_values_and_origin(self):
        self.confirm_p()
        feed(self.mem, 0.5, drop=[Q])                              # one vote: candidate
        a, x0, y0 = self.mem.crop(0.0, 0.0, 10.5)
        self.assertEqual(a.dtype, np.int8)
        for o, org in ((x0, MAP["ox"]), (y0, MAP["oy"])):          # on the map's cell lines, covering the 10.5 m square
            k = (o - org) / MAP["res"]
            self.assertAlmostEqual(k, round(k), places=6)
        self.assertLessEqual(x0, -5.25 + 1e-9)
        self.assertLessEqual(y0, -5.25 + 1e-9)
        self.assertGreaterEqual(x0 + a.shape[1] * MAP["res"], 5.25 - 1e-9)
        self.assertGreaterEqual(y0 + a.shape[0] * MAP["res"], 5.25 - 1e-9)
        at = lambda x, y: a[int(math.floor((y - y0) / MAP["res"])), int(math.floor((x - x0) / MAP["res"]))]  # noqa: E731
        self.assertEqual(at(*P), 100)
        self.assertEqual(at(*Q), 30)
        self.assertEqual(int((a == 100).sum()), 1)
        self.assertEqual(int((a == 30).sum()), 1)
        self.assertEqual(int((a == -1).sum()), a.size - 2)
        # cut at the map border: a square around (-19, -19) starts at the map origin and holds only 6.25 m of it
        b, bx, by = self.mem.crop(-19.0, -19.0, 10.5)
        self.assertEqual((bx, by), (MAP["ox"], MAP["oy"]))
        for side in b.shape:
            self.assertTrue(6.25 - 1e-9 <= side * MAP["res"] <= 6.25 + MAP["res"] + 1e-9)
        self.assertTrue((b == -1).all())
        # a square entirely off the map: nothing
        self.assertEqual(self.mem.crop(100.0, 100.0, 10.5)[0].size, 0)

    def test_reset(self):
        self.confirm_p()
        feed(self.mem, 0.5, drop=[Q])
        self.mem.reset()
        self.assertFalse(self.mem.confirmed.any())
        self.assertFalse(self.mem.votes.any())
        self.assertTrue((self.mem.crop(0.0, 0.0, 10.5)[0] == -1).all())


class Boundary(unittest.TestCase):
    def test_five_votes_spread_over_2_4_s_do_not_confirm(self):
        mem = DropMemory(**MAP)
        for k in range(5):
            feed(mem, 0.6 * k, drop=[P])                           # 0, 0.6 .. 2.4 s: the window restarts at 2.4 s
        self.assertFalse(confirmed(mem))
        self.assertEqual(votes(mem), 1)

    def test_outside_judge_radius_is_ignored(self):
        mem = DropMemory(**MAP)
        far, near = (4.525, 0.025), (3.475, 0.025)                 # 4.53 m / 3.48 m from the window centre
        for k in range(5):
            feed(mem, 0.1 * k, drop=[far, near])
        self.assertFalse(confirmed(mem, *far))
        self.assertEqual(votes(mem, *far), 0)
        self.assertTrue(confirmed(mem, *near))

    def test_far_live_drops_are_beyond_the_radius_only(self):
        """What the global grid turns from a wall into a cost: live drop cells (100, and 50 in a lane) farther than the
        radius from the drop grid's centre. Level cells, cells within the radius and points off the grid are not."""
        near, far, lane, level = (1.525, 0.025), (2.525, 0.025), (0.025, -3.025), (3.025, 1.025)
        g, gox, goy = grid(drop=[near, far], lane=[lane], level=[level])
        pts = np.array([near, far, lane, level, (2.475, 0.025), (30.0, 0.0)])
        got = far_live_drops(pts[:, 0], pts[:, 1], g, gox, goy, RES, 2.0)
        self.assertEqual(got.tolist(), [False, True, True, False, False, False])
        self.assertFalse(far_live_drops(pts[:, 0], pts[:, 1], g, gox, goy, RES, 0.0).any())      # radius off
        # a drop grid whose origin sits a cell further (the window of another frame): cells are looked up by position
        got = far_live_drops(pts[:, 0] + RES, pts[:, 1], g, gox + RES, goy, RES, 2.0)
        self.assertEqual(got.tolist(), [False, True, True, False, False, False])
        self.assertFalse(far_live_drops(pts[:, 0], pts[:, 1], g, gox + RES, goy, RES, 2.0).any())

    def test_one_drop_subcell_of_a_coarse_map_cell_is_evidence(self):
        mem = DropMemory(ox=-20.0, oy=-20.0, res=0.10, width=400, height=400)
        subs = [(1.025, 0.025), (1.075, 0.025), (1.025, 0.075), (1.075, 0.075)]   # the 4 sub-cells of one 0.10 m cell
        for k in range(5):
            r = feed(mem, 0.1 * k, drop=subs[:1], level=subs[1:])
        self.assertEqual((r["drop"], r["level"]), (1, 0))
        self.assertTrue(confirmed(mem, 1.05, 0.05))

    def test_flicker_never_confirms(self):
        mem = DropMemory(**MAP)
        for k in range(20):                                        # drop / level alternating at 10 Hz
            feed(mem, 0.1 * k, **({"drop": [P]} if k % 2 == 0 else {"level": [P]}))
        self.assertFalse(confirmed(mem))


class Abnormal(unittest.TestCase):
    def test_lane_value_does_not_vote(self):
        mem = DropMemory(**MAP)
        for k in range(10):
            r = feed(mem, 0.1 * k, lane=[P])
        self.assertEqual((r["drop"], r["level"]), (0, 0))
        self.assertEqual(votes(mem), 0)
        self.assertFalse(confirmed(mem))

    def test_one_stamp_from_the_past_is_ignored(self):
        mem = DropMemory(**MAP)
        for k in range(5):
            feed(mem, 100.0 + 0.1 * k, drop=[P])
        self.assertTrue(confirmed(mem))
        r = feed(mem, 50.0, level=[P])                             # one wrong stamp: neither a reset nor a vote
        self.assertTrue(r["skipped"]); self.assertFalse(r["cleared"])
        self.assertTrue(confirmed(mem))
        r = feed(mem, 100.6, level=[P])                            # the clock goes on as before
        self.assertFalse(r["skipped"])

    def test_stamps_staying_in_the_past_restart_the_clock_and_keep_the_walls(self):
        mem = DropMemory(**MAP)
        for k in range(5):
            feed(mem, 100.0 + 0.1 * k, drop=[P])
        feed(mem, 100.5, drop=[Q]); feed(mem, 100.6, drop=[Q])     # a candidate, not confirmed
        rs = [feed(mem, 50.0 + 0.1 * k) for k in range(10)]        # bag loop / sim reset
        self.assertTrue(all(r["skipped"] for r in rs[:9])); self.assertTrue(rs[9]["cleared"])
        self.assertTrue(confirmed(mem))                            # the wall stays
        self.assertEqual(int(mem.votes.sum()), 0)                  # the candidate's votes are gone
        for k in range(5):                                         # the clock restarted: votes count as usual
            feed(mem, 51.0 + 0.1 * k, drop=[Q])
        self.assertTrue(confirmed(mem, *Q))

    def test_a_future_stamp_does_not_stop_the_memory_for_good(self):
        mem = DropMemory(**MAP)
        feed(mem, 100.0)
        feed(mem, 5000.0)                                          # one stamp from the future
        rs = [feed(mem, 100.1 + 0.1 * k, drop=[P]) for k in range(16)]
        self.assertTrue(rs[0]["skipped"])
        self.assertTrue(confirmed(mem))                            # after back_frames grids the clock follows the stamps again

    def test_same_stamp_does_not_vote_twice(self):
        mem = DropMemory(**MAP)
        for _ in range(8):                                         # the mapper re-sending one map state (sensor stalled)
            r = feed(mem, 100.0, drop=[P])
        self.assertTrue(r["skipped"])
        self.assertEqual(votes(mem), 1)
        self.assertFalse(confirmed(mem))

    def test_nan_z_skips_the_jump_check(self):
        mem = DropMemory(**MAP)
        feed(mem, 0.0, z=0.0, drop=[P])
        for k in range(1, 5):
            r = feed(mem, 0.1 * k, z=float("nan"), drop=[P])
            self.assertFalse(r["jump"])
            self.assertTrue(math.isnan(r["dz"]))
        self.assertTrue(confirmed(mem))

    def test_epoch_stamps_keep_the_window(self):
        t0 = 1.7e9 + 0.123                                         # float32 of this resolves 128 s
        mem = DropMemory(**MAP)
        for k in range(5):
            feed(mem, t0 + 0.4 * k, drop=[P])                      # 1.6 s: confirms
        self.assertTrue(confirmed(mem))
        mem = DropMemory(**MAP)
        for k in range(5):
            feed(mem, t0 + 0.6 * k, drop=[P])                      # 2.4 s: never
        self.assertFalse(confirmed(mem))


class Timeout(unittest.TestCase):
    def test_forget_s_releases_without_evidence(self):
        mem = DropMemory(forget_s=5.0, **MAP)
        for k in range(5):
            feed(mem, 0.1 * k, drop=[P])                           # last drop evidence at 0.4 s
        self.assertTrue(confirmed(mem))
        released_at = None
        for k in range(14):                                        # empty grids every 0.5 s, 0.65 .. 7.15 s (none at 5.4)
            t = 0.65 + 0.5 * k
            if feed(mem, t)["released"] and released_at is None:
                released_at = t
        self.assertIsNotNone(released_at)
        self.assertGreater(released_at, 0.4 + 5.0)
        self.assertLessEqual(released_at, 0.4 + 5.0 + 1.5)        # swept once per second
        self.assertFalse(confirmed(mem))

    def test_message_gap_is_not_a_jump(self):
        mem = DropMemory(**MAP)
        feed(mem, 0.0, z=0.0)
        r = feed(mem, 3.0, z=0.02, drop=[P])                       # 3 s without grids, 0.02 m z drift
        self.assertFalse(r["jump"])
        self.assertFalse(r["frozen"])
        self.assertAlmostEqual(r["dt"], 3.0)
        self.assertEqual(votes(mem), 1)


class EStop(unittest.TestCase):
    def test_z_jump_holds_confirmations_for_jump_hold_s(self):
        mem = DropMemory(**MAP)
        feed(mem, 0.0, z=0.0, drop=[P])
        feed(mem, 0.1, z=0.0, drop=[P])
        r = feed(mem, 0.2, z=0.3, drop=[P])                        # 0.3 m in 0.1 s: a pose correction
        self.assertTrue(r["jump"])
        self.assertTrue(r["frozen"])
        self.assertEqual(votes(mem), 0)
        for k in range(1, 50):                                     # 0.4 .. 10.0 s, a drop every frame: held
            r = feed(mem, 0.2 + 0.2 * k, z=0.3, drop=[P])
            self.assertTrue(r["frozen"])
        self.assertFalse(confirmed(mem))
        for k in range(5):                                         # the hold ended at 10.2 s: confirms again
            r = feed(mem, 10.4 + 0.2 * k, z=0.3, drop=[P])
        self.assertFalse(r["frozen"])
        self.assertTrue(confirmed(mem))

    def test_stair_descent_is_not_a_jump(self):
        mem = DropMemory(**MAP)
        for k in range(4):                                         # 0.17 m per 0.5 s = 0.34 m/s
            r = feed(mem, 0.5 * k, z=-0.17 * k, drop=[P])
            self.assertFalse(r["jump"])
            self.assertFalse(r["frozen"])
        self.assertEqual(votes(mem), 4)


@unittest.skipUnless(HAVE_MPL, "stairs_raster needs matplotlib")
class Lane(unittest.TestCase):
    # one flight along +x at y = 2: s = x - 1, l = y - 2; s0 0.5, last riser + 0.20 = s_end 1.6, width 1.0 m
    FLIGHT = dict(p0=[1.0, 2.0], axis=[1.0, 0.0], lat=[0.0, 1.0], s0=0.5, n=4, tread=0.30, rise=0.17, z_bot=0.0,
                  z_top=0.68, l_lo=-0.5, l_hi=0.5)

    def test_footprint_is_full_width_plus_flight_margin_and_raster_is_unchanged(self):
        from haechi_terrain.stairs_raster import flight_footprints, rasterise
        f = dict(self.FLIGHT)
        grid, x0, y0, _, _ = rasterise([f], [], 0.05)
        lane = flight_footprints([f], x0, y0, grid.shape, 0.05)
        H, W = grid.shape
        X = x0 + (np.arange(W) + 0.5) * 0.05
        Y = y0 + (np.arange(H) + 0.5) * 0.05
        self.assertEqual(lane.dtype, bool)
        self.assertEqual(lane.shape, grid.shape)
        # s in [0.5 - 0.3, 1.6 + 0.3] -> x in [1.2, 2.9]; l in [l_lo, l_hi] -> y in [1.5, 2.5]
        want = ((Y >= 1.5) & (Y <= 2.5))[:, None] & ((X >= 1.2) & (X <= 2.9))[None, :]
        self.assertTrue((lane == want).all())
        self.assertEqual(int(lane.sum()), 20 * 34)
        # the raster as before: end_margin 1.0 m along the axis (x 0.5 .. 3.6), lateral_margin 0.25 m inside the width
        # (y 1.75 .. 2.25), and computing the lane does not change it
        core = ((Y >= 1.75) & (Y <= 2.25))[:, None] & ((X >= 0.5) & (X <= 3.6))[None, :]
        self.assertTrue(((grid == 100) == core).all())
        self.assertTrue((grid[~core] == 0).all())
        self.assertTrue((rasterise([f], [], 0.05)[0] == grid).all())
        self.assertEqual(f, self.FLIGHT)

    def test_lane_width_and_foot_margin(self):
        """What the publisher sends: the fitted width less the inset, 1.0 m past the foot, flight_margin past the top; a
        trajectory-only flight is cut to +-0.41 m around its centre line."""
        from haechi_terrain.stairs_raster import flight_footprints, rasterise
        f = dict(self.FLIGHT)
        grid, x0, y0, _, _ = rasterise([f], [], 0.05)
        H, W = grid.shape
        X = x0 + (np.arange(W) + 0.5) * 0.05
        Y = y0 + (np.arange(H) + 0.5) * 0.05
        lane = flight_footprints([f], x0, y0, grid.shape, 0.05, 0.3, 0.05, 1.0, 0.41)
        # s in [0.5 - 1.0, 1.6 + 0.3] -> x in [0.5, 2.9]; l in [l_lo + 0.05, l_hi - 0.05] -> y in [1.55, 2.45]
        want = ((Y >= 1.55) & (Y <= 2.45))[:, None] & ((X >= 0.5) & (X <= 2.9))[None, :]
        self.assertTrue((lane == want).all())
        self.assertTrue((lane | ~(grid == 100))[:, (X >= 0.5) & (X <= 2.9)].all())     # the prior's strip is inside the lane
        traj = dict(f, source="trajectory")                        # width unknown: +-0.41 m around the walked line (y 2.0)
        lane = flight_footprints([traj], x0, y0, grid.shape, 0.05, 0.3, 0.05, 1.0, 0.41)
        want = ((Y >= 1.59) & (Y <= 2.41))[:, None] & ((X >= 0.5) & (X <= 2.9))[None, :]
        self.assertTrue((lane == want).all())
        wide = dict(f, source="trajectory", l_lo=-0.2, l_hi=0.2)   # already narrower than the cap: the inset only
        lane = flight_footprints([wide], x0, y0, grid.shape, 0.05, 0.3, 0.05, 1.0, 0.41)
        self.assertEqual(int(lane.any(axis=1).sum()), 6)           # 0.30 m wide




class GlobalGridWindow(unittest.TestCase):
    """terrain_global_node.merged(): a slice of the grid carries exactly the cells of the full grid (docs/design.md 16.4;
    the window update that published such slices was removed, 18)."""

    def test_window_equals_full_grid(self):
        import importlib.util
        try:
            import rclpy  # noqa: F401
        except ImportError:
            self.skipTest("rclpy not available")
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "terrain_global_node.py")
        spec = importlib.util.spec_from_file_location("terrain_global_node", path)
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
        cls = [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, "merged")][0]
        rng = np.random.default_rng(3)
        H, W = 40, 60
        for merge in ("override", "max"):
            for forget in (0.0, 5.0):
                n = cls.__new__(cls)                         # the merge only: no node, no ROS
                n.map = rng.choice(np.array([-1, 0, 100], np.int8), (H, W))
                n.prior = rng.choice(np.array([-1, 30, 89], np.int8), (H, W))
                n.terr = rng.choice(np.array([-1, 0, 40, 99], np.int8), (H, W))
                n.seen = rng.choice(np.array([0.0, 1.0, 9.0]), (H, W))
                n.forget, n.lethal_as, n.merge, n.drop_apply = forget, 99, merge, True
                n.lethal_forget, n.mode, n.keep = forget, "last", (rng.random((H, W)) < 0.1 if forget else None)
                n.lseen = np.where(n.terr == 99, n.seen, np.nan)
                n.now_s = lambda: 10.0
                n.dmem = type("M", (), {"confirmed": rng.random((H, W)) < 0.05})()
                n.skirt = np.where(rng.random((H, W)) < 0.1, 89, 0).astype(np.int8)
                n.fobs = rng.random((H, W)) < 0.03           # obstacles on registered flights: a wall too
                full = n.merged()
                self.assertEqual(full.shape, (H, W))
                self.assertTrue((full[n.dmem.confirmed] == 100).all())
                self.assertTrue((full[n.fobs] == 100).all())
                self.assertTrue((full[n.skirt > 0] >= 89).all())
                for r0, r1, c0, c1 in ((0, H, 0, W), (3, 17, 20, 55), (39, 40, 0, 1)):
                    self.assertTrue(np.array_equal(n.merged(np.s_[r0:r1, c0:c1]), full[r0:r1, c0:c1]))



class FlightSkirt(unittest.TestCase):
    """stairs_raster.flight_skirt: strips outside the registered width, foot to head, stopped by a wall (design.md 16.4)."""

    def test_strip_geometry_and_wall(self):
        from haechi_terrain import stairs_raster as sr
        f = dict(p0=[2.0, 3.0], axis=[1.0, 0.0], lat=[0.0, 1.0], s0=0.0, n=6, tread=0.3, l_lo=-0.6, l_hi=0.6)
        res, H, W = 0.05, 120, 160
        yy, xx = np.mgrid[0:H, 0:W]; X = (xx + 0.5) * res; Y = (yy + 0.5) * res
        c = sr.flight_skirt([f], 0.0, 0.0, (H, W), res, 0.6)
        s, l = X - 2.0, Y - 3.0; m = c == 89; on = (s >= -0.5) & (s <= sr.s_end(f))
        self.assertTrue((c[~on] == 0).all() and (c[np.abs(l) > 0.6 + 0.15 + 0.6 + 1e-9] == 0).all())   # foot - 0.5 m .. head line
        self.assertTrue(m[on & (np.abs(l) > 0.80) & (np.abs(l) < 1.30)].all())    # the strips, both sides
        self.assertTrue((c[on & (np.abs(l) < 0.6 - 0.41)] == 0).all())           # free while the body keeps 0.10 m off the edge
        mid = c[on & (l > 0.40) & (l < 0.50)]; self.assertTrue((mid > 20).all() and (mid < 60).all())   # rising toward the strip
        wide = dict(f, l_lo=-1.2, l_hi=1.2)                                       # a wide flight: no pull to its centre
        cw2 = sr.flight_skirt([wide], 0.0, 0.0, (H, W), res, 0.6)
        self.assertTrue((cw2[on & (np.abs(l) < 1.2 - 0.41)] == 0).all())
        tr = dict(f, source="trajectory")                                         # width unknown: free near the walked line only
        ct = sr.flight_skirt([tr], 0.0, 0.0, (H, W), res, 0.6)
        self.assertTrue((ct[on & (np.abs(l) < 0.10)] == 0).all() and (ct[on & (np.abs(l) > 0.15) & (np.abs(l) < 0.6)] > 0).all())
        self.assertTrue((np.diff(c[60, 40:55].astype(int)) == 0).all())           # constant along the flight
        wall = (l > 0.95) & (l < 1.05)                                            # a wall 0.4 m beside the upper edge
        cw = sr.flight_skirt([f], 0.0, 0.0, (H, W), res, 0.6, occupied=wall)
        self.assertTrue((cw[l > 1.10] == 0).all())                                # nothing behind the wall
        self.assertTrue((cw[on & (l > 0.80) & (l < 0.90)] == 89).all())           # the strip up to the wall stays
        self.assertTrue(np.array_equal(cw[l < 0], c[l < 0]))                      # the other side is untouched


if __name__ == "__main__":
    unittest.main()
