#!/usr/bin/env python3
"""Gentle ramps, the second pass of the stairs fit (haechi_terrain/gentle.py): docs/design.md 17.8 and 17.12. numpy +
scipy, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v
  HAECHI_DS1027_RECORD=<ds1027 1F stairs_record.npz> python3 -m unittest tests.test_stairs_fit_gentle -v   (+ real record)

Synthetic walks along +x, foot height z(s) piecewise linear, sampled every 1/128 m: the arc length is exact in binary,
so find_flights' +-0.4 m slope window is exactly 51 samples back and 52 ahead (0.398 / 0.406 m) and no float rounding
decides a label. Slopes are dz/ds: 0.20 is the first pass's threshold (11.3 deg), 0.07 the gentle one (4.0 deg; it was
0.15 = 8.5 deg until 2026-12-12, docs/design.md 17.18).
"""
import math
import os
import sys
import unittest

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    from haechi_terrain import gentle  # noqa: E402
    from haechi_terrain import stairs_fit as sf  # noqa: E402
    HAVE_SCIPY = True
except ImportError:          # stairs_fit needs scipy
    HAVE_SCIPY = False

H = 1.0 / 128.0              # sample spacing [m]
SENSOR_HEIGHT = 0.74


def walk(segments):
    """[(length [m], dz/ds)] from z = 0 at s = 0 -> (t [s] at 0.5 m/s, foot (N, 3)), sampled every H along +x."""
    xs, zs = [0.0], [0.0]
    for length, k in segments:
        xs.append(xs[-1] + length)
        zs.append(zs[-1] + k * length)
    n = int(math.floor(xs[-1] / H)) + 1
    s = np.arange(n) * H
    return s / 0.5, np.c_[s, np.zeros(n), np.interp(s, xs, zs)], (xs, zs)


def cfg(**kw):
    c = dict(ramps=True, gentle_pass=True, sensor_height=SENSOR_HEIGHT)
    c.update(gentle.DEFAULTS)
    c.update(kw)
    return sf.cfg(**c)


def second_pass(segments, log=None, **kw):
    """(gentle traversals, first-pass traversals) of a synthetic walk."""
    c = cfg(**kw)
    t, foot, _ = walk(segments)
    first = sf.find_flights(t, foot, c.min_slope, c.min_run)[0]
    return gentle.gentle_traversals(t, foot, first, c, log), first


def deg(a):
    return math.tan(math.radians(a))


@unittest.skipUnless(HAVE_SCIPY, "scipy missing")
class Normal(unittest.TestCase):
    def test_ten_degree_ramp_registered(self):
        """Floor, 10 deg ramp up 0.5 m, floor: one flight, kind ramp, detect gentle, a staircase of its own."""
        k = deg(10.0)
        t, foot, (xs, zs) = walk([(3.0, 0.0), (0.5 / k, k), (3.0, 0.0)])
        rng = np.random.default_rng(1)
        n = int(1600 * xs[-1] * 2.0)                                  # ~4 points per 5 cm column, 2 m wide
        x = rng.uniform(0.0, xs[-1], n)
        pts = np.c_[x, rng.uniform(-1.0, 1.0, n), np.interp(x, xs, zs)]
        lidar = foot + [0.0, 0.0, SENSOR_HEIGHT]
        logs = []
        fits, scs, info = sf.fit_run(t, lidar, pts, cfg(), log=logs.append)
        self.assertEqual(len(fits), 1, "\n".join(logs))
        f = fits[0]
        self.assertEqual((f["kind"], f["detect"]), ("ramp", "gentle"))
        self.assertAlmostEqual(f["slope_deg"], 10.0, delta=0.5)
        self.assertAlmostEqual(f["z_bot"], 0.0, delta=0.05)
        self.assertAlmostEqual(f["z_top"], 0.5, delta=0.05)
        self.assertEqual(len(f["traversals"]), 1)
        self.assertEqual([sc["flights"] for sc in scs], [[1]])
        self.assertEqual((info["gentle"], info["ramps"], info["traversals"]), (1, 1, 0))
        # without the second pass the first pass sees nothing there (10 deg < 11.3 deg)
        fits, scs, info = sf.fit_run(t, lidar, pts, cfg(gentle_pass=False), log=logs.append)
        self.assertEqual((fits, scs), ([], []))

    def test_access_ramp_registered(self):
        """Floor, 1:12 access ramp (4.76 deg) up 0.5 m with 1 cm height noise in the points, floor: one gentle ramp."""
        k = 1.0 / 12.0
        t, foot, (xs, zs) = walk([(3.0, 0.0), (0.5 / k, k), (3.0, 0.0)])
        rng = np.random.default_rng(2)
        n = int(1600 * xs[-1] * 2.0)
        x = rng.uniform(0.0, xs[-1], n)
        pts = np.c_[x, rng.uniform(-1.0, 1.0, n), np.interp(x, xs, zs) + rng.normal(0.0, 0.01, n)]
        logs = []
        fits, scs, info = sf.fit_run(t, foot + [0.0, 0.0, SENSOR_HEIGHT], pts, cfg(), log=logs.append)
        self.assertEqual(len(fits), 1, "\n".join(logs))
        f = fits[0]
        self.assertEqual((f["kind"], f["detect"]), ("ramp", "gentle"))
        self.assertAlmostEqual(f["slope_deg"], 4.76, delta=0.3)
        self.assertAlmostEqual(f["run"], 6.0, delta=0.3)
        self.assertAlmostEqual(f["z_top"] - f["z_bot"], 0.5, delta=0.05)


@unittest.skipUnless(HAVE_SCIPY, "scipy missing")
class Boundary(unittest.TestCase):
    def test_slope(self):
        """4 m ramps between floors: 3.9 deg (windowed slope 0.068) -> none, 4.1 deg (0.072) -> one; with the threshold
        the pass had until 2026-12-12 (0.15): 8.5 deg (0.149) -> none, 8.7 deg (0.153) -> one."""
        for a, n in ((3.9, 0), (4.1, 1)):
            g, first = second_pass([(3.0, 0.0), (4.0, deg(a)), (3.0, 0.0)])
            self.assertEqual((len(g), len(first)), (n, 0), msg=a)
        for a, n in ((8.5, 0), (8.7, 1)):
            g, first = second_pass([(3.0, 0.0), (4.0, deg(a)), (3.0, 0.0)], gentle_min_slope=0.15)
            self.assertEqual((len(g), len(first)), (n, 0), msg=a)

    def test_handover_to_the_first_pass(self):
        """Around the first pass's 0.20: 11.0 deg (0.194) is the second pass's, 11.6 deg (0.205) the first pass's, and
        neither is registered twice."""
        for a, n_g, n_f in ((11.0, 1, 0), (11.6, 0, 1)):
            g, first = second_pass([(3.0, 0.0), (3.0, deg(a)), (3.0, 0.0)])
            self.assertEqual((len(g), len(first)), (n_g, n_f), msg=a)

    def test_level_difference(self):
        """A 0.10 ramp between two floors 0.19 m apart -> none, 0.21 m -> one (gentle_min_rise 0.20). And the levels are
        the floors, not the ends of the candidate: floor 0.0, up at 0.19 to 0.32, down at 0.14 (under a metre, no
        candidate of its own) to 0.19 / 0.21, floor: 0.19 -> none, 0.21 -> one."""
        for z_b, n in ((0.19, 0), (0.21, 1)):
            g, first = second_pass([(3.0, 0.0), (z_b / 0.10, 0.10), (3.0, 0.0)])
            self.assertEqual((len(g), len(first)), (n, 0), msg=z_b)
            drop = 0.32 - z_b
            g, first = second_pass([(3.0, 0.0), (0.32 / 0.19, 0.19), (drop / 0.14, -0.14), (3.0, 0.0)])
            self.assertEqual((len(g), len(first)), (n, 0), msg=z_b)
            if n:
                self.assertAlmostEqual(g[0]["z_a"], 0.0, places=6)
                self.assertAlmostEqual(g[0]["z_b"], z_b, places=6)


@unittest.skipUnless(HAVE_SCIPY, "scipy missing")
class Invalid(unittest.TestCase):
    def test_noisy_floor(self):
        """30 m of floor with sigma 0.02 m height noise (0.05 m samples): no candidate at all."""
        rng = np.random.default_rng(7)
        s = np.arange(601) * 0.05
        foot = np.c_[s, np.zeros(len(s)), rng.normal(0.0, 0.02, len(s))]
        c = cfg()
        self.assertEqual(gentle.gentle_candidates(s / 0.5, foot, c)[0], [])
        self.assertEqual(gentle.gentle_traversals(s / 0.5, foot, [], c), [])

    def test_drifting_floor(self):
        """Height drift of the localisation on a level floor is not a ramp. 20 m rising 0.5 m (0.025): no candidate.
        A 0.25 m jump spread over 2 m (0.125) between two floors is a candidate with two levels, and only the recorded
        points decide: a level floor under it has no plane along the walk (not registered); and a walk that never
        settles (0.06 before and after, steeper than a level's 0.05) has no levels."""
        self.assertEqual(second_pass([(3.0, 0.0), (20.0, 0.025), (3.0, 0.0)])[0], [])
        self.assertEqual(second_pass([(3.0, 0.06), (2.0, 0.125), (3.0, 0.06)])[0], [])
        segs = [(4.0, 0.0), (2.0, 0.125), (4.0, 0.0)]
        self.assertEqual(len(second_pass(segs)[0]), 1)
        t, foot, (xs, zs) = walk(segs)
        rng = np.random.default_rng(3)
        n = int(1600 * xs[-1] * 2.0)
        pts = np.c_[rng.uniform(0.0, xs[-1], n), rng.uniform(-1.0, 1.0, n), rng.normal(0.0, 0.01, n)]   # the real floor: level
        logs = []
        fits, _, info = sf.fit_run(t, foot + [0.0, 0.0, SENSOR_HEIGHT], pts, cfg(), log=logs.append)
        self.assertEqual(fits, [], "\n".join(logs))
        self.assertTrue(any("not a ramp lane" in m for m in logs), "\n".join(logs))

    def test_slope_next_to_stairs(self):
        """Stairs (0.6) up, 0.2 m of level, 10 deg down: the 10 deg stretch is a candidate, but within 0.5 m of the
        first-pass stretch, so it stays the first pass's (none registered)."""
        logs = []
        segs = [(3.0, 0.0), (1.5, 0.6), (0.2, 0.0), (2.5, -deg(10.0)), (3.0, 0.0)]
        g, first = second_pass(segs, log=logs.append)
        self.assertEqual((len(g), len(first)), (0, 1))
        c = cfg()
        t, foot, _ = walk(segs)
        cand = gentle.gentle_candidates(t, foot, c)[0]
        self.assertEqual([tr["up"] for tr in cand], [True, False])
        self.assertEqual(sum("first-pass" in m for m in logs), 2, "\n".join(logs))

    def test_merge_regression(self):
        """Two 0.5 flights with a 0.6 m landing (ds1027): the first pass keeps them apart (2), the second pass adds
        nothing (0) at 0.07 and at the earlier 0.15, while find_flights at 0.15 alone would join them across the
        landing (1)."""
        segs = [(3.0, 0.0), (2.0, 0.5), (0.6, 0.0), (2.0, 0.5), (3.0, 0.0)]
        for ms in (0.07, 0.15):
            g, first = second_pass(segs, gentle_min_slope=ms)
            self.assertEqual((len(first), len(g)), (2, 0), msg=ms)
        t, foot, _ = walk(segs)
        self.assertEqual(len(sf.find_flights(t, foot, 0.15, 1.0)[0]), 1)


@unittest.skipUnless(HAVE_SCIPY, "scipy missing")
class RealRecord(unittest.TestCase):
    def test_ds1027(self):
        """ds1027 1F record: the gentle pass keeps every primary flight as it is and adds no wider (merged) flight.

        The primary pass alone already gives a ~4.1 m wide flight on these records (checked 2026-12-12 on
        mapping_bag_20261029_150021 and mapping_run_20261029_170320), so the test compares with the primary pass
        instead of a fixed width list."""
        path = os.environ.get("HAECHI_DS1027_RECORD", "")
        if not path or not os.path.isfile(path):
            self.skipTest("HAECHI_DS1027_RECORD not set (ds1027 1F stairs_record.npz)")
        d = np.load(path)

        def run(gentle):
            c = sf.cfg(sensor_height=float(d["sensor_height"]), ramps=True, gentle_pass=gentle)
            P = d["points"].astype(np.float64)
            logs = []
            if "frames" in d.files:
                P = P[sf.clean_points(P, d["frames"].astype(np.int64), d["t_first"], d["t_last"], d["t"], d["lidar"], c,
                                      log=logs.append)]
            fits, _, _ = sf.fit_run(d["t"], d["lidar"], P, c, log=logs.append)
            return [f for f in fits if f.get("detect", "primary") != "gentle"], [f for f in fits if f.get("detect") == "gentle"]

        base, _ = run(False)
        prim, gentle = run(True)
        key = lambda f: (round(float(f["width"]), 2), round(float(f["H"]), 2), int(f["n"]))
        self.assertEqual(sorted(map(key, base)), sorted(map(key, prim)))
        widest = max([float(f["width"]) for f in base] or [0.0])
        for f in gentle:
            self.assertLessEqual(float(f["width"]), widest + 0.05, key(f))


if __name__ == "__main__":
    unittest.main()
