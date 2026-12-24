#!/usr/bin/env python3
"""Gentle ramps, the second pass of the stairs fit (docs/design.md 17.8, 17.12, 17.18). Slopes are dz/ds: the first
pass's threshold is 0.20 (11.3 deg), the gentle one 0.07 (4.0 deg)."""
import math
import os
import sys
import unittest

import numpy as np

# source tree first: an installed (older) haechi_terrain must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    from haechi_terrain import gentle  # noqa: E402
    from haechi_terrain import stairs_fit as sf  # noqa: E402
    HAVE_SCIPY = True
except ImportError:          # stairs_fit needs scipy
    HAVE_SCIPY = False

H = 1.0 / 128.0              # sample spacing [m]; exact in binary, so rounding cannot shift the slope window
SENSOR_HEIGHT = 0.74


def walk(segments):
    """[(length [m], dz/ds)] from the origin along +x at 0.5 m/s -> (t [s], foot (N, 3), (xs, zs) breakpoints)."""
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
    """(gentle traversals, first-pass traversals)."""
    c = cfg(**kw)
    t, foot, _ = walk(segments)
    first = sf.find_flights(t, foot, c.min_slope, c.min_run)[0]
    return gentle.gentle_traversals(t, foot, first, c, log), first


def deg(a):
    return math.tan(math.radians(a))


@unittest.skipUnless(HAVE_SCIPY, "scipy missing")
class Normal(unittest.TestCase):
    def test_ten_degree_ramp_registered(self):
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
        # the first pass alone sees nothing (10 deg < 11.3 deg)
        fits, scs, info = sf.fit_run(t, lidar, pts, cfg(gentle_pass=False), log=logs.append)
        self.assertEqual((fits, scs), ([], []))

    def test_access_ramp_registered(self):
        """1:12 (4.76 deg) with 1 cm height noise in the points."""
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
        """Windowed slopes: 3.9 deg = 0.068, 4.1 = 0.072 (threshold 0.07); 8.5 = 0.149, 8.7 = 0.153 (0.15)."""
        for a, n in ((3.9, 0), (4.1, 1)):
            g, first = second_pass([(3.0, 0.0), (4.0, deg(a)), (3.0, 0.0)])
            self.assertEqual((len(g), len(first)), (n, 0), msg=a)
        for a, n in ((8.5, 0), (8.7, 1)):
            g, first = second_pass([(3.0, 0.0), (4.0, deg(a)), (3.0, 0.0)], gentle_min_slope=0.15)
            self.assertEqual((len(g), len(first)), (n, 0), msg=a)

    def test_handover_to_the_first_pass(self):
        """Around the first pass's 0.20: 11.0 deg = 0.194, 11.6 deg = 0.205."""
        for a, n_g, n_f in ((11.0, 1, 0), (11.6, 0, 1)):
            g, first = second_pass([(3.0, 0.0), (3.0, deg(a)), (3.0, 0.0)])
            self.assertEqual((len(g), len(first)), (n_g, n_f), msg=a)

    def test_level_difference(self):
        """gentle_min_rise 0.20 is between the floors, not the ends of the candidate: the second walk overshoots to 0.32
        and comes down again in under a metre (no candidate of its own)."""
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
        rng = np.random.default_rng(7)
        s = np.arange(601) * 0.05
        foot = np.c_[s, np.zeros(len(s)), rng.normal(0.0, 0.02, len(s))]
        c = cfg()
        self.assertEqual(gentle.gentle_candidates(s / 0.5, foot, c)[0], [])
        self.assertEqual(gentle.gentle_traversals(s / 0.5, foot, [], c), [])

    def test_drifting_floor(self):
        """Height drift of the localisation is not a ramp: too gentle (0.025), or no level before and after (0.06 is over
        a level's 0.05), or, for a jump between two levels, no ramp in the recorded points."""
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
        """The 10 deg stretch is a candidate, but within 0.5 m of the first-pass stretch."""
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
        """Two flights with a 0.6 m landing stay two; find_flights at 0.15 alone would join them across the landing."""
        segs = [(3.0, 0.0), (2.0, 0.5), (0.6, 0.0), (2.0, 0.5), (3.0, 0.0)]
        for ms in (0.07, 0.15):
            g, first = second_pass(segs, gentle_min_slope=ms)
            self.assertEqual((len(first), len(g)), (2, 0), msg=ms)
        t, foot, _ = walk(segs)
        self.assertEqual(len(sf.find_flights(t, foot, 0.15, 1.0)[0]), 1)


@unittest.skipUnless(HAVE_SCIPY, "scipy missing")
class RealRecord(unittest.TestCase):
    def test_ds1027(self):
        """The gentle pass keeps every primary flight and adds no wider (merged) one. Compared with the primary pass, not
        a fixed width: that pass alone already gives a ~4.1 m wide flight here."""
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
