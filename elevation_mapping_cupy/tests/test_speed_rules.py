#!/usr/bin/env python3
"""Speed limit rules (docs/design.md 17.5 and 17.12). The robot heads +x unless said otherwise; default footprint box
x -0.79 .. 0.82, y -0.31 .. 0.31 around base_link."""
import math
import os
import sys
import unittest

import numpy as np

# source tree first: an installed (older) haechi_terrain must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain import gates  # noqa: E402
from haechi_terrain.speed_rules import SpeedRules  # noqa: E402

NONE = np.zeros((0, 2))


def gate():
    """Receiver-side gate of a flight from x 1.0 to 2.32 on y = 0 (1.2 m wide)."""
    f = dict(p0=[0.0, 0.0], axis=[1.0, 0.0], lat=[0.0, 1.0], s0=1.0, n=5, tread=0.28, z_bot=0.0, z_top=0.825, l_lo=-0.6,
             l_hi=0.6, source="points")
    g = gates.compute_gates([f], [])[0][0]
    return gates.gate_from_marker(gates.format_text(g), gates.marker_points(g))


def drive(rules, k0, k1, x=lambda t: 0.0, y=lambda t: 0.0, drops=lambda t: NONE, gs=()):
    """10 Hz updates for t = k0/10 .. k1/10 (inclusive) with fresh stamps. Returns {k: (limit, reasons)}."""
    out = {}
    for k in range(k0, k1 + 1):
        t = k / 10.0
        out[k] = rules.update(t, (x(t), y(t), 0.0, t), (drops(t), t), list(gs))
    return out


class Normal(unittest.TestCase):
    def test_nothing(self):
        r = drive(SpeedRules(), 0, 30)
        self.assertTrue(all(v == (0.0, []) for v in r.values()), r)

    def test_flight(self):
        r = drive(SpeedRules(), 0, 10, x=lambda t: 1.5, gs=[gate()])
        self.assertEqual(r[10], (0.30, ["flight"]))

    def test_flight_zone_ends(self):
        """Measured from the footprint box: flight_end 1.0 m from its front / back, flight_side 0.3 m from its side."""
        g = gate()
        for (x, y), active in (((-0.77, 0.0), True), ((-0.87, 0.0), False), ((4.06, 0.0), True), ((4.16, 0.0), False),
                               ((1.5, 1.16), True), ((1.5, 1.26), False), ((1.5, -1.16), True), ((1.5, -1.26), False)):
            r = drive(SpeedRules(), 0, 3, x=lambda t: x, y=lambda t: y, gs=[g])
            self.assertEqual(r[3][0], 0.30 if active else 0.0, msg="%s %s" % (x, y))

    def test_flight_limit_from_the_front(self):
        """1.0 m from base_link instead would leave the front 0.18 m from the first step."""
        r = drive(SpeedRules(), 0, 45, x=lambda t: -1.82 + 0.25 * t, gs=[gate()])
        self.assertEqual(r[39], (0.0, []))                      # front 1.025 m from the zone
        self.assertEqual(r[40], (0.30, ["flight"]))

    def test_drop_ahead(self):
        r = drive(SpeedRules(), 0, 20, x=lambda t: 0.3 * t, drops=lambda t: np.array([[0.3 * t + 0.82 + 1.0, 0.0]]))
        self.assertEqual(r[20], (0.25, ["drop_ahead"]))

    def test_turning_arc_is_not_sideways(self):
        """A constant arc, the yaw wraps. With the current yaw instead of the window's middle vy would read 0.07 m/s."""
        v, w = 0.6, 0.8
        R = v / w
        rules = SpeedRules()
        for k in range(0, 101):
            t = k / 10.0
            pose = (R * math.sin(w * t), R * (1.0 - math.cos(w * t)), math.atan2(math.sin(w * t), math.cos(w * t)), t)
            limit, reasons = rules.update(t, pose, (NONE, t), [])
            if k >= 3:
                self.assertLess(abs(rules.v[1]), 0.02, msg=k)
                self.assertAlmostEqual(rules.v[0], v, delta=0.01, msg=k)
                self.assertNotIn("side_back", reasons, msg=k)


class Boundary(unittest.TestCase):
    def test_drop_range(self):
        """1.5 m from the footprint box, robot still."""
        for d, limit in ((1.49, 0.25), (1.51, 0.0)):
            r = drive(SpeedRules(), 0, 5, drops=lambda t: np.array([[0.82 + d, 0.0]]))
            self.assertEqual(r[5][0], limit, msg=d)

    def test_sideways(self):
        for vy, limit in ((0.10, 0.0), (0.11, 0.30)):
            r = drive(SpeedRules(), 0, 20, y=lambda t: vy * t)
            self.assertEqual(r[20][0], limit, msg=vy)
        self.assertEqual(r[20][1], ["side_back"])

    def test_backwards(self):
        for vx, limit in ((-0.05, 0.0), (-0.06, 0.30)):
            r = drive(SpeedRules(), 0, 20, x=lambda t: vx * t)
            self.assertEqual(r[20][0], limit, msg=vx)

    def test_restart_after_a_stop(self):
        """5 s, from the first still pose to the first moving one."""
        for still, limit in ((4.9, 0.0), (5.1, 0.30)):
            move = still - 0.1                               # last still stamp
            rules = SpeedRules()
            r = drive(rules, 0, int(round(10 * still)) + 3, x=lambda t: 0.4 * max(0.0, t - move))
            self.assertEqual(r[int(round(10 * still)) + 3][0], limit, msg=still)

    def test_release(self):
        """A limit is kept for 1.0 s after its condition ended."""
        rules = SpeedRules()
        drive(rules, 0, 10, drops=lambda t: np.array([[1.5, 0.0]]))
        t = 1.1
        self.assertEqual(rules.update(t, (0.0, 0.0, 0.0, t), (NONE, t), []), (0.25, ["hold"]))
        t = 1.1 + 0.99
        self.assertEqual(rules.update(t, (0.0, 0.0, 0.0, t), (NONE, t), []), (0.25, ["hold"]))
        t = 1.1 + 1.01
        self.assertEqual(rules.update(t, (0.0, 0.0, 0.0, t), (NONE, t), []), (0.0, []))


class Invalid(unittest.TestCase):
    def test_drop_behind_while_driving_forward(self):
        """It does not limit; the same drop with the robot still does."""
        behind = lambda t: np.array([[0.4 * t - 0.79 - 1.0, 0.0]])        # noqa: E731
        rules = SpeedRules()
        drive(rules, 0, 20, x=lambda t: 0.4 * t)
        r = drive(rules, 21, 25, x=lambda t: 0.4 * t, drops=behind)
        self.assertEqual(r[25], (0.0, []))
        r = drive(SpeedRules(), 0, 5, drops=lambda t: np.array([[-0.79 - 1.0, 0.0]]))
        self.assertEqual(r[5], (0.25, ["drop_ahead"]))

    def test_limit_not_below_max_speed(self):
        """At or above max_speed (0.6 = vx_max) it is sent as no limit."""
        for fl in (0.6, 0.7):
            r = drive(SpeedRules(flight_limit=fl), 0, 3, x=lambda t: 1.5, gs=[gate()])
            self.assertEqual(r[3], (0.0, []), msg=fl)

    def test_bad_parameters(self):
        for kw in (dict(max_speed=0.0), dict(max_speed=-0.1), dict(min_limit=0.0), dict(min_limit=0.6), dict(flight_limit=0.0),
                   dict(footprint=[0.5, -0.5, -0.3, 0.3]), dict(back_vx=0.1), dict(no_such_rule=1.0),
                   dict(flight_limit=float("inf")), dict(tf_stale_s=float("nan")), dict(map_tf_stale_s=0.0),
                   dict(footprint=[-0.79, float("inf"), -0.31, 0.31])):
            with self.assertRaises(ValueError, msg=kw):
                SpeedRules(**kw)


class Timeout(unittest.TestCase):
    def test_drop_input_stale(self):
        """1.0 s, or never received; drop_input=False switches the rule off."""
        for age, limit in ((1.1, 0.30), (0.9, 0.0)):
            rules = SpeedRules()
            t = 5.0
            self.assertEqual(rules.update(t, (0.0, 0.0, 0.0, t), (NONE, t - age), [])[0], limit, msg=age)
        self.assertEqual(SpeedRules().update(5.0, (0.0, 0.0, 0.0, 5.0), None, []), (0.30, ["drop_stale"]))
        self.assertEqual(SpeedRules(drop_input=False).update(5.0, (0.0, 0.0, 0.0, 5.0), None, []), (0.0, []))

    def test_tf_stale(self):
        for age, limit in ((0.6, 0.25), (0.4, 0.0)):
            t = 5.0
            self.assertEqual(SpeedRules().update(t, (0.0, 0.0, 0.0, t - age), (NONE, t), [])[0], limit, msg=age)
        self.assertEqual(SpeedRules().update(5.0, None, (NONE, 5.0), []), (0.25, ["tf_stale"]))

    def test_map_tf_stale(self):
        """map -> odom (SLAM) and odom -> base_link age separately, default 0.5 s each; without a map stamp (None) only
        the odom stamp counts."""
        t = 5.0
        for map_age, limit in ((0.45, 0.0), (0.6, 0.25)):
            r = SpeedRules().update(t, (0.0, 0.0, 0.0, t, t - map_age), (NONE, t), [])
            self.assertEqual(r, (limit, ["tf_stale"] if limit else []), msg=map_age)
        for map_age, limit in ((1.9, 0.0), (2.1, 0.25)):
            r = SpeedRules(map_tf_stale_s=2.0).update(t, (0.0, 0.0, 0.0, t, t - map_age), (NONE, t), [])
            self.assertEqual(r, (limit, ["tf_stale"] if limit else []), msg=map_age)
        self.assertEqual(SpeedRules().update(t, (0.0, 0.0, 0.0, t - 0.6, t), (NONE, t), []), (0.25, ["tf_stale"]))
        self.assertEqual(SpeedRules().update(t, (0.0, 0.0, 0.0, t, None), (NONE, t), []), (0.0, []))


class Guard(unittest.TestCase):
    def test_limit_never_non_finite_or_negative(self):
        """A rule number broken after the start checks gives the most conservative configured limit (0.25)."""
        self.assertEqual(SpeedRules().safe_limit, 0.25)
        for bad in (float("nan"), float("inf"), -0.3):
            rules = SpeedRules()
            rules.flight_limit = bad
            r = drive(rules, 0, 3, x=lambda t: 1.5, gs=[gate()])
            self.assertEqual(r[3], (0.25, ["guard"]), msg=bad)
            rules = SpeedRules()
            rules.flight_limit = bad
            limit, reasons = rules.update(5.0, (1.5, 0.0, 0.0, 5.0), None, [gate()])     # drop_stale is active too
            self.assertEqual((limit, reasons), (0.25, ["drop_stale", "guard"]), msg=bad)
            self.assertTrue(math.isfinite(limit) and limit >= 0.0)

    def test_non_finite_pose_is_no_pose(self):
        """A NaN must not silently switch the flight rule off."""
        for pose in ((float("nan"), 0.0, 0.0, 5.0), (1.5, 0.0, float("nan"), 5.0), (1.5, 0.0, 0.0, 5.0, float("nan"))):
            self.assertEqual(SpeedRules().update(5.0, pose, (NONE, 5.0), [gate()]), (0.25, ["tf_stale"]), msg=pose)


class EStop(unittest.TestCase):
    def test_restart_after_estop(self):
        """6 s still, then 0.30 for 2 s from the first moving pose."""
        rules = SpeedRules()
        r = drive(rules, 0, 95, x=lambda t: 0.4 * max(0.0, t - 6.0))
        for k in range(0, 61):
            self.assertEqual(r[k], (0.0, []), msg=k)
        for k in range(61, 81):
            self.assertEqual(r[k], (0.30, ["restart"]), msg=k)
        self.assertEqual(r[82], (0.30, ["hold"]))
        self.assertEqual(r[95], (0.0, []))


if __name__ == "__main__":
    unittest.main()
