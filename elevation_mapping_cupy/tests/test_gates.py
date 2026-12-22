#!/usr/bin/env python3
"""Flight gates (haechi_terrain/gates.py): docs/design.md 17.6.2 and 17.12. numpy only, no ROS.

  cd elevation_mapping_cupy && python3 -m unittest discover -s tests -v

The test flights run along +x from p0 = (0, 0) unless said otherwise: s = x, l = y.
"""
import math
import os
import sys
import unittest
from types import SimpleNamespace as SN

import numpy as np

# the source tree first: an installed (older) haechi_terrain on PYTHONPATH must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain import gates  # noqa: E402

DELETEALL = 3      # visualization_msgs/Marker DELETEALL


def flight(p0=(0.0, 0.0), axis=(1.0, 0.0), s0=1.0, n=5, tread=0.28, rise=0.165, z_bot=0.0, l_lo=-0.6, l_hi=0.6,
           source="points", **kw):
    """A registered flight in the map_stairs.yaml schema; lat = rot90(axis)."""
    a = np.array(axis, float)
    a = a / np.linalg.norm(a) if np.linalg.norm(a) > 0 else a
    f = dict(p0=list(p0), axis=list(axis), lat=[-a[1], a[0]], s0=s0, n=n, tread=tread, rise=rise, z_bot=z_bot,
             z_top=z_bot + n * rise, l_lo=l_lo, l_hi=l_hi, width=l_hi - l_lo, source=source)
    f.update(kw)
    return f


def one(f, **kw):
    gs, rej = gates.compute_gates([f], [], **kw)
    assert not rej, rej
    return gs[0]


def marker(text="", points=(), ns=gates.NS, action=gates.MARKER_ADD, frame="map", mid=0):
    """A duck-typed visualization_msgs/Marker as a reader receives it."""
    return SN(ns=ns, id=mid, action=action, header=SN(frame_id=frame), text=text,
              points=[SN(x=p[0], y=p[1], z=p[2]) for p in points])


def received(f):
    """The receiver-side gate of flight f (marker text + points, as a reader gets it)."""
    g = one(f)
    return gates.gate_from_marker(gates.format_text(g), gates.marker_points(g))


class Normal(unittest.TestCase):
    def test_wide_points_flight(self):
        """1.2 m wide points flight: l* = 0 (the walked line), B/F/H/T on it, staging 1.6 m at both ends."""
        g = one(flight())
        s_H = 1.0 + 4 * 0.28 + 0.20
        self.assertAlmostEqual(g["l_star"], 0.0)
        np.testing.assert_allclose(g["F"], [1.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(g["H"], [s_H, 0.0], atol=1e-9)
        np.testing.assert_allclose(g["B"], [1.0 - 1.6, 0.0], atol=1e-9)
        np.testing.assert_allclose(g["T"], [s_H + 1.6, 0.0], atol=1e-9)
        self.assertEqual((g["db"], g["dt"]), (1.6, 1.6))
        self.assertAlmostEqual(g["L"], s_H - 1.0)
        for k, v in dict(zl=0.6, zr=0.6, ll=0.55, lr=0.55).items():
            self.assertAlmostEqual(g[k], v, msg=k)
        self.assertEqual((g["kind"], g["src"]), ("stairs", "points"))

    def test_text_round_trip(self):
        """The marker text is the interface: exact format, and the receiver gets the gate back from text + points."""
        g = one(flight())
        text = gates.format_text(g)
        self.assertEqual(text, "v=1 kind=stairs src=points zl=0.600 zr=0.600 ll=0.550 lr=0.550 db=1.600 dt=1.600")
        pts = gates.marker_points(g)
        self.assertEqual(len(pts), 4)
        self.assertEqual([p[2] for p in pts], [0.0, 0.0, g["z_top"], g["z_top"]])
        r = gates.gate_from_marker(text, pts)
        for k in ("B", "F", "H", "T", "a", "n"):
            np.testing.assert_allclose(r[k], g[k], atol=1e-9, err_msg=k)
        for k in ("L", "z_bot", "z_top"):
            self.assertAlmostEqual(r[k], g[k], msg=k)
        for k in gates.NUM_KEYS:
            self.assertAlmostEqual(r[k], g[k], places=3, msg=k)
        self.assertEqual((r["kind"], r["src"], r["v"]), ("stairs", "points", 1))

    def test_ramp_and_rotated_axis(self):
        """kind ramp; a flight along 30 deg: F, H on the walked line, n = rot90(a)."""
        th = math.radians(30.0)
        a = (math.cos(th), math.sin(th))
        g = one(flight(p0=(2.0, -1.0), axis=a, kind="ramp", n=2, tread=1.0))
        np.testing.assert_allclose(g["F"], np.array([2.0, -1.0]) + np.array(a) * 1.0, atol=1e-9)
        np.testing.assert_allclose(g["n"], [-a[1], a[0]], atol=1e-9)
        self.assertEqual(g["kind"], "ramp")
        self.assertIn("kind=ramp", gates.format_text(g))

    def test_trajectory_lane(self):
        """A trajectory-only flight (+-0.8 in an old file): lane +-traj_half, l* = 0."""
        g = one(flight(l_lo=-0.8, l_hi=0.8, source="trajectory"))
        self.assertAlmostEqual(g["l_star"], 0.0)
        self.assertAlmostEqual(g["ll"], 0.41)
        self.assertAlmostEqual(g["lr"], 0.41)
        self.assertAlmostEqual(g["zl"], 0.8)
        self.assertEqual(g["src"], "trajectory")


class Boundary(unittest.TestCase):
    def test_walked_line_near_the_lane_edge(self):
        """Walked line 0.30 m from the lane's edge: the crossing line moves to 0.41 m from it (both sides)."""
        g = one(flight(l_lo=-0.35, l_hi=1.25))            # lane -0.30 .. 1.20
        self.assertAlmostEqual(g["l_star"], 0.11)
        self.assertAlmostEqual(g["lr"], 0.41)
        np.testing.assert_allclose(g["F"], [1.0, 0.11], atol=1e-9)
        g = one(flight(l_lo=-1.25, l_hi=0.35))            # lane -1.20 .. 0.30
        self.assertAlmostEqual(g["l_star"], -0.11)
        self.assertAlmostEqual(g["ll"], 0.41)

    def test_narrow_lane_takes_its_middle(self):
        """Lane 0.82 m (= 2 x 0.41) and 0.80 m wide: the crossing line is the lane's middle."""
        g = one(flight(l_lo=-0.10, l_hi=0.82))            # lane -0.05 .. 0.77
        self.assertAlmostEqual(g["l_star"], 0.36)
        g = one(flight(l_lo=-0.10, l_hi=0.80))            # lane -0.05 .. 0.75
        self.assertAlmostEqual(g["l_star"], 0.35)
        self.assertAlmostEqual(g["ll"], g["lr"])

    def _staircase(self, landing):
        f1 = flight()
        s_H = 1.0 + 4 * 0.28 + 0.20
        f2 = flight(p0=(s_H + landing, 0.0), s0=0.0, z_bot=f1["z_top"])
        gs, rej = gates.compute_gates([f2, f1], [dict(flights=[1, 2])])     # listed top first: ordered by z_bot
        self.assertFalse(rej)
        return {g["id"]: g for g in gs}

    def test_landing_inner_ends(self):
        """Landing 2.0 m: the inner ends stage 0.10 m; 2.6 m (> max_landing 2.5): 1.6 m like any end."""
        g = self._staircase(2.0)
        self.assertEqual((g[1]["db"], g[1]["dt"]), (1.6, 0.10))     # lower flight (index 1): its top is inner
        self.assertEqual((g[0]["db"], g[0]["dt"]), (0.10, 1.6))     # upper flight: its foot is inner
        np.testing.assert_allclose(g[1]["T"] - g[1]["H"], [0.10, 0.0], atol=1e-9)
        g = self._staircase(2.6)
        self.assertEqual((g[1]["db"], g[1]["dt"], g[0]["db"], g[0]["dt"]), (1.6, 1.6, 1.6, 1.6))

    def _corner_staircase(self, t, u, turn=90.0):
        """Flight 1 along +x; flight 2 turned by `turn` deg, its foot u m past the corner t m beyond flight 1's head."""
        f1 = flight()
        corner = np.array([1.0 + 4 * 0.28 + 0.20 + t, 0.0])
        a2 = np.array([math.cos(math.radians(turn)), math.sin(math.radians(turn))])
        f2 = flight(p0=tuple(corner + a2 * u), axis=tuple(a2), s0=0.0, z_bot=f1["z_top"])
        gs, rej = gates.compute_gates([f1, f2], [dict(flights=[1, 2])])
        self.assertFalse(rej)
        return {g["id"]: g for g in gs}, corner

    def test_corner_landing_stages_up_to_the_corner(self):
        """17.32: an L-landing (corner 1.2 m beyond the lower head, 1.4 m before the upper foot) stages to the corner,
        left and right turn alike; the outer ends keep 1.6 m."""
        for turn in (90.0, -90.0, 60.0, 120.0):
            g, corner = self._corner_staircase(1.2, 1.4, turn)
            self.assertAlmostEqual(g[0]["dt"], 1.2, places=9, msg=turn)
            self.assertAlmostEqual(g[1]["db"], 1.4, places=9, msg=turn)
            self.assertEqual((g[0]["db"], g[1]["dt"]), (1.6, 1.6), msg=turn)
            np.testing.assert_allclose(g[0]["T"], corner, atol=1e-9)        # both wait points are the corner
            np.testing.assert_allclose(g[1]["B"], corner, atol=1e-9)

    def test_corner_landing_is_capped_at_the_stage_distance(self):
        """Corner 1.7 m / 1.8 m away (landing 2.48 m <= 2.5): 1.6 m, like any outer end."""
        g, _ = self._corner_staircase(1.7, 1.8)
        self.assertEqual((g[0]["dt"], g[1]["db"]), (1.6, 1.6))

    def test_no_corner_keeps_the_inner_distance(self):
        """Axes closer than 45 deg to parallel, a U-turn, a corner nearer than 1.0 m to an end or behind it: 0.10 m as
        before."""
        g, _ = self._corner_staircase(1.0, 1.0, 30.0)
        self.assertEqual((g[0]["dt"], g[1]["db"]), (0.10, 0.10))
        g, _ = self._corner_staircase(1.0, 1.0, 150.0)
        self.assertEqual((g[0]["dt"], g[1]["db"]), (0.10, 0.10))
        for t, u in ((1.2, 0.10), (1.2, -0.3), (0.05, 1.2), (-0.4, 1.2), (1.2, 0.95), (0.95, 1.2)):
            g, _ = self._corner_staircase(t, u)
            self.assertEqual((g[0]["dt"], g[1]["db"]), (0.10, 0.10), msg=(t, u))
        g, _ = self._corner_staircase(1.0, 1.0)                       # the nearest corner that is staged to
        self.assertAlmostEqual(g[0]["dt"], 1.0, places=6)
        self.assertAlmostEqual(g[1]["db"], 1.0, places=6)
        f1 = flight()
        s_H = 1.0 + 4 * 0.28 + 0.20
        f2 = flight(p0=(s_H + 0.3, 1.4), axis=(-1.0, 0.0), s0=0.0, z_bot=f1["z_top"])      # U-turn, 1.4 m to the side
        gs, rej = gates.compute_gates([f1, f2], [dict(flights=[1, 2])])
        self.assertFalse(rej)
        g = {x["id"]: x for x in gs}
        self.assertEqual((g[0]["dt"], g[1]["db"]), (0.10, 0.10))

    def test_hump_top(self):
        """top_to: both crests of a hump are inner ends, the feet are not."""
        up = flight(top_to=2)
        down = flight(p0=(6.0, 0.0), axis=(-1.0, 0.0))
        gs, rej = gates.compute_gates([up, down], [dict(flights=[1]), dict(flights=[2])])
        self.assertFalse(rej)
        g = {x["id"]: x for x in gs}
        self.assertEqual((g[0]["db"], g[0]["dt"], g[1]["db"], g[1]["dt"]), (1.6, 0.10, 1.6, 0.10))


class Invalid(unittest.TestCase):
    def test_bad_flights_are_left_out_with_the_reason(self):
        bad = {
            1: (flight(l_lo=0.10, l_hi=1.0), "walked line"),                      # walked line offset outside the width
            2: (flight(n=0), "riser count"),
            3: (flight(tread=-0.1), "tread"),
            4: (flight(axis=(0.0, 0.0)), "axis"),
            5: (flight(s0=float("nan")), "not finite"),
            6: (flight(l_lo=0.3, l_hi=0.3), "width"),
        }
        fl = [flight()] + [bad[k][0] for k in sorted(bad)]
        gs, rej = gates.compute_gates(fl, [])
        self.assertEqual([g["id"] for g in gs], [0])
        self.assertEqual(sorted(i for i, _ in rej), sorted(bad))
        for i, why in rej:
            self.assertIn(bad[i][1], why, msg="flight %d: %s" % (i, why))

    def test_missing_key(self):
        f = flight()
        del f["tread"]
        gs, rej = gates.compute_gates([f], [])
        self.assertEqual((gs, [i for i, _ in rej]), ([], [0]))

    def test_receiver_drops_bad_markers(self):
        g = one(flight())
        text, pts = gates.format_text(g), gates.marker_points(g)
        for bad_text in (text.replace("v=1", "v=2"), text.replace("zl=0.600", "zl=-0.100"), text.replace("db=1.600", "db=nan"),
                         text.replace(" dt=1.600", ""), text.replace("kind=stairs", "kind=lift")):
            with self.assertRaises(ValueError, msg=bad_text):
                gates.gate_from_marker(bad_text, pts)
        with self.assertRaises(ValueError):
            gates.gate_from_marker(text, pts[:3])
        with self.assertRaises(ValueError):
            gates.gate_from_marker(text, [pts[0], pts[1], (float("nan"), 0.0, 0.0), pts[3]])
        with self.assertRaises(ValueError):                 # |H - F| below one riser + 0.20 m
            gates.gate_from_marker(text, [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.1, 0.0, 0.2), (2.0, 0.0, 0.2)])


class Receiver(unittest.TestCase):
    """gates_from_markers: a whole MarkerArray as terrain_speed_limit receives it."""

    def test_deleteall_only_is_no_gates(self):
        """stairs_prior_publisher without gates sends one DELETEALL marker: no gates, no gate marker counted, nothing
        dropped (so no warning and no 'invalid' in the reader's count); an empty array likewise."""
        self.assertEqual(gates.gates_from_markers([marker(action=DELETEALL)], "map"), ([], 0, []))
        self.assertEqual(gates.gates_from_markers([marker(action=DELETEALL, frame="")], "map"), ([], 0, []))
        self.assertEqual(gates.gates_from_markers([], "map"), ([], 0, []))

    def test_mixed_array(self):
        """DELETEALL, a good gate, one without a frame (taken as map), one in another frame, one with a bad text and a
        marker of another namespace: 2 gates of 4 gate markers, the frame and the text dropped with their keys."""
        g = one(flight())
        text, pts = gates.format_text(g), gates.marker_points(g)
        ms = [marker(action=DELETEALL), marker(text, pts, mid=0), marker(text, pts, frame="", mid=1),
              marker(text, pts, frame="odom", mid=2), marker(text.replace("v=1", "v=2"), pts, mid=3),
              marker(text, pts, ns="registered steps", mid=4)]
        out, n, dropped = gates.gates_from_markers(ms, "map")
        self.assertEqual((len(out), n), (2, 4))
        np.testing.assert_allclose(out[0]["F"], g["F"], atol=1e-9)
        self.assertEqual([key[:2] for key, _ in dropped], [("gate_frame", 2), ("gate", 3)])
        self.assertIn("odom", dropped[0][1])


class FootprintZone(unittest.TestCase):
    """box_in_zone: a footprint box against a gate's padded zone (terrain_speed_limit's flight rule). Default flight:
    zone x 1.0 .. 2.32, y -0.6 .. 0.6."""

    def test_rotated_box(self):
        """Box x -0.79 .. 0.82, y -0.31 .. 0.31 turned 90 deg (front +y) with base_link at (0.6, 0): its side reaches
        x 0.91, 0.09 m short of the zone. s_pad 0.1: overlap; 0.05: apart. base_link itself is 0.4 m short (in_zone)."""
        z = received(flight())
        box, yaw = (-0.79, 0.82, -0.31, 0.31), math.pi / 2
        self.assertTrue(gates.box_in_zone(z, 0.6, 0.0, yaw, box, 0.1, 0.3))
        self.assertFalse(gates.box_in_zone(z, 0.6, 0.0, yaw, box, 0.05, 0.3))
        self.assertFalse(gates.in_zone(z, 0.6, 0.0, 0.1, 0.3))

    def test_diagonal_corner(self):
        """A 0.6 m square turned 45 deg off the padded zone's corner (x 0.0, y 0.9; s_pad 1.0, l_pad 0.3), its centre d out
        along the corner's diagonal (-1, 1) / sqrt 2: d 0.45 m apart (only the box's own axis separates them, along x
        and y they overlap), d 0.25 m overlap."""
        z = received(flight())
        box, yaw = (-0.3, 0.3, -0.3, 0.3), math.radians(135.0)      # the box's x axis points out along the diagonal
        for d, overlap in ((0.45, False), (0.25, True)):
            x, y = 0.0 - d / math.sqrt(2.0), 0.9 + d / math.sqrt(2.0)
            self.assertEqual(gates.box_in_zone(z, x, y, yaw, box, 1.0, 0.3), overlap, msg=d)


if __name__ == "__main__":
    unittest.main()
