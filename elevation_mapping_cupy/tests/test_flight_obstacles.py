#!/usr/bin/env python3
"""haechi_terrain.flight_obstacles on synthetic stairs and ramps along +x (docs/design.md 17.27). numpy + scipy, no ROS.

The robot stands at the centre of the live map, (1.01, 0.01): every raster cell is within clear_range (2.5 m).
"""
import os
import sys
import unittest

import numpy as np

# source tree first: an installed (older) haechi_terrain must not shadow the code under test
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from haechi_terrain import flight_obstacles as fo  # noqa: E402

RES = 0.05
X0, Y0 = -1.5, -1.5
SHAPE = (60, 100)            # 3.0 m x 5.0 m: x -1.5 .. 3.5, y -1.5 .. 1.5


def stairs(**kw):
    """7 risers of 0.14 m, tread 0.30, first riser at s 0.3: s 0.3 .. 2.3, width +-0.6."""
    f = dict(p0=[0.0, 0.0], axis=[1.0, 0.0], lat=[0.0, 1.0], s0=0.3, n=7, tread=0.30, rise=0.14, z_bot=0.0, z_top=0.98,
             l_lo=-0.6, l_hi=0.6, width=1.2, source="points")
    f.update(kw)
    return f


def ramp(**kw):
    """A ramp lane as stairs_fit writes it: n 2, tread = run - 0.20; run 2.7 m, 0.88 m up (18 deg)."""
    f = dict(p0=[0.0, 0.0], axis=[1.0, 0.0], lat=[0.0, 1.0], s0=0.0, n=2, tread=2.5, rise=0.44, z_bot=0.0, z_top=0.88,
             l_lo=-0.9, l_hi=0.9, width=1.8, source="points", kind="ramp", run=2.7)
    f.update(kw)
    return f


def raster_cells(f, margin=0.25, ends=1.0):
    """The flight less `margin` on each side, `ends` past both ends [m]."""
    X, Y = centres()
    se = f["s0"] + (f["n"] - 1) * f["tread"] + 0.20
    return (X >= f["s0"] - ends) & (X <= se + ends) & (Y >= f["l_lo"] + margin) & (Y <= f["l_hi"] - margin)


def centres(x0=X0, y0=Y0, shape=SHAPE, res=RES):
    return np.meshgrid(x0 + (np.arange(shape[1]) + 0.5) * res, y0 + (np.arange(shape[0]) + 0.5) * res)


LIVE_X0, LIVE_Y0 = X0 - 0.0125, Y0 - 0.0125         # a quarter of a cell off: raster cell (i, j) reads live cell (i, j)
LIVE_SHAPE = (SHAPE[0] + 1, SHAPE[1] + 1)


def live(f, dz=0.0, shift=0.0):
    """The registered surface as live elevation, `dz` higher, the real flight `shift` further along [m]."""
    X, Y = centres(LIVE_X0, LIVE_Y0, LIVE_SHAPE)
    z, _, _ = fo.flight_surface([dict(f, s0=f["s0"] + shift)], X, Y)
    return (z + dz).astype(np.float32)


PAD = 120                                            # cells (6 m)
FAR_ORIGIN = (LIVE_X0 - PAD * RES, LIVE_Y0)


def far(z):
    """`z` with 6 m of unmeasured map on its left (origin FAR_ORIGIN): the robot (map centre) is then 3.3 m from the box
    spot x 1.3; stair cells up to x 0.5 are within clear_range (2.5 m)."""
    return np.hstack([np.full((z.shape[0], PAD), np.nan, z.dtype), z])


def put_box(z, x, y, size, height):
    """Square box, its top `height` above the highest surface under it."""
    X, Y = centres(LIVE_X0, LIVE_Y0, LIVE_SHAPE)
    m = (np.abs(X - x) <= size / 2) & (np.abs(Y - y) <= size / 2)
    z[m] = z[m].max() + height
    return m


def detector(f, **kw):
    return fo.FlightObstacles([f], X0, Y0, SHAPE, RES, raster_cells(f), **kw)


def box_region(x, y, size, grow=0.11):
    X, Y = centres()
    return (np.abs(X - x) <= size / 2 + grow) & (np.abs(Y - y) <= size / 2 + grow)


class Surface(unittest.TestCase):
    def test_stairs_model_counts_the_risers_passed(self):
        f = stairs()
        z, tol, fid = fo.flight_surface([f], np.array([0.0, 0.29, 0.31, 0.61, 2.09, 2.11, 3.0]), np.zeros(7))
        np.testing.assert_allclose(z, [0.0, 0.0, 0.14, 0.28, 0.84, 0.98, 0.98], atol=1e-9)
        np.testing.assert_allclose(tol, 0.14 + 0.12)
        self.assertTrue((fid == 0).all())

    def test_ramp_model_is_the_line_and_flat_beyond_its_ends(self):
        f = ramp()
        z, tol, _ = fo.flight_surface([f], np.array([-0.5, 0.0, 1.35, 2.7, 3.2]), np.zeros(5))
        np.testing.assert_allclose(z, [0.0, 0.0, 0.44, 0.88, 0.88], atol=1e-9)
        np.testing.assert_allclose(tol, 0.88 / 2.7 * 0.15 + 0.12)

    def test_trajectory_only_flight_uses_the_line_with_a_wider_tolerance(self):
        f = stairs(source="trajectory")
        z, tol, _ = fo.flight_surface([f], np.array([0.3, 1.3, 2.3]), np.zeros(3))
        np.testing.assert_allclose(z, [0.0, 0.49, 0.98], atol=1e-9)
        np.testing.assert_allclose(tol, 0.14 + 0.98 / 2.0 * 0.30 + 0.12)

    def test_a_point_between_two_flights_takes_the_nearer_one(self):
        a = stairs()
        b = stairs(p0=[6.0, 0.0], z_bot=0.98, z_top=1.96)
        z, _, fid = fo.flight_surface([a, b], np.array([3.0, 5.9]), np.zeros(2))
        self.assertEqual(list(fid), [0, 1])
        np.testing.assert_allclose(z, [0.98, 0.98], atol=1e-9)

    def test_no_flights(self):
        z, tol, fid = fo.flight_surface([], np.zeros(3), np.zeros(3))
        self.assertTrue(np.isnan(z).all() and np.isinf(tol).all() and (fid == -1).all())


class Detection(unittest.TestCase):
    def test_clean_stairs_have_no_obstacle(self):
        f = stairs()
        mask, changed = detector(f).update(live(f), (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertFalse(mask.any())
        self.assertFalse(changed)

    def test_box_on_the_stairs_is_marked_and_nothing_else(self):
        f = stairs()
        z = live(f)
        put_box(z, 1.30, 0.10, 0.40, 0.50)
        mask, changed = detector(f).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertTrue(changed)
        X, Y = centres()
        inside = (np.abs(X - 1.30) <= 0.15) & (np.abs(Y - 0.10) <= 0.15)
        self.assertTrue(mask[inside].all())
        self.assertFalse(mask[~box_region(1.30, 0.10, 0.40)].any())

    def test_registration_one_riser_off_is_not_an_obstacle(self):
        f = stairs()
        for shift in (-0.30, -0.15, 0.15, 0.30):
            mask, _ = detector(f).update(live(f, shift=shift), (LIVE_X0, LIVE_Y0), RES, 10.0)
            self.assertFalse(mask.any(), "shift %+.2f m" % shift)

    def test_map_z_offset_is_absorbed_and_the_box_still_found(self):
        f = stairs()
        for dz in (-0.12, 0.12):
            det = detector(f)
            mask, _ = det.update(live(f, dz=dz), (LIVE_X0, LIVE_Y0), RES, 10.0)
            self.assertFalse(mask.any(), "dz %+.2f m" % dz)
            self.assertAlmostEqual(det.offsets[0], dz, delta=0.02)
            z = live(f, dz=dz)
            put_box(z, 1.30, 0.0, 0.40, 0.50)
            mask, _ = det.update(z, (LIVE_X0, LIVE_Y0), RES, 11.0)
            X, Y = centres()
            self.assertTrue(mask[(np.abs(X - 1.30) <= 0.15) & (np.abs(Y) <= 0.15)].all(), "dz %+.2f m" % dz)

    def test_offset_is_limited_and_needs_enough_cells(self):
        f = stairs()
        det = detector(f, z_slack=0.15)
        det.update(live(f, dz=0.40), (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertAlmostEqual(det.offsets[0], 0.15, places=6)
        z = np.full(LIVE_SHAPE, np.nan, np.float32)                      # only the box is measured
        full = live(f)
        m = put_box(full, 1.30, 0.0, 0.40, 0.50)
        z[m] = full[m]
        det = detector(f)
        mask, _ = det.update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertEqual(det.offsets[0], 0.0)
        self.assertTrue(mask.any())

    def test_low_object_reads_as_one_more_riser(self):
        f = stairs()
        z = live(f)
        put_box(z, 1.35, 0.0, 0.25, 0.20)                                # 0.20 m < rise 0.14 + margin 0.12
        mask, _ = detector(f).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertFalse(mask.any())

    def test_a_few_flickering_cells_are_dropped(self):
        f = stairs()
        z = live(f)
        z[30, 56:58] += 0.6
        mask, _ = detector(f, min_cells=4).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertFalse(mask.any())

    def test_only_raster_cells_are_watched(self):
        f = stairs()
        z = live(f)
        put_box(z, 1.30, 0.55, 0.20, 0.80)                               # rail post beside the raster
        put_box(z, 1.30, 1.20, 0.40, 0.80)                               # wall beside the flight
        mask, _ = detector(f, grow=0).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertFalse(mask.any())

    def test_box_on_a_ramp(self):
        f = ramp()
        det = fo.FlightObstacles([f], X0, Y0, SHAPE, RES, raster_cells(f, margin=0.10))
        mask, _ = det.update(live(f), (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertFalse(mask.any())
        z = live(f)
        put_box(z, 1.40, 0.45, 0.40, 0.50)
        mask, _ = det.update(z, (LIVE_X0, LIVE_Y0), RES, 11.0)
        X, Y = centres()
        self.assertTrue(mask[(np.abs(X - 1.40) <= 0.15) & (np.abs(Y - 0.45) <= 0.15)].all())
        self.assertFalse(mask[~box_region(1.40, 0.45, 0.40)].any())

    def test_box_at_the_foot_within_the_end_margin(self):
        f = stairs()
        z = live(f)
        put_box(z, -0.30, 0.0, 0.40, 0.50)                               # 0.6 m before the first riser
        mask, _ = detector(f).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        X, Y = centres()
        self.assertTrue(mask[(np.abs(X + 0.30) <= 0.15) & (np.abs(Y) <= 0.15)].all())

    def test_a_live_map_that_covers_part_of_the_raster(self):
        f = stairs()
        z = live(f)
        put_box(z, 1.30, 0.0, 0.40, 0.50)
        sub = z[10:50, 40:80]                                            # x 0.49 .. 2.49, y -1.01 .. 0.99
        mask, _ = detector(f).update(sub, (LIVE_X0 + 40 * RES, LIVE_Y0 + 10 * RES), RES, 10.0)
        X, Y = centres()
        self.assertTrue(mask[(np.abs(X - 1.30) <= 0.15) & (np.abs(Y) <= 0.15)].all())
        mask, _ = detector(f).update(z[:, :20], (LIVE_X0, LIVE_Y0), RES, 10.0)   # x up to -0.51: the box is outside
        self.assertFalse(mask.any())
        mask, _ = detector(f).update(z, (LIVE_X0 + 50.0, LIVE_Y0), RES, 10.0)
        self.assertFalse(mask.any())


class Memory(unittest.TestCase):
    def setUp(self):
        self.f = stairs()
        self.det = detector(self.f, hold_s=30.0)
        z = live(self.f)
        self.box = put_box(z, 1.30, 0.0, 0.40, 0.50)
        self.det.update(z, (LIVE_X0, LIVE_Y0), RES, 100.0)
        X, Y = centres()
        self.core = (np.abs(X - 1.30) <= 0.15) & (np.abs(Y) <= 0.15)

    def test_unseen_box_stays_until_hold_runs_out(self):
        z = live(self.f)
        z[self.box] = np.nan
        z[np.roll(self.box, 3, axis=1)] = np.nan
        mask, changed = self.det.update(z, (LIVE_X0, LIVE_Y0), RES, 120.0)
        self.assertTrue(mask[self.core].all())
        self.assertFalse(changed)
        mask, changed = self.det.update(z, (LIVE_X0, LIVE_Y0), RES, 130.5)
        self.assertFalse(mask.any())
        self.assertTrue(changed)

    def test_box_seen_again_restarts_the_hold(self):
        z = live(self.f)
        put_box(z, 1.30, 0.0, 0.40, 0.50)
        self.det.update(z, (LIVE_X0, LIVE_Y0), RES, 125.0)
        z[self.box] = np.nan
        mask, _ = self.det.update(z, (LIVE_X0, LIVE_Y0), RES, 150.0)     # 50 s after the first sight, 25 s after the last
        self.assertTrue(mask[self.core].all())

    def test_cells_measured_clear_for_clear_s_are_free(self):
        clean = live(self.f)
        mask, changed = self.det.update(clean, (LIVE_X0, LIVE_Y0), RES, 101.0)
        self.assertTrue(mask[self.core].all())
        self.assertFalse(changed)
        mask, _ = self.det.update(clean, (LIVE_X0, LIVE_Y0), RES, 102.5)
        self.assertTrue(mask[self.core].all())
        mask, changed = self.det.update(clean, (LIVE_X0, LIVE_Y0), RES, 103.1)   # clear since 101.0: 2.1 s
        self.assertFalse(mask.any())
        self.assertTrue(changed)

    def test_a_mark_that_flickers_stays(self):
        clean = live(self.f)
        boxed = live(self.f); put_box(boxed, 1.30, 0.0, 0.40, 0.50)
        t = 100.0
        for k in range(12):                                              # 1.5 s clear (< clear_s), then seen again
            t += 1.5
            mask, changed = self.det.update(clean, (LIVE_X0, LIVE_Y0), RES, t)
            self.assertTrue(mask[self.core].all(), "step %d" % k)
            self.assertFalse(changed)
            t += 0.2
            mask, changed = self.det.update(boxed, (LIVE_X0, LIVE_Y0), RES, t)
            self.assertTrue(mask[self.core].all())
            self.assertFalse(changed)

    def test_unmeasured_looks_do_not_count_as_clear(self):
        clean = live(self.f)
        hidden = live(self.f); hidden[self.box] = np.nan
        self.det.update(clean, (LIVE_X0, LIVE_Y0), RES, 101.0)
        mask, _ = self.det.update(hidden, (LIVE_X0, LIVE_Y0), RES, 104.0)
        self.assertTrue(mask[self.core].all())
        mask, _ = self.det.update(clean, (LIVE_X0, LIVE_Y0), RES, 104.1)
        self.assertFalse(mask.any())

    def test_far_from_the_robot_clear_takes_clear_far_s(self):
        det = detector(self.f, onset_far_s=0.0)
        z = live(self.f); put_box(z, 1.30, 0.0, 0.40, 0.50)
        mask, _ = det.update(far(z), FAR_ORIGIN, RES, 100.0)
        self.assertTrue(mask[self.core].all())
        clean = far(live(self.f))
        det.update(clean, FAR_ORIGIN, RES, 101.0)
        mask, _ = det.update(clean, FAR_ORIGIN, RES, 103.5)              # 2.5 s clear: freed beside the robot, not here
        self.assertTrue(mask[self.core].all())
        mask, _ = det.update(clean, FAR_ORIGIN, RES, 108.9)
        self.assertTrue(mask[self.core].all())
        mask, changed = det.update(clean, FAR_ORIGIN, RES, 109.1)
        self.assertFalse(mask.any())
        self.assertTrue(changed)

    def test_clear_s_zero_frees_at_once(self):
        det = detector(self.f, clear_s=0.0, clear_far_s=0.0)
        z = live(self.f); put_box(z, 1.30, 0.0, 0.40, 0.50)
        det.update(z, (LIVE_X0, LIVE_Y0), RES, 100.0)
        mask, changed = det.update(live(self.f), (LIVE_X0, LIVE_Y0), RES, 100.2)
        self.assertFalse(mask.any())
        self.assertTrue(changed)

    def test_clock_going_back_forgets_the_marks(self):
        z = live(self.f)
        z[self.box] = np.nan
        mask, _ = self.det.update(z, (LIVE_X0, LIVE_Y0), RES, 5.0)       # bag replay / sim restart
        self.assertFalse(mask.any())

    def test_reset(self):
        self.det.reset()
        self.assertFalse(self.det.mask.any())
        z = live(self.f)
        z[self.box] = np.nan
        mask, _ = self.det.update(z, (LIVE_X0, LIVE_Y0), RES, 101.0)
        self.assertFalse(mask.any())


class FarOnset(unittest.TestCase):
    """Beyond clear_range a cell is marked when it reads over again onset_far_s (default 1.0 s) .. 2 x onset_far_s after
    the first reading of its stretch, with no clear reading in between."""

    BLOCK = np.s_[29:31, 55:58]      # 2 x 3 cells at the box spot, all on the tread x 1.2 .. 1.5

    def setUp(self):
        self.f = stairs()
        X, Y = centres()
        self.core = (np.abs(X - 1.30) <= 0.15) & (np.abs(Y) <= 0.15)
        self.clean = live(self.f)
        self.boxed = live(self.f)
        self.box = put_box(self.boxed, 1.30, 0.0, 0.40, 0.50)
        self.hidden = live(self.f); self.hidden[self.box] = np.nan

    @staticmethod
    def look(det, z, now, near=False):
        """One update with the box spot 3.3 m from the robot (`near`: 0.3 m)."""
        if near:
            return det.update(z, (LIVE_X0, LIVE_Y0), RES, now)[0]
        return det.update(far(z), FAR_ORIGIN, RES, now)[0]

    def flicker(self, det):
        """Each cell of BLOCK reads 0.30 m over its tread in one update only and is unmeasured in the others."""
        masks = []
        for k, (di, dj) in enumerate(np.ndindex(2, 3)):
            i, j = 29 + di, 55 + dj
            z = live(self.f); z[self.BLOCK] = np.nan
            z[i, j] = self.clean[i, j] + 0.30
            masks.append(self.look(det, z, 100.0 + 0.4 * k))
        return masks

    def test_far_single_flickers_make_no_mark(self):
        masks = self.flicker(detector(self.f))
        self.assertFalse(any(m.any() for m in masks))
        masks = self.flicker(detector(self.f, onset_far_s=0.0))          # without the onset they add up
        self.assertTrue(masks[-1][self.BLOCK].all())

    def test_far_box_seen_again_after_onset_is_marked(self):
        det = detector(self.f)
        self.assertFalse(self.look(det, self.boxed, 100.0).any())
        self.assertFalse(self.look(det, self.boxed, 100.6).any())
        mask = self.look(det, self.boxed, 101.0)
        self.assertTrue(mask[self.core].all())
        self.assertFalse(mask[~box_region(1.30, 0.0, 0.40)].any())

    def test_near_box_is_marked_in_the_first_update(self):
        det = detector(self.f, onset_far_s=5.0)
        self.assertTrue(self.look(det, self.boxed, 100.0, near=True)[self.core].all())

    def test_far_pending_cell_read_clear_is_dropped(self):
        det = detector(self.f)
        self.look(det, self.boxed, 100.0)
        self.look(det, self.clean, 100.5)
        self.assertFalse(self.look(det, self.boxed, 101.0).any())
        self.assertTrue(self.look(det, self.boxed, 102.0)[self.core].all())

    def test_far_pending_cell_entering_clear_range_marks_at_once(self):
        det = detector(self.f)
        self.assertFalse(self.look(det, self.boxed, 100.0).any())
        self.assertTrue(self.look(det, self.boxed, 100.2, near=True)[self.core].all())

    def test_far_pending_cell_expires(self):
        det = detector(self.f)
        self.look(det, self.boxed, 100.0)
        self.look(det, self.hidden, 101.0)
        self.assertFalse(self.look(det, self.boxed, 102.4).any())        # older than 2 x onset_far_s: void
        self.assertTrue(self.look(det, self.boxed, 103.4)[self.core].all())

    def test_unmeasured_look_keeps_the_stretch(self):
        det = detector(self.f)
        self.look(det, self.boxed, 100.0)
        self.assertFalse(self.look(det, self.hidden, 100.5).any())
        self.assertTrue(self.look(det, self.boxed, 101.0)[self.core].all())

    def test_updates_farther_apart_than_the_window_still_confirm(self):
        """With no update inside the window the first one after onset_far_s counts, however late: else a slow map never
        marks a far box."""
        det = detector(self.f)                                           # onset 1.0 s, maps 2.5 s apart
        self.assertFalse(self.look(det, self.boxed, 100.0).any())
        self.assertTrue(self.look(det, self.boxed, 102.5)[self.core].all())
        det = detector(self.f, onset_far_s=0.05)                         # onset below the 0.2 s map period
        self.assertFalse(self.look(det, self.boxed, 100.0).any())
        self.assertTrue(self.look(det, self.boxed, 100.2)[self.core].all())
        det = detector(self.f)                                           # one update in between, before the window
        self.look(det, self.boxed, 100.0)
        self.assertFalse(self.look(det, self.hidden, 100.9).any())
        self.assertTrue(self.look(det, self.boxed, 102.2)[self.core].all())
        det = detector(self.f)                                           # unmeasured inside the window: void
        self.look(det, self.boxed, 100.0)
        self.look(det, self.hidden, 101.0)
        self.assertFalse(self.look(det, self.boxed, 102.2).any())

    def test_clock_back_a_little_starts_a_new_stretch(self):
        det = detector(self.f)
        self.look(det, self.boxed, 100.0)
        self.assertFalse(self.look(det, self.boxed, 99.5).any())
        self.assertTrue(self.look(det, self.boxed, 100.6)[self.core].all())     # 1.1 s after 99.5

    def test_reset_forgets_pending_cells(self):
        det = detector(self.f)
        self.look(det, self.boxed, 100.0)
        det.reset()
        self.assertFalse(self.look(det, self.boxed, 101.0).any())
        self.assertTrue(self.look(det, self.boxed, 102.0)[self.core].all())

    def test_far_reading_after_the_hold_ran_out_waits_again(self):
        det = detector(self.f, hold_s=30.0)
        self.look(det, self.boxed, 100.0, near=True)
        self.look(det, self.hidden, 110.0)
        self.assertFalse(self.look(det, self.boxed, 140.0).any())        # the hold ran out at 130
        self.assertTrue(self.look(det, self.boxed, 141.0)[self.core].all())

    def test_near_is_measured_from_the_centre_of_a_live_map_of_any_shape(self):
        """10 m of unmeasured rows below the map put its centre 5 m from the box; the same above as well put it back."""
        pad = np.full((200, self.boxed.shape[1]), np.nan, self.boxed.dtype)
        origin = (LIVE_X0, LIVE_Y0 - 200 * RES)
        tall = np.vstack([pad, self.boxed])
        both = np.vstack([pad, self.boxed, pad])
        self.assertFalse(detector(self.f).update(tall, origin, RES, 100.0)[0].any())
        self.assertTrue(detector(self.f).update(both, origin, RES, 100.0)[0][self.core].all())

    def test_onset_boundaries(self):
        for second in (101.0, 102.0):
            det = detector(self.f)
            self.assertFalse(self.look(det, self.boxed, 100.0).any())
            self.assertTrue(self.look(det, self.boxed, second)[self.core].all(), "second reading at %.1f s" % second)

    def test_clock_going_back_forgets_pending_cells(self):
        det = detector(self.f)
        self.look(det, self.boxed, 100.0)
        self.look(det, self.hidden, 5.0)
        self.assertFalse(self.look(det, self.boxed, 101.0).any())
        self.assertTrue(self.look(det, self.boxed, 102.0)[self.core].all())

    def test_far_reading_on_a_held_mark_refreshes_it_at_once(self):
        det = detector(self.f, hold_s=30.0)
        self.look(det, self.boxed, 100.0, near=True)
        self.look(det, self.hidden, 110.0)
        self.look(det, self.boxed, 125.0)
        mask = self.look(det, self.hidden, 150.0)                        # 50 s after the first mark, 25 s after the refresh
        self.assertTrue(mask[self.core].all())

    def test_onset_zero_marks_far_cells_at_once(self):
        det = detector(self.f, onset_far_s=0.0)
        self.assertTrue(self.look(det, self.boxed, 100.0)[self.core].all())

    def test_negative_values_act_as_zero(self):
        f = ramp()
        z = live(f); z[26:34, 56] += 0.22                                # over the ramp's tolerance 0.169
        self.assertFalse(self.look(detector(f), z, 100.0).any())
        neg = detector(f, onset_far_s=-1.0, tol_min=-1.0)
        zero = detector(f, onset_far_s=0.0, tol_min=0.0)
        self.assertEqual(neg.onset_far_s, 0.0)
        np.testing.assert_array_equal(neg.tol, zero.tol)
        a, b = self.look(neg, z, 100.0), self.look(zero, z, 100.0)
        self.assertTrue(b[26:34, 56].all())
        np.testing.assert_array_equal(a, b)


class ToleranceFloor(unittest.TestCase):
    def test_tolerance_floor_on_a_ramp(self):
        x, y = np.array([-0.5, 1.35, 3.2]), np.zeros(3)
        _, tol, _ = fo.flight_surface([ramp()], x, y, tol_min=0.25)
        np.testing.assert_allclose(tol, 0.25)
        _, tol, _ = fo.flight_surface([ramp()], x, y)
        np.testing.assert_allclose(tol, 0.88 / 2.7 * 0.15 + 0.12)        # 0.169

    def test_tolerance_floor_on_low_stairs(self):
        x, y = np.array([0.0, 1.3, 3.0]), np.zeros(3)
        for f, want in ((stairs(rise=0.107), 0.25),                      # 0.227 lifted to the floor
                        (stairs(rise=0.17), 0.17 + 0.12),                # 0.29: above the floor
                        (stairs(source="trajectory"), 0.14 + 0.98 / 2.0 * 0.30 + 0.12)):   # 0.407
            _, tol, _ = fo.flight_surface([f], x, y, tol_min=0.25)
            np.testing.assert_allclose(tol, want, err_msg="rise %.3f, %s" % (f["rise"], f["source"]))

    def test_ramp_row_between_old_tolerance_and_floor_is_not_marked(self):
        f = ramp()
        z = live(f); z[26:34, 56] += 0.22
        mask, _ = detector(f, tol_min=0.25).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertFalse(mask.any())
        mask, _ = detector(f).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertTrue(mask[26:34, 56].all())                           # 0.22 m > 0.169 m
        z = live(f); put_box(z, 1.30, 0.0, 0.40, 0.50)
        mask, _ = detector(f, tol_min=0.25).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        X, Y = centres()
        self.assertTrue(mask[(np.abs(X - 1.30) <= 0.15) & (np.abs(Y) <= 0.15)].all())
        self.assertFalse(mask[~box_region(1.30, 0.0, 0.40)].any())


def body_at(x, y, yaw_deg=0.0, front=0.77, back=0.53, half=0.28):
    """Body polygon in the map frame, body frame at (x, y)."""
    c, s_ = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    p = np.array([[front, half], [front, -half], [-back, -half], [-back, half]])
    return p @ np.array([[c, s_], [-s_, c]]) + np.array([x, y])


def standing_plane(z, poly, x, y, pitch_deg, ground):
    """The mapper's body prior, written into z: the plane through `ground` at (x, y), falling by tan(pitch) along +x."""
    X, Y = centres(LIVE_X0, LIVE_Y0, LIVE_SHAPE)
    m = (X >= poly[:, 0].min()) & (X <= poly[:, 0].max()) & (Y >= poly[:, 1].min()) & (Y <= poly[:, 1].max())
    z[m] = ground - np.tan(np.radians(pitch_deg)) * (X[m] - x)
    return m


def top_stairs():
    """4 risers of 0.178 m, tread 0.31, first riser at s 0.4 (30 deg): the top floor (0.712) from x 1.33 on."""
    return stairs(s0=0.4, n=4, tread=0.31, rise=0.178, z_top=0.712)


class Body(unittest.TestCase):
    """The mapper's standing plane under the body is not a measurement. The robot at the top of 30 deg stairs heads back
    down (-x), pitched 8.5 deg: at the nose the plane is 0.37 .. 0.39 m above the tread, over rise + margin (0.30)."""

    def setUp(self):
        self.f = top_stairs()
        self.x, self.y = 1.30, 0.0
        self.poly = body_at(self.x, self.y, 180.0)                       # nose at x 0.53, tail at x 1.83
        self.z = live(self.f)
        self.under = standing_plane(self.z, self.poly, self.x, self.y, -8.5, 0.66)     # rises towards +x (the tail)

    def test_the_plane_reads_as_an_obstacle_without_the_body(self):
        mask, _ = detector(self.f).update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        X, Y = centres()
        self.assertTrue(mask[(X > 0.55) & (X < 0.70) & (np.abs(Y) < 0.2)].all())

    def test_cells_under_the_body_are_not_read(self):
        det = detector(self.f)
        for k in range(5):
            mask, changed = det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0 + 0.2 * k, body=self.poly)
            self.assertFalse(mask.any())
            self.assertFalse(changed)
        self.assertGreater(det.body_cells, 100)

    def test_a_box_ahead_of_the_nose_is_still_marked(self):
        put_box(self.z, 0.25, 0.0, 0.30, 0.50)                           # 0.13 m ahead of the nose, past the margin
        mask, _ = detector(self.f).update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=self.poly)
        X, Y = centres()
        self.assertTrue(mask[(np.abs(X - 0.25) <= 0.10) & (np.abs(Y) <= 0.10)].all())
        self.assertFalse(mask[X > 0.47].any())

    def test_the_margin_keeps_the_rim_of_the_plane_out(self):
        # the caller's pose is a cycle newer than the mapper's: the plane sticks 0.10 m out at the nose
        poly = body_at(self.x + 0.10, self.y, 180.0)
        mask, _ = detector(self.f).update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=poly)
        self.assertFalse(mask.any())
        mask, _ = detector(self.f, body_margin=0.0).update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=poly)
        self.assertTrue(mask.any())

    def test_a_mark_made_before_the_body_covered_it_is_held(self):
        det = detector(self.f, hold_s=30.0)
        z = live(self.f); put_box(z, 0.70, 0.0, 0.30, 0.50)
        det.update(z, (LIVE_X0, LIVE_Y0), RES, 100.0)
        X, Y = centres()
        core = (np.abs(X - 0.70) <= 0.10) & (np.abs(Y) <= 0.10)
        mask, _ = det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 110.0, body=self.poly)
        self.assertTrue(mask[core].all())
        mask, _ = det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 131.0, body=self.poly)
        self.assertFalse(mask.any())

    def test_cells_under_the_body_do_not_count_as_clear(self):
        det = detector(self.f, hold_s=30.0, clear_s=2.0)
        z = live(self.f); put_box(z, 0.70, 0.0, 0.30, 0.50)
        det.update(z, (LIVE_X0, LIVE_Y0), RES, 100.0)
        clean = live(self.f)
        X, Y = centres()
        core = (np.abs(X - 0.70) <= 0.10) & (np.abs(Y) <= 0.10)
        for t in (101.0, 103.5, 106.0):
            mask, _ = det.update(clean, (LIVE_X0, LIVE_Y0), RES, t, body=self.poly)
        self.assertTrue(mask[core].all())
        for t in (107.0, 109.5):                                         # body gone, heights unchanged: unmeasured
            mask, _ = det.update(clean, (LIVE_X0, LIVE_Y0), RES, t)
        self.assertTrue(mask[core].all())
        measured = clean + np.float32(0.004)                             # a changed height is a measurement
        for t in (110.0, 112.5):
            mask, _ = det.update(measured, (LIVE_X0, LIVE_Y0), RES, t)
        self.assertFalse(mask.any())

    def test_turned_body_is_placed_by_its_heading(self):
        poly = body_at(1.30, 0.0, 90.0)                                  # across the flight: x 1.02 .. 1.58, y -0.53 .. 0.77
        z = live(self.f)
        put_box(z, 1.30, 0.20, 0.30, 0.50)                               # under the turned body
        put_box(z, 0.70, 0.20, 0.30, 0.50)                               # where a body along the flight would be
        mask, _ = detector(self.f).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=poly)
        X, Y = centres()
        self.assertFalse(mask[(np.abs(X - 1.30) <= 0.10) & (np.abs(Y - 0.20) <= 0.10)].any())
        self.assertTrue(mask[(np.abs(X - 0.70) <= 0.10) & (np.abs(Y - 0.20) <= 0.10)].all())

    def test_without_a_pose_the_disc_around_the_map_centre(self):
        z = live(self.f)
        standing_plane(z, body_at(1.01, 0.01, 180.0), 1.01, 0.01, -10.0, 0.706)
        mask, _ = detector(self.f).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0)
        self.assertTrue(mask.any())
        mask, _ = detector(self.f).update(z, (LIVE_X0, LIVE_Y0), RES, 10.0, body_radius=float(np.hypot(0.77, 0.28)))
        self.assertFalse(mask.any())

    def test_the_plane_left_behind_is_not_read_until_the_mapper_measures_it(self):
        det = detector(self.f)
        det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=self.poly)
        moved = body_at(self.x, self.y + 0.45, 180.0)
        X, Y = centres()
        behind = (X > 0.55) & (X < 0.70) & (Y > -0.25) & (Y < 0.0)       # the old plane, now beside the body
        for t in (10.2, 10.4, 11.0, 20.0, 60.0):
            mask, _ = det.update(self.z, (LIVE_X0, LIVE_Y0), RES, t, body=moved)
            self.assertFalse(mask.any(), "t %.1f" % t)
        self.assertGreater(det.body_cells, 0)
        fresh = detector(self.f)                                         # control: no memory of the body
        mask, _ = fresh.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=moved)
        self.assertTrue(mask[behind].all())

    def test_a_cell_the_body_left_is_read_again_once_it_is_measured(self):
        det = detector(self.f)
        det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=self.poly)
        moved = body_at(self.x, self.y + 0.45, 180.0)
        det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.2, body=moved)
        det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 11.0, body=moved)
        X, Y = centres()
        core = (np.abs(X - 0.62) <= 0.07) & (np.abs(Y + 0.12) <= 0.07)
        z = self.z.copy()
        m = put_box(z, 0.62, -0.12, 0.20, 0.0)                           # a measured box, 0.05 m off the plane's height
        z[m] += 0.05
        mask, _ = det.update(z, (LIVE_X0, LIVE_Y0), RES, 11.2, body=moved)
        self.assertTrue(mask[core].all())
        clean = live(self.f)
        det2 = detector(self.f)
        det2.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=self.poly)
        det2.update(self.z, (LIVE_X0, LIVE_Y0), RES, 11.0, body=moved)
        mask, _ = det2.update(clean, (LIVE_X0, LIVE_Y0), RES, 12.0, body=moved)
        self.assertFalse(mask.any())
        mask, _ = det2.update(self.z, (LIVE_X0, LIVE_Y0), RES, 12.2, body=moved)       # now a measurement
        self.assertTrue(mask.any())

    def test_the_mappers_last_write_is_tracked_while_the_cell_settles(self):
        # the mapper wrote the plane once more, 0.02 m higher, after the caller's last look under the body
        det = detector(self.f)
        det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=self.poly)
        moved = body_at(self.x, self.y + 0.45, 180.0)
        z = self.z.copy(); z[self.under] += 0.02
        for t in (10.2, 10.4, 10.8, 12.0, 30.0):
            mask, _ = det.update(z, (LIVE_X0, LIVE_Y0), RES, t, body=moved)
            self.assertFalse(mask.any(), "t %.1f" % t)

    def test_reset_and_clock_back_forget_the_plane(self):
        moved = body_at(self.x, self.y + 0.45, 180.0)
        for forget in ("reset", "clock"):
            det = detector(self.f)
            det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 100.0, body=self.poly)
            det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 101.0, body=moved)
            if forget == "reset":
                det.reset(); t = 102.0
            else:
                t = 50.0
            mask, _ = det.update(self.z, (LIVE_X0, LIVE_Y0), RES, t, body=moved)
            self.assertTrue(mask.any(), forget)

    def test_bad_polygons_are_no_body(self):
        det = detector(self.f)
        for bad in (np.zeros((2, 2)), np.full((4, 2), np.nan), []):
            mask, _ = det.update(self.z, (LIVE_X0, LIVE_Y0), RES, 10.0, body=bad)
            self.assertTrue(mask.any())                                  # a bad pose hides nothing
            det.reset()


class PriorData(unittest.TestCase):
    def test_obstacle_value_is_below_the_stairs_threshold(self):
        self.assertLess(fo.OBSTACLE, fo.STAIRS_MIN)
        grid = np.zeros((4, 4), np.int8); grid[1:3, :] = 100
        mask = np.zeros((4, 4), bool); mask[1, 1] = mask[0, 0] = True
        out = fo.prior_data(grid, mask)
        self.assertEqual(out.dtype, np.int8)
        self.assertEqual(int(out[1, 1]), fo.OBSTACLE)
        self.assertEqual(int(out[0, 0]), fo.OBSTACLE)                    # a grown mark beside the raster
        self.assertEqual(int(out[2, 2]), 100)
        self.assertEqual(int(grid[1, 1]), 100)


if __name__ == "__main__":
    unittest.main()
