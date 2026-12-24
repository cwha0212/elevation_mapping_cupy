# Unit tests for the drop_filter plugin (docs/design.md sections 3 and 11). Skipped without cupy and a CUDA device.
# Most scenes are raycast from one viewpoint: the edges to find lie in its shadow, which a hand-filled map gets wrong.
import unittest

import numpy as np

try:
    import cupy as cp
except ImportError:
    cp = None


def _gpu_available():
    if cp is None:
        return False
    try:
        return cp.cuda.runtime.getDeviceCount() > 0
    except Exception:  # no driver or no device: cupy raises CUDARuntimeError
        return False


HAVE_GPU = _gpu_available()
if HAVE_GPU:
    # needs cupy; outside the try so that a broken module fails loudly
    from elevation_mapping_cupy.plugins.drop_filter import DropFilter

RES = 0.05
SENSOR_H = 0.74
N = 120  # published crop, 6 m
LAYERS = ["elevation", "variance", "is_valid", "traversability", "time", "upper_bound", "is_upper_bound", "sample_count"]
PARAMS = dict(  # design section 8
    min_drop=0.30, level_band=0.25, sensor_height=SENSOR_H, max_run=2.5, band_up=0.05, band_down=0.40, edge_gap=0.20,
    edge_min_samples=2, release_min_samples=3, back_step=0.10, face_min=0.05, face_slope=1.73, low_max_age=3.0,
    use_upper_bound=True, consistency=0.5, consistency_min_range=1.5, ray_clearance=0.15, ray_min_range=2.5,
    release_radius=0.10, release_step=0.20,
    reach_height=1.0, reach_slope=0.45, reach_tol=0.03, reach_dist=4.0, reach_range=2.5, reach_min_drivability=0.3,
)
TOL = 1e-4  # float32 heights


def grid(cells, res=RES):
    """Cell centres [m], sensor at index (cells - 1) / 2, row = y, col = x, as in the mapper."""
    k = (np.arange(cells) - 0.5 * (cells - 1)) * res
    return np.meshgrid(k, k)


XB, YB = grid(2 * N)  # scene (raycast input)
XC, YC = grid(N)      # published crop (filter input)


def raycast(Z, res=RES, sensor_h=SENSOR_H, chunk=1024):
    """The map one lidar snapshot leaves of a terrain: the 8 core layers of the centre n x n crop.

    Z: 2n x 2n surface height [m] above the robot's ground, sensor at (0, 0, sensor_h); map heights are Z - sensor_h.
    A point is hidden when its ray passes more than 1 cm below the surface of another cell. A hidden cell gets as upper
    bound the lowest ray to a visible point that crossed it, as in the mapper's visibility pass.
    """
    Z = np.asarray(Z, dtype=np.float64)
    big = Z.shape[0]
    n = big // 2
    half = 0.5 * (big - 1)
    X, Y = grid(big, res)
    tx, ty, tz = X.ravel(), Y.ravel(), Z.ravel()
    dist = np.maximum(np.hypot(tx, ty), 1e-9)
    step = 0.5 * res
    own = np.arange(big * big)
    chunks = [(lo, min(lo + chunk, big * big)) for lo in range(0, big * big, chunk)]

    def rays(lo, hi):
        """Per ray sample: the cell under it, its height, whether it counts."""
        k = np.arange(1, int(np.ceil(dist[lo:hi].max() / step)) + 1)
        f = k[None, :] * step / dist[lo:hi, None]  # fraction of the way to the target
        col = np.clip(np.floor(tx[lo:hi, None] * f / res + half + 0.5), 0, big - 1).astype(np.int64)
        row = np.clip(np.floor(ty[lo:hi, None] * f / res + half + 0.5), 0, big - 1).astype(np.int64)
        cell = row * big + col
        live = (f < 1.0) & (cell != own[lo:hi, None])
        z = sensor_h + (tz[lo:hi, None] - sensor_h) * f
        return cell, z, live

    visible = np.empty(big * big, dtype=bool)
    for lo, hi in chunks:
        cell, z, live = rays(lo, hi)
        visible[lo:hi] = ~(live & (z < tz[cell] - 0.01)).any(axis=1)
    ub = np.full(big * big, np.inf)
    for lo, hi in chunks:
        cell, z, live = rays(lo, hi)
        crossed = live & visible[lo:hi, None] & ~visible[cell]
        np.minimum.at(ub, cell[crossed], z[crossed])

    lo = (big - n) // 2
    crop = (slice(lo, lo + n), slice(lo, lo + n))
    vis = visible.reshape(big, big)[crop]
    z = Z[crop]
    u = ub.reshape(big, big)[crop]
    has_ub = ~vis & np.isfinite(u)
    m = np.zeros((8, n, n), dtype=np.float32)
    m[0] = np.where(vis, z - sensor_h, 0.0)
    m[1] = np.where(vis, 0.01, 1000.0)
    m[2] = vis
    m[3] = 1.0
    m[5] = np.where(vis, z - sensor_h, np.where(has_ub, u - sensor_h, 0.0))
    m[6] = has_ub
    m[7] = np.where(vis, 5.0, 0.0)
    return m


def known_map(Zc, sensor_h=SENSOR_H, age=0.0):
    """Every cell known at Zc (above the robot's ground), measured `age` seconds ago."""
    m = np.zeros((8,) + Zc.shape, dtype=np.float32)
    m[0] = Zc - sensor_h
    m[1] = 0.01
    m[2] = 1.0
    m[3] = 1.0
    m[4] = age
    m[5] = m[0]
    m[7] = 5.0
    return m


def run_filter(m, **overrides):
    p = dict(PARAMS, **overrides)
    n = m.shape[-1]
    out = DropFilter(cell_n=n, resolution=RES, **p)(
        cp.asarray(m), list(LAYERS), cp.zeros((0, n, n)), [], cp.zeros((0, n, n)), [], None)
    return cp.asnumpy(out)


def ramp_up(X, Y, centre=0.0, foot=0.5, slope=0.25, run=3.0, width=1.6):
    """A ramp rising along +x from x = foot, level beyond `run`, open on both sides to the robot's floor."""
    return np.where(np.abs(Y - centre) < 0.5 * width, slope * np.clip(X - foot, 0.0, run), 0.0)


def stairs_down(X, nose, rise=0.17, tread=0.30, steps=4):
    """Top floor at 0 up to x = nose, then `steps` risers down along +x."""
    return -rise * np.clip(np.floor((X - nose) / tread) + 1, 0, steps)


def open_side_stairs(X, Y, rise=0.17, tread=0.30, width=1.0, top_step=5):
    """Stairs up along +x, open on both sides to the floor (step 0), the robot on step 2: step k spans x in
    [(k - 2.5) tread, (k - 1.5) tread) at height (k - 2) rise."""
    k = np.clip(np.floor(X / tread + 0.5) + 2, 0, top_step)
    return np.where(np.abs(Y) < 0.5 * width, (k - 2) * rise, -2 * rise)


@unittest.skipUnless(HAVE_GPU, "drop_filter needs cupy and a CUDA device")
class DropFilterTest(unittest.TestCase):

    def test_platform_edge(self):
        """0.6 m edge 1.5 m ahead: marked from at most 0.10 m inside the edge on."""
        out = run_filter(raycast(np.where(XB < 1.5, 0.0, -0.6)))
        rows = np.abs(YC) <= 2.0
        edge = np.isclose(XC, 1.475) & rows
        band = (XC > 1.40) & (XC < 1.85) & rows
        self.assertTrue((out[edge] > 0).all())
        self.assertTrue((out[band] > 0).all())
        self.assertGreaterEqual(out[band].min(), PARAMS["min_drop"] - TOL)
        self.assertFalse((out[XC < 1.40] > 0).any())
        self.assertFalse((out[XC < 0.0] > 0).any())

    def test_blind_zone(self):
        """Only the patch under the robot is known up to the edge: the band lies at the edge, not against the patch."""
        m = raycast(np.where(XB < 1.5, 0.0, -0.6))
        patch = (np.abs(XC) <= 0.5) & (np.abs(YC) <= 0.3)
        blind = (XC < 1.5) & ~patch & ((np.hypot(XC, YC) < 1.2) | (np.abs(YC) <= 0.5))
        m[0][blind] = 0.0
        m[1][blind] = 1000.0
        m[2][blind] = 0.0
        m[5][blind] = 0.3 - SENSOR_H
        m[6][blind] = 1.0
        m[7][blind] = 0.0
        out = run_filter(m)
        rows = np.abs(YC) <= 0.3
        self.assertFalse((out[XC < 1.25] > 0).any())
        self.assertTrue((out[(XC > 1.45) & (XC < 1.5 + PARAMS["band_down"]) & rows] > 0).all())
        # rows where the floor is seen up to the edge: edge_gap changes nothing
        self.assertTrue((out[np.isclose(XC, 1.475) & (np.abs(YC) > 0.6) & (np.abs(YC) <= 2.0)] > 0).all())

    def test_far_blind_edge(self):
        """Nothing seen for 0.6 m before an edge 3.6 m ahead: the grazing ray is face_min below the surface only ~0.25 m
        past the edge, so the band must be anchored farther back than edge_gap."""
        m = raycast(np.where(XB < 3.6, 0.0, -0.6))
        blind = (XC > 3.0) & (XC < 3.6) & (np.abs(YC) <= 0.5)
        m[0][blind] = 0.0
        m[1][blind] = 1000.0
        m[2][blind] = 0.0
        m[5][blind] = 0.3 - SENSOR_H
        m[6][blind] = 1.0
        m[7][blind] = 0.0
        out = run_filter(m)
        rows = np.abs(YC) <= 0.3
        self.assertTrue((out[np.isclose(XC, 3.575) & rows] > 0).all())
        self.assertFalse((out[(XC < 3.0) & rows] > 0).any())

    def test_tall_drop_ub(self):
        """1.2 m drop whose floor is seen only outside the map: the upper bound alone proves it."""
        m = raycast(np.where(XB < 2.0, 0.0, -1.2))
        self.assertFalse((m[2][XC > 2.0] > 0.5).any(), "scene: the lower floor must stay unseen inside the map")
        out = run_filter(m)
        rows = np.abs(YC) <= 2.0
        edge = np.isclose(XC, 1.975) & rows
        band = (XC > 1.90) & (XC < 2.35) & rows
        self.assertTrue((out[edge] > 0).all())
        self.assertTrue((out[band] > 0).all())
        self.assertGreaterEqual(out[band].min(), PARAMS["min_drop"] - TOL)

    def test_flat_floor(self):
        """Known cells read level (0.0) except a two-cell rim at the map border."""
        m = raycast(np.zeros_like(XB))
        out = run_filter(m)
        self.assertFalse((out > 0).any())
        known = m[2] > 0.5
        self.assertGreater(np.mean(out[known] == 0.0), 0.9)

    def test_curb_0_15(self):
        """The step filter's business, not a drop."""
        out = run_filter(raycast(np.where(XB < 1.0, 0.0, -0.15)))
        self.assertFalse((out > 0).any())

    def test_boundary(self):
        """min_drop is inclusive: 0.30 m is a drop."""
        edge = np.isclose(XC, 0.975) & (np.abs(YC) <= 1.0)
        for drop, detected in ((0.29, False), (0.30, True)):
            with self.subTest(drop=drop):
                out = run_filter(known_map(np.where(XC < 1.0, 0.0, -drop)))
                if detected:
                    self.assertTrue((out[edge] > 0).all())
                else:
                    self.assertFalse((out > 0).any())

    def test_stairs_top_far(self):
        """The treads hide behind the nose and the flight reads as a drop. Intended: the registered stairs lane handles
        it downstream (design section 7)."""
        out = run_filter(raycast(stairs_down(XB, nose=2.0)))
        near_nose = (np.abs(XC - 2.0) <= 0.15) & (np.abs(YC) <= 1.0)
        self.assertTrue((out[near_nose] > 0).any())

    def test_stairs_top_near(self):
        """The first visible tread stops every walk. The release half runs on the fully observed flight: one viewpoint at
        0.74 m never sees a 0.30 m tread whole."""
        out = run_filter(raycast(stairs_down(XB, nose=0.9)))
        self.assertFalse((out > 0).any())

        out = run_filter(known_map(stairs_down(XC, nose=0.9)))
        self.assertFalse((out > 0).any())
        tread_centre = (np.isclose(XC, 1.025) | np.isclose(XC, 1.075)) & (np.abs(YC) <= 2.0)
        self.assertTrue((out[tread_centre] == 0.0).all())

    def test_stairs_open_side(self):
        """Side edges within the level band: the robot's own step (falls 0.34 m) and the next one up (0.51 m)."""
        out = run_filter(raycast(open_side_stairs(XB, YB)))
        side = np.isclose(np.abs(YC), 0.475)
        own_step = side & (XC > -0.10) & (XC < 0.10)
        next_step = side & (XC > 0.20) & (XC < 0.40)
        centre = (np.abs(YC) <= 0.20) & (XC > -0.45) & (XC < 1.65)
        self.assertTrue((out[own_step] > 0).all())
        self.assertTrue((out[next_step] > 0).all())
        self.assertFalse((out[centre] > 0).any())

    def test_low_wall_planter(self):
        """Shadows of a 0.45 m planter (top above the level band) and a thin 0.20 m wall (top fails back_step)."""
        Z = np.zeros_like(XB)
        Z[(np.abs(XB - 1.3) < 0.3) & (np.abs(YB) < 0.3)] = 0.45
        Z[(np.abs(YB - 1.05) < 0.05) & (np.abs(XB) < 1.5)] = 0.20
        out = run_filter(raycast(Z))
        self.assertFalse((out > 0).any())

    def test_level_boundary(self):
        """A slab ending in a 0.60 m drop: its top at +0.25 m is inside the level band, +0.26 m is not."""
        edge = np.isclose(XC, 1.475) & (np.abs(YC) <= 1.0)
        for top, detected in ((0.25, True), (0.26, False)):
            with self.subTest(top=top):
                Z = np.where(XB < 0.5, 0.0, np.where(XB < 1.5, top, top - 0.60))
                out = run_filter(raycast(Z))
                if detected:
                    self.assertTrue((out[edge] > 0).all())
                else:
                    self.assertFalse((out > 0).any())

    def test_stale_ring(self):
        """After a z jump everything beyond 1 m is 0.35 m lower and 5 s old: no evidence; measured just now it is."""
        outer = np.hypot(XC, YC) > 1.0
        Zc = np.where(outer, -0.35, 0.0)
        out = run_filter(known_map(Zc, age=np.where(outer, 5.0, 0.0)))
        self.assertFalse((out > 0).any())
        out = run_filter(known_map(Zc))
        self.assertTrue((out > 0).any())

    def test_consistency(self):
        """A 0.35 m lower cell right behind an edge 2.0 m out is not evidence: the edge would hide 0.93 m of floor."""
        out = run_filter(known_map(np.where(XC < 2.0, 0.0, -0.35)))
        self.assertFalse((out > 0).any())

    def _punch(self, m, holes, bound):
        """Make the cells `holes` unknown, with an upper bound `bound` [m] above the robot's ground."""
        m[0][holes] = 0.0
        m[1][holes] = 1000.0
        m[2][holes] = 0.0
        m[5][holes] = bound - SENSOR_H
        m[6][holes] = 1.0
        m[7][holes] = 0.0
        return m

    def test_far_floor_low_bounds(self):
        """Rays 0.35 m too low (the body rocked) left bounds on a flat floor: the ray to such a cell runs through the
        measured floor before it, so the bound is no evidence. Control: without the ray test it is a drop."""
        i, j = np.indices(XC.shape)
        holes = (XC > 2.6) & (XC < 2.95) & (np.abs(YC) <= 1.0) & ((i + j) % 3 == 0)
        m = self._punch(raycast(np.zeros_like(XB)), holes, -0.35)
        self.assertFalse((run_filter(m) > 0).any())
        self.assertTrue((run_filter(m, ray_min_range=10.0) > 0).any())

    def test_floor_seam(self):
        """A ray went 0.40 m under the floor through a one-cell seam 2.7 m ahead (control: without the ray test)."""
        seam = np.isclose(XC, 2.725) & (np.abs(YC) <= 1.5)
        m = self._punch(raycast(np.zeros_like(XB)), seam, -0.40)
        self.assertFalse((run_filter(m) > 0).any())
        self.assertTrue((run_filter(m, ray_min_range=10.0) > 0).any())

    def test_ray_test_keeps_real_edges(self):
        """A 0.6 m edge whose floor is seen and a 1.2 m edge proven by bounds alone: same marks with and without it."""
        for Z in (np.where(XB < 1.5, 0.0, -0.6), np.where(XB < 2.0, 0.0, -1.2)):
            m = raycast(Z)
            a, b = run_filter(m), run_filter(m, ray_min_range=10.0)
            self.assertTrue((a > 0).any())
            np.testing.assert_array_equal(a > 0, b > 0)

    def test_near_evidence_skips_ray_test(self):
        """A bound right behind an edge, left from an earlier viewpoint: nearer than ray_min_range it counts, or the bands
        around the top of a flight would be lost."""
        m = known_map(np.zeros_like(XC))
        m = self._punch(m, XC > 1.8, -0.6)
        m[6][XC > 2.3] = 0.0
        edge = np.isclose(XC, 1.775) & (np.abs(YC) <= 0.5)
        self.assertTrue((run_filter(m)[edge] > 0).all())
        self.assertFalse((run_filter(m, ray_min_range=0.0)[edge] > 0).any())

    def test_ramp_rim_ahead(self):
        """The rim of a 14 deg ramp is a drop of 0.30 m from x = 1.7 m on, above the level band: only following the
        surface up the ramp finds it."""
        m = raycast(ramp_up(XB, YB))
        rim = (XC > 1.7) & (XC < 2.0) & (np.abs(YC) > 0.7) & (np.abs(YC) < 0.85)
        self.assertFalse((run_filter(m, reach_height=0.0)[XC > 1.6] > 0).any())
        out = run_filter(m)
        self.assertTrue((out[rim & (YC > 0)] > 0).any())
        self.assertTrue((out[rim & (YC < 0)] > 0).any())
        self.assertFalse((out[(np.abs(YC) < 0.5) & (XC > 0.0) & (XC < 2.9)] > 0).any())

    def test_ramp_rim_from_its_own_side(self):
        """The ramp 1.8 m to the left: the floor at its near side is seen directly, so no shadow test applies."""
        m = raycast(ramp_up(XB, YB, centre=1.8))
        out = run_filter(m)
        rim = (XC > 1.8) & (XC < 2.2) & (YC > 0.95) & (YC < 1.1)             # 0.33 .. 0.42 m high, within reach_range
        self.assertGreaterEqual(int((out[rim] > 0).sum()), 8)
        self.assertFalse((run_filter(m, reach_height=0.0)[rim] > 0).any())

    def test_off_level_edge_bands_the_rim_only(self):
        """Beyond a rim above the robot's level lies the robot's own floor: the band is measured cells of the raised
        surface only."""
        for centre in (0.0, 1.8):
            with self.subTest(centre=centre):
                m = raycast(ramp_up(XB, YB, centre=centre))
                band = run_filter(m) > 0
                self.assertTrue(band.any())
                self.assertTrue((m[2][band] > 0.5).all())
                self.assertTrue((m[0][band] + SENSOR_H > 0.25).all())

    def test_unseen_top_above_the_sensor_is_not_a_void(self):
        """A rim 0.04 m under the sensor, 1.3 m unseen behind it, then cells bounded at floor height: the sensor cannot
        look down on that rim, so "unseen behind it" is no shadow."""
        Z = np.clip(0.4 * (XC + 0.25), 0.0, 0.70)
        m = known_map(Z)
        unseen = XC > 1.5
        m[2][unseen] = 0.0
        m[7][unseen] = 0.0
        bound = unseen & (XC > 2.8)
        m[5][bound] = -SENSOR_H
        m[6][bound] = 1.0
        for reach_height in (1.0, 0.0):
            with self.subTest(reach_height=reach_height):
                self.assertFalse((run_filter(m, reach_height=reach_height) > 0).any())
        # with the bound right behind the rim it is a real drop
        near = unseen & (XC < 1.7)
        m[5][near] = -SENSOR_H
        m[6][near] = 1.0
        band = run_filter(m) > 0
        self.assertTrue(band[np.isclose(XC, 1.475) & (np.abs(YC) < 1.0)].all())
        self.assertFalse(band[unseen].any())

    def test_reach_range(self):
        """For followed surfaces only: edges at the robot's level count at any range (test_far_blind_edge)."""
        m = raycast(ramp_up(XB, YB))
        band = run_filter(m, reach_range=2.0) > 0
        self.assertTrue(band[(XC > 1.7) & (XC < 1.85)].any())
        self.assertFalse(band[np.hypot(XC, YC) > 2.0 + 2 * RES].any())
        self.assertTrue((run_filter(m) > 0)[np.hypot(XC, YC) > 2.0 + 2 * RES].any())

    def test_reach_stops_at_a_step(self):
        """No drops around a 0.45 m planter or a slab 0.26 m up: the robot's ground does not continue into them."""
        Z = np.zeros_like(XB)
        Z[(np.abs(XB - 1.3) < 0.3) & (np.abs(YB) < 0.3)] = 0.45
        self.assertFalse((run_filter(raycast(Z)) > 0).any())
        Z = np.where(XB < 0.5, 0.0, np.where(XB < 1.5, 0.26, 0.26 - 0.60))
        self.assertFalse((run_filter(raycast(Z)) > 0).any())

    def test_reach_not_over_undrivable_ground(self):
        """Cells below reach_min_drivability (sloping vegetation) are not followed over; unjudged cells (NaN) are."""
        m = raycast(ramp_up(XB, YB))
        n = m.shape[-1]
        rim = (XC > 1.7) & (XC < 2.0) & (np.abs(YC) > 0.7) & (np.abs(YC) < 0.85)
        for score, found in ((0.1, False), (np.nan, True), (0.9, True)):
            with self.subTest(score=score):
                d = np.full((1, n, n), 1.0, dtype=np.float32)
                d[0][(XC > 0.5) & (np.abs(YC) < 0.8)] = score
                out = cp.asnumpy(DropFilter(cell_n=n, resolution=RES, **PARAMS)(
                    cp.asarray(m), list(LAYERS), cp.asarray(d), ["drivability"], cp.zeros((0, n, n)), [], None))
                self.assertEqual(bool((out[rim] > 0).any()), found)

    def test_bad_params(self):
        for bad in (dict(min_drop=-0.1), dict(release_step=0.3), dict(edge_gap=0.40), dict(edge_gap=-0.05),
                    dict(face_min=0.35), dict(ray_clearance=0.30), dict(ray_clearance=0.0), dict(ray_min_range=-1.0),
                    dict(reach_height=0.10), dict(reach_slope=3.0), dict(reach_tol=-0.01), dict(reach_range=-1.0)):
            with self.subTest(**bad), self.assertRaises(ValueError):
                DropFilter(cell_n=N, resolution=RES, **dict(PARAMS, **bad))


if __name__ == "__main__":
    unittest.main()
