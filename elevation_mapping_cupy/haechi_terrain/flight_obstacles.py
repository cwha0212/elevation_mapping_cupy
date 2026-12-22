"""Obstacles on registered flights (docs/design.md 17.27): a box, a person, anything standing on registered stairs or on a
registered ramp that was not there at mapping time. Plain python + numpy (+ scipy.ndimage for the cluster step), no ROS:
tests/test_flight_obstacles.py tests it.

Why it is needed. On a registered flight the live judgement is thrown away on purpose: the safety layer calls every riser
lethal, so terrain_grid_node writes every registered stair cell at stairs_cost whatever the live map says, and
stairs_scan_filter removes the /scan beams that end on a flight. A box on the stairs was therefore a cell of cost 8 in the
local grid, in the global grid and for the route planner: the robot walked into it.

Signal: the live elevation against the registered surface, per cell of the stairs prior raster (0.05 m).
  model   fitted stairs: z_bot + rise * (risers passed at s); a ramp, and a flight registered from the walked trajectory
          alone (its risers are not known): the straight line z_bot .. z_top over s0 .. s_end. Flat at z_bot before the foot
          and at z_top beyond the head (the end margins, landings and hump tops of the raster); a cell outside every
          flight takes the nearest flight.
  offset  the map-frame z of the live map against the file's (localisation error in z): per flight the median of
          live - model over its measured cells, cells above the tolerance left out, limited to +-z_slack; 0 with fewer
          than offset_min_cells cells (a first glimpse of the flight is mostly the obstacle that sticks out of it).
  rule    obstacle when live - model - offset > tolerance:
            fitted stairs      rise + margin        (a registration one riser off, anywhere on the flight, is not an obstacle)
            ramp               slope * slack + margin   (slack: the registered foot's error along the flight)
            trajectory only    rise + slope * traj_slack + margin
          and at least tol_min on every flight when that is set (default 0: off). Low stairs registered as a ramp stand
          up to 0.09 m above its plane and a flight fitted with too small a rise stands above its model: near the robot
          their readings came within 0.02 m of the tolerance (once 0.015 m over it, 3 cells). tol_min 0.25 (rise +
          margin on 0.13 m risers) leaves them 0.03 m and more, but an object lower than tol_min above a real ramp is
          then no obstacle, and nothing else sees it on a registered flight: so it is off unless the site needs it.
          Only what is HIGHER counts: a hole is the drop guard's business. So the lowest obstacle found is rise +
          margin above its tread (0.26 m on 0.14 m risers), 0.17 m on a 18 deg ramp; a lower one reads as one more
          riser.
          Within clear_range of the robot (the centre of the live map) a cell is an obstacle in the first update that
          reads it over the tolerance. Farther away a cell is measured rarely and reads over for an update or two while
          the body tilts (probably lidar points placed with a pose a little late: 1.4 deg x 5 m = 0.12 m); remembered,
          such single readings add up to clusters. So a far cell is an obstacle only when it reads over again at least
          onset_far_s and at most 2 * onset_far_s after the first reading over of its stretch (t_over), with no clear
          reading in between. A clear reading ends the stretch, an unmeasured look keeps it, a stretch older than
          2 * onset_far_s is void and the next reading over starts a new one. Void only when an earlier update already
          came onset_far_s or more after the stretch began (the cell was not measured then): when no update came in
          that window at all (a slow or stalled map, an onset_far_s below the map period) the first one after it counts
          however late, or a far obstacle read over in every update would never be marked. onset_far_s 0: an obstacle
          at once everywhere.
  memory  a cell stays an obstacle until the live map has measured it within the tolerance for clear_s on end, or until
          hold_s after it was last measured as one. Beside the robot the lidars do not see (blind zone) and on stairs the
          mapper forgets unseen cells after 2 s: without the memory the box the robot is passing would turn back into
          stairs. hold_s ends a mark nobody looks at any more (a person who walked off while the robot was elsewhere), so a
          flight is not closed for good. clear_s: from the floor only the front face of a box on the stairs is seen (its
          top is above the lidars) and the height the mapper fuses there moves around the tolerance: without it the mark
          went on and off every 0.2 .. 4 s (Isaac fto201 / fto202, 2026-12-16) and the route with it. Farther than
          clear_range from the robot (the centre of the live map) the time is clear_far_s: from 4.9 m the face read
          within the tolerance for up to 4 s at a time. A reading over the tolerance refreshes a marked cell at once, near
          or far, and never counts as clear (also where it marks nothing: far, before onset_far_s). The marks and the
          stretches are forgotten when the clock goes back by more than 1 s (a bag or the sim restarted) and by reset().
  body    the cells under the robot's own body are not measurements: the lidars never see them and the mapper writes the
          plane of the body there (body_prior). Where the body is not parallel to the flight that plane is not the
          flight: at the top of 30 deg stairs, the robot pitched 10 deg with its nose over the steps, it stood 0.31 ..
          0.44 m above the treads under the nose (Isaac ds1027_1f, 2026-12-17). Read as live heights those cells were
          an obstacle under the robot's own footprint, kept as a wall by the body-margin rule (it reaches out of the
          margin) and renewed in every update for as long as the robot stood there: the controller found every
          trajectory in collision at its first step and the robot never left. update(body=...) takes the body polygon
          in the map frame; the cells inside it, and within body_margin of it (the mapper's pose is a cycle older than
          the caller's, the marks are grown by `grow`), read as not measured: no new mark, no clear reading, and a mark
          made before the body covered the cell is held as for any unseen cell. Nothing else can stand where the body
          is. update(body_radius=...) is the same for a caller that has no pose: the disc of that radius around the
          centre of the live map (the mapper centres it on the body frame); wider than the body, so an obstacle that
          first appears within that distance beside the robot is not marked until the robot has moved on.
          The plane stays behind when the body moves on: the mapper overwrites it only with a measurement, and beside
          the body the lidars measure little (blind zone). Turning on the spot at that stair top left the plane of the
          earlier heading 0.2 m beside the nose, 0.3 .. 0.45 m over the treads: with the polygon alone the mark was
          still there, touching the footprint. So a cell the body has left keeps reading as not measured for as long
          as its live height is the one it had under the body (within FILL_EPS; tracked for FILL_SETTLE_S after the
          body left, the mapper's last write may be a cycle newer than the caller's last look). The first measurement
          the mapper fuses there moves the height and the cell is read again; so is a cell the mapper forgot (it is
          then not measured anyway). Rests on the mapper keeping an unmeasured cell's height (haechi.yaml:
          enable_drift_compensation false; the map moves by whole cells); where it does not, the cell is read at once
          as before this rule.
  shape   marks in clusters of fewer than min_cells cells are dropped (one flickering cell), the rest grown by `grow` cells.

Output: a bool mask on the raster. stairs_prior_publisher writes OBSTACLE into the stairs prior at those cells (prior_data);
terrain_grid_node makes them lethal instead of stairs_cost, terrain_global_node makes them a wall (100, inflated: the
planner then keeps the body off the obstacle and finds the flight closed when the body does not fit beside it).
"""
import numpy as np

OBSTACLE = 30         # stairs prior value of an obstacle cell (100 = stairs, 0 = nothing; a reader without the rule sees
                      # 'not stairs' and keeps its live value there)
STAIRS_MIN = 50       # stairs prior values from here on are stair cells (terrain_grid_node)
FILL_EPS = 0.002      # [m] a cell the body has left still holds the mapper's standing plane while its height is within
                      # this of the height it had under the body (float32 map, re-referenced to the sensor z every cycle)
FILL_SETTLE_S = 0.5   # [s] after the body left a cell its height is still tracked (the mapper's last write under the
                      # body may be newer than the caller's last look at it) and the cell not read


def _s_end(f):
    return float(f["s0"]) + (int(f["n"]) - 1) * float(f["tread"]) + 0.20


def flight_surface(flights, X, Y, margin=0.12, slack=0.15, traj_slack=0.30, tol_min=0.0):
    """Registered surface at the points (X, Y) [m, map frame; any shape]: (zm, tol, fid) = model height [m], tolerance
    above it [m] (at least tol_min, 0 = no floor) and the index of the flight the point belongs to (-1 and NaN / inf without
    flights). A point outside every flight footprint takes the nearest one, held flat beyond its ends."""
    X = np.asarray(X, float); Y = np.asarray(Y, float)
    zm = np.full(X.shape, np.nan); tol = np.full(X.shape, np.inf); fid = np.full(X.shape, -1, np.int32)
    best = np.full(X.shape, np.inf)
    for k, f in enumerate(flights):
        p0 = np.array(f["p0"], float)[:2]; ax = np.array(f["axis"], float)[:2]; lat = np.array(f["lat"], float)[:2]
        s0, n, tread, rise = float(f["s0"]), int(f["n"]), float(f["tread"]), float(f["rise"])
        z_bot, z_top = float(f["z_bot"]), float(f["z_top"])
        s = (X - p0[0]) * ax[0] + (Y - p0[1]) * ax[1]; l = (X - p0[0]) * lat[0] + (Y - p0[1]) * lat[1]
        se = _s_end(f)
        d = np.hypot(np.maximum(0.0, np.maximum(s0 - s, s - se)),
                     np.maximum(0.0, np.maximum(float(f["l_lo"]) - l, l - float(f["l_hi"]))))
        run = max(se - s0, 1e-3); slope = abs(z_top - z_bot) / run
        traj = f.get("source") == "trajectory"
        if traj or f.get("kind") == "ramp" or tread <= 0.0:
            z = z_bot + (z_top - z_bot) * np.clip((s - s0) / run, 0.0, 1.0)
            t = (rise + slope * traj_slack if traj else slope * slack) + margin
        else:
            z = z_bot + rise * np.clip(np.floor((s - s0) / tread) + 1.0, 0.0, float(n))
            t = rise + margin
        t = max(t, tol_min)                     # low stairs registered as a ramp, a flight fitted with too small a rise
        take = d < best
        zm[take] = z[take]; tol[take] = t; fid[take] = k; best[take] = d[take]
    return zm, tol, fid


def prior_data(grid, mask):
    """The stairs prior (int8, 100 = stairs) with OBSTACLE written at the obstacle cells."""
    out = np.array(grid, np.int8)
    out[mask] = OBSTACLE
    return out


class FlightObstacles:
    """Obstacle marks on the stairs prior raster (lower-left corner x0, y0 [m], shape (H, W), cell side res [m]; `cells`
    bool (H, W): the raster's stair cells, the only ones watched). update() takes one live elevation map and returns the
    marks; they are remembered between updates (module docstring)."""

    def __init__(self, flights, x0, y0, shape, res, cells, margin=0.12, slack=0.15, traj_slack=0.30, z_slack=0.15,
                 hold_s=30.0, min_cells=4, grow=1, offset_min_cells=150, clear_s=2.0, clear_range=2.5, clear_far_s=8.0,
                 onset_far_s=1.0, tol_min=0.0, body_margin=0.10):
        self.x0, self.y0, self.res = float(x0), float(y0), float(res)
        self.shape = tuple(shape)
        H, W = self.shape
        X, Y = np.meshgrid(self.x0 + (np.arange(W) + 0.5) * self.res, self.y0 + (np.arange(H) + 0.5) * self.res)
        self.zm, self.tol, self.fid = flight_surface(flights, X, Y, margin, slack, traj_slack, max(float(tol_min), 0.0))
        self.cells = np.asarray(cells, bool) & np.isfinite(self.zm)
        self.z_slack, self.hold_s, self.clear_s = float(z_slack), float(hold_s), float(clear_s)
        self.clear_range, self.clear_far_s = float(clear_range), max(float(clear_far_s), float(clear_s))
        self.onset_far_s = max(float(onset_far_s), 0.0)                 # negative = 0: at once everywhere
        self.min_cells, self.grow, self.offset_min_cells = int(min_cells), int(grow), int(offset_min_cells)
        self.body_margin = max(float(body_margin), 0.0)                 # [m] around the body polygon (module docstring)
        self.body_cells = 0                                             # registered cells left out as under the body or still
                                                                        # holding its plane, last update
        self.z_fill = np.full(self.shape, np.nan, np.float32)           # height the cell had under the body [m]; NaN = none
        self.t_body = np.full(self.shape, -np.inf)                      # when the cell was last under the body [s]
        self.t_det = np.full(self.shape, -np.inf)       # when the cell was last measured as an obstacle [s]
        self.t_clear = np.full(self.shape, np.nan)      # since when a marked cell has been measured clear [s]; NaN = it is not
        self.t_over = np.full(self.shape, np.nan)       # start of the cell's stretch of readings over the tolerance [s]; NaN = none
        self.mask = np.zeros(self.shape, bool)
        self.offsets = {}                               # flight index -> z offset used in the last update [m]
        self.last_now = None

    def reset(self):
        self.t_det[:] = -np.inf; self.t_clear[:] = np.nan; self.mask[:] = False; self.offsets = {}
        self.t_over[:] = np.nan
        self.z_fill[:] = np.nan; self.t_body[:] = -np.inf

    def _window(self, z, origin_xy, zres):
        """The raster slice a live map covers and the live heights sampled at its cell centres (NaN outside)."""
        H, W = self.shape
        h, w = z.shape
        wx0, wy0 = float(origin_xy[0]), float(origin_xy[1])
        j0 = max(0, int(np.floor((wx0 - self.x0) / self.res))); j1 = min(W, int(np.ceil((wx0 + w * zres - self.x0) / self.res)))
        i0 = max(0, int(np.floor((wy0 - self.y0) / self.res))); i1 = min(H, int(np.ceil((wy0 + h * zres - self.y0) / self.res)))
        if i0 >= i1 or j0 >= j1:
            return None, None
        jj = np.floor((self.x0 + (np.arange(j0, j1) + 0.5) * self.res - wx0) / zres).astype(np.int64)
        ii = np.floor((self.y0 + (np.arange(i0, i1) + 0.5) * self.res - wy0) / zres).astype(np.int64)
        okj = (jj >= 0) & (jj < w); oki = (ii >= 0) & (ii < h)
        live = np.full((i1 - i0, j1 - j0), np.nan, np.float32)
        if oki.any() and okj.any():
            live[np.ix_(oki, okj)] = z[np.ix_(ii[oki], jj[okj])]
        return np.s_[i0:i1, j0:j1], live

    def _under_body(self, sl, body, body_radius, shape, origin_xy, zres):
        """The window cells that are under the robot's body (module docstring, `body`): inside the polygon `body`
        ((k, 2) map-frame vertices, even-odd like the mapper's own test) or, without one, within body_radius of the
        centre of the live map; in both cases grown by body_margin. None when neither is given."""
        ys = self.y0 + (np.arange(sl[0].start, sl[0].stop) + 0.5) * self.res
        xs = self.x0 + (np.arange(sl[1].start, sl[1].stop) + 0.5) * self.res
        poly = None if body is None else np.asarray(body, float).reshape(-1, 2)
        if poly is not None and len(poly) >= 3 and np.isfinite(poly).all():
            X, Y = np.meshgrid(xs, ys)
            inside = np.zeros(X.shape, bool)
            near = np.zeros(X.shape, bool)                              # within body_margin of an edge
            for k in range(len(poly)):
                ax, ay = poly[k]; bx, by = poly[(k + 1) % len(poly)]
                if ay != by:                                            # a horizontal edge is never crossed
                    inside ^= ((ay > Y) != (by > Y)) & (X < (bx - ax) * (Y - ay) / (by - ay) + ax)
                if self.body_margin > 0.0:
                    ex, ey = bx - ax, by - ay
                    L2 = ex * ex + ey * ey
                    t = np.clip(((X - ax) * ex + (Y - ay) * ey) / L2, 0.0, 1.0) if L2 > 0.0 else 0.0
                    near |= (X - ax - t * ex) ** 2 + (Y - ay - t * ey) ** 2 <= self.body_margin ** 2
            return inside | near
        if body_radius is not None and np.isfinite(body_radius) and body_radius > 0.0:
            cx = float(origin_xy[0]) + 0.5 * shape[1] * zres; cy = float(origin_xy[1]) + 0.5 * shape[0] * zres
            r = float(body_radius) + self.body_margin
            return (ys - cy)[:, None] ** 2 + (xs - cx)[None, :] ** 2 <= r * r
        return None

    def update(self, z, origin_xy, zres, now, body=None, body_radius=None):
        """z (h, w): live elevation, row = y, column = x, absolute map-frame z, NaN = not measured; origin_xy its lower-left
        corner [m]; zres its cell side [m]; now [s] (the node clock). body: the robot's body polygon in the map frame
        ((k, 2), k >= 3) or None; body_radius [m]: without a polygon, the radius around the live map's centre that the
        body covers (module docstring, `body`). Returns (mask, changed)."""
        z = np.asarray(z, np.float32)
        now = float(now)
        prev = self.last_now                                             # the update before this one (None: the first)
        if prev is not None and now < prev - 1.0:                        # the clock went back (a bag or the sim restarted)
            self.t_det[:] = -np.inf; self.t_clear[:] = np.nan; self.t_over[:] = np.nan
            self.z_fill[:] = np.nan; self.t_body[:] = -np.inf
        self.last_now = now
        sl, live = self._window(z, origin_xy, float(zres))
        self.body_cells = 0
        if sl is not None:
            under = self._under_body(sl, body, body_radius, z.shape, origin_xy, float(zres))
            zf = self.z_fill[sl]; tb = self.t_body[sl]
            if under is None:
                under = np.zeros(live.shape, bool)
            tb[under] = now
            # the body has left the cell: its plane is still there until the mapper measures the cell (module docstring)
            left = ~under & np.isfinite(zf)
            settle = left & (now - tb < FILL_SETTLE_S) & (now >= tb)
            with np.errstate(invalid="ignore"):                          # live NaN: the mapper forgot the cell
                same = left & (settle | (np.abs(live - zf) <= FILL_EPS))
            track = under | settle
            zf[track] = live[track]
            zf[left & ~same] = np.nan                                    # measured again, or forgotten: an ordinary cell
            skip = under | same
            if skip.any():
                self.body_cells = int((skip & self.cells[sl] & np.isfinite(live)).sum())
                live[skip] = np.nan                                      # the mapper's own plane, not a measurement
            cells = self.cells[sl]; fid = self.fid[sl]; tol = self.tol[sl]
            fin = cells & np.isfinite(live)
            r = np.where(fin, live - self.zm[sl], 0.0)
            self.offsets = {}
            for k in np.unique(fid[fin]):
                m = fin & (fid == k)
                off = 0.0
                if int(m.sum()) >= self.offset_min_cells:
                    med = float(np.median(r[m]))
                    low = m & (r - med <= tol)                           # the obstacle itself must not shift the offset
                    if low.any():
                        med = float(np.median(r[low]))
                    off = float(np.clip(med, -self.z_slack, self.z_slack))
                    r[m] -= off
                self.offsets[int(k)] = off
            over = fin & (r > tol)
            clr = fin & ~over
            near = self._near(sl, z.shape, origin_xy, float(zres))
            t = self.t_det[sl]; c = self.t_clear[sl]; o = self.t_over[sl]
            held = t > now - self.hold_s                                 # marked before this update, near or far
            with np.errstate(invalid="ignore"):                          # o NaN: no stretch
                age = now - o
                # void: older than 2 x onset_far_s although an earlier update came late enough to confirm it
                late = (prev - o >= self.onset_far_s) if prev is not None else False
                fresh = (age >= 0.0) & ~((age > 2.0 * self.onset_far_s) & late)
                o[over & ~fresh] = now                                   # a new stretch: the first, a void one, the
                                                                         # clock went back a little
                o[clr] = np.nan                                          # one clear reading ends it
                det = over & (near | held | (now - o >= self.onset_far_s))
            t[det] = now; c[det] = np.nan
            clear = clr & np.isfinite(t)                                 # a marked cell measured within the tolerance
            c[clear & np.isnan(c)] = now
            with np.errstate(invalid="ignore"):
                gone = clear & (now - c >= self._clear_time(near))
            t[gone] = -np.inf; c[gone] = np.nan
        active = self.t_det > now - self.hold_s
        mask = self._clusters(active)
        changed = not np.array_equal(mask, self.mask)
        self.mask = mask
        return mask, changed

    def _near(self, sl, shape, origin_xy, zres):
        """The window cells within clear_range of the live map's centre (the robot stands there), horizontally; a cell
        exactly at clear_range is near."""
        cx = float(origin_xy[0]) + 0.5 * shape[1] * zres; cy = float(origin_xy[1]) + 0.5 * shape[0] * zres
        dy = self.y0 + (np.arange(sl[0].start, sl[0].stop) + 0.5) * self.res - cy
        dx = self.x0 + (np.arange(sl[1].start, sl[1].stop) + 0.5) * self.res - cx
        return dy[:, None] ** 2 + dx[None, :] ** 2 <= self.clear_range ** 2

    def _clear_time(self, near):
        """How long a marked cell must be measured clear: clear_s near the robot (_near), clear_far_s beyond it."""
        if self.clear_far_s <= self.clear_s:
            return self.clear_s
        return np.where(near, self.clear_s, self.clear_far_s)

    def _clusters(self, active):
        """Marks in clusters of at least min_cells (8-connected), grown by `grow` cells."""
        out = np.zeros(self.shape, bool)
        if not active.any():
            return out
        from scipy import ndimage
        ii, jj = np.nonzero(active)
        g = max(self.grow, 0) + 1
        i0, i1 = max(int(ii.min()) - g, 0), min(int(ii.max()) + g + 1, self.shape[0])
        j0, j1 = max(int(jj.min()) - g, 0), min(int(jj.max()) + g + 1, self.shape[1])
        a = active[i0:i1, j0:j1]
        eight = np.ones((3, 3), bool)
        lab, n = ndimage.label(a, structure=eight)
        if n == 0:
            return out
        size = ndimage.sum(a, lab, index=np.arange(1, n + 1))
        keep = np.isin(lab, np.flatnonzero(size >= self.min_cells) + 1)
        if self.grow > 0 and keep.any():
            keep = ndimage.binary_dilation(keep, structure=eight, iterations=self.grow)
        out[i0:i1, j0:j1] = keep
        return out
