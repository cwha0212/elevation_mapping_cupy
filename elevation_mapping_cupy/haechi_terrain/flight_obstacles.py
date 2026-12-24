"""Obstacles on registered flights (docs/design.md 17.27): anything on registered stairs or a registered ramp that was not
there at mapping time. The live judgement is overridden on a registered flight, so nothing else sees such an object.

The live elevation against the registered surface, per cell of the stairs prior raster:
  model   fitted stairs: treads; a ramp or a flight known from the walked trajectory alone: a straight line. Flat beyond
          both ends.
  offset  localisation error in z, per flight: median of live - model, limited to +-z_slack; 0 with fewer than
          offset_min_cells cells (a first glimpse is mostly the obstacle).
  rule    obstacle when live - model - offset > tolerance:
            fitted stairs      rise + margin        (a registration one riser off is not an obstacle)
            ramp               slope * slack + margin   (slack: the registered foot's error along the flight)
            trajectory only    rise + slope * traj_slack + margin
          tol_min raises the tolerance on every flight (0 = off): an object lower than that on a real ramp is then seen by
          nothing. Only what is HIGHER counts: a hole is the drop guard's business.
          Within clear_range of the robot (the centre of the live map) one reading marks a cell. Farther away body tilt
          gives single false readings: a cell must read over again onset_far_s .. 2 * onset_far_s after the first reading
          of its stretch (t_over), without a clear one in between; an unmeasured look keeps the stretch. When no update
          came in that window the first one after it counts however late, or a slow map would never mark a far obstacle.
          onset_far_s 0: at once everywhere.
  memory  a mark stays until measured within the tolerance for clear_s on end (clear_far_s beyond clear_range: the fused
          height of a box face moves around the tolerance), or until hold_s after it was last measured as an obstacle, so a
          flight is not closed for good. Needed because the lidars are blind beside the robot and the mapper forgets
          unseen stair cells. Forgotten when the clock goes back by more than 1 s and by reset().
  body    under the robot the mapper writes the plane of the body (body_prior), which can stand above the treads: read as
          heights it would be an obstacle under the robot's own footprint, and the robot could not leave. Cells within
          body_margin of the body (the mapper's pose is a cycle older than the caller's, marks are grown) read as not
          measured: no new mark, no clear reading, an earlier mark is held. body_radius, for a caller without a pose, is
          wider than the body: an obstacle first appearing within it is not marked until the robot has moved on.
          The plane stays behind when the body moves on, so a cell it left reads as not measured while its height is the
          one it had under the body (FILL_EPS, FILL_SETTLE_S). Rests on the mapper keeping an unmeasured cell's height
          (haechi.yaml: enable_drift_compensation false).
  shape   clusters of fewer than min_cells cells are dropped, the rest grown by `grow` cells.

Output: a bool mask on the raster; terrain_grid_node makes the cells lethal, terrain_global_node an inflated wall.
"""
import numpy as np

OBSTACLE = 30         # stairs prior value (100 = stairs, 0 = nothing); below STAIRS_MIN, so a reader without the rule sees
                      # 'not stairs' and keeps its live value
STAIRS_MIN = 50       # stairs prior values from here on are stair cells (terrain_grid_node)
FILL_EPS = 0.002      # [m] not 0: float32 map, re-referenced to the sensor z every cycle
FILL_SETTLE_S = 0.5   # [s] the height is still tracked after the body left: the mapper's last write under the body may be
                      # newer than the caller's last look


def _s_end(f):
    return float(f["s0"]) + (int(f["n"]) - 1) * float(f["tread"]) + 0.20


def flight_surface(flights, X, Y, margin=0.12, slack=0.15, traj_slack=0.30, tol_min=0.0):
    """(zm, tol, fid) at the points (X, Y) [m, map frame; any shape]: model height [m], tolerance above it [m], flight index
    (NaN, inf, -1 without flights). A point outside every flight takes the nearest one."""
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
        t = max(t, tol_min)
        take = d < best
        zm[take] = z[take]; tol[take] = t; fid[take] = k; best[take] = d[take]
    return zm, tol, fid


def prior_data(grid, mask):
    """Copy of the stairs prior (int8, 100 = stairs) with OBSTACLE at the mask cells."""
    out = np.array(grid, np.int8)
    out[mask] = OBSTACLE
    return out


class FlightObstacles:
    """Raster: lower-left corner x0, y0 [m], shape (H, W), cell side res [m]; `cells` bool (H, W): its stair cells, the only
    ones watched. The marks are remembered between updates."""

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
        self.onset_far_s = max(float(onset_far_s), 0.0)
        self.min_cells, self.grow, self.offset_min_cells = int(min_cells), int(grow), int(offset_min_cells)
        self.body_margin = max(float(body_margin), 0.0)
        self.body_cells = 0                                             # last update: cells left out for the body or its plane
        self.z_fill = np.full(self.shape, np.nan, np.float32)           # height the cell had under the body [m]; NaN = none
        self.t_body = np.full(self.shape, -np.inf)                      # last under the body [s]
        self.t_det = np.full(self.shape, -np.inf)       # last measured as an obstacle [s]
        self.t_clear = np.full(self.shape, np.nan)      # marked cell measured clear since [s]; NaN = it is not
        self.t_over = np.full(self.shape, np.nan)       # start of the stretch of readings over the tolerance [s]; NaN = none
        self.mask = np.zeros(self.shape, bool)
        self.offsets = {}                               # flight index -> z offset of the last update [m]
        self.last_now = None

    def reset(self):
        self.t_det[:] = -np.inf; self.t_clear[:] = np.nan; self.mask[:] = False; self.offsets = {}
        self.t_over[:] = np.nan
        self.z_fill[:] = np.nan; self.t_body[:] = -np.inf

    def _window(self, z, origin_xy, zres):
        """The raster slice a live map covers and the live heights at its cell centres (NaN outside); (None, None) without
        overlap."""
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
        """Window cells inside the polygon `body` ((k, 2) map-frame vertices, even-odd like the mapper's own test) or, without
        one, within body_radius of the live map's centre; grown by body_margin. None when neither is given."""
        ys = self.y0 + (np.arange(sl[0].start, sl[0].stop) + 0.5) * self.res
        xs = self.x0 + (np.arange(sl[1].start, sl[1].stop) + 0.5) * self.res
        poly = None if body is None else np.asarray(body, float).reshape(-1, 2)
        if poly is not None and len(poly) >= 3 and np.isfinite(poly).all():
            X, Y = np.meshgrid(xs, ys)
            inside = np.zeros(X.shape, bool)
            near = np.zeros(X.shape, bool)
            for k in range(len(poly)):
                ax, ay = poly[k]; bx, by = poly[(k + 1) % len(poly)]
                if ay != by:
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
        corner [m]; zres its cell side [m]; now [s] (the node clock). body: polygon in the map frame ((k, 2), k >= 3) or
        None; then body_radius [m] around the live map's centre counts. Returns (mask, changed)."""
        z = np.asarray(z, np.float32)
        now = float(now)
        prev = self.last_now
        if prev is not None and now < prev - 1.0:                        # a bag or the sim restarted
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
            # the body's plane stays in a cell it left until the mapper measures the cell
            left = ~under & np.isfinite(zf)
            settle = left & (now - tb < FILL_SETTLE_S) & (now >= tb)
            with np.errstate(invalid="ignore"):                          # live NaN: the mapper forgot the cell
                same = left & (settle | (np.abs(live - zf) <= FILL_EPS))
            track = under | settle
            zf[track] = live[track]
            zf[left & ~same] = np.nan
            skip = under | same
            if skip.any():
                self.body_cells = int((skip & self.cells[sl] & np.isfinite(live)).sum())
                live[skip] = np.nan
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
            held = t > now - self.hold_s
            with np.errstate(invalid="ignore"):                          # o NaN: no stretch
                age = now - o
                # void: older than 2 x onset_far_s although an earlier update came late enough to confirm it
                late = (prev - o >= self.onset_far_s) if prev is not None else False
                fresh = (age >= 0.0) & ~((age > 2.0 * self.onset_far_s) & late)
                o[over & ~fresh] = now
                o[clr] = np.nan
                det = over & (near | held | (now - o >= self.onset_far_s))
            t[det] = now; c[det] = np.nan
            clear = clr & np.isfinite(t)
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
        """Window cells within clear_range (inclusive) of the live map's centre = the robot."""
        cx = float(origin_xy[0]) + 0.5 * shape[1] * zres; cy = float(origin_xy[1]) + 0.5 * shape[0] * zres
        dy = self.y0 + (np.arange(sl[0].start, sl[0].stop) + 0.5) * self.res - cy
        dx = self.x0 + (np.arange(sl[1].start, sl[1].stop) + 0.5) * self.res - cx
        return dy[:, None] ** 2 + dx[None, :] ** 2 <= self.clear_range ** 2

    def _clear_time(self, near):
        """[s] a marked cell must be measured clear."""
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
