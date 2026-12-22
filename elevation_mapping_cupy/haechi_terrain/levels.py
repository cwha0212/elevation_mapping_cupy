"""Level map (docs/design.md 17.6.1): the ground height the robot has seen WHILE NAVIGATING, on a coarse grid, so that
the navigation stack can tell which level a 2D start or goal lies on (Nav2 fork: LevelRoutePlanner).

Live only (owner decision 2026-12-12): no height is saved at mapping time; the map starts empty at every navigation start
and after every clear_map. It is read at two points only (start and goal). It is no cost, no mask and no barrier: cells
near an edge are unknown, so it carries no edge information. Plain python + numpy, no ROS.

Source (terrain_global_node, level_source_topic): the 'elevation' layer of /elevation_mapping_node/elevation_map_raw
(absolute map-frame z, NaN = no measurement; gridmap_layer parses it). LiveLevelMap keeps it on a global grid at the
elevation map's resolution that grows as the robot moves, up to max_cells (1500) level cells a side (300 m at 0.20 m;
heights beyond are ignored, logged once); every finite observed cell overwrites the stored height.

Rule (build_level_map, LiveLevelMap.build): per `cell` (0.20 m) the k x k sub-cells (16 at 0.05 m); a cell is known when
at least `min_valid` (2) sub-cells are finite and their max - min <= `spread` (0.10 m: a cell across an edge is unknown);
its z is their median. The result is cropped to the known cells.

Published (terrain_global_node level_topic, /terrain/level_map, every 1.0 s): nav_msgs/OccupancyGrid, frame map,
transient-local reliable depth 1, info.resolution = 0.20, info.origin.position = (x0, y0, z0) (lower-left corner of cell
(0, 0); cell (i, j), row i along y, column j along x), data -1 = unknown else v = round((z - z0) / 0.10) in 0..100
(quantize). z0 is the lowest height of the 10 m window that holds the most known cells; heights outside z0 .. z0 + 10 m
are written unknown (quantize counts them). Nothing is published while the map is empty; a clear_map publishes it once all
unknown (the last geometry, or 1 x 1).

Query (query; the C++ planner implements the same rule): the cells whose centre lies within `radius` (0.30 m) of (x, y)
-- cells off the grid count as unknown --; at least `min_known` (50 %) of them known; at least `agree` (70 %) of the known
within `tol` (0.10 m) of their median z_m -> z_m, otherwise unknown (None). The median of an even count is the mean of the
two middle values (numpy). The fractions are compared with a 1e-9 slack (7 of 10 is 70 %).
"""
from collections import namedtuple

import numpy as np

CELL = 0.20          # level cell side [m]
DZ = 0.10            # height step of the published values [m]
SPREAD = 0.10        # max - min of a cell's sub-cells for it to be known [m]
MIN_VALID = 2        # finite sub-cells a known cell needs
TOP = 100            # largest published value (v = 0..TOP)
QUERY_RADIUS = 0.30  # [m]
MIN_KNOWN = 0.5
AGREE = 0.7
TOL = 0.10           # [m]
GROW = 10.0          # the live grid grows by about this much beyond what it has to hold [m]
MAX_CELLS = 1500     # largest side of the live grid [level cells] (300 m at 0.20 m)
_EPS = 1e-9

LevelMap = namedtuple("LevelMap", "x0 y0 res z")
LevelMap.__doc__ = """Level grid: z float (h, w) of absolute heights [m], NaN = unknown; row i along y, column j along x;
cell (i, j) spans x0 + j res .. x0 + (j + 1) res, y0 + i res .. y0 + (i + 1) res."""


# ------------------------------------------------------------------------------------------------ synthetic scenes
def paint(elev, x0, y0, res, poly, z):
    """Set the cells of a height grid (row = y, NaN = unseen; lower-left corner x0, y0; cell side res) whose centres lie
    inside the polygon `poly` ((x, y) vertices, either orientation, even-odd rule) to z. Returns elev (changed in place).
    For synthetic scenes: unit tests and the sim generator."""
    h, w = elev.shape
    X, Y = np.meshgrid(x0 + (np.arange(w) + 0.5) * res, y0 + (np.arange(h) + 0.5) * res)
    P = np.asarray(poly, float)
    inside = np.zeros((h, w), bool)
    for (xa, ya), (xb, yb) in zip(P, np.roll(P, -1, axis=0)):
        if ya == yb:
            continue                                   # a horizontal edge never crosses a horizontal ray
        crosses = (ya > Y) != (yb > Y)
        inside ^= crosses & (X < xa + (Y - ya) * (xb - xa) / (yb - ya))
    elev[inside] = z
    return elev


# ------------------------------------------------------------------------------------------------ the rule
def _cell_heights(blk, spread, min_valid):
    """Sub-cell heights (n, m) of n level cells -> their heights (n,), NaN = unknown (the rule in the module docstring)."""
    blk = np.asarray(blk, float)
    fin = np.isfinite(blk)
    hi = np.where(fin, blk, -np.inf).max(-1)
    lo = np.where(fin, blk, np.inf).min(-1)
    known = fin.any(-1) & (fin.sum(-1) >= min_valid) & (hi - lo <= spread + _EPS)
    z = np.full(len(blk), np.nan)
    if known.any():
        z[known] = np.nanmedian(blk[known], -1)
    return z


def _crop(z, x0, y0, cell):
    """LevelMap of the known cells' bounding box of the level grid z (lower-left corner x0, y0), or None."""
    known = np.isfinite(z)
    if not known.any():
        return None
    rows, cols = np.flatnonzero(known.any(1)), np.flatnonzero(known.any(0))
    r0, r1, c0, c1 = rows[0], rows[-1] + 1, cols[0], cols[-1] + 1
    return LevelMap(float(x0 + c0 * cell), float(y0 + r0 * cell), float(cell), z[r0:r1, c0:c1].copy())


def _subcells(res, cell):
    """Sub-cells per level cell side; ValueError when cell is not a multiple of res."""
    k = int(round(cell / res))
    if k < 1 or abs(k * res - cell) > 1e-6:
        raise ValueError("level cell %.3f m is not a multiple of the %.3f m height grid" % (cell, res))
    return k


def build_level_map(elev, x0, y0, res, cell=CELL, spread=SPREAD, min_valid=MIN_VALID):
    """Height grid (row = y, NaN = unseen; lower-left corner x0, y0 [m]; cell side res [m]) -> LevelMap on `cell` cells,
    cropped to its known cells, or None when no cell is known. Raises ValueError when cell is not a multiple of res."""
    elev = np.asarray(elev, float)
    if elev.ndim != 2:
        raise ValueError("height grid of shape %s" % (elev.shape,))
    k = _subcells(res, cell)
    h, w = elev.shape
    H, W = -(-h // k), -(-w // k)
    pad = np.full((H * k, W * k), np.nan)
    pad[:h, :w] = elev
    blk = pad.reshape(H, k, W, k).transpose(0, 2, 1, 3).reshape(H * W, k * k)
    return _crop(_cell_heights(blk, spread, min_valid).reshape(H, W), x0, y0, k * res)


# ------------------------------------------------------------------------------------------------ live accumulation
class LiveLevelMap:
    """The level map of what the robot has seen while navigating (terrain_global_node).

    update() writes every finite height of a window (the elevation map) into a global grid at the window's resolution
    (float32, NaN = never seen; it grows by whole level cells, about `grow` m beyond what it has to hold, and its cell
    boundaries follow the first window's); a later value overwrites an earlier one. build() applies the rule of
    build_level_map to the level cells whose sub-cells changed since the last build (the others keep their height) and
    returns the known part as a LevelMap. clear() forgets everything (clear_map). Memory: 4 bytes per fine cell, 16 MB per
    100 x 100 m at 0.05 m.

    Cap: the grid never grows beyond `max_cells` level cells a side (1500 = 300 m at 0.20 m: 144 MB of fine cells at
    0.05 m). Heights that fall outside it are ignored and counted in `ignored` (since the last clear); `log(message)`, when
    given, is called once, the first time that happens."""

    def __init__(self, cell=CELL, spread=SPREAD, min_valid=MIN_VALID, grow=GROW, max_cells=MAX_CELLS, log=None):
        self.cell, self.spread, self.min_valid, self.grow = float(cell), float(spread), int(min_valid), float(grow)
        self.max_cells = int(max_cells)
        if self.max_cells < 1:
            raise ValueError("max_cells %s < 1" % (max_cells,))
        self.log = log
        self._cap_logged = False        # the cap's log line is written once per LiveLevelMap
        self.clear()

    def clear(self):
        self.res = self.k = None        # fine resolution [m], sub-cells per level cell side: from the first update
        self.x0 = self.y0 = None        # lower-left corner of the grid [m]
        self.fine = None                # float32 (H k, W k) heights, NaN = never seen
        self.z = None                   # float (H, W) level heights, NaN = unknown
        self.dirty = None               # bool (H, W): level cells whose sub-cells changed since the last build
        self.ignored = 0                # finite heights that fell outside the capped grid

    def update(self, height, origin_xy, res):
        """height (h, w): row = y, column = x, NaN = not measured; origin_xy = (x0, y0), the lower-left corner of cell
        (0, 0) [m]; res [m]. Returns the number of cells written (heights beyond the cap are not). ValueError when res
        differs from the first update's or the level cell is not a multiple of it."""
        a = np.asarray(height, np.float32)
        if a.ndim != 2:
            raise ValueError("height grid of shape %s" % (a.shape,))
        res = float(res)
        if self.res is None:
            self.k = _subcells(res, self.cell)
            self.res = res
        elif abs(res - self.res) > 1e-9:
            raise ValueError("height grid at %.3f m, the level map holds %.3f m" % (res, self.res))
        fin = np.isfinite(a)
        if not fin.any():
            return 0
        rows, cols = np.flatnonzero(fin.any(1)), np.flatnonzero(fin.any(0))
        r0, r1, c0, c1 = rows[0], rows[-1] + 1, cols[0], cols[-1] + 1
        a, fin = a[r0:r1, c0:c1], fin[r0:r1, c0:c1]
        xa, ya = float(origin_xy[0]) + c0 * res, float(origin_xy[1]) + r0 * res
        self._ensure(xa, ya, xa + a.shape[1] * res, ya + a.shape[0] * res)
        oi, oj = int(round((ya - self.y0) / res)), int(round((xa - self.x0) / res))   # nearest fine cell
        # the part of the window on the grid: all of it unless the grid has reached max_cells
        i0, i1 = max(0, -oi), min(a.shape[0], self.fine.shape[0] - oi)
        j0, j1 = max(0, -oj), min(a.shape[1], self.fine.shape[1] - oj)
        n = 0
        if i0 < i1 and j0 < j1:
            sub, sfin = a[i0:i1, j0:j1], fin[i0:i1, j0:j1]
            oi, oj = oi + i0, oj + j0
            self.fine[oi:oi + sub.shape[0], oj:oj + sub.shape[1]][sfin] = sub[sfin]
            ii, jj = np.nonzero(sfin)
            self.dirty[(ii + oi) // self.k, (jj + oj) // self.k] = True
            n = int(len(ii))
        self._beyond(int(np.count_nonzero(fin)) - n)
        return n

    def _beyond(self, n):
        """Count n finite heights that fell outside the capped grid; log the first time."""
        if n <= 0:
            return
        self.ignored += n
        if self.log is not None and not self._cap_logged:
            self._cap_logged = True
            self.log("level map: the grid has reached its cap of %d x %d cells (%.0f m a side): heights beyond it are "
                     "ignored" % (self.max_cells, self.max_cells, self.max_cells * self.cell))

    def _ensure(self, xa, ya, xb, yb):
        """Grow the grid (whole level cells) so that it holds xa .. xb, ya .. yb, within max_cells a side."""
        c, g, k, cap = self.cell, self.grow, self.k, self.max_cells
        if self.z is None:
            m = int(np.ceil(0.5 * g / c))
            need_w, need_h = int(np.ceil((xb - xa) / c - 1e-9)), int(np.ceil((yb - ya) / c - 1e-9))
            mx, my = max(0, min(m, (cap - need_w) // 2)), max(0, min(m, (cap - need_h) // 2))
            self.x0, self.y0 = xa - mx * c, ya - my * c
            W, H = min(need_w + 2 * mx, cap), min(need_h + 2 * my, cap)
            self.fine = np.full((H * k, W * k), np.nan, np.float32)
            self.z = np.full((H, W), np.nan)
            self.dirty = np.zeros((H, W), bool)
            return
        H, W = self.z.shape
        px0 = int(np.ceil((self.x0 - xa + g) / c)) if xa < self.x0 - 1e-9 else 0
        py0 = int(np.ceil((self.y0 - ya + g) / c)) if ya < self.y0 - 1e-9 else 0
        px1 = int(np.ceil((xb + g - (self.x0 + W * c)) / c)) if xb > self.x0 + W * c + 1e-9 else 0
        py1 = int(np.ceil((yb + g - (self.y0 + H * c)) / c)) if yb > self.y0 + H * c + 1e-9 else 0
        room_x, room_y = max(0, cap - W), max(0, cap - H)
        px0 = min(px0, room_x); px1 = min(px1, room_x - px0)
        py0 = min(py0, room_y); py1 = min(py1, room_y - py0)
        if px0 or py0 or px1 or py1:
            pad = ((py0, py1), (px0, px1))
            self.z = np.pad(self.z, pad, constant_values=np.nan)
            self.dirty = np.pad(self.dirty, pad)
            self.fine = np.pad(self.fine, ((py0 * k, py1 * k), (px0 * k, px1 * k)), constant_values=np.nan)
            self.x0 -= px0 * c
            self.y0 -= py0 * c

    def build(self):
        """LevelMap of the known level cells (cropped), or None (nothing seen, or no cell known)."""
        if self.z is None:
            return None
        if self.dirty.any():
            ci, cj = np.nonzero(self.dirty)
            H, W = self.z.shape
            blk = self.fine.reshape(H, self.k, W, self.k)[ci, :, cj, :]          # (n, k, k)
            self.z[ci, cj] = _cell_heights(blk.reshape(len(ci), -1), self.spread, self.min_valid)
            self.dirty[:] = False
        return _crop(self.z, self.x0, self.y0, self.cell)


def gridmap_layer(m, name):
    """grid_map_msgs/GridMap (duck-typed: layers, data[].layout.dim / .data, info.resolution, info.pose.position) -> the
    layer `name` as (z float32 (h, w) with row = y and column = x ascending, (x0, y0) lower-left corner [m], res [m]), or
    None when the message has no such layer. Layout as this repo's mapper publishes it and terrain_prior_recorder reads it:
    data reshaped to (dim[0].size, dim[1].size), index (0, 0) = the +x/+y corner."""
    layers = list(m.layers)
    if name not in layers:
        return None
    d = m.data[layers.index(name)]
    h, w = d.layout.dim[0].size, d.layout.dim[1].size
    res = float(m.info.resolution)
    z = np.asarray(d.data, np.float32).reshape(h, w)[::-1, ::-1]
    return z, (m.info.pose.position.x - 0.5 * w * res, m.info.pose.position.y - 0.5 * h * res), res


# ------------------------------------------------------------------------------------------------ publishing
def quantize(z, dz=DZ, z0=None):
    """Heights (NaN = unknown) -> (v int8: -1 unknown else round((z - z0) / dz) in 0..TOP, z0, n_out): the OccupancyGrid
    data of the level map. Cells outside 0..TOP are unknown and counted in n_out. z0 None: the lowest height of the
    TOP * dz window holding the most known cells (rounded to 0.1 mm, so that the value published is the value used)."""
    z = np.asarray(z, float)
    fin = np.isfinite(z)
    v = np.full(z.shape, -1, np.int8)
    if not fin.any():
        return v, float(z0 or 0.0), 0
    if z0 is None:
        zs = np.sort(z[fin])
        inside = np.searchsorted(zs, zs + TOP * dz, side="right") - np.arange(len(zs))
        z0 = float(zs[int(np.argmax(inside))])
    z0 = round(float(z0), 4)
    q = np.round((z[fin] - z0) / dz)
    ok = (q >= 0) & (q <= TOP)
    vals = np.full(q.shape, -1, np.int8)
    vals[ok] = q[ok].astype(np.int8)
    v[fin] = vals
    return v, z0, int((~ok).sum())


# ------------------------------------------------------------------------------------------------ query
def query(lm, x, y, radius=QUERY_RADIUS, min_known=MIN_KNOWN, agree=AGREE, tol=TOL):
    """Level height at (x, y) [m] by the rule in the module docstring, or None (unknown)."""
    h, w = lm.z.shape
    r = int(np.ceil(radius / lm.res)) + 1
    ic, jc = int(np.floor((y - lm.y0) / lm.res)), int(np.floor((x - lm.x0) / lm.res))
    ii, jj = np.mgrid[ic - r:ic + r + 1, jc - r:jc + r + 1]
    disk = np.hypot(lm.x0 + (jj + 0.5) * lm.res - x, lm.y0 + (ii + 0.5) * lm.res - y) <= radius
    n = int(disk.sum())
    on = disk & (ii >= 0) & (ii < h) & (jj >= 0) & (jj < w)
    vals = lm.z[ii[on], jj[on]]
    vals = vals[np.isfinite(vals)]
    if n == 0 or len(vals) < min_known * n - _EPS:
        return None
    zm = float(np.median(vals))
    if np.count_nonzero(np.abs(vals - zm) <= tol + _EPS) < agree * len(vals) - _EPS:
        return None
    return zm
