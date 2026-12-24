"""Rasterise the stairs registered at mapping time (map_stairs.yaml). What a segment is and why walls are cut: docstring of
scripts/stairs_prior_publisher.py.

Ramp lanes are flights too (kind 'ramp', n = 2, tread = run - 0.20: the same end formula). Optional keys of a flight:
lateral_margin (its own, smaller margin) and top_to (1-based: the flight it shares a hump top with).
"""
import json
import os

import numpy as np
from matplotlib.path import Path as MPath


def load(path):
    with open(path) as f:
        if path.endswith(".json"):
            return json.load(f)
        import yaml
        return yaml.safe_load(f)


def s_end(f):
    return f["s0"] + (f["n"] - 1) * f["tread"] + 0.20


def _lm(f, lateral_margin):
    return min(lateral_margin, float(f["lateral_margin"])) if "lateral_margin" in f else lateral_margin


def _traj_strip(f, traj_half):
    """A trajectory-only flight cut to +-traj_half around the walked line (l = 0), no margin (docs/design.md 17.4: its
    registered width can cover the open side of a narrow flight); any other flight, or traj_half <= 0, as it is."""
    if traj_half <= 0.0 or f.get("source") != "trajectory":
        return f
    return dict(f, l_lo=max(f["l_lo"], -traj_half), l_hi=min(f["l_hi"], traj_half), lateral_margin=0.0)


def wall_mask(map_yaml, X, Y, margin):
    """True where the SLAM 2D map is occupied within `margin` [m] of (X, Y)."""
    import yaml
    from PIL import Image
    from scipy import ndimage
    my = yaml.safe_load(open(map_yaml))
    img = np.array(Image.open(os.path.join(os.path.dirname(map_yaml), my["image"])))[::-1]
    occ = img < 255 * (1.0 - my.get("occupied_thresh", 0.65)) if not my.get("negate", 0) else img > 255 * my.get("occupied_thresh", 0.65)
    k = int(np.ceil(margin / my["resolution"]))
    if k > 0:
        occ = ndimage.binary_dilation(occ, iterations=k)
    ox, oy = my["origin"][:2]; r = my["resolution"]
    i = np.floor((Y - oy) / r).astype(np.int64); j = np.floor((X - ox) / r).astype(np.int64)
    ok = (i >= 0) & (j >= 0) & (i < occ.shape[0]) & (j < occ.shape[1])
    out = np.zeros(X.shape, bool); out[ok] = occ[i[ok], j[ok]]
    return out


def rasterise(flights, staircases, res=0.05, end_margin=1.0, max_landing=2.5, flight_margin=0.3, lateral_margin=0.25,
              map_yaml="", wall_margin=0.15, traj_half=0.41):
    """(grid int8 H x W, 100 = stair segment, x0, y0 its lower-left corner [m], number of landings, cells cut as wall).
    flight_margin extends every flight along its axis at both ends: the fit misses the first riser by up to 0.13 m, and riser
    cells outside the raster stay lethal."""
    flights = [_traj_strip(f, traj_half) for f in flights]
    start_x = {}; end_x = {}
    groups = [[i - 1 for i in sc["flights"]] for sc in staircases] or [[i] for i in range(len(flights))]
    for ids in groups:
        start_x[ids[0]] = end_margin; end_x[ids[-1]] = end_margin
    for k in range(len(flights)):
        start_x[k] = max(start_x.get(k, 0.0), flight_margin); end_x[k] = max(end_x.get(k, 0.0), flight_margin)
    corners = []
    for k, f in enumerate(flights):
        p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
        for s in (f["s0"] - start_x.get(k, 0.0), s_end(f) + end_x.get(k, 0.0)):
            for l in (f["l_lo"], f["l_hi"]):
                corners.append(p0 + ax * s + lat * l)
    c = np.array(corners)
    x0, y0 = np.floor(c.min(0) / res) * res - 1.0
    x1, y1 = np.ceil(c.max(0) / res) * res + 1.0
    W, H = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
    yy, xx = np.mgrid[0:H, 0:W]
    X = x0 + (xx + 0.5) * res; Y = y0 + (yy + 0.5) * res
    grid = np.zeros((H, W), np.int8)
    for k, f in enumerate(flights):
        p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
        s = (X - p0[0]) * ax[0] + (Y - p0[1]) * ax[1]; l = (X - p0[0]) * lat[0] + (Y - p0[1]) * lat[1]
        lm = _lm(f, lateral_margin)
        grid[(s >= f["s0"] - start_x.get(k, 0.0)) & (s <= s_end(f) + end_x.get(k, 0.0)) & (l >= f["l_lo"] + lm) & (l <= f["l_hi"] - lm)] = 100
    P = np.stack([X.ravel(), Y.ravel()], 1); n_land = 0
    land = np.zeros((H, W), bool)
    for ids in groups:
        for i, j in zip(ids, ids[1:]):
            fa, fb = flights[i], flights[j]
            pa, axa, la = np.array(fa["p0"]), np.array(fa["axis"]), np.array(fa["lat"])
            pb, axb, lb = np.array(fb["p0"]), np.array(fb["axis"]), np.array(fb["lat"])
            top = pa + axa * s_end(fa); bot = pb + axb * fb["s0"]
            if np.linalg.norm(bot - top) > max_landing:
                continue
            e = [(pb + lb * fb["l_lo"] - pa) @ la, (pb + lb * fb["l_hi"] - pa) @ la]
            ma, mb = _lm(fa, lateral_margin), _lm(fb, lateral_margin)
            lo, hi = max(fa["l_lo"] + ma, min(e) + mb), min(fa["l_hi"] - ma, max(e) - mb)
            if hi - lo < 0.5:
                continue
            ta = (top - pa) @ la; tb = (bot - pa) @ la
            poly = [top + la * (lo - ta), top + la * (hi - ta), bot + la * (hi - tb), bot + la * (lo - tb)]
            lm = MPath(np.array(poly)).contains_points(P).reshape(H, W); grid[lm] = 100; land |= lm; n_land += 1
    # hump tops (stairs_fit.hump_tops): the level stretch between two crests is core like a landing
    for i, f in enumerate(flights):
        j = f.get("top_to")
        if not j or not 1 <= j <= len(flights) or j - 1 == i:
            continue
        g = flights[j - 1]
        pa, axa, la = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
        pb, axb, lb = np.array(g["p0"]), np.array(g["axis"]), np.array(g["lat"])
        ta = pa + axa * s_end(f); tb = pb + axb * s_end(g); ma, mb = _lm(f, lateral_margin), _lm(g, lateral_margin)
        ea = [ta + la * (f["l_lo"] + ma), ta + la * (f["l_hi"] - ma)]
        eb = [tb + lb * (g["l_lo"] + mb), tb + lb * (g["l_hi"] - mb)]
        if la @ lb > 0:                                    # same-sense lats: reversed, or the polygon crosses itself
            eb = eb[::-1]
        lm = MPath(np.array([ea[0], ea[1], eb[0], eb[1]])).contains_points(P).reshape(H, W); grid[lm] = 100; land |= lm; n_land += 1
    n_wall = 0
    if map_yaml and os.path.isfile(map_yaml):
        core = land.copy()                                 # never cut: the 2D map draws risers and landing edges as occupied
        for f in flights:
            p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
            s = (X - p0[0]) * ax[0] + (Y - p0[1]) * ax[1]; l = (X - p0[0]) * lat[0] + (Y - p0[1]) * lat[1]
            core |= (s >= f["s0"] - 0.1) & (s <= s_end(f) + 0.1) & (l >= f["l_lo"] + _lm(f, lateral_margin)) & (l <= f["l_hi"] - _lm(f, lateral_margin))
        w = wall_mask(map_yaml, X, Y, wall_margin) & ~core
        n_wall = int((w & (grid >= 50)).sum()); grid[w] = 0
    return grid, x0, y0, n_land, n_wall


def flight_footprints(flights, x0, y0, shape, res, flight_margin=0.3, inset=0.0, foot_margin=None, traj_half=0.41):
    """Stairs lane of the drop guard (docs/design.md sections 7 and 16): bool H x W on the grid (x0, y0 lower-left corner [m],
    shape (H, W), res [m]). Inside it terrain_grid_node ignores live drops: from above a registered flight reads as one.
      - Width: the fitted one less `inset`, NOT the prior's narrower strip (lateral_margin), or a narrow flight could not be
        entered from above. The lethal band of an open side reaches 0.40 m beyond the real edge (drop_filter band_down): a
        lane that overshoots the edge by e leaves 0.40 - e of it.
      - A trajectory-only flight gets at most traj_half around the walked line (0.41 m = half of stairs_fit's strip_min):
        its real width is unknown, and a wider lane would leave an open side unguarded.
      - foot_margin (None = flight_margin) may be longer: the band of the drop down a flight reaches onto the floor past its
        foot (s0 is the lower end), not past its top.
    Deliberately without end_margin, landings and hump tops: a drop there is a real drop."""
    H, W = shape
    yy, xx = np.mgrid[0:H, 0:W]
    X = x0 + (xx + 0.5) * res; Y = y0 + (yy + 0.5) * res
    foot = flight_margin if foot_margin is None else foot_margin
    lane = np.zeros((H, W), bool)
    for f in flights:
        p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
        s = (X - p0[0]) * ax[0] + (Y - p0[1]) * ax[1]; l = (X - p0[0]) * lat[0] + (Y - p0[1]) * lat[1]
        lo, hi = f["l_lo"] + inset, f["l_hi"] - inset
        if f.get("source") == "trajectory":
            c = 0.5 * (f["l_lo"] + f["l_hi"])
            lo, hi = max(lo, c - traj_half), min(hi, c + traj_half)
        lane |= (s >= f["s0"] - foot) & (s <= s_end(f) + flight_margin) & (l >= lo) & (l <= hi)
    return lane


def flight_skirt(flights, x0, y0, shape, res, width, cost=89, gap=0.15, foot=0.5, edge_clear=0.41, core=0.10, occupied=None):
    """Routing rule of the GLOBAL grid (docs/design.md section 16.4), not a guard: a registered flight is entered and left
    through its two ends. int8 H x W, 0 = nothing, lengths in m, from `foot` below the foot line to the head line:
      - skirt: on both sides a strip `width` wide at `cost`, starting `gap` outside the registered width.
      - edge clearance: 0 within half width - `edge_clear` (body half width 0.31 + 0.10) of the centre line, at least `core`,
        rising linearly to `cost` at the strip; else the route runs diagonally down the flight with the body over the edge.
        A trajectory-only flight (width unknown) gets `core`.
    `occupied` (bool H x W, the walls of the nav map): a strip stops at the first wall seen from the flight, so a corridor
    behind it is not charged."""
    H, W = shape
    yy, xx = np.mgrid[0:H, 0:W]
    X = x0 + (xx + 0.5) * res; Y = y0 + (yy + 0.5) * res
    out = np.zeros((H, W), np.int8)
    for f in flights:
        p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
        s = (X - p0[0]) * ax[0] + (Y - p0[1]) * ax[1]; l = (X - p0[0]) * lat[0] + (Y - p0[1]) * lat[1]
        along = (s >= f["s0"] - foot) & (s <= s_end(f))
        c = 0.5 * (f["l_lo"] + f["l_hi"]); half = 0.5 * (f["l_hi"] - f["l_lo"]) + gap
        free = core if f.get("source") == "trajectory" else max(0.5 * (f["l_hi"] - f["l_lo"]) - edge_clear, core)
        ramp = np.clip((np.abs(l - c) - free) / max(half - free, 1e-6), 0.0, 1.0)
        inside = along & (np.abs(l - c) <= half)
        out[inside] = np.maximum(out[inside], np.round(cost * ramp[inside]).astype(np.int8))
        for edge, sign in ((f["l_hi"], 1.0), (f["l_lo"], -1.0)):
            d = sign * (l - edge)                                   # distance outside this edge
            m = along & (d > gap) & (d <= gap + width)
            if occupied is not None and m.any():
                ii, jj = np.nonzero(m); dd = d[ii, jj]; hit = np.zeros(len(ii), bool)
                for back in np.arange(0.0, gap + width + res, res):      # from the cell back to the edge
                    bx = X[ii, jj] - sign * lat[0] * back; by = Y[ii, jj] - sign * lat[1] * back
                    bi = np.clip(((by - y0) / res).astype(int), 0, H - 1); bj = np.clip(((bx - x0) / res).astype(int), 0, W - 1)
                    hit |= (back <= dd) & occupied[bi, bj]
                m[ii[hit], jj[hit]] = False
            out[m] = cost
    return out
