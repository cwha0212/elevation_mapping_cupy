"""Rasterise the stairs registered at mapping time (map_stairs.yaml) into an OccupancyGrid (>= 50 = stair segment).

Used by scripts/stairs_prior_publisher.py (the node that publishes it for terrain_grid_node) and by terrain_map (the bake
of the registered stairs into map_terrain). What a segment is and why walls are cut: see the node's docstring.

Ramp lanes (2026-11-24) are flights too (kind 'ramp', n = 2, tread = run - 0.20: the same end formula). Two optional keys of
a flight change its raster: lateral_margin (its own, smaller margin) and top_to (the hump top it shares with another flight).
Files without them rasterise exactly as before.

A flight registered from the walked trajectory alone (source 'trajectory') is rasterised +-traj_half (0.41 m) around the
walked line with no margin (docs/design.md 17.4): old files carry +-0.8 m there, which covered the open side of a narrow
flight. traj_half <= 0 restores the full registered width.

flight_footprints (drop guard, docs/design.md section 7) is a separate mask on the same cells for the stairs lane; it does
not change the raster.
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
    """Lateral margin of one flight: a flight may carry its own, smaller one (ramp lanes, narrow stairs: stairs_fit)."""
    return min(lateral_margin, float(f["lateral_margin"])) if "lateral_margin" in f else lateral_margin


def _traj_strip(f, traj_half):
    """A trajectory-only flight cut to +-traj_half around the walked line (l = 0: p0 is where the walk started) with no
    margin; any other flight (or traj_half <= 0) as it is. A copy: the caller's flight is not changed."""
    if traj_half <= 0.0 or f.get("source") != "trajectory":
        return f
    return dict(f, l_lo=max(f["l_lo"], -traj_half), l_hi=min(f["l_hi"], traj_half), lateral_margin=0.0)


def wall_mask(map_yaml, X, Y, margin):
    """True where the SLAM 2D map is occupied within `margin` (m) of the cell (X, Y)."""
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
    """flight_margin: every flight footprint is extended this far along its axis at both ends. The mapping-time fit places
    the first riser within 1.5-13 cm and the axis within 0-10 deg of the offline reference (1f bag): unextended, the riser
    edge cells it missed stayed lethal and stopped the robot on the A-2/A-3 landing (sim, 2026-10-29).
    traj_half: the strip of a trajectory-only flight, +-traj_half around the walked line, no margin (<= 0: off)."""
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
    land = np.zeros((H, W), bool)                          # landings: part of the staircase core (see wall cut below)
    for ids in groups:
        for i, j in zip(ids, ids[1:]):
            fa, fb = flights[i], flights[j]
            pa, axa, la = np.array(fa["p0"]), np.array(fa["axis"]), np.array(fa["lat"])
            pb, axb, lb = np.array(fb["p0"]), np.array(fb["axis"]), np.array(fb["lat"])
            top = pa + axa * s_end(fa); bot = pb + axb * fb["s0"]
            if np.linalg.norm(bot - top) > max_landing:
                continue
            e = [(pb + lb * fb["l_lo"] - pa) @ la, (pb + lb * fb["l_hi"] - pa) @ la]
            ma, mb = _lm(fa, lateral_margin), _lm(fb, lateral_margin)  # the two flights' own strips (= node value w/o key)
            lo, hi = max(fa["l_lo"] + ma, min(e) + mb), min(fa["l_hi"] - ma, max(e) - mb)
            if hi - lo < 0.5:
                continue
            ta = (top - pa) @ la; tb = (bot - pa) @ la
            poly = [top + la * (lo - ta), top + la * (hi - ta), bot + la * (hi - tb), bot + la * (lo - tb)]
            lm = MPath(np.array(poly)).contains_points(P).reshape(H, W); grid[lm] = 100; land |= lm; n_land += 1
    # hump tops (2026-11-24, stairs_fit.hump_tops): flight i walked up, then flight top_to walked down from the same top.
    # The level stretch between the two crests is core like a landing: the 2D map draws an occupied line across it.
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
        if la @ lb > 0:                                    # hump_tops pairs opposite faces (lat = rot90(axis): lb ~ -la), so
            eb = eb[::-1]                                  # ea0 ea1 eb0 eb1 is already simple; reverse only for same-sense lats
        lm = MPath(np.array([ea[0], ea[1], eb[0], eb[1]])).contains_points(P).reshape(H, W); grid[lm] = 100; land |= lm; n_land += 1
    n_wall = 0
    if map_yaml and os.path.isfile(map_yaml):
        core = land.copy()                                 # flights + landings: the 2D map draws risers/landing edges occupied there
        for f in flights:
            p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
            s = (X - p0[0]) * ax[0] + (Y - p0[1]) * ax[1]; l = (X - p0[0]) * lat[0] + (Y - p0[1]) * lat[1]
            core |= (s >= f["s0"] - 0.1) & (s <= s_end(f) + 0.1) & (l >= f["l_lo"] + _lm(f, lateral_margin)) & (l <= f["l_hi"] - _lm(f, lateral_margin))
        w = wall_mask(map_yaml, X, Y, wall_margin) & ~core
        n_wall = int((w & (grid >= 50)).sum()); grid[w] = 0
    return grid, x0, y0, n_land, n_wall


def flight_footprints(flights, x0, y0, shape, res, flight_margin=0.3, inset=0.0, foot_margin=None, traj_half=0.41):
    """Stairs lane of the drop guard (docs/design.md sections 7 and 16): bool H x W on the grid (x0, y0 lower-left corner
    [m], shape (H, W), res [m]; the same cell centres as rasterise), True where s0 - foot_margin <= s <= s_end +
    flight_margin and l_lo + inset <= l <= l_hi - inset of any flight.

    Inside it terrain_grid_node ignores live drops: seen from above a registered flight reads as one (treads behind the
    nose from afar, in the lidars' blind zone from close by).
      - Laterally it is the fitted width less `inset`, the allowance for the fit's error (a voxel or two). The band of a
        flight's open side lies from 0.05 m inside the real edge to 0.40 m beyond it (drop_filter band_up / band_down), so
        a lane that overshoots the edge by e still leaves 0.40 - e of lethal band: the side stays guarded while the width
        is not overestimated by much. The lane is NOT the prior's narrower strip (lateral_margin): seen from the top the
        whole width of the flight reads as a drop, and with the strips beside the lane lethal a narrow flight could not
        be entered from above (Isaac runs 2026-12-10: 1.2 m wide stairs, descent aborted).
      - A flight registered from the walked trajectory alone (source 'trajectory': +-0.8 m around the walked line,
        whatever the stairs) gets traj_half around that line at most (0.41 m = half of stairs_fit's strip_min, the
        narrowest strip the robot fits in): its real width is unknown, and with the full +-0.8 m the open side of a
        narrow flight lay inside the lane, unguarded (Isaac run open09t: fell off the side).
      - foot_margin (default flight_margin) is longer than flight_margin: the band of the drop down a flight reaches
        onto the floor past its foot (s0 is the lower end, the axis points uphill), not past its top.
    It has no end_margin, landings or hump tops either: a drop there is a real drop."""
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
    """Routing rule of the GLOBAL grid (docs/design.md section 16.4): a registered flight is entered and left through its
    two ends, along its line. int8 H x W, 0 = nothing, for every flight from `foot` below the foot line to the head line:
      - skirt: on both sides a strip `width` wide at `cost`, starting `gap` outside the registered width. The planner pays
        for crossing it and goes round by the foot or the head instead of cutting across the flight's side to a goal
        beside it.
      - edge clearance: between the strips the cost is 0 wherever the body (half width 0.31) keeps 0.10 m from the edge,
        i.e. within half width - `edge_clear` of the centre line (at least `core`), and rises linearly to `cost` at the
        strip. The route need not keep to the centre of a wide flight, only off its edges. Without it the route to a goal
        beside the stairs runs diagonally down the flight to the corner of the strip (Isaac rand13: 0.46 m off the centre
        at the foot of a flight 0.58 m half wide, the body over the edge). A flight registered from the walked trajectory
        alone (source 'trajectory', width unknown) gets `core` around the walked line.
    It is a rule for the route, not a guard: it is used in the global grid only, the strips sit OUTSIDE the flight, and it
    needs the flight's line and ends only, which come from the walked trajectory; nobody has to have looked at the side,
    and whether the side is open, railed or walled does not matter (the live drop guard and the scan stay the protection).
    `occupied` (bool H x W, the walls of the nav map): a strip stops at the first wall seen from the flight, so a corridor
    behind the wall beside a staircase is not charged."""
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
                for back in np.arange(0.0, gap + width + res, res):      # walk from the cell back to the edge
                    bx = X[ii, jj] - sign * lat[0] * back; by = Y[ii, jj] - sign * lat[1] * back
                    bi = np.clip(((by - y0) / res).astype(int), 0, H - 1); bj = np.clip(((bx - x0) / res).astype(int), 0, W - 1)
                    hit |= (back <= dd) & occupied[bi, bj]
                m[ii[hit], jj[hit]] = False
            out[m] = cost
    return out
