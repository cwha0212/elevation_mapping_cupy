"""Flight gates (docs/design.md 17.6.2): where the navigation stack enters and leaves every registered flight.

Sent by stairs_prior_publisher on /terrain/flight_gates, read by the Nav2 fork (LevelRoutePlanner, LaneAlignCritic,
tools/lane_gates.hpp) and terrain_speed_limit: a change of the marker format or its checks goes into the C++ side too.

Flight frame (map frame):
  a = axis normalised (uphill), n = (-a_y, a_x) (l_lo / l_hi are mirrored for a file whose lat points the other way)
  s_F = s0 (first riser), s_H = s0 + (n - 1) tread + 0.20 (stairs_raster.s_end), L = s_H - s_F
  lane [la, lb] as the drop lane: source 'trajectory' -> [max(l_lo, -traj_half), min(l_hi, traj_half)],
       otherwise [l_lo + lane_inset, l_hi - lane_inset]
  line l* = clamp(0, la + clear, lb - clear), the lane's middle when it is too narrow; l = 0 is the walked line
  staging distances db (before F) and dt (beyond H): `stage`; `stage_inner` at an inner end (neighbours in z within one
       staircase and |H_k - F_k+1| <= max_landing, both tops of a hump).
       L-landing (17.32): axes 45 deg or more from parallel and the corner of the two crossing lines `corner_min` or more
       beyond both ends -> the inner ends stage up to that corner, or nothing turns the body between the two flights
  points F = p0 + a s_F + n l*, H = p0 + a s_H + n l*, B = F - a db, T = H + a dt

Marker (one visualization_msgs/Marker per gate in a MarkerArray; frame map, transient-local reliable depth 1, re-sent at
1 Hz): ns "flight_gates", id = flight index (0-based, file order), type LINE_STRIP, scale.x 0.05,
  points [B, F, H, T] with z = z_bot, z_bot, z_top, z_top,
  text "v=1 kind=<stairs|ramp> src=<points|trajectory> zl=<l_hi - l*> zr=<l* - l_lo> ll=<lb - l*> lr=<l* - la> db=<m> dt=<m>"
  (keys in this order, single spaces, 3 decimals).
Every array replaces the reader's whole gate set; without gates it is one DELETEALL marker.

Receiver: v = 1, 4 points, every value finite, zl, zr, ll, lr >= 0, |H - F| >= 0.2 m (xy); a gate failing one is dropped on
its own. With a = (H - F) / |H - F|: s = (p - F).a, l = (p - F).n; the flight's zone is s in [0, L], l in [-zr, zl].
"""
import math

import numpy as np

NS = "flight_gates"
VERSION = "1"
KINDS = ("stairs", "ramp")
SOURCES = ("points", "trajectory")
NUM_KEYS = ("zl", "zr", "ll", "lr", "db", "dt")
MIN_LENGTH = 0.20     # |H - F| of the shortest flight, one riser [m]
MARKER_ADD = 0        # visualization_msgs/Marker ADD
CORNER_MIN_SIN = math.sin(math.radians(45.0))
CORNER_MIN = 1.0      # [m] the body's turning reach: footprint radius 0.88 + guard margin 0.10, rounded up


def _rot90(a):
    return np.array([-a[1], a[0]])


def _z_order(f):
    """Sort key: z_bot, unusable values last."""
    try:
        z = float(f.get("z_bot"))
    except (TypeError, ValueError):
        return math.inf
    return z if math.isfinite(z) else math.inf


def _frame(f, lane_inset, traj_half, clear):
    """Gate geometry without the staging distances. ValueError (the reason) when the flight cannot have a gate."""
    try:
        p0 = np.array(f["p0"], float)[:2]
        ax = np.array(f["axis"], float)[:2]
        s0, n, tread = float(f["s0"]), float(f["n"]), float(f["tread"])
        z_bot, z_top, l_lo, l_hi = (float(f[k]) for k in ("z_bot", "z_top", "l_lo", "l_hi"))
    except (KeyError, TypeError, ValueError, IndexError) as e:
        raise ValueError("missing or malformed key (%s)" % e) from e
    if len(p0) != 2 or len(ax) != 2 or not np.isfinite(np.r_[p0, ax, s0, n, tread, z_bot, z_top, l_lo, l_hi]).all():
        raise ValueError("a value is not finite")
    if np.linalg.norm(ax) < 1e-6:
        raise ValueError("axis of length 0")
    if n < 1 or n != int(n):
        raise ValueError("riser count n = %g" % n)
    if tread < 0.0:
        raise ValueError("tread %.3f m < 0" % tread)
    if z_top < z_bot:
        raise ValueError("z_top %.3f below z_bot %.3f" % (z_top, z_bot))
    a = ax / np.linalg.norm(ax)
    nv = _rot90(a)
    lat = f.get("lat")
    if lat is not None and len(lat) >= 2 and float(np.dot(np.array(lat[:2], float), nv)) < 0.0:
        l_lo, l_hi = -l_hi, -l_lo
    if l_hi <= l_lo:
        raise ValueError("width %.3f .. %.3f m is empty" % (l_lo, l_hi))
    if not l_lo <= 0.0 <= l_hi:
        raise ValueError("the walked line (l = 0) lies %.3f m outside the width %.3f .. %.3f m" % (
            max(l_lo, -l_hi), l_lo, l_hi))
    src = "trajectory" if f.get("source") == "trajectory" else "points"
    la, lb = (max(l_lo, -traj_half), min(l_hi, traj_half)) if src == "trajectory" else (l_lo + lane_inset, l_hi - lane_inset)
    if lb <= la:
        raise ValueError("lane %.3f .. %.3f m is empty" % (la, lb))
    l_star = (la + lb) / 2.0 if la + clear > lb - clear else min(max(0.0, la + clear), lb - clear)
    s_F, s_H = s0, s0 + (n - 1) * tread + 0.20
    return dict(kind="ramp" if f.get("kind") == "ramp" else "stairs", src=src, a=a, n=nv, L=s_H - s_F, l_star=l_star,
                F=p0 + a * s_F + nv * l_star, H=p0 + a * s_H + nv * l_star, z_bot=z_bot, z_top=z_top,
                zl=max(0.0, l_hi - l_star), zr=max(0.0, l_star - l_lo), ll=max(0.0, lb - l_star), lr=max(0.0, l_star - la))


def _corner(gi, gj):
    """(t, u) [m] where the lines of flight i (below) and j (above) meet: H_i + a_i t = F_j - a_j u. None when the axes are
    within 45 deg of parallel."""
    ai, aj = gi["a"], gj["a"]
    cr = float(ai[0] * aj[1] - ai[1] * aj[0])
    if abs(cr) < CORNER_MIN_SIN:
        return None
    d = gj["F"] - gi["H"]
    return float(d[0] * aj[1] - d[1] * aj[0]) / cr, float(ai[0] * d[1] - ai[1] * d[0]) / cr


def compute_gates(flights, staircases, stage=1.6, stage_inner=0.10, clear=0.41, lane_inset=0.05, traj_half=0.41, max_landing=2.5,
                  corner_min=CORNER_MIN):
    """Registered flights (+ staircases: 1-based flight indices) -> (gates, rejected).
    gates: list of dicts id (flight index), kind, src, a, n, L, l_star, B, F, H, T (xy, numpy), z_bot, z_top, zl, zr, ll,
    lr, db, dt; rejected: list of (flight index, reason) for the flights that get no gate."""
    geo, rejected = {}, []
    for i, f in enumerate(flights):
        try:
            geo[i] = _frame(f, lane_inset, traj_half, clear)
        except ValueError as e:
            rejected.append((i, str(e)))
    db = {i: float(stage) for i in geo}
    dt = {i: float(stage) for i in geo}
    for sc in staircases or []:
        ids = sorted((k - 1 for k in sc.get("flights", []) if isinstance(k, int) and 1 <= k <= len(flights)),
                     key=lambda k: (_z_order(flights[k]), k))
        for i, j in zip(ids, ids[1:]):            # a flight without a gate breaks the pair
            if i in geo and j in geo and np.linalg.norm(geo[i]["H"] - geo[j]["F"]) <= max_landing:
                corner = _corner(geo[i], geo[j])
                if corner is not None and min(corner) >= max(corner_min, stage_inner) - 1e-6:       # an L-landing
                    dt[i], db[j] = min(float(stage), corner[0]), min(float(stage), corner[1])
                else:
                    dt[i] = db[j] = float(stage_inner)
    for i in geo:
        j = flights[i].get("top_to")
        if isinstance(j, int) and 1 <= j <= len(flights) and j - 1 != i and j - 1 in geo:
            dt[i] = dt[j - 1] = float(stage_inner)
    gates = []
    for i, g in geo.items():
        g = dict(g, id=i, db=db[i], dt=dt[i])
        g["B"], g["T"] = g["F"] - g["a"] * g["db"], g["H"] + g["a"] * g["dt"]
        gates.append(g)
    return gates, rejected


def marker_points(g):
    """[B, F, H, T] as (x, y, z)."""
    return [(float(p[0]), float(p[1]), float(z)) for p, z in
            ((g["B"], g["z_bot"]), (g["F"], g["z_bot"]), (g["H"], g["z_top"]), (g["T"], g["z_top"]))]


def format_text(g):
    return "v=%s kind=%s src=%s %s" % (VERSION, g["kind"], g["src"], " ".join("%s=%.3f" % (k, g[k]) for k in NUM_KEYS))


def parse_text(text):
    """dict(v, kind, src, zl, zr, ll, lr, db, dt); ValueError when a receiver check fails."""
    kv = {}
    for tok in str(text).split():
        k, sep, v = tok.partition("=")
        if not sep or not k:
            raise ValueError("token %r" % tok)
        kv[k] = v
    if kv.get("v") != VERSION:
        raise ValueError("version %r (want %s)" % (kv.get("v"), VERSION))
    if kv.get("kind") not in KINDS or kv.get("src") not in SOURCES:
        raise ValueError("kind %r / src %r" % (kv.get("kind"), kv.get("src")))
    out = dict(v=1, kind=kv["kind"], src=kv["src"])
    for k in NUM_KEYS:
        try:
            out[k] = float(kv[k])
        except (KeyError, ValueError) as e:
            raise ValueError("%s: %s" % (k, e)) from e
        if not math.isfinite(out[k]):
            raise ValueError("%s = %s" % (k, kv[k]))
    for k in ("zl", "zr", "ll", "lr"):
        if out[k] < 0.0:
            raise ValueError("%s = %.3f < 0" % (k, out[k]))
    return out


def gate_from_marker(text, points):
    """4 points ((x, y[, z]) each) -> gate dict (parse_text keys + B, F, H, T xy, z_bot, z_top, a, n, L). ValueError when the
    gate is to be dropped."""
    g = parse_text(text)
    P = np.asarray(points, float)
    if P.ndim != 2 or P.shape[0] != 4 or P.shape[1] not in (2, 3):
        raise ValueError("%d points (want 4)" % (len(P) if P.ndim else 0))
    if not np.isfinite(P).all():
        raise ValueError("a point is not finite")
    B, F, H, T = (P[k, :2] for k in range(4))
    L = float(np.linalg.norm(H - F))
    if L < MIN_LENGTH - 1e-6:
        raise ValueError("|H - F| %.3f m < %.2f m" % (L, MIN_LENGTH))
    a = (H - F) / L
    z = P[:, 2] if P.shape[1] == 3 else np.zeros(4)
    g.update(B=B, F=F, H=H, T=T, a=a, n=_rot90(a), L=L, z_bot=float(z[1]), z_top=float(z[2]))
    return g


def gates_from_markers(markers, frame):
    """One gates MarkerArray (duck-typed) -> (gates, n_gate_markers, dropped). Markers of another ns or action are skipped and
    not counted: a DELETEALL-only array gives ([], 0, []). A gate in a frame other than `frame` (an empty frame_id counts
    as `frame`) or failing gate_from_marker goes to dropped = [(key, message)]; the key lets a reader warn once."""
    out, n, dropped = [], 0, []
    for mk in markers:
        if mk.ns != NS or mk.action != MARKER_ADD:
            continue
        n += 1
        fid = mk.header.frame_id
        if fid and fid != frame:
            dropped.append((("gate_frame", mk.id), "gate %d in frame '%s', not '%s': dropped" % (mk.id, fid, frame)))
            continue
        try:
            out.append(gate_from_marker(mk.text, [(p.x, p.y, p.z) for p in mk.points]))
        except ValueError as e:
            dropped.append((("gate", mk.id, str(e)), "gate %d dropped: %s" % (mk.id, e)))
    return out, n, dropped


def to_sl(g, x, y):
    """(s, l) in the gate's frame (origin F)."""
    d = np.array([x, y], float) - g["F"]
    return float(d @ g["a"]), float(d @ g["n"])


def in_zone(g, x, y, s_pad=0.0, l_pad=0.0):
    """Bounds included."""
    s, l = to_sl(g, x, y)
    return -s_pad <= s <= g["L"] + s_pad and -g["zr"] - l_pad <= l <= g["zl"] + l_pad


def box_in_zone(g, x, y, yaw, box, s_pad=0.0, l_pad=0.0, eps=0.0):
    """True when the box (x_min, x_max, y_min, y_max in the frame of the pose x, y, yaw) overlaps the zone widened by s_pad
    and l_pad (separating axis test); touching counts, within eps [m]."""
    bx0, bx1, by0, by1 = (float(v) for v in box)
    s_lo, s_hi = -float(s_pad), g["L"] + float(s_pad)
    l_lo, l_hi = -g["zr"] - float(l_pad), g["zl"] + float(l_pad)
    p = np.array([x, y], float)
    u = np.array([math.cos(yaw), math.sin(yaw)])
    v = _rot90(u)
    box_pts = np.array([p + u * bx + v * by for bx in (bx0, bx1) for by in (by0, by1)])
    zone_pts = np.array([g["F"] + g["a"] * s + g["n"] * l for s in (s_lo, s_hi) for l in (l_lo, l_hi)])

    def apart(pts, origin, axis, lo, hi):
        d = (pts - origin) @ axis
        return d.max() < lo - eps or d.min() > hi + eps

    return not (apart(box_pts, g["F"], g["a"], s_lo, s_hi) or apart(box_pts, g["F"], g["n"], l_lo, l_hi)
                or apart(zone_pts, p, u, bx0, bx1) or apart(zone_pts, p, v, by0, by1))
