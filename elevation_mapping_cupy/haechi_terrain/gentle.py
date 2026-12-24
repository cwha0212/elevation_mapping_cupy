"""Gentle ramps, the second pass of stairs_fit.fit_run (docs/design.md 17.8, 17.18).

A separate pass because lowering the first pass's min_slope would merge flights across a short landing. What keeps a floor
from becoming a ramp is not gentle_min_slope (0.07 = 4.0 deg; a 1:12 access ramp is 4.8 deg) but the conditions after it:
a level stretch on both sides at two heights gentle_min_rise apart, and a plane in the recorded points along the walked line.
Fitted with stairs_fit.fit_ramp ONLY: no step fit, no trajectory-only flight.
"""
import numpy as np

from . import stairs_fit as sf

DEFAULTS = dict(gentle_min_slope=0.07, gentle_min_run=1.0, gentle_pad=0.5, gentle_flat_search=2.0, gentle_flat_slope=0.05,
                gentle_flat_len=0.5, gentle_min_rise=0.20)


def _g(c, k):
    return float(c.get(k, DEFAULTS[k]))


def _arc(foot):
    return np.cumsum(np.r_[0, np.hypot(np.diff(foot[:, 0]), np.diff(foot[:, 1]))])


def gentle_candidates(t, foot, c):
    """(traversals, z, slope), without the level condition: stairs_prior_recorder's prune keeps the voxels near all of them."""
    return sf.find_flights(t, foot, min_slope=_g(c, "gentle_min_slope"), min_run=_g(c, "gentle_min_run"),
                           close_m=float(c.get("close_m", 0.3)))


def _flat_level(s, z, slope, idx, c):
    """Median height of the nearest flat stretch among the samples idx (ordered from the candidate outwards), or None."""
    flat = np.abs(slope[idx]) < _g(c, "gentle_flat_slope")
    k = 0
    while k < len(idx):
        if not flat[k]:
            k += 1
            continue
        e = k
        while e + 1 < len(idx) and flat[e + 1]:
            e += 1
        run = idx[k:e + 1]
        if abs(s[run[-1]] - s[run[0]]) >= _g(c, "gentle_flat_len") - 1e-9:
            return float(np.median(z[run]))
        k = e + 1
    return None


def gentle_traversals(t, foot, first, c, log=None):
    """Traversals of the trajectory (t [s], foot (N, 3) map frame [m]) that join two levels and that `first` (the first
    pass's find_flights traversals on the same arrays) did not see: find_flights dicts with z_a / z_b (the two levels)
    added. log(str) gets the reason for every dropped candidate."""
    cand, z, slope = gentle_candidates(t, foot, c)
    s = _arc(foot)
    pad, search = _g(c, "gentle_pad"), _g(c, "gentle_flat_search")
    spans = [(s[tr["i0"]], s[tr["i1"]]) for tr in first]
    out = []
    for tr in cand:
        i0, i1 = tr["i0"], tr["i1"]
        a, b = s[i0] - pad, s[i1] + pad
        why = None
        if any(max(a, lo) <= min(b, hi) for lo, hi in spans):
            why = "within %.1f m of a first-pass slope" % pad
        else:
            before = np.flatnonzero((s >= s[i0] - search) & (np.arange(len(s)) < i0))[::-1]
            after = np.flatnonzero((s <= s[i1] + search) & (np.arange(len(s)) > i1))
            z_a, z_b = _flat_level(s, z, slope, before, c), _flat_level(s, z, slope, after, c)
            if z_a is None or z_b is None:
                why = "no level %s it within %.1f m" % ("before" if z_a is None else "after", search)
            elif abs(z_b - z_a) < _g(c, "gentle_min_rise") - 1e-9:
                why = "levels %.2f / %.2f m differ by less than %.2f m" % (z_a, z_b, _g(c, "gentle_min_rise"))
            else:
                out.append(dict(tr, z_a=z_a, z_b=z_b))
        if why and log:
            log("gentle candidate z %.2f -> %.2f (%.1f m): dropped, %s" % (tr["z0"], tr["z1"], s[i1] - s[i0], why))
    return out


def register_gentle(trav, pts, fits, staircases, c, log=print):
    """Appends every face that fits to `fits` (detect 'gentle') and its own staircase to `staircases`, in place. Returns the
    number registered."""
    cr = sf.Cfg(c, ramp_min_gradient=min(0.15, _g(c, "gentle_min_slope")))
    n = 0
    for fl in sf.merge_traversals(trav, strict=True):
        f = sf.fit_ramp(fl, pts, cr)
        if f is None:
            log("gentle z %.2f -> %.2f: not a ramp lane (%s), not registered" % (fl["z_lo"], fl["z_hi"], (sf.LAST_PLANE or {}).get("why", "?")))
            continue
        f["detect"] = "gentle"
        f["traversals"] = [dict(t0=tr["t0"], t1=tr["t1"], up=tr["up"]) for tr in fl["trav"]]
        fits.append(f)
        staircases.append(dict(name="s%d" % (len(staircases) + 1), flights=[len(fits)], levels=[round(f["z_bot"], 3), round(f["z_top"], 3)]))
        n += 1
        log("flight %d: gentle ramp %.1f deg, run %.2f m, width %.2f m, z %.2f -> %.2f, plane rms %.3f m over %d points" % (
            len(fits), f["slope_deg"], f["run"], f["width"], f["z_bot"], f["z_top"], f["plane_rms"], f["n_pts"]))
    return n
