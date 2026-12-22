"""Gentle ramps, the second pass of stairs_fit.fit_run (docs/design.md 17.8, M6).

The first pass labels the walked trajectory where |dz/ds| > min_slope (0.20, 11.3 deg); gentler ramps are not registered
by it. Lowering min_slope for everything merged two flights of the ds1027 staircase across their 0.6 m landing (the
windowed slope there reads 0.125-0.15), so the threshold stays and a separate pass looks at the rest, down to
gentle_min_slope 0.07 = 4.0 deg (2026-12-12, docs/design.md 17.18; it was 0.15 = 8.5 deg: an access ramp of 1:12 is
4.8 deg). What keeps a floor from becoming a ramp is not this threshold but the two conditions after it: two levels
0.20 m apart, and a plane in the recorded points whose gradient runs along the walked line.

  candidates     find_flights at gentle_min_slope (0.07) over gentle_min_run (1.0 m)            gentle_candidates
  no overlap     a candidate whose arc-length span, widened by gentle_pad (0.5 m) on both ends, overlaps a first-pass
                 traversal is dropped (the first pass owns those slopes, and the joined landings)
  two levels     the nearest stretch with |slope| < gentle_flat_slope (0.05) over >= gentle_flat_len (0.5 m) within
                 gentle_flat_search (2.0 m) before the candidate and after it; both must exist and their median heights
                 differ by >= gentle_min_rise (0.20 m)                                             gentle_traversals
  registration   the kept traversals merged (merge_traversals strict) and fitted with stairs_fit.fit_ramp ONLY (no step
                 fit, no trajectory-only flight; plane slope >= min(0.15, gentle_min_slope)); a face that fits is a ramp lane
                 with detect 'gentle' and its own staircase                                         register_gentle

stairs_prior_recorder's prune keeps the voxels near every candidate (gentle_candidates, no level condition) so that the
fit has the points. The numbers come from stairs.yaml stairs_fit (gentle_*), defaults below.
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
    """find_flights at the gentle thresholds: (traversals, z, slope), no level condition."""
    return sf.find_flights(t, foot, min_slope=_g(c, "gentle_min_slope"), min_run=_g(c, "gentle_min_run"),
                           close_m=float(c.get("close_m", 0.3)))


def _flat_level(s, z, slope, idx, c):
    """Median height of the flat stretch nearest to the candidate among the samples idx (ordered from the candidate
    outwards), or None. A stretch is a run of consecutive samples with |slope| < gentle_flat_slope at least
    gentle_flat_len long."""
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
    """Gentle ramp traversals of a trajectory (t [s], foot (N, 3) map frame [m]) that the first pass (`first`: its
    find_flights traversals on the same arrays) did not see and that join two levels. Returns find_flights traversal
    dicts with z_a / z_b (the two levels) added. log(str) gets the reason for every dropped candidate."""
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
    """Fit the gentle traversals (merged, strict) with fit_ramp only and append every face that fits to fits (detect
    'gentle') with its own staircase. Returns the number registered."""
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
