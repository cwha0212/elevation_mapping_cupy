#
# Drop guard, part A (docs/design.md section 3): edges of the surface the robot stands on that fall >= min_drop.
#
# Beyond a downward edge the floor lies in the lidar's shadow. Those cells are unknown, the step filter (which needs both
# sides observed) never spans them, and unknown is free for the local costmap. Two things still prove the drop, found by
# walking from each edge cell in 8 directions across the shadow:
#   known low    a measured cell >= min_drop lower, measured recently (time layer <= low_max_age, so a stale map left
#                behind by a z jump is not evidence) and lying beyond the shadow the edge itself casts (consistency)
#   upper bound  a shadow cell's upper bound is the lowest ray that crossed it, and a ray that crossed it passed above
#                the real surface. edge - bound >= min_drop therefore proves the drop without the floor ever being seen,
#                from about 0.41 x (edge range) past the edge, early enough for a 1.2 m drop. The bound is a lower limit
#                of the drop, so a single step under min_drop is never reported from it.
# Only edges of the surface the robot can walk onto count: cells at the level of the ground under the robot
# (|h| <= level_band, h = elevation + sensor_height) and, with reach_height > 0, the cells that surface continues into
# without a step (a ramp, the platform at its top: see drop_reach). An edge off the robot's level is judged more
# narrowly, because the sensor does not look down on it as it does on its own ground: unseen cells behind it count as
# shadow only over the distance a ray grazing it needs to come down (not at all beyond edge_gap when the sensor is less
# than 0.20 m above it), and the band is the rim itself, not the ground beyond it, which is as a rule the floor the
# robot stands on. The full band comes once the robot is on that surface. The shadow behind a planter or a low wall has its
# high end on a surface the robot's ground does not continue into, and the top of a thin low wall fails the back_step
# test (the surface must continue behind the edge at the edge's height). The walk steps over cells hanging on the cliff
# face (a riser smeared into a cell) and stops on walkable ground or on a higher surface.
#
# The drop is written over a band: band_up onto the surface the robot stands on, band_down out over the edge, so that
# terrain_grid_node has room to keep the footprint off the edge. The band sits where the drop is, which is not always
# where the walk started: the ground around the robot is a blind zone of the lidars, so a walk can start on the last
# cell seen (or on the body prior under the robot) and cross a metre of unseen floor before a bound proves the drop.
# The surface provably ends at the first cell of the walk that lies below it (a bound or a cliff-face cell face_min
# lower), so the band is anchored a gap before that cell, or on the starting cell when that is nearer (Isaac run
# 2026-12-10: anchored on the start, the band sealed the robot in on the middle of a 2.5 m wide platform). The gap is
# edge_gap, or more for a far edge: the bound of a ray grazing an edge at range x reaches face_min below the surface
# only face_min * x / sensor height past it. Such a band runs from band_up before the anchor to band_down past that
# first lower cell, so it reaches as far over the edge as a band that starts on the edge cell.
# What this cannot do: an edge inside the blind zone that was never seen (the robot switched on, or its map cleared,
# beside a drop) has no cell proving it, and its band lies beyond it. Operating rule: no start / relocalisation within
# 1 m of a drop.
#
# Output (float32, cell_n x cell_n):
#   drop height [m], > 0   on band cells
#   0.0                    on a cell re-observed level: measured >= release_min_samples times, every cell within
#                          release_radius known and within release_step of it. Release evidence for the drop memory,
#                          with no height gate, so a tread or the lower floor seen from close by releases too.
#   NaN                    everywhere else (unknown, or not judged)
# Read by terrain_grid_node only. Never add it to drivability_filter.layers: mixed into drivability a drop is one more
# lethal cell, which clearBody erases next to the robot and the global memory cannot tell from a wall (Run B).
#
import math

import cupy as cp
import numpy as np

from elevation_mapping_cupy.plugins.plugin_manager import PluginBase

# Core layers the kernels read, in the order they take the layer offsets.
_INPUT_LAYERS = ("elevation", "is_valid", "time", "upper_bound", "is_upper_bound", "sample_count")

# Heights are float32: the difference of two stored heights is off by ~1e-7 m, so a drop built as exactly min_drop can
# read 0.29999995. Every detection threshold gets this much slack in the direction of detecting; the release test none.
_TOL = 1e-5

_COMMON = r"""
// Cells are row-major with row = y, col = x (kernels/custom_kernels.py). m is the core layer stack: layer L of cell q
// sits at m[L * n * n + q], and the kernels take the per-layer offsets o_*.
__device__ __forceinline__ bool drop_inside(const int r, const int c, const int n) {
    return r >= 0 && c >= 0 && r < n && c < n;
}
"""

_REACH_PREAMBLE = _COMMON + r"""
// One relaxation step of the reachable set (1.0 = a cell at the robot's level, 0.75 = a cell that level continues
// into, 0 = neither): a cell joins when it may (ok: measured, within reach_height of the robot's
// ground, not judged undrivable) and a cell of the set within two cells of it lies no more than slope * distance + tol
// higher or lower. Two cells, because a slope seen at a grazing angle is measured with holes. A riser or a wall is a
// step of more than that between neighbours, so the set stops at it.
// Why (Isaac runs 2026-12-11): with edges taken at the robot's own level only, the sides of a ramp became drops one
// metre at a time as the robot climbed. The band appeared beside or right in front of a robot already walking along
// the rim (the planners had no reason to keep off it), and Nav2 gave up there.
template <typename M, typename S, typename K>
__device__ float drop_reach(const ptrdiff_t i, M& m, S& src, K& ok, const int n, const int o_e,
                            const float slope, const float tol, const float res) {
    const int q = (int)i;
    if (src[q] > 0.5f) { return src[q]; }
    if (!(ok[q] > 0.5f)) { return 0.0f; }
    const int r = q / n;
    const int c = q - r * n;
    const float zq = m[o_e + q];
    for (int dr = -2; dr <= 2; ++dr) {
        for (int dc = -2; dc <= 2; ++dc) {
            const int rn = r + dr;
            const int cn = c + dc;
            if ((dr == 0 && dc == 0) || !drop_inside(rn, cn, n)) { continue; }
            const int k = rn * n + cn;
            if (!(src[k] > 0.5f)) { continue; }
            const float d = res * sqrtf((float)(dr * dr + dc * dc));
            if (fabsf(m[o_e + k] - zq) <= slope * d + tol) { return 0.75f; }
        }
    }
    return 0.0f;
}
"""

_BAND_PREAMBLE = _COMMON + r"""
// Direction k = 0..7 counter-clockwise from +col: even k axis steps (res), odd k diagonal steps (res * sqrt 2).
__device__ __forceinline__ int drop_dir_r(const int k) { return (k >= 1 && k <= 3) - (k >= 5); }
__device__ __forceinline__ int drop_dir_c(const int k) { return (k <= 1 || k == 7) - (k >= 3 && k <= 5); }

// A floor cell can be the far side of a real drop only beyond the shadow the edge casts, L = xe * dz / se for a sensor
// se above the edge at range xe. A low cell well inside that shadow was measured from somewhere else (a stale height,
// another floor). Within min_range of the map centre the test is skipped: there the lidars themselves sit far off the
// centre relative to the range (the front one well ahead and lower), so a shadow worked out from the centre means little.
__device__ __forceinline__ bool drop_consistent(const float xe, const float se, const float delta, const float dz,
                                                const float consistency, const float min_range) {
    if (xe < min_range) { return true; }
    if (se <= 0.05f) { return false; }
    return delta >= consistency * xe * dz / se;
}

// Evidence far from the robot is checked against the map. The measurement behind a lower cell, or behind the upper
// bound of a shadow cell, is a ray from the sensor (on the map centre) down to that cell, and a ray cannot pass through
// ground: a measured cell on the way that stands more than ray_clearance above the ray contradicts the evidence, which
// is then ignored. A real drop passes, because the ray that reaches the floor or bounds the shadow grazes the edge and
// has only shadow under it afterwards.
// Why (Isaac runs 2026-12-10): with the body rocking at the foot of a flight, floor returns 3-6 m away landed
// 0.3-0.6 m low (4-7 deg of attitude error). Their rays erase the floor cells they cross (visibility cleanup) and leave
// bounds below the floor, and a ray through a seam of the ground does the same along a line. Each such cell proved a
// "drop" next to the floor cells around it: up to 5 500 band cells on flat floor for 2 s, 14 m^2 of it remembered.
// Only evidence at ray_min_range or more from the sensor is tested. Nearer, the same attitude error is a small height
// (range x error, under min_drop), and evidence there is often older than the robot's last metres: the floor beside a
// flight seen from its top step lies in the platform's shadow once the robot stands on the platform, and the ray from
// where it stands now would wrongly contradict it (measured on the same runs: without the range limit 13-20 % of the
// band at real edges was lost, with it none). Cells within min_range of the centre never count as blockers, for the
// reason given at drop_consistent.
template <typename M>
__device__ bool drop_ray_clear(M& m, const int n, const int o_e, const int o_v, const int rq, const int cq,
                               const float eq, const float res, const float min_range, const float ray_clearance,
                               const float ray_min_range) {
    const float half = 0.5f * (float)(n - 1);
    const float fr = (float)rq - half;
    const float fc = (float)cq - half;
    const float len = sqrtf(fr * fr + fc * fc);  // cells
    if (len * res < ray_min_range) { return true; }
    const int first = (int)ceilf(min_range / res);
    const int last = (int)len - 1;               // stops one cell short of the evidence cell
    for (int s = first > 1 ? first : 1; s <= last; ++s) {
        const float f = (float)s / len;
        const int rc = (int)floorf(half + fr * f + 0.5f);
        const int cc = (int)floorf(half + fc * f + 0.5f);
        if (!drop_inside(rc, cc, n)) { continue; }
        const int k = rc * n + cc;
        if (m[o_v + k] > 0.5f && m[o_e + k] - eq * f > ray_clearance) { return false; }
    }
    return true;
}

// K1 + K2 for edge cell i: find the drop beyond it in each direction, then scatter the largest one over the band.
// The band is written with atomicMax on the int view of the float: every value is >= 0, and for non-negative IEEE
// floats the bit pattern orders like the value, so overlapping bands from neighbouring edges keep the largest drop.
template <typename M, typename B, typename S>
__device__ void drop_band(
        const ptrdiff_t i, M& m, B& band, S& reach, const int n,
        const int o_e, const int o_v, const int o_t, const int o_u, const int o_b, const int o_s,
        const float res, const float min_drop,
        const float back_step, const float face_min, const float face_slope, const float low_max_age,
        const float consistency, const float consistency_min_range, const float ray_clearance,
        const float ray_min_range, const float edge_min_samples, const int use_upper_bound,
        const int run_axis, const int run_diag,
        const int up_axis, const int up_diag, const int down_axis, const int down_diag,
        const int gap_axis, const int gap_diag) {
    const int e = (int)i;
    // an edge is a well-measured cell of the surface the robot can walk onto (reach: its own level, and what that
    // level continues into)
    if (!(reach[e] > 0.5f) || !(m[o_v + e] > 0.5f) || !(m[o_s + e] >= edge_min_samples)) { return; }
    const bool level = reach[e] > 0.9f;
    const float ze = m[o_e + e];
    const int r = e / n;
    const int c = e - r * n;
    // the sensor sits on the map centre (the mapper's index convention puts it at (n - 1) / 2)
    const float half = 0.5f * (float)(n - 1);
    const float fr = (float)r - half;
    const float fc = (float)c - half;
    const float xe = res * sqrtf(fr * fr + fc * fc);
    const float se = -ze;  // sensor height above the edge surface

    float drop = 0.0f;
    unsigned int dirs = 0u;
    int anchor[8];  // steps from the edge cell to the cell the band is anchored on, per direction
    int lower[8];   // steps from the edge cell to the first cell proven below the surface, per direction
    for (int k = 0; k < 8; ++k) {
        const int dr = drop_dir_r(k);
        const int dc = drop_dir_c(k);
        const bool diag = (k & 1) != 0;
        // the surface continues two cells behind the edge at the edge's height
        const int rb = r - 2 * dr;
        const int cb = c - 2 * dc;
        if (!drop_inside(rb, cb, n)) { continue; }
        const int b = rb * n + cb;
        if (!(m[o_v + b] > 0.5f) || !(fabsf(m[o_e + b] - ze) <= back_step)) { continue; }

        const float step = diag ? res * 1.41421356f : res;
        const int run = diag ? run_diag : run_axis;
        const int near_gap = diag ? gap_diag : gap_axis;
        // How far the walk may go over cells nothing proves lower. For an edge at the robot's level that is the whole
        // run: the sensor looks down on it from sensor_height and what it cannot see behind it is shadow. An edge
        // above or below that level is another matter: seen from below, the top of a platform is unknown without
        // being a void, and with the sensor barely above the edge (se small) the ray over it comes down so slowly
        // that "unseen so far" covers metres. There the walk stops after the grazing distance of the edge itself,
        // at most 3 x edge_gap, and after edge_gap alone when the sensor is less than 0.20 m above the edge.
        // Why (Isaac run open09, 2026-12-11): from the foot of a flight the rim of the platform 0.85 m up (above the
        // sensor) threw 2.5 m bands across the unseen platform and over the top of the flight, which closed it.
        int free_run = run;
        if (!level) {
            free_run = near_gap;
            if (se >= 0.20f) {
                const int graze = (int)ceilf(face_min * xe / se / step);
                free_run = graze > near_gap ? (graze < 3 * near_gap ? graze : 3 * near_gap) : near_gap;
            }
        }
        float found = 0.0f;
        int low = 0;  // first step of the walk that provably lies below the surface
        for (int j = 1; j <= run; ++j) {
            const int rc = r + j * dr;
            const int cc = c + j * dc;
            if (!drop_inside(rc, cc, n)) { break; }
            const int q = rc * n + cc;
            const float delta = (float)j * step;
            if (m[o_v + q] > 0.5f) {
                const float dz = ze - m[o_e + q];
                if (dz >= min_drop) {
                    // the first cell that low decides, evidence or not. The shadow test is for a floor seen over
                    // the edge. An edge above or below the robot's level (the rim of a ramp ahead) can have its
                    // floor on the sensor's own side, seen directly: nearer than the edge, it needs no shadow.
                    const float qr = fr + (float)(j * dr);
                    const float qc = fc + (float)(j * dc);
                    const bool direct = !level && res * sqrtf(qr * qr + qc * qc) < xe;
                    if (m[o_t + q] <= low_max_age
                            && (direct || drop_consistent(xe, se, delta, dz, consistency, consistency_min_range))
                            && drop_ray_clear(m, n, o_e, o_v, rc, cc, m[o_e + q], res, consistency_min_range,
                                              ray_clearance, ray_min_range)) {
                        found = dz;
                        if (low == 0) { low = j; }
                    }
                    break;
                }
                // a cell hanging on the cliff face (below a face_slope line from the edge): keep walking
                if (dz >= face_min && dz >= face_slope * delta) {
                    if (low == 0) { low = j; }
                    continue;
                }
                // walkable continuation or a higher surface: no drop this way
                break;
            }
            bool below = false;  // this unknown cell is proven lower than the surface
            if (use_upper_bound != 0 && m[o_b + q] > 0.5f) {
                const float dz = ze - m[o_u + q];
                // a bound the map contradicts says nothing about this cell: walk on
                if (dz >= face_min
                        && !drop_ray_clear(m, n, o_e, o_v, rc, cc, m[o_u + q], res, consistency_min_range,
                                           ray_clearance, ray_min_range)) {
                    if (j > free_run) { break; }
                    continue;
                }
                if (dz >= face_min) {
                    below = true;
                    if (low == 0) { low = j; }
                }
                if (dz >= min_drop) { found = dz; break; }
            }
            if (!below && j > free_run) { break; }
        }
        if (found > 0.0f) {
            dirs |= 1u << k;
            drop = fmaxf(drop, found);
            // gap in steps: edge_gap, or what the grazing ray needs at the range of that first lower cell
            const float lr = fr + (float)(low * dr);
            const float lc = fc + (float)(low * dc);
            int far_gap = (int)ceilf(face_min * res * sqrtf(lr * lr + lc * lc) / fmaxf(se, 0.05f) / step);
            if (far_gap > free_run) { far_gap = free_run; }
            const int a = low - 1 - (far_gap > near_gap ? far_gap : near_gap);
            anchor[k] = a > 0 ? a : 0;
            lower[k] = low;
        }
    }
    if (dirs == 0u) { return; }

    const int bits = __float_as_int(drop);
    for (int k = 0; k < 8; ++k) {
        if ((dirs & (1u << k)) == 0u) { continue; }
        const int dr = drop_dir_r(k);
        const int dc = drop_dir_c(k);
        const bool diag = (k & 1) != 0;
        const int n_up = diag ? up_diag : up_axis;
        const int n_down = diag ? down_diag : down_axis;
        const int a = anchor[k];
        if (a == 0) {
            // the drop starts at the edge cell
            atomicMax((int*)&band[e], bits);
            // up: back onto the surface while it stays at the edge's height
            for (int s = 1; s <= n_up; ++s) {
                const int rc = r - s * dr;
                const int cc = c - s * dc;
                if (!drop_inside(rc, cc, n)) { break; }
                const int q = rc * n + cc;
                if (!(m[o_v + q] > 0.5f) || !(fabsf(m[o_e + q] - ze) <= back_step)) { break; }
                atomicMax((int*)&band[q], bits);
            }
        }
        // unseen floor between the edge cell and the drop: the band starts band_up before the anchor, on cells of the
        // walk (all unknown, or the walk would have stopped), never behind the edge cell
        const int first = a == 0 ? 1 : (a - n_up > 1 ? a - n_up : 1);
        // down: out over the edge while the cells are unknown or below it, band_down past the first lower cell (with
        // unseen floor between the edge cell and that cell the band is that much longer)
        // Off the robot's level the band is the rim alone, up to the anchor: what lies beyond a rim seen from below
        // or from the side is as a rule the floor the robot stands on or will walk on (the foot of a ramp's flank, of
        // a platform), measured or still in the rim's shadow, and must stay free. The rim is line enough for the
        // planners; the full band comes when the robot is on that surface and the edge at its level.
        const int last = level ? lower[k] - 1 + n_down : a;   // level: >= n_down, lower[k] >= 1
        for (int s = first; s <= last; ++s) {
            const int rc = r + s * dr;
            const int cc = c + s * dc;
            if (!drop_inside(rc, cc, n)) { break; }
            const int q = rc * n + cc;
            if (m[o_v + q] > 0.5f && !(ze - m[o_e + q] >= face_min)) { break; }
            atomicMax((int*)&band[q], bits);
        }
    }
}
"""

_OUT_PREAMBLE = _COMMON + r"""
// K3 for cell i: the band value, else 0.0 where the cell is re-observed level, else NaN.
template <typename M, typename B>
__device__ float drop_out(const ptrdiff_t i, M& m, B& band, const int n, const int o_e, const int o_v, const int o_s,
                          const float release_min_samples, const int release_cells, const float release_step) {
    const int q = (int)i;
    const float d = band[q];
    if (d > 0.0f) { return d; }
    const float unknown = __int_as_float(0x7fc00000);
    if (!(m[o_v + q] > 0.5f) || !(m[o_s + q] >= release_min_samples)) { return unknown; }
    const int r = q / n;
    const int c = q - r * n;
    const float zq = m[o_e + q];
    // the whole square of release_cells around it known and level: a window touching a shadow or an edge never releases
    for (int dr = -release_cells; dr <= release_cells; ++dr) {
        for (int dc = -release_cells; dc <= release_cells; ++dc) {
            const int rn = r + dr;
            const int cn = c + dc;
            if (!drop_inside(rn, cn, n)) { return unknown; }
            const int k = rn * n + cn;
            if (!(m[o_v + k] > 0.5f) || !(fabsf(m[o_e + k] - zq) <= release_step)) { return unknown; }
        }
    }
    return 0.0f;
}
"""

_BAND_KERNEL = cp.ElementwiseKernel(
    in_params=(
        "raw float32 m, raw float32 reach, int32 n, int32 o_e, int32 o_v, int32 o_t, int32 o_u, int32 o_b, int32 o_s, "
        "float32 res, float32 min_drop, float32 back_step, "
        "float32 face_min, float32 face_slope, float32 low_max_age, float32 consistency, "
        "float32 consistency_min_range, float32 ray_clearance, float32 ray_min_range, float32 edge_min_samples, "
        "int32 use_upper_bound, "
        "int32 run_axis, int32 run_diag, int32 up_axis, int32 up_diag, int32 down_axis, int32 down_diag, "
        "int32 gap_axis, int32 gap_diag"
    ),
    out_params="raw float32 band",
    operation=(
        "drop_band(i, m, band, reach, n, o_e, o_v, o_t, o_u, o_b, o_s, res, min_drop, "
        "back_step, face_min, face_slope, low_max_age, consistency, consistency_min_range, ray_clearance, "
        "ray_min_range, edge_min_samples, use_upper_bound, run_axis, run_diag, up_axis, up_diag, down_axis, "
        "down_diag, gap_axis, gap_diag);"
    ),
    preamble=_BAND_PREAMBLE,
    name="drop_filter_band",
)

_REACH_KERNEL = cp.ElementwiseKernel(
    in_params="raw float32 m, raw float32 src, raw float32 ok, int32 n, int32 o_e, float32 slope, float32 tol, float32 res",
    out_params="raw float32 dst",
    operation="dst[i] = drop_reach(i, m, src, ok, n, o_e, slope, tol, res);",
    preamble=_REACH_PREAMBLE,
    name="drop_filter_reach",
)

_OUT_KERNEL = cp.ElementwiseKernel(
    in_params=(
        "raw float32 m, raw float32 band, int32 n, int32 o_e, int32 o_v, int32 o_s, "
        "float32 release_min_samples, int32 release_cells, float32 release_step"
    ),
    out_params="raw float32 out",
    operation=(
        "out[i] = drop_out(i, m, band, n, o_e, o_v, o_s, release_min_samples, release_cells, release_step);"
    ),
    preamble=_OUT_PREAMBLE,
    name="drop_filter_out",
)


def _floor_cells(length: float, step: float) -> int:
    """Whole steps that fit in length (2.5 m / 0.05 m is 50, not 49 from float rounding)."""
    return int(math.floor(length / step + 1e-6))


def _ceil_cells(length: float, step: float) -> int:
    """Steps needed to cover length (0.40 m / 0.05 m is 8, not 9 from float rounding)."""
    return int(math.ceil(length / step - 1e-6))


def _round_cells(length: float, step: float) -> int:
    """Nearest step count, halves up (Python's round() would send 0.5 to 0)."""
    return int(math.floor(length / step + 0.5))


def _as_bool(value, name: str) -> bool:
    """A YAML boolean; a quoted 'False' must not read as True."""
    if isinstance(value, (bool, np.bool_)):
        return bool(value)
    if isinstance(value, (int, np.integer)) and value in (0, 1):
        return bool(value)
    if isinstance(value, str) and value.strip().lower() in ("true", "false", "1", "0"):
        return value.strip().lower() in ("true", "1")
    raise ValueError(f"drop_filter: {name} must be a boolean, got {value!r}")


class DropFilter(PluginBase):
    """Drop height [m] on the band at a drop edge, 0.0 on cells re-observed level, NaN elsewhere.

    Output semantics (float32, cell_n x cell_n): > 0 is the height [m] of the drop the band cell belongs to (the largest
    one when bands overlap); 0.0 is release evidence (cell measured >= release_min_samples times, its release_radius
    square known and within release_step); NaN is no information. See the module header for the rule.

    Args:
        cell_n (int): map width/height in cells (injected by the manager).
        resolution (float): cell size [m] (injected by the manager).
        min_drop (float): height an edge must fall to be a drop [m].
        level_band (float): an edge lies within this of the ground under the robot [m], or on what that ground
            continues into (reach_*).
        reach_height (float): the surface the robot stands on is followed up and down slopes to cells within this of
            the ground under the robot [m], and their edges count too (0 = edges at the robot's level only). Such an
            edge gets the rim as its band (the edge cell and band_up), nothing beyond it; a flight of stairs is followed
            as well where the map has smeared its risers.
        reach_slope (float): steepest rise or fall the surface is followed over, as a tangent (0.45 = 24 deg).
        reach_tol (float): height noise allowed on top of that between two cells [m]; a riser is more than
            reach_slope * 0.10 + reach_tol.
        reach_dist (float): how far the surface is followed from a cell at the robot's level [m].
        reach_range (float): the surface is followed only this close to the sensor [m]. Farther out the map's own
            height errors (attitude error x range: 0.3-0.6 m at 5 m) are as large as min_drop, on ground the robot is
            not level with there is no sensor_height to judge them by, and floor 4-5 m away was banded (Isaac run
            open09, 2026-12-11). Edges at the robot's level count at any range, as before.
        reach_min_drivability (float): cells the mapper's drivability layer scores below this are not followed over
            (rough ground, vegetation); cells it has not judged are. Ignored when the layer is missing.
        drivability_layer (str): name of that plugin layer.
        sensor_height (float): map origin (lidar_frame) above the ground the robot stands on [m]; must match the
            robot profile's sensor_height.
        max_run (float): longest walk from an edge across the shadow [m].
        band_up (float): band onto the surface behind the edge [m] (at least one cell).
        band_down (float): band out over the edge [m]; must cover footprint front extension + ring + one cell.
        edge_gap (float): with unseen floor between the edge cell and the first cell proven below the surface, the
            band is anchored at least this far before that cell [m]; farther for a far edge (the bound of a ray grazing
            an edge at range x reaches face_min below it after face_min * x / sensor height). Must be below band_down.
        edge_min_samples (int): clouds an edge cell needs (sample_count).
        release_min_samples (int): clouds a cell needs to give release evidence.
        back_step (float): largest height difference from the edge to the cell two steps behind it [m].
        face_min (float): a cell this much below the edge may hang on the cliff face [m].
        face_slope (float): ... if it is also below the line of this slope from the edge (tan 60 deg = 1.73).
        low_max_age (float): a lower cell counts only if measured within this many seconds (time layer).
        use_upper_bound (bool): let the upper bound of a shadow cell prove the drop.
        consistency (float): fraction of the edge's own shadow length a lower cell must lie beyond.
        consistency_min_range (float): edges closer to the sensor than this skip the consistency test [m]; the ray
            test below starts at this range from the sensor.
        ray_clearance (float): evidence (a lower cell or a bound) is ignored when a measured cell on the ray from the
            sensor to it stands more than this above the ray [m]. Large enough for the lidars' offsets from the map
            centre and for the height noise of an edge cell; must be below min_drop.
        ray_min_range (float): only evidence at least this far from the sensor gets the ray test [m] (nearer evidence
            may have been measured from where the robot stood a moment ago).
        release_radius (float): half width of the square that must be known and level for release [m].
        release_step (float): largest height difference inside that square [m]; must be below min_drop.
    """

    def __init__(
        self,
        cell_n: int = 100,
        resolution: float = 0.05,
        min_drop: float = 0.30,
        level_band: float = 0.25,
        reach_height: float = 0.0,
        reach_slope: float = 0.45,
        reach_tol: float = 0.03,
        reach_dist: float = 4.0,
        reach_range: float = 2.5,
        reach_min_drivability: float = 0.3,
        drivability_layer: str = "drivability",
        sensor_height: float = 0.74,
        max_run: float = 2.5,
        band_up: float = 0.05,
        band_down: float = 0.40,
        edge_gap: float = 0.20,
        edge_min_samples: int = 2,
        release_min_samples: int = 3,
        back_step: float = 0.10,
        face_min: float = 0.05,
        face_slope: float = 1.73,
        low_max_age: float = 3.0,
        use_upper_bound: bool = True,
        consistency: float = 0.5,
        consistency_min_range: float = 1.5,
        ray_clearance: float = 0.15,
        ray_min_range: float = 2.5,
        release_radius: float = 0.10,
        release_step: float = 0.20,
        **kwargs,
    ):
        self.cell_n = int(cell_n)
        self.resolution = float(resolution)
        self.min_drop = float(min_drop)
        self.level_band = float(level_band)
        self.reach_height = float(reach_height)
        self.reach_slope = float(reach_slope)
        self.reach_tol = float(reach_tol)
        self.reach_dist = float(reach_dist)
        self.reach_range = float(reach_range)
        self.reach_min_drivability = float(reach_min_drivability)
        self.drivability_layer = str(drivability_layer)
        self.sensor_height = float(sensor_height)
        self.max_run = float(max_run)
        self.band_up = float(band_up)
        self.band_down = float(band_down)
        self.edge_gap = float(edge_gap)
        self.edge_min_samples = float(edge_min_samples)
        self.release_min_samples = float(release_min_samples)
        self.back_step = float(back_step)
        self.face_min = float(face_min)
        self.face_slope = float(face_slope)
        self.low_max_age = float(low_max_age)
        self.use_upper_bound = _as_bool(use_upper_bound, "use_upper_bound")
        self.consistency = float(consistency)
        self.consistency_min_range = float(consistency_min_range)
        self.ray_clearance = float(ray_clearance)
        self.ray_min_range = float(ray_min_range)
        self.release_radius = float(release_radius)
        self.release_step = float(release_step)
        self._validate()
        if kwargs:
            # a misspelt key would otherwise leave its parameter at the default without a word
            print(f"drop_filter: ignoring unknown parameters {sorted(kwargs)}")

        res = self.resolution
        diag = res * math.sqrt(2.0)
        run = (_floor_cells(self.max_run, res), _floor_cells(self.max_run, diag))
        up = (max(1, _round_cells(self.band_up, res)), max(1, _round_cells(self.band_up, diag)))
        down = (_ceil_cells(self.band_down, res), _ceil_cells(self.band_down, diag))
        gap = (_ceil_cells(self.edge_gap, res), _ceil_cells(self.edge_gap, diag))
        f32, i32 = np.float32, np.int32
        self._n = i32(self.cell_n)
        # kernel scalars, fixed for the life of the plugin; thresholds carry the _TOL slack toward detecting
        self._band_args = (
            f32(res), f32(self.min_drop - _TOL),
            f32(self.back_step + _TOL), f32(self.face_min - _TOL), f32(self.face_slope),
            f32(self.low_max_age + _TOL), f32(self.consistency), f32(self.consistency_min_range),
            f32(self.ray_clearance), f32(self.ray_min_range), f32(self.edge_min_samples), i32(self.use_upper_bound),
            i32(run[0]), i32(run[1]), i32(up[0]), i32(up[1]), i32(down[0]), i32(down[1]),
            i32(gap[0]), i32(gap[1]),
        )
        self._out_args = (
            f32(self.release_min_samples), i32(_floor_cells(self.release_radius, res)), f32(self.release_step),
        )
        # the surface is followed two cells per relaxation step
        self._reach_steps = _ceil_cells(self.reach_dist, 2.0 * res) if self.reach_height > 0.0 else 0
        self._reach_args = (f32(self.reach_slope), f32(self.reach_tol), f32(res))
        # cells within reach_range of the sensor (the map centre, index (n - 1) / 2)
        k = (cp.arange(self.cell_n, dtype=cp.float32) - cp.float32(0.5 * (self.cell_n - 1))) * cp.float32(res)
        self._reach_near = (k[:, None] ** 2 + k[None, :] ** 2) <= cp.float32(self.reach_range) ** 2
        # the band K1+K2 scatter into, reused every evaluation
        self._band = cp.zeros((self.cell_n, self.cell_n), dtype=cp.float32)

    def _validate(self):
        """Raise ValueError on a configuration that cannot work: the mapper must die at start-up where it is seen,
        not run with a guard that is silently weaker than configured."""
        for name in ("min_drop", "level_band", "sensor_height", "max_run", "band_down", "ray_clearance"):
            value = getattr(self, name)
            if not value > 0.0:
                raise ValueError(f"drop_filter: {name} must be > 0, got {value}")
        if not self.release_step < self.min_drop:
            raise ValueError(
                f"drop_filter: release_step ({self.release_step}) must be below min_drop ({self.min_drop}), "
                "or a drop edge could be released as level ground")
        # a negative value here would switch part of the detector off (no edges, no walk, no fresh cells)
        for name in ("band_up", "edge_gap", "back_step", "face_min", "face_slope", "low_max_age", "consistency",
                     "consistency_min_range", "ray_min_range", "release_radius", "release_step", "edge_min_samples",
                     "release_min_samples", "reach_height", "reach_slope", "reach_tol", "reach_dist", "reach_range"):
            value = getattr(self, name)
            if not value >= 0.0:
                raise ValueError(f"drop_filter: {name} must be >= 0, got {value}")
        if not self.face_min <= self.min_drop:
            raise ValueError(f"drop_filter: face_min ({self.face_min}) must not exceed min_drop ({self.min_drop})")
        if not self.ray_clearance < self.min_drop:
            raise ValueError(
                f"drop_filter: ray_clearance ({self.ray_clearance}) must be below min_drop ({self.min_drop}), "
                "or ground on the ray would never contradict a drop of min_drop")
        if self.reach_height > 0.0:
            if not self.reach_height >= self.level_band:
                raise ValueError(
                    f"drop_filter: reach_height ({self.reach_height}) must be 0 (off) or at least level_band "
                    f"({self.level_band})")
            # the surface must not be followed down a drop: two cells apart at most, a fall of min_drop must not pass
            if not self.reach_slope * 2.0 * math.sqrt(2.0) * self.resolution + self.reach_tol < self.min_drop:
                raise ValueError(
                    f"drop_filter: reach_slope ({self.reach_slope}) and reach_tol ({self.reach_tol}) would follow the "
                    f"surface down a drop of min_drop ({self.min_drop}) at {self.resolution} m cells")
        if not self.edge_gap < self.band_down:
            raise ValueError(
                f"drop_filter: edge_gap ({self.edge_gap}) must be below band_down ({self.band_down}), "
                "or the band would lie on unseen floor before the drop only")
        if self.cell_n < 1 or not self.resolution > 0.0:
            raise ValueError(f"drop_filter: bad grid, {self.cell_n} cells at {self.resolution} m")

    def _layer_offsets(self, layer_names):
        """Offsets of the input layers in the flattened map stack, found by name, not by position."""
        offsets = []
        for name in _INPUT_LAYERS:
            try:
                index = layer_names.index(name)
            except ValueError:
                raise ValueError(
                    f"drop_filter needs the core layer '{name}'; the map has {list(layer_names)}") from None
            offsets.append(np.int32(index * self.cell_n * self.cell_n))
        return offsets

    def _reach(self, m, o_e, o_v, plugin_layers, plugin_layer_names):
        """1.0 on the cells whose edges count: measured cells at the level of the ground under the robot, and with
        reach_height > 0 the cells that level continues into (see drop_reach)."""
        n = self.cell_n
        e = m[int(o_e) // (n * n)]
        valid = m[int(o_v) // (n * n)] > 0.5
        h = cp.abs(e + cp.float32(self.sensor_height))
        reach = (valid & (h <= cp.float32(self.level_band + _TOL))).astype(cp.float32)
        if self._reach_steps == 0:
            return reach
        ok = valid & (h <= cp.float32(self.reach_height)) & self._reach_near
        if plugin_layers is not None and self.drivability_layer in list(plugin_layer_names):
            d = plugin_layers[list(plugin_layer_names).index(self.drivability_layer)]
            ok &= ~(d < cp.float32(self.reach_min_drivability))   # NaN (not judged) compares false: followed
        ok = ok.astype(cp.float32)
        other = cp.empty_like(reach)
        for _ in range(self._reach_steps):
            _REACH_KERNEL(m, reach, ok, self._n, o_e, *self._reach_args, other, size=n * n)
            reach, other = other, reach
        return reach

    def __call__(
        self,
        elevation_map: cp.ndarray,
        layer_names,
        plugin_layers: cp.ndarray,
        plugin_layer_names,
        semantic_map: cp.ndarray,
        semantic_layer_names,
        *args,
        **kwargs,
    ) -> cp.ndarray:
        """Drop layer of the current map. The rotation the manager passes arrives in *args and is not needed: the
        walk runs in all 8 directions."""
        n = self.cell_n
        if elevation_map.ndim != 3 or tuple(elevation_map.shape[1:]) != (n, n):
            raise ValueError(f"drop_filter: map of shape {elevation_map.shape}, expected (layers, {n}, {n})")
        o_e, o_v, o_t, o_u, o_b, o_s = self._layer_offsets(layer_names)
        # the mapper's stack is already contiguous float32, so this is the same array, not a copy
        m = cp.ascontiguousarray(elevation_map, dtype=cp.float32)

        reach = self._reach(m, o_e, o_v, plugin_layers, plugin_layer_names)
        self._band.fill(0.0)
        _BAND_KERNEL(m, reach, self._n, o_e, o_v, o_t, o_u, o_b, o_s, *self._band_args, self._band, size=n * n)
        out = cp.empty((n, n), dtype=cp.float32)
        _OUT_KERNEL(m, self._band, self._n, o_e, o_v, o_s, *self._out_args, out, size=n * n)
        return out
