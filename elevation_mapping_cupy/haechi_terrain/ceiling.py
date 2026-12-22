"""Overhead structure seen from a higher level (docs/design.md 17.36). numpy + scipy, no ROS.

The mapper keeps a point only when it is no more than max_height_range above the SENSOR (and under a ramp close to the
robot): that is how a ceiling stays out of the height map. On an upper floor the sensor is high, so a beam or a slab over
the stairs BELOW passes that test, and the cells under it take its height: a wall across stairs and landings the robot
walked when the map was made. Seen on the 1F site on 2026-12-17, on both staircases and only on the way down (structure
2.7 .. 3.8 m up, sensor at 2.4 .. 2.6 m).

With the heights the mapping run recorded (terrain_height.npz) the same test is made against the GROUND under the point:
a point more than `clear` above the known ground is overhead structure and is dropped before fusion. Nothing else
changes:
  - a point within `clear` of the ground is kept, so a wall, a person or a box standing there is mapped as before (cut
    at ground + clear, where the sensor test cuts at sensor + max_height_range);
  - where no ground was recorded, and outside the record, every point is kept;
  - a point no more than `own` above the surface the robot stands on is kept whatever the record says. The record
    holds ONE height per cell: where an upper floor runs over ground the robot also mapped from below (a bridge, a
    gallery), the recorded ground can be the lower one, and without this the floor under the robot, the obstacles on
    it and its edges would be dropped while it walks the upper one. With it the floor, its edges and the lowest `own`
    of everything standing on it stay. The price: overhead structure that reaches down to within `own` of the robot's
    standing level is kept (as before the rule), which is the case once the robot stands more than about
    (headroom under the structure - own) above the ground below it.

ground: per cell the lowest height the cell stayed at while it was watched (`hi_min`, in records made from 2026-12-17)
or, without it, the lowest reading of its last view (`lo`); then the HIGHEST such value within `reach` of the cell. The
last step keeps real ground under the limit at the upper side of a platform edge or a riser and under a localization
error of that size, and makes a cell next to a wall take the wall's height (no cut there: as before).
"""
import os

import numpy as np
from scipy import ndimage


def load_ground(height_npz, reach=0.2):
    """(ground, x0, y0, res): ground float32 (H, W), row = y, column = x, NaN = not recorded; x0, y0 the lower-left
    corner [m, map frame]; res the cell side [m]. None when the file is missing or holds no height."""
    if not height_npz or not os.path.isfile(height_npz):
        return None
    d = np.load(height_npz)
    if "lo" not in d.files:
        return None
    g = d["lo"].astype(np.float32)
    if "hi_min" in d.files:
        settled = d["hi_min"].astype(np.float32)
        g = np.where(np.isfinite(settled), settled, g)
    res = float(d["res"])
    known = np.isfinite(g)
    if not known.any():
        return None
    k = int(round(max(float(reach), 0.0) / res))
    if k > 0:
        g = ndimage.maximum_filter(np.where(known, g, -np.inf), size=2 * k + 1, mode="constant", cval=-np.inf)
        g[~np.isfinite(g)] = np.nan
    return g.astype(np.float32), float(d["x0"]), float(d["y0"]), res


def keep_mask(points, ground, x0, y0, res, clear, stand_z=None, own=0.5):
    """points (N, 3) in the map frame -> bool (N,): False = more than `clear` [m] above the known ground under the point
    (overhead structure). A point over a cell without ground, or outside the record, is kept. With `stand_z` (height of
    the surface the robot stands on, map frame) a point no more than `own` [m] above it is kept as well."""
    points = np.asarray(points)
    H, W = ground.shape
    j = np.floor((points[:, 0] - x0) / res).astype(np.int64)
    i = np.floor((points[:, 1] - y0) / res).astype(np.int64)
    inside = (i >= 0) & (i < H) & (j >= 0) & (j < W)
    g = np.full(points.shape[0], np.nan, np.float32)
    g[inside] = ground[i[inside], j[inside]]
    with np.errstate(invalid="ignore"):                  # NaN ground: the comparison is False, the point is kept
        over = points[:, 2] - g > float(clear)
    if stand_z is not None:
        over &= points[:, 2] - float(stand_z) > float(own)
    return ~over
