"""Overhead structure seen from a higher level (docs/design.md 17.36).

The mapper cuts at max_height_range above the SENSOR: from an upper floor a beam or a slab over the stairs BELOW passes and
walls them off. Here a point more than `clear` above the GROUND the mapping run recorded (terrain_height.npz) is dropped
before fusion.

The record holds ONE height per cell: where an upper floor runs over ground also mapped from below, it can be the lower one.
So a point no more than `own` above the surface the robot stands on is always kept, or the floor under the robot, its edges
and the obstacles on it would be dropped. The price: overhead structure reaching down to within `own` of that level stays.
"""
import os

import numpy as np
from scipy import ndimage


def load_ground(height_npz, reach=0.2):
    """(ground, x0, y0, res): ground float32 (H, W), row = y, column = x, NaN = not recorded; x0, y0 the lower-left
    corner [m, map frame]; res the cell side [m]. None when the file is missing or holds no height.
    ground is the HIGHEST recorded value within `reach` [m]: real ground at the upper side of an edge or a riser stays
    under the limit, also with a localization error of that size."""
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
    """points (N, 3) in the map frame -> bool (N,): False = more than `clear` [m] above the known ground under the point. A
    point without recorded ground is kept. stand_z: height of the surface the robot stands on (map frame), None = the
    `own` [m] rule off."""
    points = np.asarray(points)
    H, W = ground.shape
    j = np.floor((points[:, 0] - x0) / res).astype(np.int64)
    i = np.floor((points[:, 1] - y0) / res).astype(np.int64)
    inside = (i >= 0) & (i < H) & (j >= 0) & (j < W)
    g = np.full(points.shape[0], np.nan, np.float32)
    g[inside] = ground[i[inside], j[inside]]
    with np.errstate(invalid="ignore"):                  # NaN ground compares False: kept
        over = points[:, 2] - g > float(clear)
    if stand_z is not None:
        over &= points[:, 2] - float(stand_z) > float(own)
    return ~over
