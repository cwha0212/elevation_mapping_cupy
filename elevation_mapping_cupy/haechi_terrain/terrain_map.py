"""(haechi_terrain.terrain_map; CLI: scripts/terrain_map_merge.py) Merge the terrain PRIOR into the SLAM 2D map -> map_terrain.pgm/yaml, the elevation stack's 2D map of a map folder.

A mapping run leaves NAVI's artifacts in ~/map_folder/<map>/<submap>/ (map.pcd, map.pgm + map.yaml from the octomap
projection, marker_map.yaml, hybrid: map_global.yaml) and, with `haechi.launch.py prior_record:=true`, the terrain prior
(map_terrain_prior.pgm/yaml + terrain_prior.npz, terrain_prior_recorder). This script puts the two together on the
geometry of map.yaml (origin, resolution, size), so the result is a drop-in Nav2 map file beside the SLAM one:

  map_terrain.png / map_terrain.yaml   mode scale, 0 free .. 89 terrain cost (capped, never a wall) .. 100 SLAM wall,
                                       unknown = transparent (alpha 0). PNG, not PGM: nav2's map_io has no unknown
                                       pixel in scale mode (205 would come back as cost 19); only alpha < 1 is unknown.

Per cell (same rule as terrain_global_node's 'override' merge, prior-only):
  SLAM wall (map.pgm occupied)   -> 100, whatever the terrain says (the terrain never sees a wall face)
  terrain prior judged the cell  -> prior cost (0..cap), replacing SLAM free/unknown
  otherwise                      -> the SLAM value (free 0 / unknown)

map.pgm is never modified (decision 2026-10-21): the robot's default nav2 keeps loading map.yaml, the elevation
variant loads map_terrain.yaml (nav2 `map:=`) or hands map_terrain_prior.yaml to terrain_global_node.

The yaml thresholds are chosen so nav2's map_server (mode scale: occ = (255 - pixel) / 255) returns the cost back:
occupied_thresh 0.995 makes only pixel 0 (SLAM wall) lethal 100, free_thresh 0.005 makes pixel 254 free 0, everything
between comes back as the baked cost (+-1). With the Humble default 0.65 a prior of 89 would read as a wall. Verified
with nav2_map_server (Humble, 2026-10-21): wall -> 100, alpha 0 -> -1, cost 89 -> 89, free -> 0. The global costmap
then needs trinary_costmap false (nav2_params_elevation.yaml). (For comparison, NAVI's own map.yaml with free_thresh
0.25 makes map_server read its 205 unknown pixels as FREE.)

  terrain_map_merge.py <map_dir>                       # map.yaml + map_terrain_prior.yaml in that folder -> map_terrain.*
  terrain_map_merge.py <map_dir> --prior <yaml> --out <stem> --cap 89   # stem -> <stem>.png + <stem>.yaml
  terrain_map_merge.py <map_dir> --map map_slam.yaml   # another SLAM map file in the folder

Runs automatically at the end of terrain_prior_recorder's save when map.yaml already exists in its out_dir, and from
the CLI any time later (the SLAM pgm is written by laserMapping at mapping shutdown, so the recorder may be first).
"""
import os

import numpy as np

from . import config
from .stairs_raster import rasterise

UNKNOWN_PIXEL = 205
OCCUPIED_THRESH = 0.995
FREE_THRESH = 0.005


def _read_map(yaml_path):
    """Nav2 map yaml + pgm -> (cost int16 HxW with row 0 = bottom, -1 unknown, 0 free, 100 wall or 1..99 scaled), info."""
    import yaml
    from PIL import Image
    y = yaml.safe_load(open(yaml_path))
    img = np.array(Image.open(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), y["image"])))[::-1]
    transparent = None
    if img.ndim == 3:
        if img.shape[2] == 4:
            transparent = img[..., 3] == 0
        img = img[..., 0]
    if int(y.get("negate", 0)):
        img = 255 - img
    cost = np.full(img.shape, -1, np.int16)
    if str(y.get("mode", "trinary")) == "scale":
        k = (img != UNKNOWN_PIXEL) if transparent is None else ~transparent
        cost[k] = np.round(100.0 * (1.0 - img[k] / 254.0)).astype(np.int16)
    else:
        # pixel classes as laserMapping writes them (0 wall / 205 unknown / 254 free), like terrain_global_node's loader;
        # the yaml thresholds are nav2's reading, and with free_thresh 0.25 nav2 itself reads 205 as free
        cost[img < 50] = 100
        cost[img > 230] = 0
    return cost, y


def _write_map(stem_path, cost, info):
    """cost (-1 unknown / 0..100, row 0 = bottom) -> <stem>.pgm + <stem>.yaml (mode scale, thresholds see module doc)."""
    from PIL import Image
    img = np.full(cost.shape, UNKNOWN_PIXEL, np.uint8)
    k = cost >= 0
    img[k] = np.round(254.0 * (1.0 - np.clip(cost[k], 0, 100) / 100.0)).astype(np.uint8)
    rgba = np.zeros(cost.shape + (4,), np.uint8)
    rgba[..., :3] = img[..., None]
    rgba[..., 3] = np.where(k, 255, 0).astype(np.uint8)       # unknown = transparent (nav2 scale mode)
    Image.fromarray(rgba[::-1], "RGBA").save(stem_path + ".png")
    o = info["origin"]
    with open(stem_path + ".yaml", "w") as f:
        f.write("image: %s\nmode: scale\nresolution: %.4f\norigin:\n- %.4f\n- %.4f\n- %.4f\nnegate: 0\n"
                "occupied_thresh: %.3f\nfree_thresh: %.3f\n" % (os.path.basename(stem_path) + ".png", float(info["resolution"]),
                                                               float(o[0]), float(o[1]), float(o[2]) if len(o) > 2 else 0.0,
                                                               OCCUPIED_THRESH, FREE_THRESH))


def _resample(cost, info_src, shape, info_dst):
    """Nearest-cell resample of a cost grid onto another map geometry; -1 where the source has no cell."""
    H, W = shape
    res_d = float(info_dst["resolution"]); ox_d, oy_d = float(info_dst["origin"][0]), float(info_dst["origin"][1])
    res_s = float(info_src["resolution"]); ox_s, oy_s = float(info_src["origin"][0]), float(info_src["origin"][1])
    rows, cols = np.mgrid[0:H, 0:W]
    X = ox_d + (cols + 0.5) * res_d; Y = oy_d + (rows + 0.5) * res_d
    gi = np.floor((Y - oy_s) / res_s).astype(int); gj = np.floor((X - ox_s) / res_s).astype(int)
    ok = (gi >= 0) & (gi < cost.shape[0]) & (gj >= 0) & (gj < cost.shape[1])
    out = np.full((H, W), -1, np.int16)
    out[ok] = cost[gi[ok], gj[ok]]
    return out


def stairs_lane_cost(stairs_yaml, X, Y, base=8, edge=45):
    """Lane-centre gradient inside the registered flights and their end margins: cost = base at the flight centreline,
    rising linearly to `edge` at the lateral limits. NavFn then runs the global path down the middle of every flight and
    arrives square to the first riser (the A-3 wedge, 2026-10-29: a diagonal entry from the landing). Returns float HxW
    with NaN where no flight applies."""
    import yaml
    d = yaml.safe_load(open(stairs_yaml)); out = np.full(X.shape, np.nan)
    for f in d.get("flights", []):
        p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"])
        s = (X - p0[0]) * ax[0] + (Y - p0[1]) * ax[1]; l = (X - p0[0]) * lat[0] + (Y - p0[1]) * lat[1]
        s1 = f["s0"] + (f["n"] - 1) * f["tread"] + 0.20
        lc = 0.5 * (f["l_lo"] + f["l_hi"]); half = max(0.3, 0.5 * (f["l_hi"] - f["l_lo"]))
        m = (s >= f["s0"] - 1.5) & (s <= s1 + 1.5) & (l >= f["l_lo"]) & (l <= f["l_hi"])
        c = base + (edge - base) * np.clip(np.abs(l - lc) / half, 0, 1)
        out[m] = np.where(np.isnan(out[m]), c[m], np.minimum(out[m], c[m]))
    return out


def stairs_cells(stairs_yaml, map_yaml, shape, info, lateral_margin=0.0):
    """bool HxW on the map geometry: registered stair segments (flights + landings + margins, walls cut) of map_stairs.yaml."""
    import yaml
    d = yaml.safe_load(open(stairs_yaml))
    if not d.get("flights"):
        return np.zeros(shape, bool)
    res = float(info["resolution"])
    grid, x0, y0, _, _ = rasterise(d["flights"], d.get("staircases", []), res, map_yaml=map_yaml, lateral_margin=lateral_margin)
    ox, oy = float(info["origin"][0]), float(info["origin"][1])
    out = np.zeros(shape, bool)
    yy, xx = np.nonzero(grid >= 50)
    i = np.round((y0 + (yy + 0.5) * res - oy) / res - 0.5).astype(int); j = np.round((x0 + (xx + 0.5) * res - ox) / res - 0.5).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < shape[0]) & (j < shape[1]); out[i[ok], j[ok]] = True
    return out


LOW_BAND = 0.05         # [m] tops of one cell within this of each other are one run of like readings
LOW_KEEP = 5            # views in a row a level must last before it can be the cell's lowest top
LOW_COUNT = 0.15        # [m] a view counts as "at the lowest top" up to this far above it (below low_step_max 0.20)


def track_lowest_top(hi_min, n_low, n_seen, run, n_run, hi, k, band=LOW_BAND, keep=LOW_KEEP, count=LOW_COUNT):
    """One view of the mapping run into the record of what a cell looked like when it was emptiest. In place.
      hi      the highest height per cell in this view, k the cells this view measured
      hi_min  the lowest top the cell has STAYED at: for `keep` views in a row within `band` (NaN = none yet)
      n_low   in how many views the top was no more than `count` above hi_min
      n_seen  in how many views the cell had a height at all (n_low / n_seen = the share of them at the lowest level)
      run, n_run   working state, not saved: the level of the current run of like readings and its length
    Why (2026-12-17, docs/design.md 17.35): `hi` of terrain_height.npz is the LAST view of a cell, and somebody who walks
    behind the mapping robot is the last thing every cell on the way shows (1F bag: blobs 1.0-1.5 m high that were there in
    5-28 % of the views of their cells). The merge took them for steps and kept the SLAM speckle beside them as walls.
    Why runs and a wide count: far cells read 0.1-0.3 m low for a view or two. As a plain minimum that one reading held
    the lowest top of 15 % of the raised cells on that map, and the floor seen in every other view no longer counted."""
    def more(n, m):
        n[m] = np.minimum(n[m].astype(np.int64) + 1, np.iinfo(n.dtype).max).astype(n.dtype)
    with np.errstate(invalid="ignore"):
        cont = k & (np.abs(hi - run) <= band)
    fresh = k & ~cont
    run[fresh] = hi[fresh]; n_run[fresh] = 1
    more(n_run, cont)
    with np.errstate(invalid="ignore"):
        lower = k & (n_run >= keep) & (~np.isfinite(hi_min) | (run < hi_min - band))      # a lower level that lasted
        again = lower & ~(hi_min - run <= count)       # the first level, or one far below the old: its count starts here
    n_low[again] = n_run[again]
    hi_min[lower] = run[lower]
    with np.errstate(invalid="ignore"):
        near = k & ~again & (hi <= hi_min + count)
    more(n_low, near)
    more(n_seen, k)


def ground_evidence(height_npz, shape, info, radius, step_max, settled_views=0, settled_share=0.5, transient_max=2.0, settled_area=0.06,
                    settled_fringe=0.30, whole_cell=False, stats=None):
    """(flat, stepped), bool HxW on the map geometry, from the heights the mapping run recorded (terrain_height.npz of
    terrain_prior_recorder: x0, y0, res, lo, hi; NaN = not measured).
      flat     the ground is MEASURED level: every cell within `radius` has a height (the ground on all sides was seen;
               next to a face seen from one side only the other side is missing and nothing is claimed) and the highest
               minus the lowest height within `radius` is below `step_max`.
      stepped  a height step is MEASURED: the heights that were seen within `radius` differ by `step_max` or more.
               whole_cell: by the TOPS of the cells only, so the lower level must fill a whole cell of the record.
               A cell holds the lowest and the highest of its four 0.05 m readings; one reading 0.15-0.3 m below
               the floor inside a cell (1F map, open floor before the stairs) is then not a step. A post still is.
    settled_views > 0 (and a record with hi_min, n_low, n_seen: track_lowest_top): a cell whose top stayed at least
    `step_max` (and at most `transient_max`: a person, a cart, not the floor above) lower than its last view for that
    many views is left out of the height range (it still counts as measured: the ground there was seen), when one more
    thing holds:
      - it was at the lower top in at least `settled_share` of the views it had a height in (what the last view showed
        was not there most of the time), or
      - it lies in a connected blob of such cells of at least `settled_area` m2 (0 = this test off). Something that wide
        is not missed by the lidar for a second, so ground seen empty there WAS empty, however long the thing then stood.
    The two tell a person (wide, or there at the end of the cell's views only) from a thin post found a second late
    (narrow, and there from then on), which stays.
    settled_fringe [m] > 0: so are the cells joined to such a cell within that distance whose last top is LOW_BAND or
    more above their own lowest lasting top. That is the low rim of what left: the elevation map lowers a cell over
    several views, and the robot was out of range before it was done (1F map: 0.15-0.19 m left, which with a low
    reading beside it made the 0.20 m "step" that kept half of the speckle).
    stats (a dict) gets 'settled' = the number of cells left out."""
    from scipy import ndimage
    d = np.load(height_npz)
    lo, hi, res = np.asarray(d["lo"], np.float32), np.asarray(d["hi"], np.float32), float(d["res"])
    gone = np.zeros(hi.shape, bool)
    if settled_views > 0 and all(n in d.files for n in ("hi_min", "n_low", "n_seen")):
        hm = np.asarray(d["hi_min"], np.float32); nl = np.asarray(d["n_low"], np.float64)
        with np.errstate(invalid="ignore"):
            cand = np.isfinite(hm) & (nl >= settled_views) & (hi - hm >= step_max) & (hi - hm <= transient_max)
        gone = cand & (nl >= settled_share * np.asarray(d["n_seen"], np.float64))
        if settled_area > 0 and cand.any():
            blob, _ = ndimage.label(cand, structure=np.ones((3, 3)))
            gone |= cand & (np.bincount(blob.ravel())[blob] * res * res >= settled_area - 1e-9)
        reach = int(round(settled_fringe / res))
        if reach >= 1 and gone.any():
            with np.errstate(invalid="ignore"):
                rim = np.isfinite(hm) & (nl >= settled_views) & (hi - hm >= LOW_BAND) & (hi - hm < step_max)
            gone = ndimage.binary_dilation(gone, structure=np.ones((3, 3)), iterations=reach, mask=gone | rim)
        if stats is not None:
            stats["settled"] = int(gone.sum())
    k = int(np.ceil(radius / res - 1e-9)); yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
    disk = (xx * xx + yy * yy) * res * res <= radius * radius + 1e-9
    seen = np.isfinite(lo) & np.isfinite(hi)
    full = ndimage.minimum_filter(seen.astype(np.uint8), footprint=disk, mode="constant", cval=0) == 1
    # the heights of a `gone` cell are not compared: its last view is what left, and its lowest top can be a low reading
    use = seen & ~gone
    top = ndimage.maximum_filter(np.where(use, hi, -np.inf), footprint=disk, mode="constant", cval=-np.inf)
    bottom = ndimage.minimum_filter(np.where(use, lo, np.inf), footprint=disk, mode="constant", cval=np.inf)
    with np.errstate(invalid="ignore"):
        rng = np.where(np.isfinite(top) & np.isfinite(bottom), top - bottom, 0.0)      # nothing seen in reach: no claim
    src = dict(resolution=res, origin=[float(d["x0"]), float(d["y0"])])
    flat = _resample((full & (rng < step_max)).astype(np.int16), src, shape, info) == 1
    if whole_cell:
        low = ndimage.minimum_filter(np.where(use, hi, np.inf), footprint=disk, mode="constant", cval=np.inf)
        with np.errstate(invalid="ignore"):
            rng = np.where(np.isfinite(top) & np.isfinite(low), top - low, 0.0)
    stepped = _resample((rng >= step_max).astype(np.int16), src, shape, info) == 1
    return flat, stepped


def flat_ground(height_npz, shape, info, radius, step_max):
    """The `flat` half of ground_evidence."""
    return ground_evidence(height_npz, shape, info, radius, step_max)[0]


def merge_terrain_map(map_yaml, prior_yaml, out_stem, cap=None, log=print, stairs_yaml="", stairs_cost=None, speckle_cells=None, speckle_prior_max=None,
                      stairs_lateral_margin=None, lane_gradient=True, swath_r=None, lane_edge=None, speckle_edge_r=None, speckle_edge_len=None,
                      low_step_max=None, low_step_r=None, height_npz=None, transient_views=None, transient_share=None,
                      transient_max=None, transient_area=None, transient_fringe=None, step_whole_cell=None):
    """Permissive global map (2026-10-29): the global planner only needs the certain walls; whether a cell is really
    passable is decided by the live elevation when the robot gets there. So: SLAM occupied clusters up to speckle_cells
    whose terrain prior is at most speckle_prior_max are dropped (projection noise, low clutter), registered stairs are
    written at their full measured width (the local grid keeps its own lateral margin), and the prior stays a cost, never
    a wall (cap)."""
    """Write <out_stem>.pgm/.yaml; returns a dict of counts. Raises on missing inputs.
    stairs_yaml (map_stairs.yaml registered at mapping time): its segments are written at stairs_cost, over the SLAM wall
    (the 2D projection draws flights as occupied) and over the prior (which judges risers non-drivable). Without this the
    staircase was a wall in the global map and the planner only got through where the live terrain happened to override it.
    Numbers left None come from config/setups/haechi/stairs.yaml (terrain_map_merge section)."""
    m = config.load("terrain_map_merge")
    cap = int(m.get("cap", 89)) if cap is None else cap
    stairs_cost = int(m.get("stairs_cost", 8)) if stairs_cost is None else stairs_cost
    lane_edge = int(m.get("lane_edge", 45)) if lane_edge is None else lane_edge
    speckle_cells = int(m.get("speckle_cells", 20)) if speckle_cells is None else speckle_cells
    speckle_prior_max = int(m.get("speckle_prior_max", 60)) if speckle_prior_max is None else speckle_prior_max
    speckle_edge_r = float(m.get("speckle_edge_r", 0.15)) if speckle_edge_r is None else speckle_edge_r
    speckle_edge_len = float(m.get("speckle_edge_len", 2.0)) if speckle_edge_len is None else speckle_edge_len
    stairs_lateral_margin = float(m.get("lateral_margin", 0.0)) if stairs_lateral_margin is None else stairs_lateral_margin
    swath_r = float(m.get("swath_r", 0.23)) if swath_r is None else swath_r
    low_step_max = float(m.get("low_step_max", 0.20)) if low_step_max is None else low_step_max
    low_step_r = float(m.get("low_step_r", 0.30)) if low_step_r is None else low_step_r
    transient_views = int(m.get("transient_views", 10)) if transient_views is None else transient_views
    transient_share = float(m.get("transient_share", 0.5)) if transient_share is None else transient_share
    transient_max = float(m.get("transient_max", 2.0)) if transient_max is None else transient_max
    transient_area = float(m.get("transient_area", 0.06)) if transient_area is None else transient_area
    transient_fringe = float(m.get("transient_fringe", 0.30)) if transient_fringe is None else transient_fringe
    step_whole_cell = bool(m.get("step_whole_cell", False)) if step_whole_cell is None else step_whole_cell
    height_npz = os.path.join(os.path.dirname(os.path.abspath(prior_yaml)), "terrain_height.npz") if height_npz is None else height_npz
    slam, info = _read_map(map_yaml)
    prior, pinfo = _read_map(prior_yaml)
    prior[prior >= 100] = -1               # walls copied into a bake are the SLAM map's business
    prior[prior > cap] = cap
    prior = _resample(prior, pinfo, slam.shape, info)
    merged = slam.copy()
    judged = prior >= 0
    merged[judged] = prior[judged]
    wall = slam >= 100
    # A low step is not a wall (2026-12-16, docs/design.md 17.26). Mapped by walking round a platform, the 2D projection
    # draws the 0.14 m step between the platform and its terrace as a wall: seen from the ground the step's face lies in
    # the projection's height band (fts202: 4 % of that edge walled when mapped from on top only, 100 % after the loop; a
    # 219-cell cluster, so not speckle, and the terrace was closed off). The prior cost cannot tell it from a real face
    # (dropping every SLAM wall on ground the prior calls drivable removed 569 cells on 12 sim maps, 188 of them real
    # faces). The height can: a SLAM wall cell on ground MEASURED level (flat_ground: heights all round within low_step_r,
    # range below low_step_max) is dropped, in clusters of any size. Without terrain_height.npz (maps made before
    # 2026-12-16, or a recorder without the 'elevation' layer) nothing changes. low_step_max 0 = off.
    # The same heights also say where a small cluster is NOT noise: after the rule above the prior-based speckle rule still
    # erased 1045 cells on 11 sim maps, 288 of them on real faces (the edges of a gap across a platform: ftr211 97 % of
    # one walled in the SLAM map, 18 % after the merge), and 258 of those 288 sat in clusters touching ground with a
    # MEASURED step (against 21 of the 617 that were truly flat). So a small cluster that touches such ground stays a wall.
    # What stood there and left is not a wall (2026-12-17, docs/design.md 17.35). The heights above are the LAST view of
    # each cell, and a person who follows the mapping robot is the last thing the cells on the way show: on the 1F bag map
    # 201 of the 240 speckle cells left in front of the left staircase were kept by the "measured step" exception, beside
    # blobs 0.3-0.8 m wide and 1.0-1.5 m high that their cells showed in 5-28 % of the views. A record made since then also
    # holds the lowest top each cell stayed at and for how many of its views (hi_min, n_low, n_seen). Where that was at
    # least transient_views views, and transient_share of the cell's views or a blob of transient_area, those heights are
    # used (ground_evidence settled_views):
    #   - the "measured step" exception only counts a step that was there when the ground was emptiest, and
    #   - a small cluster (<= speckle_cells) on ground that was level then is dropped, whatever the prior says (where the
    #     person stood long enough the prior reads not drivable too).
    # Larger clusters keep the last view: one height per cell cannot tell a floor from the landing above it, and a wall
    # is not worth that risk. Without hi_min in the record (maps made before) nothing changes. transient_views 0 = off.
    n_low = n_step = n_gone = n_settled = 0
    stepped = flat_s = None
    if low_step_max > 0 and os.path.isfile(height_npz):
        try:
            flat, stepped = ground_evidence(height_npz, slam.shape, info, low_step_r, low_step_max, whole_cell=step_whole_cell)
            if transient_views > 0:
                st_ = {}
                flat_s, stepped = ground_evidence(height_npz, slam.shape, info, low_step_r, low_step_max,
                                                  settled_views=transient_views, settled_share=transient_share,
                                                  transient_max=transient_max, settled_area=transient_area,
                                                  settled_fringe=transient_fringe, whole_cell=step_whole_cell, stats=st_)
                n_settled = int(st_.get("settled", 0))
                if not n_settled:
                    flat_s = None
            drop = wall & flat
            n_low = int(drop.sum()); wall = wall & ~drop
            merged[drop] = np.where(judged[drop], prior[drop], 0)
            if n_low:
                log("low step: %d SLAM occupied cells dropped (ground measured level: heights all round within %.2f m, "
                    "range < %.2f m)" % (n_low, low_step_r, low_step_max))
        except Exception as e:  # noqa: BLE001 - the map is written either way, with these walls kept
            log("low-step rule skipped: %s" % e)
    elif low_step_max > 0:
        log("low-step rule not applied: no %s (the mapping run saved no heights)" % os.path.basename(height_npz))
    # 2D-projection speckle (2026-10-29, 1f live map): small occupied clusters on open floor where the terrain prior judged
    # the ground drivable are projection noise, not walls (33 % of the floor-box occupied cells were clusters <= 8 cells,
    # 79 % of those with prior <= 30; real walls/pillars are large clusters with the prior at cap or unjudged). They are
    # dropped; everything else the SLAM map calls a wall stays a wall.
    # Not speckle (2026-12-16, docs/design.md 17.25): the side face of a platform is a 1-2 cell line in the SLAM map, broken
    # into pieces of <= 20 cells, and the cells themselves often read prior <= 60. The rule above erased them (ftr209: 408
    # cells, the west face from 100 % to 79 % walled, a 1.0 m hole the global plan then went through). A small cluster stays
    # a wall, whole, when a BAND of ground the terrain judged not drivable (prior > speckle_prior_max, 8-connected, at least
    # speckle_edge_len long corner to corner) lies within speckle_edge_r of any of its cells: it stands on an edge. Two sim
    # maps: of the erased face cells 111 -> 9 and 56 -> 8 stay erased. Short blobs of bad ground (a person's trace, clutter)
    # do not count: with any blob the two real maps got back 46-60 % of what the rule erased, with bands >= 2 m 26-34 %.
    # speckle_edge_r 0 = the rule as it was.
    n_speckle = n_edge = 0
    if speckle_cells > 0:
        from scipy import ndimage
        lab, nlab = ndimage.label(wall, structure=np.ones((3, 3)))
        if nlab:
            size = np.bincount(lab.ravel()); small = (size[lab] <= speckle_cells) & wall
            if flat_s is not None:
                gone = small & flat_s
                n_gone = int(gone.sum()); wall = wall & ~gone; small = small & ~gone
                merged[gone] = np.where(judged[gone], prior[gone], 0)
                if n_gone:
                    log("transient: %d SLAM occupied cells in clusters <= %d dropped (the ground there was seen level and empty "
                        "for >= %d views of the mapping run: what the last view showed there, up to %.1f m high, was not always "
                        "there; %d cells of the height record judged by their lowest top)" % (
                            n_gone, speckle_cells, transient_views, transient_max, n_settled))
            drop = small & judged & (prior <= speckle_prior_max)
            if speckle_edge_r > 0 and drop.any():
                k = int(np.ceil(speckle_edge_r / float(info["resolution"]) - 1e-9)); yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
                bad_lab, n_bad = ndimage.label(judged & (prior > speckle_prior_max), structure=np.ones((3, 3)))
                length = np.zeros(n_bad + 1)
                for i_, sl_ in enumerate(ndimage.find_objects(bad_lab), 1):
                    length[i_] = np.hypot(sl_[0].stop - sl_[0].start, sl_[1].stop - sl_[1].start) * float(info["resolution"])
                near_bad = ndimage.binary_dilation(length[bad_lab] >= speckle_edge_len, structure=(xx * xx + yy * yy) <= k * k)
                ids = np.unique(lab[small & near_bad]); keep = small & np.isin(lab, ids[ids > 0])
                n_edge = int((drop & keep).sum()); drop = drop & ~keep
            if stepped is not None and drop.any():
                ids = np.unique(lab[small & stepped]); keep = small & np.isin(lab, ids[ids > 0])
                n_step = int((drop & keep).sum()); drop = drop & ~keep
            n_speckle = int(drop.sum()); wall = wall & ~drop
            merged[drop] = prior[drop]
    # the mapping robot's own swath: SLAM occupied cells within swath_r of the mapping trajectory (stairs_record.npz, same
    # folder) are projection noise / the operator (the robot walked there) -> not walls. On the 1f real map 46 such cells in
    # 20 clusters blocked 12 % of the real route's footprint (B terrace where the robot stood 25 s); without them 2.3 %.
    n_swath = 0
    # mapping_path.npz (written by stairs_fit, stays with the map) or the full record while it still exists
    rec = next((p for p in (os.path.join(os.path.dirname(os.path.abspath(map_yaml)), n) for n in ("mapping_path.npz", "stairs_record.npz")) if os.path.isfile(p)), "")
    if swath_r > 0 and rec:
        try:
            from scipy import ndimage
            L = np.load(rec)["lidar"]; res_ = float(info["resolution"]); ox_, oy_ = float(info["origin"][0]), float(info["origin"][1])
            sw = np.zeros(slam.shape, bool)
            i = np.round((L[:, 1] - oy_) / res_ - 0.5).astype(int); j = np.round((L[:, 0] - ox_) / res_ - 0.5).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < sw.shape[0]) & (j < sw.shape[1]); sw[i[ok], j[ok]] = True
            k = int(np.ceil(swath_r / res_)); yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
            sw = ndimage.binary_dilation(sw, structure=(xx * xx + yy * yy) <= k * k)
            drop = wall & sw; n_swath = int(drop.sum()); wall = wall & ~drop
            merged[drop] = np.where(judged[drop], prior[drop], 0)
            if n_swath:
                log("swath: %d SLAM occupied cells within %.2f m of the mapping trajectory dropped (the robot walked there)" % (n_swath, swath_r))
        except Exception as e:  # noqa: BLE001
            log("swath rule skipped: %s" % e)
    merged[wall] = 100
    n_stairs = 0
    if stairs_yaml and os.path.isfile(stairs_yaml):
        st = stairs_cells(stairs_yaml, map_yaml, slam.shape, info, stairs_lateral_margin)
        n_stairs = int(st.sum()); merged[st] = stairs_cost
        if lane_gradient:
            res_ = float(info["resolution"]); ox_, oy_ = float(info["origin"][0]), float(info["origin"][1])
            yy_, xx_ = np.mgrid[0:slam.shape[0], 0:slam.shape[1]]
            lane = stairs_lane_cost(stairs_yaml, ox_ + (xx_ + 0.5) * res_, oy_ + (yy_ + 0.5) * res_, base=stairs_cost, edge=lane_edge)
            k = st & np.isfinite(lane); merged[k] = np.round(lane[k]).astype(merged.dtype)
            log("stairs: lane-centre gradient %d..%d applied on %d of the stair cells" % (stairs_cost, lane_edge, int(k.sum())))
        log("stairs: %d cells of %s written at cost %d (%d of them were SLAM walls)" % (n_stairs, os.path.basename(stairs_yaml), stairs_cost, int((st & wall).sum())))
    if n_speckle or n_edge or n_step:
        log("speckle: %d SLAM occupied cells in clusters <= %d with prior <= %d dropped; %d more kept as walls (their cluster "
            "is within %.2f m of a band of not-drivable ground >= %.1f m long), %d more kept (their cluster touches ground with a "
            "measured height step >= %.2f m)" % (n_speckle, speckle_cells, speckle_prior_max, n_edge, speckle_edge_r, speckle_edge_len,
                                                 n_step, low_step_max))
    _write_map(out_stem, merged, info)
    stats = dict(width=int(slam.shape[1]), height=int(slam.shape[0]), resolution=float(info["resolution"]),
                 slam_wall=int(wall.sum()), slam_free=int((slam == 0).sum()), slam_unknown=int((slam < 0).sum()),
                 terrain_judged=int(judged.sum()), terrain_over_free=int((judged & (slam == 0)).sum()),
                 terrain_over_unknown=int((judged & (slam < 0)).sum()), terrain_cost_cells=int((judged & (prior > 0)).sum()),
                 terrain_at_cap=int((judged & (prior >= cap)).sum()), stairs=n_stairs, speckle_dropped=n_speckle, speckle_kept_edge=n_edge,
                 low_step_dropped=n_low, speckle_kept_step=n_step, transient_dropped=n_gone, settled_cells=n_settled,
                 out=out_stem + ".yaml")
    log("map_terrain: %dx%d @ %.3f m -> %s | SLAM wall %d free %d unknown %d | terrain judged %d (over free %d, over unknown %d), "
        "cost>0 %d, at cap %d" % (stats["width"], stats["height"], stats["resolution"], stats["out"], stats["slam_wall"], stats["slam_free"],
                                  stats["slam_unknown"], stats["terrain_judged"], stats["terrain_over_free"], stats["terrain_over_unknown"],
                                  stats["terrain_cost_cells"], stats["terrain_at_cap"]))
    return stats
