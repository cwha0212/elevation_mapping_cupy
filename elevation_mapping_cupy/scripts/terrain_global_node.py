#!/usr/bin/env python3
"""Accumulate the rolling terrain grid into a global map for Nav2's GLOBAL costmap.

The elevation map is only a 10 m window around the robot. This node remembers the terrain grid on the geometry of /map,
merges it with /map and publishes it transient-local; the global costmap's static_layer reads that instead of /map.

Parameters
  input_topic, output_topic
  map_topic       map_server's map (transient local); its geometry defines the global grid
  mode            'last' = last judgement wins | 'max' = never forgets a lethal cell
  merge           'override' = a judged cell replaces the /map value (cleans a dirty map) | 'max' = /map lethal is permanent
  rate_hz         publish rate (full-map message; keep low)
  forget_s        a terrain cell not re-seen for this long [s] falls back to prior > /map; 0 = never
  lethal_forget_s a cell last written from lethal evidence and not judged lethal again for this long [s] falls back to
                  prior > /map; 0 = never, not in mode 'max' (haechi.launch.py: terrain_lethal_forget_s). Only the global
                  grid forgets, not the local costmap. Never forgotten: confirmed drop cells (log mode included), registered
                  flights (needs stairs_map), lethal written before the clock runs (sim time 0)
  lethal_forget_keep_m  margin around a registered flight that is never forgotten either [m]
  lethal_votes    lethal terrain sub-cells needed to make a map cell lethal
  lethal_as       value published for lethal terrain (99 = high cost, not a wall; 100 = wall)
  judge_radius    only terrain cells this close to the window centre (= the robot) are believed [m]: farther returns are
                  sparse, at grazing angles, and read as non-drivable; their memory is neither written nor cleared. 0 = off
  prior_file      terrain prior made at mapping time (terrain_map_bake.py; 0..100 = cost), used until a cell is judged live;
                  its cells >= 100 (SLAM walls) are left to /map. '' or a missing file = no prior
  prior_cap       upper limit of a prior cost: a baked prior is never a wall
  stairs_map      map_stairs.yaml, for the flight skirt and lethal_forget_keep_m; '' = none
  flight_skirt_m, flight_skirt_cost, flight_skirt_foot  width [m] (0 = off), cost and run past the foot [m] of the skirt
  drop_topic      drop grid voted into the drop memory (docs/design.md section 5, haechi_terrain/drop_memory.py): 100 = live
                  drop outside the stairs lane, 50 = inside it, 0 = level ground seen again, -1 = nothing;
                  info.origin.position.z = robot z. Confirmed cells are published 100 (a wall, inflated). '' = off
  drop_apply      False = log mode: the memory is kept and its crop published, the global grid is not changed
  drop_memory_topic  memory around the last drop grid for terrain_grid_node: 100 confirmed, 30 candidate, -1 else; '' = off
  drop_far_cost   cost of a live drop beyond drop_judge_radius (see far_drop); >= 100 = lethal at any range
  drop_judge_radius [m], drop_confirm_votes, drop_confirm_window_s, drop_release_votes, drop_jump_dz [m],
  drop_jump_rate [m/s], drop_jump_hold_s, drop_forget_s (0 = never): the DropMemory numbers
  drop_memory_rate_hz, drop_memory_crop  publish rate and side [m] of the crop square (the terrain window is 10 m)
  flight_obstacle_topic  obstacles on registered flights (>= 50; docs/design.md 17.27), published 100 (a wall, inflated);
                  '' = off
"""
import os

import numpy as np
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# ROS parameter -> (DropMemory keyword, default); docs/design.md section 8
DROP_MEMORY_PARAMS = {
    "drop_judge_radius": ("judge_radius", 4.0),
    "drop_confirm_votes": ("confirm_votes", 5),
    "drop_confirm_window_s": ("confirm_window_s", 2.0),
    "drop_release_votes": ("release_votes", 5),
    "drop_jump_dz": ("jump_dz", 0.15),
    "drop_jump_rate": ("jump_rate", 1.0),
    "drop_jump_hold_s": ("jump_hold_s", 10.0),
    "drop_forget_s": ("forget_s", 0.0),
}
DROP_FRESH_S = 1.0   # a drop grid older than this (node clock) says nothing about the local grid being merged


def flight_obstacle_cells(a, ax0, ay0, ares, ox, oy, res, shape):
    """Obstacle grid a (>= 50 = obstacle; lower-left corner ax0, ay0; cell side ares) -> bool grid `shape` (H, W) at
    (ox, oy), cell side res: True where a map cell holds the centre of an obstacle cell."""
    out = np.zeros(shape, bool)
    ii, jj = np.nonzero(np.asarray(a) >= 50)
    if len(ii):
        gi = np.floor((ay0 + (ii + 0.5) * ares - oy) / res).astype(np.int64)
        gj = np.floor((ax0 + (jj + 0.5) * ares - ox) / res).astype(np.int64)
        ok = (gi >= 0) & (gi < shape[0]) & (gj >= 0) & (gj < shape[1])
        out[gi[ok], gj[ok]] = True
    return out


def flight_keep_mask(stairs_raster, flights, x0, y0, shape, res, k):
    """Cells where lethal_forget_s never forgets: every registered flight (trajectory-only: its walked strip) widened by
    k [m] on all four sides."""
    wide = [dict(f, l_lo=float(f["l_lo"]) - k, l_hi=float(f["l_hi"]) + k) for f in flights]
    return stairs_raster.flight_footprints(wide, x0, y0, shape, res, flight_margin=k, inset=0.0, foot_margin=k,
                                           traj_half=0.41 + k)


class TerrainGlobal(Node):
    def __init__(self):
        super().__init__("terrain_global_node")
        self.declare_parameter("input_topic", "/terrain/local_grid")
        self.declare_parameter("output_topic", "/terrain/global_grid")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("mode", "last")
        # not above 1 Hz: the full-map message (MBs) overflows the UDP receive buffer of reliable subscribers at 2 Hz
        self.declare_parameter("rate_hz", 1.0)
        self.declare_parameter("forget_s", 0.0)
        self.declare_parameter("lethal_forget_s", 0.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("lethal_forget_keep_m", 1.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("lethal_votes", 2)
        # 99: StaticLayer (trinary off) scales it to 251, below the inscribed 253 NavFn treats as a wall, so a narrow lane
        # never seals the robot in. The hard constraint is the local costmap's terrain layer (100) and the global /scan layer.
        self.declare_parameter("lethal_as", 99)
        self.declare_parameter("merge", "override")
        self.declare_parameter("prior_file", "")
        self.declare_parameter("prior_cap", 89)
        self.declare_parameter("judge_radius", 4.0)
        # Flight skirt (docs/design.md 16.4): cost strips beside every registered flight, so the planner leaves a flight
        # through its ends. A cost, not a wall.
        self.declare_parameter("stairs_map", "")
        self.declare_parameter("flight_skirt_m", 0.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("flight_skirt_cost", 89)
        # Coupled to LaneAlignCritic (navi_nav2), which forbids turning within the footprint reach of a flight end (0.98 m
        # for haechi): 1.2 = that reach + tracking error + one cell, so routes turn outside it (docs/design.md 17.21).
        self.declare_parameter("flight_skirt_foot", 1.2, ParameterDescriptor(dynamic_typing=True))
        # dynamic_typing on the numbers: a 10 for 10.0 in stairs.yaml would otherwise stop the node at start
        self.declare_parameter("drop_topic", "")
        self.declare_parameter("drop_apply", True)
        self.declare_parameter("drop_memory_topic", "/terrain/drop_memory")
        drop_numbers = {name: default for name, (_, default) in DROP_MEMORY_PARAMS.items()}
        drop_numbers.update(drop_memory_rate_hz=5.0, drop_memory_crop=10.5, drop_far_cost=89)
        for name, default in drop_numbers.items():
            self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("flight_obstacle_topic", "")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode, self.forget = str(g("mode")), float(g("forget_s"))
        self.lethal_votes = int(g("lethal_votes")); self.lethal_as = int(g("lethal_as")); self.merge = str(g("merge"))
        self.judge_radius = float(g("judge_radius"))
        self.lethal_forget = float(g("lethal_forget_s"))
        self.keep_m = float(g("lethal_forget_keep_m"))
        self.keep = None         # bool on the /map geometry: lethal never forgotten there
        self.prior_src = self._load_prior(str(g("prior_file")), int(g("prior_cap")))   # (cost HxW int16, ox, oy, res) or None
        self.prior = None        # on the /map geometry (int8, -1 none)
        self.skirt = None        # on the /map geometry (int8 cost, 0 none)
        self.skirt_m, self.skirt_cost = float(g("flight_skirt_m")), int(g("flight_skirt_cost"))
        self.skirt_foot = float(g("flight_skirt_foot"))
        self.flights = []
        if (self.skirt_m > 0 or (self.lethal_forget > 0 and self.mode != "max")) and str(g("stairs_map")):
            stairs_path = os.path.expanduser(str(g("stairs_map")))
            if not os.path.isfile(stairs_path):
                # not an error: NAVI always passes <map>/map_stairs.yaml, a map without stairs has none
                self.get_logger().info("no stairs map at %s: no flight skirt, lethal is forgotten on the whole map" % stairs_path)
            else:
                try:
                    from haechi_terrain import stairs_raster
                    self.stairs_raster = stairs_raster
                    self.flights = stairs_raster.load(stairs_path).get("flights") or []
                except Exception as e:
                    self.get_logger().error("flight skirt and lethal keep mask off: stairs map %s not loaded: %s" % (stairs_path, e))
        self.map = None          # /map (int8 HxW)
        self.terr = None         # accumulated terrain cost, -1 unknown
        self.seen = None         # node time of the last write [s], 0 = never
        self.lseen = None        # node time the current value was written from lethal evidence [s], NaN = not lethal evidence
        self.n_in = 0
        self.drop_topic, self.drop_apply = str(g("drop_topic")), bool(g("drop_apply"))
        self.make_dmem = None    # /map info -> DropMemory on that geometry; None = drop guard off
        self.dmem = None         # DropMemory on the current /map geometry
        self.drop_centre = None  # centre [m] of the last drop grid (= the robot): where the memory crop is cut
        self.drop_last = None    # the last drop grid (int8 HxW, ox, oy, res, node time)
        self.drop_far_cost = int(g("drop_far_cost"))
        self.drop_pub = None
        self.n_drop = self.drop_new = self.drop_released = 0
        self.fobs = None         # bool on the /map geometry: obstacle on a registered flight
        self.fobs_msg = None     # the last obstacle grid (kept for a /map that arrives later or changes)
        tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, str(g("output_topic")), tl)
        self.create_subscription(OccupancyGrid, str(g("map_topic")), self.on_map, tl)
        self.create_subscription(OccupancyGrid, str(g("input_topic")), self.on_terrain, 1)
        self.create_timer(1.0 / float(g("rate_hz")), self.publish)
        from std_srvs.srv import Trigger
        self.create_service(Trigger, "/terrain/global_grid/reset", self.on_reset)
        self.get_logger().info("%s + %s -> %s (mode %s, judge_radius %.1f m, lethal forgotten after %s)" % (
            g("input_topic"), g("map_topic"), g("output_topic"), self.mode, self.judge_radius,
            "%.0f s" % self.lethal_forget if self.lethal_forget > 0 and self.mode != "max" else "never"))
        if self.drop_topic:
            self._init_drop(g)
        if str(g("flight_obstacle_topic")):
            self.create_subscription(OccupancyGrid, str(g("flight_obstacle_topic")), self.on_flight_obstacles, tl)
            self.get_logger().info("obstacles on registered flights: %s -> a wall (100) in %s" % (
                g("flight_obstacle_topic"), g("output_topic")))

    def _init_drop(self, g):
        """Drop guard: votes from terrain_grid_node's drop grid, the memory crop back to it (docs/design.md sections 4, 5)."""
        from haechi_terrain.drop_memory import DropMemory, far_live_drops
        self.far_live_drops = far_live_drops
        kw = {key: g(name) for name, (key, _) in DROP_MEMORY_PARAMS.items()}
        DropMemory(0.0, 0.0, 1.0, 1, 1, **kw)                # bad numbers raise here, at start, not at the first /map
        self.make_dmem = lambda info: DropMemory(info.origin.position.x, info.origin.position.y, info.resolution,
                                                 info.width, info.height, **kw)
        # best effort matches a reliable and a best effort publisher; depth 1: a late grid is replaced, never queued
        self.create_subscription(OccupancyGrid, self.drop_topic, self.on_drop,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.drop_crop = float(g("drop_memory_crop"))
        mem_topic, rate = str(g("drop_memory_topic")), float(g("drop_memory_rate_hz"))
        if mem_topic and rate > 0.0:
            self.drop_pub = self.create_publisher(OccupancyGrid, mem_topic, 1)   # reliable, volatile, depth 1 like its subscriber
            self.create_timer(1.0 / rate, self.publish_drop_memory)
        self.get_logger().info("drop memory: %s -> confirm %d/%.1f s, release %d, apply %s" % (
            self.drop_topic, int(kw["confirm_votes"]), float(kw["confirm_window_s"]), int(kw["release_votes"]), self.drop_apply))

    def _load_prior(self, path, cap):
        if not path:
            return None
        path = os.path.expanduser(path)
        if not os.path.isfile(path):
            # not an error: NAVI deletes the prior after a clean mapping save, map_terrain (= /map) already carries it
            self.get_logger().info("no terrain prior at %s (baked into map_terrain): global grid = live terrain over /map" % path)
            return None
        try:
            import yaml
            from PIL import Image
            y = yaml.safe_load(open(path))
            img = np.array(Image.open(os.path.join(os.path.dirname(os.path.abspath(path)), y["image"])))[::-1]   # row 0 = bottom
            known = None
            if img.ndim == 3:                               # map_terrain.png (terrain_map_merge.py): alpha 0 = unknown
                known = (img[..., 3] != 0) if img.shape[2] == 4 else None
                img = img[..., 0]
            if int(y.get("negate", 0)):
                img = 255 - img
            cost = np.full(img.shape, -1, np.int16)
            if str(y.get("mode", "trinary")) == "scale":
                k = (img != 205) if known is None else known
                cost[k] = np.round(100.0 * (1.0 - img[k] / 254.0)).astype(np.int16)
            else:
                cost[img < 50] = 100; cost[img > 230] = 0
            cost[cost >= 100] = -1                      # SLAM walls copied into the bake: /map owns them
            cost[cost > cap] = cap
            o = y["origin"]
            self.get_logger().info("terrain prior %s: %dx%d @ %.3f, %d cost cells (cap %d)" % (path, img.shape[1], img.shape[0], float(y["resolution"]), int((cost > 0).sum()), cap))
            return cost, float(o[0]), float(o[1]), float(y["resolution"])
        except Exception as e:
            self.get_logger().error("terrain prior %s not loaded: %s" % (path, e))
            return None

    def _resample_prior(self, info):
        cost, px, py, pr = self.prior_src
        rows, cols = np.mgrid[0:info.height, 0:info.width]
        X = info.origin.position.x + (cols + 0.5) * info.resolution; Y = info.origin.position.y + (rows + 0.5) * info.resolution
        gi = ((Y - py) / pr).astype(int); gj = ((X - px) / pr).astype(int)
        ok = (gi >= 0) & (gi < cost.shape[0]) & (gj >= 0) & (gj < cost.shape[1])
        out = np.full((info.height, info.width), -1, np.int8); out[ok] = cost[gi[ok], gj[ok]].astype(np.int8)
        return out

    def on_map(self, m):
        a = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        if self.map is None or a.shape != self.map.shape or (m.info.origin.position.x, m.info.origin.position.y, m.info.resolution) != self.geom[:3]:
            self.terr = np.full(a.shape, -1, np.int8); self.seen = np.zeros(a.shape, np.float64)
            self.lseen = np.full(a.shape, np.nan)
            self.prior = self._resample_prior(m.info) if self.prior_src is not None else None
            if self.flights and self.skirt_m > 0:
                self.skirt = self.stairs_raster.flight_skirt(self.flights, m.info.origin.position.x, m.info.origin.position.y, a.shape,
                                                             m.info.resolution, self.skirt_m, cost=self.skirt_cost, foot=self.skirt_foot,
                                                             occupied=a >= self.lethal_as)
                self.get_logger().info("flight skirt: %d flights, %.2f m wide, %.2f m past the foot, %d cells at cost %d" % (
                    len(self.flights), self.skirt_m, self.skirt_foot, int((self.skirt > 0).sum()), self.skirt_cost))
            if self.flights and self.lethal_forget > 0 and self.mode != "max":
                self.keep = flight_keep_mask(self.stairs_raster, self.flights, m.info.origin.position.x,
                                             m.info.origin.position.y, a.shape, m.info.resolution, self.keep_m)
                self.get_logger().info("lethal never forgotten on %d flights + %.1f m: %d cells" % (
                    len(self.flights), self.keep_m, int(self.keep.sum())))
            if self.make_dmem is not None:
                self.dmem = self.make_dmem(m.info)          # a new geometry: the remembered cells mean nothing on it
            self.fobs = None
            self.get_logger().info("global grid geometry from %s: %dx%d @ %.3f origin (%.2f, %.2f)%s" % (
                self.get_parameter("map_topic").value, m.info.width, m.info.height, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y,
                "" if self.prior is None else ", prior cells %d" % int((self.prior >= 0).sum())))
        self.map = a; self.info = m.info; self.frame = m.header.frame_id
        self.geom = (m.info.origin.position.x, m.info.origin.position.y, m.info.resolution, m.info.width, m.info.height)
        if self.fobs is None and self.fobs_msg is not None:
            self.on_flight_obstacles(self.fobs_msg)

    def on_flight_obstacles(self, m):
        """stairs_prior_publisher's marks onto the /map cells. A cell whose mark is gone also loses its live value: beyond
        judge_radius nothing else would lower the lethal value written while the obstacle stood there."""
        self.fobs_msg = m
        if self.map is None or self.terr is None:
            return
        if m.header.frame_id and self.frame and m.header.frame_id != self.frame:
            self.get_logger().warn("flight obstacles in frame '%s', the map is '%s': ignored" % (m.header.frame_id, self.frame),
                                   throttle_duration_sec=5.0)
            return
        ox, oy, res, W, H = self.geom
        new = flight_obstacle_cells(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width), m.info.origin.position.x,
                                    m.info.origin.position.y, m.info.resolution, ox, oy, res, (H, W))
        old = self.fobs if self.fobs is not None else np.zeros((H, W), bool)
        gone = old & ~new
        if gone.any():
            self.terr[gone] = -1; self.lseen[gone] = np.nan
        if new.any() != old.any():
            self.get_logger().info("obstacle on a registered flight: %d map cells are a wall" % int(new.sum()) if new.any()
                                   else "registered flights clear again")
        self.fobs = new

    def on_terrain(self, t):
        if self.map is None:
            return
        a = np.array(t.data, dtype=np.int8).reshape(t.info.height, t.info.width)
        ox, oy, res, W, H = self.geom
        rows, cols = np.mgrid[0:t.info.height, 0:t.info.width]
        X = t.info.origin.position.x + (cols + 0.5) * t.info.resolution; Y = t.info.origin.position.y + (rows + 0.5) * t.info.resolution
        gi = ((Y - oy) / res).astype(int); gj = ((X - ox) / res).astype(int)
        near = np.ones(a.shape, bool)
        if self.judge_radius > 0.0:
            cx = t.info.origin.position.x + t.info.width * t.info.resolution / 2.0
            cy = t.info.origin.position.y + t.info.height * t.info.resolution / 2.0
            near = np.hypot(X - cx, Y - cy) <= self.judge_radius
        ok = (gi >= 0) & (gi < H) & (gj >= 0) & (gj < W) & (a >= 0) & near
        if not ok.any():
            return
        flat = gi[ok] * W + gj[ok]
        vals = a[ok].astype(np.int16)
        vals[self.far_drop(a, X, Y)[ok] & (vals >= 100)] = self.drop_far_cost
        # A map cell is lethal only with `lethal_votes` lethal terrain sub-cells, else the max of the non-lethal costs: one
        # flickering cell or grass blade must not seal a narrow lane.
        agg = np.full(H * W, -1, np.int16)
        nonleth = vals < 100
        np.maximum.at(agg, flat[nonleth], vals[nonleth])
        nl = np.zeros(H * W, np.int16)
        np.add.at(nl, flat[~nonleth], 1)
        # capped at the sub-cells per map cell: a 0.05 m map has ONE, then 1 vote is lethal
        need = max(1, min(self.lethal_votes, int(round((res / t.info.resolution) ** 2))))
        leth = np.flatnonzero(nl >= need)
        agg[leth] = self.lethal_as
        speck = (nl > 0) & (nl < need) & (agg < 0)
        agg[speck] = min(self.lethal_as, 89)                 # a lone lethal speck: cost, not a wall
        upd = np.flatnonzero(agg >= 0)
        tv = self.terr.ravel()
        if self.mode == "max":
            tv[upd] = np.maximum(tv[upd], agg[upd]).astype(np.int8)
        else:
            tv[upd] = agg[upd].astype(np.int8)
        now = self.now_s()
        self.seen.ravel()[upd] = now
        ls = self.lseen.ravel()
        # lethal evidence (lethal_as or the lone speck) restarts the cell's forget clock, any other value has none; before
        # the node clock runs (sim time 0 until /clock) a lethal cell gets no time: kept until judged again
        lev = np.zeros(H * W, bool); lev[leth] = True; lev |= speck
        ls[upd] = np.where(lev[upd] & (now > 0.0), now, np.nan)
        # Within judge_radius the local map is the truth: a cell it reports UNKNOWN loses its memory, otherwise lethal cells
        # written while the LIO was still initialising would wall the start in.
        win = (gi >= 0) & (gi < H) & (gj >= 0) & (gj < W) & near
        wflat = np.unique(gi[win] * W + gj[win])
        unk = wflat[agg[wflat] < 0]
        tv[unk] = -1; ls[unk] = np.nan
        self.n_in += 1

    def far_drop(self, a, X, Y):
        """Cells of the local grid a (cell centres X, Y) on a live drop farther than drop_judge_radius from the robot. They
        become a cost (drop_far_cost), not a wall: a ramp going down reads as a drop from afar and the robot must be able to
        come close enough to see it. The local costmap keeps the drop lethal at any range. All False in log mode, without a
        fresh drop grid (DROP_FRESH_S) and with drop_far_cost outside 0..99."""
        if self.dmem is None or not self.drop_apply or self.drop_last is None or not 0 <= self.drop_far_cost < 100:
            return np.zeros(a.shape, bool)
        d, dx, dy, dres, t = self.drop_last
        if abs(self.now_s() - t) > DROP_FRESH_S:
            return np.zeros(a.shape, bool)
        return self.far_live_drops(X, Y, d, dx, dy, dres, self.dmem.judge_radius)

    def on_drop(self, d):
        if self.dmem is None:
            return
        if d.header.frame_id and self.frame and d.header.frame_id != self.frame:
            self.get_logger().warn("drop memory: drop grid in frame '%s', the map is '%s': ignored" % (d.header.frame_id, self.frame),
                                   throttle_duration_sec=5.0)
            return
        info = d.info
        try:
            a = np.array(d.data, dtype=np.int8).reshape(info.height, info.width)
            # the stamp (sensor time) paces the confirm window; an unstamped grid uses the node clock
            t = d.header.stamp.sec + d.header.stamp.nanosec * 1e-9
            if t <= 0.0:
                t = self.now_s()
            r = self.dmem.update(a, info.origin.position.x, info.origin.position.y, info.resolution, info.origin.position.z, t)
        except Exception as e:
            # A bad message must not take the node, and with it the global costmap's map, down; the live drop still
            # protects the robot in the local costmap.
            self.get_logger().error("drop memory: drop grid not used: %s" % e, throttle_duration_sec=5.0)
            return
        self.drop_centre = (info.origin.position.x + 0.5 * info.width * info.resolution,
                            info.origin.position.y + 0.5 * info.height * info.resolution)
        self.drop_last = (a, info.origin.position.x, info.origin.position.y, info.resolution, self.now_s())
        if r["cleared"]:
            self.get_logger().warn("drop memory: stamps restarted in the past: clock restarted, candidates dropped, confirmed cells kept")
        if r["jump"]:
            self.get_logger().warn("drop memory: z jump %.2f m in %.2f s -> no confirmations for %.0f s" % (r["dz"], r["dt"], self.dmem.jump_hold_s))
        self.n_drop += 1; self.drop_new += r["confirmed_new"]; self.drop_released += r["released"]
        if self.n_drop % 100 == 0:
            n_conf, n_cand = self.dmem.counts()
            self.get_logger().info("drop memory: confirmed %d cells (%.1f m^2), candidates %d, +%d/-%d" % (
                n_conf, n_conf * self.dmem.res ** 2, n_cand, self.drop_new, self.drop_released))
            self.drop_new = self.drop_released = 0

    def publish_drop_memory(self):
        """For terrain_grid_node, which applies the 100 cells outside the stairs lane."""
        if self.dmem is None or self.drop_centre is None:
            return
        a, x0, y0 = self.dmem.crop(self.drop_centre[0], self.drop_centre[1], self.drop_crop)
        if a.size == 0:                                     # the robot is off the /map
            return
        m = OccupancyGrid(); m.header.frame_id = self.frame; m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.dmem.res; m.info.width = a.shape[1]; m.info.height = a.shape[0]
        m.info.origin.position.x = float(x0); m.info.origin.position.y = float(y0); m.info.origin.orientation.w = 1.0
        m.data = a.ravel().tolist()
        self.drop_pub.publish(m)

    def now_s(self):
        """Node clock [s] (/clock in a bag replay or the sim), so forget_s means the same everywhere."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_reset(self, req, res):
        """Forget the LIVE terrain and the drop memory (called with the elevation map's clear_map); the prior stays."""
        if self.terr is not None:
            self.terr[:] = -1; self.seen[:] = 0.0; self.lseen[:] = np.nan
        if self.dmem is not None:
            self.dmem.reset()
            self.get_logger().info("drop memory cleared")
        res.success = True; res.message = "terrain memory cleared"
        self.get_logger().info("terrain memory cleared")
        return res

    def live(self, sl=np.s_[:, :]):
        """Terrain memory after forget_s and lethal_forget_s (-1 = falls back to prior > /map)."""
        terr = self.terr[sl]
        if self.forget > 0:
            seen = self.seen[sl]
            stale = (seen > 0) & (self.now_s() - seen > self.forget)
            terr = np.where(stale, -1, terr)
        if self.lethal_forget > 0 and self.mode != "max":
            ls = self.lseen[sl]
            with np.errstate(invalid="ignore"):
                gone = self.now_s() - ls > self.lethal_forget       # NaN (no lethal evidence) compares False
            if self.dmem is not None:
                gone &= ~self.dmem.confirmed[sl]               # a confirmed drop edge is never forgotten
            if self.keep is not None:
                gone &= ~self.keep[sl]                         # nor a registered flight's edges
            terr = np.where(gone, -1, terr)
        return terr

    def merged(self, sl=np.s_[:, :]):
        """The published grid (int8) for the map cells sl = (row slice, column slice)."""
        terr = self.live(sl); cmap = self.map[sl]
        # Walls stay walls, or NavFn plans through them: the prior only fills cells the map leaves free/unknown, and a live
        # judgement lowers a wall only when it says FREE (0: a phantom obstacle in the map).
        wall = cmap >= self.lethal_as
        if self.prior is None:
            base = cmap
        else:
            prior = self.prior[sl]
            base = np.where((prior >= 0) & (cmap <= 0), prior, cmap)
        if self.merge == "override":
            keep_wall = wall & (terr > 0)
            out = np.where((terr >= 0) & ~keep_wall, terr, base).astype(np.int8)
        else:
            out = np.where(terr >= 0, np.maximum(base, terr), base).astype(np.int8)
        if self.skirt is not None:
            sk = self.skirt[sl]; up = sk > np.maximum(out, 0)      # after the live merge (a live 'free' must not erase it); raises only
            out[up] = sk[up]
        if self.fobs is not None:
            # a real wall (100 -> 254, inflated; lethal_as 99 is not): the planner must find the flight closed when the body
            # does not fit beside the obstacle
            out[self.fobs[sl]] = 100
        if self.dmem is not None and self.drop_apply:
            # last: a confirmed drop edge is a real wall (100 -> 254, inflated); no merge rule above may soften it
            out[self.dmem.confirmed[sl]] = 100
        return out

    def publish(self):
        if self.map is None or self.terr is None:
            return
        out = self.merged(); terr = self.live()
        m = OccupancyGrid(); m.header.frame_id = self.frame; m.header.stamp = self.get_clock().now().to_msg()
        m.info = self.info; m.data = out.ravel().tolist()
        self.pub.publish(m)
        if self.n_in and self.n_in % 100 == 0:
            cleared = int(((self.map >= 65) & (terr >= 0) & (terr < 65)).sum())
            drop = "" if self.dmem is None else ", drop confirmed %d%s" % (
                int(np.count_nonzero(self.dmem.confirmed)), "" if self.drop_apply else " (log mode, not applied)")
            forgotten = int(((self.terr >= 0) & (terr < 0)).sum())
            self.get_logger().info("global grid: %d terrain updates, lethal %d, judged %d, forgotten %d, prior-map occupied cells cleared by terrain %d (merge %s)%s" % (
                self.n_in, int((out >= self.lethal_as).sum()), int((self.terr >= 0).sum()), forgotten, cleared, self.merge, drop))


def main():
    rclpy.init()
    n = TerrainGlobal()
    rc = 0
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:
        rc = 1
        try:
            n.get_logger().error("terrain_global_node stopped: %r" % (e,))
        except Exception:
            pass
    try:
        n.destroy_node(); rclpy.shutdown()
    except BaseException:                       # a second SIGINT from launch lands here
        pass
    return rc


if __name__ == "__main__":
    sys.exit(main())
