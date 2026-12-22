#!/usr/bin/env python3
"""Accumulate the rolling terrain grid into a global map for Nav2's GLOBAL costmap.

The elevation map is a 10 m window around the robot, so handing /terrain/local_grid to the global costmap would
forget everything the robot has passed. This node keeps a last-write memory of the terrain grid on the SAME
geometry as the Nav2 map (origin, resolution, size of /map from map_server), merges it with /map (max of the two
costs, so a static obstacle in the loaded map survives and the terrain adds what it judged) and publishes it
transient-local as /terrain/global_grid. The global costmap's static_layer reads that instead of /map; the
robot's map_server / load_map flow stays as it is (every new /map re-seeds the merge).

Parameters
  input_topic   /terrain/local_grid          output_topic  /terrain/global_grid
  map_topic     /map (map_server, transient local; its geometry defines the global grid)
  mode          'last' (last judgement wins, default) | 'max' (never forgets a lethal cell)
  merge         'override' (default): a cell the terrain has judged REPLACES the /map value, so a dirty prior map
                (people, noise, moved objects baked into the SLAM pgm) is cleaned as the robot re-observes it and a
                static obstacle the terrain never saw stays; 'max': old behaviour, /map lethal is permanent
  rate_hz       1.0   publish rate (full-map message; keep low)            unknown_as    -1 keeps -1; set 0 to publish unknown as free
  forget_s      0.0   > 0: a terrain cell not re-seen for this long falls back to the /map value
  lethal_forget_s 0.0 > 0: a cell last written from lethal evidence (lethal_as, or the 89 of a lone lethal speck) that has
                      not been judged lethal again for this long falls back to prior > /map, as if never judged; 0 = never
                      (haechi.launch.py: terrain_lethal_forget_s, 30 s). Why (1F bag replay 2026-12-13): a person standing
                      at the foot of a flight while the robot climbed it was judged lethal from 3-5 m; when the person left,
                      the robot was on the upper floor, the cells were never inside judge_radius again and stayed lethal for
                      the rest of the run, like every person walking beside the robot (1.4 %% / 3.7 %% of the driven path
                      cells on the 1F / rooftop bags). Only the global grid forgets: the local costmap's live terrain and
                      /scan are not changed, and cells the drop memory has confirmed (log mode included) are never forgotten,
                      nor (with stairs_map) the cells of a registered flight and lethal_forget_keep_m (1.0 m) around it: its
                      side edges stay where they were judged (safety review 2026-12-13). Lethal written before the clock
                      runs (sim time 0 before /clock) has no clock and is kept. Not in mode 'max'.
  judge_radius  4.0   only terrain cells within this distance (m) of the window centre (= the robot) are believed;
                      farther cells are sparse grazing-angle LiDAR returns that the terrain filters read as non-drivable
                      (dev02 standing test 2026-10-21: 4.5-5 m ring valid in 1 %% of frames, judged bad 74-100 %%).
                      Their memory is neither written nor cleared. 0 = off.
  prior_file    ''    a terrain PRIOR made at mapping time (map_terrain_prior.yaml + pgm, mode scale, 0..100 = cost; see
                      terrain_map_bake.py): the 2D grid the elevation stack plans on before the robot has re-observed a
                      cell. Merge order per cell: live terrain (judged) > prior > /map. Prior values are capped at
                      prior_cap (89): a baked prior is never a wall, only /map (SLAM walls) and live terrain/scan are.
                      Prior cells >= 100 (the SLAM walls copied into the bake) are dropped and left to /map.
                      A path to a missing file = no prior (info, not an error): NAVI deletes the prior after a clean
                      mapping save, since map_terrain (= /map via terrain_map_loader) already carries it.
  drop_topic    ''    drop guard memory (docs/design.md section 5, haechi_terrain/drop_memory.py): terrain_grid_node's
                      /terrain/drop_grid (100 = live drop outside the stairs lane, 50 = inside it, 0 = level ground seen
                      again, -1 = nothing; info.origin.position.z = robot z) is voted into a memory on the /map grid.
                      Confirmed drop cells are published as 100 AFTER the merge above: a drop edge is the one terrain
                      judgement that becomes a real wall (254, inflated); ordinary terrain lethal stays lethal_as.
                      '' = off: no memory, the node runs exactly as without it.
  drop_apply    True  False = log mode: the memory is kept and its crop published, the global grid is not changed
  drop_memory_topic   /terrain/drop_memory: the memory around the last drop grid for terrain_grid_node, 100 confirmed,
                      30 candidate, -1 else (map frame, /map resolution, reliable volatile depth 1); '' = not published
  drop_far_cost 89  a live drop farther than drop_judge_radius from the robot enters the global grid as this cost, not
                    as a wall: the memory does not believe it yet (a ramp going down reads as a drop from afar), so the
                    planner may still route towards it; the local costmap keeps it lethal. >= 100 = lethal at any range
  drop_judge_radius 4.0 m, drop_confirm_votes 5, drop_confirm_window_s 2.0 s, drop_release_votes 5, drop_jump_dz 0.15 m,
  drop_jump_rate 1.0 m/s, drop_jump_hold_s 10.0 s, drop_forget_s 0.0 s (0 = never): the DropMemory numbers
  drop_memory_rate_hz 5.0   crop publish rate         drop_memory_crop 10.5   side (m) of the crop square (window 10 m)
  level_topic   /terrain/level_map   LIVE level map (docs/design.md 17.6.1, haechi_terrain/levels.py): every finite height of
                      level_source_topic is kept on a global grid that grows as the robot moves (a later value overwrites);
                      every 1.0 s the 0.20 m level grid is built and published (OccupancyGrid, transient local, origin z =
                      z0, -1 unknown, v = round((z - z0) / 0.10)), never while it is empty. Nothing comes from the mapping
                      run: it starts empty and is cleared with the terrain memory (/terrain/global_grid/reset, called with
                      clear_map); the reset publishes it once all unknown (the last geometry, or 1 x 1 when none was sent)
                      so that the planner drops the old levels at once. '' = off (haechi.launch.py: without a stairs map)
  level_source_topic  /elevation_mapping_node/elevation_map_raw (grid_map_msgs/GridMap, its 'elevation' layer: absolute
                      map-frame z). The mapper publishes it only while someone subscribes: this node does when level_topic is set
  level_max_cells 1500  largest side of the live level grid in 0.20 m cells (300 m); heights beyond it are ignored (one WARNING)
  flight_obstacle_topic  ''  obstacles on registered flights (docs/design.md 17.27): stairs_prior_publisher's obstacle grid
                      (/terrain/flight_obstacles, >= 50 = obstacle). Those cells are published 100 (a wall, inflated) after every
                      merge rule; a cell whose mark ends loses the lethal live value written meanwhile. '' = off
                      (haechi.launch.py: unless stairs_obstacle:=true)
"""
import array
import os

import numpy as np
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# Drop guard numbers (docs/design.md section 8): ROS parameter -> (DropMemory keyword, default)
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
LEVEL_PERIOD_S = 1.0  # live level map: build + publish period (docs/design.md 17.6.1)


def flight_obstacle_cells(a, ax0, ay0, ares, ox, oy, res, shape):
    """Obstacle grid a (int8, >= 50 = obstacle; lower-left corner ax0, ay0; cell side ares) -> bool `shape` (H, W) on the
    grid with lower-left corner (ox, oy) and cell side res: True where a map cell holds the centre of an obstacle cell."""
    out = np.zeros(shape, bool)
    ii, jj = np.nonzero(np.asarray(a) >= 50)
    if len(ii):
        gi = np.floor((ay0 + (ii + 0.5) * ares - oy) / res).astype(np.int64)
        gj = np.floor((ax0 + (jj + 0.5) * ares - ox) / res).astype(np.int64)
        ok = (gi >= 0) & (gi < shape[0]) & (gj >= 0) & (gj < shape[1])
        out[gi[ok], gj[ok]] = True
    return out


def flight_keep_mask(stairs_raster, flights, x0, y0, shape, res, k):
    """Cells (bool, shape) where lethal_forget_s never forgets: every registered flight widened by k [m] on all four sides
    (a trajectory-only flight: its walked strip + k), on the grid with lower-left corner (x0, y0) and cell side res."""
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
        # 1 Hz: the grid is the full /map (2.6 MB for ds1020 at 0.05 m); 2 Hz overflowed the UDP receive buffer of reliable
        # subscribers sharing the host (RcvbufErrors, 100 s stalls, 2026-10-21) and the global costmap only updates at 1 Hz.
        self.declare_parameter("rate_hz", 1.0)
        self.declare_parameter("forget_s", 0.0)
        self.declare_parameter("lethal_forget_s", 0.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("lethal_forget_keep_m", 1.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("lethal_votes", 2)
        # Value published for lethal terrain in the GLOBAL grid. 99 (default): StaticLayer (trinary off) scales it to 251,
        # below the inscribed 253 that NavFn treats as a wall, so the planner routes AROUND terrain at high cost but a
        # narrow lane never seals the robot in (ds1020 start: 1 m lane, GUI run 2026-10-20). The hard constraint stays
        # in the local costmap's terrain layer (true 100) and in the global /scan obstacle layer. 100 = old behaviour.
        self.declare_parameter("lethal_as", 99)
        self.declare_parameter("merge", "override")
        self.declare_parameter("prior_file", "")
        self.declare_parameter("prior_cap", 89)
        self.declare_parameter("judge_radius", 4.0)
        # Flight skirt (docs/design.md 16.4), off by default: with stairs_map and flight_skirt_m > 0 the strips beside every
        # registered flight (haechi_terrain.stairs_raster.flight_skirt) carry flight_skirt_cost in the global grid, so the
        # planner leaves a flight through its ends, along its line (centring cost between the strips). Applied after the live merge (a live 'free' beside the stairs must not
        # erase it) and never above flight_skirt_cost: not a wall.
        self.declare_parameter("stairs_map", "")
        self.declare_parameter("flight_skirt_m", 0.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("flight_skirt_cost", 89)
        # How far the strips run on past the foot line [m]. LaneAlignCritic (navi_nav2) forbids turning within the
        # footprint reach of a flight end (0.98 m for haechi): with 0.5 the route to a goal beside the flight turns
        # inside that reach and the robot can only follow it sideways; 1.2 = that reach + tracking error + one cell
        # (docs/design.md 17.21).
        self.declare_parameter("flight_skirt_foot", 1.2, ParameterDescriptor(dynamic_typing=True))
        # Drop guard memory (docs/design.md section 5); drop_topic '' = off. The numbers accept any numeric type: a 10 for
        # 10.0 in stairs.yaml would otherwise be a parameter type error that stops the node at start.
        self.declare_parameter("drop_topic", "")
        self.declare_parameter("drop_apply", True)
        self.declare_parameter("drop_memory_topic", "/terrain/drop_memory")
        drop_numbers = {name: default for name, (_, default) in DROP_MEMORY_PARAMS.items()}
        drop_numbers.update(drop_memory_rate_hz=5.0, drop_memory_crop=10.5, drop_far_cost=89)
        for name, default in drop_numbers.items():
            self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True))
        # Live level map (docs/design.md 17.6.1): heights seen while navigating only, nothing from the mapping run
        self.declare_parameter("level_topic", "/terrain/level_map")
        self.declare_parameter("level_source_topic", "/elevation_mapping_node/elevation_map_raw")
        self.declare_parameter("level_max_cells", 1500)          # = haechi_terrain.levels.MAX_CELLS (300 m at 0.20 m)
        # Obstacles on registered flights (docs/design.md 17.27): stairs_prior_publisher's marks ('' = off)
        self.declare_parameter("flight_obstacle_topic", "")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode, self.forget = str(g("mode")), float(g("forget_s"))
        self.lethal_votes = int(g("lethal_votes")); self.lethal_as = int(g("lethal_as")); self.merge = str(g("merge"))
        self.judge_radius = float(g("judge_radius"))
        self.lethal_forget = float(g("lethal_forget_s"))
        self.keep_m = float(g("lethal_forget_keep_m"))
        self.keep = None         # bool on the /map geometry: lethal never forgotten there (registered flights + keep_m)
        self.prior_src = self._load_prior(str(g("prior_file")), int(g("prior_cap")))   # (cost HxW int16, ox, oy, res) or None
        self.prior = None        # prior resampled onto the /map geometry (int8, -1 none)
        self.skirt = None        # flight skirt on the /map geometry (int8 cost, 0 none) or None
        self.skirt_m, self.skirt_cost = float(g("flight_skirt_m")), int(g("flight_skirt_cost"))
        self.skirt_foot = float(g("flight_skirt_foot"))
        self.flights = []
        if (self.skirt_m > 0 or (self.lethal_forget > 0 and self.mode != "max")) and str(g("stairs_map")):
            stairs_path = os.path.expanduser(str(g("stairs_map")))
            if not os.path.isfile(stairs_path):
                # NAVI always passes <map>/map_stairs.yaml: a map without stairs has no such file (not an error)
                self.get_logger().info("no stairs map at %s: no flight skirt, lethal is forgotten on the whole map" % stairs_path)
            else:
                try:
                    from haechi_terrain import stairs_raster
                    self.stairs_raster = stairs_raster
                    self.flights = stairs_raster.load(stairs_path).get("flights") or []
                except Exception as e:
                    self.get_logger().error("flight skirt and lethal keep mask off: stairs map %s not loaded: %s" % (stairs_path, e))
        self.map = None          # nav map (int8 HxW), geometry
        self.terr = None         # accumulated terrain cost, -1 unknown
        self.seen = None         # last time a terrain value was written
        self.lseen = None        # time the cell's current value was written from lethal evidence, NaN = not lethal evidence
        self.n_in = 0
        self.drop_topic, self.drop_apply = str(g("drop_topic")), bool(g("drop_apply"))
        self.make_dmem = None    # /map info -> DropMemory on that geometry; None = drop guard off
        self.dmem = None         # the drop memory (DropMemory) on the current /map geometry
        self.drop_centre = None  # centre (m) of the last drop grid (= the robot): where the memory crop is cut
        self.drop_last = None    # the last drop grid (int8 HxW, ox, oy, res, node time): which lethal local cells are live drops
        self.drop_far_cost = int(g("drop_far_cost"))
        self.drop_pub = None
        self.n_drop = self.drop_new = self.drop_released = 0
        self.levels = None       # the live level map (haechi_terrain.levels.LiveLevelMap); None = off
        self.fobs = None         # bool on the /map geometry: an obstacle stands on a registered flight there; None = none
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
        if str(g("level_topic")) and str(g("level_source_topic")):
            self._init_levels(g, tl)
        if str(g("flight_obstacle_topic")):
            self.create_subscription(OccupancyGrid, str(g("flight_obstacle_topic")), self.on_flight_obstacles, tl)
            self.get_logger().info("obstacles on registered flights: %s -> a wall (100) in %s" % (
                g("flight_obstacle_topic"), g("output_topic")))

    def _init_drop(self, g):
        """Drop guard: votes from terrain_grid_node's drop grid, the memory crop back to it (docs/design.md sections 4, 5)."""
        # imported only with the guard on: off needs nothing new
        from haechi_terrain.drop_memory import DropMemory, far_live_drops
        self.far_live_drops = far_live_drops
        kw = {key: g(name) for name, (key, _) in DROP_MEMORY_PARAMS.items()}
        DropMemory(0.0, 0.0, 1.0, 1, 1, **kw)                # bad numbers raise here, at start, not at the first /map
        self.make_dmem = lambda info: DropMemory(info.origin.position.x, info.origin.position.y, info.resolution,
                                                 info.width, info.height, **kw)
        # Best effort matches the drop grid publisher whether it is reliable (terrain_grid_node's default QoS) or best
        # effort; depth 1: a late grid is replaced, never queued behind the 10 Hz stream.
        self.create_subscription(OccupancyGrid, self.drop_topic, self.on_drop,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.drop_crop = float(g("drop_memory_crop"))
        mem_topic, rate = str(g("drop_memory_topic")), float(g("drop_memory_rate_hz"))
        if mem_topic and rate > 0.0:
            self.drop_pub = self.create_publisher(OccupancyGrid, mem_topic, 1)   # reliable, volatile, depth 1 like its subscriber
            self.create_timer(1.0 / rate, self.publish_drop_memory)
        self.get_logger().info("drop memory: %s -> confirm %d/%.1f s, release %d, apply %s" % (
            self.drop_topic, int(kw["confirm_votes"]), float(kw["confirm_window_s"]), int(kw["release_votes"]), self.drop_apply))

    def _init_levels(self, g, qos):
        """Live level map: the mapper's elevation in, the 0.20 m level grid out (docs/design.md 17.6.1)."""
        # imported only when used: off needs nothing new
        from grid_map_msgs.msg import GridMap
        from haechi_terrain import levels
        self.levels_mod = levels
        self.levels = levels.LiveLevelMap(max_cells=int(g("level_max_cells")), log=self.get_logger().warn)
        self.level_frame = None  # frame of the elevation map (= the map frame)
        self.level_geom = None   # (frame, x0, y0, z0, res, h, w) of the last level grid sent: a reset re-sends it all unknown
        self.n_level = 0
        self.level_pub = self.create_publisher(OccupancyGrid, str(g("level_topic")), qos)
        # best effort depth 1, like the other GridMap readers: a late map is replaced, never queued behind the 5 Hz stream
        self.create_subscription(GridMap, str(g("level_source_topic")), self.on_level_source,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(LEVEL_PERIOD_S, self.publish_levels)
        self.get_logger().info("live level map: %s 'elevation' -> %s every %.1f s (%.2f m cells, at most %d a side)" % (
            g("level_source_topic"), g("level_topic"), LEVEL_PERIOD_S, levels.CELL, self.levels.max_cells))

    def _load_prior(self, path, cap):
        if not path:
            return None
        path = os.path.expanduser(path)
        if not os.path.isfile(path):
            # NAVI orchestrator deletes the prior after a clean mapping save (2026-11-20): it is already baked into
            # map_terrain (the /map the loader puts in), so the merge below is identical without it (1f map: 0 cells).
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
        """Prior -> /map geometry (nearest cell)."""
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
        """Obstacle marks on the registered flights (stairs_prior_publisher: >= 50 = obstacle, its own geometry) onto the
        /map cells. A cell whose mark is gone also loses the live value written while it stood there: the mark is the
        memory (it holds while the obstacle is unseen and ends when the flight is seen clear), and beyond judge_radius
        nothing else would lower the lethal value the local grid wrote."""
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
        # terrain cell centres -> global cells; several terrain cells per global cell: worst (max) cost, unknown ignored
        rows, cols = np.mgrid[0:t.info.height, 0:t.info.width]
        X = t.info.origin.position.x + (cols + 0.5) * t.info.resolution; Y = t.info.origin.position.y + (rows + 0.5) * t.info.resolution
        gi = ((Y - oy) / res).astype(int); gj = ((X - ox) / res).astype(int)
        # judge_radius: believe only the inner disc of the rolling window around its centre (the robot). The outer ring
        # is seen at grazing angles with a point every few frames and the filters call it non-drivable; those cells are
        # neither written nor cleared here, they wait for a closer look.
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
        # Aggregate the 0.05 m terrain cells into the 0.1 m map cell: lethal only when at least `lethal_votes` of the
        # sub-cells are lethal (an isolated lethal speck - one grass blade voxel, one flickering cell - must not become
        # a global wall: with the inscribed band NavFn treats 253 as impassable and a 1 m lane sealed itself at the
        # ds1020 start, GUI run 2026-10-20 17:50); otherwise the max of the non-lethal costs.
        agg = np.full(H * W, -1, np.int16)
        nonleth = vals < 100
        np.maximum.at(agg, flat[nonleth], vals[nonleth])
        nl = np.zeros(H * W, np.int16)
        np.add.at(nl, flat[~nonleth], 1)
        # votes are capped at the number of terrain sub-cells per map cell (a 0.05 m SLAM pgm has ONE: then 1 vote is lethal)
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
        # the stored value came from lethal evidence (lethal_as, or the lone-speck 89): its clock restarts; anything else
        # written (free, cost, a lone lethal sub-cell outvoted by other sub-cells) has none. Before the clock runs (sim
        # time 0 until /clock) there is no clock to restart: no time, kept until judged again.
        lev = np.zeros(H * W, bool); lev[leth] = True; lev |= speck
        ls[upd] = np.where(lev[upd] & (now > 0.0), now, np.nan)
        # Inside the current window the local map is the truth: cells it now reports UNKNOWN lose their memory,
        # otherwise a lethal cell written while the LIO was still initialising (before clear_map) stays forever
        # and walls the start in (GUI run 2026-10-20 17:40: 67 lethal cells within 0.8 m, NavFn found no path).
        # Memory therefore only persists OUTSIDE the 10 m window.
        win = (gi >= 0) & (gi < H) & (gj >= 0) & (gj < W) & near
        wflat = np.unique(gi[win] * W + gj[win])
        unk = wflat[agg[wflat] < 0]
        tv[unk] = -1; ls[unk] = np.nan
        self.n_in += 1

    def far_drop(self, a, X, Y):
        """Cells of the local grid a (cell centres X, Y) on a live drop farther than drop_judge_radius from the robot
        (drop_memory.far_live_drops). Out there the drop memory does not believe drop evidence yet, so neither does the
        global grid: such a cell is a cost (drop_far_cost), not a wall, and the planner may route towards it. The local
        costmap keeps the live drop lethal at any range, and within the radius the cell is lethal here as well and the
        memory confirms it. Why (Isaac runs 2026-12-11): the crest of an unregistered ramp was walled in the global grid
        from 3-4 m away and the robot never came close enough to see the ramp's surface. Off (nothing is far) in log
        mode, without a fresh drop grid (DROP_FRESH_S) and with drop_far_cost outside 0..99."""
        if self.dmem is None or not self.drop_apply or self.drop_last is None or not 0 <= self.drop_far_cost < 100:
            return np.zeros(a.shape, bool)
        d, dx, dy, dres, t = self.drop_last
        if abs(self.now_s() - t) > DROP_FRESH_S:
            return np.zeros(a.shape, bool)
        return self.far_live_drops(X, Y, d, dx, dy, dres, self.dmem.judge_radius)

    def on_drop(self, d):
        """One drop grid (10 Hz, ~40k cells) into the drop memory; DropMemory touches only the cells the grid reports."""
        if self.dmem is None:
            return
        if d.header.frame_id and self.frame and d.header.frame_id != self.frame:
            self.get_logger().warn("drop memory: drop grid in frame '%s', the map is '%s': ignored" % (d.header.frame_id, self.frame),
                                   throttle_duration_sec=5.0)
            return
        info = d.info
        try:
            a = np.array(d.data, dtype=np.int8).reshape(info.height, info.width)
            # the grid's stamp is its sensor time and paces the 2 s confirm window; an unstamped grid uses the node clock
            t = d.header.stamp.sec + d.header.stamp.nanosec * 1e-9
            if t <= 0.0:
                t = self.now_s()
            r = self.dmem.update(a, info.origin.position.x, info.origin.position.y, info.resolution, info.origin.position.z, t)
        except Exception as e:
            # The memory is an add-on: a bad message must not take the node, and with it the global costmap's map, down.
            # The live drop keeps protecting the robot in the local costmap.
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
        """The memory around the robot for terrain_grid_node, which applies its 100 cells outside the stairs lane."""
        if self.dmem is None or self.drop_centre is None:
            return
        a, x0, y0 = self.dmem.crop(self.drop_centre[0], self.drop_centre[1], self.drop_crop)
        if a.size == 0:                                     # the robot is off the /map: nothing can be remembered there
            return
        m = OccupancyGrid(); m.header.frame_id = self.frame; m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.dmem.res; m.info.width = a.shape[1]; m.info.height = a.shape[0]
        m.info.origin.position.x = float(x0); m.info.origin.position.y = float(y0); m.info.origin.orientation.w = 1.0
        m.data = a.ravel().tolist()
        self.drop_pub.publish(m)

    def on_level_source(self, m):
        """One elevation map (5 Hz) into the live level map: every finite height overwrites the stored one."""
        frame = m.header.frame_id
        if self.map is not None and frame and self.frame and frame != self.frame:
            self.get_logger().warn("level map: elevation map in frame '%s', the map is '%s': ignored" % (frame, self.frame),
                                   throttle_duration_sec=5.0)
            return
        try:
            layer = self.levels_mod.gridmap_layer(m, "elevation")
            if layer is None:
                self.get_logger().warn("level map: %s has no 'elevation' layer" % self.get_parameter("level_source_topic").value,
                                       throttle_duration_sec=30.0)
                return
            self.levels.update(*layer)
        except Exception as e:
            # an add-on like the drop memory: a bad message must not take the node, and with it the global grid, down
            self.get_logger().error("level map: elevation map not used: %s" % e, throttle_duration_sec=5.0)
            return
        self.level_frame = frame or self.level_frame

    def publish_levels(self):
        """The 0.20 m level grid of everything seen so far (docs/design.md 17.6.1 format), every LEVEL_PERIOD_S."""
        try:
            lm = self.levels.build()
            if lm is None or not self.level_frame:
                return       # empty (nothing seen since the start or the last reset, which sent it all unknown): nothing
            v, z0, n_out = self.levels_mod.quantize(lm.z)
            self._send_levels(self.level_frame, lm.x0, lm.y0, z0, lm.res, v)
        except Exception as e:
            # an add-on like the drop memory: a failure must not take the node, and with it the global grid and the drop
            # memory, down; the planner keeps the last level map
            self.get_logger().error("level map: not published: %s" % e, throttle_duration_sec=5.0)
            return
        self.n_level += 1
        if self.n_level % 60 == 1:
            self.get_logger().info("level map: %dx%d @ %.2f m, %d known cells, z0 %.2f m%s" % (
                v.shape[1], v.shape[0], lm.res, int((v >= 0).sum()), z0,
                "" if not n_out else ", %d cells more than 10 m above z0 left unknown" % n_out))

    def _send_levels(self, frame, x0, y0, z0, res, v):
        """Publish the level grid v (int8 (h, w), -1 unknown; lower-left corner x0, y0; origin z z0; cell side res)."""
        m = OccupancyGrid(); m.header.frame_id = frame; m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = float(res); m.info.width = int(v.shape[1]); m.info.height = int(v.shape[0])
        m.info.origin.position.x = float(x0); m.info.origin.position.y = float(y0); m.info.origin.position.z = float(z0)
        m.info.origin.orientation.w = 1.0
        m.data = array.array("b", np.ascontiguousarray(v, np.int8).tobytes())
        self.level_pub.publish(m)
        self.level_geom = (frame, float(x0), float(y0), float(z0), float(res), int(v.shape[0]), int(v.shape[1]))

    def _clear_levels(self):
        """Forget the live level map and publish it once all unknown, on the last geometry sent (1 x 1 when none was), so
        that the planner drops the old levels now instead of keeping them until cells are known again."""
        self.levels.clear()
        frame, x0, y0, z0, res, h, w = self.level_geom or (
            self.level_frame or (self.frame if self.map is not None else ""), 0.0, 0.0, 0.0, self.levels_mod.CELL, 1, 1)
        try:
            self._send_levels(frame, x0, y0, z0, res, np.full((h, w), -1, np.int8))
        except Exception as e:
            self.get_logger().error("level map: the cleared map was not published: %s" % e)

    def now_s(self):
        """Node clock: wall time on the robot, /clock in a bag replay or the sim, so forget_s means the same everywhere."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_reset(self, req, res):
        """Forget the accumulated LIVE terrain, the drop memory and the live level map (called with the elevation map's clear_map, e.g. after the SLAM init pose); the prior stays."""
        if self.terr is not None:
            self.terr[:] = -1; self.seen[:] = 0.0; self.lseen[:] = np.nan
        if self.dmem is not None:
            self.dmem.reset()
            self.get_logger().info("drop memory cleared")
        if self.levels is not None:
            self._clear_levels()
            self.get_logger().info("live level map cleared (published all unknown)")
        res.success = True; res.message = "terrain memory cleared"
        self.get_logger().info("terrain memory cleared")
        return res

    def live(self, sl=np.s_[:, :]):
        """The live terrain memory for the cells sl after forget_s and lethal_forget_s (-1 = falls back to prior > /map)."""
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
                gone &= ~self.dmem.confirmed[sl]               # a drop edge the memory confirmed is never forgotten here
            if self.keep is not None:
                gone &= ~self.keep[sl]                         # nor a registered flight's edges
            terr = np.where(gone, -1, terr)
        return terr

    def merged(self, sl=np.s_[:, :]):
        """The published grid (int8) for the map cells sl = (row slice, column slice); the whole map by default."""
        terr = self.live(sl); cmap = self.map[sl]
        # Walls stay walls (2026-10-29): with plain 'live > prior > /map' the wall foot, judged graded at a grazing angle,
        # and the capped prior (89) replaced the SLAM wall (100) - on the 1f map only 57 % of the SLAM wall cells were
        # still lethal in the global costmap and NavFn planned through walls. Now the prior only fills cells the map
        # leaves free/unknown, and a live judgement lowers a wall only when it says FREE (0: the phantom-obstacle case).
        wall = cmap >= self.lethal_as
        if self.prior is None:
            base = cmap
        else:
            prior = self.prior[sl]
            base = np.where((prior >= 0) & (cmap <= 0), prior, cmap)                                # prior > free/unknown map
        if self.merge == "override":
            keep_wall = wall & (terr > 0)
            out = np.where((terr >= 0) & ~keep_wall, terr, base).astype(np.int8)                     # live > prior > /map, walls kept
        else:
            out = np.where(terr >= 0, np.maximum(base, terr), base).astype(np.int8)
        if self.skirt is not None:
            sk = self.skirt[sl]; up = sk > np.maximum(out, 0)      # raises only: unknown and free cells too, never lowers
            out[up] = sk[up]
        if self.fobs is not None:
            # An obstacle on a registered flight is a real wall too (100 -> 254, inflated): the planner must keep the body
            # off it, and find the flight closed when the body does not fit beside it (lethal_as 99 is not inflated).
            out[self.fobs[sl]] = 100
        if self.dmem is not None and self.drop_apply:
            # Drop guard: a confirmed drop edge is the one terrain judgement published as a real wall (100 -> 254, inflated).
            # Set after every merge rule above, so neither a live 'free' nor lethal_as / prior_cap can soften it.
            out[self.dmem.confirmed[sl]] = 100
        return out

    def publish(self):
        if self.map is None or self.terr is None:
            return
        out = self.merged(); terr = self.live()             # the log count below, on the same cells as the merge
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
    except Exception as e:                      # anything else used to end the node without a word, exit code 0
        rc = 1
        try:
            n.get_logger().error("terrain_global_node stopped: %r" % (e,))
        except Exception:
            pass
    try:
        n.destroy_node(); rclpy.shutdown()
    except BaseException:                       # a second SIGINT from launch lands here; nothing left to do
        pass
    return rc


if __name__ == "__main__":
    sys.exit(main())
