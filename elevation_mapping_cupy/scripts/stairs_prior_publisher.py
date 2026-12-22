#!/usr/bin/env python3
"""Publish the stairs registered at mapping time (map_stairs.yaml) as an OccupancyGrid for terrain_grid_node.

stairs:=true stairs_map:=<map_dir>/map_stairs.yaml starts this node and points terrain_grid_node's stairs_prior_topic at
it. Cells >= 50 are stair segment cells: terrain_grid_node lifts them to stairs_cost and stairs_scan_filter drops the /scan
beams that end there. A segment is
  - every flight footprint (first riser .. last riser + 0.20 m, l_lo .. l_hi)
  - the landings between consecutive flights of one staircase (gap < max_landing, lateral overlap of the two flights):
    measured in the sim, a lifted flight with an un-lifted landing ahead stopped MPPI (21 % lethal, 25 % unknown there)
  - end_margin beyond the staircase's foot and top exit along its axis: the floor next to the first/last riser carries
    a lethal band ~1 m wide in the terrain grid (0.5 m left a band across the path at the top exit, 2026-10-29)
Walls are never stairs: cells occupied in the SLAM 2D map next to the stairs file (map.yaml, dilated wall_margin) and NOT on
a flight run are cut out of the segment (the 2D map draws the flights themselves and the landing edges as occupied, ~2400
cells on the 1f map, so the cut spares the flight and landing cores; cutting the landing closed landing A completely once
the 0.31 m inscribed inflation was added, 2026-10-29), and the lateral extent is shrunk by lateral_margin on each side. Without this the measured flight
width reached the wall foot, those wall cells were lifted to the stairs cost and the local costmap lost the wall: the
robot hugged the staircase walls (sim, 2026-10-29: 560 of 1445 wall cells within 4 m lifted).
Value 100, map frame, transient-local, re-sent every second. Also reads haechi_sim's stairs.json (same flight schema).
traj_strip_half (0.41 m, docs/design.md 17.4): a flight registered from the walked trajectory alone (source 'trajectory')
is a strip +-traj_strip_half around the walked line with no lateral margin, also in old files (+-0.8 m); 0 = full width.

lane_topic ('' = off; stairs.yaml: /terrain/stairs_lane): the drop guard's stairs lane (docs/design.md section 7), sent with
the prior on the same geometry, QoS and timing. 100 inside every flight's fitted width less lane_inset on each side (a
trajectory-only flight: +-lane_traj_half around the walked line at most), from lane_margin before the first riser to
flight_margin past the last riser + 0.20 m, 0 elsewhere. Seen from above, a flight's treads hide behind its nose (from
afar) or lie in the lidars' blind zone (from close by) and the drop filter reports a drop there; inside the lane
terrain_grid_node ignores it and it is never remembered. The open side of a flight stays guarded by the band beyond its
edge, which is outside the lane (stairs_raster.flight_footprints).
lane_margin (1.0 m = end_margin, the stretch past a staircase's end the prior already marks) is on the foot side only: the
band of the drop down a flight reaches onto the floor past its foot. Landings and hump tops beyond are not lane: a drop
there is real, and so is the open side of a flight.

gates_topic (/terrain/flight_gates, '' = off; docs/design.md 17.6.2, format in haechi_terrain/gates.py): where every flight
is entered and left (B, F, H, T on the walked line l*, staging distances stage_distance / stage_inner, lane rule of the drop
lane: lane_inset, lane_traj_half, lane_clear), a MarkerArray, transient-local, re-sent every second. A flight that cannot
have a gate is left out (WARN with the reason). Read by the Nav2 fork (level route planner, lane align critic) and
terrain_speed_limit; nothing else changes when nobody reads it. The level map is not from this file: terrain_global_node
builds it live (level_topic).
obstacle_source_topic ('' = off; stairs.yaml: the mapper's elevation_map_raw, layer 'elevation'): obstacles on the
registered flights (docs/design.md 17.27, haechi_terrain/flight_obstacles.py). The stair cells are written at stairs_cost
whatever the live map says and the scan filter drops the beams that end on a flight, so a box or a person on the stairs
was invisible to the navigation stack. Every elevation map (5 Hz) is compared with the registered surface; what stands
higher than the tolerance is marked, remembered while unseen (obstacle_hold_s), freed once measured clear for obstacle_clear_s, and sent on obstacle_topic
(/terrain/flight_obstacles: 100 = obstacle, 0 elsewhere, the prior's geometry, on every change and every second). With
obstacle_apply the marked cells also leave the prior (value 30 instead of 100: terrain_grid_node makes them lethal), and
terrain_global_node reads obstacle_topic and makes them a wall; without it (haechi.launch.py stairs_obstacle:=log) only
obstacle_topic and the log show them. body_polygon (flat x0 y0 x1 y1 ... in body_frame, the launch file's list for the
mapper) is the robot's own body: the cells under it hold the mapper's standing plane and are not read (flight_obstacles
`body`); placed by the latest TF, and by a disc around the live map's centre while there is none.

No flights (the stairs map file is missing, or it has no flights): gates_topic still carries, every second, a MarkerArray
of one DELETEALL marker (action 3), lane_topic a 1 x 1 lane grid of 0 (no lane anywhere: every live drop applies), and the
node keeps running, so that a reader holding the gates or the lane of an earlier map drops them (every array or grid
replaces the reader's whole set). The prior is not published then, as before.

  ros2 run elevation_mapping_cupy stairs_prior_publisher.py --ros-args -p stairs_map:=<map_dir>/map_stairs.yaml
"""
import array
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from haechi_terrain import gates as gates_mod
from haechi_terrain.stairs_raster import flight_footprints, load, rasterise

def _spin(n):
    """spin until launch's SIGINT; a shutdown is not an error (was a traceback + exit -2 in the no-flights branch)."""
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def _gate_markers(n, flights, scs, frame, stage, inner, clear, inset, traj_half, max_landing):
    """MarkerArray of the flight gates (haechi_terrain.gates); every flight without one is logged."""
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray
    gs, rejected = gates_mod.compute_gates(flights, scs, stage, inner, clear, inset, traj_half, max_landing)
    for i, why in rejected:
        n.get_logger().warn("flight %d: no gate (%s)" % (i + 1, why))
    ma = MarkerArray()
    for g in gs:
        mk = Marker(); mk.header.frame_id = frame; mk.ns = gates_mod.NS; mk.id = int(g["id"]); mk.type = Marker.LINE_STRIP
        mk.action = Marker.ADD; mk.pose.orientation.w = 1.0; mk.scale.x = 0.05
        mk.color = ColorRGBA(r=0.2, g=0.6, b=1.0, a=0.9)
        mk.points = [Point(x=x, y=y, z=z) for x, y, z in gates_mod.marker_points(g)]
        mk.text = gates_mod.format_text(g)
        ma.markers.append(mk)
    n.get_logger().info("flight gates: %d of %d flights (staging %.2f / %.2f m, lane clear %.2f m)" % (len(gs), len(flights), stage, inner, clear))
    return ma


def _no_flights(n, gates_topic, lane_topic, frame, qos):
    """No flights: one DELETEALL marker on the gates topic and a 1 x 1 lane of 0, now and every 1.0 s (module docstring)."""
    from visualization_msgs.msg import Marker, MarkerArray
    gates_pub = n.create_publisher(MarkerArray, gates_topic, qos) if gates_topic else None
    mk = Marker(); mk.header.frame_id = frame; mk.ns = gates_mod.NS; mk.action = Marker.DELETEALL
    ma = MarkerArray(markers=[mk])
    lane_pub = n.create_publisher(OccupancyGrid, lane_topic, qos) if lane_topic else None
    lane = OccupancyGrid(); lane.header.frame_id = frame
    lane.info.resolution = 0.05; lane.info.width = 1; lane.info.height = 1; lane.info.origin.orientation.w = 1.0
    lane.data = [0]

    def tick():
        stamp = n.get_clock().now().to_msg()
        if gates_pub is not None:
            mk.header.stamp = stamp; gates_pub.publish(ma)
        if lane_pub is not None:
            lane.header.stamp = stamp; lane_pub.publish(lane)
    tick(); n.create_timer(1.0, tick)


def _obstacles(n, flights, grid, x0, y0, res, frame, prior_msg, prior_pub, qos):
    """Obstacles on the registered flights (module docstring): subscribes to the elevation map and keeps obstacle_topic,
    and with obstacle_apply the prior message itself, up to date. Returns (publisher, message) of obstacle_topic for the
    1 Hz tick, or (None, None) when off."""
    src = n.declare_parameter("obstacle_source_topic", "").value
    out_topic = n.declare_parameter("obstacle_topic", "/terrain/flight_obstacles").value
    apply = bool(n.declare_parameter("obstacle_apply", False).value)
    margin = float(n.declare_parameter("obstacle_margin", 0.12).value)
    slack = float(n.declare_parameter("obstacle_slack", 0.15).value)
    traj_slack = float(n.declare_parameter("obstacle_traj_slack", 0.30).value)
    z_slack = float(n.declare_parameter("obstacle_z_slack", 0.15).value)
    hold_s = float(n.declare_parameter("obstacle_hold_s", 30.0).value)
    clear_s = float(n.declare_parameter("obstacle_clear_s", 2.0).value)
    clear_range = float(n.declare_parameter("obstacle_clear_range", 2.5).value)
    clear_far_s = float(n.declare_parameter("obstacle_clear_far_s", 8.0).value)
    min_cells = int(n.declare_parameter("obstacle_min_cells", 4).value)
    grow = int(n.declare_parameter("obstacle_grow", 1).value)
    onset_far_s = float(n.declare_parameter("obstacle_onset_far_s", 1.0).value)
    tol_min = float(n.declare_parameter("obstacle_tol_min", 0.0).value)
    # the robot's own body (flight_obstacles `body`): the polygon the mapper writes its standing plane under, in body_frame
    body_poly = [float(v) for v in n.declare_parameter("body_polygon", [0.0]).value]
    body_frame = n.declare_parameter("body_frame", "lidar_frame").value
    body_margin = float(n.declare_parameter("obstacle_body_margin", 0.10).value)
    if not src or not out_topic:
        return None, None
    # `x >= 0.0 and x < inf` is false for NaN too. hold_s 0 would mark nothing at all, an endless onset_far_s nothing far.
    if not (0.0 < margin < float("inf") and 0.0 <= slack < float("inf") and 0.0 <= traj_slack < float("inf")
            and 0.0 <= z_slack < float("inf") and hold_s > 0.0 and clear_s >= 0.0 and clear_range >= 0.0 and clear_far_s >= 0.0
            and min_cells >= 1 and grow >= 0 and 0.0 <= onset_far_s < float("inf") and 0.0 <= tol_min < float("inf")
            and 0.0 <= body_margin < float("inf")):
        raise ValueError("stairs_prior_publisher: obstacle_margin and obstacle_hold_s must be > 0, obstacle_slack, "
                         "obstacle_traj_slack, obstacle_z_slack, obstacle_clear_s, obstacle_clear_range, obstacle_clear_far_s, "
                         "obstacle_grow, obstacle_onset_far_s, obstacle_tol_min and obstacle_body_margin >= 0 (margin, the "
                         "slacks, onset_far_s, tol_min and body_margin finite), obstacle_min_cells >= 1")
    from grid_map_msgs.msg import GridMap
    from haechi_terrain import flight_obstacles as fobs
    from haechi_terrain.levels import gridmap_layer
    det = fobs.FlightObstacles(flights, x0, y0, grid.shape, res, grid >= fobs.STAIRS_MIN, margin=margin, slack=slack,
                               traj_slack=traj_slack, z_slack=z_slack, hold_s=hold_s, min_cells=min_cells, grow=grow,
                               clear_s=clear_s, clear_range=clear_range, clear_far_s=clear_far_s, onset_far_s=onset_far_s, tol_min=tol_min,
                               body_margin=body_margin)
    # Under the body: body_polygon placed by the latest TF frame <- body_frame (never waited for). Without a pose the
    # disc that holds the polygon at any heading, around the live map's centre (the mapper centres it on body_frame).
    poly = np.array(body_poly, float).reshape(-1, 2) if len(body_poly) >= 6 and len(body_poly) % 2 == 0 else None
    poly_radius = float(np.hypot(poly[:, 0], poly[:, 1]).max()) if poly is not None else None
    tfb = None
    if poly is not None:
        import tf2_ros
        tfb = tf2_ros.Buffer(); n._flight_obstacle_tf = tf2_ros.TransformListener(tfb, n)       # kept alive on the node

    def body_in(target):
        """(polygon in `target` or None, radius or None) for det.update."""
        if poly is None:
            return None, None
        try:
            t = tfb.lookup_transform(target, body_frame, rclpy.time.Time()).transform
            q = t.rotation
            # the mapper's own placement (_write_body_prior): the rotation's upper-left 2 x 2, then the translation
            r = np.array([[1.0 - 2.0 * (q.y * q.y + q.z * q.z), 2.0 * (q.x * q.y - q.z * q.w)],
                          [2.0 * (q.x * q.y + q.z * q.w), 1.0 - 2.0 * (q.x * q.x + q.z * q.z)]])
            return poly @ r.T + np.array([t.translation.x, t.translation.y]), None
        except Exception as ex:
            n.get_logger().warn("flight obstacles: no TF %s <- %s (%s): the %.2f m around the live map's centre is taken as "
                                "under the body" % (target, body_frame, ex, poly_radius), throttle_duration_sec=10.0)
            return None, poly_radius
    pub = n.create_publisher(OccupancyGrid, out_topic, qos)
    msg = OccupancyGrid(); msg.header.frame_id = frame; msg.info = prior_msg.info
    msg.data = array.array("b", bytes(grid.size))
    state = {"n": 0, "maps": 0, "body": 0}

    def on_elevation(e):
        if e.header.frame_id and e.header.frame_id != frame:
            n.get_logger().warn("flight obstacles: elevation map in frame '%s', the stairs are in '%s': ignored" % (
                e.header.frame_id, frame), throttle_duration_sec=5.0)
            return
        try:
            layer = gridmap_layer(e, "elevation")
            if layer is None:
                n.get_logger().warn("flight obstacles: %s has no 'elevation' layer" % src, throttle_duration_sec=30.0)
                return
            z, origin, zres = layer
            body, radius = body_in(frame)
            mask, changed = det.update(z, origin, zres, n.get_clock().now().nanoseconds * 1e-9, body=body, body_radius=radius)
        except Exception as ex:
            # an add-on: a bad message must not take the node, and with it the stairs prior, down
            n.get_logger().error("flight obstacles: elevation map not used: %s" % ex, throttle_duration_sec=5.0)
            return
        state["maps"] += 1
        if det.body_cells > 0:
            state["body"] += 1
            if state["body"] % 300 == 1:                                 # the first time, then about once a minute on a flight
                n.get_logger().info("flight obstacles: %d registered cells under the robot's body not read (the mapper's "
                                    "standing plane, not a measurement; %d maps so far)" % (det.body_cells, state["body"]))
        if not changed:
            return
        stamp = n.get_clock().now().to_msg()
        msg.data = array.array("b", np.where(mask, 100, 0).astype(np.int8).tobytes())
        msg.header.stamp = stamp; pub.publish(msg)
        if apply:
            prior_msg.data = array.array("b", fobs.prior_data(grid, mask).tobytes())
            prior_msg.header.stamp = stamp; prior_pub.publish(prior_msg)
        k = int(mask.sum())
        if (k > 0) != (state["n"] > 0):
            if k > 0:
                ii, jj = np.nonzero(mask)
                mx, my = x0 + (jj.mean() + 0.5) * res, y0 + (ii.mean() + 0.5) * res
                # the live map is centred on the robot: a mark that starts far away is the kind to check on the robot
                rx = float(origin[0]) + 0.5 * z.shape[1] * float(zres); ry = float(origin[1]) + 0.5 * z.shape[0] * float(zres)
                n.get_logger().warn("obstacle on a registered flight: %d cells around (%.2f, %.2f), %.1f m from the robot%s" % (
                    k, mx, my, float(np.hypot(mx - rx, my - ry)), "" if apply else " (log mode: the grids are not changed)"))
            else:
                n.get_logger().info("registered flights clear again")
        state["n"] = k

    # best effort depth 1, like the other GridMap readers: a late map is replaced, never queued behind the 5 Hz stream
    n.create_subscription(GridMap, src, on_elevation, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    n.get_logger().info("flight obstacles: %s 'elevation' against %d registered flights -> %s%s (above the surface by rise + %.2f m "
                        "on stairs, slope x %.2f m + %.2f m on ramps, at least %.2f m; beyond %.1f m a cell must read over again %.2f s later; "
                        "held %.0f s unseen, freed after %.1f s measured clear (%.1f s beyond %.1f m); clusters >= %d cells; %s)" % (
        src, len(flights), out_topic, " and cut out of the prior" if apply else " only (log mode)", margin, slack, margin, tol_min,
        clear_range, onset_far_s, hold_s, clear_s, clear_far_s, clear_range, min_cells,
        "under the body (%d vertices in '%s' + %.2f m) not read" % (len(poly), body_frame, body_margin) if poly is not None
        else "NO body_polygon: the mapper's plane under the body is read as a measurement"))
    return pub, msg


def main():
    rclpy.init()
    n = Node("stairs_prior_publisher")
    path = os.path.expanduser(n.declare_parameter("stairs_map", "").value)
    topic = n.declare_parameter("topic", "/terrain/stairs_prior").value
    lane_topic = n.declare_parameter("lane_topic", "").value
    res = float(n.declare_parameter("res", 0.05).value)
    end_margin = float(n.declare_parameter("end_margin", 1.0).value)
    max_landing = float(n.declare_parameter("max_landing", 2.5).value)
    frame = n.declare_parameter("frame_id", "map").value
    gates_topic = n.declare_parameter("gates_topic", "/terrain/flight_gates").value
    q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    if not path or not os.path.isfile(path):
        # an old map folder (recorded before stairs registration) has no map_stairs.yaml: expected, not an error
        if not gates_topic and not lane_topic:
            n.get_logger().warn("stairs_map '%s' not found: nothing published" % path); rclpy.shutdown(); return
        n.get_logger().warn("stairs_map '%s' not found: no stairs prior; gates '%s' and lane '%s' cleared every 1.0 s" % (
            path, gates_topic, lane_topic))
        _no_flights(n, gates_topic, lane_topic, frame, q); _spin(n); return
    d = load(path)
    flights, scs = d.get("flights", []), d.get("staircases", [])
    if not flights:
        n.get_logger().warn("%s has no flights: no stairs prior; gates '%s' and lane '%s' cleared every 1.0 s" % (
            path, gates_topic, lane_topic))
        _no_flights(n, gates_topic, lane_topic, frame, q)
        _spin(n); return
    flight_margin = float(n.declare_parameter("flight_margin", 0.3).value)
    lane_margin = float(n.declare_parameter("lane_margin", 1.0).value)
    lane_inset = float(n.declare_parameter("lane_inset", 0.05).value)
    lane_traj_half = float(n.declare_parameter("lane_traj_half", 0.41).value)
    if lane_topic and not (lane_inset >= 0.0 and lane_traj_half > 0.0 and lane_margin >= 0.0):
        # a negative inset would widen the lane beyond the fitted width, over the open side of a flight
        raise ValueError("stairs_prior_publisher: lane_inset and lane_margin must be >= 0 and lane_traj_half > 0 "
                         "(got %s, %s, %s)" % (lane_inset, lane_margin, lane_traj_half))
    lateral_margin = float(n.declare_parameter("lateral_margin", 0.25).value)
    wall_margin = float(n.declare_parameter("wall_margin", 0.15).value)
    traj_strip_half = float(n.declare_parameter("traj_strip_half", 0.41).value)
    stage_distance = float(n.declare_parameter("stage_distance", 1.6).value)
    stage_inner = float(n.declare_parameter("stage_inner", 0.10).value)
    lane_clear = float(n.declare_parameter("lane_clear", 0.41).value)
    if gates_topic and not (stage_distance >= 0.0 and stage_inner >= 0.0 and lane_clear >= 0.0 and lane_inset >= 0.0 and lane_traj_half > 0.0):
        raise ValueError("stairs_prior_publisher: stage_distance, stage_inner, lane_clear, lane_inset must be >= 0 and "
                         "lane_traj_half > 0 (got %s, %s, %s, %s, %s)" % (stage_distance, stage_inner, lane_clear, lane_inset, lane_traj_half))
    map_yaml = n.declare_parameter("map_yaml", "").value or os.path.join(os.path.dirname(path), "map.yaml")
    grid, x0, y0, n_land, n_wall = rasterise(flights, scs, res, end_margin, max_landing, flight_margin, lateral_margin, map_yaml, wall_margin,
                                             traj_half=traj_strip_half)
    pub = n.create_publisher(OccupancyGrid, topic, q)
    m = OccupancyGrid(); m.header.frame_id = frame
    m.info.resolution = res; m.info.width = grid.shape[1]; m.info.height = grid.shape[0]
    m.info.origin.position.x = float(x0); m.info.origin.position.y = float(y0); m.info.origin.orientation.w = 1.0
    m.data = grid.ravel().tolist()
    # drop guard stairs lane: on the prior's cells (its bbox already holds every full-width flight footprint), sent with it
    lane_pub, lane_msg = None, None
    if lane_topic:
        lane = flight_footprints(flights, x0, y0, grid.shape, res, flight_margin, lane_inset, lane_margin, lane_traj_half)
        lane_pub = n.create_publisher(OccupancyGrid, lane_topic, q)
        lane_msg = OccupancyGrid(); lane_msg.header.frame_id = frame; lane_msg.info = m.info
        lane_msg.data = np.where(lane, 100, 0).astype(np.int8).ravel().tolist()
        n.get_logger().info("stairs lane: %d cells -> %s (fitted width less %.2f m, trajectory-only flights +-%.2f m, foot margin %.2f m, top margin %.2f m)" % (int(lane.sum()), lane_topic, lane_inset, lane_traj_half, lane_margin, flight_margin))
    # flight gates: passive data for the Nav2 fork and terrain_speed_limit, sent with the prior
    gates_pub, gates_msg = None, None
    if gates_topic:
        from visualization_msgs.msg import MarkerArray as GateArray
        gates_msg = _gate_markers(n, flights, scs, frame, stage_distance, stage_inner, lane_clear, lane_inset, lane_traj_half, max_landing)
        gates_pub = n.create_publisher(GateArray, gates_topic, q)

    obs_pub, obs_msg = _obstacles(n, flights, grid, x0, y0, res, frame, m, pub, q)

    def tick():
        m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m)
        if obs_pub is not None:
            obs_msg.header.stamp = m.header.stamp; obs_pub.publish(obs_msg)
        if lane_pub is not None:
            lane_msg.header.stamp = m.header.stamp; lane_pub.publish(lane_msg)
        if gates_pub is not None:
            for mk in gates_msg.markers:
                mk.header.stamp = m.header.stamp
            gates_pub.publish(gates_msg)
    tick(); n.create_timer(1.0, tick)
    # rviz: the registered flights as step boxes (+ flight number and riser count)
    from visualization_msgs.msg import Marker, MarkerArray
    from std_msgs.msg import ColorRGBA
    ma = MarkerArray(); mid = 0
    for k, f in enumerate(flights):
        p0, ax, lat = np.array(f["p0"]), np.array(f["axis"]), np.array(f["lat"]); yaw = float(np.arctan2(ax[1], ax[0]))
        for j in range(f["n"]):
            sa = f["s0"] + j * f["tread"]; sb = sa + (f["tread"] if j < f["n"] - 1 else 0.20); zt = f["z_bot"] + (j + 1) * f["rise"]
            c = p0 + ax * 0.5 * (sa + sb) + lat * 0.5 * (f["l_lo"] + f["l_hi"])
            b_ = Marker(); b_.header.frame_id = frame; b_.ns = "registered steps"; b_.id = mid; mid += 1; b_.type = Marker.CUBE
            b_.pose.position.x, b_.pose.position.y, b_.pose.position.z = float(c[0]), float(c[1]), float(0.5 * (zt + f["z_bot"] - 0.02))
            b_.pose.orientation.z, b_.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
            b_.scale.x, b_.scale.y, b_.scale.z = float(sb - sa), float(f["l_hi"] - f["l_lo"]), float(zt - f["z_bot"] + 0.02)
            b_.color = ColorRGBA(r=0.95, g=0.55, b=0.15, a=0.75); ma.markers.append(b_)
        t_ = Marker(); t_.header.frame_id = frame; t_.ns = "flight labels"; t_.id = k; t_.type = Marker.TEXT_VIEW_FACING
        c = p0 + ax * (f["s0"] + 0.5 * (f["n"] - 1) * f["tread"]) + lat * 0.5 * (f["l_lo"] + f["l_hi"])
        t_.pose.position.x, t_.pose.position.y, t_.pose.position.z = float(c[0]), float(c[1]), float(f["z_top"] + 0.6)
        t_.pose.orientation.w = 1.0; t_.scale.z = 0.3; t_.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        t_.text = "flight %d: %d x %.3f m" % (k + 1, f["n"], f["rise"]); ma.markers.append(t_)
    pub_m = n.create_publisher(MarkerArray, "~/markers", q); pub_m.publish(ma)
    n.get_logger().info("stairs prior: %d flights in %d staircases + %d landings from %s -> %s (%dx%d @ %.2f m, %d cells, end margin %.1f m, "
                        "lateral margin %.2f m, trajectory-only flights +-%.2f m, %d wall cells cut by %s)" % (
        len(flights), len(scs), n_land, path, topic, grid.shape[1], grid.shape[0], res, int((grid >= 50).sum()), end_margin, lateral_margin,
        traj_strip_half, n_wall, map_yaml if os.path.isfile(map_yaml) else "(no map.yaml)"))
    _spin(n)


if __name__ == "__main__":
    main()
