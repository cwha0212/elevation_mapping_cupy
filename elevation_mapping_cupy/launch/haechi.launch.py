"""Elevation mapping for haechi: 3 merged LiDARs plus a front RGB camera.

    ros2 launch elevation_mapping_cupy haechi.launch.py

Geometry comes from /points/merged_deskewed (frame `lidar_frame`), semantics
from the front camera. Bring the geometry up on its own first --
`use_semantics:=false` -- because the camera labels are projected onto the
elevation surface, so a wrong surface moves the labels with it.

Camera extrinsic below is copied from ~/haechi_data/calib/haechi_calibration.yaml
(2026-09-03), section `camera.extrinsic`, which is T_lidarframe_camera. Its
rotation maps camera x/y/z onto lidar_frame -Y / -Z / +X, i.e. right/down/front:
the optical convention, so it publishes directly against the camera's own
`camera_color_optical_frame`. Intrinsics from the same file live in
semantic_sensor/config/haechi.yaml; re-running the calibration means updating
both.
"""

import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# T_lidarframe_camera. Degrees here, radians at the call site -- the same
# convention navi_lidar's robot profiles use.
CAMERA_TRANSLATION = (0.683797, -0.063316, -0.023919)
CAMERA_RPY_DEG = (-86.6693, -3.3177, -87.4774)
CAMERA_PARENT_FRAME = "lidar_frame"
CAMERA_CHILD_FRAME = "camera_color_optical_frame"

# haechi_data/calib/haechi_calibration.yaml, `camera:` -- the robot publishes
# no CameraInfo, so these travel with the launch instead. Row-major K, the
# resolution it was calibrated at, and t_reference = t_camera + offset.
CAMERA_K = [632.05027422, 0.0, 626.09047259,
            0.0, 633.89951429, 343.05708742,
            0.0, 0.0, 1.0]
CAMERA_SIZE = [1280, 720]
CAMERA_TIME_OFFSET_S = 0.019554

# Drop guard (docs/design.md section 4): terrain_grid_node publishes the live drops, terrain_global_node votes them into
# its memory and sends a crop back. Both ends of each topic take the name from here.
DROP_GRID_TOPIC = "/terrain/drop_grid"
DROP_MEMORY_TOPIC = "/terrain/drop_memory"


def _find_key(d, key):
    """First value of `key` anywhere in a nested dict (the profile keeps sensor_height under its lidar section)."""
    if isinstance(d, dict):
        if key in d:
            return d[key]
        for v in d.values():
            r = _find_key(v, key)
            if r is not None:
                return r
    return None


def _stairs_number(name, cfg):
    """Launch argument `name` as a double parameter; an empty argument is the value of stairs.yaml (cfg)."""
    return ParameterValue(PythonExpression(
        ["'", LaunchConfiguration(name), "'.strip() or '", str(float(cfg[name])), "'"]), value_type=float)


def generate_launch_description():
    share_dir = get_package_share_directory("elevation_mapping_cupy")
    core_param_path = os.path.join(share_dir, "config", "core", "core_param.yaml")
    robot_param_path = os.path.join(share_dir, "config", "setups", "haechi", "haechi.yaml")
    # Navigation terrain chain (slope/step/roughness/stair_step/drivability/safety).
    # audit:=true adds the layers the board's driven-ground audit reads. Whatever
    # the mode, there is exactly one terrain publisher at terrain_fps: the safety
    # filter's persistence counter advances once per chain evaluation, so a second
    # publisher naming a plugin layer would change the map, not just the traffic.
    plugin_config_path = os.path.join(share_dir, "config", "setups", "haechi", "plugin_config.yaml")
    # every number of the stairs pipeline (recorder, fit, bake, publisher, scan filter, reclear, terrain_grid stairs cost)
    stairs_yaml = os.path.join(share_dir, "config", "setups", "haechi", "stairs.yaml")
    with open(stairs_yaml) as f:
        stairs_cfg = yaml.safe_load(f) or {}
    for path in (core_param_path, robot_param_path, plugin_config_path):
        if not os.path.exists(path):
            raise FileNotFoundError(f"Config file {path} does not exist")

    use_semantics = LaunchConfiguration("use_semantics")
    use_sim_time = LaunchConfiguration("use_sim_time")
    audit = LaunchConfiguration("audit")
    audit_on = PythonExpression(["'", audit, "'.lower() in ('true', '1')"])
    # Drop guard (2026-12-10, docs/design.md): true = drop edges >= 0.30 m are lethal in the local grid (live + memory)
    # and, once confirmed, a wall in /terrain/global_grid; log = the same computation and diagnostics (/terrain/drop_grid,
    # /terrain/drop_memory) with the costmaps untouched; false = off: the 'drop' layer is not requested (the mapper never
    # computes it), no drop topic exists and every node gets its off value. Any other value counts as true: a typo must
    # not switch a safety guard off (a WARNING says so).
    drop_guard = LaunchConfiguration("drop_guard")
    drop_mode = ["'", drop_guard, "'.strip().lower()"]
    drop_on = PythonExpression(drop_mode + [" not in ('false', '0')"])
    drop_apply = PythonExpression(drop_mode + [" not in ('false', '0', 'log')"])
    prior_rec_on = PythonExpression(["'", LaunchConfiguration("prior_record"), "'.strip().lower() in ('true', '1')"])
    terrain_layers = PythonExpression([
        "(['elevation', 'variance', 'sample_count', 'slope', 'step', 'roughness', 'stairlike', 'drivability', 'safety']"
        " if ", audit_on, " else ['drivability', 'safety'])"
        " + (['drop'] if ", drop_on, " else [])"
        # MAPPING (2026-12-16, docs/design.md 17.26): terrain_prior_recorder also keeps the measured height
        # (terrain_height.npz, read by the map_terrain merge), so the terrain topic carries 'elevation' while
        # prior_record is on. One more 200 x 200 float layer at terrain_fps; navigation (prior_record false) is unchanged.
        " + (['elevation'] if (", prior_rec_on, " and not ", audit_on, ") else [])"])
    terrain_basic = PythonExpression(["['elevation'] if ", audit_on, " else ['safety']"])
    # stairs:=true (2026-10-29): terrain_grid_node lifts the stairs registered at mapping time (stairs_map -> stairs_prior_publisher
    # -> stairs_prior_topic) to a low uniform cost and publishes /terrain/stairs_grid; the scan filter
    # republishes /scan as /scan_nav without the beams that end on stairs (Nav2 then reads /scan_nav through the stairs
    # params variant). Off by default: the robot's plain navigation is unchanged.
    stairs_on = PythonExpression(["'", LaunchConfiguration("stairs"), "'.lower() in ('true', '1')"])
    # a registered stairs map (map_stairs.yaml from the mapping run) feeds the prior topic unless one is given explicitly
    stairs_map_on = PythonExpression(["(", stairs_on, ") and '", LaunchConfiguration("stairs_map"), "' != ''"])
    stairs_prior = PythonExpression(["('", LaunchConfiguration("stairs_prior_topic"), "' or ('/terrain/stairs_prior' if ",
                                     stairs_map_on, " else '')) if ", stairs_on, " else ''"])
    # Obstacles on registered flights (2026-12-16, docs/design.md 17.27): stairs_prior_publisher compares the mapper's
    # elevation with the registered surface. true = the marked cells are lethal in /terrain/local_grid and a wall in
    # /terrain/global_grid; log = /terrain/flight_obstacles and the log only, the grids untouched; false = off (the
    # publisher does not subscribe to the elevation map). Only with a stairs map. Any other value counts as true.
    obstacle_mode = ["'", LaunchConfiguration("stairs_obstacle"), "'.strip().lower()"]
    obstacle_on = PythonExpression(["(", stairs_map_on, ") and "] + obstacle_mode + [" not in ('false', '0')"])
    obstacle_apply = PythonExpression(["(", stairs_map_on, ") and "] + obstacle_mode + [" not in ('false', '0', 'log')"])
    pub_cfg = (stairs_cfg.get("stairs_prior_publisher") or {}).get("ros__parameters") or {}
    obstacle_source = str(pub_cfg.get("obstacle_source_topic") or "")
    obstacle_topic = str(pub_cfg.get("obstacle_topic") or "/terrain/flight_obstacles")
    speed_cfg = stairs_cfg["terrain_speed_limit"]["ros__parameters"]
    # Drop guard wiring. The registered flights' full-width footprints come from stairs_prior_publisher (only with a
    # stairs map); the drop memory lives in terrain_global_node (only with global_grid). Numbers from stairs.yaml, typed
    # here because the C++ node refuses an int where it declared a double.
    lane_topic = str(((stairs_cfg.get("stairs_prior_publisher") or {}).get("ros__parameters") or {}).get("lane_topic") or "")
    drop_lane_topic = PythonExpression(["'" + lane_topic + "' if (", drop_on, ") and (", stairs_map_on, ") else ''"])
    global_on = PythonExpression(["'", LaunchConfiguration("global_grid"), "'.lower() in ('true', '1')"])
    drop_memory_topic = PythonExpression(["'" + DROP_MEMORY_TOPIC + "' if (", drop_on, ") and (", global_on, ") else ''"])
    grid_cfg = stairs_cfg["terrain_grid_node"]["ros__parameters"]
    drop_grid_types = {"drop_lane_near": float, "drop_clear_ring": float, "drop_min_cluster": int,
                       "drop_memory_stale_warn": float, "drop_missing_timeout": float, "drop_input_timeout": float,
                       "drop_latch_frames": int, "drop_lane_wait": float}
    drop_grid_params = {k: t(grid_cfg[k]) for k, t in drop_grid_types.items() if k in grid_cfg}
    drop_memory_params = (stairs_cfg.get("terrain_global_node") or {}).get("ros__parameters") or {}
    # Speed limit (docs/design.md 17.5): false = no node; log (default) = evaluated and published on
    # /terrain/speed_limit_state only, the robot's speed untouched; true = also /speed_limit for the controller. Any other
    # value counts as true (the node warns). Its drop input exists only with the drop guard on, its gates only with a
    # stairs map (stairs_prior_publisher sends them).
    speed_limit = LaunchConfiguration("speed_limit")
    speed_limit_on = PythonExpression(["'", speed_limit, "'.strip().lower() not in ('false', '0')"])
    gates_topic = str(((stairs_cfg.get("stairs_prior_publisher") or {}).get("ros__parameters") or {}).get("gates_topic") or "")
    speed_gates_topic = PythonExpression(["'" + gates_topic + "' if ", stairs_map_on, " else ''"])

    x, y, z = CAMERA_TRANSLATION
    roll, pitch, yaw = (math.radians(v) for v in CAMERA_RPY_DEG)

    camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_frame_to_camera",
        output="screen",
        condition=IfCondition(use_semantics),
        arguments=[
            "--x", str(x),
            "--y", str(y),
            "--z", str(z),
            "--roll", str(roll),
            "--pitch", str(pitch),
            "--yaw", str(yaw),
            "--frame-id", CAMERA_PARENT_FRAME,
            "--child-frame-id", CAMERA_CHILD_FRAME,
        ],
    )

    # SAM-TP, the same model the simulated path runs. This branch used to be
    # semantic_sensor's Cityscapes classifier and was left behind when SAM-TP
    # replaced it: the real robot has been running with no camera verdict at
    # all, which is why `safety` here has been nothing but the geometry.
    #
    # haechi publishes no CameraInfo, so the calibration is injected -- K and
    # size straight from haechi_calibration.yaml, and the camera-to-reference
    # time offset with them.
    semantic_node = Node(
        package="elevation_mapping_cupy",
        executable="samtp_node.py",
        namespace="front_cam",
        name="samtp_node",
        output="screen",
        condition=IfCondition(use_semantics),
        parameters=[
            {
                "engine_path": LaunchConfiguration("samtp_engine"),
                # Straight off the camera's own topic. SAM-TP decodes JPEG
                # itself, so the decode hop that used to sit here is gone --
                # and with it a QoS mismatch that silently starved the whole
                # branch: image_transport's republish subscribes reliably,
                # the camera publishes best effort, and nothing crossed.
                "image_topic": "/camera/image_raw/compressed",
                "camera_k": CAMERA_K,
                "camera_size": CAMERA_SIZE,
                "time_offset_s": CAMERA_TIME_OFFSET_S,
                "max_rate": LaunchConfiguration("samtp_max_rate"),
                "use_sim_time": use_sim_time,
            }
        ],
    )

    # Self-body cut, the same polygon navi_lidar v0.6.4 applies at merge time
    # (footprint, horizontal, z-independent), for bags recorded before that
    # version existed; on the robot it repeats navi_lidar's cut. The box is
    # navi's haechi footprint in lidar_frame: nav2.footprint (base_link)
    # shifted by odom_2d_to_base_link (+0.23, -0.105), i.e. x -0.53..0.77,
    # y -0.38..0.18 -- 1.30 x 0.56 m, measured 2026-09-16. It runs inside
    # the mapper's cloud callback; nothing else is filtered.
    # navi_lidar's own self-body polygon: profile nav2.footprint (base_link) + odom_2d_to_base_link -> lidar_frame,
    # the same list lidar.launch.py injects as footprint_polygon. One source of truth for the driver cut, the
    # mapper's body cut / leg ring / standing prior and the terrain grid's under-body clearing.
    body_polygon, sensor_height = [], 0.74
    base_polygon = []       # the same polygon in base_link (terrain_speed_limit's footprint box)
    # The drop guard never writes into the Nav2 costmap footprint: body polygon + nav2.footprint_padding on every side,
    # + nav2.footprint_front_extension ahead (navi's nav2.launch.py defaults the extension to collision_stop_margin).
    drop_padding, drop_front = 0.03, 0.25
    try:
        robot = os.environ.get("ROBOT_TYPE", "").strip() or "haechi"
        prof_path = os.path.join(get_package_share_directory("navi_lidar"), "config", "profile", robot + ".yaml")
        with open(prof_path) as f:
            prof = yaml.safe_load(f) or {}
        nv_fp = (prof.get("nav2") or {}).get("footprint")
        if nv_fp:
            poly = yaml.safe_load(nv_fp) if isinstance(nv_fp, str) else nv_fp
            bl = (prof.get("base_link") or {}).get("odom_2d_to_base_link") or {}
            ox, oy = float(bl.get("x", 0.0)), float(bl.get("y", 0.0))
            for vx, vy in poly:
                body_polygon += [float(vx) + ox, float(vy) + oy]
            base_polygon = [(float(vx), float(vy)) for vx, vy in poly]
        sh = _find_key(prof, "sensor_height")
        sensor_height = float(sh) if sh is not None else 0.74
        nav2_prof = prof.get("nav2") or {}
        if nav2_prof.get("footprint_padding") is not None:
            drop_padding = float(nav2_prof["footprint_padding"])
        front = nav2_prof.get("footprint_front_extension")
        if front is None:
            front = nav2_prof.get("collision_stop_margin")
        if front is not None:
            drop_front = float(front)
    except Exception as e:  # noqa: BLE001 - profile missing: fall back to the hard-coded box below
        print("[haechi.launch] navi_lidar profile not used (%s): body box fallback" % e)
    # terrain_speed_limit's footprint box (base_link x_min, x_max, y_min, y_max): the Nav2 costmap footprint, i.e. the body
    # + padding on every side + the front extension ahead; without a profile the node's default (-0.79, 0.82, +-0.31)
    speed_footprint = {}
    if base_polygon:
        xs, ys = [p[0] for p in base_polygon], [p[1] for p in base_polygon]
        speed_footprint = {"footprint": [min(xs) - drop_padding, max(xs) + drop_padding + drop_front,
                                         min(ys) - drop_padding, max(ys) + drop_padding]}
    body_filter = LaunchConfiguration("body_filter")
    body_margin = LaunchConfiguration("body_margin")
    # The box is always handed over: the leg ring is defined around it even
    # when the merge-time cut upstream has already emptied it.
    body_min = PythonExpression(["[-0.53 - ", body_margin, ", -0.38 - ", body_margin, ", -10.0]"])
    body_max = PythonExpression(["[0.77 + ", body_margin, ", 0.18 + ", body_margin, ", 10.0]"])

    # Drop guard start-up checks, printed only when it is on. drop_filter judges every edge against the ground the robot
    # stands on, h = elevation + its own sensor_height (plugin_config.yaml): a value off the profile's shifts the 0.30 m
    # threshold by the difference. Without the plugin the 'drop' layer never comes and terrain_grid_node goes blind.
    drop_checks = [LogInfo(
        condition=IfCondition(PythonExpression(drop_mode + [" not in ('true', '1', 'log', 'false', '0')"])),
        msg=["WARNING: drop_guard '", drop_guard, "' is not true | log | false: treated as true"])]
    try:
        with open(plugin_config_path) as f:
            drop_cfg = (yaml.safe_load(f) or {}).get("drop_filter") or {}
        plugin_sh = (drop_cfg.get("extra_params") or {}).get("sensor_height")
        if not drop_cfg.get("enable", False):
            drop_checks.append(LogInfo(condition=IfCondition(drop_on), msg=(
                "WARNING: drop_guard is on but plugin_config.yaml has no enabled drop_filter: no 'drop' layer will "
                "come and terrain_grid_node falls back to blind mode (unknown cells outside the footprint lethal)")))
        elif plugin_sh is not None and abs(float(plugin_sh) - sensor_height) > 0.02:
            drop_checks.append(LogInfo(condition=IfCondition(drop_on), msg=(
                "WARNING: drop_filter sensor_height %.3f m (plugin_config.yaml) differs from the robot profile's %.3f m "
                "by more than 0.02 m: every drop height is off by the difference" % (float(plugin_sh), sensor_height))))
    except Exception as e:  # noqa: BLE001 - an unreadable plugin_config stops the mapper anyway; the launch only warns
        print("[haechi.launch] drop_filter sensor_height not checked (%s)" % e)

    elevation_mapping_node = Node(
        package="elevation_mapping_cupy",
        executable="elevation_mapping_node.py",
        name="elevation_mapping_node",
        output="screen",
        parameters=[
            core_param_path,
            robot_param_path,
            {
                "use_sim_time": use_sim_time,
                "plugin_config_file": plugin_config_path,
                "map_length": LaunchConfiguration("map_length"),
                "publishers.elevation_map_terrain.layers": terrain_layers,
                "publishers.elevation_map_terrain.basic_layers": terrain_basic,
                "publishers.elevation_map_terrain.fps": LaunchConfiguration("terrain_fps"),
                "body_filter": body_filter,
                "body_filter_min": body_min,
                "body_filter_max": body_max,
                "leg_ring": LaunchConfiguration("leg_ring"),
                "leg_rise": LaunchConfiguration("leg_rise"),
                "dedup_voxel": LaunchConfiguration("dedup_voxel"),
                "body_polygon": body_polygon,
                "sensor_height": sensor_height,
                "body_prior": LaunchConfiguration("body_prior"),
                "ground_prior": LaunchConfiguration("terrain_prior"),
                "ceiling_clear": LaunchConfiguration("ceiling_clear"),
            },
        ],
    )

    # Local costmap feed: the safety layer as an OccupancyGrid, cut at
    # grid_threshold (the geometry-only /terrain/local_grid_geom uses the same
    # cut), so Nav2's local window gets free / lethal / unknown straight from
    # the judged map.
    terrain_grid = Node(
        package="elevation_mapping_cupy",
        executable="terrain_grid_node",
        name="terrain_grid_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "layer": "safety",
                "base_layer": "drivability",
                "threshold": LaunchConfiguration("grid_threshold"),
                "veto_cost": LaunchConfiguration("veto_cost"),
                "graded_free": LaunchConfiguration("graded_free"),
                "graded_lethal": LaunchConfiguration("graded_lethal"),
                "body_polygon": body_polygon,
                "body_frame": "lidar_frame",
                "body_margin": LaunchConfiguration("body_margin_grid"),
                "body_tail": 0.40,
                # walls in the body margin kept (docs/design.md 17.28): stairs.yaml's numbers, switched by body_wall
                "body_wall_cells": ParameterValue(PythonExpression([
                    "%d if '" % int(grid_cfg.get("body_wall_cells", 8)), LaunchConfiguration("body_wall"),
                    "'.strip().lower() in ('true', '1') else 0"]), value_type=int),
                "body_wall_stairs": float(grid_cfg.get("body_wall_stairs", 0.30)),
                "stairs_prior_topic": stairs_prior,
                "stairs_cost": LaunchConfiguration("stairs_cost"),
                "lethal_min_cluster": LaunchConfiguration("terrain_speckle_min"),
                "speckle_cost": int(stairs_cfg["terrain_grid_node"]["ros__parameters"]["speckle_cost"]),
                # drop guard: drop_guard:=false hands the off values (no layer, no topics) and the node runs as before
                "drop_layer": PythonExpression(["'drop' if ", drop_on, " else ''"]),
                "drop_apply": ParameterValue(drop_apply, value_type=bool),
                "drop_output_topic": DROP_GRID_TOPIC,
                "drop_memory_topic": drop_memory_topic,
                "drop_lane_topic": drop_lane_topic,
                "drop_clear_padding": drop_padding,
                "drop_clear_front": drop_front,
                **drop_grid_params,
            }
        ],
    )

    stairs_scan_filter = Node(
        package="elevation_mapping_cupy",
        executable="stairs_scan_filter.py",
        name="stairs_scan_filter",
        output="screen",
        condition=IfCondition(LaunchConfiguration("stairs")),
        parameters=[stairs_yaml, {"use_sim_time": use_sim_time, "scan_in": LaunchConfiguration("scan_in"),
                                  "scan_out": LaunchConfiguration("scan_out")}],
    )

    stairs_prior_publisher = Node(
        package="elevation_mapping_cupy",
        executable="stairs_prior_publisher.py",
        name="stairs_prior_publisher",
        output="screen",
        condition=IfCondition(stairs_map_on),
        # the lane grid exists for the drop guard only: drop_guard:=false blanks stairs.yaml's lane_topic (no topic)
        parameters=[stairs_yaml, {"use_sim_time": use_sim_time, "stairs_map": LaunchConfiguration("stairs_map"),
                                  "lane_topic": PythonExpression(["'" + lane_topic + "' if ", drop_on, " else ''"]),
                                  # obstacles on the flights: stairs.yaml's topic, then the switch (stairs_obstacle)
                                  "obstacle_source_topic": PythonExpression(["'" + obstacle_source + "' if ", obstacle_on, " else ''"]),
                                  "obstacle_apply": ParameterValue(obstacle_apply, value_type=bool),
                                  "obstacle_onset_far_s": _stairs_number("obstacle_onset_far_s", pub_cfg),
                                  "obstacle_tol_min": _stairs_number("obstacle_tol_min", pub_cfg),
                                  # the mapper's standing plane under the body is not a measurement of the flight
                                  "body_polygon": body_polygon if body_polygon else [0.0], "body_frame": "lidar_frame"}],
    )

    # NAVIGATION: speed limit near registered flights and live drops (docs/design.md 17.5); speed_limit:=false = no node
    terrain_speed_limit = Node(
        package="elevation_mapping_cupy",
        executable="terrain_speed_limit.py",
        name="terrain_speed_limit",
        output="screen",
        condition=IfCondition(speed_limit_on),
        parameters=[stairs_yaml, {"use_sim_time": use_sim_time, "mode": ParameterValue(speed_limit, value_type=str),
                                  "drop_topic": PythonExpression(["'" + DROP_GRID_TOPIC + "' if ", drop_on, " else ''"]),
                                  "gates_topic": speed_gates_topic,
                                  "flight_limit": _stairs_number("flight_limit", speed_cfg),
                                  "drop_limit": _stairs_number("drop_limit", speed_cfg), **speed_footprint}],
    )

    # MAPPING: register the stairs the robot walks (trajectory + accumulated clouds -> map_stairs.yaml/png in prior_out_dir)
    stairs_recorder = Node(
        package="elevation_mapping_cupy",
        executable="stairs_prior_recorder.py",
        name="stairs_prior_recorder",
        output="screen",
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration("prior_record"), "'.lower() in ('true','1') and '",
                                                LaunchConfiguration("stairs_record"), "'.lower() in ('true','1')"])),
        parameters=[stairs_yaml, {"use_sim_time": use_sim_time, "out_dir": LaunchConfiguration("prior_out_dir"),
                                  "sensor_height": sensor_height}],
    )

    stairs_reclear = Node(
        package="elevation_mapping_cupy",
        executable="stairs_reclear.py",
        name="stairs_reclear",
        output="screen",
        condition=IfCondition(LaunchConfiguration("stairs")),
        parameters=[stairs_yaml, {"use_sim_time": use_sim_time}],
    )

    # Global memory of the terrain grid on the Nav2 map geometry (merged with /map) for the GLOBAL costmap: the
    # elevation map is a 10 m window, the planner needs what the robot has already judged (2026-10-20).
    terrain_global = Node(
        package="elevation_mapping_cupy",
        executable="terrain_global_node.py",
        name="terrain_global_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("global_grid")),
        parameters=[{"use_sim_time": use_sim_time, "input_topic": "/terrain/local_grid", "map_topic": "/map",
                     "output_topic": "/terrain/global_grid", "mode": "last", "rate_hz": 1.0,
                     "stairs_map": LaunchConfiguration("stairs_map"),
                     "flight_skirt_m": ParameterValue(LaunchConfiguration("flight_skirt"), value_type=float),
                     "flight_skirt_cost": ParameterValue(LaunchConfiguration("flight_skirt_cost"), value_type=int),
                     "flight_skirt_foot": ParameterValue(LaunchConfiguration("flight_skirt_foot"), value_type=float),
                     "merge": LaunchConfiguration("global_merge"), "prior_file": LaunchConfiguration("terrain_prior"),
                     "judge_radius": LaunchConfiguration("judge_radius"),
                     "forget_s": ParameterValue(LaunchConfiguration("terrain_forget_s"), value_type=float),
                     "lethal_forget_s": ParameterValue(LaunchConfiguration("terrain_lethal_forget_s"), value_type=float),
                     # drop memory: stairs.yaml's numbers, then the switch (drop_guard:=false = no drop input, no memory)
                     **drop_memory_params,
                     "drop_topic": PythonExpression(["'" + DROP_GRID_TOPIC + "' if ", drop_on, " else ''"]),
                     "drop_apply": ParameterValue(drop_apply, value_type=bool),
                     "drop_memory_topic": DROP_MEMORY_TOPIC,
                     # obstacles on registered flights: a wall in the global grid (stairs_obstacle:=true only)
                     "flight_obstacle_topic": PythonExpression(["'" + obstacle_topic + "' if ", obstacle_apply, " else ''"])}],
    )

    # LOCALIZATION with a terrain prior: replace Nav2's 2D map with map_terrain.yaml from the prior's folder (SLAM walls +
    # terrain cost, terrain_map_merge.py; built on the fly from map.yaml + the prior if missing) through
    # /map_server/load_map, and keep it there if the orchestrator reloads map.yaml. Nothing runs without terrain_prior.
    terrain_prior = LaunchConfiguration("terrain_prior")
    map_loader = Node(
        package="elevation_mapping_cupy",
        executable="terrain_map_loader.py",
        name="terrain_map_loader",
        output="screen",
        condition=IfCondition(PythonExpression(["'", terrain_prior, "'.strip() != '' and '", LaunchConfiguration("load_nav2_map"),
                                                "'.lower() in ('true', '1')"])),
        parameters=[{"use_sim_time": use_sim_time, "terrain_prior": terrain_prior, "map2d_yaml": LaunchConfiguration("nav2_map2d_yaml"),
                     "load_map_service": LaunchConfiguration("load_map_service")}],
    )

    # MAPPING: record the terrain analysis and save it as the terrain prior (map_terrain_prior.pgm/yaml + npz) that the
    # navigation stack loads through terrain_prior / terrain_global_node (2026-10-21).
    prior_recorder = Node(
        package="elevation_mapping_cupy",
        executable="terrain_prior_recorder.py",
        name="terrain_prior_recorder",
        output="screen",
        condition=IfCondition(LaunchConfiguration("prior_record")),
        parameters=[{"use_sim_time": use_sim_time, "out_dir": LaunchConfiguration("prior_out_dir"),
                     "res": LaunchConfiguration("prior_res"), "judge_radius": LaunchConfiguration("judge_radius")}],
    )

    # The geometry-only grid beside it, for the board's diff and reach probes
    # (what the camera changed is the difference between the two).
    terrain_grid_geom = Node(
        package="elevation_mapping_cupy",
        executable="terrain_grid_node",
        name="terrain_grid_geom",
        output="screen",
        condition=IfCondition(LaunchConfiguration("geom_grid")),
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "layer": "drivability",
                "base_layer": "drivability",
                "output_topic": "/terrain/local_grid_geom",
                "threshold": LaunchConfiguration("grid_threshold"),
                "veto_cost": LaunchConfiguration("veto_cost"),
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_semantics",
                default_value="true",
                description="Run the front camera semantic branch. Set false to bring "
                "up LiDAR-only geometry first.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "body_filter",
                default_value="true",
                description="Drop returns inside the robot's own footprint before "
                "mapping. Needed for bags recorded before navi_lidar v0.6.4; "
                "harmless after, since the polygon is the same.",
            ),
            DeclareLaunchArgument(
                "body_margin",
                default_value="0.0",
                description="Metres added around the footprint box on every side in x and y "
                "(cuts ground too; superseded by leg_ring, kept as an experiment knob).",
            ),
            DeclareLaunchArgument(
                "leg_ring",
                default_value="[0.50, 0.15, 0.0]",
                description="[front, side, back] metres outside the box where a return "
                "standing leg_rise above the cell height the map already holds is dropped "
                "as a leg. Ground, slopes and stair risers measured on approach pass. "
                "Measured 2026-09-28: leg bursts reach 0.25 m ahead, half that sideways, none behind.",
            ),
            DeclareLaunchArgument("global_grid", default_value="true",
                                  description="terrain_global_node: accumulate the terrain grid on the /map geometry -> /terrain/global_grid "
                                              "for Nav2's global costmap (nav2_params_elevation.yaml static_layer.map_topic)."),
            DeclareLaunchArgument("prior_record", default_value="false",
                                  description="MAPPING: run terrain_prior_recorder (accumulates the terrain grid with per-cell vote "
                                              "counters, saves map_terrain_prior.pgm/yaml + terrain_prior.npz to prior_out_dir on "
                                              "shutdown or ~/save)."),
            DeclareLaunchArgument("prior_out_dir", default_value=os.path.expanduser("~/terrain_prior")),
            DeclareLaunchArgument("prior_res", default_value="0.1"),
            DeclareLaunchArgument("judge_radius", default_value="4.0",
                                  description="terrain_global_node / terrain_prior_recorder: believe terrain cells only within this "
                                              "distance (m) of the robot; the outer ring of the 10 m window is sparse grazing-angle "
                                              "LiDAR that reads as non-drivable (dev02 2026-10-21). 0 = whole window."),
            DeclareLaunchArgument("terrain_prior", default_value="",
                                  description="terrain_global_node: map_terrain_prior.yaml (+pgm, mode scale) baked at mapping time "
                                              "(terrain_map_bake.py); the 2D grid the elevation stack plans on: live terrain > prior > /map. "
                                              "Prior cost is capped at 89 (never a wall). Empty = no prior."),
            DeclareLaunchArgument("ceiling_clear", default_value="0.0",
                                  description="elevation_mapping_node (docs/design.md 17.36; needs terrain_prior and the "
                                              "terrain_height.npz beside it): a point more than this [m] above the ground "
                                              "the mapping run recorded under it is overhead structure and is dropped "
                                              "before fusion (a beam over the stairs below, seen from the upper floor). "
                                              "0 = off, the default until checked on the robot; 1.5 in the simulator."),
            DeclareLaunchArgument("load_nav2_map", default_value="true",
                                  description="with terrain_prior: load <prior dir>/map_terrain.yaml into Nav2's map_server "
                                              "(/map_server/load_map) and keep it loaded. false = Nav2 keeps map.yaml."),
            DeclareLaunchArgument("nav2_map2d_yaml", default_value="",
                                  description="the 2D map file to load instead of <prior dir>/map_terrain.yaml."),
            DeclareLaunchArgument("load_map_service", default_value="/map_server/load_map"),
            DeclareLaunchArgument("flight_skirt", default_value="0.0",
                                  description="> 0 (m): terrain_global_node charges a strip this wide beside every registered flight "
                                              "(stairs_map) in the global grid, so plans leave a flight through its ends (cost 89, not a wall)."),
            DeclareLaunchArgument("flight_skirt_cost", default_value="89",
                                  description="cost of the flight_skirt strips in the global grid (1-98; 99 and 100 mean wall and lethal there)."),
            DeclareLaunchArgument("flight_skirt_foot", default_value="1.2",
                                  description="how far the flight_skirt strips run on past the foot line (m). 1.2 keeps the route to a "
                                              "goal beside a flight out of the reach where LaneAlignCritic forbids turning (0.98 m)."),
            DeclareLaunchArgument("global_merge", default_value="override",
                                  description="terrain_global_node: 'override' = a terrain-judged cell replaces the prior /map value "
                                              "(dirty SLAM pgm is cleaned as the robot re-observes it); 'max' = /map lethal is permanent."),
            DeclareLaunchArgument("body_prior", default_value="true",
                                  description="write the standing ground under the body polygon on every pose update: the "
                                              "plane of the body through sensor z - sensor_height, tilted with the body "
                                              "(haechi_terrain/body_prior.py); the lidars never re-measure those cells "
                                              "(2026-10-20, tilt 2026-12-12)."),
            DeclareLaunchArgument("graded_free", default_value="0.6",
                                  description="terrain grid: safety >= this -> cost 0; <= graded_lethal -> 100; linear between "
                                              "(graded_lethal < 0 = old binary cut at grid_threshold)."),
            DeclareLaunchArgument("graded_lethal", default_value="0.2"),
            DeclareLaunchArgument("body_margin_grid", default_value="0.10",
                                  description="terrain grid: cells under the body polygon + this margin (+0.4 m tail) forced free."),
            DeclareLaunchArgument("leg_rise", default_value="0.08",
                                  description="Height above the known cell that marks a ring point as a leg."),
            DeclareLaunchArgument(
                "dedup_voxel",
                default_value="0.02",
                description="One point per voxel of this size after the body cut (0 = off). "
                "Below the map cell it only merges coincident returns of the three lidars; "
                "navi_lidar already voxelises at 0.15 m, so the robot preset turns it off.",
            ),
            DeclareLaunchArgument(
                "samtp_engine",
                default_value=os.path.expanduser("~/samtp/samtp_512_fp16.engine"),
                description="TensorRT engine for SAM-TP. Machine specific, so "
                "it lives outside the repo and is rebuilt per device with "
                "trtexec --onnx=... --fp16.",
            ),
            DeclareLaunchArgument(
                "grid_threshold",
                default_value="0.4",
                description="safety (drivability for local_grid_geom) below this is "
                "lethal in /terrain/local_grid and /terrain/local_grid_geom.",
            ),
            DeclareLaunchArgument(
                "veto_cost",
                default_value="70",
                description="Grid value for a cell the geometry passes and only the "
                "camera fails: a cost the planner may pay, not a wall. -1 = lethal.",
            ),
            DeclareLaunchArgument("stairs", default_value="false",
                                  description="Stair navigation: lift the stairs registered at mapping time (stairs_map / stairs_prior_topic) in "
                                              "/terrain/local_grid, publish /terrain/stairs_grid, run the scan filter (/scan -> /scan_nav)."),
            DeclareLaunchArgument("stairs_prior_topic", default_value="",
                                  description="OccupancyGrid of known flights (>= 50 = stairs), e.g. the sim oracle /terrain/stairs_prior."),
            DeclareLaunchArgument("stairs_cost", default_value=str(stairs_cfg["terrain_grid_node"]["ros__parameters"]["stairs_cost"]),
                                  description="Grid value of a stair cell (0-99); default from config/setups/haechi/stairs.yaml."),
            DeclareLaunchArgument("stairs_map", default_value="",
                                  description="map_stairs.yaml registered at mapping time: published as the stairs prior (stairs:=true)."),
            DeclareLaunchArgument("body_wall", default_value="false",
                                  description="terrain_grid_node: true = a wall that goes on outside the body margin is not "
                                              "forced free with it (docs/design.md 17.28); false (default until checked on "
                                              "the robot) = the whole margin is forced free, as before."),
            DeclareLaunchArgument("stairs_obstacle", default_value="log",
                                  description="Obstacles standing on registered stairs / ramps (docs/design.md 17.27; needs "
                                              "stairs_map). Default log until checked on the robot: true = lethal in "
                                              "/terrain/local_grid and a wall in /terrain/global_grid, log = "
                                              "/terrain/flight_obstacles and the log only, false = off."),
            DeclareLaunchArgument("obstacle_onset_far_s", default_value="",
                                  description="stairs_prior_publisher obstacle_onset_far_s (s). Empty = stairs.yaml."),
            DeclareLaunchArgument("obstacle_tol_min", default_value="",
                                  description="stairs_prior_publisher obstacle_tol_min (m). Empty = stairs.yaml."),
            DeclareLaunchArgument("stairs_record", default_value="true",
                                  description="With prior_record:=true also register the walked stairs (map_stairs.yaml/png in prior_out_dir)."),
            DeclareLaunchArgument("terrain_forget_s", default_value="0.0",
                                  description="terrain_global_node: a live terrain cell not re-seen for this long falls back to the map (0 = keep forever)."),
            DeclareLaunchArgument("terrain_lethal_forget_s", default_value="30.0",
                                  description="terrain_global_node: a global-grid cell judged lethal and not judged lethal again for "
                                              "this long falls back to prior > /map (people beside the robot, 1F bag 2026-12-13); "
                                              "drop-memory cells and registered flights + 1 m are kept, the local costmap is "
                                              "not affected (0 = keep forever)."),
            DeclareLaunchArgument("terrain_speckle_min", default_value="1",
                                  description="terrain_grid_node: lethal clusters smaller than this many cells become cost 70 (1 = off)."),
            DeclareLaunchArgument("drop_guard", default_value="log",
                                  description="Drop edges >= 0.30 m (docs/design.md). Default log until the guard has been "
                                              "checked on the robot (safety review 2026-12-10): true = lethal in /terrain/local_grid (live + "
                                              "memory) and, once confirmed, a wall in /terrain/global_grid; log = computed and "
                                              "published on /terrain/drop_grid, /terrain/drop_memory only, costmaps unchanged; "
                                              "false = off (no 'drop' layer, no drop topics)."),
            DeclareLaunchArgument("speed_limit", default_value="log",
                                  description="Speed limit near registered flights and live drops (docs/design.md 17.5). Default log "
                                              "until checked on the robot: true = terrain_speed_limit sends /speed_limit (0.25-0.30 m/s "
                                              "near flights, drops ahead, sideways/backwards, after a stop, on stale inputs); log = "
                                              "only /terrain/speed_limit_state, the speed untouched; false = no node."),
            DeclareLaunchArgument("flight_limit", default_value="",
                                  description="terrain_speed_limit flight_limit (m/s). Empty = stairs.yaml."),
            DeclareLaunchArgument("drop_limit", default_value="",
                                  description="terrain_speed_limit drop_limit (m/s). Empty = stairs.yaml."),
            DeclareLaunchArgument("scan_in", default_value="/scan"),
            DeclareLaunchArgument("scan_out", default_value="/scan_nav"),
            DeclareLaunchArgument("audit", default_value="false",
                                  description="Publish the extra terrain layers the driven-ground audit reads."),
            DeclareLaunchArgument("geom_grid", default_value="true",
                                  description="Also publish the geometry-only grid on /terrain/local_grid_geom."),
            DeclareLaunchArgument("map_length", default_value="10.0", description="Map side in metres."),
            DeclareLaunchArgument("terrain_fps", default_value="10.0", description="Terrain publisher rate."),
            DeclareLaunchArgument("samtp_max_rate", default_value="4.0", description="SAM-TP inference rate cap."),
            camera_tf,
            semantic_node,
            elevation_mapping_node,
            terrain_grid,
            stairs_scan_filter,
            stairs_reclear,
            stairs_prior_publisher,
            terrain_speed_limit,
            stairs_recorder,
            terrain_global,
            map_loader,
            prior_recorder,
            terrain_grid_geom,
            *drop_checks,
        ]
    )
