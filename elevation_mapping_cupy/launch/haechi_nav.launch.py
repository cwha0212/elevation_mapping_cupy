"""haechi on the robot: elevation + SAM-TP + terrain grids for Nav2's local costmap.

    ros2 launch elevation_mapping_cupy haechi_nav.launch.py
    ros2 launch elevation_mapping_cupy haechi_nav.launch.py lite:=true

Normally NAVI's mode orchestrator starts and stops this launch (robot profile
`elevation:` section in navi_lidar); run it by hand only for debugging. The
global map is NAVI's map_server.
navi_lidar >= v0.6.4 cuts the exact footprint polygon out of the merged cloud
at merge time, so the box cut here is off. Legs in mid-stride reach past the
polygon (measured: the cell under the robot went lethal in 2.2% of frames,
almost all while walking); the mapper's leg ring handles that by dropping
ring points that stand above the cell height it already holds, which keeps
ground, slopes and stair risers. The dedup is off because navi_lidar
already voxelises at 0.15 m.

The measured configuration (10 m map at 0.05, terrain at 10 Hz, SAM-TP at
4 Hz) is the default. lite:=true is the fallback for a loaded board: an 8 m
map and SAM-TP at 2 Hz. Nav2 only ever reads the 5 x 5 m window either way.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    share_dir = get_package_share_directory("elevation_mapping_cupy")
    lite = LaunchConfiguration("lite")
    lite_on = PythonExpression(["'", lite, "'.lower() in ('true', '1')"])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="true only when replaying a bag with --clock (the robot runs on wall time)."),
        DeclareLaunchArgument("stairs", default_value="false",
                              description="NAVIGATION: stair segments of stairs_map lifted in the terrain grid + /scan_nav "
                                          "(Nav2 must then read /scan_nav: nav2_params_elevation stairs variant)."),
        DeclareLaunchArgument("stairs_map", default_value="",
                              description="NAVIGATION: map_stairs.yaml written at mapping time next to the map "
                                          "(prior_record:=true registers the walked stairs)."),
        DeclareLaunchArgument("terrain_speckle_min", default_value="1",
                              description="terrain_grid_node: lethal clusters smaller than this many cells become cost 70 (1 = off)."),
        DeclareLaunchArgument("body_wall", default_value="false",
                              description="true = a wall that goes on outside the body margin is not forced free with it "
                                          "(default false until checked on the robot)."),
        DeclareLaunchArgument("stairs_obstacle", default_value="log",
                              description="obstacles standing on registered stairs / ramps (default log until checked on the robot): "
                                          "true = lethal in the terrain grids, log = /terrain/flight_obstacles only, false = off."),
        # Drop guard (2026-12-10, docs/design.md), passed through to haechi.launch.py: NAVI runs this file.
        DeclareLaunchArgument("drop_guard", default_value="log",
                              description="drop edges >= 0.30 m (default log until checked on the robot): true = lethal in the terrain grids, log = diagnostics only "
                                          "(/terrain/drop_grid, /terrain/drop_memory), false = off."),
        # Crossing levels (docs/design.md 17), passed through to haechi.launch.py with its defaults.
        DeclareLaunchArgument("speed_limit", default_value="log",
                              description="speed limit near registered flights and live drops (default log until checked on the robot): "
                                          "true = /speed_limit, log = /terrain/speed_limit_state only, false = no node."),
        DeclareLaunchArgument("flight_skirt", default_value="0.0",
                              description="> 0 (m): the global grid charges a strip this wide beside every registered flight."),
        DeclareLaunchArgument("flight_skirt_cost", default_value="89",
                              description="cost of the flight_skirt strips (1-98)."),
        DeclareLaunchArgument("flight_skirt_foot", default_value="1.2",
                              description="how far the flight_skirt strips run on past the foot line (m)."),
        DeclareLaunchArgument("terrain_lethal_forget_s", default_value="30.0",
                              description="global grid: a cell judged lethal and not judged lethal again for this long falls back "
                                          "to prior > /map (marks left by people). 0 = keep forever (the behaviour before 2026-12)."),
        DeclareLaunchArgument("lite", default_value="false",
                              description="8 m map and SAM-TP at 2 Hz for a loaded board."),
        DeclareLaunchArgument("use_semantics", default_value="true"),
        DeclareLaunchArgument("body_filter", default_value="false"),
        DeclareLaunchArgument("leg_ring", default_value="[0.50, 0.15, 0.0]"),
        DeclareLaunchArgument("samtp_engine",
                              default_value=os.path.expanduser("~/samtp/samtp_512_fp16.engine")),
        DeclareLaunchArgument("grid_threshold", default_value="0.4"),
        DeclareLaunchArgument("veto_cost", default_value="70"),
        DeclareLaunchArgument("geom_grid", default_value="true"),
        DeclareLaunchArgument("audit", default_value="false",
                              description="publish the whole terrain chain (elevation, variance, slope, step, roughness, stairlike, "
                                          "drivability, safety) on elevation_map_terrain for inspection / videos."),
        # Passed through to haechi.launch.py (it used to be a fixed "3.0" in the
        # include below, so terrain_fps:=... here was silently ignored). 10 Hz
        # since v0.2.5; see CHANGELOG v0.2.4/v0.2.5 for the measurements.
        DeclareLaunchArgument("terrain_fps", default_value="10.0",
                              description="Terrain grid publish rate (Hz)."),
        # Terrain prior (2026-10-21): MAPPING records it into the NAVI map folder, LOCALIZATION loads it.
        DeclareLaunchArgument("prior_record", default_value="false",
                              description="MAPPING: terrain_prior_recorder -> prior_out_dir/map_terrain_prior.* (+ map_terrain.* "
                                          "once map.yaml is there). Use ~/map_folder/<map>/<submap> as prior_out_dir."),
        DeclareLaunchArgument("prior_out_dir", default_value=os.path.expanduser("~/terrain_prior")),
        DeclareLaunchArgument("ceiling_clear", default_value="0.0",
                              description="LOCALIZATION: drop points more than this [m] above the recorded ground "
                                          "(overhead structure seen from a higher level, design 17.36). 0 = off."),
        DeclareLaunchArgument("terrain_prior", default_value="",
                              description="LOCALIZATION: map_terrain_prior.yaml of the loaded map for terrain_global_node "
                                          "(live terrain > prior > /map) and, with load_nav2_map, Nav2's /map becomes the "
                                          "folder's map_terrain.yaml. Empty = none."),
        DeclareLaunchArgument("judge_radius", default_value="4.0",
                              description="terrain memory/prior: believe cells only within this distance (m) of the robot."),
        DeclareLaunchArgument("load_nav2_map", default_value="true",
                              description="with terrain_prior: replace Nav2's 2D map (/map_server/load_map) by map_terrain.yaml."),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share_dir, "launch", "haechi.launch.py")),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "stairs": LaunchConfiguration("stairs"),
                "stairs_map": LaunchConfiguration("stairs_map"),
                "stairs_obstacle": LaunchConfiguration("stairs_obstacle"),
                "body_wall": LaunchConfiguration("body_wall"),
                "terrain_speckle_min": LaunchConfiguration("terrain_speckle_min"),
                "drop_guard": LaunchConfiguration("drop_guard"),
                "speed_limit": LaunchConfiguration("speed_limit"),
                "flight_skirt": LaunchConfiguration("flight_skirt"),
                "flight_skirt_cost": LaunchConfiguration("flight_skirt_cost"),
                "flight_skirt_foot": LaunchConfiguration("flight_skirt_foot"),
                "terrain_lethal_forget_s": LaunchConfiguration("terrain_lethal_forget_s"),
                "use_semantics": LaunchConfiguration("use_semantics"),
                "body_filter": LaunchConfiguration("body_filter"),
                "leg_ring": LaunchConfiguration("leg_ring"),
                "dedup_voxel": "0.0",
                "samtp_engine": LaunchConfiguration("samtp_engine"),
                "grid_threshold": LaunchConfiguration("grid_threshold"),
                "veto_cost": LaunchConfiguration("veto_cost"),
                "geom_grid": LaunchConfiguration("geom_grid"),
                "audit": LaunchConfiguration("audit"),
                "map_length": PythonExpression(["'8.0' if ", lite_on, " else '10.0'"]),
                "terrain_fps": LaunchConfiguration("terrain_fps"),
                "prior_record": LaunchConfiguration("prior_record"),
                "prior_out_dir": LaunchConfiguration("prior_out_dir"),
                "terrain_prior": LaunchConfiguration("terrain_prior"),
                "ceiling_clear": LaunchConfiguration("ceiling_clear"),
                "load_nav2_map": LaunchConfiguration("load_nav2_map"),
                "judge_radius": LaunchConfiguration("judge_radius"),
                "samtp_max_rate": PythonExpression(["'2.0' if ", lite_on, " else '4.0'"]),
            }.items(),
        ),
    ])
