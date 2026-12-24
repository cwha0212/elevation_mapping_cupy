# elevation_mapping_cupy (haechi fork)

GPU elevation mapping and terrain judgement for the haechi quadruped. The map feeds Nav2's
local costmap as an occupancy grid and adds terrain cost to the global one; the 2D map itself
stays NAVI's.

| | |
|---|---|
| Version | `CHANGELOG.md` is the record: dev `v0.3.2`, `chang_feature` = `[Unreleased]` |
| ROS | ROS 2 Humble, CuPy on the GPU |
| Started by | NAVI mode orchestrator, from the haechi robot profile |
| Status | `[Unreleased]` is **not cleared for the real robot** (safety review R1, `CHANGELOG.md`) |

## Packages

- `elevation_mapping_cupy`: the mapper (`elevation_mapping_node.py`), the SAM-TP camera node
  (`samtp_node.py`), the terrain plugin chain, `terrain_grid_node` (C++) and the `haechi_terrain`
  Python package (stairs registration, map merge, drop memory, speed rules).
- `elevation_map_msgs`: `ChannelInfo`, the channel list a semantic image carries.
- `samtp/`: SAM-TP model assets — fetch script, checksums and engine build. The files themselves
  are a GitHub Release.

## What it publishes

| Topic | From | Read by |
|---|---|---|
| `/terrain/local_grid` | `terrain_grid_node` | Nav2 local costmap (`terrain_layer`); NAVI heartbeat |
| `/terrain/global_grid` | `terrain_global_node` | Nav2 global costmap (`static_layer`) |
| `/terrain/stairs_grid`, `/scan_nav`, `/terrain/on_stairs` | stairs chain (`stairs:=true`) | Nav2 global costmap and collision monitor read `/scan_nav` |
| `/terrain/flight_gates` | `stairs_prior_publisher` | navi_nav2 `LaneAlignCritic`, `LevelRoutePlanner` (both on in `nav2_params_elevation.yaml`) |
| `/terrain/drop_grid`, `/terrain/drop_memory` | drop guard | diagnostics; applied to the grids only with `drop_guard:=true` |
| `/terrain/flight_obstacles` | `stairs_prior_publisher` | diagnostics; applied only with `stairs_obstacle:=true` |
| `/terrain/speed_limit_state`, `/speed_limit` | `terrain_speed_limit` | `/speed_limit` only with `speed_limit:=true` |

Grid values in `/terrain/local_grid`: a graded cost from 0 (free, safety ≥ 0.6) to 100 (lethal,
safety ≤ 0.2), -1 unknown. A cell only the camera fails is capped at 70, a small lethal cluster
becomes 70 (`terrain_speckle_min`), and a registered stair cell is 8 with `stairs:=true`.

## Install

Model assets, once per board:

```bash
bash samtp/fetch_assets.sh
```

Dependencies, from the workspace root:

```bash
rosdep install --from-paths src/elevation_mapping_cupy --ignore-src -r -y
```

Build:

```bash
colcon build --packages-select elevation_map_msgs elevation_mapping_cupy --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The full board procedure (GPU Python wheels, TensorRT engine, pitfalls) is in `HAECHI_BOARD.md`.

## Run

NAVI starts and stops this package itself. The haechi robot profile
(`navi_lidar/config/profile/haechi.yaml`, `elevation:` section) names `haechi_nav.launch.py` and
its per-mode arguments. NAVI's mode orchestrator launches it with every localization and mapping
mode and shuts it down with SIGINT, so the prior and stairs recorders save into the map folder.
`navi_lidar nav2.launch.py` picks `nav2_params_elevation.yaml` from the same profile. If the grid
stops, the orchestrator reports it and cancels Nav2 goals.

By hand, for debugging, with NAVI lidar and localization already up:

```bash
ros2 launch elevation_mapping_cupy haechi_nav.launch.py
```

Bag replay:

```bash
ros2 launch elevation_mapping_cupy haechi.launch.py
```

```bash
ros2 launch elevation_mapping_cupy haechi.launch.py audit:=true
```

`audit:=true` publishes the extra terrain layers the driven-ground audit reads.

## Launch arguments

Arguments of `haechi_nav.launch.py`, the launch the robot uses. `haechi.launch.py` has more
(`ros2 launch elevation_mapping_cupy haechi.launch.py --show-args`). The wrapper fixes three of
them, whatever is passed: `dedup_voxel` 0.0, `map_length` 10.0 (8.0 with `lite`) and
`samtp_max_rate` 4.0 (2.0 with `lite`). Its `body_filter` default is `false` (`haechi.launch.py`:
`true`), because navi_lidar already cuts the body. The haechi profile passes `true`, as a second cut
with the same polygon.

Mode:

| Argument | Default | Meaning |
|---|---|---|
| `terrain_prior` | `""` | Localization: `map_terrain_prior.yaml` of the loaded map. Also switches on `terrain_map_loader`, which loads the folder's `map_terrain.yaml` into Nav2. After a clean save NAVI has removed that yaml: the path then only names the folder, and `terrain_global_node` runs without a prior. |
| `load_nav2_map` | `true` | With `terrain_prior`: replace Nav2's 2D map by `map_terrain.yaml`. |
| `stairs` | `false` | Lift the registered flights in the terrain grid and publish `/scan_nav`. Nav2 must then read `/scan_nav`. |
| `stairs_map` | `""` | Localization: `map_stairs.yaml` written at mapping time. |
| `prior_record` | `false` | Mapping: record the terrain prior, the ground heights and the walked stairs into `prior_out_dir`. |
| `prior_out_dir` | `~/terrain_prior` | The map folder, `<map_base>/<map>/<submap>`. |
| `use_semantics` | `true` | SAM-TP camera branch. The haechi profile turns it off in both modes (localization since 2026-12-24). |
| `lite` | `false` | 8 m map and SAM-TP at 2 Hz for a loaded board. |
| `use_sim_time` | `false` | `true` only for a bag replayed with `--clock`. |

Rules added in `[Unreleased]`. The launch default of each one is off, or log-only. The haechi profile
turns the first six on for localization (`elevation.localization_params`: `drop_guard`,
`stairs_obstacle`, `speed_limit` and `body_wall` `true`, `flight_skirt` 0.6, `ceiling_clear` 1.5; the
owner's decision of 2026-12-24, `docs/design.md` 18.23). Since the same day it passes the rest of the
configuration driven in the simulator as well (18.25): `terrain_forget_s` 30, `body_margin_grid`
0.30, `body_filter` on, `use_semantics` and `geom_grid` off, and the simulator's Nav2 inflation
values. None has been checked on the robot. Mapping keeps the launch defaults. What each value
means and how to tune it: NAVI `navi_lidar/docs/haechi_terrain_tuning.md`.
The three mode switches take `true`, `log` or `false`; any other value counts as `true`
(`drop_guard` and `speed_limit` warn, `stairs_obstacle` does not).

| Argument | Default | `true` / value | Design |
|---|---|---|---|
| `drop_guard` | `log` | Edges that drop 0.30 m or more become lethal in both grids. `log` publishes diagnostics only, `false` is the previous code path. | 3–16 |
| `stairs_obstacle` | `log` | Obstacles standing on a registered flight become lethal. `log` publishes `/terrain/flight_obstacles` only. | 17.27 |
| `obstacle_onset_far_s`, `obstacle_tol_min` | `""` | `stairs_obstacle`: how long [s] a cell beyond 2.5 m must keep reading as an obstacle, and a floor [m] under the height that counts as one. Empty = `stairs.yaml` (1.0, 0.0). | 17.33 |
| `speed_limit` | `log` | Sends `/speed_limit` (0.25–0.30 m/s) near flights and live drops. `log` publishes the state only, `false` starts no node. The node does not release the limit when it stops: after a `true` run Nav2 keeps the last one until it restarts. | 17.5 |
| `flight_limit`, `drop_limit` | `""` | `speed_limit`: the limit [m/s] near registered flights, and towards a live drop. Empty = `stairs.yaml` (0.30, 0.25). A limit at or below the robot's command floor has no effect. | 17.5 |
| `body_wall` | `false` | A wall that continues outside the body margin is not forced free with it, at the front and the sides. The band behind the body is always forced free. | 17.28 |
| `body_margin_grid` | `0.10` | Terrain grid: cells within this distance [m] of the body are forced free. Behind the body the band is this plus 0.40 m, walls included; NAVI also cuts ±45° behind out of the scan, so nothing in that band is seen. The haechi profile passes 0.30. | 17.28, 18.25 |
| `ceiling_clear` | `0.0` | Localization: drop points more than this [m] above the recorded ground. Needs `terrain_prior` and the `terrain_height.npz` in its folder. 0 = off. | 17.36 |
| `flight_skirt` | `0.0` | Width [m] of a cost strip beside every registered flight in the global grid. 0 = off. | 16.4 |
| `flight_skirt_cost` | `89` | Cost of that strip (1–98). | |
| `flight_skirt_foot` | `1.2` | How far the strip runs past the foot line [m]. No effect while `flight_skirt` is 0. | 17.21 |
| `terrain_lethal_forget_s` | `30.0` | Global grid: a lethal cell not judged lethal again for this long falls back to the map. **On by default**; 0 = keep forever (the behaviour before). | 17.19 |
| `terrain_forget_s` | `0.0` | Global grid: any judged cell, free ones too, not judged again for this long [s] falls back to the map, including the cells beside registered flights that `terrain_lethal_forget_s` keeps. 0 = keep forever. The haechi profile passes 30. | 17.19, 18.25 |

"Design" is the section of `docs/design.md`.

Tuning: `terrain_speckle_min` (1 = off; the profile sets 4), `judge_radius` 4.0, `grid_threshold`
0.4, `veto_cost` 70, `terrain_fps` 10.0, `geom_grid`, `audit`, `body_filter`, `leg_ring`,
`samtp_engine`.

## Map folder

What a mapping run with `prior_record:=true` leaves next to NAVI's `map.pcd`, `map.pgm`, `map.yaml`:

| File | Use |
|---|---|
| `map_terrain.yaml`, `map_terrain.png` | The 2D map Nav2 plans on: SLAM walls merged with terrain cost and stair lanes. |
| `map_stairs.yaml`, `map_stairs.png` | Registered stairs and ramps (flights). The png is for checking. |
| `terrain_height.npz` | Ground heights per 0.1 m cell. Read by the `map_terrain` merge and by `ceiling_clear`. |
| `map_terrain_prior.yaml/.pgm`, `terrain_prior.npz`, `mapping_path.npz`, `stairs_record.npz`, `stairs_fit.log` | Intermediate. NAVI removes them after a clean save. |

Maps made before a rule existed keep working without it: no `terrain_height.npz` means the
height rules of the merge and `ceiling_clear` do nothing; ramps and gentle ramps are registered
only when the map is made again.

## Configuration

`elevation_mapping_cupy/config/setups/haechi/`:

| File | Holds |
|---|---|
| `haechi.yaml` | Frames, topics, publishers. |
| `plugin_config.yaml` | Slope, step, roughness, drivability, semantic safety, `drop_filter`. |
| `stairs.yaml` | Stairs record / fit / raster, map merge, drop guard, flight obstacles, speed limit. |

Shared mapper defaults: `config/core/core_param.yaml`.

## Tests

Pure-Python and CuPy unit tests, with the workspace sourced:

```bash
cd elevation_mapping_cupy && python3 -m unittest discover -s tests
```

`test_drop_filter.py` needs CuPy and a GPU and is skipped without them. Run on a
`ROS_DOMAIN_ID` of its own, not on the robot's network.

## Documents

| File | Content |
|---|---|
| `CHANGELOG.md` | Changes per version, paired versions of NAVI and navi_nav2. |
| `HAECHI_BOARD.md` | Board install and run procedure. |
| `docs/design.md` | Design and test record of the drop guard (1–16), crossing levels (17) and the commit review (18). |
| `docs/reports/`, `docs/research_notes/` | Survey of drop, stairs and ramp handling. |

## Paired repositories

| Repository | Part |
|---|---|
| NAVI | Starts this package (`navi_interface` mode orchestrator) and names its arguments (`navi_lidar` profile). Saves and cleans the map folder. |
| navi_nav2 | `nav2_params_elevation.yaml` reads the grids. `LaneAlignCritic` and `LevelRoutePlanner` read the flight gates. |

## Branches

As in the NAVI repos: work on `chang_feature`, integrate into `dev` (`Dev vX.Y.Z — … 반영` merge
commits), release from `main`. `HAECHI_BOARD.md` installs `chang_feature` on the board; while
`[Unreleased]` is not cleared for the real robot, pulling it there is a deployment decision.
