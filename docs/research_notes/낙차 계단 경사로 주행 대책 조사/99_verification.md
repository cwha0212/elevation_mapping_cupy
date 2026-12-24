# Coordinator's spot checks (2026-12-11)

Claims that drive the priorities were checked directly, in two ways: (A) by reading the project's own Nav2 checkout
(a fork of Nav2 Humble, package version 1.1.19; read only, nothing run), and (B) by opening three source pages.
Where this file and a research note differ, this file is right for THIS project. Cite it as "checked in the project's
Nav2 source" or "checked against the source page".

## A. Checked in the project's Nav2 source (Humble 1.1.19 fork)

| Claim in the notes | Result | Where |
|---|---|---|
| NavFn cell cost = 50 + 0.8 x cost; only cost >= 253 blocks | CONFIRMED. `COST_NEUTRAL 50`, `COST_FACTOR 0.8`; `if (v < COST_OBS_ROS(253)) v = 50 + 0.8*v`. A grid value 89 -> cost 226 -> NavFn 230 against 50 for free space: each strip cell costs 3.6 free cells extra. | `nav2_navfn_planner` `navfn.hpp` 51-66, `navfn.cpp` 258-264 |
| Static layer: only OccupancyGrid 100 becomes lethal (254); 99 -> 251, 89 -> 226 | CONFIRMED (`value >= lethal_threshold_ -> LETHAL_OBSTACLE`, otherwise `value / lethal_threshold_ * 254`; trinary off). | `static_layer.cpp` 263-278 |
| Static layer has `footprint_clearing_enabled` (default false) and `subscribe_to_updates` | CONFIRMED. | `static_layer.cpp` 132-136 |
| Costmap filters exist in Humble: Keepout, Speed, Binary | CONFIRMED: all three are in the checkout. None is configured in the project's Nav2 parameter file today. | `plugins/costmap_filters/` |
| A Keepout mask value 100 becomes cost 254 (a hard cell), values below are linear | CONFIRMED: the mask goes through `Costmap2D(OccupancyGrid)`: `round(data * 254 / 100)`; the filter writes it where it is greater than the existing cost. So a mask can carry BOTH hard cells (100) and weighted cells (1-99) on whichever costmap the filter is added to (it can be added to the global costmap only). | `costmap_2d.cpp` 62-90, `keepout_filter.cpp` 312-320 |
| Keepout `override_lethal_cost` (lets a robot already inside a keepout zone plan its way out) is not in Humble | CONFIRMED: no such parameter in the checkout. | `keepout_filter.cpp` |
| Speed filter reads only the cell under the robot | CONFIRMED (`worldToMask(..., mask_pose.x, mask_pose.y, ...)`). | `speed_filter.cpp` 199 |
| MPPI: when every sample collides it throws "Optimizer fail to compute path" as `std::runtime_error` in upstream Humble | CONFIRMED for upstream (the fork's base commit). NOTE: the project's working tree already changes this to `nav2_core::PlannerException` (uncommitted work of the Nav2 work stream), so `failure_tolerance` now applies there. | `optimizer.cpp` 177 (base), 180 (working tree) |
| Humble MPPI has no `near_collision_cost` | CONFIRMED: not present in any critic. Critics present: constraint, cost, goal, goal_angle, obstacles, path_align, path_align_legacy, path_angle, path_follow, prefer_forward, twirling, velocity_deadband. | `nav2_mppi_controller/src/critics/` |
| Collision Monitor in Humble accepts only `scan`, `pointcloud`, `range` sources (no polygon source, no costmap source) | CONFIRMED. | `collision_monitor_node.cpp` 333-352 |
| BackUp / DriveOnHeading / Spin have no `disable_collision_checks` in Humble and check the CURRENT pose first, so they refuse to move when the footprint is already in collision | CONFIRMED: the look-ahead loop starts at zero displacement (the current pose) and returns "Collision Ahead" on the first colliding pose. | `drive_on_heading.hpp` 192-222, `spin.cpp` |
| `simulate_ahead_time: 0.0` disables that check in Humble | CONFIRMED BY CODE READING ONLY (not run): the loop count is `cycle_frequency * simulate_ahead_time`, so zero means no pose is checked at all. This removes ALL collision checking of that behaviour, not only the start pose. | `drive_on_heading.hpp` 201-205 |
| Rotation Shim exists in Humble; `rotate_to_heading_once` does not | CONFIRMED (parameters: angular_dist_threshold, angular_disengage_threshold, forward_sampling_distance, rotate_to_heading_angular_vel, max_angular_accel, simulate_ahead_time, primary_controller, rotate_to_goal_heading, closed_loop). | `nav2_rotation_shim_controller.cpp` |
| Smac: "Starting point in lethal space" has no tolerance | CONFIRMED that the throw exists as a plain check. | `nav2_smac_planner/src/a_star.cpp` 219 |
| `nav2_route` (Route Server) is available on Humble | CONFIRMED, and stronger than the notes: the package is IN the project's fork and is already BUILT in the project's install space; the Humble apt package `ros-humble-nav2-route` 1.1.20 also exists (not installed). Edge scorers present: costmap, distance, dynamic_edges, goal_orientation, penalty, semantic, start_pose_orientation, time. Route operations present: adjust_speed_limit, collision_monitor, rerouting_service, time_marker, trigger_event. | `nav2_route/` |
| Route behaviour-tree nodes on Humble | `ComputeRoute` and `ComputeAndTrackRoute` BT nodes ARE in the fork; `ConcatenatePaths` is NOT (the official route behaviour tree cannot be used unchanged). | `nav2_behavior_tree/plugins/action/` |

Not checked in source: Jazzy/Kilted/Lyrical claims, pull-request numbers, maintainer statements.

## B. Checked against the source page

- **Korean stair rule**: law.go.kr, 건축물의 피난ㆍ방화구조 등의 기준에 관한 규칙 제15조(계단의 설치기준), version in force
  2026-10-06 (국토교통부령 제1631호). 제1항 제1호: "높이가 3미터를 넘는 계단에는 높이 3미터이내마다 유효너비 120센티미터
  이상의 계단참을 설치할 것". 제1항 제2호: "높이가 1미터를 넘는 계단 및 계단참의 양옆에는 난간(벽 또는 이에 대치되는 것을
  포함한다)을 설치할 것". So the mirror-based numbers in the standards note are right for these two items: a stair up to
  1 m high may have open sides with no railing.
  https://www.law.go.kr/LSW/lsLinkProc.do?lsNm=건축물의+피난ㆍ방화구조+등의+기준에+관한+규칙&joNo=001500&mode=2
- **Spot GraphNav** (dev.bostondynamics.com, Spot 5.2.0 docs and proto reference): the map-structure page says "The robot
  may only travel along edges while using GraphNav". `Edge.Annotations` has `stairs` (StairData), `direction_constraint`,
  `require_alignment` ("If true, the robot must be aligned with the edge in yaw before traversing it"), and
  `max_corridor_distance`; `StairData` has `staircase_with_landings`, `descent_preference`, `traversal_y_offset`. Caveat
  found: the final leg from the destination waypoint to an offset goal is a straight line off the edges
  (`NavigateToAnchorRequest`), so "edges only" holds for the waypoint-to-waypoint path. The enum values
  (NO_TURN / FORWARD / REVERSE; PREFER_REVERSE / ALWAYS_REVERSE) were seen in summaries only.
- **Depth benchmark** arXiv 2610.27199 (abstract page only): "Which Depth Estimator for Jetson AGX Orin? A 2026 Benchmark
  of Monocular and Stereo Methods", submitted 2026-10-19, single author. Abstract: stereo "far more accurate" (ESS 0.70 %
  AbsRel in 8.6 ms, libSGM 0.73 % in 25 ms); best monocular models 12 % with the true focal length, 3.8-4.0 % only with
  an oracle per-image scale; monocular models scatter 17-46 % of edge points against 2-9 % for learned stereo. The device
  is the AGX Orin (not the Orin NX of this robot). The TensorRT version is not in the abstract. It is a single-author
  preprint: treat it as one data point.

## C. Facts about this robot established while checking (from the robot profile and launch files)

- Lidar mounting and the computed ground coverage, and the front camera geometry, are in `00_case_measurements.md`.
  They are computed from mounting values, not measured on a real point cloud: a one-frame coverage plot from a real
  bag would settle them.
- The project's Nav2 parameter file uses no costmap filter, no Route Server and no Rotation Shim today; the Collision
  Monitor has one `scan` source with a footprint-approach polygon and a stop polygon.

## D. Checks made after the report was written (2026-12-11, by the coordinator)

Project Nav2 checkout (read only), same fork and working tree as section A:

- CONFIRMED: `nav2_controller/src/controller_server.cpp` declares `speed_limit_topic` (default `speed_limit`), subscribes
  to `nav2_msgs/msg/SpeedLimit` and calls `setSpeedLimit(msg->speed_limit, msg->percentage)` on every controller.
  The MPPI controller forwards it to `Optimizer::setSpeedLimit`, which scales `vx_max`, `vx_min`, `vy` (and `wz`).
- CONFIRMED: `Optimizer::reset()` sets `settings_.constraints = settings_.base_constraints`, and `fallback(true)` calls
  `reset()` on every failed optimisation (also the parameter post-callback). A speed limit received earlier is
  therefore dropped after a failed cycle, in the project's modified working tree as well: it must be re-published.
- CONFIRMED: the Collision Monitor `pointcloud` source keeps only points with base-frame height between `min_height`
  (default 0.05) and `max_height` (default 0.5).
- CONFIRMED: no `sources_names` in the fork's collision monitor: a source cannot be limited to one polygon, so a new
  source acts on the approach polygon and on the stop polygon alike.
- Project parameter file (`nav2_params_elevation.yaml`): `vx_max` 0.6, `vx_min` -0.35, `vy_max` 0.7, `wz_max` 0.8,
  `failure_tolerance` 0.3; Collision Monitor polygons `FootprintApproach` (approach, `time_before_collision` 1.5) and
  `PolygonStop` (stop), one source `scan`; behaviour server `simulate_ahead_time` 2.0.
- NOT FOUND (limited search: py, yaml, cpp, xml files of the robot bring-up repository): any publisher of
  `speed_limit` / `SpeedLimit`.
- Coordinator arithmetic (deceleration 1.5 m/s^2 assumed, the value the project's own parameter comment uses):
  stopping distance = v * delay + v^2 / 3. Forward 0.6 m/s: 0.72 m at 1 s delay, 1.32 m at 2 s. Sideways 0.7 m/s:
  0.86 m at 1 s, which is more than the computed unobserved band beside the body (about 0.7 m).

Source pages:

- CONFIRMED (abstract): arXiv 2611.13769, a standard Nav2 stack driven by a metric monocular depth model "collides in
  63% of 120 episodes" in a simulated indoor benchmark.
- PARTLY CONFIRMED: arXiv 2608.25366 (quadruped multi-floor exploration). The abstract names a staircase centre
  alignment strategy. The with/without comparison is in the full text and was read through a summarising tool, not
  verbatim: 20 trials per configuration, one catastrophic fall in 20 without alignment on one staircase, no fall
  reported with alignment. The robot size and the way it fell are not confirmed.

Correction of attribution: the ranking criteria in `00_case_measurements.md` (fall worse than stall worse than detour;
terrain package, then Nav2 configuration, then Nav2 code, then hardware) were set by the coordinator. The owner stated
only the repository scope and the wish to reuse the existing stairs/ramp registration. "Hardware last" is an
assumption of the report, not an owner decision. The report and the case file were corrected accordingly.
