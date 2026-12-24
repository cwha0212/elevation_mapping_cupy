# Case description and the project's own measurements (not web research)

Source: the project's own code, design notes (`docs/design.md` sections 16 to 16.4, `docs/nav2_descent_stall_brief.md`, removed 2026-12-22: same content as design 16.4) and
Isaac Sim closed-loop runs of 2026-12-10 and 2026-12-11. Cite this file as "project measurements, 2026-12". Everything
here was measured in simulation unless it says "real". The names below are internal: never put them in a web query.

## The robot and its stack

- Quadruped with a long body. Navigation footprint (base_link): x -0.79..+0.82 m, y +-0.31 m = 1.61 x 0.62 m.
- Sensors: one front hemispherical lidar (RoboSense Airy) + two Livox Mid-360, merged into one cloud; merged-cloud origin
  0.74 m above the ground. One front RGB camera (terrain semantics). No downward-looking depth camera.
- **About 1 m around the robot is a lidar blind zone: the elevation map is empty there** (below the body a "body prior"
  is written, the ring outside it is unobserved). This was the root cause of most design changes in the drop guard.
- **Lidar mounting** (from the robot profile; the simulator rig uses the same mounting; the coverage figures are computed
  from the mounting values, not measured on a real cloud):
  - the two Mid-360 sit side by side at the lidar origin (0.74 m high), one facing left and one right, each tilted about
    33 deg outward (sensor +z = [0, +-0.55, 0.83]). Their lowest ray is therefore about 40 deg below horizontal to their
    own side -> nearest side ground about 0.85-0.9 m from the sensor = about 0.65-0.75 m beyond the side edge of the body;
    fore and aft their lowest ray stays about 6 deg below horizontal (ground only from about 7 m), diagonally backward
    about 29 deg (ground from about 1.3 m).
  - the RoboSense Airy sits near the front of the body (0.71 m ahead of the lidar origin, 0.53 m above the ground), dome
    axis pointing forward and 30 deg DOWN. Its hemisphere covers the ground ahead and beside the FRONT part of the body
    from close by (ground cells with x > 0.4 m in the lidar frame), nothing beside the rear two thirds of the body and
    nothing behind the robot.
  - so the unobserved ground is: a band about 0.7 m wide beside the rear two thirds of the body, and a wedge straight
    behind the robot. Descending backward (as some commercial robots do) would walk into the unobserved wedge.
- **The front RGB camera** (calibration in the launch file; geometry below is computed from it, not measured): 1280x720,
  fx 632 / fy 634 px -> about 91 x 59 deg field of view, 15 Hz in simulation; 0.68 m ahead of the lidar origin and about
  0.72 m above the ground; optical axis pitched 3.3 deg UP. Lowest ray 27.4 deg below horizontal -> the nearest ground it
  sees is about 1.4 m ahead of the camera = about 1.0 m ahead of the front edge of the footprint. It therefore does NOT
  cover the lidar blind zone, and it sees nothing beside or behind the robot. A traversability network already runs on
  it (512 px, FP16 TensorRT, ~21 ms, capped at 4 Hz); its per-pixel "untraversable" score is projected onto the elevation
  map cells inside the camera cone, so an image-to-map path exists.
- **Owner statement (2026-12-11): RGB vision may be used if it is needed.** It is an allowed means, not a requirement.
- Jetson Orin NX, ROS 2 Humble. Nav2: NavFn (A*, replanned at 3 Hz), MPPI controller with the real footprint, a "stairs"
  behaviour tree without BackUp, Collision Monitor fed by a 2D scan. Global inflation 1.0 m / local 0.5 m in stairs mode.
- GPU elevation map (0.05 m cells, 10 Hz) -> terrain cost grid -> local costmap and, merged with the 2D SLAM map, the
  global costmap (static layer, 1 Hz full grid).
- Mapping run: the robot is walked through the site; 2D SLAM map + 3D point map are saved. Stairs and ramps are
  "registered" offline from the trajectory the robot WALKED (candidate = walked slope > 0.20 (11.3 deg) for >= 0.6 m, then
  a step model or a plane is fitted: axis, two ends, width). At run time a registered flight is a passable lane.

## What is already built (all in the terrain package, uncommitted; default off or log-only)

1. **Drop guard** (negative obstacles): an edge whose far side is >= 0.30 m lower (or shadowed, with an upper bound below
   the edge) becomes a lethal band in the local costmap; after 5 confirming frames within 2 s it is remembered and becomes
   a wall in the global grid; drops farther than 2 m are a cost (89), not a wall. Default is `log` (real robot never ran
   it in apply mode). Fail-safe: stale map -> everything outside the footprint lethal.
2. **Faster global updates** (window updates at 5 Hz): drop cell -> global grid latency median 1.32 -> 0.75 s, CPU
   unchanged. Did not fix the stalls.
3. **Flight routing rule ("skirt")**: from each registered flight, strips beside the flight in the GLOBAL grid at cost 89
   (not lethal) + edge-clearance cost inside, so that global plans enter and leave a flight through its two ends.

## Measured results

- Guard off: 19 falls in 24 runs. Guard on: 0 falls in the last ~100 runs. One fall earlier (guard on or off alike):
  CLIMBING a 0.9 m wide open-sided stair registered from the trajectory only (lane +-0.8 m, real +-0.45 m): the open side
  next to a climbing robot is inside the blind zone, so only the registered width protects there.
- Floor false positives: far floor returns 0.3-0.6 m too low while the body rocks (4-7 deg attitude error) -> flat floor
  remembered as a drop (up to 10 m2). Fixed for evidence beyond 2.5 m by a ray-consistency check (5 % of before).
- **Stalls** (no fall, goal not reached): 14 of 23 tasks at first. Chain of causes, each measured:
  1. the global plan (NavFn, point robot) goes straight across the open side of the stairs/ramp or over the platform
     edge, because those cells are free in the global grid until the drop is seen from within 2 m;
  2. the robot follows it, turns toward the goal while on the flight (yaw 10-31 deg) and its footprint touches the local
     lethal band; in a 0.90 m corridor between two bands the 0.62 m body sweeps 0.89 m at 10 deg yaw;
  3. MPPI: current pose in collision -> all 2000 trajectories collide at step 0 -> "Optimizer fail to compute path" ->
     follow_path aborts; no motion can leave the band -> permanent stall. (A separate Nav2 work stream is on this:
     retry flag fix and failure tolerance turned 3 round-trip tasks into successes; side descents still need an
     "allow motion away from the band when the start pose touches it" change.)
  4. Smac Hybrid-A* with the footprint: 0 of 23 reached ("Starting point in lethal space" 18 times; worst plan 2.6 s).
- **Flight routing rule results**: stalled open-stair side descents 3/3 reached; then 6/6 and, on 9 new random terrains,
  all 10 reachable tasks reached, 0 falls. Limits found:
  - a registered LONG ramp (17 deg, 2.8 m) with the goal beside its upper part: 25 of 37 plans still crossed the strip
    (NavFn pays 231 per strip cell against 50 per free cell, so a strip only blocks when it is wider than ~0.28 x the
    detour, and never when the goal lies inside the strip). It was reached only because the local band held the robot.
  - **platform edges** are not flights: nothing in the global grid marks them before they are seen live.
  - unregistered gentle ramps (10 and 11 deg, below the 11.3 deg candidate threshold): every plan left over the side;
    the robot stepped off where the side was 0.06 m and 0.16 m high (below the 0.30 m guard threshold; no fall).
- **When a real ramp ends up unregistered**: (1) not walked during mapping; (2) walked slope <= 11.3 deg or stretch
  < 0.6 m. In 39 real/sim registration logs every WALKED sloped face was registered in some form. Lowering the candidate
  threshold to 0.15 (8.5 deg) merged two real stair flights across a short landing into one flight 3.95 m wide (true
  2.20 and 3.00 m), which marks wall area beside the narrower flight as passable: rejected by the owner.
- Width errors of registered flights: tens of centimetres (trajectory-only flights +-0.8 m around the walked line).
- Real-robot observations so far (not closed-loop): SLAM draws walls on ramps; one board had a faulty IMU axis and
  produced maps tilted 11.6 deg; pose-graph z jumps on a slope spread lethal terrain; drop guard never run in apply mode
  on hardware. Conditions set before enabling it: map stamp skew < 0.5 s on the Orin, no flat-floor detections in a
  log-mode run, a heartbeat/staleness check on the Nav2 side, no start-up or relocalization within 1 m of a drop.

## Decisions already taken by the owner (a recommendation that conflicts must say so)

- The terrain prior is never lethal (cap 89) and never replaces the 2D SLAM map; lethal cells come only from live
  detection. No side walls drawn on ramps. No pull toward the centre of a flight.
- "Record the edges seen during mapping as a prior" was rejected: it needs the edge to be seen from close by, and its
  result depends on stair shape and size. The owner wants the existing stairs/ramp registration reused instead.
- Lowering the stairs candidate slope threshold globally was rejected (merges flights, see above).
- Scope of the team's own code: the terrain package. The Nav2 fork and the robot bring-up belong to other work streams
  (changes there can be recommended, not assumed). Hardware changes (extra sensors) are possible; that they are costly is the coordinator's assumption, not an owner
  statement.
- Commands to hardware need the owner's approval; the real robot has not yet walked with the guard applied.

## Open problems to map the research onto

P1. Residual fall paths: open side while CLIMBING (blind zone), start-up next to a drop, drops inside a registered lane,
    over-wide registered widths.
P2. Permanent stall once the footprint touches a lethal band (no escape motion).
P3. The global planner has no notion of floor level: it routes over platform edges and across the open sides of stairs
    and ramps until the drop is seen live; a non-lethal strip cannot block long detours.
P4. Unregistered structures: not walked, or gentle ramps (3-11 deg).
P5. Platform edges and other drops that are not part of any flight: nothing known before live detection.
P6. Perception: ~1 m blind zone around the robot, open stair sides only visible from on the flight, confirmation takes
    1-2 s at 0.5-1.0 m/s.
P7. The long body must enter narrow stairs (1.2 m) aligned within ~10 deg; no dedicated approach/alignment step exists.
P8. Nothing verified on the real robot or on a real map yet (registration is ground truth in the harness, the 2D map
    is empty, localization is ground truth).

## Ranking criteria (set by the coordinator; the owner stated only the repository scope and the wish to reuse the existing registration)

1. Safety first: a fall is worse than a stall; a stall is worse than a detour.
2. Prefer measures that reuse what exists (registration, drop guard) and stay inside the terrain package; then Nav2
   configuration; then Nav2 code changes or backports; then hardware.
3. Must run on Jetson Orin NX with ROS 2 Humble.
4. Each recommendation should say what it does NOT cover and how to verify it with a short test (a few cases, not long
   batches).
