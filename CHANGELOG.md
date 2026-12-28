# Changelog

haechi 포크(elevation_mapping_cupy)의 주요 변경사항을 기록한다. 형식은
[Keep a Changelog](https://keepachangelog.com/), 버전은 [SemVer](https://semver.org/)를
따른다. 브랜치 흐름은 NAVI 모노레포와 같다: 작업은 `chang_feature`, 통합은 `dev`
(`Dev vX.Y.Z — … 반영` 머지 커밋), 릴리스는 `main`. 상류(leggedrobotics)의 이력은
`original-ros2`/`ros2` 브랜치에 남아 있다.

## [Unreleased]

다른 값을 쓰는 곳이 없는 스위치 10개를 지웠다. 켠 쪽 동작만 남겼으므로 기본 동작은 그대로다.

### Changed

- **`docs/design.md` 18.26** (2026-12-28): dev 만으로 달린 1F 확인 주행(7개 도착, 464.8 s)과, 오른쪽 위 계단을 내려갈 때의
  멈칫거림 · 제어기 계산 실패 경고의 원인 분석. 위층에서는 계단 동쪽 구조물이 flight 위 장애물로 표시되고(17.36), 그 팽창이
  차로 줄에 닿아 계획기가 그 계단의 게이트 경로를 만들지 못한다. 고치지 않았다.
- **`docs/design.md` 18.27** (2026-12-28): 실제 1F bag 재생 1회로 본 같은 계단. 위층에서 다가갈 때 그 표시는 나오지 않았고
  계획기는 게이트 경로(`g2:down`)를 만들었다. 18.26 의 현상은 지금으로서는 시뮬에서만 확인됐다. 계단을 올라온 직후의
  넓은 표시(589칸, 약 32 s)는 로봇을 따라 올라온 사람이었다.

### Removed

- **켠 쪽으로만 쓰이던 스위치 10개** (2026-12-28). 런치 · 설정 · 하니스 어디에도 다른 값을 준 곳이 없었다. 지운 뒤에는 늘 켠 쪽으로 돈다.
  - `haechi.launch.py` 인자 `body_prior`(몸 아래 칸에 선 바닥 높이를 쓴다) · `global_merge`(다시 본 칸은 지형 판정이 2D 지도를
    대신한다. `max` 방식과 그 분기를 지웠다) · `stairs_record`(`prior_record` 이면 계단도 등록한다). 지운 인자를 명령줄에 적어도
    에러 없이 무시된다.
  - 노드 파라미터 `terrain_map_loader` 의 `watch`, `terrain_prior_recorder` 의 `save_on_shutdown` · `merge_map`,
    `stairs_prior_recorder` 의 `save_on_shutdown` · `run_fit`, `stairs_scan_filter` 의 `enabled` · `defer_on_stairs`.
    `stairs.yaml` 의 `run_fit` · `defer_on_stairs` 줄도 지웠다.
  - 시험: `test_drop_guard` 의 전역 격자 조각 시험이 `max` 방식을 더는 돌지 않는다.
  - 남긴 것과 이유는 NAVI `navi_lidar/docs/haechi_terrain_tuning.md` 3장(`prior_record` · `global_grid` · `load_nav2_map` ·
    `audit` · `lite` · `ramps` · `gentle_pass` · `step_whole_cell`).

### 짝 변경 (navi_nav2 포크, 이 저장소 밖)

- 실험용 파라미터 `level_route.side_walls_only`(18.16 ~ 18.18 에서 쓴 값), `nav2_mppi_controller` 의 제어 틱 계측 로그,
  `LaneAlignCritic.footprint_guard` 파라미터를 지웠다(2026-12-28).

## [v0.4.0] - 2026-12-24

`Dev v0.4.0` — **낙차 가드 · 등록 계단 위의 장애물 · 한 목표로 층 건너기 · 경사로 등록.** 새 규칙은 실기 확인 전이라 런치 기본이 `log`(계산과
진단 토픽만) 또는 꺼짐이다. haechi 에서는 NAVI 로봇 프로파일이 localization 에서 아래 표의 위 여섯을 켠다(소유자 결정
2026-12-24, 아래 주의). 설계와 시험 기록은 `docs/design.md`: 낙차 가드 1–16장(16장이 3–9장보다 우선), 층 건너기 17장, 커밋
검토 18장.

| 런치 인자 (`haechi_nav.launch.py`) | 기본 | 뜻 | 설계 |
|---|---|---|---|
| `drop_guard` | `log` | `true`: 0.30 m 이상 낙차 모서리를 두 지형 격자에 넣는다. `log`: 진단 토픽만. `false`: v0.3.2 와 같은 경로 | 16 |
| `stairs_obstacle` | `log` | `true`: 등록 flight 위의 장애물을 lethal 로. `log`: `/terrain/flight_obstacles` 와 로그만. `false`: 끔 | 17.27 |
| `speed_limit` | `log` | `true`: `/speed_limit` 발행. `log`: `/terrain/speed_limit_state` 만. `false`: 노드 없음 | 17.5 |
| `body_wall` | `false` | 몸 둘레 여유 밖으로 이어지는 벽은 지우지 않는다 | 17.28 |
| `ceiling_clear` | `0.0` | 기록된 지면보다 이만큼[m] 넘게 높은 점을 버린다. 0 = 끔 | 17.36 |
| `flight_skirt` | `0.0` | 전역 격자에서 flight 옆 비용 띠의 폭[m]. 0 = 끔 | 16.4 |
| `flight_skirt_foot` | `1.2` | 그 띠가 발치 선 앞으로 이어지는 길이[m]. `flight_skirt` 가 0 이면 영향 없음 | 17.21 |
| `terrain_lethal_forget_s` | `30.0` | 전역 격자의 lethal 을 잊는 시간[s]. **기본 켜짐**, 0 = 이전 동작 | 17.19 |

세 모드 스위치는 `true` · `log` · `false` 가 아닌 값을 `true` 로 본다. `drop_guard` 와 `speed_limit` 은 그때 경고를 남기고
`stairs_obstacle` 은 남기지 않는다.

**스위치를 건드리지 않아도 v0.3.2 와 달라지는 것** (상세는 Changed · Fixed): 전역 격자 lethal 30 s 잊기, GridMap stamp 의 뜻,
몸 아래 평면, 궤적으로 등록된 flight 의 폭(±0.41 m, 이미 있는 지도에도), `map_terrain` 병합 규칙, 지도 로더 경합 수정. 경사로
등록(`ramps: true`)과 높이 기록은 다시 매핑할 때 적용된다.

### 짝 버전

- **navi_nav2 Dev V2.2.0**: flight 경로 계획기 `nav2_level_route_planner`, MPPI `LaneAlignCritic` · footprint 게이트 · 탈출
  (`nav2_params_elevation.yaml` 에서 2026-12-24 부터 켬), 명령 · 감속 하한(yaml 은 끔, haechi 프로파일이 넣음).
  이 저장소가 내는 `/terrain/flight_gates` · `/speed_limit` 을 읽는다. 그쪽 변경은 아래 "짝 변경".
- **NAVI Dev v2.4.0**(navi_lidar v0.10.0 · navi_interface v1.3.1): haechi 의 명령 하한(0.2 m/s · 0.4 rad/s)과 후진 한도 -0.2 를 Nav2 yaml 이 아니라 `navi_lidar` 로봇
  프로파일 `elevation.command_floor` 가 넣는다(`docs/design.md` 18.11). elevation 쪽 코드는 그대로다. 이 저장소가 새로 쓰는
  `terrain_height.npz` 는 NAVI 의 mapping discard 목록에 넣었다(NAVI v2.4.0 Fixed). 그 수정이 없는 NAVI 에서는 폐기한
  지도 폴더에 이 파일이 남는다. 2026-12-24 부터 프로파일 `elevation.localization_params` 가 `haechi_nav.launch.py` 의 새 인자
  여섯(아래 Added)을 넘긴다. 이 저장소가 그 전 버전이면 그 가운데 넷(`flight_limit` · `drop_limit` · `obstacle_onset_far_s` ·
  `obstacle_tol_min`)을 에러 없이 버리고 `stairs.yaml` 의 값을 쓴다(지금은 같은 값). `terrain_forget_s` · `body_margin_grid` 는
  `haechi.launch.py` 가 전부터 선언해 그대로 닿는다.

### 주의

- **실제 로봇 사용 불가 (안전 검토 R1, 2026-12-22, `docs/design.md` 18.9).** 계단 근처에서 로봇 뒤쪽이 내려가는 계단인 채로
  아래층 목표를 받으면, 시험한 네 구성(기본, 후진 -0.1, LaneAlign 만, 전부 켬) 모두에서 꼭대기 모서리를 뒤끝이 넘거나 계단을
  뒤로 내려가거나 도착하지 못했다(Isaac Sim, 각 1회). 설정으로 막을 방법이 없다. **운영 제한**: 아래층 목표는 로봇이 위층
  평지에서 계단 꼭대기와 2 m 이상 떨어져 있을 때만 준다(2 m 는 추정). 이 브랜치를 보드나 로봇에 올리는 것은 배포로 다룬다.
  2026-12-24 에 haechi 기본을 "전부 켬"으로 바꾼 뒤에도 이 항목과 운영 제한은 그대로다.
- **haechi 는 새 규칙을 기본으로 켠다 (소유자 결정 2026-12-24, `docs/design.md` 18.23).** NAVI 프로파일 `haechi.yaml` 의
  `elevation.localization_params` 가 `drop_guard` · `stairs_obstacle` · `speed_limit` · `body_wall` 을 켜고 `flight_skirt` 0.6,
  `ceiling_clear` 1.5 를 넘기고, navi_nav2 `nav2_params_elevation.yaml` 이 계단 계획기 · `LaneAlignCritic` · footprint 게이트 ·
  탈출을 켠다. 런치 기본값(`log` · 끔)은 바꾸지 않았고 mapping 모드는 런치 기본 그대로다. 그 전까지는 "실기에서 확인한 뒤
  켠다"였다. 켠 값은 Isaac Sim 에서 달린 구성 그대로이고 실기 주행 기록은 없다.
- **haechi 의 나머지 값도 시뮬에서 달린 값으로 맞췄다 (사용자 결정 2026-12-24, `docs/design.md` 18.25).** 18.23 때는 스위치
  밖의 값 몇이 시뮬과 달랐다. 같은 날 NAVI 프로파일이 그것도 시뮬의 값으로 넘기게 했다: `terrain_forget_s` 0 → 30 s,
  `body_margin_grid` 0.10 → 0.30 m, `body_filter` 켬, `use_semantics` · `geom_grid` 끔, Nav2 팽창 local 0.9 → 0.5 m · global
  0.55 → 1.5 m · scaling 6.0 → 3.0, 도착 방향 맞춤(0.25 rad). 이 저장소의 런치 기본값은 그대로다. 값의 뜻과 조정법은 NAVI
  `navi_lidar/docs/haechi_terrain_tuning.md`.
- **그 변경의 안전 검토(2026-12-24)는 `배포 불가` 다 (18.25).** `terrain_grid_node` `clearBody` 는 몸 뒤끝에서 `body_margin` +
  `body_tail`(0.40 m) 안을 벽이어도 늘 빈 칸으로 만든다(`body_wall` 은 앞 · 옆 여유에서만 벽을 남긴다). `body_margin_grid`
  0.30 m 로 그 띠가 0.50 → 0.70 m 가 됐고, NAVI 는 스캔에서 정후방 ±45°를 잘라낸다. 그 띠 안의 벽 · 사람은 지형 격자에도
  스캔 정지에도 보이지 않는 채로 로봇이 뒤로 0.2 m/s 까지 걷는다. 아래 "고치지 않은 것" ①의 사용자 판단(뒤쪽 지도를 믿고
  후진)은 띠가 0.50 m 일 때의 것이다. 원인(`clearBody` 가 몸 뒤에서는 이어진 벽도 지우는 것)은 나중에 없애기로 했다(사용자
  결정 2026-12-24). 그때까지 알려진 사각으로 남고 판정도 그대로다.
- **후진 한도는 -0.2 로 둔다 (사용자 결정, `docs/design.md` 18.10).** 후진 -0.1 주행의 미도착은 후진이 필요해서가 아니라 한도
  -0.1 이 하한 0.2 와 맞지 않아 명령이 0 이 된 것이다. 후진 한도 -0.3 을 시험했으나 꼭대기에서 몸 뒤끝이 모서리를 0.23 m
  넘었다(-0.2 는 0.05 m, 후진 없음은 넘지 않음).
- **실기 검증 전**: 아래 규칙의 수치는 Isaac Sim 과 1F bag 지도에서 얻은 것이다. 낙차 가드 · 계단 위 장애물 · 속도 제한은 그래서
  런치 기본이 `log` 다(haechi 프로파일은 위 항목대로 켠다).
- **코드 리뷰에서 확인하고 고치지 않은 것 (2026-12-22, `docs/design.md` 18.12).** 이 저장소의 중요 항목 둘은 `drop_guard:=true`
  의 fail-safe 다: ① 낙차 검출이 멈췄을 때 몸 뒤 약 0.45 m 의 미지 칸이 lethal 이 되지 않는다(`clearBody` 가 먼저 덮는다),
  ② TF 가 오다가 끊기면 GridMap stamp 가 멈추지 않아 입력 정체 fail-safe 가 걸리지 않는다. 런치 기본 `log` 에서는 둘 다
  격자를 바꾸지 않는다. haechi 프로파일이 `drop_guard:=true` 로 켜므로(2026-12-24) haechi 에서는 둘 다 해당한다. 사용자
  판단(18.12): ①은 그대로 둔다(뒤쪽은 이미 지도에 있는 곳이라 그 지도를 믿고 후진), ②는 해당 조건이 생기지 않는다고
  본다(TF 는 SLAM 이 계속 낸다). 나머지와 navi_nav2 쪽 항목은 18.12 의 표.

### Added

- **`haechi_nav.launch.py` 가 넘기는 인자 여섯** (2026-12-24, 18.25): `terrain_forget_s`(기본 0.0), `body_margin_grid`(0.10),
  `flight_limit` · `drop_limit` · `obstacle_onset_far_s` · `obstacle_tol_min`(기본 빈 글 = `stairs.yaml` 의 값 0.30 · 0.25 ·
  1.0 · 0.0). 앞의 둘은 `haechi.launch.py` 만 선언해 이 런치의 `--show-args` 에 없었다(값은 내려갔다: ROS 2 Humble 은 위
  런치가 선언하지 않은 인자도 포함된 런치에 전한다). 뒤의 넷은 `stairs.yaml` 에서만 바꿀 수 있었고, 이 이름으로 준 값은 에러 없이
  버려졌다. 기본값에서는 전과 같은 동작이다. NAVI 프로파일 `elevation.localization_params` 가 이 이름으로 넘긴다.

#### 낙차 가드 (`drop_guard:=log|true|false`, 기본 `log`)

0.30 m 이상 떨어지는 모서리(플랫폼 가장자리, 옆이 트인 계단의 측면)를 찾는다. `true` 에서는 `/terrain/local_grid` 에 lethal 로,
확정되면 `/terrain/global_grid` 에 벽(100)으로 넣는다. `log` 는 계산과 진단 토픽(`/terrain/drop_grid`, `/terrain/drop_memory`)만
내고 두 격자에 낙차를 넣지 않는다. 단 `log` 에서도 낙차 메모리가 확정한 칸은 전역 격자의 lethal 잊기에서 빠진다(17.19).

- `plugins/drop_filter.py` (레이어 `drop`): 로봇이 선 면(±0.25 m)의 가장자리에서 8방향으로 걸어, 최근에 본 낮은 셀이나 그림자
  셀의 upper bound 로 0.30 m 이상 낙차를 증명하고 띠(안쪽 0.05 m, 바깥 0.40 m)를 쓴다. 평탄하게 다시 본 셀은 0.0(해제 증거).
  `drivability` 에는 섞지 않는다.
  - 센서에서 2.5 m 이상 떨어진 증거는 광선 검사를 거친다(`ray_clearance` 0.15, `ray_min_range` 2.5): 센서에서 그 셀까지의 광선
    경로에 측정된 지면이 솟아 있으면 버린다. 계단 발치에서 몸이 흔들릴 때 평평한 바닥이 4~10 m² 씩 낙하로 기억되던 문제(16.3).
  - `reach_height` 1.0 외 `reach_*` (16.4): 로봇 지면이 경사로 이어지는 면(경사로, 그 위 플랫폼)의 가장자리도 본다. 로봇 높이가
    아닌 가장자리는 센서 2.5 m 안에서만, 테두리 셀만 띠로 쓴다. `reach_height: 0.0` 이면 끔.
- `terrain_grid_node` `applyDrop`(clearBody · speckle 뒤): Nav2 footprint 안은 절대 lethal 로 만들지 않고, 그 바깥 0.04 m 링은
  최근 5프레임 안에 lethal 이었던 셀만 유지한다. 등록 계단 lane(`/terrain/stairs_lane`) 안의 drop 은 무시한다. fail-safe:
  drop 레이어 없음(unknown lethal), 지도 입력 정체(`drop_input_timeout` 1 s, footprint 밖 전부 lethal), TF 없음(전부 적용).
- `haechi_terrain/drop_memory.py` + `terrain_global_node`: 2 s 안 5표로 확정, 평탄 재관측 5표로 해제, z 점프 뒤 10 s 확정 보류,
  과거 stamp 무시(확정 셀 유지). 확정 셀만 전역 격자의 100 이 되고 crop 이 로컬로 되돌아온다.
  - `drop_far_cost` 89, `drop_judge_radius` 4.0 → 2.0 (`stairs.yaml`; 노드의 기본값은 4.0 그대로, 16.4): 로봇 2 m 밖의 live drop 은 전역 격자에서 벽이 아니라 비용이다(로컬은
    그대로 lethal). 등록 안 된 경사로를 위에서 내려갈 수 있다.
- `stairs_prior_publisher` `lane_topic` / `lane_margin` / `lane_inset` / `lane_traj_half`, `stairs_raster.flight_footprints`: flight
  전폭에서 0.05 m 안쪽(trajectory-only flight 는 걸은 선 ±0.41 m 이하), 발치 쪽 1.0 m.
- 설정: `stairs.yaml` `terrain_grid_node.drop_*`, `terrain_global_node` 섹션, `plugin_config.yaml` `drop_filter`.
- 시험: `tests/test_drop_filter.py`(GPU), `tests/test_drop_guard.py`.

#### 등록 계단 · 경사로 위의 장애물 (`stairs_obstacle:=log|true|false`, 기본 `log`, 17.27)

등록 구간 안은 지금까지 무엇이 놓여 있어도 비용 8(통과 가능)이었다(`terrain_grid_node` 가 등록 칸을 무조건 덮어쓰고,
`stairs_scan_filter` 가 그 위의 빔을 지운다). 계단 지도(`stairs_map`)가 없으면 꺼진다.

- `haechi_terrain/flight_obstacles.py`: live 높이(`/elevation_mapping_node/elevation_map_raw` 의 `elevation` 층)가 등록된 면보다
  허용값(계단: 한 단 높이 + 0.12 m, 경사로: 기울기 × 0.15 m + 0.12 m)을 넘으면 장애물. 4칸 이상 덩어리만, 2칸 넓혀서 표시한다.
  안 보이는 동안 30 s 기억하고, 로봇 2.5 m 안에서는 2 s, 그 밖에서는 8 s 연속으로 허용값 안으로 측정되면 지운다.
- `stairs_prior_publisher` `obstacle_*`: 표시를 `/terrain/flight_obstacles`(100/0)로 낸다. `true` 에서는 계단 prior 의 그 칸을
  30 으로 바꾸고, `terrain_grid_node` 는 prior 값 20~49 를 lethal 로, `terrain_global_node`(`flight_obstacle_topic`)는 벽(100)으로
  넣는다. `log` 는 표시 토픽과 로그만 내고 격자는 그대로다.
- 먼 칸 재확인 (`obstacle_onset_far_s` 1.0 s, 17.33): 로봇에서 `obstacle_clear_range`(2.5 m)보다 먼 칸은 첫 초과 뒤 1.0 s 지나
  다시 허용값을 넘어야 표시한다(그 사이 clear 읽기가 없을 것). 2.5 m 안과 이미 표시된 칸은 바로 표시한다. `0.0` 이면 끔. 지도가
  느려 재확인 update 가 없었던 경우에는 늦은 두 번째 초과로도 확정한다. 장애물 없는 먼 flight(3.4~5.7 m)에 40~115칸 표시가
  0.6~26 s 생기던 것(몸이 기울 때의 먼 점): 표시가 생긴 주행 98주행 중 10 → 85주행 중 2(시뮬). 남은 2건은 로봇 꼬리 아래의
  가까운 표시로 원인 미확정이다.
- 몸 아래 칸 제외 (`body_polygon` · `body_frame` · `obstacle_body_margin` 0.10 m, 17.35): 몸 아래의 live 높이는 측정이 아니라
  `elevation_mapping_node` 가 써 넣은 몸 평면이다. 몸 다각형(+여유) 안은 읽지 않고, 몸이 떠난 칸도 높이가 바뀔 때까지 읽지
  않는다. `haechi.launch.py` 가 지형 격자 노드와 같은 다각형을 넘긴다. 다각형이 없으면 읽는다(시작 로그 "NO body_polygon").
  30° 계단 꼭대기에서 몸이 8.5~10° 숙여지면 그 평면이 코 아래 디딤면보다 0.31~0.44 m 높아 로봇 자신의 발밑이 장애물이 되던
  것(1F 지도, `true` 에서 5분 정지). 고친 뒤 몸 아래 표시가 있는 메시지 0/1463.
- `obstacle_tol_min`(기본 0.0 = 끔): 모든 flight 의 허용값 하한. 켜면 경사로로 등록된 낮은 계단의 여유가 늘지만 실제 경사로 위의
  낮은 물체를 못 본다(안전 검토로 기본 끔).
- `obstacle_hold_s` 는 0 보다 커야 한다. 음수 · NaN 파라미터는 시작 때 거부한다. 여유 · 허용값 계열은 inf 도 거부하고,
  시간 · 거리 계열(`obstacle_hold_s` · `obstacle_clear_s` · `obstacle_clear_range` · `obstacle_clear_far_s`)은 inf 를 받는다.
- 감지 하한은 허용값이다(계단에서 약 0.26~0.30 m 미만의 물건은 못 본다). 시뮬(Isaac `fto201` · `fto202` · `fto208`)에서만 확인했다.
- 시험: `tests/test_flight_obstacles.py`, `tests/test_global_lethal_forget.py`(17건 가운데 전역 격자의 flight 장애물 4건).

#### 층 건너기 (17장)

- **속도 제한** (`speed_limit:=log|true|false`, 기본 `log`, 17.5): `terrain_speed_limit` 노드와 `haechi_terrain/speed_rules.py`.
  flight 구역과 그 끝 1 m 0.30, 진행 방향 1.5 m 안의 낙차 0.25, 옆걸음 · 후진 0.30, 5 s 정지 뒤 출발 2 s 0.30, 낙차 입력 끊김 0.30,
  TF 끊김 0.25 m/s. `true` 만 `/speed_limit` 을 내고 `log` 는 `/terrain/speed_limit_state` 만 낸다. `tests/test_speed_rules.py`.
  노드는 끝날 때 제한을 풀지 않는다: `true` 로 돌린 뒤에는 마지막 제한이 Nav2 에 남고(MPPI 가 마지막 값을 유지한다), Nav2 를
  다시 띄우거나 `true` 노드가 다시 발행해야 바뀐다.
- **층 지도는 넣었다가 지웠다** (2026-12-23, 18.22): 이 브랜치의 앞선 커밋에 있던 `haechi_terrain/levels.py`,
  `terrain_global_node` 의 `/terrain/level_map` 발행, 파라미터 `level_topic` · `level_source_topic` · `level_max_cells`,
  `tests/test_levels.py` 가 없어졌다. 읽던 것이 Nav2 `LevelRoutePlanner` 의 층 판단뿐이었고 그 판단을 지웠다. GridMap 층을
  읽는 `gridmap_layer` 는 `haechi_terrain/gridmap.py` 로 옮겼다(`stairs_obstacle` 이 쓴다, `tests/test_gridmap.py`).
  새 파일이라 symlink 설치에서도 패키지를 다시 빌드해야 install 에 생긴다. `stairs_obstacle` 이 `false` 가 아니면
  `stairs_prior_publisher` 가 뜰 때 이 모듈을 읽는다.
  `/terrain/global_grid/reset` 은 live 지형과 낙차 기억만 지운다(`tests/test_global_reset.py`). `stairs_obstacle` 이 꺼져
  있으면 `elevation_map_raw` 를 구독하는 노드가 없어 매퍼가 그 토픽을 내지 않는다.
- **flight 게이트** (`haechi_terrain/gates.py`, `stairs_prior_publisher` → `/terrain/flight_gates`, 17.6.2). `tests/test_gates.py`.
  - ㄱ자 계단참의 안쪽 끝 대기 거리 (17.32): 같은 계단참을 낀 두 flight 의 축이 45° 이상 벌어져 있고 두 통로 선의 교점이 양
    끝에서 1.0 m 이상 떨어져 있으면 `stage_inner`(0.10 m) 대신 교점까지의 거리(최대 `stage_distance` 1.6 m)를 쓴다. 직선으로
    이어진 flight, ㄷ자(U턴), 둔덕 꼭대기는 0.10 m 그대로다. 0.10 m 일 때 다음 flight 로 대각선으로 들어가 계단참에서 앞뒤로
    망설이던 것(시뮬 `cxn402` 왕복 160 → 335 s; 고친 뒤 166 s).
- **flight 옆 띠** (`flight_skirt`, 기본 0 = 꺼짐; `terrain_global_node` `flight_skirt_m` / `flight_skirt_cost`,
  `stairs_raster.flight_skirt`, 16.4): 등록된 flight 옆에 비용 89 띠와 flight 안 가장자리 여유 비용(몸통이 가장자리에서 0.10 m
  안으로 들어갈 때만)을 전역 격자에만 넣어, 전역 경로가 flight 를 양 끝으로 축을 따라 드나들게 한다. Isaac 6건(좁은 · 넓은 · 궤적
  등록 계단 하강, 등록 경사로 하강, 경사로 · 좁은 계단 왕복) 모두 도달, 낙하 0, 각 1회. 미등록 경사로 · 실제 지도는 미확인.
  - `flight_skirt_foot`(기본 1.2; 예전 동작은 0.5, 17.21 · 17.22): 띠가 발치 선 앞으로 이어지는 길이[m]. 1.2 면 옆 목표로 가는
    전역 경로가 발치에서 1.2 m 직진한 뒤 꺾여, `LaneAlignCritic` 이 회전을 막는 구역(끝에서 0.98 m) 밖에서 돈다. Isaac 기존 8과제
    각 1회: 발치 1 m 안 옆걸음 8.2 → 0.1 m, 비뚤어진 몸이 flight 구역에 걸친 시간 13.7 → 0 s, 8/8 통과. 새 랜덤 지형 12개 21과제
    각 1회: 19/21 통과, 낙하 0; 실패 2건은 0.5 로 돌려도 같은 모습이라 이 값과 무관하다.
- **완만한 경사로 2차 등록** (`stairs_fit` `gentle_pass: true`, `haechi_terrain/gentle.py`, 17.8): 다시 매핑할 때만 적용된다.
  `tests/test_stairs_fit_gentle.py`.

#### 몸 둘레 벽 (`body_wall:=true|false`, 기본 `false`, 17.28)

- `terrain_grid_node` `body_wall_cells` / `body_wall_stairs`: 몸 둘레 여유(`body_margin_grid`)를 비울 때, 앞 · 옆 여유 안의 lethal
  덩어리가 여유 밖으로 8칸 이상 이어지면 벽으로 보고 남긴다. 이전에는 로봇이 벽에 다가가면 코앞의 벽 칸을 스스로 지웠고(시뮬
  여유 0.3 m: 0.78 m 면을 지우고 184 s 동안 밀었다), 지워진 칸은 전역 격자에서 `/map` 벽까지 낮췄다. footprint 자체 · 뒤쪽 여유 ·
  꼬리, 등록 계단 칸 0.30 m 안의 여유는 이전처럼 비운다. 실기 여유는 0.10 m(2칸)라 영향이 작다.

#### 머리 위 구조물 (`ceiling_clear`, 기본 0.0 = 끔, 17.36)

- `haechi_terrain/ceiling.py`, `elevation_mapping_node` `ground_prior` · `ceiling_clear` · `ceiling_reach` 0.2 m · `ceiling_own` 0.5 m:
  매핑 때 기록된 지면(`terrain_height.npz` 의 `hi_min`, 주변 0.2 m 최고값)보다 `ceiling_clear` 넘게 높고, 로봇이 선 높이(센서 z −
  0.74 m)보다 0.5 m 넘게 높은 점을 높이 지도에 넣기 전에 버린다. 기록이 없는 칸의 점은 그대로 둔다. 높이 지도의 점 필터가 센서
  기준(+1.2 m)이라 위층에서 계단을 내려다보면 계단 위 1.7~3.4 m 의 구조물이 계단 칸의 높이가 되어 `flight_obstacles` 가 통로를
  막았다(오른쪽 계단 꼭대기: 392칸 중 142칸 초과, 83칸이 지면 + 1.5 m 위 → 고친 뒤 0칸). 하니스 `nav_live.sh` 는 1.5 m 로 켠다. `tests/test_ceiling.py`.

#### 매핑 높이 기록 (`terrain_height.npz`, 17.26 · 17.35)

- `terrain_prior_recorder` 가 0.1 m 칸마다 높이를 `<map>/terrain_height.npz` 로 저장한다(키 `x0, y0, res` 와 아래 층들, float16, NaN = 미측정). 이전에는
  `terrain_prior.npz` 의 `elevation` 이 전부 NaN 이었다(지형 토픽에 그 층이 없었다). `terrain_prior.npz` 는 그대로다.
  - `lo` · `hi`: 마지막으로 본 프레임의 가장 낮은 높이와 가장 높은 높이.
  - `hi_min` · `n_low` · `n_seen` (`track_lowest_top`): 연속 5 view 이상 유지된 가장 낮은 윗면, 그 높이에서 0.15 m 안이었던 view
    수, 높이가 있던 view 수. `lo` · `hi` 는 그 칸의 마지막 모습이어서, 매핑 로봇을 뒤따라 걷는 사람이 지나간 칸마다 남았다.
  - 높이가 한 번도 안 들어오면 경고를 남기고 파일을 쓰지 않는다.
- `haechi.launch.py`: `prior_record:=true` 일 때만 `/elevation_mapping_node/elevation_map_terrain` 에 `elevation` 층을 더한다
  (`audit:=true` 는 이미 포함). 주행(`prior_record:=false`)의 토픽은 그대로다. 매핑 중 이 토픽의 메시지가 층 하나만큼 커진다.

#### 경사로 등록 (매핑 시 `stairs_fit` `ramps: true`)

걸어서 넘은 경사로가 `map_stairs.yaml` 에 계단과 같은 flight 형식으로 들어간다. 지도 굽기(`map_terrain` lane 비용 8–45)와 주행 시
prior(`terrain_grid_node` 비용 8, scan filter, reclear)는 기존 계단 코드가 그대로 처리한다. `stairs.yaml` `stairs_fit.ramps: false`
이면 점으로 맞춘 계단과 미등록 경사로는 v0.3.2 와 같다. 궤적만으로 등록되는 flight 는 `ramps` 와 무관하게 ±0.41 m 이고
`lateral_margin: 0.0` 키가 붙는다(Changed 의 `traj_lane`).

- 경사로 lane: 계단과 같은 궤적 규칙(발 높이 기울기 > 0.2, 0.6 m 이상)으로 찾은 면마다 lane 표면점에 최소제곱 평면을 맞춘다.
  잔차 RMS T 가 `rise_min/√12` = 0.029 m 미만이면 경사로로 등록한다. 단 높이 r 인 계단은 평균 경사면에서 ±r/2 톱니로 벗어나
  요철 표준편차가 r/√12 이므로, T 가 이보다 작으면 등록 가능한 어떤 계단보다도 매끈한 면이다. 실측: 경사로 0.012–0.022 m,
  계단 14면 ≥ 0.036 m(lidar 번짐으로 이론값보다 약 20 % 낮게 나온다).
  - 기하는 모두 평면에서 구한다: 경사 θ = atan|∇z|, 오르막 축 = ∇z/|∇z|, 시작 · 끝 = 평면과 아래 · 위 수평면(표면점 높이)의
    교선, 폭 = 걸은 선 주변에서 표면이 평면에 붙어 있는(|z − 평면| ≤ clip(3T, 0.04, 0.08)) 연속 측방 구간. 연석은 평면 위로
    솟아 있어 lane 밖에 남는다(그대로 장애물).
  - 항목 키: `kind: ramp`, `plane`, `slope_deg`, `plane_rms`, `floor_rms`, `lateral_margin` 0.10(= scan filter `dilate_cells` 2
    × 0.05). 호환 키 `s0` = 시작, `n` 2, `tread` = 길이 − 0.20, `rise` = H/2 이므로, 기존 끝 공식 s0 + (n−1)·tread + 0.20 이
    경사로의 끝과 정확히 같다(공식을 복제한 소비자가 그대로 읽는다).
  - 평면 판정(T)이 경사로라고 하지 않은 면은 기존 계단 경로(`fit_flight`)로 가고, 거기서 "plain ramp" 면 v0.3.2 처럼
    미등록(`not_registered_ramp`)으로 남는다. 새 코드는 면 단위 try/except 라 예외가 나면 그 면만 v0.3.2 경로로 간다.
  - 경사로 lane 은 걸은 선을 포함해야 한다(5 cm 허용, 아니면 계단 경로). 계단 바로 옆 경사로가 그 계단 면으로 등록되지 않게 한다.
- 둔덕 꼭대기 (`top_to`): 한 면을 올라가 바로 마주보는 면(축 cos < −cos25°)으로 내려갔고, 두 꼭대기 높이차 < 0.3 m, 간격
  0.2 m–`max_landing` 2.5 m, 측방 겹침 ≥ 0.5 m 이면, `stairs_raster` 가 두 꼭대기 모서리 사이 사각형을 landing 처럼 구간에
  넣는다(없으면 계단 둔덕 꼭대기에서 6.7 m 우회).
- 좁은 계단의 실시간 여유: 폭 W < 1.32 m 인 계단 flight 에만 `lateral_margin` = clip((W − `strip_min` 0.82)/2, 0.10, 0.25)를
  쓴다(0.82 = 로봇 내접원 지름 0.62 + 양쪽 0.10; 비용 8 띠 W − 2m 에 내접원이 들어간다). `stairs_raster` 는 min(노드 값,
  flight 값). 폭 1.32 m 이상 계단은 키가 없어 v0.3.2 와 같다(기존 1F 계단 1.9–4.1 m 는 대상 아님).

### Changed

- **전역 격자의 lethal 잊기** (`terrain_global_node` `lethal_forget_s`, 런치 `terrain_lethal_forget_s`, 기본 30 s, 17.19 · 18.8):
  전역 격자에서 통과 불가(99, 고립 칸 89)로 저장된 칸이 다시 통과 불가로 판정되지 않은 채 30 s 가 지나면 prior > `/map` 값으로
  돌아간다. 로봇 옆을 지나간 사람이 주행 끝까지 남던 문제(1층 bag: 계단 발치, 경로 칸 1.5 %). 낙차 메모리 확정 칸, 등록 계단과 그
  둘레 1 m(`lethal_forget_keep_m`), 'max' 모드는 잊지 않는다. 로컬 costmap · `/scan` 은 그대로. `haechi_nav.launch.py` 도 인자를
  넘기므로 실기 프로파일에서 `terrain_lethal_forget_s:=0` 으로 끌 수 있다. `stairs_map` 파일이 없는 지도(계단 없음)에서는 ERROR
  대신 info 한 줄을 남기고, lethal 은 지도 전체에서 잊는다. `drop_guard` 가 `log` 일 때 남는 위험은 17.19.
- **GridMap stamp** (`elevation_mapping_node`): 발행하는 GridMap 의 stamp 가 "마지막 입력"(카메라 포함)에서 **마지막으로 융합한
  점구름**의 시각으로 바뀌었다. 라이다가 끊기거나 TF 를 한 번도 받지 못해 융합이 없으면 stamp 가 멈춘다(가드의 입력 정체
  감시가 이 값을 읽는다). 첫 융합 전에는 stamp 가 0 이다. **TF 가 오다가 끊긴 경우에는 멈추지 않는다**: 마지막 변환으로 계속
  융합하므로 stamp 가 계속 나아가고 입력 정체 fail-safe 가 걸리지 않는다(검토 2026-12-22, 미수정, 18.12).
- **몸 아래 지면** (`elevation_mapping_node`, `haechi_terrain/body_prior.py`, 17.16 ⑦): 몸 기울기 평면으로 쓴다. 평지에서는
  이전과 같다. `tests/test_body_prior.py`.
- **궤적만으로 등록된 flight 는 걸은 선 ±0.41 m** (`stairs_fit` `traj_lane`, publisher `traj_strip_half`, 17.4): 이미 있는 지도에도
  적용된다(이전 ±0.55 m). `tests/test_trajectory_lane.py`.
- **`terrain_global_node` 종료 코드**: 예외로 끝날 때 ERROR 를 남기고 종료 코드 1 을 낸다(이전: 조용히 0).
- **`map_terrain` 병합** (`haechi_terrain.terrain_map.merge_terrain_map`, `stairs.yaml` `terrain_map_merge`,
  `tests/test_terrain_map_merge.py`). 높이를 쓰는 규칙은 `terrain_height.npz` 가 없는 지도(이전에 만든 지도 전부)에는 적용되지 않고
  로그 한 줄만 남는다. 시뮬 지도에서 실제 높이와 대조한 값만 있고 실기 지도는 검증 전이다.
  - speckle 예외 (`speckle_edge_r` 0.15, `speckle_edge_len` 2.0, 17.25): speckle 규칙(20칸 이하 SLAM 벽 덩어리이고 prior ≤ 60 이면
    지움)이 지울 덩어리가 길이 2.0 m 이상인 not-drivable 띠(prior > 60)에서 0.15 m 안에 닿으면 벽으로 남긴다. 단 옆면(낙차 면)의
    벽이 1~2칸 두께의 끊긴 선이라 잡음으로 지워지던 문제(시뮬 `ftr209`: 서쪽 면 100 → 79 %, 구멍 1.0 m). 실기 지도 2개에서 이전에
    지우던 칸의 28~35 %가 벽으로 남는다. `speckle_edge_r: 0` = 이전 규칙.
  - 낮은 턱의 벽 지움 (`low_step_r` 0.30, `low_step_max` 0.20, 17.26): SLAM 벽 칸 둘레 0.30 m 안의 높이가 모두 측정됐고 그 높이
    차가 0.20 m 미만이면 벽을 지우고 prior 값으로 돌린다. NAVI 2D 지도가 0.08~0.14 m 턱을 벽으로 찍어 테라스가 닫히던 문제(시뮬
    `fts202`). 한쪽에서만 본 면은 반대쪽 높이가 없어 지우지 않는다. `low_step_max: 0` = 끔.
  - 높이 단차 위의 작은 덩어리는 벽으로 남김 (17.26): speckle 규칙이 지울 덩어리가 높이 단차(0.30 m 안의 측정된 높이 차
    ≥ 0.20 m)가 측정된 땅에 닿으면 남긴다. 단을 가로지르는 빈틈의 가장자리처럼 prior 띠가 짧은 낙차 면의 벽이 지워지던
    문제(시뮬 `ftr211`: 18 → 97 %). 통계 `low_step_dropped`, `speckle_kept_step`.
  - 단차는 칸 윗면 기준 (`step_whole_cell: true`, 17.35): "측정된 단차 0.20 m"를 0.1 m 칸의 윗면끼리 비교해 정한다. 칸 안의
    0.05 m 측정 하나가 바닥보다 0.15~0.3 m 낮게 읽힌 것은 단차가 아니다. 옛 지도에도 적용된다: 시뮬 지도 26개를 다시 병합하면
    합계 18칸(지도당 최대 5칸)이 벽에서 빠진다. 시뮬 주행은 다시 돌리지 않았다. `false` = 이전 동작.
  - "떠난 것" 규칙 (`transient_views` 10, `transient_share` 0.5, `transient_area` 0.06 m², `transient_max` 2.0 m,
    `transient_fringe` 0.30 m, 17.35): 윗면이 마지막 모습보다 0.20 m 이상(2.0 m 이하) 낮은 높이에 10 view 이상 머문 칸은, 그것이
    본 횟수의 절반 이상이거나 그런 칸이 0.06 m² 이상 붙어 있으면 높이 비교에서 뺀다(가는 기둥을 늦게 찾은 경우는 남는다).
    거기에 이어진 0.30 m 안의 낮은 테두리(자기 최저보다 0.05 m 이상 높게 남은 칸)도 같이 뺀다. 그래서 ① 단차 예외가 지나간
    사람을 단차로 보지 않고, ② 그렇게 본 땅이 평평하면 20칸 이하 SLAM 덩어리는 prior 와 무관하게 벽에서 뺀다(비용은 prior 를
    따른다). 큰 덩어리는 이전처럼 마지막 모습으로만 판정한다. `hi_min` 이 없는 지도(2026-12-17 이전 매핑)는 변화가 없으니 다시
    매핑해야 한다. `transient_views: 0` = 끔.
  - 위 세 항목(높이 기록의 `hi_min`, "떠난 것", 칸 윗면 기준)의 결과 (1F bag 지도 `cur1217c`, 같은 지도에서 규칙만 비교): 왼쪽
    계단 앞 작은 벽 197 → 60칸, 플래너에 막힌 칸 34 → 11 %, 계단 발치까지 열린 틈의 반경 0.30 → 1.45 m. 오른쪽 계단 앞
    73 → 21칸, 26 → 13 %, 0.72 → 1.52 m. 그 틈이 0.30 m 근처였던 것이 "계단 4·5·6 으로 가다 경로가 계단 1·2·3 쪽으로 바뀌는"
    원인이었다(NavFn 은 내접 팽창 253 도 장애물로 본다). 새 지도에서 같은 목표 2회 주행 62 s · 61 s 도착, 경로 변동 0회.
- **`stairs_fit` 면 병합** (`ramps: true`): 한 면은 단조 함수 z(s) 의 그래프이므로 같은 면을 걸은 두 traversal 은 오르막 방향이
  같고(부호 있는 cos > cos25°, 기존 |cos|) 축 방향 구간이 겹쳐야 한다(신규). 일직선 위 두 둔덕의 네 면(↑↓↑↓)이 7.9 m flight
  하나로 합쳐져 궤적 fallback 으로 가던 것. 같은 조건에서 둔덕의 면들을 보조하는 두 규칙(둘 다 새 상수 없음):
  - `chain_flights(strict)`: 한 staircase 의 이어지는 flight 는 높이 구간이 쌓여 있어 한 층만 공유한다. 높이 구간이 작은 쪽의
    30 % 넘게 겹치는 두 flight(같은 둔덕의 두 면, 한 층 위의 둔덕들)는 나란히 놓인 것이므로 잇지 않는다(`_same_flight` 의 높이
    기준과 같다). 없으면 0.3 m 미만 둔덕의 면들이 한 staircase 로 이어져 층 높이가 틀리고 한 면이 빠졌다.
  - 면의 위 · 아래 층 높이(걸음 끝 앞뒤 4 s 평지 발 높이의 중앙값)에 그 면을 걸은 중간 높이보다 위/아래 표본만 쓴다. 꼭대기가
    짧거나 빨리 지나가면 창이 둔덕 너머 바닥에 닿아 H ≈ 0 으로 계단 면이 빠졌다(이 bag 기록의 꼭대기 0.54 m, 또는 1.8 배 속도).
- **`stairs_raster`**: 같은 staircase 의 flight 사이 landing 은 두 flight 각자의 띠의 교집합(새 키가 없으면 기존 식과 같다). 둔덕
  꼭대기 사각형의 꼭짓점 순서는 측방 축의 방향으로 정한다(모서리 거리로 정하면 옆으로 어긋난 둔덕에서 자기 교차).
- **`scripts/stairs_fit.py` 요약 줄**: `registered N flights …` 뒤에 `[k of them ramp lanes (g gentle), h hump tops]`. NAVI 가 읽는 접두는
  그대로이고, NAVI 에 표시되는 flight 수에 경사로가 포함된다.
- **README**: 제목 · 표로 다시 짜고 런치 인자, 토픽, 지도 폴더 파일, 테스트, 문서 안내를 넣었다.

### Fixed

- **`terrain_map_loader` 가 같은 순간에 들어온 다른 지도 로드를 놓치던 것.** `/map` 은 latched 라 교체 알림이 한 번뿐인데, 그
  메시지가 "우리 로드의 응답"을 읽기 전에 도착하면 버려졌다. orchestrator 의 `map.yaml` 로드가 우리 로드와 0.3 s 안에 겹친
  기동(1F, 14:52)에서 Nav2 가 지형 비용 없는 원본 지도에 남아 계단이 전부 벽이 되고 모든 목표가 "no valid path" 로 실패했다.
  이제 마지막 `/map` 의 모양(크기 · 원점 · 미지 칸 수)을 항상 기억하고 응답을 읽은 직후 다시 판정한다. 대역 서버로 확인: 수정 전
  로드 1회(놓침) → 수정 후 2회(5 s 뒤 재로드).

### 짝 변경 (navi_nav2 포크, 이 저장소 밖)

상세는 navi_nav2 `CHANGELOG.md` 와 각 설계 절.

- `nav2_level_route_planner` `level_route.blocked_flight: off|log|stop`, 기본 `log` (17.29): flight 위에 장애물이 있고, 그 flight 를
  연 가상 경로는 층을 바꾸는데 실제 평면 경로는 flight 를 지나지 않으면 "경로 없음"으로 답한다. 이전에는 계단이 막히면 지도 벽의
  틈(낙차 면)으로 가는 경로가 나와 로봇이 헤맸다(시뮬 `fto202`: 62 m · 255 s → 3.4 m · 37 s 뒤 목표 포기).
  - 거부(`flight_blocked_no_detour`)는 2D 지도로만 정한다 (`obstacleForcesWall`, 17.36 ②): 장애물을 둔 채 지도의 벽을 안 넘는
    계획이 없고, 막힌 flight 를 열면 있을 때만 거부한다. flight 수를 세던 `lacksFlight` · `sameLevelChange` 는 지웠다(합쳐진
    등록에서 2구간 · 3구간이 달라 정상 경로를 거부했다). 지금 계획이 벽을 넘지 않으면 추가 계획을 하지 않는다(재계획마다 NavFn
    2회를 더 돌려 계획기 루프가 2 Hz 로 떨어졌던 것을 고침).
  - `wall_cross: avoid` 와 함께 켰을 때의 2차 확인 (17.34): 차선을 비운 가상 경로가 지도 표시를 넘는 지름길이어서 지날 수 있는
    경사로(옆에 상자)에서도 "경로 없음"이 나왔다. 표시를 닫은 가상 경로를 한 번 더 만들어, 실제 경로와 층 변화가 정확히 같으면
    실제 경로를 쓴다.
- `nav2_level_route_planner` `level_route.wall_cross: off|log|avoid`, 기본 `log` (17.31): 목표의 층을 몰라 평면 경로로 넘어간
  계획이 지도의 지형 표시(2D 지도 값 60 이상 = costmap 152 이상, 벽 아님)를 넘으면, 그 칸들을 닫고 NavFn 을 한 번 더 돌려 "넘지
  않는 길"이 있고 `wall_cross_detour_max`(40 m) 이내로 길면 그 길을 쓴다. 없으면 이전 경로 그대로다(표시가 길을 막는 일은 없다).
  시작 · 목표 0.6 m 안과 등록 flight 차선 안의 칸은 닫지 않는다. `log` 는 로그 한 줄만 낸다. 이전에는 단 위에서 아래 목표로 갈 때
  경로가 단 둘레의 얇은 표시를 넘어 가장자리 쪽으로 갔다가 live 감지로 되돌아왔다(시뮬 26과제: 층이 다른 목표를 평면 경로로
  따라간 시간 합 315 s).
- `nav2_mppi_controller` `LaneAlignCritic.footprint_guard`, 기본 `true` (17.32): 축에서 진입 허용각보다 어긋난 몸이 등록 flight
  구역 위에 오는 궤적에 벌점을 준다. 로봇이 통로 밖일 때와 flight 옆 · 모서리에서도 보고, flight 끝 앞에서는 제자리 회전 범위로
  본다(끝에서 0.98 m). 발치 옆 · 뒤에서 다가갈 때 비뚤어진 몸이 구역에 걸치던 것(시뮬 발치 시험 21회 중 6회 → 최종 14회 중 0회).
  critic 이 켜질 때만 돈다(실기 yaml 은 critic 이 주석이라 변화 없음).
- `nav2_collision_monitor` `slowdown_floor_velocity`, 기본 `[0, 0]` = 끔 (17.35 ⑤): SLOWDOWN 폴리곤이 명령을 병진 0.2 m/s /
  제자리 회전 0.4 rad/s 아래로 내리지 않는다(들어온 명령보다 빨라지지 않고, 하한 아래로 들어온 명령 · STOP · APPROACH 는 이전
  그대로). haechi 값 `[0.2, 0.4]` 는 NAVI 프로파일이 넣는다(18.11). 이전에는 smoother 의 하한 명령 0.20 m/s 가 감속(비율 0.5)으로
  0.10 m/s 가 되어 로봇이 걷지 않았다: 1F 지도 위층 벽 모서리 앞에서 300 s 정지 뒤 목표 실패 → 같은 구간 106 s 에 도착, 하한
  아래로 나간 명령 301 s → 0 s. 명령이 이미 하한이면 SLOWDOWN 상태가 보고되지 않는다.
- `nav2_level_route_planner` 의 층 판단을 지웠다 (2026-12-23, 18.22): 시작과 목표의 층을 층 지도에서 읽어 flight 를 고르던
  부분과 파라미터 7개(`level_topic` · `level_tol` · `max_hops` · `query_radius` · `live_z_tol` · `hysteresis` · `level_timeout`)가
  없어졌다. flight 옆면 벽, 대기점과 직선으로 다시 짜기, 위 `blocked_flight` · `wall_cross` 는 그대로이고, 두 규칙은 이제 새로 낸
  NavFn 경로 모두에 적용된다.
- `nav2_level_route_planner` 평면 계획의 Hybrid-A* 선택 사항과 검색별 시간 기록(`timing_log`)은 시험만 했다(1F 지도, Orin NX,
  17.37 · 17.39). 소유자 결정(12-17, 실행 시간)으로 쓰지 않으며 커밋 전에 코드를 지웠다. 통로 안 되돌아가기 실패의 원인은
  17.38(미수정)이다.

### 검증

- 단위 시험: `cd elevation_mapping_cupy && python3 -m unittest discover -s tests` — 257건 통과, 1건 건너뜀(2026-12-23, PC; 층 지도
  시험 17건을 지우고 3건을 넣기 전인 12-22 에는 271건).
- 경사로 등록 회귀: 저장된 매핑 기록 3종(1F 실기 · 1F 시뮬 · 계단 없는 ds1020)에서 flight · staircase 가 v0.3.2 와 동일(6/2, 6/2, 0).
- 경사로 등록, 실 bag `~/map`(2026-11-23, 계단 둔덕 H 0.50 m + 21–22° 경사로 둔덕)을 매핑 경로(`mapping_bag`)로 재생:
  traversal 4 → flight 4 — 계단 2(3단, 폭 1.05/1.15 m, 실시간 여유 0.115/0.165 m), 경사로 2(21.1°/22.2°, 길이 1.59/1.52 m,
  폭 1.00/1.00 m, T 0.015/0.022 m), 꼭대기 2. `map_terrain` 에서 경사면을 찍은 SLAM 벽 118 셀을 lane 비용으로 덮었고, Nav2 전역
  costmap 모사 경로가 두 둔덕을 lane 중앙으로 지난다(10.2 m). 주행 시 prior(비용 8)가 매핑 궤적 중심을 계단 둔덕 79/79, 경사로
  둔덕 115/116 표본에서 덮는다.
- 경사로 등록의 적대적 리뷰(리뷰어 3 + 검증자 6)에서 확인된 5건을 반영했다: 둔덕 보조 규칙 2개, raster 2개, 그리고 lane 판정식이
  "plain ramp" 라 한 면을 T 기준 없이 평면으로 강제 등록하던 경로 삭제(실제 계단의 lane 판정 오작동 때 3 m 계단이 0.45 m "ramp"
  로 등록됐다). 수정 뒤 회귀 3종 IDENTICAL, 둔덕 변형(꼭대기 0.54 m, 1.8 배 속도, 높이 0.75 배) 모두 flight 4 · 꼭대기 2.
- 위층에서 계단으로 내려가기 (1F bag 지도, 시뮬 1회씩, 17.36): 수정 전 내려가는 목표 5개 전부 실패 → 왼쪽 계단 내려가기 2회
  도착(67 s · 74 s). 오른쪽 계단은 지도 `cur1217c` 의 합쳐진 등록(flight 2·3 + 계단참을 11단 · 디딤판 0.45 m 로 맞춤)이 시뮬레이터
  계단보다 0.31 m 낮아(허용값 0.28 m) 통로가 계속 막혔다. 같은 bag 의 아침 등록(3구간)으로 바꾼 지도 `cur1217d` 에서는 84 s 에
  내려갔다. 규칙과 허용값은 바꾸지 않았다.

### 한계

- 이미 저장된 실기 지도는 다시 구울 수 없다(NAVI 가 저장 뒤 기록을 지운다). 경사로 등록 · 높이 기록은 새 코드로 한 번 다시
  매핑해야 적용된다.
- 1차 탐지 규칙은 궤적 기울기 0.2(11.3°) 이상이다. 그 아래 4.0°(기울기 0.07)까지는 `gentle_pass` 가 양 끝에 높이차 0.20 m
  이상인 평지가 있을 때만 등록한다. 그보다 완만한 경사는 등록되지 않는다(실시간 판정만으로 비용 0).
- T 의 경계는 엄밀하지 않다: 단 높이 약 0.10–0.11 m 의 낮은 계단 면은 T 가 0.029 m 아래로 나와 경사로 lane 으로 등록될 수
  있다(통행 lane 으로는 등록되며 띠가 오히려 넓다; `kind` 를 읽는 소비자는 없다).
- 등록된 경사로 위의 물체는 `stairs_obstacle` 이 `true` 가 아니면 계단과 똑같이 지형 · scan 양쪽에서 보이지 않는다. 경사로 측면
  벽은 추가하지 않는다; 연석이 SLAM 에 벽으로 안 찍힌 구간은 prior 비용으로만 남는다.
- 합쳐진 계단 등록은 `flight_obstacles` 허용값의 여유를 줄인다. 실제 건물에서 허용값을 넘는지는 확정하지 못했다(17.36 ③).

## [v0.3.2] - 2026-11-23

`Dev v0.3.2` — **지형 prior 파일이 없으면 ERROR 대신 info.** 짝: NAVI Dev v2.1.2(정상 매핑 저장 뒤 prior·계단 맞춤 로그 삭제).

### Changed
- `terrain_global_node`: `prior_file` 경로에 파일이 없으면 ERROR("terrain prior … not loaded") 대신 info 한 줄을 내고 prior 없이
  돈다. NAVI orchestrator 가 정상 매핑 저장 뒤 `map_terrain_prior.pgm/yaml` 을 지우기 때문(이미 `map_terrain` = `/map` 에
  들어 있어 전역 격자 결과가 같다 — 실 1F bag 지도 166만 칸 중 차이 0). 파일이 있는데 못 읽으면 여전히 ERROR.

## [v0.3.1] - 2026-11-20

`Dev v0.3.1` — **계단 등록의 경사로 판정 임계 `ramp_mad_min` 0.010 → 0.006 m.** 짝: NAVI Dev v2.1.1.

### Changed
- `stairs_fit` `ramp_mad_min` 0.010 → 0.006 m (`config/setups/haechi/stairs.yaml`, `haechi_terrain/stairs_fit.py` 기본값).
  NAVI v2.1.0 의 IMU 공분산 변경으로 LIO z 가 계단 위에서 매끈해져, 실 1F bag 의 실제 계단 lane residual 이 0.006–0.009 m 까지
  내려왔고 실행마다 6 구간 중 0–2 개가 "plain ramp" 로 빠졌다(등록 4–6/6). 저장된 bag 매핑 기록 5개를 0.006 으로 다시 맞추면
  모두 6/6(가장 낮은 계단 0.006 m — 임계에 붙어 있다). 합성 12–30° 경사로(1 cm 잡음 0.002–0.005 m)와의 여유는 1 mm 로 줄었다:
  거친 경사로가 계단으로 등록될 수 있다(비용 lane 이라 footprint 에는 무해, 그 위에서 scan filter·controller hold 가 걸린다).

## [v0.3.0] - 2026-11-19

`Dev v0.3.0` — **NAVI 자동 기동 대응 + 계단 주행 보강(오를 수 있는 단 통행, 계단 구간 짧은 기억 모드, 표본 수 게이트) +
실기 실행 경로 외 정리.** haechi 로봇 프로파일(NAVI navi_lidar v0.8.0 `elevation:`)이 이 패키지의 런치와 인자를 정하고 NAVI
orchestrator 가 띄우고 내린다. gait 모드·`gz_demo`·mapper CNN traversability 를 뺐다(추적 파일 117 → 58). 짝: NAVI Dev v2.1.0.

### Added
- NAVI 자동 기동(2026-11-19): haechi 로봇 프로파일(`navi_lidar/config/profile/haechi.yaml` `elevation:`)이 이 패키지의
  `haechi_nav.launch.py` 와 모드별 인자를 정하고, NAVI mode orchestrator 가 localization/mapping 과 함께 띄우고 내린다.
  `/terrain/local_grid` 가 끊기면 orchestrator 가 이벤트를 내고 Nav2 goal 을 취소한다. 절차는 `HAECHI_BOARD.md` 4절.
- `haechi_terrain` 파이썬 패키지(2026-11-03): 계단 등록 `stairs_fit`, 계단 래스터 `stairs_raster`, 지형 2D 지도 병합 `terrain_map`,
  공용 수치 `config`. 스크립트 5개(`stairs_fit.py`, `stairs_prior_publisher.py`, `terrain_map_merge.py`, `stairs_prior_recorder.py`,
  `terrain_map_loader.py`, `terrain_prior_recorder.py`)가 서로 `importlib` 로 파일을 직접 읽던 것을 패키지 import 로 바꿨다.
- `config/setups/haechi/stairs.yaml`: 계단 파이프라인의 수치를 한 파일에. `haechi.launch.py` 가 노드 4개(recorder, publisher,
  scan filter, reclear)에 파라미터 파일로 넘기고 `terrain_grid_node` 의 `stairs_cost`/`speckle_cost` 도 여기서 읽는다;
  `stairs_fit`/`terrain_map` 은 `haechi_terrain.config` 로 fit/merge 절을 읽는다. 런치 인자 `stairs_end_margin`, `stairs_reclear_dz` 는
  이 파일로 흡수(삭제).
- `stairs_reclear` 가 `/terrain/on_stairs`(Bool, 5 Hz)를 발행: "로봇이 계단 구간 위"라는 판정은 이 한 곳에서만 하고
  `stairs_scan_filter` 는 이를 구독한다(각자 0.8 m 창으로 따로 판정하던 것 제거).
- `stairs_fit` 이 `mapping_path.npz`(매핑 궤적 t/t0/lidar, 수십 KB)를 지도 폴더에 남긴다; `terrain_map` 의 swath 규칙과
  haechi_sim 의 bag 평가 도구가 이것을 읽는다. 등록/제외 요약(`flights_walked`, `not_registered_ramp`,
  `not_registered_no_data`)을 로그와 `map_stairs.yaml` 메타에 기록.
- 오를 수 있는 단은 통행 가능 (2026-11-03, RAEM arXiv 2608.25366 의 원리): 플러그인 `stair_step_filter`(레이어 `stairlike`)가
  발 크기 창(0.25 m) 안의 표면이 두 층으로 나뉘고(분산/(span²/4) ≥ 0.5) 그 차가 `step_climb` 0.20 m 이하이며 두 디딤판
  길이(0.65 m)로 맞춘 평면의 기울기가 35° 이하인 셀을 1 로 표시하고, `drivability_filter` 가 그 셀의 점수를 `override_value`
  0.5 로 올린다(terrain grid 임계 0.4 → 자유). 0.05 m 격자에서 riser 를 59° 경사·거친 표면으로 읽어 치명이 되던 것을 바로잡는다.
  합성 검증(`tests/test_stair_step_filter.py`): 30° 계단 비주행 67 % → 2 %, 0.5 m 턱·45° 경사·풀·바닥은 변화 없음.
- `elevation_mapping_cupy/forget_map` 서비스(파라미터 `forget_variance` 50): 높이는 두고 유효 셀의 분산만 올려 다음 관측이
  Mahalanobis 게이트를 지나 바로 덮어쓰게 한다(soft clear). `stairs_reclear` 의 기본 서비스를 `clear_map` 에서 이것으로 바꿨다
  (stairs.yaml `service`). 단독으로는 부족했다(1F 하강: 위에서 비스듬히 본 아래층의 오래된 치명 셀이 다시 관측되기 전까지
  로봇 앞에 남아 복구 2회) — 그래서 아래 짧은 기억 모드를 함께 쓴다.
- `elevation_mapping_cupy/stairs_mode` 서비스(SetBool, 파라미터 `stairs_memory_s` 2.0): 켜면 `time_variance` 를
  `max_variance / (stairs_memory_s × update_variance_fps)` 로 올려 **재관측되지 않은 셀이 약 2 초 만에 만료**(finalize 가
  무효화)되고 보이는 셀은 계속 갱신된다 — RAEM(arXiv 2608.25366)이 로컬 지도를 매 주기 새로 만드는 것의 융합 지도판.
  `stairs_reclear` 가 구간 진입 시 켜고 이탈 `leave_s` 1.5 s 뒤 끈다(stairs.yaml `mode_service`). 지도를 통째로 비우는 일은 없다.
  **나이 기준(2026-11-03 저녁)**: 처음엔 모든 셀의 분산을 올렸더니 보이는 바닥까지 셀마다 마지막 한 표본이 되어(칼만 이득 ≈ 1)
  거칠기/경사가 튀며 **바닥 전체가 치명으로 깜빡였다**(1F A 하강, 발치 앞 바닥 치명 22–44 % → 복구 3–4). 이제 `forget_map` 과
  짧은 기억 모드 모두 **`forget_stale_s` 0.4 s 이상 측정되지 않은 셀에만** 작용한다(time 레이어 = 마지막 측정 후 경과 초):
  보이는 셀은 평소 융합(time_variance 0.01)을 유지하고, 안 보이는 셀만 ~2 s 에 만료한다.
- 표본 수 게이트 (2026-11-04): 지도에 8번째 레이어 `sample_count`(셀이 마지막으로 유효해진 뒤 그 셀을 측정한 클라우드 수; finalize 커널이
  세고, 셀이 무효가 되거나 `forget_map` 으로 잊히면 0). slope/step/roughness/stair_step 필터의 `min_samples`(haechi 3): 그보다 적은
  클라우드로만 측정된 셀은 **판정하지 않고 미관측(NaN)** 으로 둔다. 실기 1F bag 에서 계단 위 로봇 2 m 안 치명 셀 14~17 % 의 과반(50~68 %)이
  거칠기 항이었고, 그 셀들은 잊기/만료 뒤 반사 한 개로 다시 채워져 이웃과 어긋난 셀이었다(짧은 기억이 꺼지면 3 s 안에 0 %). RAEM 의 "지금
  점군에 있는 셀만 판정"을 융합 지도에 옮긴 것. 미관측은 Nav2 에서 통과 가능(로컬 free, 전역 allow_unknown). 몸 밑 prior 셀은 count 10.
  audit 발행 레이어에 `sample_count` 추가. 실기 1F bag 계단 A 구간(0~150 s): 로봇 2 m 안 치명 평균 9.2 % → 2.6 %(flight 위 15~24 % → 0.3~5.6 %),
  미관측 28.7 % → 51.4 %(판정하던 한 점짜리 셀이 회색이 됨). 장부 M54.
- `test/test_stairs_fit_regression.py`: 고정 기록(1F sim·bag_live 6 flight/2 계단, ds1020 0)으로 등록 회귀 시험(colcon test 등록).
### Changed
- `stairs_record.npz` 는 임시 파일: fit 이 성공하면 삭제하고(`--delete_record`), 실패하면 오프라인 재맞춤용으로 남긴다.
  `stairs_fit.log` 는 fit 자신이 yaml 과 같은 실행에서 쓴다(오프라인 재실행도 같음; 기록기는 `stairs_fit.err` 로 크래시만 받음).
- `terrain_global_node.forget_s` 가 벽시계 대신 노드 시계(`get_clock`)를 쓴다 — bag 재생/시뮬(`use_sim_time`)에서도 실기와
  같은 의미. 런치가 float 로 고정해 넘기므로 `dynamic_typing` 땜질 제거.
- `HAECHI_BOARD.md` 7절: dev02(PulseOS R36.5.0) 실측 — GPU 클럭 unpin 이 하드 리셋(2회)과 매핑 odom 지연의 원인.
  elevation 만 쓸 때는 PulseOS 기본 고정(918 MHz)을 유지한다. 고정 상태 매핑+elevation 60분: 재시작 0, odom gap 0.
### Removed
- 실기 실행 경로에 없는 것 일괄 정리(2026-11-19, 추적 파일 117 → 58). 실행 체인(`haechi_nav.launch.py` → `haechi.launch.py`:
  mapper + 플러그인 6개, `terrain_grid_node` ×2, `terrain_global_node`, prior/계단 recorder·publisher, SAM-TP)은 그대로다.
  - `gz_demo` 패키지 전체(Gazebo 벤치, 시뮬 Nav2 파라미터)와 rosdep 의 `ELEVATION_GZ` 조건.
  - gait 모드: `haechi_octomap.launch.py`, `plugin_config_gait.yaml`, 플러그인 `stairs_filter`/`ramp_filter`/`drop_filter`,
    `traversability_cloud_node.py`, `voxel_downsample_node.py`, `rviz/nav_test.rviz`.
  - mapper 의 CNN traversability(`traversability_filter.py`, `config/core/weights.dat`, torch 의존)와 `image_color` 융합 —
    mapper 는 이제 cupy 만 쓴다(torch 는 `samtp_node` 전용). 레이어 3 `traversability` 는 인덱스 고정을 위해 슬롯만 남는다.
  - 상류 기본 `config/core/plugin_config.yaml`(haechi 는 항상 `setups/haechi/plugin_config.yaml`), 쓰지 않는 파라미터와
    함수(메모리 풀 trim, multiarray 인코딩 등), `setup.py`/`setup.cfg`/`resource/`(ament_cmake_python 으로 일원화).
  - 테스트(`elevation_mapping_cupy/tests/`, `test/`)와 상류 테스트 안내 `AGENTS.md`, `samtp/export_samtp_onnx.py`
    (ONNX 재내보내기는 GENIE-SAMTP 저장소 몫). 필요하면 git 이력에서 되살린다.
- `stairs_reclear` 의 controller hold(계단 위에서 Nav2 `FollowPath` 의 vy/vx/wz/PathAlign 파라미터를 런타임에 바꾸던 것, 2026-10-29):
  elevation 은 Nav2 파라미터를 건드리지 않는다. 계단 위 속도·보행 제한은 Nav2 쪽 설정의 일이다(2026-11-03 결정).
### Fixed
- `stairs_scan_filter.py`: scan 마다 scan stamp 의 TF 를 50 ms 블로킹 대기하던 것 제거(2026-11-19). TF listener 가 같은 단일 스레드
  노드에 있어 대기 중엔 TF 가 들어올 수 없었고, 매번 시간을 다 쓴 뒤 최신 TF 로 넘어갔다 → `/scan_nav` 가 `/scan` 보다 ~70 ms 늦어
  Nav2 collision monitor(`source_timeout` 0.3 s)가 20 Hz 주기의 95 % 이상에서 `/scan_nav` 를 버렸다(끊긴 소스는 정지가 아니라 무시).
  이제 stamp 시점 TF 가 버퍼에 있으면 쓰고, 없으면 바로 최신 TF. Isaac ds1027_1f 실측: 도착 age p50 0.26 → 0.19 s(`/scan` 과 같음),
  신선한 주기 3–5 % → 44 %(`/scan` 42 %). 계단 A 오르내리기 성공.
- `terrain_prior_recorder.py` / `stairs_prior_recorder.py`: 종료 저장이 두 번째 SIGINT 에 끊기던 것(2026-11-19 bag 실측:
  `np.savez_compressed` 중 `KeyboardInterrupt`, prior·계단 기록 모두 유실). 프로세스 그룹에 SIGINT 를 주면 `ros2 launch` 가
  자식마다 한 번 더 전달한다. 저장을 시작하면 SIGINT/SIGTERM 을 무시한다(SIGKILL 은 여전히 듣는다). NAVI orchestrator 는
  launch 프로세스에만 SIGINT 를 보내고 `--noninteractive sigterm_timeout:=<stop_timeout>` 으로 띄운다. 재실측: 저장 2종 +
  stairs_fit 완료, 전 노드 정상 종료.
- `stairs_prior_publisher.py`: 계단이 없는 `map_stairs.yaml`(계단 없는 지도)로 뜬 뒤 SIGINT 를 받으면 traceback 과
  exit -2 로 죽던 것(spin 이 예외 처리 밖이었다). 파일이 없는 옛 지도는 error 가 아니라 warn.
  NAVI 는 haechi localization 에서 항상 `stairs:=true stairs_map:=<지도>/map_stairs.yaml` 로 띄운다.
- `haechi_nav.launch.py` 주석의 "terrain 3 Hz"(v0.2.5 부터 10 Hz), `haechi.launch.py` 의 octomap 언급.
- `terrain_global_node.py` / `terrain_prior_recorder.py`: 새 `judge_radius`(기본 4.0 m, 런치 인자 동일 이름). 롤링 맵
  창 중심(로봇)에서 이 거리 밖의 셀은 믿지 않는다 — 바깥 링은 라이다가 스치듯 맞아 프레임의 1 %만 유효하고 그때마다
  비주행으로 판정돼(dev02 정지 매핑 실측 2026-10-21: 4.5–5 m 링 불량 투표 74–100 %) prior 에 비용 링으로 굳고
  전역 격자에서는 떠난 자취가 99 로 남았다. 전역 격자의 "창 안은 진실" 초기화도 같은 반경 안으로 제한한다
  (바깥 링이 지나간 셀의 기억을 지우지 않도록). 같은 데이터 재구움: 비용 셀 2667 → 742.

## [v0.2.6] - 2026-10-21

`Dev v0.2.6` — **지형 prior · 전역 지형 격자 · Nav2 2D 맵 교체, 실기 bag 실측 기반 매퍼/플러그인 보정.**

매핑 때 지형 분석을 prior 로 녹화해 지도 폴더에 함께 저장하고, localization 때 그 prior 로 전역 코스트맵과
Nav2 의 2D 맵을 채운다. 매퍼의 자기 몸체 처리와 지형 플러그인은 실기 ds1020 bag 과 Isaac 시뮬 실측으로 손봤다.
navi_nav2 `nav2_params_elevation.yaml` 쪽 짝 변경(전역 static_layer `map_topic: /terrain/global_grid`,
`trinary_costmap: False` + `lethal_cost_threshold: 100`, obstacle_layer `combination_method: 1`)이 함께 필요하다.

### Added
- `scripts/terrain_prior_recorder.py` (런치 `prior_record`, `prior_out_dir`, `prior_res`): 매핑 중
  `elevation_map_terrain` 을 전역 격자에 누적하며 셀마다 관측 수/비주행 판정 수를 센다. 종료(SIGINT) 또는
  `~/save` 에 `map_terrain_prior.pgm/yaml` + `terrain_prior.npz` 저장. 비용은 투표(관측 ≥ 10, 불량 ≥ 50 %) 로
  매기고 상한 89 — prior 는 절대 벽이 아니다. best-effort 구독(10 Hz 1 MB GridMap 이 reliable 구독자를 막는다).
- `scripts/terrain_global_node.py` (런치 `global_grid`, 기본 true; `global_merge`, `terrain_prior`): 10 m 롤링
  지형 격자를 `/map` 과 같은 기하에 누적해 `/terrain/global_grid` 로 발행(transient local, 1 Hz — 2 Hz 는 UDP
  수신 버퍼를 넘쳤다). 셀 우선순위 live 지형 > prior > `/map`, lethal 은 99 로 내보내 NavFn 이 우회하되 갇히지
  않게 한다. 전역 코스트맵 static_layer 가 `/map` 대신 이것을 읽는다.
- `scripts/terrain_map_merge.py`: 지도 폴더의 SLAM 2D 맵(`map.yaml`)과 지형 prior 를 같은 기하로 합쳐
  `map_terrain.png/yaml` 을 쓴다 — elevation 스택의 2D 맵. SLAM 벽 100 유지, 지형이 판정한 셀은 prior 비용,
  나머지는 SLAM 값. `map.pgm` 은 건드리지 않는다. 미관측은 PNG alpha 0(nav2 scale 모드는 투명 픽셀만 unknown 으로
  읽는다; PGM 205 는 비용 19 가 된다). yaml 임계값 0.995/0.005 로 map_server 가 비용을 그대로 돌려준다.
  recorder 가 저장 뒤 `<out_dir>/map.yaml` 이 있으면 자동 실행(`merge_map`).
- `scripts/terrain_map_loader.py` (런치 `load_nav2_map`, 기본 true; `nav2_map2d_yaml`, `load_map_service`):
  `terrain_prior` 가 주어지면 그 폴더의 `map_terrain.yaml` 을 `/map_server/load_map` 으로 올려 Nav2 의 `/map` 을
  교체하고, 다른 지도로 바뀌면(orchestrator 의 localization 시작 시 `map.yaml` 로드) 되돌린다. 파일이 없으면
  `map.yaml` + prior 로 즉석 생성. `terrain_prior` 없이는 뜨지 않는다. `package.xml` 에 `nav2_msgs`,
  `python3-pil`, `python3-yaml` exec_depend.
- `haechi.launch.py`: navi_lidar 프로파일(`ROBOT_TYPE`, 기본 haechi)의 `nav2.footprint` 를
  `odom_2d_to_base_link` 만큼 옮긴 `body_polygon` 과 `sensor_height` 를 매퍼/격자 노드에 넘긴다 — 드라이버 컷,
  매퍼 몸체 컷·leg ring·standing prior, 격자의 몸체 아래 free 가 한 정본을 쓴다. 새 인자 `body_prior`,
  `graded_free`/`graded_lethal`, `body_margin_grid`.
- `haechi_nav.launch.py`: `prior_record` / `prior_out_dir` / `terrain_prior` / `load_nav2_map` 통과.
- `HAECHI_BOARD.md` 4.1절: 매핑 때 prior 녹화와 2D 맵 생성, localization 때 prior 로드 절차.

### Changed
- `haechi.yaml` 융합 게이트: `time_variance` 0.0001 → 0.01. 셀 분산이 v/k 로 줄고 다시 열리지 않아 첫 1 초
  평균(다리 리턴, LIO 초기 잡음)에 고정되던 문제(실기 bag: 셀 26 % 깜빡임, 로봇 자취가 0.3–0.6 m 턱). `max_variance`
  는 100 유지 — 1.0 이면 finalize 커널이 20 초 안 본 셀을 무효화하고 점 하나로 재시드한다(실측 71 % 차단).
- `plugin_config.yaml`: slope `window_size` 3 → 5(2.5 cm 잡음에 27° 가 찍혔다), step `min_valid_count` 4 → 10,
  새 `median_size: 3`(`step_filter.py`: max−min 전에 3×3 median, 스파이크 셀 하나가 턱으로 읽히지 않게).
- `elevation_mapping_node.py`: 몸체 컷과 leg ring 이 박스 대신 `body_polygon`(even-odd, z 무관) 을 쓴다.
  leg ring 에 지면 기준이 없을 때 `sensor_height` 로 대체(실기: 몸 옆 0.3 m 링의 낮은 리턴 59 개/클라우드가
  0.1–0.4 m 스파이크로 융합돼 자취의 52 % 가 비주행). `body_prior`: pose 갱신마다 몸체 폴리곤 아래 셀에
  "서 있는 지면"(센서 z − sensor_height, 맵 중심 z 기준 상대값) 을 작은 분산으로 써 넣는다 — 라이다가 다시 재지
  않는 셀이다.
- `terrain_grid_node`: 임계값 이분 대신 graded 비용(`graded_free` 0.6 → 0, `graded_lethal` 0.2 → 100, 선형;
  카메라 비토 상한 유지). 몸체 폴리곤(+`body_margin` 0.10, 뒤 꼬리 `body_tail` 0.40, TF map→body_frame) 아래
  셀은 free 로 강제 — 로봇이 서 있는 곳은 정의상 주행 가능. 하류 `trinary_costmap: false` 필요.
- 실기 bag 감사(elevation_on_bag): footprint 에 비주행 셀이 든 경로 샘플 52 % → 34 %(매퍼/플러그인 보정) → 5 %
  (투표 prior). Isaac 시뮬: t30–t390 전 구간 도달.

### Fixed
- 없음.

## [v0.2.5] - 2026-10-06

`Dev v0.2.5` — **지형 발행 기본 10 Hz.**

### Changed
- `terrain_fps` 기본값 3.0 → 10.0 (`haechi_nav.launch.py`, `haechi.launch.py`,
  `haechi.yaml` 의 `elevation_map_terrain.fps`). 실기(haechi, localization + SAM-TP 동시,
  고아 프로세스 없이 재측정 2026-10-06): 메시지 하나의 지연은 같지만(중앙값 142 → 145 ms)
  발행 간격이 333 → 100 ms 라 코스트맵이 보는 평균 신선도 ≈310 → ≈195 ms, 최악 ≈475 → ≈245 ms.
  매퍼 CPU 35 → 44 %(코어 1개 기준).
- `semantic_safety_filter.persist_frames` 3 → 10. 카운터가 발행마다 하나씩 올라가므로
  10 Hz 에서 같은 약 1 s 지속성을 유지한다.

## [v0.2.4] - 2026-10-01

`Dev v0.2.4` — **로컬 코스트맵 /scan 제외, 조건부 시뮬 의존성, 새 보드 가이드.**

### Changed
- `gz_demo/package.xml`: 시뮬 전용 의존성(ros_gz_*, rviz2, grid_map_rviz_plugin, octomap_server2,
  nav2_bringup, rqt_image_view)에 `condition="$ELEVATION_GZ == 1"`. 로봇에서 `rosdep install` 이
  이들을 건너뛰고, 시뮬 머신은 `ELEVATION_GZ=1` 로 받는다. (ros_gz_sim 은 Humble 바이너리가 없어
  무조건 목록이면 로봇에서 rosdep 이 실패했다.)
- `HAECHI_BOARD.md` 1절 "의존성": rosdep, GPU 파이썬 휠, cudss 링커 경로, TensorRT 버전이 다르면
  엔진 재생성. 새 보드(TensorRT 10.3)에서 실제로 걸린 세 가지.
- `HAECHI_BOARD.md` 함정: PulseOS 보드의 GPU 클럭 고정(min=max=918 MHz)이 SAM-TP 추론에서 하드 리셋을
  일으킨다는 실측과 해제 한 줄, 부팅 oneshot 유닛.
- `HAECHI_BOARD.md`: 로컬 코스트맵 플러그인 기대값을 `[terrain_layer, inflation_layer]`로. navi_nav2
  `nav2_params_elevation.yaml`(chang_feature f793cdc)이 로컬 창에서 `obstacle_layer`(/scan)를 뺐다.
  근거는 실기 bag 실측: /scan의 원천이 로봇이 밟고 간 셀의 75 %를 찍고(z 바닥 40 cm 올려도 69 %),
  elevation 격자는 3.3 %. 전역 코스트맵·collision_monitor의 /scan은 유지.
### Removed
### Fixed
- `haechi_nav.launch.py` 의 `terrain_fps:=` 인자가 조용히 무시되던 버그. 하위
  `haechi.launch.py` 를 include 할 때 `"terrain_fps": "3.0"` 을 고정값으로 넘기고 있어서
  인자를 줘도 노드의 `publishers.elevation_map_terrain.fps` 는 3.0 이었다(설치된
  `config/setups/haechi/haechi.yaml` 을 고쳐도 런치 override 에 밀린다). 인자를 선언하고
  그대로 넘긴다. 기본값은 종전과 같은 3.0.
  실측(haechi, localization + SAM-TP 동시, 2026-09-30/10-01): 10 Hz 로 올리면 그리드 지연은
  232 → 181 ms(costmap 이 읽는 시점 평균 약 400 → 230 ms)로 줄고 elevation 노드는 감당한다
  (CPU 30~60 %, GPU 20~35 %, load 4 → 5~6). patchwork 컨테이너는 10 Hz 에서도 dense 프레임을
  한 장도 안 놓쳤다(`/patchworkpp/nonground` 300/300, 네 구성 모두). 다만 accumulator 구간이
  CPU 경합으로 +14 ms 늘어난다(dense 도착 74 → 88 ms). 처음엔 `/scan` 이 30 % 빠지는 것으로
  보였는데, 재측정 결과 그것은 elevation 과 무관한 patchwork 의 live 스캔 스킵(바닥 모델 무효 →
  `PublishLiveObstacles` 조기 반환)이었다 — elevation 을 끈 상태에서도 같은 자리에서 300 중
  52~126 개만 나오는 창이 있었고, 10 Hz 를 켠 상태에서 300/300 인 창도 있었다. 10 Hz 채택
  여부는 그 스킵 원인과 별개로 판단하면 된다.

## [v0.2.3] - 2026-09-28

`Dev v0.2.3` — **보드 안내서 축약.** `HAECHI_BOARD.md`를 설치·빌드·실행·확인·위치·함정 여섯 절로 줄였다.

## [v0.2.2] - 2026-09-28

`Dev v0.2.2` — **다리 링: 박스 여유 대신 "이미 잰 지면보다 8 cm 위" 규칙.**

### Changed
- mapper 파라미터 `leg_ring` [front, side, back](기본 [0.50, 0.15, 0.0]), `leg_rise`(0.08),
  `body_filter`(박스 컷 스위치, 박스 자체는 항상 전달). 링 안의 점은 그 셀(또는 미측정이면
  주변 0.1 m 유효 셀 중앙값)의 높이보다 leg_rise 위에 있을 때만 버린다. 지면·경사·riser는
  접근 중 이미 셀에 있어 남는다. `body_margin` 기본 0으로 복귀(실험용).
- 실측(같은 bag, 발밑 프로브): 로봇 셀 lethal 2.2%→1.6%, footprint 안 lethal 3.95%→2.61%,
  걸어간 지면 0–1 m 오판정 4.9%→3.3%, 발밑 unknown 11.9%→11.5%(박스 +0.15 m 방식은 14.3%로
  늘었음). 링만으로는(L1, 앞 0.25 m·유효 셀 전제) 효과가 없었고, 미측정 셀 주변 지면 대체와
  앞 0.5 m가 필요했다(보폭과 첫 관측이 경합).
- 보폭 실측: 박스 밖 다리 높이 점의 폭발은 앞 0~0.25 m에 몰리고 옆은 절반, 뒤는 없음. 0.3 m
  밖은 식생.
- 실기 프리셋(haechi_nav): 박스 컷 off(navi_lidar가 병합 시 컷), 링 on.
- gz_demo: Nav2 파라미터 변형 `gz_nav2_params_haechi.yaml`(프로파일 값 그대로),
  `gz_nav2_params_haechi_tuned.yaml`(cost_scaling 10); `gz_nav2.launch.py params:=`.

## [v0.2.1] - 2026-09-28

`Dev v0.2.1` — **발밑 lethal 귀속 실험 결과 반영: 자기몸 컷에 0.15 m 여유.**

### Changed
- `haechi.launch.py` `body_margin` 기본 0.15(신설 `dedup_voxel` 인자, 기본 0.02).
  실측(같은 bag): 여유 0일 때 로봇 셀 lethal 2.2%(17/776프레임, 15가 보행 중, 항 귀속
  step 10 / slope 6 / rough 1, 그 셀의 step 중앙값 0.20 m)이고 그 순간 박스 바로 바깥
  다리 높이 점이 중앙값 44개(평소 4개). 여유 0.15에서 1.5%, footprint 안 lethal 3.95%→2.0%,
  걸어간 지면 0–1 m 오판정 4.9%→3.3%. 남은 원인은 잔디가 아니라 보폭 중 다리다.
- `haechi_nav.launch.py`: navi_lidar 병합 컷이 있어도 mapper 컷을 여유 0.15로 켬,
  dedup은 끔(navi_lidar가 0.15 m voxel).

## [v0.2.0] - 2026-09-28

`Dev v0.2.0` — **실기 경로만 남긴 리팩토링(haechi-lean)과 SAM-TP 자산 통합.**

### Added
- `launch/haechi_nav.launch.py` — 실기 브링업(옥토맵 없음, body cut 끔, `lite:=true` 프리셋).
- `launch/haechi.launch.py` 인자 `gait`, `audit`, `geom_grid`, `veto_cost`, `map_length`,
  `terrain_fps`, `samtp_max_rate`, `body_margin`.
- `config/setups/haechi/plugin_config_gait.yaml` — stairs/ramp/drop 체인(`gait:=true`로 병합).
- `samtp/` — 모델 자산 fetch/검증(`fetch_assets.sh`, `SHA256SUMS`), 엔진 빌드
  (`build_engine.sh`), ONNX 내보내기(`export_samtp_onnx.py`). 파일은 GitHub Release
  `samtp-assets-v1`(ONNX 130 MB, Orin fp16 엔진 68 MB).
- `gz_demo/` — 새 패키지 `elevation_mapping_gz_demo`: Gazebo Fortress 벤치(월드, 시뮬 설정,
  stairs/nav_grid_fuse 노드, Nav2 시뮬 파라미터). 실기 빌드에서 제외.
- `HAECHI_BOARD.md` — 보드 설치·빌드·실행·확인 절차.
- 동등성 테스트 `tests/test_publish_path_equivalence.py`; `test_stairs_detect` 등록.

### Changed
- 발행 경로: 레이어당 회전 복사 1회 + pinned 호스트 전송 1회(기존 device copy 2, stream 생성 1,
  host copy 3). 바이트 동일.
- `plugin_manager`: 입력을 복사 대신 뷰로, arity·의존성 캐시, 설정 파일 배열 병합.
- `semantic_safety_filter`: 반경 마스크 1회 계산.
- `terrain_grid_node`: 필요한 2레이어만 변환, 제자리 컷, 셀당 해시 조회 제거. 출력 바이트 동일.
- `samtp_node`: heatmap은 구독자 있을 때만, CameraInfo/ChannelInfo 캐시, erosion GPU max-pool.
- 자기몸 컷을 mapper 콜백에 융합(`body_filter_min/max`, `dedup_voxel`); 별도 노드 제거.
- pose 타이머가 `update_pose_fps`를 따름.
- haechi 기본 terrain 발행 레이어 `[drivability, safety]`(audit/gait 모드에서 확장).
- 실측: 같은 bag에서 elevation 스택 CPU 합 97.8%→55.3%, mapper RSS 3.2 GB→1.0 GB,
  GR3D 51%→43%, 보드 RAM 7.1 GB→5.8 GB. 판정값은 기준 3회 밴드 안.

### Removed
- digging 플러그인 체인(inpainting, smooth, erosion, min/max, near_base_height,
  positive_spike, robot_centric)과 core 기본 설정의 그 체인.
- 포인트클라우드 시맨틱 fusion 5종, `custom_semantic_kernels`, 중복 이미지 커널.
- `map_initializer`(노드가 호출하지 않음), `traversability_polygon`, chainer 백엔드.
- save_map/load_map/masked_replace 서비스와 rosbag 코드. `clear_map`은 유지.
- turtlesim/menzi/synthetic/turtle_bot 설정과 런치, semantic_sensor, plane_segmentation,
  docs/benchmarks/docker/CI, 읽고 쓰지 않던 노드 파라미터 20여 개.
- `elevation_map_msgs`: Statistics.msg, CheckSafety.srv, Initialize.srv.

### Fixed
- `semantic_map.shift_map_xy`가 `elements_to_shift`를 새 배열로 굴려 놓고 버리던 버그(제자리 갱신).
- 시뮬 Nav2 파라미터: `trinary_costmap` 등 StaticLayer 값을 코스트맵 노드 수준으로 이동
  (플러그인 아래에서는 무시됨). 이제 무효인 `fatal` 런치 인자 제거.

## [v0.1.0] - 2026-09-28 (`baseline-c`, state-c e12348d)

- haechi 맵 프레임 `map`(LIO의 odom은 몸체 프레임), footprint 자기몸 컷, 한계값
  [45°, 0.30 m, 0.08], 카메라 거부 비용화(veto_cost 70), 지속성 K=3, 카메라 구제.
- 실기 bag 검증: 걸어간 지면 0–1 m 오판정 40%→5.6%, 4 s 뒤 자기 위치 통과 17%→69%.
