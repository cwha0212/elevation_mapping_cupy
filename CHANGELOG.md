# Changelog

haechi 포크(elevation_mapping_cupy)의 주요 변경사항을 기록한다. 형식은
[Keep a Changelog](https://keepachangelog.com/), 버전은 [SemVer](https://semver.org/)를
따른다. 브랜치 흐름은 NAVI 모노레포와 같다: 작업은 `chang_feature`, 통합은 `dev`
(`Dev vX.Y.Z — … 반영` 머지 커밋), 릴리스는 `main`. 상류(leggedrobotics)의 이력은
`original-ros2`/`ros2` 브랜치에 남아 있다.

## [Unreleased]

**걸어서 넘은 경사로를 계단처럼 등록 (매핑 시 `stairs_fit`).** 경사로가 `map_stairs.yaml` 에 계단과 같은 flight 형식으로
들어가므로, 지도 굽기(`map_terrain` lane 비용 8–45)와 주행 시 prior(`terrain_grid_node` 비용 8, scan filter, reclear)는 기존
계단 코드가 그대로 처리한다. C++·launch·Nav2·NAVI 변경 없음. `stairs.yaml` `stairs_fit.ramps: false` 이면 v0.3.2 와 같다.

### Added
- 경사로 lane (`ramps: true`): 계단과 같은 궤적 규칙(발 높이 기울기 > 0.2, 0.6 m 이상)으로 찾은 면마다 lane 표면점에 최소제곱
  평면을 맞춘다. 잔차 RMS T 가 `rise_min/√12` = 0.029 m 미만이면 경사로로 등록한다. 단 높이 r 인 계단은 평균 경사면에서 ±r/2
  톱니로 벗어나 요철 표준편차가 r/√12 이므로, T 가 이보다 작으면 등록 가능한 어떤 계단보다도 매끈한 면이다. 실측: 경사로
  0.012–0.022 m, 계단 14면 ≥ 0.036 m(lidar 번짐으로 이론값보다 약 20 % 낮게 나온다).
  - 기하는 모두 평면에서 구한다: 경사 θ = atan|∇z|, 오르막 축 = ∇z/|∇z|, 시작·끝 = 평면과 아래·위 수평면(표면점 높이)의
    교선, 폭 = 걸은 선 주변에서 표면이 평면에 붙어 있는(|z − 평면| ≤ clip(3T, 0.04, 0.08)) 연속 측방 구간. 연석은 평면 위로
    솟아 있어 lane 밖에 남는다(그대로 장애물).
  - 항목 키: `kind: ramp`, `plane`, `slope_deg`, `plane_rms`, `floor_rms`, `lateral_margin` 0.10(= scan filter `dilate_cells` 2
    × 0.05). 호환 키 `s0` = 시작, `n` 2, `tread` = 길이 − 0.20, `rise` = H/2 이므로, 기존 끝 공식 s0 + (n−1)·tread + 0.20 이
    경사로의 끝과 정확히 같다(공식을 복제한 소비자가 그대로 읽는다).
  - 평면 판정(T)이 경사로라고 하지 않은 면은 기존 계단 경로(`fit_flight`)로 가고, 거기서 "plain ramp" 면 v0.3.2 처럼
    미등록(`not_registered_ramp`)으로 남는다. 새 코드는 면 단위 try/except 라 예외가 나면 그 면만 v0.3.2 경로로 간다.
- 둔덕 꼭대기 (`top_to`): 한 면을 올라가 바로 마주보는 면(축 cos < −cos25°)으로 내려갔고, 두 꼭대기 높이차 < 0.3 m, 간격
  0.2 m–`max_landing` 2.5 m, 측방 겹침 ≥ 0.5 m 이면, `stairs_raster` 가 두 꼭대기 모서리 사이 사각형을 landing 처럼 구간에
  넣는다(없으면 계단 둔덕 꼭대기에서 6.7 m 우회).
- 좁은 계단의 실시간 여유: 폭 W < 1.32 m 인 계단 flight 에만 `lateral_margin` = clip((W − `strip_min` 0.82)/2, 0.10, 0.25)를
  쓴다(0.82 = 로봇 내접원 지름 0.62 + 양쪽 0.10; 비용 8 띠 W − 2m 에 내접원이 들어간다). `stairs_raster` 는 min(노드 값,
  flight 값). 폭 1.32 m 이상 계단은 키가 없어 v0.3.2 와 같다(기존 1F 계단 1.9–4.1 m 는 대상 아님).

### Changed
- `stairs_fit` 면 병합 (`ramps: true`): 한 면은 단조 함수 z(s) 의 그래프이므로 같은 면을 걸은 두 traversal 은 오르막 방향이
  같고(부호 있는 cos > cos25°, 기존 |cos|) 축 방향 구간이 겹쳐야 한다(신규). 일직선 위 두 둔덕의 네 면(↑↓↑↓)이 7.9 m flight
  하나로 합쳐져 궤적 fallback 으로 가던 것.
- 같은 조건에서 둔덕의 면들을 보조하는 두 규칙(둘 다 새 상수 없음):
  - `chain_flights(strict)`: 한 staircase 의 이어지는 flight 는 높이 구간이 쌓여 있어 한 층만 공유한다. 높이 구간이 작은 쪽의
    30 % 넘게 겹치는 두 flight(같은 둔덕의 두 면, 한 층 위의 둔덕들)는 나란히 놓인 것이므로 잇지 않는다(`_same_flight` 의 높이
    기준과 같다). 없으면 0.3 m 미만 둔덕의 면들이 한 staircase 로 이어져 층 높이가 틀리고 한 면이 빠졌다.
  - 면의 위·아래 층 높이(걸음 끝 앞뒤 4 s 평지 발 높이의 중앙값)에 그 면을 걸은 중간 높이보다 위/아래 표본만 쓴다. 꼭대기가
    짧거나 빨리 지나가면 창이 둔덕 너머 바닥에 닿아 H ≈ 0 으로 계단 면이 빠졌다(이 bag 기록의 꼭대기 0.54 m, 또는 1.8 배 속도).
- `stairs_raster`: 같은 staircase 의 flight 사이 landing 은 두 flight 각자의 띠의 교집합(새 키가 없으면 기존 식과 같다). 둔덕
  꼭대기 사각형의 꼭짓점 순서는 측방 축의 방향으로 정한다(모서리 거리로 정하면 옆으로 어긋난 둔덕에서 자기 교차).
- `scripts/stairs_fit.py` 요약 줄: `registered N flights …` 뒤에 `[k of them ramp lanes, h hump tops]`. NAVI 가 읽는 접두는 그대로;
  NAVI 에 표시되는 flight 수에 경사로가 포함된다.

### 검증
- 회귀: 저장된 매핑 기록 3종(1F 실기·1F 시뮬·계단 없는 ds1020)에서 flight·staircase 가 v0.3.2 와 동일(6/2, 6/2, 0).
- 실 bag `~/map`(2026-11-23, 계단 둔덕 H 0.50 m + 21–22° 경사로 둔덕)을 매핑 경로(`mapping_bag`)로 재생: traversal 4 →
  flight 4 — 계단 2(3단, 폭 1.05/1.15 m, 실시간 여유 0.115/0.165 m), 경사로 2(21.1°/22.2°, 길이 1.59/1.52 m, 폭 1.00/1.00 m,
  T 0.015/0.022 m), 꼭대기 2. `map_terrain` 에서 경사면을 찍은 SLAM 벽 118 셀을 lane 비용으로 덮었고, Nav2 전역 costmap 모사
  경로가 두 둔덕을 lane 중앙으로 지난다(10.2 m). 주행 시 prior(비용 8)가 매핑 궤적 중심을 계단 둔덕 79/79, 경사로 둔덕
  115/116 표본에서 덮는다.
- 적대적 리뷰(리뷰어 3 + 검증자 6)에서 확인된 5건을 반영했다: 위 둔덕 보조 규칙 2개, raster 2개, 그리고 lane 판정식이 "plain ramp"
  라 한 면을 T 기준 없이 평면으로 강제 등록하던 경로 삭제(실제 계단의 lane 판정 오작동 때 3 m 계단이 0.45 m "ramp" 로 등록됐다).
  경사로 lane 은 걸은 선을 포함해야 한다(5 cm 허용, 아니면 계단 경로) — 계단 바로 옆 경사로가 그 계단 면으로 등록되지 않게.
  수정 뒤 회귀 3종 IDENTICAL, 둔덕 변형(꼭대기 0.54 m, 1.8 배 속도, 높이 0.75 배) 모두 flight 4·꼭대기 2.

### 한계
- 이미 저장된 실기 지도는 다시 구울 수 없다(NAVI 가 저장 뒤 기록을 지운다). 새 코드로 한 번 다시 매핑해야 적용된다.
- 약 14° 미만 경사는 탐지 규칙(궤적 기울기 0.2) 아래라 등록되지 않는다(그런 경사는 실시간 판정만으로 비용 0).
- T 의 경계는 엄밀하지 않다: 단 높이 약 0.10–0.11 m 의 낮은 계단 면은 T 가 0.029 m 아래로 나와 경사로 lane 으로 등록될 수
  있다(통행 lane 으로는 등록되며 띠가 오히려 넓다; `kind` 를 읽는 소비자는 없다).
- 등록된 경사로 위의 물체는 계단과 똑같이 지형·scan 양쪽에서 보이지 않는다. 경사로 측면 벽은 추가하지 않는다; 연석이
  SLAM 에 벽으로 안 찍힌 구간은 prior 비용으로만 남는다.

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
