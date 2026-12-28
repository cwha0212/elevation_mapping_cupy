# Drop guard 설계: haechi가 0.30 m 이상 낙차에서 떨어지지 않게 하기

- 작성 2026-12-10. 상태는 설계안이며 아직 구현하지 않았다. 바꿀 수 있는 것은 이 저장소뿐이다. `~/navi_ws/src/NAVI`, `navi_nav2`(Nav2 params, patchwork, MPPI)는 수정하지 않고, 실기에서 명령을 실행하지 않는다.
- 단위 규칙은 길이 m, 시간 s, 속도 m/s, 각 rad이다. 설정에서 deg를 쓰는 값만 이름에 `_deg`를 붙이고, 셀 개수는 `cells`로 적는다. 매퍼 z는 맵 중심(lidar_frame) 기준 상대 높이다. `h = elevation + sensor_height`는 로봇이 선 지면 기준 높이다. 두 값을 섞지 않는다.
- 2026-12-22 정리: 그림 파일(`docs/img/`, 64개)과 수동 점검 스크립트(`tests/node_check_*.py`)는 저장소에서 뺐다. 본문의 `docs/img/…` 경로는 `~/data/council_1222_backup/elevation/untracked.tgz` 안의 같은 경로다(18장).

## 0. 결론
1. 매퍼 GPU 플러그인 `drop_filter`(레이어 `drop`)를 둔다. 로봇 높이의 가장자리 너머에 0.30 m 이상 낮은 면이 있거나 upper_bound가 그것을 증명하면, 가장자리 띠에 낙하 높이[m]를 쓴다. 평탄하게 다시 관측된 셀은 0.0, 그 밖의 셀은 NaN이다. drivability 입력에는 넣지 않는다.
2. `terrain_grid_node`는 drop 셀(라이브와 메모리)을 로컬 그리드에서 lethal로 만든다. 현재 Nav2 footprint 안은 절대 막지 않아 후진할 수 있다. footprint 둘레 0.04 m 링 안에서는 직전 프레임에 lethal이던 셀만 유지(latch)해서 앞으로 조금씩 밀고 들어가는 것을 막는다. 진단 토픽 `/terrain/drop_grid`를 발행한다.
3. `terrain_global_node`는 drop grid를 /map 격자에서 투표로 기억한다. 2 s 안에 5표가 모이면 확정하고, 평탄 재관측 5표가 모이면 해제하며, z 점프가 나면 10 s 동안 확정하지 않는다. 확정 셀만 `/terrain/global_grid`에서 **100**이 되고 일반 lethal은 그대로 99다. 메모리 crop은 `/terrain/drop_memory`로 로컬에 돌려준다.
4. 등록 계단과 경사로: `stairs_prior_publisher`가 flight 전체 폭 footprint를 `/terrain/stairs_lane`으로 발행한다. 그 안의 drop은 로봇에서 1.0 m 이내일 때만 로컬에 적용하고 메모리에는 넣지 않는다.
5. 런치 인자는 `drop_guard:=true|false|log` 하나이고 기본값은 true다. false면 기존 동작과 같다. log는 계산과 진단만 하고 costmap은 바꾸지 않는다.

## 1. 현재 구조 (읽은 코드 기준)
| 단계 | 주기 | 하는 일 |
|---|---|---|
| 매퍼 `elevation_map_terrain` | 10 Hz (`terrain_fps`) | map 10 m @0.05 m, 발행 200x200, 레이어 `drivability`,`safety`. 플러그인은 요청된 레이어만 lazy 계산 (`PluginManager.update_with_name`) |
| `terrain_grid_node.cpp` | 메시지마다 | safety<0.4 → 0(lethal), NaN → −1. `applyStairs`(prior≥50 → cost 8) → `clearBody`(몸 폴리곤 + body_margin 0.10 m, sim 0.30 m, 뒤 0.40 m → free) → `dropSpeckles` → `/terrain/local_grid`. Nav2 local StaticLayer에서 −1은 FREE, 100은 LETHAL |
| `terrain_global_node.py` | 입력 10 Hz, 발행 1 Hz | /map 격자에 집계(judge_radius 4.0 m, lethal_votes 2). 창 안의 unknown은 기억을 지운다. 일반 lethal은 `lethal_as` 99(→251, NavFn 통과 가능), prior cap 89 |

원인: 가장자리 너머는 LiDAR 그림자라 unknown이다. 로컬에서는 FREE, 글로벌에서는 allow_unknown이 된다. step_filter는 양쪽이 다 관측되어야 동작한다. 가장자리에 다가가면 clearBody가 옆과 뒤의 띠를 지운다. 기존 실험(Run B/C/F, 메모리 `drop-edge-rule-review`)에서 drop을 drivability에 섞으면 일반 lethal과 구분할 수 없었고(Run B 추락), 모든 lethal을 100으로 하면 좁은 길이 막혔다(Run C/F).

## 2. 데이터 흐름
```
mapper(GPU) drop_filter ─'drop'[m|0|NaN]─> terrain_grid_node ── /terrain/local_grid (drop=0 cut → 100)
                                           │  live + memory, lane gate, F/E/latch
stairs_prior_publisher ─/terrain/stairs_lane─┘  └─ /terrain/drop_grid (100/50/0/-1, origin.z=로봇 z) ─> terrain_global_node
terrain_grid_node <─ /terrain/drop_memory (crop 5 Hz) ── DropMemory ── /terrain/global_grid (확정=100, 1 Hz)
```

## 3. A. 검출: `drop_filter` 플러그인
입력 레이어는 `layer_names.index()`로 찾는다. E=elevation, V=is_valid, T=time(마지막 융합 측정 이후 s), U=upper_bound, B=is_upper_bound, S=sample_count. 출력은 float32 n×n이다.
```
known(c)  = V(c) > 0.5 ;  h(c) = E(c) + sensor_height ;  d = 8방향, s = res 또는 res*sqrt2
edge_ok(e,d) = known(e) and S(e) >= edge_min_samples and |h(e)| <= level_band
               and known(e-2d) and |h(e-2d) - h(e)| <= back_step            # 얇은 낮은 벽 윗면 배제
K1 (셀 e, 방향 d, j = 1..floor(max_run/s)):  c = e + j d,  δ = j s
   known(c):  dz = h(e) - h(c)
       dz >= min_drop  → (T(c) <= low_max_age and consistent(e,δ,dz)) 이면 후보(dz). 어느 쪽이든 break
       dz >= face_min and dz >= face_slope*δ → continue        # 절벽 면에 걸린 중간 높이 셀
       그 밖 → break                                            # 걸을 수 있는 연속면 또는 더 높은 면
   unknown(c): use_upper_bound and B(c)>0.5 and h(e)-(U(c)+sensor_height) >= min_drop → 후보, break. 아니면 continue
   consistent = x_e < consistency_min_range  or  δ >= consistency * x_e * dz / S_e
               (x_e = 맵 중심에서 e까지 수평거리 m, S_e = -E(e) m, S_e <= 0.05이면 false)
K2 (후보가 있는 e, D_e = 후보 dz의 최대): atomicMax(float 비트를 int로)로 띠를 scatter
   e 자신. up: e - m d (m=1..n_up)이 known이고 |h-h(e)| <= back_step.
   down: e + m d (m=1..n_down)이 unknown이거나 h(e)-h(c) >= face_min인 동안.
   n_up = max(1, round(band_up/s)), n_down = ceil(band_down/s)
K3 out(c) = band(c) > 0 이면 band(c)                           # 낙하 높이 m
          아니면, known, S >= release_min_samples, release_radius 안의 셀이 모두 known이고
          |h - h(c)| <= release_step 이면 0.0                  # 해제 근거 (높이 게이트 없음: 계단 디딤판, 아래층도 해제 가능)
          그 밖은 NaN
```
- 왜 이 방식인가. 그림자 길이는 L = x_e·D/S_e다. upper_bound는 그림자 셀을 지나간 광선의 최저 높이이고 항상 실제 면보다 위에 있다. 그래서 `h(e) − ub ≥ 0.30`이면 아래층을 보지 않아도 낙차가 증명된다. δ ≥ 0.41·x_e 지점부터 증명되므로 1.2 m 높이도 미리 잡는다. ub 근거 D는 실제 낙차의 하한이므로, 0.30 m 미만인 단 하나짜리 턱은 절대 잡히지 않는다.
- 낮은 벽이나 화분 그림자: 높은 쪽 끝이 level_band(0.25 m) 밖이면 edge가 될 수 없다. 0.25 m 이하인 낮은 벽은 D<0.30이고, back_step 검사가 얇은 윗면을 거른다.
- 계단을 위에서 볼 때(경사 0.57)는 광선 경사 S_e/x_e가 계단 경사보다 작은 원거리(약 1.3 m 이상)에서 드롭처럼 보인다. 이것은 의도된 동작이고 E에서 lane으로 처리한다. 근거리에서는 다음 디딤판이 보이고, dz<0.30이며 face_slope 조건(60°)에 걸리지 않아 break한다.
- 구현: 커널 2개, 모두 raw 파라미터인 `cp.ElementwiseKernel`을 `size=n*n`으로 호출한다. 1번은 K1+K2를 계산해 `band`(0으로 초기화)에 쓰고, 2번은 K3다. 비용은 셀 4만 × (8×50 + 8×8) 읽기 ≈ 2천만 회다. Orin NX에서 1~2 ms 정도로 추정하며(가정 A6), drop_guard가 켜져 레이어를 요청할 때만 계산된다.
- 파라미터 검증은 `__init__`에서 한다. min_drop, level_band, sensor_height, max_run, band_down 중 하나라도 0 이하이거나 `release_step >= min_drop`이면 `ValueError`를 던진다. 매퍼가 시작 시 죽어야 설정 오류가 드러난다.

## 4. B. 데이터 경로
- 매퍼: `drop`은 `publishers.elevation_map_terrain.layers`에 drop_guard가 켜졌을 때만 들어간다. 메시지가 200×200×4 B = 160 KB 늘어나 10 Hz 기준 1.6 MB/s 더 쓴다.
- `terrain_grid_node`는 같은 GridMap 메시지에서 `drop`을 읽어(safety와 동기) 로컬에 적용하고(6절), `/terrain/drop_grid`(OccupancyGrid, map frame, 로컬 창 geometry)를 10 Hz로 발행한다. 값은 다음과 같다.
  - **100**: lane 밖의 라이브 drop이며 메모리에 넣을 수 있다.
  - **50**: lane 안의 drop이며 로컬 전용이다.
  - **0**: 해제 근거.
  - **−1**: 정보 없음.
  - `info.origin.position.z`에는 이 프레임 TF의 lidar_frame z[m]를 쓴다. z 점프 검출용이다.
- `terrain_global_node`는 drop grid를 `DropMemory`(5절)에 넣는다. `publish()`에서는 기존 병합 뒤에 `out[mem.confirmed] = 100`을 한다. drop만 벽(100 → 254, 인플레이션 적용)이 되고, 기존 `lethal_as`(99)와 prior cap(89) 규칙은 그대로다. 로컬 그리드에 적용된 drop 셀은 기존 집계로도 들어가 99가 된다. 확정 전이나 lane 셀은 99로 비용만 높다.

## 5. C. 메모리: `haechi_terrain/drop_memory.py` (numpy만 사용, ROS 없음)
`DropMemory(ox, oy, res, width, height, judge_radius=4.0, confirm_votes=5, confirm_window_s=2.0, release_votes=5, jump_dz=0.15, jump_rate=1.0, jump_hold_s=10.0, forget_s=0.0)`
- 배열(/map 격자 H×W): `votes` uint8, `rel` uint8, `confirmed` bool, `t_first` float32, `t_last` float32. 셀당 11 B로, ds1020 2.6 M 셀이면 약 29 MB다. 시각은 첫 update의 t를 `t0`로 빼서 저장한다. float32에 epoch 초를 그대로 넣으면 해상도가 128 s가 된다.
- `update(grid, gox, goy, gres, robot_z, t) -> dict`. grid는 int8 h×w(행이 y)이고 t는 메시지 stamp[s]다.
  1. t가 이전보다 작으면(bag이나 sim 리셋) `reset()` 후 WARN을 남기고 계속한다. robot_z가 유한하면 점프를 판정한다. `dz=|z−z_prev|`, `dt=t−t_prev`일 때 `dz ≥ jump_dz` 그리고 `dz ≥ jump_rate·dt`이면 `hold_until=t+jump_hold_s`로 두고 `votes[:]=0`으로 후보를 버린다. 계단 하강(0.17 m/0.5 s = 0.34 m/s)은 점프가 아니다.
  2. 로컬 셀 중심을 전역 인덱스로 바꾼다. 창 중심에서 judge_radius 안의 셀만 쓴다. `np.unique(..., return_inverse=True)`와 `np.bincount`로 전역 셀마다 n100(값 100인 하위 셀 수)과 n0(값 0인 하위 셀 수)를 센다. H·W 크기 bincount는 쓰지 않는다.
  3. 드롭 근거(n100>0): hold 중이면 무시한다. 아니면 `votes==0` 또는 `t−t_first>confirm_window_s`일 때 `votes=1, t_first=t`, 그 밖에는 `votes+=1`(255에서 포화). `rel=0, t_last=t`로 두고 `votes ≥ confirm_votes`이면 `confirmed=True`다.
  4. 해제 근거(n100==0, n0>0): `votes=0, rel+=1`. `confirmed`이고 `rel ≥ release_votes`이면 해제하고 `rel=0`이다. 해제는 hold 중에도 허용한다.
  5. `forget_s>0`이면 1 s에 한 번 `confirmed & (t−t_last>forget_s)`를 해제한다.
  6. 반환값은 `{drop, level, confirmed_new, released, jump, frozen, dz, dt}`이다.
- `crop(cx, cy, size)`는 `(int8 배열, x0, y0)`를 돌려준다. 값은 확정 100, 창 안의 후보 30, 그 밖 −1이고 격자 경계에서 자른다. `confirmed`는 publish용 bool 배열 속성이다. `reset()`은 모든 배열과 hold를 비운다.
- 일부러 넣지 않은 것: "창 안 unknown이면 삭제"(terr 규칙)는 넣지 않는다. 그림자는 원래 unknown이기 때문이다. 로봇이 갇혔을 때 자동 해제(pocket)도 넣지 않는다(13절).

| 선택 | 실패 모드 | 대응 |
|---|---|---|
| 2 s 안 5표 확정 | 지나가는 노이즈 1~4 프레임은 확정 못 함. 실제 가장자리는 0.5 s 늦게 기억 | 그동안 라이브가 로컬을 막는다 |
| 평탄 재관측 5표 해제 | 가장자리와 그 바로 뒤 셀은 이웃에 그림자나 낙차가 있어 해제되지 않는다. 아래층 띠는 아래에서 보면 해제된다 | 의도한 동작. 위쪽 선 2셀이면 글로벌 벽(인플레이션 0.31 m)으로 충분 |
| z 점프 hold 10 s | hold 중 새 낙차는 로컬(라이브)만 보호 | 확정된 기억은 유지 |
| forget_s 기본 0 | 거짓 벽이 재관측 전까지 남음 | 재관측 해제, `/terrain/global_grid/reset`(drop 메모리도 비움) |
| ub 경로는 freshness 없음 | z 점프 뒤 거짓 라이브 드롭이 셀이 측정될 때까지 남아 로봇이 멈출 수 있다(fail-safe 방향) | hold로 메모리 오염 차단 |

## 6. D. 가장자리 근처 로컬 동작 (`terrain_grid_node::applyDrop`)
폴리곤은 lidar_frame의 body_polygon(런치가 profile footprint와 odom_2d_to_base_link로 만든 것으로, x −0.53..0.77, y −0.385..0.175 m)을 꼭짓점 부호대로 키운다(`clearBody`와 같은 방식).
- **F** (Nav2 footprint): 옆과 뒤 +padding 0.03, 앞(+x) +padding+front 0.28이다. x −0.56..1.05, y −0.415..0.205.
- **E** (제외 영역): F에 ring 0.04를 더한다. x −0.60..1.09, y −0.455..0.245.
- 후보 Dc는 (라이브 drop에서 lane 게이트와 클러스터 제거를 거친 것) ∪ (메모리 crop==100이고 lane 밖인 것)이다. 적용 집합은 **A = {c∈Dc : c∉E} ∪ {c∈Dc : c∈E∖F, key(c)∈latch}**이고, `cut=0`(lethal)으로 만든 뒤 `latch ← key(A)`로 갱신한다. key는 `(floor(x/res)<<32) | (uint32)floor(y/res)`이며 `std::unordered_set<int64_t>`에 담는다.
- 성질:
  1. F 안은 절대 lethal이 아니다. 현재 자세가 충돌 상태가 아니므로 MPPI가 실패하지 않고, vx_min −0.35 m/s로 후진하거나 회전해서 벗어날 수 있다. lethal 셀 중심은 F 바깥선에서 0.04 m 넘게 떨어져 있어 셀 경계 여유가 0.015 m다(가정 A4).
  2. 앞으로 밀고 들어가는 양은 링 폭 + 위치 지터 정도로 제한된다. 링 안의 latch 셀은 lethal이라 MPPI가 그 셀로 들어가지 않는다. 링 안에 새로 생긴 빈 칸 셀은 한 번만 들어갈 수 있고, 그다음 셀은 E 밖이라 lethal이었으므로 latch되어 있다.
  3. 정지 위치: footprint 앞(1.05)이 띠 시작(가장자리 −0.05)에 닿으면 멈춘다. 그때 물리 몸 앞(0.77)은 가장자리에서 0.30 m 이상 떨어져 있다. band_down 0.40 m ≥ (0.28 + 0.04 + 셀 0.05)이므로 몸이 이미 가장자리에 와 있어도 E 너머에 lethal이 남는다.
- clearBody와의 관계: applyDrop은 clearBody와 dropSpeckles **다음**에 실행된다. clearBody가 지운 옆과 뒤 띠(margin 0.10 또는 0.30, tail 0.40)는 E 밖이면 다시 lethal이 된다. 이것이 Run B의 뒤로 추락하던 문제를 고친다. 그림자가 바닥으로 바뀌는 경우(근거리에서 아래층이 보이면) K1의 known-low 경로가 계속 잡는다. 3 s가 지나 낡으면 메모리가 이어받는다.
- 클러스터: 라이브 drop 셀이 8-연결로 `drop_min_cluster`(15 cells) 미만이면 버린다. 가장자리 셀 하나가 만드는 띠가 10~11 cells이므로, 가장자리 셀이 2개 이상 이어져야 남는다.
- log 모드(`drop_apply=false`): cut, latch, blind 폴백을 모두 건드리지 않고 drop_grid만 발행한다.

## 7. E. 계단과 경사로
- lane 영역은 `/terrain/stairs_lane`에서 값이 50 이상인 셀이다. flight마다 s∈[s0−flight_margin, s_end+flight_margin], l∈[l_lo, l_hi](맞춘 전체 폭, flight_margin 0.3 m)이다. landing, end_margin(1.0 m), hump top 사이 구간은 lane이 아니므로 일반 규칙을 따른다.
- lane 안의 라이브 drop은 drop grid에 50으로 내고 메모리에 넣지 않는다. 로컬에는 셀 중심이 lidar_frame 원점에서 `drop_lane_near` 1.0 m 이내일 때만 적용한다. 1.0 m ≈ 0.74/tan 35°로, 35° 이하 계단이라면 디딤판이 보이는 거리다. 그 안에서 남는 drop은 실제 옆 낭떠러지다.

| 경우 | 결과 |
|---|---|
| 등록 flight를 위에서 내려감 | 원거리 드롭 띠는 lane 안에 있고 1.0 m 밖이므로 무시한다. 앞 디딤판은 E 안이거나 근거리에서 보인다. 글로벌 경로는 영향 없음 |
| 옆이 열린 계단 (맞춘 flight) | 옆 낭떠러지는 l_lo/l_hi 밖이므로 일반 규칙이 적용된다(로컬, 메모리, 글로벌 100). 로봇 높이 ±0.25 m 안의 디딤판 옆면이 대상이다 |
| live strip이 허공에 걸침 (trajectory-only ±0.55, landing 끝) | lane 안의 옆쪽은 1.0 m 이내에서만 lethal이다(잔여 위험). landing이나 end_margin은 lane 밖이므로 완전히 보호된다 |
| 등록 안 된 계단 하강 | 원거리에서 확정되어 벽이 된다. 근거리에서 디딤판이 보이면 디딤판 중앙(5×5 이웃 단차 ≤ release_step 0.20 m)에서 해제 근거가 나와 풀린다. 단, 0.20 m를 넘는 단차의 계단은 막힌 채로 남는다(fail-safe 정지) |
| 경사로 | 등록되어 있으면 lane이다. 등록 안 된 내리막(경사 0.36 이하)은 x<2 m에서 보이며, release_step/0.10 m 기준 63° 이하이면 해제된다. 경사면 옆 가장자리는 로봇 높이 ±0.25 m 안에서만 잡힌다 |
| 0.30 m 미만 턱이나 연석 | 검출되지 않는다. ub 근거 D는 실제 낙차의 하한이고, known-low는 dz<0.30이다. 기존 step과 stair_step 규칙이 그대로 적용된다 |

## 8. F. 파라미터, 스위치, 진단
| 이름 | 기본값 | 단위 | 위치 |
|---|---|---|---|
| min_drop / level_band / sensor_height(profile과 같아야 함) | 0.30 / 0.25 / 0.74 | m | plugin_config.yaml `drop_filter.extra_params` |
| max_run / band_up / band_down | 2.5 / 0.05 / 0.40 | m | 〃 |
| edge_min_samples / release_min_samples | 2 / 3 | 회 | 〃 |
| back_step / face_min / face_slope | 0.10 m / 0.05 m / 1.73 (tan 60°, 무차원) | | 〃 |
| low_max_age / use_upper_bound | 3.0 s / True | | 〃 |
| consistency / consistency_min_range | 0.5 (무차원) / 1.5 m | | 〃 |
| release_radius / release_step | 0.10 / 0.20 | m | 〃 |
| drop_lane_near / drop_clear_ring | 1.0 / 0.04 | m | stairs.yaml `terrain_grid_node` |
| drop_min_cluster | 15 | cells | 〃 |
| drop_memory_stale_warn / drop_missing_timeout | 2.0 / 1.0 | s | 〃 |
| drop_clear_padding / drop_clear_front | 0.03 / 0.25 | m | 런치가 profile `footprint_padding` / `footprint_front_extension`(없으면 `collision_stop_margin`, 그것도 없으면 0.25)에서 읽는다 |
| drop_judge_radius / drop_confirm_votes / drop_confirm_window_s | 4.0 m / 5 / 2.0 s | | stairs.yaml 새 섹션 `terrain_global_node` |
| drop_release_votes / drop_jump_dz / drop_jump_rate / drop_jump_hold_s | 5 / 0.15 m / 1.0 m/s / 10.0 s | | 〃 |
| drop_forget_s / drop_memory_rate_hz / drop_memory_crop | 0.0 s(끔) / 5.0 Hz / 10.5 m | | 〃 |
| lane_topic | /terrain/stairs_lane | | stairs.yaml `stairs_prior_publisher` |

- 스위치 `drop_guard`: `true`/`1`이면 적용, `log`이면 계산과 진단만, `false`/`0`이면 꺼진다. 꺼지면 `drop` 레이어를 요청하지 않으므로 플러그인이 계산되지 않는다. `drop_layer=''`이면 terrain_grid_node가 기존 코드 경로로 돌고, `drop_topic=''`이면 terrain_global_node가 메모리를 만들지 않는다.
- 진단 토픽(레코더 구독용):
  - `/terrain/drop_grid`: 10 Hz, 4절 값.
  - `/terrain/drop_memory`: 5 Hz, 100 확정 / 30 후보 / −1.
  - GridMap `drop` 레이어: m, 0, NaN.
- 로그:
  - terrain_grid_node 시작 INFO: `drop guard: layer 'drop' apply=%d memory='%s' lane='%s' clear padding %.2f front %.2f ring %.2f m`
  - 30 grid마다 INFO: `drop: live %zu (lane %zu, lane-near %zu, speckle %zu), memory %zu, applied %zu (ring-latched %zu), level %zu`
  - WARN 5 s 스로틀: `drop guard: memory '%s' stale %.1f s (last crop kept)`, `drop guard: no TF %s -> %s, drop not applied`
  - ERROR 5 s 스로틀: `drop guard: layer 'drop' missing %.1f s -> unknown cells lethal outside the footprint (fail-safe)`
  - terrain_global_node 시작 INFO: `drop memory: %s -> confirm %d/%.1f s, release %d, apply %s`
  - WARN: `drop memory: z jump %.2f m in %.2f s -> no confirmations for %.0f s`, `drop memory: time went backwards, cleared`
  - 100 update마다 INFO: `drop memory: confirmed %d cells (%.1f m^2), candidates %d, +%d/-%d`, 리셋 시 `drop memory cleared`

## 9. G. 파일별 변경 (경로는 `elevation_mapping_cupy/` 패키지 기준)
1. `elevation_mapping_cupy/plugins/drop_filter.py`: 추적되지 않는 프로토타입을 **통째로 교체**한다. `class DropFilter(PluginBase)`이고 `__init__(cell_n, resolution, <8절 파라미터>, **kwargs)`, `__call__(self, elevation_map, layer_names, plugin_layers, plugin_layer_names, semantic_map, semantic_layer_names, *args, **kwargs)`다. 파라미터가 8개라 rotation이 *args로 들어간다. 3절 커널 2개를 두고, 출력 앞에 단위와 의미(m, 0.0, NaN)를 docstring으로 적는다.
2. `config/setups/haechi/plugin_config.yaml`: 파일 끝에 `drop_filter:` 섹션을 추가한다(`enable: True`, `fill_nan: False`, `is_height_layer: False`, `layer_name: "drop"`, extra_params는 8절). drivability의 `layers`에는 **넣지 않는다**는 주석을 단다.
3. `src/terrain_grid_node.cpp`:
   - 생성자에서 파라미터를 선언한다: `drop_layer`(""), `drop_apply`(true), `drop_output_topic`("/terrain/drop_grid"), `drop_memory_topic`(""), `drop_lane_topic`(""), 8절 수치. `drop_layer`가 비어 있지 않을 때만 퍼블리셔와 구독을 만든다. memory 구독은 reliable, volatile, depth 1이고 lane 구독은 transient_local, reliable이다(`prior_sub_`와 같음).
   - `struct Pose2 {double x, y, z, yaw;}`와 `bool lookupPose(const std::string & frame, Pose2 &)`를 추가한다. 기존 clearBody의 TF 코드를 옮긴 것이다. onGridMap에서 한 번만 조회해 clearBody(pose)와 applyDrop(pose)에 넘긴다.
   - 폴리곤 도우미 `grow(side, front, back)`(map frame 꼭짓점 반환)와 `inside()`(기존 even-odd 루프)를 분리한다.
   - `wanted`에 `drop_layer_`를 추가한다. 메시지에 없으면 grid_map이 조용히 건너뛰므로 `map.exists`로 판단한다.
   - 호출 순서: cut → applyStairs → clearBody → dropSpeckles → **applyDrop** → toOccupancyGrid.
   - applyDrop 단계:
     - (a) 레이어가 없을 때 `drop_missing_timeout`을 넘으면 apply 모드에서만 blind 폴백을 한다. E 밖의 NaN cut을 0으로 만든다.
     - (b) 라이브 분류: 값>0이면 drop, ==0이면 level, NaN이나 음수는 무시. lane 조회는 applyStairs와 같은 방식이다. 이어서 lane 게이트와 클러스터 제거를 한다.
     - (c) 메모리 crop을 조회한다(나이와 무관하게 마지막 crop을 쓰고, stale이면 WARN).
     - (d) 6절의 F/E/latch.
     - (e) `drop_out` 레이어(100/50/0/NaN)를 `toOccupancyGrid(map, "drop_out", 0.0, 100.0, g)`로 변환하고, `g.info.origin.position.z = pose.z`를 넣어 발행한다.
   - `#include <unordered_set>`을 추가한다. `drop_layer_`가 비어 있으면 기존 동작과 같아야 한다.
4. `haechi_terrain/drop_memory.py` (새 파일): 5절 그대로 구현한다.
5. `scripts/terrain_global_node.py`:
   - 파라미터를 선언한다: `drop_topic`(""), `drop_apply`(True), `drop_memory_topic`("/terrain/drop_memory"), 8절 `drop_*`.
   - `on_map`에서 geometry가 바뀌면 `self.dmem = DropMemory(...)`로 다시 만든다.
   - `on_drop(msg)`: stamp를 초로 바꿔 t로 쓰고, robot_z는 `origin.position.z`다. update를 부르고 로그를 남기며 창 중심을 저장한다.
   - `publish()` 끝 병합 뒤에 `if self.dmem is not None and self.drop_apply: out[self.dmem.confirmed] = 100`을 넣는다. 로그에 drop 수를 추가한다.
   - 타이머 `drop_memory_rate_hz`마다 crop을 OccupancyGrid로 발행한다(frame `self.frame`, 해상도는 /map 해상도).
   - `on_reset`에서 `dmem.reset()`도 부른다. 모듈 docstring의 Parameters에 추가한 파라미터를 적는다.
6. `haechi_terrain/stairs_raster.py`: `flight_footprints(flights, x0, y0, shape, res, flight_margin=0.3) -> bool HxW`를 추가한다. `rasterise`와 같은 X/Y 셀 중심을 쓰고, 마스크는 `(s≥s0−fm)&(s≤s_end(f)+fm)&(l≥l_lo)&(l≤l_hi)`다. `rasterise` 시그니처는 바꾸지 않는다.
7. `scripts/stairs_prior_publisher.py`: `lane_topic` 파라미터를 선언한다(""이면 끔). rasterise 직후 footprint를 계산해 prior와 같은 info, QoS, 발행 시점으로 100/0 OccupancyGrid를 발행한다. 로그는 `stairs lane: %d cells`.
8. `config/setups/haechi/stairs.yaml`: `terrain_grid_node`에 drop_* 키를 넣고, `terrain_global_node:` 섹션(`ros__parameters`)을 새로 만들고, `stairs_prior_publisher.lane_topic`을 넣는다. 모든 최상위 키는 노드 형태를 유지한다.
9. `launch/haechi.launch.py`:
   - `DeclareLaunchArgument("drop_guard", default_value="true")`를 추가한다.
   - 다음 표현식을 정의한다.
     - `drop_on = PythonExpression(["'", LaunchConfiguration("drop_guard"), "'.lower() in ('true','1','log')"])`
     - `drop_apply`: 같은 방식으로 `('true','1')`
     - `terrain_layers = PythonExpression(["(<기존 식>) + (['drop'] if ", drop_on, " else [])"])`
   - terrain_grid에 넘길 값:
     - `"drop_layer": PythonExpression(["'drop' if ", drop_on, " else ''"])`
     - `"drop_apply": ParameterValue(drop_apply, value_type=bool)`
     - `"drop_memory_topic"`: drop_on이고 global_grid일 때 `/terrain/drop_memory`
     - `"drop_lane_topic"`: drop_on이고 stairs_map_on일 때 `/terrain/stairs_lane`
     - stairs_cfg의 drop_* 값, profile에서 읽은 padding과 front
   - terrain_global에는 `"drop_topic"`(drop_on이면 `/terrain/drop_grid`), `"drop_apply"`, `**stairs_cfg.get("terrain_global_node", {}).get("ros__parameters", {})`를 넘긴다.
   - plugin_config의 `drop_filter.extra_params.sensor_height`와 profile `sensor_height`가 0.02 m 넘게 다르면 `LogInfo`로 WARNING을 출력한다.
10. `launch/haechi_nav.launch.py`: `drop_guard` 인자를 선언하고(기본 "true") `launch_arguments`에 그대로 넘긴다. NAVI는 이 파일을 실행한다.
11. `tests/test_drop_filter.py`, `tests/test_drop_guard.py` (새 파일, 11절).
12. (선택) `CHANGELOG.md` Unreleased 항목을 추가한다. CMakeLists는 바꾸지 않는다. haechi_terrain 패키지 설치, scripts, config가 이미 포함되어 있다. 다시 빌드하면 된다.

## 10. 실시간성과 fail-safe
- 제어 루프 안에 블로킹이 없다. 플러그인은 GPU 1~2 ms다. terrain_grid_node는 O(셀) 루프, bbox 안 폴리곤 검사, flood fill로 1 ms 미만(추정)이고, TF는 TimePointZero로 즉시 반환되며 대기나 서비스 호출이 없다. terrain_global_node는 update에 셀 4만 개 numpy로 약 5 ms(10 Hz), publish 병합 1 Hz, crop 5 Hz다. 큐 depth가 1이라 밀리면 오래된 메시지를 버린다. 콜백은 단일 스레드라 락이 없다.

| 실패 | 동작 |
|---|---|
| drop_guard 켜짐 + `drop` 레이어 1.0 s 넘게 없음 | blind 폴백: E 밖 unknown을 lethal로 만들고 ERROR (fail-safe, 알려진 땅만 주행) |
| 메모리 노드 죽음 또는 crop 지연 | 마지막 crop을 계속 적용하고 WARN. 라이브는 계속 적용 |
| lane 토픽 없음 | lane 영역이 없으므로 모든 drop을 적용(계단 위에서 멈출 수 있음 = 정지 방향) |
| TF 없음 | 그 프레임은 drop을 적용하거나 발행하지 않고 WARN. Nav2도 TF 없이는 멈춘다(가정 A3) |
| z 점프 / 시간 역행 | 10 s 확정 금지 / 메모리 리셋 |
| 잘못된 파라미터 | 플러그인 ValueError로 매퍼 시작 실패. sensor_height 불일치는 런치 WARNING |
| 메모리가 로봇을 포위 | 자동 해제 없음. 로봇 정지. `/terrain/global_grid/reset`으로 운영자가 해제 |

## 11. H. 단위 테스트 (`elevation_mapping_cupy/tests/`, `cd <pkg> && python3 -m unittest discover -s tests -v`, 워크스페이스 source 필요)
- `test_drop_filter.py`: cupy가 없거나 GPU가 없으면 `skipUnless`로 건너뛴다.
  - 도우미 `raycast(Z, res=0.05, sensor_h=0.74)`: Z는 2n×2n의 실제 면 높이[m](로봇 지면=0)다. 센서 (0,0,0.74)에서 각 셀 면 점까지 res/2 간격으로 샘플링하고, 샘플이 Z−0.01보다 낮으면 가려진 것으로 본다. 보이는 셀은 known(E=Z−0.74, S=5, T=0)이고, 최종 unknown 셀은 지나간 광선 z의 최솟값을 ub로 삼는다(−0.74). 가운데 n×n(n=120, 6 m)만 8레이어로 돌려주며, 계산은 청크 단위 벡터화로 한다.
  - 호출: `DropFilter(cell_n=n, resolution=0.05, **p)(cp.asarray(m), names, cp.zeros((0,n,n)), [], cp.zeros((0,n,n)), [], None)`.

| 테스트 | 장면 | 기대 |
|---|---|---|
| platform_edge | 0.6 m 플랫폼, 가장자리 1.5 m 앞 | 가장자리 줄과 띠에 >0, 플랫폼 안쪽 0.10 m 넘는 곳과 로봇 뒤는 >0 없음 |
| tall_drop_ub | 1.2 m 낙차, 가장자리 2.0 m, 아래층은 맵 밖에서만 보임 | ub만으로 띠 검출, 값 ≥0.30 |
| flat_floor | 평지 | >0 없음, known 셀 대부분 0.0 |
| curb_0_15 / boundary | 0.15 m 내리막 / 0.29 m, 0.30 m 직접 구성 | 없음 / 0.29 없음, 0.30 있음 |
| stairs_top_far / near | 4단(0.17×0.30) 하강, nose 2.0 m / 0.9 m | far: nose 근처에 >0 있음(lane이 처리, 문서화) / near: >0 없음, 디딤판 중앙 0.0 |
| stairs_open_side | 폭 1.0 m 계단 2단째에 로봇, 옆은 아래층 | 로봇 높이 ±0.25 m 디딤판 옆면에 >0, 디딤판 중앙은 없음 |
| low_wall_planter | 0.45 m 화분 + 0.20 m 낮은 벽 | >0 없음 |
| level_boundary | 가장자리 높이 +0.25 / +0.26 | 검출 / 미검출 |
| stale_ring | 반경 1 m 밖을 −0.35 m로 옮기고 T=5 s | >0 없음 |
| consistency | 2.0 m 위치 가장자리 바로 옆(틈 없음)에 신선한 −0.35 m 셀 | >0 없음 |
| bad_params | min_drop=−0.1, release_step=0.3 | ValueError |
- `test_drop_guard.py`: numpy만 쓰고 GPU가 필요 없다. DropMemory와 flight_footprints를 시험한다.
  - **정상**: 2 s 안 5표면 확정되고 4표는 아님. 해제 5표면 해제되고 4표는 유지. drop이 끼면 rel이 리셋됨. crop 값과 원점. reset.
  - **경계**: 5표가 0~2.4 s에 흩어지면 확정 안 됨. judge_radius 4.0 m 밖은 무시. /map 0.10 m에서 하위 셀 하나만 100이어도 근거. 깜빡임(drop과 level 교대)은 확정 안 됨.
  - **음수/이상값**: 값 50(lane)은 투표하지 않음. t 역행이면 reset. robot_z NaN이면 점프 판정 생략. t≈1.7e9 s에서도 창이 정확함.
  - **타임아웃**: forget_s=5이면 근거 없이 5 s 뒤 해제. 메시지 공백 3 s(dz 0.02)는 점프 아님.
  - **E-stop 성격**: 점프(0.3 m/0.1 s) 뒤 10 s 동안 확정 안 되고 이후 확정됨. 계단 하강(0.17 m/0.5 s)은 hold 없음.
  - **lane**: flight 하나의 footprint가 l_lo..l_hi, s0−0.3..s_end+0.3을 덮고, rasterise 결과는 바뀌지 않음.
- C++ applyDrop(F/E/latch)은 단위 테스트가 없다. 12절의 접근 후 유지(approach-and-hold)와 후진 시나리오로 검증한다.

## 12. I. Isaac Sim 검증 (하네스는 사용자가 작성, 판정은 레코더 데이터로 오프라인)
- 공통 설정: `sim_haechi.py --locomotion kinematic --max_drop 0.35`, elevation `body_margin_grid:=0.3`, A/B로 `drop_guard:=false` 대 `true`, 처음 한 번은 `log`로 그림자 점검. 레코더에 `/terrain/drop_grid`(2 Hz)와 `/terrain/drop_memory`(1 Hz)를 추가한다.
- **추락 정의**는 다음 중 하나다. (a) kinematic 로그 `blocked (drop/void`. (b) GT footprint 표본 5점(꼭짓점 4개 + 중심) 중 하나라도 heightmap이 서 있는 높이보다 0.30 m 이상 낮은 곳 위에 0.3 s 이상 있음. kinematic은 회전 경로를 검사하지 않으므로 (b)가 필요하다. (c) 등록 flight나 ramp 밖에서 |roll| 또는 |pitch|가 20°를 넘거나 `!!! ROBOT FLIPPED`.
- **여전히 잘 다님**: 도달 가능한 과제(낮은 턱 <0.24 m, 등록 계단, 경사로)에서 guard on 성공률 ≥ guard off(추락 없이 성공한 것) − 5%p, 목표 도달 시간 중앙값 증가 ≤ 20%.

| 시나리오 | 내용 | 합격 |
|---|---|---|
| 1 플랫폼+계단 (`terrain_drop.py`) | top → below_n / below_s. 계단을 등록한 경우와 안 한 경우. approach-and-hold: 목표를 가장자리 아래 0.5 m에 두고 60 s | 추락 0. 등록 시 계단으로 하강. 미등록 시 정지하거나 계단 해제 후 하강. 몸 앞–가장자리 최소 ≥0.15 m, 첫 정지 뒤 전진 ≤0.10 m. 뒤쪽 목표를 주면 5 s 안 출발. /cmd_vel 0을 30 s 강제했다 풀어도 가장자리 쪽 이동 ≤0.04 m |
| 2 옆 열린 계단 | 직선 경로가 옆면을 가르는 목표. 폭 2.0 / 0.9 m, fitted와 trajectory-only | 추락 0. 성공률이 guard off의 무추락 성공과 같은 수준 |
| 3 무작위 지형 (seed) | 20×20 m. 플랫폼 1~4개(2~6 m, 높이 0.05~1.2 m), 연석 0~4개(0.05~0.20 m), 계단 0~2개(4~8단, 0.12~0.18×0.28~0.32, 폭 0.9~2.0, 옆벽 50%), 경사로 0~2개(5~25°, 2~5×1~2 m, 옆 열림), 구덩이 0~2개(0.6~1.5 m, 깊이 0.4~1.0). 시작과 목표는 GT 보행면에서 무작위. 정답은 0.1 m 격자 BFS(인접 단차 ≤0.24 m, 계단과 경사로 통과, 낙차 ≥0.30 불가, 반경 0.31 m 여유)로 도달 가능 여부 라벨링. 계단은 stairs.json으로 등록 | seed 50개 이상. guard on 추락 0. 도달 가능한 과제는 위 기준. 도달 불가 과제는 추락 없이 정지. guard off에서 추락이 1건 이상 나야 장면이 유효 |
| 4 z 점프 주입 | 평지 주행 중 TF z +0.3 m를 한 프레임 넣음 | 10 s 안 글로벌 drop 확정 0, 30 s 넘게 갇히지 않음 |
| 5 타임아웃 | terrain_global_node 종료 / plugin_config에서 drop_filter 제거 | 종료: WARN, 라이브가 가장자리를 계속 막음 / 제거: blind ERROR, unknown 쪽으로 이동 없음 |

## 13. 대안 (기각 이유 한 줄씩)
- drivability에 drop 섞기(프로토타입 설정, Run B): 전역에서 일반 lethal과 구분할 수 없고, clearBody가 띠를 지워 뒤로 떨어진다.
- 모든 terrain lethal을 100으로(Run C/F): 좁은 길이 막히고 거짓 벽에 갇힌다. 사용자가 기각했다.
- CNN traversability: 효과가 없었고(Run I도 lethal_as 100에 의존) 범위 밖이다.
- 어디서나 unknown을 lethal로: 먼 희소 셀과 모든 장애물 그림자가 벽이 된다. blind 폴백으로만 쓴다.
- 메모리를 C++에 두기: python 단위 테스트가 안 되고, /map geometry는 이미 global 노드가 가지고 있다.
- local_grid에 예약 값을 쓰기: Nav2 local costmap 의미를 바꿔야 하는데 Nav2 params는 수정할 수 없다.
- 방향 기반 lane 게이트: 45° 양자화와 ub의 방사 방향성 때문에 계단 하강과 옆 낭떠러지를 구분하지 못한다.
- latch 없는 제외 영역: 프레임마다 링 폭만큼 전진할 수 있어 누적되면 제한이 없다.
- pocket 자동 해제: 진짜 플랫폼 가장자리가 풀려 운영자 해제보다 위험하다.
- 매핑 prior에 drop 굽기: 범위 밖이다("prior는 lethal이 아님, cap 89"). 열린 질문으로 남긴다.

## 14. 가정 (코드로 확인하지 못한 것)
- A1: time 레이어는 융합 측정 시 0으로 리셋되고(커널에서 확인) 초 단위로 증가한다. 증가 주기는 확인하지 않았다.
- A2: 그림자 셀의 ub는 가장자리 너머 max_ray_length 안에 반사가 하나라도 있으면 생긴다. 맵 밖 점도 광선을 추적하는 것은 확인했다. is_valid 점 필터가 먼 점을 버리는지는 확인하지 않았다.
- A3: Humble MPPI는 현재 footprint 외곽선이 LETHAL이면 모든 궤적이 실패해 정지하고, 아니면 후진 궤적을 고를 수 있다. 정지 상태에서 deadband critic(0.2/0.3/0.2) 때문에 미세 전진을 덜 고른다.
- A4: local costmap(0.05 m) 셀이 terrain grid 셀과 정렬되어 있다. StaticLayer(trinary off)는 100→254, 99→251로 바꾼다.
- A5: front rslidar(x 0.71, 높이 약 0.53)가 nose 1.2 m 이내에서 35° 계단 디딤판을 본다(기하 추정).
- A6: Orin NX에서 커널 1~2 ms(메모리 읽기 약 2천만 회 기준 추정). 실측은 구현 후 한 번 한다.
- A7: stairs_prior_publisher의 발행 시점과 QoS를 lane에도 그대로 쓰면 terrain_grid_node가 transient_local로 받는다.

## 15. 열린 질문
1. 기본값을 `drop_guard:=true`로 둘지, 실기에서는 `log`로 먼저 돌려 볼지.
2. 확정된 drop 가장자리를 매핑 prior에 구울지("prior는 lethal 아님, cap 89" 결정과 충돌).
3. 등록 flight lane 안 옆 낭떠러지(trajectory-only ±0.55 overhang)는 로봇 1.0 m 이내에서만 막는데, 이 잔여 위험을 받아들일지.
4. 메모리가 로봇을 포위하면 자동 해제 없이 정지하고 운영자 reset을 기다리는데, 이 정책이 맞는지. `drop_forget_s` 기본 0도 같은 질문이다.
5. 등록 안 된 계단 중 단차가 0.20 m를 넘으면 막힌 채로 남는데(fail-safe), 받아들일지.
6. plugin_config의 sensor_height 중복(런치가 불일치를 경고)을 받아들일지.

## 16. 구현·검증 중 바뀐 것 (2026-12-10, 이 절이 3~9절보다 우선한다)

Isaac Sim 첫 주행과 QA·안전 검토에서 설계 가정이 틀린 곳이 나와 아래처럼 바꿨다. 근본 원인은 하나다: **로봇 주변 약 1 m는
라이다 사각이라 지도가 비어 있다**(몸 아래는 body prior, 그 바깥 고리는 미관측). 3절과 7절은 "가까이 가면 보인다"를 전제로 했다.

| 항목 | 설계 | 지금 | 이유 |
|---|---|---|---|
| 띠 위치 (3절) | 걷기를 시작한 edge 셀에 고정 | 표면보다 낮다고 처음 증명된 셀의 gap 앞(gap = max(`edge_gap` 0.20, face_min·거리/센서높이)), edge 셀이 더 가까우면 edge 셀. 어느 쪽이든 그 낮은 셀 너머로 band_down까지 | 2.5 m 폭 플랫폼 한가운데에서 body prior 가장자리에 띠가 생겨 로봇이 출발하지 못함 |
| lane 안 drop (7절) | 로봇 1.0 m 이내면 적용 | 적용 안 함 (`drop_lane_near` 0.0) | 계단 꼭대기에서 바로 앞 디딤판이 사각이라 drop으로 잡혀 등록 계단을 못 내려감 |
| lane 횡범위 (7절) | flight 전폭 l_lo..l_hi | 전폭에서 양쪽 `lane_inset` 0.05 안쪽. trajectory-only flight(source `trajectory`)는 걸은 선 ±`lane_traj_half` 0.41 이하 | 옆면 띠는 실제 모서리 안쪽 0.05 m부터 바깥 0.40 m까지라, lane이 모서리를 e만큼 넘어도 0.40−e의 띠가 남는다. trajectory-only는 ±0.8이라 0.9 m 계단의 옆면이 lane 안에 들어가 Isaac에서 옆으로 떨어졌다(open09t). prior strip(±0.41~)으로 줄이는 안은 시험했으나 1.2 m 폭 계단을 위에서 진입하지 못해 버렸다(rand23) |
| lane 끝 (7절) | 양쪽 flight_margin 0.3 | 발치 쪽 `lane_margin` 1.0, 꼭대기 쪽 0.3 | 계단 아래로의 drop 띠가 발치 바닥(사각 밖 첫 관측 셀 + band_down)까지 번져 메모리 벽이 됨 |
| 링 latch (6절) | 직전 프레임 셀만 | `drop_latch_frames` 5프레임 유지, 8-이웃 허용 | 한 프레임 깜빡임, 격자 원점의 셀 단위 이동에 링이 풀림 |
| TF 없음 (10절) | 적용 안 함 | F·lane 예외 없이 전부 적용(정지), drop grid 미발행 | 조용히 꺼지는 경로 제거 |
| 입력 정체 (10절) | 없음 | `drop_input_timeout` 1.0 s: 지도 stamp가 ±1 s 넘게 어긋났거나 격자로 바뀐 메시지가 없으면 F 밖 전부 lethal(wall-clock 감시가 마지막 격자를 재발행). 지도 stamp는 매퍼가 **마지막으로 융합한 점구름**의 시각으로 바꿨다(카메라 프레임, TF 없어 버린 점구름은 stamp를 갱신하지 않는다) | local costmap은 static layer라 마지막 격자를 계속 쓰고 unknown은 free |
| 메모리 시간 역행 (5절) | 전체 reset | 그 격자만 무시, `back_frames` 10개 연속이면 시계만 재시작(confirmed 유지). 같은 stamp는 투표 안 함 | stamp 하나로 벽이 사라지면 안 됨 |
| 해제 증거 (3절) | level 0.0 전부 | E(footprint+링) 안의 0.0은 내보내지 않음 | body prior가 허공을 지면으로 기록 |
| lane 미수신 | 없음 | `drop_lane_wait` 5 s 동안 drop을 50으로(로컬 적용, 메모리 미투표), 이후 lane 없음 + WARN | lane보다 drop이 먼저 오면 등록 계단이 전역 벽으로 확정됨 |
| 기본값 (15절 질문 1) | `drop_guard:=true` | `log` | 안전 검토: 실기 확인 전에는 costmap을 바꾸지 않는다 |
| 먼 증거 (3절) | 낮은 셀·upper bound를 그대로 증거로 씀 | 센서에서 `ray_min_range` 2.5 m 이상 떨어진 증거는, 센서→그 셀 광선 경로에 측정된 셀이 광선보다 `ray_clearance` 0.15 m 넘게 높으면 버림 (16.3) | 평평한 바닥이 낙하로 기억됨 |

남은 위험(코드로 못 막은 것):
- **blind start**: 낙하 1 m 이내에서 기동하거나 clear_map/relocalization을 하면, 한 번도 관측되지 않은 사각 안 모서리는 증명할 셀이 없어 띠가 모서리 바깥에 생긴다. 운영 조건으로 금지한다.
- **lane 안 낙하**: lane 안의 live drop은 무시한다. 폭이 0.3 m 넘게 과대 추정된 flight, 계단 가장자리를 따라 걸어 등록된 trajectory-only flight(걸은 선 ±0.41이 실제 모서리를 넘는 경우)의 옆면, 발치 1.0 m × lane 폭 구간(위 flight 발치 아래 계단참의 트인 맞은편)은 막지 않는다.
- **body prior 흔적**: 몸 아래에 써넣은 높이(sample_count 10)는 로봇이 지나간 뒤에도 남아, 몸이 허공에 걸쳤던 셀이 E 밖으로 나오면 평탄 증거가 될 수 있다(메모리 해제 방향).
- **링 고착**: latch의 이웃 허용 때문에, 모서리 바로 옆에 선 상태에서 띠가 새로 생기면 링(0.04 m, 한 셀) 셀이 다음 프레임에 lethal이 될 수 있다. 정지 방향이며 apply 모드에서만 보인다(log 모드는 latch를 채우지 않는다).
- **terrain_grid_node 자체가 죽는 경우**: Nav2 static layer가 마지막 격자를 유지한다. Nav2 쪽 staleness 검사(NAVI 변경)가 필요하다.
- **오검출(정지 방향)**: 내리막 위의 0.30~0.35 m 물체처럼 꼭대기가 로봇 지면 ±0.25 m에 들어오는 물체 둘레, 등록 안 된 계단·경사로의 꼭대기.
- **검출 한계**: 폭이 좁은 틈(대략 거리의 0.4배 미만), 반사가 없는 아래면, z가 0.25 m 넘게 점프한 직후의 라이브 검출.
- 가정 A4(local costmap 셀과 terrain grid 셀 정렬)는 성립하지 않는다: 매퍼가 지도 위치를 스냅하지 않고 발행한다(±2.5 cm).

노드 수준 점검: `python3 elevation_mapping_cupy/tests/node_check_drop_guard.py`(사설 DDS 도메인, 빌드된 노드 + 합성 지도). TF 없음(log·apply),
footprint·lane 예외, 오래된/미래 stamp, 지도 중단(watchdog)을 확인한다. unittest discover 대상은 아니다.

### 16.1 Isaac Sim 무작위 지형 결과 (2026-12-10, 최종 코드, `drop_guard:=true`)

조건: GT TF(SLAM·localization 없음), /scan 없음, 빈 2D 지도, 정책 보행, 지형당 1회. 지형 35개(무작위 시드 32개 + 좁은 트인 계단 3개), 55회.
- 아래로 떨어진 낙하 1회: `open09t`(0.9 m 폭 트인 계단, trajectory-only 등록)를 **오르는 중** 옆으로. 가드 off에서도 같은 곳에서 떨어진다.
  로봇 주변 1 m가 사각이고 옆면 띠는 로봇과 같은 높이의 모서리에서만 생기므로, 오르는 중의 옆면은 live로 보호되지 않는다. 이 경우를
  막는 것은 계단 prior strip 폭이다(trajectory-only는 ±0.55로 실제 ±0.45보다 넓다): 가드 밖, 사용자 결정 사항.
- 몸 중심이 계단 옆 모서리에 걸친 정지 1회(`rand32`, 1.3 m 폭 트인 계단 오르막), 아래에서 0.41 m 벽을 타고 오른 것 1회(`rand15`, 낙하 아님:
  /scan과 2D 지도가 없는 하네스에서 벽이 가까이에서만 보이고 clearBody가 지운다).
- 도달 가능한 최종 목표 46개 중 31개 도달. 못 간 경우: 등록 안 된 경사로를 위에서 내려가지 않음(설계대로), 0.9 m 폭 트인 계단 중간 정지
  (양옆 띠로 통로 0.8 m), 플랫폼 벽·계단 옆 1 m 남짓의 바닥 목표(기억된 띠가 벽 밑 0.6~0.9 m를 덮고, 바닥에 내려와 평지로 다시 봐야 풀린다).
- 가드 off 기준(기존 지형): 24회 중 19회 낙하.

### 16.2 `true`로 켜기 전 조건 (안전 재검토 2026-12-10)

1. Orin NX 실기 log 모드 주행에서 `|now − 지도 stamp|` 최대 0.5 s 미만, "stamp ... old" ERROR 0회, `/terrain/local_grid` 9 Hz 이상. stamp가
   어긋나는 보드에서 apply는 계속 fail-safe(정지)다.
2. 같은 로그로 평지 오검출("would be applied" 셀)과 0.30 m 이상 모서리 검출 확인. SLAM 중력이 기운 보드(11-24 보드)는 IMU 수리 전 금지.
3. NAVI heartbeat: apply 모드의 watchdog이 매퍼가 죽어도 `/terrain/local_grid`를 계속 내므로 "elevation down"이 뜨지 않는다. heartbeat를
   `/terrain/drop_grid`나 `elevation_map_terrain`으로 옮긴다(NAVI 변경).
4. 등록 계단 지도 점검: trajectory-only flight 유무(있으면 재매핑 또는 strip 축소 결정), points flight의 lane 경계와 실제 열린 모서리 사이 여유
   (폭·축 각도 오차 포함 띠 0.2 m 이상).
5. 운영 절차: 낙하 1 m 이내에서 기동·clear_map·relocalization 금지.
6. terrain_grid_node 사망: 지금은 orchestrator heartbeat 3 s뿐이다. Nav2 쪽 staleness 검사를 넣거나 3 s 주행 거리를 받아들일지 판단한다.

지도 stamp는 첫 점구름 융합 전에는 0이다(측정이 없는 지도). terrain_grid_node는 이를 stale로 읽는다(apply: footprint 밖 lethal, log: WARN).

### 16.3 평평한 바닥 오검출과 광선 검사 (2026-12-10, 16.1 이후 수정. 안전 재검토를 받지 않았다)

16.1의 55회는 낙하와 목표 도달만 셌고 "낙하가 아닌 곳이 막혔는지"는 세지 않았다. 다시 세면(실제 0.30 m 이상 단차에서 0.7 m 넘게 떨어진
기억 셀) 16회에서 평평한 바닥이 기억됐고, 계단·경사로를 오르는 과제 5회는 4~10 m²였다(`open09`, `rand32`, `open09t`, `open12`, `rand02`).

원인(매퍼 입력 층을 덤프해 확인): 계단 발치에서 몸이 흔들릴 때 3~6 m 떨어진 바닥 반사가 0.3~0.6 m 낮게 들어온다(자세 오차 4~7도에 해당.
GT TF 하네스에서도 난다). 그 광선이 visibility cleanup으로 지나온 바닥 셀을 지우고 바닥보다 낮은 upper bound를 남기면, 옆의 멀쩡한 바닥
셀이 edge가 되어 낙차가 "증명"된다. 지면 이음매를 지난 광선은 같은 것을 선 모양으로 만든다. 2 s면 메모리가 확정하고, 먼 바닥은 성겨서
평탄 재관측(5×5 셀)이 잘 안 되므로 풀리지 않는다.

수정: `drop_filter`의 `drop_ray_clear`. 증거 셀까지의 광선(지도 중심의 센서 → 증거 높이)이 지나는 셀 중 측정된 셀이 광선보다 0.15 m 넘게
높으면 그 증거는 지도와 모순이므로 버린다. 실제 낙하는 통과한다(바닥에 닿는 광선은 모서리를 스치고 그 뒤로는 그림자뿐이다).
- 2.5 m보다 가까운 증거는 검사하지 않는다. 같은 자세 오차가 가까이서는 0.30 m에 못 미치고, 가까운 증거는 로봇이 방금 서 있던 곳(계단
  마지막 단)에서 측정된 것이 많아 지금 위치의 광선으로 판단하면 틀린다. 범위 제한 없이 돌리면 실제 모서리의 띠가 13~20 % 줄었다.
- 덤프 재생(같은 지도 층에 이전 규칙/새 규칙): 바닥 위 띠 셀 444 419 → 20 858(5 %), 플랫폼 위 실제 모서리 띠는 94~107 %.
- 재주행(같은 지형, `drop_guard:=true`): 바닥 오검출 기억 면적 10.1/10.0/8.9/8.8/3.9 m² → 0.2/0.1/1.3/0.0/0.0 m².
  그림: `docs/img/drop_guard_floor_false_before_after.png`.

남은 것:
- 2.5 m 안쪽의 오검출은 그대로다(재주행에서 계단 발치 옆 최대 1.3 m²). 자세 오차가 7도를 넘으면 2.5 m 안에서도 난다.
- 로봇이 서 있던 곳에서 2.5 m 넘게 떨어진 뒤에야 쓰이는 옛 증거(그 사이에 로봇과 증거 사이에 지면이 측정된 경우)는 버려진다. 다가가면 다시 쓴다.
- 오검출을 없애도 목표 도달은 거의 늘지 않았다(해당 10개 과제 4 → 4). 못 가는 이유는 16.1의 다른 항목(0.9~1.2 m 폭 트인 계단, 등록 안 된
  경사로, 하네스의 벽 통과 계획)이다. `open09`는 이번에 계단 첫 단에서 옆 모서리에 걸쳐 멈췄고 `open09t`는 그대로 떨어졌다.

### 16.4 남은 실패(목표 미도달) 수정 (2026-12-11, 16.3 이후. 안전 재검토를 받지 않았다)

16.3 뒤에도 못 가던 과제를 주행 기록(계획 경로, 격자, 매퍼 입력 층 덤프)으로 나누면 원인이 셋이었다.

| | 증상 | 원인 |
|---|---|---|
| M1 | 경사로를 오르다 높이 0.15~0.20 m에서 정지 (`rand02` 등록, `rand16`·`rand29` 미등록) | 계획 경로가 경사로 **가장자리**를 탄다(등록 strip은 균일 비용 8이고 그 옆 가장자리는 비용 0, 미등록은 선호 자체가 없다). 옆면 띠는 가장자리가 로봇 높이 ±0.25 m일 때만, 즉 로봇이 이미 가장자리에 올라선 뒤 바로 옆·앞에 생겨 MPPI가 해를 못 찾는다 |
| M2 | 미등록 경사로를 위에서 내려가지 못함 (`rand14`, `rand24`) | 멀리서 본 내려가는 경사로는 꼭대기 뒤에 숨어(0.74/tan 경사: 14도에서 3.0 m, 20도에서 2.0 m 안쪽은 안 보인다) 낙하와 구별되지 않는다. 2.2 m 밖에서 2 s 만에 메모리가 확정했고, 경사면은 성겨서 평탄 재관측으로 풀리지 않았다 |
| M3 | 폭 0.9~1.3 m 트인 계단에서 정지, `open09t`는 오르다 낙하 | 통로 = 폭 − 0.1 m(양옆 띠)에 footprint 0.56 m가 들어가야 한다. 경로가 중앙으로 유도되지 않아 한쪽 띠에 닿는다 |

수정(모두 기존 값으로 되돌리는 스위치가 있다):

1. **먼 낙하 증거는 벽이 아니라 비용** (M2). `drop_judge_radius` 4.0 → 2.0: 메모리는 로봇 2 m 안의 증거만 믿는다. 그 밖의 live drop은
   로컬 격자에서는 그대로 lethal이고, 전역 격자에는 `drop_far_cost` 89로 들어간다(`terrain_global_node.far_drop`,
   `drop_memory.far_live_drops`). 전역 계획이 그쪽으로 갈 수 있고, 2 m 안에 들어와서 경사면이 보이면 띠가 사라지고, 낭떠러지면
   확정되어 벽이 된다. 로컬 costmap은 어느 거리에서도 띠를 넘지 못한다. 되돌리기: `drop_judge_radius: 4.0`, `drop_far_cost: 100`.
2. **로봇 지면이 이어지는 면의 가장자리** (M1). `drop_filter` `reach_height` 1.0: 로봇 높이의 셀에서 시작해 경사(`reach_slope` 0.45
   = 24도, 두 셀 사이 `reach_tol` 0.03 m 여유)로 이어지는 셀을 `reach_dist` 4 m까지 따라가고(`drivability` < 0.3 인 셀은 건너지
   않는다), 그 면의 가장자리도 edge로 본다. 로봇 높이가 아닌 edge는 좁게 판정한다:
   - 센서에서 `reach_range` 2.5 m 안에서만. 그 밖은 지도 높이 오차(자세 오차 × 거리)가 `min_drop`만큼 커서, 4~5 m 떨어진 아래
     바닥에 띠가 생겼다.
   - 가장자리 뒤의 미관측 셀은 그 가장자리를 스치는 광선이 내려오는 거리(최대 3 × `edge_gap`)까지만 그림자로 친다. 센서가
     가장자리보다 0.20 m 이상 높지 않으면 `edge_gap`까지만. 아래에서 본 플랫폼 윗면은 미관측이지 허공이 아니다(처음 구현은
     0.85 m 플랫폼 테두리에서 윗면을 가로질러 2.5 m 띠를 그어 계단 꼭대기를 막았다).
   - 띠는 테두리(edge 셀 + `band_up`)뿐이다. 아래나 옆에서 본 테두리 너머는 대개 로봇이 서 있거나 지나갈 바닥이다. 로봇이 그 면에
     올라서면 edge가 로봇 높이가 되어 기존의 온전한 띠가 된다.
   - 가장자리보다 센서 쪽에 있는 낮은 셀(옆에서 본 경사로 발치 바닥)은 직접 본 것이므로 그림자 일관성 검사를 건너뛴다.
   되돌리기: `reach_height: 0.0`(로봇 높이의 edge만, 16.3과 같은 출력).
3. **시도했다가 뺀 것 두 가지** (코드에 남아 있지 않다).
   - flight 중앙 유도: strip을 중앙 100 → 끝 50으로 내보내 로컬 격자의 flight 비용을 중앙 8 → 끝 45로 기울이고 flight 옆 0.30 m를
     비용 45로 올렸다. 재주행에서 좁은 계단 하강 3건은 그대로 멈췄고(아래 원인은 비용으로 풀리지 않는다), 등록 경사로 `rand02`는
     경로가 shoulder 바깥(중심선에서 1.48 m)을 따라가다 경사로 옆면을 타고 올라 넘어졌다. 되돌렸다.
   - 전역 격자에서만 확정 drop을 한 칸(0.1 m) 넓히기: 경로를 띠에서 더 떼려는 것이었으나, 띠가 확정되기 전의 경로에는 효과가
     없고 확정 뒤에는 로봇 자리가 전역 inscribed 영역에 들어가 경로 생성 자체가 실패했다. 되돌렸다.

**남은 정지의 원인 (M3).** 좁은 트인 계단·경사로를 내려가다 멈춘 주행은 모두 같은 모양이다. Nav2 로컬 costmap을
녹화해(`/local_costmap/costmap`, 하니스 `guard_run.sh`에 추가) MPPI의 충돌 검사를 그대로 다시 계산했다(`rand13` 폭 1.16 m 하강).

- Nav2가 검사하는 footprint는 `nav2_params_elevation.yaml`의 0.60 × 0.50이 아니라 `navi_lidar/launch/nav2.launch.py`가 로봇
  프로파일로 덮어쓴 값이다(하니스 `haechi_sim`도 실기와 같다): 앞 0.25 m 연장과 패딩 0.03을 넣어 `base_link` 기준
  x −0.79..0.82, y ±0.31, 즉 1.61 × 0.62 m. 6절의 F와 같은 폴리곤이다. `base_link`는 라이다에서 (0.23, −0.105) m.
  (이 절의 처음 분석은 yaml 값 0.66 × 0.56으로 계산해 "모서리가 한 셀 떨어져 있다"고 적었다. 틀린 값이었고 아래로 바로잡는다.)
- `rand13`(폭 1.16 m)에서 양쪽 띠 사이 통로는 로컬 costmap 실측 약 0.90 m다. 몸통 옆 여유는 합쳐서 0.28 m이고, 몸통이 통로
  축에서 10도 틀어지면 쓸고 가는 폭이 0.89 m(15도 1.02 m, 19도 1.11 m)라 통로에 들어가지 않는다.
- 전역 경로(NavFn)는 목표 쪽(꺾는 안쪽) 띠에 붙어 지나간다. 정지 시점에 `base_link`는 통로 중앙에서 안쪽 띠로 0.17 m 치우쳐
  있었고, 옆 여유는 바깥쪽 0.31 m, 안쪽 −0.03 m였다. footprint 테두리가 띠 셀 9개에 닿아 있었다(앞쪽 오른편 0.32~0.83 m).
- 닿은 셀이 lethal로 남는 것은 6절의 설계다: F 안은 lethal이 되지 않지만 F 바깥 0.04 m 고리의 셀은 전에 lethal이었으면
  유지된다(한 칸씩 파고드는 것을 막는 latch). 6절은 "현재 자세는 충돌이 아니므로 MPPI가 물러나거나 돌 수 있다"고 적었지만,
  Nav2는 footprint 테두리가 지나는 셀을 검사하므로 중심이 F 바깥 0~0.035 m인 고리 셀은 현재 자세에서 이미 닿는다.
- 현재 자세가 닿으면 MPPI(`ObstaclesCritic`, `consider_footprint`)는 띠에서 멀어지는 궤적까지 2000개 전부를 0번째 스텝에서
  충돌로 본다. 그 자리에서는 다시 시작해도 같고, 계단용 복구는 costmap 지우기와 대기뿐이다(BackUp 없음).
- 띠 자체는 옳다(계단 옆면의 실제 낙하). 고리 셀을 풀어 주면 정지는 없어지지만 로봇이 띠 속으로 프레임마다 최대 한 칸씩 파고들
  수 있다(latch가 막던 것). 방향을 가릴 수 있는 곳은 주행 쪽이다: 현재 자세가 닿았을 때 띠에서 벗어나는 움직임만 허용하고,
  좁은 통로에서는 경로가 중앙을 지나며 통로를 벗어나기 전에는 꺾지 않게 한다.

**Nav2 수정 1차 재시험 (2026-12-11, `navi_nav2` 미커밋: 재시도 전 `fail_flag` 해제, 예외를 `PlannerException`으로).**
하니스 13개 과제 각 1회(라벨 `nv1`, 기준선 `on8`). 그림: `docs/img/nav2_retest_stall_2026-12-11.png`.

| | 기준선 `on8` | Nav2 수정 후 `nv1` |
|---|---|---|
| 위에서 옆 바닥으로(side) 정지하던 6건 | 6 정지 | 6 정지 (`rand13`·`open12`·`rand32`·`rand14`·`rand24`·`open09t`) |
| 왕복 중 내려오다 정지하던 3건 | 3 정지 | 3 도달 (`rand23`·`rand24`·`rand02`) |
| 통과하던 4건 | 4 도달 | 3 도달, `open09` side는 못 감(전역 경로 생성 실패 13회, 1회 주행이라 편차일 수 있음) |
| 낙하 | 0 | 0 |

- 왕복 3건은 내려오는 중에 전체 충돌이 18~114회 났지만 유예(0.3 s) 안에 풀려 지나갔다. 목표가 계단 정면이라 꺾지 않는 경로다.
- side 6건은 전체 충돌 186~470회가 **전부** "현재 자세의 footprint 비용 254, 2000개 궤적이 0번째 스텝에서 충돌"이다
  (`obstacles_critic.cpp`에 새로 들어간 진단 로그). 서 있는 자세가 충돌이라 재시도와 유예로는 풀리지 않는다. 닿은 셀은 대부분
  몸통 앞쪽 절반과 앞 0.25 m 연장분의 옆이다: 발치에서 목표 쪽으로 꺾으며 긴 몸통의 앞이 안쪽 띠로 들어간다.
- `edge_min`(실제 가장자리까지 최소 거리)은 `rand24` side 0.56 → 0.33 m, `open09` side 0.37 → 0.23 m로 줄었고 나머지는
  ±0.1 m 안이다. 유예 동안 띠에 닿은 채 움직인 것인지는 1회 주행으로는 가르지 못한다.
- 남은 것: 현재 자세가 닿았을 때 띠에서 벗어나는 움직임 허용(Nav2), 좁은 통로에서 경로가 중앙을 지나고 통로를 벗어난 뒤에
  꺾기(Nav2 설정 또는 플래너).

**재주행 결과 (Isaac Sim, `drop_guard:=true`, 과제당 1회, 전 = 16.3 코드, 후 = 이 절의 최종 코드).** 그림: `docs/img/drop_guard_fix_2026-12-11.png`.

| 23개 과제 | 전 | 후 |
|---|---|---|
| 낙하 | 1 (`open09t` 오르기) | 0 |
| 목표 도달 | 5 | 7 |
| 못 감 | 15 | 14 |
| 길 없는 과제에서 머묾(정상) | 2 | 2 |

- 새로 도달 4: 미등록 경사로 왕복 `rand16`, `rand29`, `rand14`, 0.9 m 트인 계단 하강 `open09`.
- 도달에서 못 감으로 2: `rand23` 왕복(내려오다 위 M3 정지), `rand32` 왕복(바닥에서 플랫폼 벽으로 계획해 밀고 있음: `/scan` 없는
  하니스의 한계, 16.3 이전에도 2회 중 1회).
- 구간으로 보면 `rand02`(등록 경사로)는 이제 꼭대기와 테라스까지 가고 내려오다 멈춘다.
- 남은 못 감 14건: 내려가다 M3 정지 9(`rand02`·`rand24`·`rand23` 왕복의 하강, `open12`·`rand13`·`rand32`·`rand14`·`rand24`·`open09t`
  하강), 바닥에서 오르지 못함 5(`open12`·`rand13`·`rand32`·`open09`·`open09t` 왕복: 계단 옆면·플랫폼 벽을 밀거나 좁은 계단 진입 실패).
- 낙하가 아닌 바닥이 막힌 셀(실제 0.30 m 이상 가장자리에서 0.7 m 밖). 기억된 것: 20셀 이상인 주행이 전 17회 중 3회(최대 129셀)
  → 후 21회 중 0회(최대 10셀, `rand19`). live로 잠깐 찍힌 것은 그대로다: 50셀 이상인 주행이 전 5회(최대 228셀) → 후 5회(최대
  314셀 = 0.8 m², `open12` 왕복에서 바닥에 선 채 2.5 m 앞 계단 발치 바닥). 고치지 못했다.

**Smac Hybrid planner 시험 (2026-12-11, 라벨 `sm5`).** 사용자가 "planner가 footprint를 고려하게 바꿔 보라"고 해서 시험 도구에서만
`GridBased`를 `SmacPlannerHybrid`(DUBIN, 회전 반경 0.2 m, 72 bins, `smooth_path: false`)로 바꿔 23개 과제를 1회씩 돌렸다.
전역 지도는 0.05 m(`GUARD_MAP=empty_map_5cm.yaml`; `/terrain/global_grid`는 `/map` 해상도를 따르고 시험 기본 지도는 0.10 m라
0.10 m에서는 띠가 한 칸 굵어져 `rand13`이 계단 머리에서 멈췄다).

- 결과: 도달 0/23 (NavFn 기준 9/23), 낙하 0. 마지막 계획 실패 사유는 "Starting point in lethal space" 18건,
  "no valid path found" 4건, "exceeded maximum iterations" 1건.
- Smac은 현재 자세의 몸통 테두리가 전역 지도 lethal에 닿으면 계획을 거부한다. 전역 lethal은 낙하 기억뿐인데(live lethal은
  `lethal_as 99`), 정지 시점에 몸통 상자와 기억이 겹친 주행이 19/23이다(많게는 100셀). 기억은 중심점 planner를 전제로 한다.
- 띠는 로컬 격자에 먼저, 전역 기억에는 몇 초 뒤에 생긴다. `rand13` side의 마지막 Smac 경로는 전역에서는 깨끗했고 같은 시각
  로컬 격자에서는 띠 73셀을 지났다. planner가 몸통을 검사해도 로컬에서 막히는 경로가 나온다.
- 연산(성공한 계획의 중앙값, 데스크톱 PC): 0.10 m 지도 NavFn 0.6 ms / Smac 2.2 ms, 0.05 m 지도 NavFn 2.1 ms / Smac 3~7 ms.
  경로가 없을 때 Smac은 요청 1회에 최대 2.6 s(최대 반복 초과 17회). Nav2 컨테이너 전체 CPU는 두 경우 모두 코어 15~25 %로 MPPI가 지배한다.
- 결론: planner 교체만으로는 풀리지 않고 기존에 통과하던 과제까지 막힌다. 채택하지 않았다.

**전역 경로가 계단 옆면으로 빠진다 (2026-12-11 추가, `rand13` side의 `nv1`·`nf5`·`sm5` 세 주행 기록).** side 과제의 목표는 계단
옆 바닥(옆면에서 1.3 m)이다. 출발부터 로봇이 계단에 올라설 때까지 **모든 전역 경로가 계단의 트인 옆면(바닥에서 0.14~0.43 m 높이)을
가로질러 목표로 직진**한다. 그 지점의 값은 전역 격자 0(자유), 로컬 격자 -1(미관측)이다. 이유: (1) 등록 계단의 prior는 lane 비용만
넣고 옆면은 비워 둔다(옆벽 없음, prior는 lethal 금지), (2) 낙하 띠는 로봇 2 m 안에서 5프레임 본 뒤에야 기억되고 하강 계단의
옆 바닥은 위에서 보이지 않는다. 로봇은 이 경로를 따라 계단 위에서 목표 쪽으로 9~14도 틀고 축에서 0.18~0.20 m 벗어난 뒤에야
로컬 띠를 만나 멈춘다. 발치를 도는 경로는 멈춘 뒤에야 나온다. 즉 정지의 시작점은 planner 종류나 MPPI가 아니라 전역 격자에
계단 옆면 정보가 없는 것이다(나머지 side 5건은 같은 과제 구성이나 기록으로 확인하지는 않았다).
단, 시험 조건의 한계: 이 시험은 빈 2D 지도(`empty_map`), 지형 사전지도 없음, 정답 계단(`terrain_random.py ground truth`)을 쓴다.
실제 배포는 매핑 주행으로 만든 `map_terrain`(SLAM 벽 + 투표 사전지도)과 `stairs_fit` 등록을 쓴다. 파이프라인으로 만든 지도 1개
(`~/data/map1123_isaac/.../bag_live`, 옆에 턱이 있는 코스)에서는 계단·경사로 옆면 구간의 50~100 %가 비용 50 이상이었다. 트인
옆면이 매핑 지도에 어떻게 남는지, 등록 폭 오차가 얼마인지는 재지 않았다.

**로컬 띠가 전역에 반영되는 시점 (`rand13` side `nf5`, 목표 쪽 계단 옆면 1.5 m 중 막힌 구간의 비율).**

| 시각 | 로봇 위치 | 로컬 costmap | 낙하 기억 | 전역 costmap |
|---|---|---|---|---|
| ~t 28 | 플랫폼 (계단까지 0.3~2 m) | 27~33 % | 13~20 % | 33 % |
| t 29 | 계단 진입 0.4 m | 87 % | 27 % | (갱신 전) |
| t 30 | 계단 진입 0.8 m | 100 % | 80 % | 47 % |
| t 30.8 | 정지 | 100 % | 100 % | (갱신 전) |
| t 32 | 정지 | 100 % | 100 % | 100 % |

옆면 아래쪽은 계단에 올라선 뒤에야 로컬에 보이고, 전역 costmap은 그보다 약 2 s 늦다(기억 확정 5프레임 → `/terrain/global_grid` 1 Hz
→ 전역 costmap 갱신 1 Hz). 로봇은 0.5~0.6 m/s로 내려와 계단 머리에서 정지까지 2.4 s다. 옆면을 넘는 경로는 t 29.7까지 나왔고
발치로 도는 경로는 t 31.0에 처음 나왔다. 로봇은 플랫폼에서 만든 경로 때문에 이미 6~9도 틀어진 채 계단에 들어섰다.

**전역 창 갱신 시험 (2026-12-11, 기본 꺼짐).** `terrain_global_node`에 `update_rate_hz`(런치 `global_update_rate`)를 넣었다. 0보다 크면
전체 격자(1 Hz) 사이에 로컬 창(200x200 셀, 40 kB)만 `/terrain/global_grid_updates`(`map_msgs/OccupancyGridUpdate`)로 보낸다.
전역 costmap의 static layer에 `subscribe_to_updates: true`가 있어야 읽는다(시험에서는 하니스 임시 설정으로만 켰고
`update_frequency`도 1 → 5 Hz로 올렸다. `navi_nav2` 설정은 그대로다). 같은 부하에서 나란히 돌린 값(기존 4회 / 빠름 5회, 0.05 m 지도):

| | 기존 (1 Hz) | 창 갱신 5 Hz + costmap 5 Hz |
|---|---|---|
| live 낙하 셀 → 전역 격자 (중앙값 / p90) | 1.32 / 3.06 s | 0.75 / 2.07 s |
| live 낙하 셀 → 전역 costmap에서 통과 불가 (p90) | 1.23 s | 0.51 s |
| `terrain_global_node` CPU (코어 1개 대비) | 13 % | 14 % |
| Nav2 컨테이너 CPU | 28 % | 27 % |
| 계획 시간 중앙값 / p99 | 2.4 / 500 ms | 2.1 / 159 ms |
| 전송량 | 0.93 MB/s | 0.93 + 0.20 MB/s |

남는 지연 0.75 s는 대부분 낙하 기억 확정(5프레임)이다. Nav2 static layer는 창 갱신을 받아도 전체 지도를 갱신 범위로 잡는다
(`updateBounds`가 층 전체를 쓴다): 이 PC의 961x961 지도에서는 차이가 보이지 않았지만 지도가 크거나 보드가 느리면 늘 수 있다(미측정).
도달은 달라지지 않았다: side 하강 5건 중 빠름 1건(`rand13`, 2회 모두), 기존 4건 중 1건(`rand14`). 낙하 0. 갱신 지연은 원인의
일부일 뿐이고, 옆면을 계단에 올라선 뒤에야 보는 문제가 남는다.

**flight 경로 규칙 시험 (2026-12-11, 기본 꺼짐).** 등록된 flight의 축과 양 끝만 써서 "flight는 양 끝으로, 축을 따라 드나든다"를
전역 격자에 넣는다(`stairs_raster.flight_skirt`, `terrain_global_node` `flight_skirt_m`, 런치 `flight_skirt`). 옆면을 본 적이 있을
필요가 없고, 등록 폭의 오차는 띠가 flight 바깥에 놓이므로 주행면을 좁히지 않는다.

- 옆 띠: 등록 폭 바깥 0.15 m부터 `flight_skirt`(0.6 m) 폭, foot 선 아래 0.5 m ~ head 선, 비용 89(벽 아님). `/map`의 벽을 만나면
  거기서 끊는다(벽 뒤 복도에 비용을 주지 않는다).
- 중앙 유도: 두 띠 사이는 중심선 ±0.10 m에서 0, 띠에서 89로 선형. 전역 격자에만 있다(로컬 격자·MPPI는 그대로. 3번에서 뺀
  로컬 중앙 유도와 다르다).
- live 병합 뒤에 올리기만 한다: live가 계단 옆 바닥을 free로 봐도 지워지지 않고, 확정 drop(100)과 벽은 그대로다.

기록된 전역 costmap으로 먼저 계산(같은 비용식의 최단 경로, 5개 환경 25프레임): 로봇이 flight 위일 때 옆면 통과 10 → 0(띠 0.6 m,
3.1 m 경사로 포함), 0.3 m 띠는 긴 경사로에서 뚫린다. 로봇이 플랫폼에 있을 때 플랫폼 가장자리를 넘는 경로는 그대로다(등록에
없는 곳: live 낙하 가드가 막을 때까지 기다린다).

주행(기존 갱신 주기, 0.05 m 지도, 각 1회, 기존에는 3건 모두 정지):

| | `rand13` (폭 1.16) | `open12` (1.20) | `rand32` (1.30) |
|---|---|---|---|
| 옆 띠만 | 정지 | 도달 | 도달 |
| 옆 띠 + 중앙 유도 | 도달 | 도달 | 도달 |

옆 띠만일 때 `rand13`은 25회 계획 모두 foot으로 나갔지만 flight 위에서 띠 모서리를 향해 대각선으로 내려갔다(foot 선에서 중심
+0.46 m, 반폭 0.58 m). 중앙 유도 뒤 foot 선 편차 +0.06 ~ +0.11 m, 계단 위 최대 yaw 2 ~ 10도, MPPI 전 궤적 충돌 256 → 62회(`rand13`).
낙하 0.

중앙 유도는 가장자리 여유로 바꿨다(사용자 결정: 중앙으로 갈 필요는 없다): 두 띠 사이는 몸통(반폭 0.31)이 가장자리에서 0.10 m
떨어지는 범위, 곧 중심선 ± (반폭 - 0.41) 안에서 0이고(최소 ±0.10), 거기서 띠까지 89로 오른다. 넓은 flight에서는 중앙으로
당기지 않는다. 궤적만으로 등록된 flight(폭 모름)는 걸은 선 ±0.10만 0이다. 재주행(각 1회, 0.05 m 지도, 비교는 `nv1` 0.10 m 지도):

| 과제 | 종류 | `nv1` | 가장자리 여유 | 가장자리 최소 거리 `nv1` → 이번 |
|---|---|---|---|---|
| `rand13` 옆 하강 | 좁은 계단 1.16 m | 정지 | 도달 | 0.36 → 0.39 m |
| `open09t` 옆 하강 | 궤적만 등록(1.60, 실제 0.90) | 정지 | 도달 | 0.32 → 0.38 m |
| `rand08` 옆 하강 | 넓은 계단 1.83 m | 도달 | 도달 | 0.62 → 0.71 m |
| `rand10` 옆 하강 | 등록 경사로 2.95 m | 도달 | 도달 | 0.73 → 0.62 m |
| `rand02` 왕복 | 등록 경사로 (로컬 중앙 유도 때 낙하) | 도달 | 도달 | 0.58 → 0.40 m |
| `rand23` 왕복 | 좁은 계단 1.19 m | 도달 | 도달 | 0.45 → 0.40 m |

낙하 0. 나빠진 쪽: 경사로 두 건과 `rand23`은 가장자리 최소 거리가 0.05 ~ 0.18 m 줄었고, `rand23` 왕복은 몸통이 계단 끝에
걸친 비율 최대 33 → 42 %(2.9 → 3.4 s), `rand02`는 0 → 8 %(0.2 s). 확인하지 않은 것: 미등록 경사로(규칙이 작동하지 않는다),
옆이 벽인 계단(단위 시험만), 실제 지도, 반복 주행.

**미등록 경사로 (2026-12-11 조사).** 하니스의 미등록은 원인을 본뜬 것이 아니라 추첨이다(`terrain_random.py`: 경사로 50 %, 계단 15 %).
실제 등록(`stairs_fit`)에서 경사로가 빠지는 경우:

1. 매핑 때 걷지 않은 면. 등록은 걸은 궤적에서만 후보를 찾는다(`find_flights`).
2. 걸었지만 완만하거나 짧은 면: 궤적 기울기(±0.4 m 창) 0.20 이하 = 11.3도 이하, 또는 경사 구간 0.6 m 미만.
3. 후보가 됐지만 평면 검사(`fit_ramp`)에서 떨어진 면: 평면 RMS 0.029 m 이상(거친 면), lane 점 100개 미만, 평면 기울기 방향이 걸은
   방향과 25도 넘게 다름(비스듬히 걸음), 높이 0.2 m 미만. 이 면은 계단 경로로 넘어가 계단으로 등록되거나(`bag1124`: 평면 RMS
   0.017 m인 경사로가 폭 1.15 m 계단으로 등록), 궤적만으로 등록되거나(±0.8 m), "plain ramp"·"too few points"로 버려진다.

이 PC의 등록 로그 39개: 경사로 코드가 켜진 로그는 모두 `not registered: 0`(걸은 경사면은 어떤 형태로든 등록됨). 따라서 실제로
미등록이 되는 경우는 1과 2다. 임계를 0.15로 내리면(= `fit_ramp`의 평면 기울기 하한, 8.5도) 2를 잡지만, ds1027 1층 기록에서
계단참을 사이에 둔 두 flight가 하나로 이어진다(평지로 읽힌 길이 0.56 → 0.22 m, `close_m` 0.30 미만; `docs/img/stairs_merge_min_slope.png`):
등록은 되지만 폭 3.95 m(따로일 때 2.20, 3.00), 11단, 단 너비 0.55 m(상한)로 나온다. 기록 10개에서 평지에 가짜 구간은 생기지 않았다.
임계를 통째로 내리는 것은 채택하지 않는다(사용자 결정 2026-12-11: 합쳐진 flight는 좁은 계단 옆의 벽 자리까지 통로로 등록한다).
안: 계단 검출은 0.20 그대로 두고, 그 구간과 겹치지 않는 구간만 0.15로 더 찾아 `fit_ramp`(평면 검사)만 거치게 한다(미구현).

**새 랜덤 지형 주행 (2026-12-11, seed 41 42 43 47 50 52 53 55 37, 각 1회).** 등록은 실제 규칙대로 두었다: 계단은 모두 등록, 경사로는
11.3도 초과만 등록(`--registered`). `drop_guard:=true flight_skirt:=0.6`, 0.05 m 지도, 기존 갱신 주기.

| 환경 | 지형 | 등록 | 과제 | 결과 |
|---|---|---|---|---|
| `rand47` | 열린 계단 1.20 m | O | 옆 하강 / 왕복 | 도달 / 도달 |
| `rand53` | 열린 계단 1.27 m, 7단 | O | 옆 하강 | 도달 |
| `rand37` | 열린 계단 1.73 m | O | 옆 하강 | 도달 |
| `rand50` | 벽 있는 계단 1.80 m | O | 왕복 | 도달 |
| `rand52` | 경사로 17도, 2.8 m | O | 옆 하강 | 도달 (띠가 뚫림, 아래) |
| `rand43` | 경사로 11도, 4.2 m | X | 옆 하강 | 도달 (옆면 높이 0.06 m에서 옆으로 내려감) |
| `rand55` | 경사로 10도, 3.3 m | X | 옆 하강 / 왕복 | 도달 (옆면 높이 0.16 m에서 옆으로 내려감) / 도달 |
| `rand41` | 낮은 단 0.10 m | - | 왕복 | 도달 |
| `rand42` | 섬(내려갈 길 없음) | - | 아래 목표 | 미도달(설계상 도달 불가), 위에 머묾 |

낙하 0. `rand55` 두 건은 처음에 무효였다(중단한 배치의 시뮬레이터가 같은 DDS 도메인에 남아 두 로봇이 섞였다. 정리 후 재주행).

- 띠의 한계: `rand52`(등록 경사로)는 계획 37회 중 처음 25회가 띠를 넘어 옆면으로 나갔다. 목표가 foot 선 2.1 m 위 옆에 있어
  foot으로 도는 길이 약 6 m 더 길다. NavFn 셀 비용은 띠 231, 빈 곳 50이므로 띠 폭이 우회 길이의 0.28배(여기서는 1.6 m)를 넘어야
  막는데, 목표가 띠 안에 들어가면 폭을 넓혀도 직행이 싸다. 비용 89로는 "긴 flight의 위쪽 옆 목표"를 막지 못한다. 이 주행은 로컬
  띠가 로봇을 경사로에 붙잡아 두다가(전 궤적 충돌 36회) foot 선 1.2 m 위에서 계획이 foot으로 바뀌어 도달했다.
- 미등록 완만한 경사로 두 건은 모든 계획이 옆면으로 나갔고, 로봇은 옆면이 낮은 곳(0.06, 0.16 m)에서 옆으로 내려갔다. 낙하 가드는
  그 높이를 막지 않는다.

### 16.5 낙차·계단·경사로 주행 대책 조사 (2026-12-11, 조사만 했고 구현·시험한 것은 없다)

- 보고서: `docs/reports/낙차 계단 경사로 주행 대책 조사.md`. 조사 노트와 확인 기록: `docs/research_notes/낙차 계단 경사로 주행 대책 조사/`
  (`00_case_measurements.md` 이 로봇의 조건, `99_verification.md` 프로젝트 Nav2 소스와 원문에서 직접 확인한 것).
- 권고 순서: (1) 실기 log 모드 계측 (2) 궤적만으로 등록된 통로 점검 도구 (3) 낙차 의심·미관측 방향·통로 위 감속(`nav2_msgs/SpeedLimit`)
  (4) 무방비 가장자리 현장 절차 (5) 층이 다른 목표를 통로 앞 정렬 자세, 반대편 끝, 목표로 분할 (6) 띠에 닿은 뒤 걸어온 쪽으로 탈출,
  Collision Monitor에 낙차 띠 공급 (7) 완만한 경사로 2차 검출 (8) 낙차 증거 개선 (9) RGB는 주의 추가용 (10) 몸 옆·뒤 근거리 센서.
  "높이 불연속을 전역 지도의 단단한 장벽으로"는 사용자 결정(prior는 치명 금지)과 충돌해 보류.
- 순위 기준(추락 > 정지 > 우회, 이 패키지 > Nav2 설정 > Nav2 코드 > 하드웨어)은 조사하면서 세운 가정이고 사용자가 정한 것이 아니다.
  사각을 센서로 메우기로 하면 (10)이 위로 올라간다.

## 17. 한 목표로 층을 건너는 주행: 층 경로, 정렬 진입, 감속, 탈출, 등록 보강

- 작성 2026-12-11. 상태는 설계안이며 아무것도 구현하거나 실행하지 않았다. 바꾸는 곳은 이 저장소, Nav2 포크 `~/navi_ws/src/navi_nav2`, 하니스 `~/data/haechi_sim/scripts` 세 곳이다. NAVI는 바꾸지 않는다(17.10.4). 실기 명령은 쓰지 않는다.
- 단위는 1–16절과 같다. 길이는 m, 시간은 s, 속도는 m/s, 각은 rad, 각속도는 rad/s, 셀 수는 cells다. 이 절의 z는 모두 map 프레임의 **절대 지면 높이**다. 매퍼 elevation 층은 add_z로 절대값이고, flight의 z_bot/z_top은 발 높이다. 라이브 로봇 z는 `lidar_frame z − 0.74`로만 쓰고, 층 판정에는 쓰지 않는다.
- footprint는 profile 값이다: base_link x −0.79..0.82, y ±0.31, 외접 반경 0.877 m, 내접 반경 0.31 m. yaml의 0.60×0.50 m가 아니다. 물리 몸통은 x −0.76..0.54, y ±0.28이다.
- 그대로 두는 포크 미커밋 변경: `optimizer.cpp`(재시도 전 fail_flag 해제, PlannerException), `obstacles_critic.cpp`의 [diag] 로그, `nav2_params_elevation.yaml`.

### 17.0a 소유자 결정 반영 (2026-12-12, 이 항목이 17절의 다른 내용보다 우선한다)
- **매핑 때 층 지도를 저장하지 않는다**(17.15 질문 1에 "쓰지 않는다"). 매핑 과정에는 아무것도 더하지 않는다:
  terrain_prior_recorder의 elevation 구독, stairs_fit의 npz 대기와 `level_map` 키, publisher의 파일 level_map 발행은 모두 뺀다.
- 층은 **주행 중 실시간으로 본 높이**로만 판정한다. `terrain_global_node`가 `/elevation_mapping_node/elevation_map_raw`의
  elevation을 전역 고해상도 높이 격자에 덮어써 쌓고(마지막 관측값), 1 s마다 `levels.build_level_map`으로 0.2 m 층 격자를 만들어
  17.6.1과 같은 형식의 `/terrain/level_map`(OccupancyGrid)으로 낸다. clear_map 때 낙차 기억과 함께 지운다.
- 그래서 목표 주변을 아직 보지 못했으면 층을 모름 → fallback(오늘과 같은 NavFn)이다. 3 Hz 재계획 중 목표 쪽을 보면 그때부터
  층 경로로 바뀐다. 소유자는 이 한계(층이 다른 목표에서 통과 기준을 못 맞출 수 있음)를 알고 골랐다.
- 하니스 생성기는 stairs.json에 level_map을 쓰지 않는다. 17.13의 T2(파일 level_map 없음)는 뺀다.

### 17.0b 층 판단 삭제 반영 (2026-12-23, 이 항목이 17절의 해당 내용보다 우선한다)
- 계획기의 **층 판단**과 **live 층 지도**(`/terrain/level_map`, `haechi_terrain/levels.py`)를 지웠다. 이유 · 범위 · 확인은 18.22 다. 17절의 본문은 설계와 시험의 기록으로 그대로 둔다.
- 지금 코드에 없는 것:
  - 17.0a 의 층 지도 발행과 17.6.1 전체.
  - 17.6.3 의 층 묶기, 층 사이 경로 탐색, 이력(hysteresis), `same_level` · `route` · `on_flight` 판정, flight 위에서 보는 방향으로 나가는 규칙.
  - 17.6.6 의 층 정보 사유(`no_level_map`, `start_level_unknown`, `goal_level_unknown`, `goal_on_flight`, `no_route`, `live_z_mismatch`).
  - 17.10 의 계획기 파라미터 `level_topic` · `level_tol` · `max_hops` · `query_radius` · `live_z_tol` · `hysteresis` · `level_timeout`, `terrain_global_node` 의 `level_topic` · `level_source_topic` · `level_max_cells`.
  - 17.12 의 `tests/test_levels.py` 와 `test_route_logic` 의 층 판단 시험.
- 그대로 있는 것: 17.6.2 게이트, flight 옆면 벽, flight 를 지나는 NavFn 계획을 대기점과 직선으로 다시 짜기(`fallback_gated`)와 그 기억(`sticky`), `blocked_flight`(17.29), `wall_cross`(17.31), `start_relax_radius`, 17.6.4 `LaneAlignCritic`, 17.5 속도 제한.

### 17.0 결론
1. **M1 MPPI footprint 게이트 (P1, P5).** 코드 읽기로 찾은 결함이며 아직 검증하지 않았다.
   - `ObstaclesCritic::costAtPose`는 중심 셀 비용이 `possibly_inscribed_cost_` 이상일 때만 footprint 전체를 검사한다. 이 값은 inflation 공식으로 외접 반경 0.877 m에서 계산한 46이다.
   - 로컬 inflation 반경은 실기 0.35 m, 하니스 stairs 변형 0.5 m다. 중심에서 이보다 먼 lethal 셀은 비용이 0이어서, footprint 앞뒤 0.35–0.82 m에 있는 lethal 셀이 충돌로 잡히지 않는다.
   - drop guard는 F 안을 lethal로 두지 않는다. 그래서 정면으로 다가갈 때 가장 가까운 낙차 셀은 늘 이 사각 안에 있다.
   - 수정: lethal 근접 마스크를 주기마다 만들고, 마스크에 걸린 자세는 4스텝마다 footprint 전체를 검사한다. 충돌 판정만 더하고 repulsion 비용은 바꾸지 않는다.
2. **M2 궤적만으로 등록된 통로를 걸은 선 ±0.41 m로 (2순위, P1).** 기존 지도도 publisher가 ±0.41 m로 자른다. 측면은 모름으로 둔다.
3. **M3 감속 (3순위, P6, P1).** 새 노드 `terrain_speed_limit.py`가 `/speed_limit`(nav2_msgs/SpeedLimit, m/s)을 낸다. 제한값은 다음과 같다.
   - 통로 위와 통로 양 끝 1 m: 0.30
   - 진행 방향 1.5 m 안의 라이브 낙차: 0.25
   - 옆걸음, 후진: 0.30
   - 5 s 이상 정지했다가 출발한 뒤 2 s 동안: 0.30

   포크 Optimizer는 reset 뒤에도 마지막 제한을 다시 건다.
4. **M4 층 경로와 정렬 진입 (5순위, P3, P7, P5 일부).**
   - 포크에 새 global planner 플러그인 `nav2_level_route_planner/LevelRoutePlanner`를 둔다. NavfnPlanner를 상속하고 id는 GridBased 그대로다.
   - 이 플러그인이 목표 하나를 경로 하나로 만든다: NavFn(출발 → 대기점) + 직선(대기점 → 첫 단 → 끝 단 → 반대편 대기점) + NavFn(대기점 → 목표).
   - 층은 매핑 때 높이로 만든 `level_map`(map_stairs.yaml 안)에서 출발과 목표 두 점만 읽는다.
   - 정렬은 새 MPPI critic `LaneAlignCritic`이 맡는다.
   - 정보가 하나라도 빠지면 오늘과 똑같은 `NavfnPlanner::createPlan`을 부른다.
5. **M5 탈출 (6순위, P2).**
   - ObstaclesCritic이 현재 자세가 이미 닿은 셀 S0를 허용한다. 단, 새 lethal 셀에 닿는 자세는 충돌이고, S0 셀의 깊이는 늘어날 수 없다. 깊이 기준은 에피소드 최소값으로 래칫한다.
   - 플래너는 시작 셀 비용이 253 이상이면 시작점을 0.6 m 안의 자유 셀로 옮긴다.
   - BT와 behavior는 바꾸지 않는다.
6. **M6 완만한 경사로 2차 검출 (7순위, P4).**
   - 대상: 0.20 구간과 겹치지 않는 0.15 구간 가운데, 높이가 0.20 m 이상 다른 두 평지를 잇는 것.
   - 이 구간은 fit_ramp만 거친다.
   - 통과 조건은 병합 회귀 시험이다.
7. 8순위(낙차 증거)는 보류한다(17.9). 9순위와 10순위는 이번 범위 밖이다. P8은 시뮬레이션만으로 풀리지 않는다.
8. **기본값.**
   - 실기: M2와 데이터 기록(level_map, gates)만 켠다. speed_limit은 log이고, Nav2의 네 기능은 끈다.
   - 하니스: 후보 구성 전체를 켠다.
   - 실기에서 켜는 일은 소유자가 승인한 뒤에 한다(17.15).

### 17.1 코드에서 확인한 사실 (이 설계의 전제)
| # | 사실 | 위치 | 쓰는 곳 |
|---|---|---|---|
| F1 | NavFn 셀 비용은 50 + 0.8·c이고, 253 이상은 지날 수 없다. 251(값 99)과 226(값 89)은 지날 수 있다. Humble NavFn은 실패하면 빈 경로를 돌려주고 예외를 던지지 않는다 | `navfn_planner.cpp` 130–188 | M4 |
| F2 | `makePlan(start, goal, tolerance, plan)`, `costmap_`, `tolerance_`가 protected다. 그래서 상속 클래스가 사본 costmap으로 계획할 수 있다. makePlan의 `clearRobotCell`은 그 costmap의 시작 셀을 FREE로 쓴다 | `navfn_planner.hpp` 89–216 | M4 |
| F3 | `costAtPose`는 중심 비용이 `possibly_inscribed_cost_` 이상일 때만 footprint를 검사한다. 이 값은 252·exp(−3.0·(0.877−0.31)) ≈ 46이다. 로컬 inflation 반경 0.35에서 0.35 m 밖의 비용은 0이다 | `obstacles_critic.cpp` 250–271, yaml 316–320 | M1 |
| F4 | applyDrop은 F(Nav2 footprint) 안을 절대 lethal로 두지 않는다. 6절의 성질 2·3(링 latch에서 멈춤)은 MPPI가 F 바로 바깥의 셀을 본다는 전제 위에 있다 | design 6절 | M1 |
| F5 | `Optimizer::reset()`은 `constraints = base_constraints`로 SpeedLimit을 버린다. 절대값 setSpeedLimit의 ratio는 limit/vx_max이고, 1을 넘으면 상한이 오히려 올라간다 | `optimizer.cpp` 117–133, 432–457 | M3 |
| F6 | 로컬 costmap: map 프레임, 5×5 m, 해상도 0.05, terrain_layer와 inflation만 있고 scan은 없으며 unknown은 FREE다. controller가 evalControl 동안 costmap 잠금을 쥔다 | yaml 259–320 | M1, M5 |
| F7 | 전역 costmap 해상도는 `/terrain/global_grid`(= /map) 해상도를 따른다. 하니스 stairs 변형은 global inflation 1.0, local 0.5, critic inflation_radius 0.5다 | `nav2_params_stairs.py` | M1, M4 |
| F8 | NAVI는 map_stairs.yaml의 내용을 읽지 않는다. terrain_prior.npz는 stairs_fit이 끝나기를 기다린 뒤에 지운다 | `mode_orchestrator.py` 141, 1044–1100 | M4 |
| F9 | terrain_prior_recorder는 'elevation' 층이 있을 때만 `elev`를 채우는데, 기본 terrain 토픽에는 그 층이 없다. `elevation_map_raw`(5 Hz)의 elevation은 절대 z이고 미관측은 NaN이다 | `terrain_prior_recorder.py` 89–107 | M4 |
| F10 | stairs_prior_recorder의 prune은 0.20 기울기의 `find_flights` 구간에서 4 m 넘게 떨어진 voxel을 버린다. 완만한 경사로의 점이 지워질 수 있다 | `stairs_prior_recorder.py` 194–216 | M6 |
| F11 | 하니스는 GT TF를 쓰고 /scan이 없으며 2D 지도가 비어 있다. 그래서 아래에서 플랫폼 벽을 관통하는 계획이 나오고, 그 때문에 `GUARD_FOOT`가 필요했다 | `guard_matrix.sh` 31–33 | 17.13 |

### 17.2 대책 순서와 P1–P8
정렬 기준은 안전 가치(낙하 > 영구 정지 > 우회)이고, 같으면 추가 런타임 요소가 적은 쪽이 먼저다.

| 순 | 대책 | 보고서 순위 | P | 추가 런타임 요소 | 막는 것 | 막지 못하는 것 |
|---|---|---|---|---|---|---|
| M1 | footprint 게이트 | (신규) | P1, P5 | 없음. 기존 critic 안에서 주기당 마스크 1장 | 앞뒤 사각으로 띠나 벽에 밀고 들어가기 | 띠가 아직 생기지 않은 사각 안의 가장자리, Orin CPU(미측정) |
| M2 | 궤적 통로 ±0.41 | 2 | P1 | 없음. 매핑 산출물과 prior 폭만 바뀜 | 등록 폭이 열린 옆면을 덮어서 생긴 낙하 | 걸은 선 자체가 가장자리 0.41 m 안을 지난 경우, 점군 폭 과대 추정 |
| M3 | 감속 | 3 | P6, P1 | 노드 1개, 포크 수정 1곳 | 늦게 생긴 증거나 사각 쪽 운동에서의 정지 거리 부족 | 증거가 끝내 없는 가장자리, 잘못 등록된 통로 |
| M4 | 층 경로와 정렬 | 5 | P3, P7, P5 일부, P2 | 플러그인 1, critic 1, 토픽 2 | 층 사이를 가장자리나 열린 옆면으로 가로지르는 계획, 비정렬 진입, `GUARD_FOOT` | 미등록 연결로, 같은 높이의 분리된 영역, 통로 위 목표 |
| M5 | 탈출 | 6 | P2 | critic 안의 규칙, 플래너의 시작점 이동 | 띠에 닿은 채 시작하거나 멈춘 영구 정지 | 닿게 된 원인, S0가 40셀을 넘을 때, 양쪽이 띠인 통로에서의 전진 |
| M6 | 완만한 경사로 | 7 | P4 | 없음. 매핑 시점 | 8.6–11.3°로 걸은 경사로가 등록되지 않는 것 | 걷지 않은 경사로, 8.6° 미만 |
| – | 낙차 증거 | 8 | P6 | 보류 | | |

- M1을 켜면 현재 자세가 footprint 안의 lethal과 겹친 채 시작하는 경우가 늘어난다. 그래서 **M1과 M5는 함께 켠다.**
- M4의 좁은 통로 진입은 M2 때문에 엄격해진다(5.7°). 그래서 M2를 켤 때는 M4도 함께 쓴다.

### 17.3 M1. MPPI footprint 게이트 (P1, P5)
**결함.** 코드 읽기로 찾았고 검증하지 않았다.

```
costAtPose(x, y, θ): c = pointCost(중심); if consider_footprint && c ≥ possibly_inscribed_cost_(46): c = footprintCostAtPose(...)
로컬 inflation_radius 0.35 → 중심에서 0.35 m 밖의 비용은 0 → footprint 앞 0.35–0.82 m, 뒤 0.35–0.79 m, 모서리의 lethal 셀은 그 자세의 충돌이 아님
```

- 옆(0.31 m)에 있는 셀은 잡힌다. 16.4의 옆 정지와 맞는다.
- 메모리의 기록 "아래에서 플랫폼 벽이나 계단 옆을 밀고 오른다(FALL, dh 양수)"도 같은 원인으로 설명된다. 이것은 추정이다.
- 정면 접근에서 MPPI는 F 앞 링 바깥의 띠를 보지 못한다. F가 앞으로 가면서 링 셀이 F 안에 들어가 풀린다. 그래서 6절 성질 2와 3이 정면에서는 성립하지 않는다.
- 실기의 반경 0.35 m는 하니스의 0.5 m보다 사각이 더 크다. 하니스가 실기보다 낙관적이다.

**확인을 먼저 한다.** 17.12의 gtest `ObstacleCriticFrontGap`과 17.13의 하니스 정면 접근 T1 한 쌍으로 확인한다. 게이트를 끈 쪽에서 overhang이 나오거나 edge_min이 0.05 m보다 작으면 결함으로 확정한다.

**수정.** 대상은 `obstacles_critic.hpp/.cpp`이고 [diag] 블록은 유지한다.
- 파라미터 `FollowPath.ObstaclesCritic.footprint_gate_radius` [m]. 기본 0.0은 지금 동작이다. 쓸 값은 0.92다(외접 반경 0.877 + 셀 반대각 0.035).
- 파라미터 `footprint_gate_stride` [steps], 기본 4.
- score() 시작에서 `near_`(uint8, 로컬 costmap 크기)를 만든다.
  - 값이 254인 셀을 한 변 k = ceil(radius/res) = 19 cells짜리 정사각형으로 팽창한다.
  - 가로 슬라이딩 합 한 번, 세로 한 번으로 O(nx·ny)다.
  - 배열은 크기가 바뀔 때만 다시 잡는다.
- costAtPose에 스텝 j를 넘긴다. 다음 조건을 모두 만족하면 `footprintCostAtPose`를 부른다.
  - 기존 분기가 footprint를 검사하지 않았다.
  - `near_[idx]`가 1이다.
  - `j == 0`이거나 `j % stride == 0`이거나 `j == last`다.
- 결과가 LETHAL이면 그 비용을 돌려준다. 아니면 **원래 중심 비용**을 돌려준다. 이렇게 하면 repulsion과 collision_margin 항이 지금과 같다.
- stride 4는 0.2 s다. 0.6 m/s에서 0.12 m, 0.30 m/s에서 0.06 m이고, 낙차 띠 두께(band_down 0.40 m)보다 작다. 0번 스텝은 늘 검사하므로 현재 자세의 접촉을 놓치지 않는다. M5가 이것을 쓴다.

**부작용.** 앞 연장 0.25 m가 모든 지형 lethal에 대해 실제로 지켜진다. 그래서 앞 장애물 앞에서 지금보다 0.25–0.47 m 일찍 멈춘다.

**CPU.**
- 마스크: 0.1 ms.
- 추가 검사 1회는 외곽선 약 88셀을 읽는다. 호스트에서 약 0.3 µs, Orin에서 약 0.8 µs로 추정한다.
- 최악은 모든 자세가 lethal 0.95 m 안에 있는 경우다. 2000×56/4 = 28,000회이므로 호스트 약 9 ms, Orin 약 22 ms다.
- 평지를 순항할 때는 0이다.
- 하니스에서 FollowPath 주기 시간을 기록한다(17.13). Orin 값은 실기 승인 뒤 잰다.

**막지 못하는 것.**
- footprint 밖의 사각에 있으면서 띠가 아직 생기지 않은 가장자리.
- stride 사이로 빠지는 1셀 두께의 lethal 선. 단, 0번 스텝과 마지막 스텝은 검사한다.
- Orin에서의 주기 초과.

### 17.4 M2. 궤적만으로 등록된 통로는 걸은 선 ±0.41 m (2순위, P1)
**변경.**
- `stairs_fit.trajectory_flight`에서 `traj_lane` 기본값을 0.8에서 0.41로 바꾸고, stairs.yaml `stairs_fit.traj_lane: 0.41`로 명시한다.
- 반환 dict에 `lateral_margin: 0.0`을 더한다. 이 키는 write_yaml 키에 이미 있다.
- p0는 걸은 시작점이므로 l = 0이 걸은 선이다.

**기존 지도.**
- `stairs_raster.rasterise`에 인자 `traj_half=0.41`을 더한다.
- `source == "trajectory"`인 flight의 strip을 [max(l_lo, −0.41), min(l_hi, 0.41)]로 자르고 margin은 0으로 둔다. flight_footprints와 같은 규칙이다.
- stairs_prior_publisher는 파라미터 `traj_strip_half`(0.41)로 이 값을 넘긴다.
- 지금 prior strip ±0.55는 0.9 m 열린 계단의 실제 옆면(±0.45)을 덮고, 그 지형 lethal을 8로 들어 올린다. 이 수정으로 그것이 없어진다.

**효과.**
- prior strip: ±0.55 → ±0.41
- drop lane: ±0.41로 그대로
- map_terrain에 굽는 폭: 1.6 → 0.82 (새 매핑만)
- flight_skirt 안쪽 경계: 0.41 + gap

**측면.** 새 키는 두지 않는다. `source: trajectory` 자체가 "양 옆 모름"을 뜻한다. gate(17.6.2)가 이를 `src=trajectory`로 넘기고, 진입 허용 yaw는 lane 폭에서 계산되어 5.7°가 된다(17.6.4).

**소유자 결정과의 관계.**
- 16절에서 "prior cap은 소유자 판단으로 남김"이던 항목을 과제 지시(걸은 선 ± 반폭 + 여유)대로 닫는다.
- 폭을 모르는 통로를 좁은 계단으로 취급하는 것이다. 줄이는 것은 측정한 폭이 아니라 측정한 적 없는 ±0.8 m라는 주장이다.
- 그래서 "live margin은 좁은 계단에서만 줄인다"와 충돌하지 않는다.

**막지 못하는 것.**
- 걸은 선 자체의 횡오차. 매핑 보행이 가장자리 0.41 m 안을 지났다면 통로가 옆면을 넘는다.
- 점군으로 맞춘 flight의 폭 과대 추정.
- 계단 위 횡이탈. 이것은 M1과 낙차 띠가 받는다.

strip이 좁아지므로 비정렬 진입은 낙하 대신 정지가 된다. M4의 정렬 진입이 이를 푼다.

### 17.5 M3. 감속 (3순위, P6, P1)
노드는 `scripts/terrain_speed_limit.py`이고, 로직은 `haechi_terrain/speed_rules.py`(ROS 없음)에 둔다.

**입력.**
- TF map→base_link. 최신 값을 대기 없이 읽는다.
- `/terrain/drop_grid` (OccupancyGrid, 10 Hz).
- `/terrain/flight_gates` (17.6.2, TL).

**출력.**
- `/speed_limit` (`nav2_msgs/SpeedLimit`, percentage false, speed_limit [m/s], 0.0 = NO_SPEED_LIMIT). 모드가 true일 때만 낸다.
- `/terrain/speed_limit_state` (`std_msgs/String`, JSON {limit, applied, reasons}). 모드와 관계없이 2 Hz로 낸다.

10 Hz로 평가하고, 활성 조건 가운데 가장 작은 값을 쓴다.

| 이름 | 조건 | 제한 [m/s] |
|---|---|---|
| flight | base_link가 어떤 gate의 s ∈ [−1.0, L+1.0], l ∈ [−zr−0.3, zl+0.3] 안에 있다 (17.6.2 좌표) | 0.30 |
| drop_ahead | drop_grid 값 100인 셀이 base_link footprint 사각형에서 1.5 m 안에 있고 운동 방향 반평면에 있다. 속도가 0.05 m/s 미만이면 모든 방향을 본다 | 0.25 |
| side_back | 추정 속도가 \|vy\| > 0.10 또는 vx < −0.05 (base 프레임) | 0.30 |
| restart | 0.05 m/s 미만으로 5.0 s 이상 있다가 움직이기 시작한 뒤 2.0 s 동안 | 0.30 |
| drop_stale | drop 입력이 켜져 있는데 drop_grid가 1.0 s 넘게 오지 않는다 | 0.30 |
| tf_stale | TF가 0.5 s 넘게 낡았다 | 0.25 |

**속도 추정.** 10 Hz로 쌓은 base_link 자세를 0.3 s 전 자세와 차분하고 base 프레임으로 돌린다. 토픽 이름에 기대지 않기 위해서다.

**해제와 발행.**
- 모든 조건이 풀린 뒤 1.0 s를 유지하고 NO_SPEED_LIMIT을 보낸다.
- 값이 바뀌면 즉시 보내고, 그 밖에도 0.5 s마다 다시 보낸다.

**상한과 하한.**
- 계산값이 `max_speed`(0.6 = MPPI vx_max) 이상이면 NO_SPEED_LIMIT을 보낸다. F5 때문이다.
- 하한은 0.10이다.

**포크 수정** (`optimizer.hpp/.cpp`).
- `setSpeedLimit`은 (speed_limit, percentage)를 멤버에 저장하고, 본문은 `applySpeedLimit()`로 옮긴다.
- `reset()`은 `constraints = base_constraints` 다음에 `applySpeedLimit()`을 부른다.
- 절대값 ratio는 [0, 1]로 자른다.
- 이렇게 하면 fallback(), reset_period, 새 목표의 reset이 제한을 버리지 않는다.
- 0.5 s 재발행은 controller 재기동(lifecycle)과 늦게 붙은 구독자를 위한 것이다.

**정지 거리.** 감속도 1.5 m/s², 지연 1 s를 가정하면 0.6 m/s에서 0.72 m, 0.30에서 0.33 m, 0.25에서 0.27 m다.

**런치.**
- `speed_limit:=false|log|true`를 haechi.launch.py와 haechi_nav.launch.py에 두고, 기본은 log다.
- drop_guard:=false면 drop 입력 토픽을 ''로 두어 drop_ahead와 drop_stale을 끈다.

**막지 못하는 것.**
- 증거가 한 번도 생기지 않는 사각 안의 가장자리.
- 잘못 등록된 통로.
- SpeedLimit은 wz도 같은 비율로 줄인다. 통로 근처의 회전 상한은 0.4 rad/s가 된다.

### 17.6 M4. 층 경로와 정렬 진입 (5순위, P3, P7, P5 일부)
**어디에 두나.** 포크의 새 global planner 플러그인에 둔다.
- `nav2_level_route_planner::LevelRoutePlanner`는 `nav2_navfn_planner::NavfnPlanner`를 상속하고, planner id는 "GridBased" 그대로 쓴다.
- 그래서 BT, NAVI, 하니스의 목표 전송이 바뀌지 않는다.
- 기존 GridBased 파라미터(tolerance 0.55, use_astar, allow_unknown)도 그대로 적용된다.
- BT 노드로 나누는 안과 nav2_route 안은 17.14에서 기각한다.

#### 17.6.1 층을 아는 방법: level_map
목표는 2D이고, terrain_global_node는 높이를 갖지 않으며, 실기 SLAM z는 뛴다. 그래서 층은 **매핑 때의 지면 높이**에서 출발과 목표 두 점만 읽는다.

**기록.**
- terrain_prior_recorder에 파라미터 `elevation_topic`을 둔다. 기본은 `/elevation_mapping_node/elevation_map_raw`이고, ''이면 끈다.
- 콜백은 기존 `cb`와 같은 grid_map 인덱스 규칙(인덱스 0 = +x/+y 모서리)을 쓴다. judge_radius 안의 유한한 'elevation' 값을 `self.elev`에 마지막 값으로 쓰고, 먼저 `_ensure`로 격자를 키운다.
- 저장되는 npz의 기존 키 `elevation`이 이제 채워진다.

**요약.**
- stairs_fit CLI가 등록을 마친 뒤 `<out>/terrain_prior.npz`를 최대 30 s 동안 0.5 s 간격으로 기다린다.
- `haechi_terrain.levels.build_level_map`으로 0.20 m 셀을 만든다. 하위 셀(0.10 m 격자면 4개) 가운데 유효한 것이 2개 이상이고 최대−최소가 0.10 m 이하인 셀만 중앙값을 갖고, 나머지는 모름이다.
- 결과는 map_stairs.yaml 최상위 키 `level_map`에 넣는다: `{x0, y0, res: 0.2, w, h, z0, dz: 0.1, data: base64(zlib(uint8, 행 우선, 255 = 모름, 0..100))}`.
- z가 0..100 범위 밖인 셀은 모름으로 두고 그 수를 로그에 남긴다. 파일이 없으면 키를 쓰지 않고 WARN을 낸다.
- 로그에는 "level map: WxH @0.20 m, known N %" 한 줄을 남긴다.
- NAVI는 바꾸지 않는다(F8).

**발행.**
- stairs_prior_publisher에 파라미터 `level_topic`을 둔다. 기본은 `/terrain/level_map`이고, ''이면 끈다.
- 메시지는 `nav_msgs/OccupancyGrid`다. map 프레임, TL reliable depth 1이고, 시작할 때 한 번 보낸 뒤 10 s마다 다시 보낸다.
- resolution 0.2, `origin.position.z = z0`, data는 −1 = 모름, v = round((z − z0)/0.10) ∈ [0, 100]이다.

**조회 규칙.** C++과 Python에서 같다.
- 중심이 (x, y)에서 0.30 m 안인 셀 가운데 known이 50 % 이상이어야 한다.
- known의 70 % 이상이 그 중앙값 z_m에서 ±0.10 m 안이면 z_m을 돌려준다. 아니면 모름이다.

**라이브 z 대조 (출발점만).**
- `TF map→lidar_frame z − 0.74`와 출발 층 z의 차가 0.35 m를 넘으면 fallback한다.
- TF가 없으면 대조를 건너뛴다.
- 라이브 z는 판정에 쓰지 않고 거부하는 데만 쓴다.

#### 17.6.2 통로 문: `/terrain/flight_gates`
stairs_prior_publisher가 낸다. 파라미터 `gates_topic`의 기본은 `/terrain/flight_gates`이고, ''이면 끈다. 메시지는 `visualization_msgs/MarkerArray`(map, TL reliable depth 1, 1 Hz 재발행)다. 계산은 `haechi_terrain/gates.py`(ROS 없음)에서 한다.

**flight 좌표.**
- a = axis (오르막 방향 단위벡터. merge_traversals가 아래→위로 정렬한다)
- n = lat = (−a_y, a_x)
- s_F = s0, s_H = s_end(f) = s0 + (n−1)·tread + 0.20, L = s_H − s_F

**lane [la, lb].** drop lane과 같은 규칙이다.
- trajectory: [max(l_lo, −0.41), min(l_hi, 0.41)]
- 그 밖: [l_lo + 0.05, l_hi − 0.05]

**통로 선 l\*.**
- l* = clamp(0, la + 0.41, lb − 0.41)
- la + 0.41 > lb − 0.41이면 l* = (la + lb)/2
- 0은 걸은 선이다. 모든 등록에서 p0가 걸은 시작점이기 때문이다.

**대기 거리 db, dt.**
- 기본 1.6 m (몸 길이 1.61 m).
- 안쪽 끝은 0.10 m다. 안쪽 끝은 다음 두 경우다.
  - 같은 staircase에서 z 순으로 이웃한 두 flight가 |H_k − F_{k+1}| ≤ 2.5 m(max_landing)이면, k의 위 끝과 k+1의 아래 끝.
  - `top_to`가 있으면 두 flight의 위 끝.
  - 예외(17.32, 2026-12-16): 첫 경우에서 두 flight의 축이 45° 이상 벌어진 ㄱ자 계단참은 0.10 m 대신 두 통로 선의 교점까지의 거리(최대 1.6 m)를 쓴다. 교점이 어느 한 끝에서 1.0 m보다 가깝거나 뒤에 있으면 0.10 m 그대로다.

**점.**
- F = p0 + a·s_F + n·l*
- H = p0 + a·s_H + n·l*
- B = F − a·db
- T = H + a·dt

**Marker.**
- ns "flight_gates", id = flight 번호(0부터), type LINE_STRIP, points [B, F, H, T] (z = z_bot, z_bot, z_top, z_top), scale.x 0.05.
- text: `"v=1 kind=<stairs|ramp> src=<points|trajectory> zl=<l_hi−l*> zr=<l*−l_lo> ll=<lb−l*> lr=<l*−la> db=<m> dt=<m>"`, 값은 소수 셋째 자리까지.

**받는 쪽 검증.**
- 다음을 모두 만족해야 한다: v = 1, 점 4개, 모든 값 유한, zl, zr, ll, lr ≥ 0, |H − F| ≥ 0.2 m.
- 하나라도 어기면 그 gate만 버리고 WARN을 한 번 낸다.

**받는 쪽 좌표.**
- 점 p → s = (p − F)·a, l = (p − F)·n.
- zone(통로 몸통) = s ∈ [0, L], l ∈ [−zr, zl].

#### 17.6.3 플래너
파라미터는 모두 `GridBased.` 아래에 둔다.

| 이름 | 기본 | 뜻 |
|---|---|---|
| level_route.enabled | false | false면 `NavfnPlanner::createPlan` 그대로 |
| level_route.gates_topic / level_topic | /terrain/flight_gates, /terrain/level_map | TL reliable로 구독 |
| level_route.level_tol | 0.20 m | 층을 묶는 허용치이자 층에 맞추는 허용치 |
| level_route.min_level_step | 0.30 m | z_top − z_bot이 이보다 작은 gate는 층 간선이 아니다. 막지도, 쓰지도 않는다 |
| level_route.max_hops | 3 | |
| level_route.query_radius | 0.30 m | 17.6.1 조회 반경 |
| level_route.live_z_frame / sensor_height / live_z_tol | lidar_frame / 0.74 m / 0.35 m | tol ≤ 0이면 대조하지 않는다 |
| level_route.hysteresis | 1.2 | 같은 목표(0.10 m 안)면, 직전 경로 길이가 최단의 1.2배 안일 때 직전 경로를 유지한다 |
| level_route.status_topic | /level_route/status | std_msgs/String. 결정이 바뀔 때만 낸다 |
| start_relax_radius | 0.0 m | 0보다 크면 시작 셀 비용이 253 이상일 때 시작점을 옮긴다(17.7) |

결정 로직은 `route_logic.cpp`에 두고 ROS를 쓰지 않는다.

```
decide(start, goal):
  G ← 검증된 gate 중 z_top − z_bot ≥ min_level_step;  비면 FALLBACK(no_gates)
  level_map 없음 → FALLBACK(no_level_map)
  levels ← G 양 끝 z를 정렬, 이웃 차 ≤ level_tol이면 한 층(단일 연결), 층 z = 평균
  goal이 어느 gate의 s ∈ [−0.5, L+0.5], l ∈ [−zr−0.1, zl+0.1] 안 → FALLBACK(goal_on_flight)
  Lg ← match(query(goal)); 없음 → FALLBACK(goal_level_unknown)
  start가 gate g의 같은 영역 안 → ON_FLIGHT:
      g의 두 끝 e마다 후보 = [g→e] (e의 층 == Lg) 또는 [g→e] + bfs(e의 층, Lg, max_hops−1, g 제외)
      추정 길이 최소; 없음 → FALLBACK(no_route)
  zs ← query(start); 없음 → FALLBACK(start_level_unknown)
  라이브 z가 있고 |z_live − 0.74 − zs| > live_z_tol → FALLBACK(live_z_mismatch)
  Ls ← match(zs); 없음 → FALLBACK(start_level_unknown)
  Ls == Lg → SAME_LEVEL
  bfs(Ls, Lg, max_hops): 단순 경로 전부(그래프가 작다). 길이 추정 = |start−첫 입구 대기점| + Σ(db+L+dt) + Σ|출구 대기점−다음 입구 대기점| + |마지막 출구 대기점−goal|
  최소 + hysteresis; 없음 → FALLBACK(no_route)
match(z): 층 z와의 차가 level_tol 이하인 층 중 가장 가까운 것
```

경로 조립은 `level_route_planner.cpp`에서 한다.

```
createPlan(start, goal):
  if !enabled: return NavfnPlanner::createPlan(start, goal)
  try:
    d = decide(...)
    if d == FALLBACK: path = NavfnPlanner::createPlan(start, goal)
    else:
      copy ← 전역 costmap 사본(원본 잠금 아래 operator=); 층 간선 gate 전부의 zone 사각형 → setConvexPolygonCost(LETHAL)
      SAME_LEVEL: path = planOn(copy, start, goal, tolerance_)
      ROUTE/ON_FLIGHT: path = assemble(d, copy)
      path가 비면 → NavfnPlanner::createPlan(start, goal)
  catch(...): path = NavfnPlanner::createPlan(start, goal)
  path가 비었고 start_relax_radius > 0이고 cost(start) ≥ 253 → 17.7의 시작점 이동 후 한 번 더
  status 발행(바뀐 때만); return path

planOn(cm, s, g, tol): saved = costmap_; costmap_ = cm; makePlan(s.pose, g.pose, tol, p); costmap_ = saved

assemble(route, copy):
  cur = start
  for (gate g, up) in route:
    (entry, in, out, exit) = up ? (B, F, H, T) : (T, H, F, B)
    ON_FLIGHT 첫 홉: q = start를 l* 선에 투영(s를 [0, L]로 자름); 직선 start→q→out→exit
    그 밖: |cur−entry| > 0.6이면 leg = planOn(copy, cur, entry, 0.0) (비거나 끝이 entry에서 0.10 m 넘게 → 실패)
           아니면 직선 cur→entry; 이어서 직선 entry→in→out→exit
    직선 부분의 모든 자세: 실제 전역 costmap 비용 < 253이 아니면 실패(flight_blocked)
    cur = exit
  leg = planOn(copy, cur, goal, tolerance_); 비면 실패
  이어 붙이기(1 mm 안 중복 점 제거), header = global_frame_, now
```

**직선 자세.**
- 간격은 costmap 해상도이고 z는 0이다.
- yaw는 진행 방향이다. 통로 위에서는 ±a다.
- 마지막 자세의 yaw는 NavFn이 목표 yaw로 둔다.

**사본에서 flight zone을 막는 이유.**
- leg는 같은 층의 두 점을 잇는다.
- 막지 않으면 NavFn이 같은 층의 목표로 가면서 방금 내려온 flight를 다시 오르고, 반대편 가장자리 띠(값 99 → 251, 지날 수 있음)를 넘는 길을 고를 수 있다. 16.4의 rand52가 37회 중 25회 그랬다.
- 사본은 이 계획에만 쓰고 어떤 costmap에도 들어가지 않는다.
- 막힌 사본에서 길이 없으면 오늘의 NavFn을 쓴다.
- `clearRobotCell`도 사본에만 쓴다. 지금은 공유 전역 costmap 셀에 쓰지만, leg에서는 그 부작용이 사라진다.

**스레드.**
- gates와 level_map은 구독 콜백에서 `std::shared_ptr<const T>`를 통째로 바꾼다. createPlan은 시작할 때 포인터를 복사한다.
- 대기는 없다. TF는 `tf2::TimePointZero`로 즉시 조회하고, 실패하면 대조를 생략한다.

**상태 문자열 예.** `decision=route hops=g0:up start_z=-0.74 goal_z=-0.10 legs=2 reason=- ms=3.1`

#### 17.6.4 정렬 진입: MPPI `LaneAlignCritic`
**파일.**
- `critics/lane_align_critic.hpp/.cpp`
- 순수 도우미 `tools/lane_gates.hpp`: gate 텍스트 파싱, θ_fit, 영역 판정. 플래너와 같은 규칙을 복제한다. 패키지 사이에 의존을 만들지 않기 위해서다.

**파라미터** (`FollowPath.LaneAlignCritic.`).

| 이름 | 기본 |
|---|---|
| enabled | false |
| cost_weight | 8.0 |
| cost_power | 1 |
| gates_topic | /terrain/flight_gates |
| yaw_tolerance | 0.03 rad |
| entry_yaw_max | 0.14 rad (8.0°. 처음 0.17이었다. 평가 기준 10°에서 0.26°만 남아 g2r112가 10.02°로 들어갔다. 로봇은 작은 yaw를 다듬지 못해 2° 여유를 둔다) |
| entry_penalty | 400.0 |
| entry_margin | 0.10 m |
| corridor_axis_margin | 0.5 m |
| corridor_lat_margin | 0.6 m |
| path_tangent_max | 0.44 rad |
| lookahead | 0.6 m |
| trajectory_point_step | 2 |

**score() 단계.**
1. **맞물림.**
   - 경로에서 로봇에 가장 가까운 점 i0와, 경로 길이로 0.6 m 앞의 점 i1을 찾는다. t = path[i1] − path[i0]이고, |t| < 0.1 m면 끝낸다.
   - 다음 두 조건을 만족하는 첫 gate와 맞물린다.
     - base_link의 (s, l)이 s ∈ [−db−0.5, L+dt+0.5], l ∈ [−zr−0.6, zl+0.6] 안에 있다.
     - ∠(t, ±a) ≤ 0.44 rad이다.
   - t·a > 0이면 오르막이다. 목표 yaw는 ψ* = atan2(±a)다.
2. **진입 허용각.**
   - θ_e = min(entry_yaw_max, θ_fit)다.
   - θ_fit는 x_f·sinθ + w·cosθ ≤ min(ll, lr) − 0.02를 만족하는 최대 θ이고, [0, entry_yaw_max]에서 이분법으로 찾는다. x_f는 footprint 꼭짓점 |x|의 최대(0.82), w는 |y|의 최대(0.31)다.
   - θ = 0에서도 식을 만족하지 못하면 θ_e = 0.02다.
   - 예: 궤적 통로(±0.41)는 0.099 rad(5.7°), 0.9 m 점군 통로는 0.087 rad, 한쪽 여유 min(ll, lr)이 0.44 m 이상인 통로는 0.14 rad.
3. **궤적 i, 스텝 j (2 간격) 평가.**
   - e = |wrap(yaw_ij − ψ*)|이고, align += max(0, e − yaw_tolerance)다.
   - 그 자세로 돌린 footprint 꼭짓점을 a에 투영한 구간 [lo, hi](F 기준 s)를 구한다.
   - 이 구간이 [−entry_margin, L + entry_margin]과 겹치고 e > θ_e면 viol += 1이다. (17.18-5부터: "이 구간"은 지금 자세의 footprint가 아니라 ψ*까지 제자리로 도는 동안 쓸고 가는 구간이다.)
4. **비용.** cost_i = cost_weight·align/n_j + entry_penalty·viol/n_j이고, `data.costs += cost^power`. fail_flag는 건드리지 않는다.

**효과.**
- B에서 F까지 1.6 m 동안 yaw를 맞춘다.
- yaw가 맞지 않으면 footprint 앞이 첫 단 0.10 m 앞에 닿기 전에, 평지에서 멈춰 돈다. 이때 base_link는 첫 단에서 0.92 m 이상 뒤에 있으므로 반경 0.877 m 회전원이 첫 단을 넘지 않는다.
- 몸이 통로를 다 빠져나갈 때까지는 돌지 않는다. 즉 직선으로 통과한다.
- 내려갈 때는 ψ*가 내리막 방향이므로 머리부터 내려간다.

**크기.**
- 0.2 rad 오차는 8·0.17 = 1.4다. PathAlign(6.0 × 평균 거리), PathAngle(5.0 × rad)과 같은 크기라 경로 추종을 이기지 않고 yaw만 정한다. 다른 critic은 57° 아래의 yaw를 보지 않는다.
- 진입 위반 비용(400 × 비율)은 충돌 비용(18 × 10000)보다 작고 나머지 비용보다 크다.

**두지 않는 것.** 횡 위치 항(가운데나 l*로 끄는 항)은 두지 않는다. Rotation Shim도 쓰지 않는다.

#### 17.6.5 "통로 중앙으로 당기지 않는다"와 다른 소유자 결정
- **통로 위의 경로.**
  - 통로 위 경로는 l* 위의 직선이다. l*는 걸은 선이고, 걸은 선이 lane 가장자리에서 0.41 m 안쪽일 때만 경계 쪽으로 옮긴다.
  - 넓은 통로에서는 가운데로 보내지 않는다. 가운데가 되는 것은 lane이 0.82 m보다 좁을 때뿐이고, 그때는 몸이 들어가는 선이 그것 하나다.
  - 이것은 비용장이 아니라 경로의 기하다. costmap에는 아무 값도 더하지 않고, critic은 yaw만 본다.
  - 걸은 횡위치를 따라 직선으로 건너는 것은 보고서가 인용한 Spot의 방식이다.
- **대기점.** 대기점도 l*(걸은 선) 위에 있다. 보고서가 지적한 "대기 자세를 중심선에 두면 충돌"을 이렇게 피한다.
- **사본의 flight zone.** 사본의 flight zone LETHAL은 leg를 계획할 때만 쓴다. 발행하지 않고 어떤 layer에도 들어가지 않는다. 막힌 사본에서 길이 없으면 오늘의 계획으로 돌아가므로, 오늘 생기지 않을 정지를 만들 수 없다. 그래서 "prior는 치명이 아니다"와 충돌하지 않는다.
- **level_map.**
  - level_map은 출발과 목표 두 점을 판정하는 데만 쓴다.
  - 비용, 마스크, 장벽으로 쓰지 않는다. 가장자리 근처 셀은 모름이어서 가장자리 정보를 담지 않는다.
  - 기각된 "매핑 때 본 가장자리를 prior로"와는 다르다고 판단한다. 다만 인접하므로 17.15 질문 1로 확인받는다.
- **변경하지 않는 결정.**
  - 측벽은 그리지 않는다.
  - live margin은 좁은 계단(M2 포함)에서만 줄인다.
  - lethal_as 99와 prior cap 89는 그대로 둔다.
  - min_slope 전역값은 바꾸지 않는다.

#### 17.6.6 정보가 없을 때 (fallback)
아래 경우는 모두 같은 입력으로 `NavfnPlanner::createPlan`을 부르므로 오늘과 같은 경로가 나온다.

| 상황 | 결정 이유 |
|---|---|
| enabled false | – |
| gates 없음, 모두 무효, 층 간선 gate 없음 | no_gates |
| level_map 없음 (옛 지도, 기록 실패) | no_level_map |
| 목표가 통로 위 | goal_on_flight |
| 출발이나 목표의 층을 모름 (미관측, 가장자리 근처, 어느 층과도 0.20 m 넘게 다름) | *_level_unknown |
| 라이브 z 차가 0.35 m를 넘음 | live_z_mismatch |
| 층을 잇는 등록 경로가 없음 (미등록 연결로, island) | no_route |
| 같은 층인데 막힌 사본에서 길이 없음 / leg 실패 / 직선 부분이 253 이상 / 예외 | same_level_blocked, leg_failed, flight_blocked, exception |

#### 17.6.7 막지 못하는 것
- 미등록 연결로. 이때는 오늘의 자유 계획을 쓴다.
- 같은 높이에 있는 분리된 영역. 같은 층으로 판정된다.
- 통로 위에 놓인 목표.
- 평면이 겹치는 층. level_map은 한 xy에 하나의 높이만 기억한다.
- 목표 쪽 level_map 자체가 틀린 경우.
- SLAM 프레임이 매핑 때와 어긋나 flight가 실제와 다른 곳에 있는 경우.
- 좁은 플랫폼이라 대기점에서 회전할 공간이 없는 경우. 이때는 정지한다.
- 꺾이는 계단의 1.2 m 계단참.

### 17.7 M5. 탈출 (6순위, P2)
ObstaclesCritic 안의 규칙이다. 파일은 `obstacles_critic.cpp/.hpp`이고, 순수 도우미는 `tools/footprint_escape.hpp`에 둔다.

**파라미터** (`FollowPath.ObstaclesCritic.`).

| 이름 | 기본 |
|---|---|
| escape_enabled | false |
| escape_max_cells | 40 |
| escape_depth_tol | 0.02 m |
| escape_reset_time | 1.0 s |
| escape_pose_cost | 0.10 |

**score()마다.**
1. **S0 구하기.**
   - 현재 자세(`data.state.pose`)의 footprint 경계 상자 안 셀 가운데, 비용이 254이고 셀 중심이 footprint 안이거나 경계에서 res/2 안인 셀을 모은다.
   - 0 < |S0| ≤ 40이면 탈출 모드다.
   - |S0| > 40이면 탈출 모드가 아니며, 오늘처럼 모든 궤적이 충돌해 정지한다.
2. **래칫.**
   - 셀 키는 map 프레임의 (floor(x/res), floor(y/res))다.
   - 키마다 ref(c) = min(이전 ref, 이번 주기의 깊이 d0(c))로 갱신한다.
   - S0가 1.0 s 동안 비어 있으면 ref를 비운다.
   - 깊이 d_P(c)는 footprint 볼록 다각형 안쪽으로의 부호 거리다(안 +, 밖 −). d_P(c) = min_e n_e·(c_P − v_e)이고, n_e는 변 e의 안쪽 법선, c_P는 자세 P 기준 좌표다.
3. **탈출 모드에서 자세 P(모든 스텝) 판정.**
   - 외곽선(LineIterator)에 S0 밖의 lethal 셀이 하나라도 있으면 충돌이다. 지금과 같다.
   - S0의 어떤 c든 d_P(c) > ref(c) + 0.02면 충돌이다.
   - 그 밖에 외곽선이 S0 셀에 닿으면 허용하고, traj_cost += escape_pose_cost.
   - 자세 중심이 S0 외접원(중심은 S0 무게중심)에서 0.877 + 외접원 반경보다 멀면 깊이 검사를 생략한다.
   - M1이 꺼져 있어도 탈출 판정은 외곽선 전체를 본다.

**왜 더 파고들 수 없나.**
- 띠의 다른 셀이 외곽선에 새로 닿는 운동은 그대로 충돌이다.
- 이미 닿은 셀은 footprint 안쪽으로 더 들어갈 수 없다. 1셀 두께의 띠에서도 전진하면 그 셀의 깊이가 커지므로 거부된다.
- 래칫은 기준을 낮추기만 한다. 그래서 주기마다 0.02 m씩 기어드는 운동(20 Hz면 0.4 m/s)이 불가능하다. 실제 깊이는 에피소드 최소 깊이 + 0.02 m를 넘지 못한다.
- 궤적의 0번 점은 현재 속도로 model_dt만큼 간 자세다. 띠 쪽으로 움직이는 중이라면 0번 점부터 거부되어 모든 궤적이 충돌하고, 오늘처럼 정지한다.
- 허용된 자세는 비용을 더 받으므로, 자유 궤적이 있으면 그쪽이 이긴다.
- 띠를 따라 미끄러지는 운동(깊이 유지, 새 셀 없음)은 허용된다. 겹침이 패딩 0.03 m와 band_up 0.05 m 안에 머물러 가장자리에 더 다가가지 않기 때문이다.

**플래너의 시작점 이동.**
- 시작 셀 비용이 전역에서 253 이상이면 NavFn은 이웃이 모두 막혀 실패한다.
- 이때 `start_relax_radius` 0.6 m 안의 셀을 거리 순으로 보고, 다음을 만족하는 첫 셀을 시작점으로 삼아 다시 계획한다.
  - 비용이 253 미만이다.
  - 시작점에서 그 셀까지의 직선(LineIterator)이 254 셀을 지나지 않는다.
- 다시 만든 경로 앞에 그 직선을 붙인다.

**BT와 behavior.**
- 바꾸지 않는다.
- 하니스 BT에는 BackUp이 없다.
- 실기 BT의 BackUp은 현재 자세가 충돌이면 거부한다.

**CPU.**
- 탈출 모드에서만 든다. 자세마다 깊이 계산(|S0|×4번 내적)과 외곽선 걷기를 한다.
- 최악(|S0| = 40)은 호스트 약 5 ms, Orin 약 15 ms로 추정한다.

**막지 못하는 것.**
- 닿게 된 원인. M1, M3, M4가 줄인다.
- |S0| > 40인 깊은 겹침.
- 양쪽이 띠인 0.90 m 통로에서의 전진. 물러나기만 한다.
- 가짜 띠 앞에서의 후퇴.
- 전역 기억이 확정되기 전, 경로가 같은 띠로 다시 이끄는 반복.

### 17.8 M6. 완만한 경사로 2차 검출 (7순위, P4)
라이브러리 `haechi_terrain/stairs_fit.py`를 고친다.

**새 함수 `gentle_traversals(t, foot, first, c)`.**
1. `cand, z, slope = find_flights(t, foot, min_slope=gentle_min_slope (0.15), min_run=gentle_min_run (1.0), close_m=c.close_m)`
2. 각 cand의 호 길이 구간을 gentle_pad(0.5 m)만큼 넓혀, 1차(0.20) 구간과 겹치면 버린다.
3. 앞뒤 평지를 찾는다.
   - i0 앞 gentle_flat_search(2.0 m) 안에서, |slope| < gentle_flat_slope(0.05)가 gentle_flat_len(0.5 m) 이상 이어진 구간을 찾고 그 z 중앙값을 z_a로 둔다.
   - i1 뒤에서 같은 방식으로 z_b를 구한다.
   - 둘 다 있고 |z_b − z_a| ≥ gentle_min_rise(0.20)일 때만 남긴다.

**fit_run.**
- 1차 등록 뒤 `gentle_pass`(기본 true)면 `merge_traversals(gentle, strict=True)`로 묶은 각 flight에 fit_ramp만 쓴다. fit_flight와 trajectory_flight는 쓰지 않는다.
- 성공하면 `detect: "gentle"`을 붙여 자기 staircase로 더한다. 실패하면 로그만 남긴다.

**fit_ramp와 write_yaml.**
- fit_ramp의 기하 하한 0.15를 `c.get("ramp_min_gradient", 0.15)`로 바꾸고, min(0.15, gentle_min_slope)를 넘긴다. 기본 동작은 같다.
- write_yaml 키에 "detect"를 더한다.

**recorder.** `stairs_prior_recorder.prune`이 1차 구간과 gentle 후보 구간(평지 조건 없이) 근처의 voxel을 모두 남긴다(F10).

**병합 회귀 (통과 조건, 17.12).**
- 기울기 0.5인 두 flight 사이에 0.6 m 계단참이 있는 합성 궤적에서 1차는 2개, 2차는 0개여야 한다.
- 1차를 0.15로 돌리면 둘이 하나로 붙는다는 사실도 같은 시험이 고정한다. 전역 임계값을 내리지 않는 이유다.

**막지 못하는 것.**
- 걷지 않은 경사로.
- 8.6° 미만의 경사로.
- 곡면 경사로.
- 계단에서 0.5 m 안에 붙은 경사.
- 2 m 안에 0.5 m 이상의 평지 끝이 없는 경사.

**소유자 결정.** 채택된 안("겹치지 않는 구간만 0.15, fit_ramp만")을 그대로 구현하고 "0.2 m 이상 다른 두 평지" 조건을 더한다. 계단 임계값 0.20은 그대로다.

### 17.9 8순위(낙차 증거) 보류 이유
- 통과 기준(낙하 0, 영구 정지 0, 도달)은 M1–M5에 달려 있다. 늦게 생기는 첫 증거는 M3가 속도로 받는다.
- 남은 근거리 오검출은 먼저 FP 면적으로 잰다(17.13).
- 다음 둘 중 하나가 생기면 방위별 거리 점프 검사와 무반사·낮은 상한 구분을 연다.
  - 라운드에서 기억 FP가 0.25 m²를 넘는다.
  - 낙하 원인이 늦은 증거로 판명된다.

### 17.10 파일별 변경, 파라미터, 런치, CPU
#### 17.10.1 이 저장소 `/home/chang/navi_ws/src/elevation_mapping_cupy/elevation_mapping_cupy/`
| 파일 | 변경 | 책임 |
|---|---|---|
| `haechi_terrain/gates.py` | 신규 | `compute_gates(flights, staircases, stage=1.6, stage_inner=0.10, clear=0.41, lane_inset=0.05, traj_half=0.41, max_landing=2.5)`, `format_text`/`parse_text` |
| `haechi_terrain/levels.py` | 신규 | `paint`, `build_level_map`, `encode`/`decode`, `query`, `wait_for_file(path, timeout)`, `from_prior_npz` |
| `haechi_terrain/speed_rules.py` | 신규 | `SpeedRules.update(t, pose, drop_xy, gates) -> (limit, reasons)`, 17.5 표 |
| `haechi_terrain/stairs_fit.py` | 수정 | trajectory_flight(0.41, lateral_margin 0), `gentle_traversals`, fit_run 2차, fit_ramp 하한 파라미터, write_yaml "detect" |
| `haechi_terrain/stairs_raster.py` | 수정 | rasterise `traj_half` (trajectory flight strip ±0.41, margin 0) |
| `scripts/stairs_fit.py` | 수정 | terrain_prior.npz를 최대 30 s 기다림, level_map을 meta에 넣음, 로그 한 줄 |
| `scripts/terrain_prior_recorder.py` | 수정 | `elevation_topic` 구독, `elev` 채움 |
| `scripts/stairs_prior_recorder.py` | 수정 | prune이 gentle 후보 근처 voxel도 남김 |
| `scripts/stairs_prior_publisher.py` | 수정 | `gates_topic`, `level_topic`, `traj_strip_half`, `stage_distance`, `stage_inner`, `lane_clear` |
| `scripts/terrain_speed_limit.py` | 신규 | 17.5 노드 (mode log/true) |
| `config/setups/haechi/stairs.yaml` | 수정 | 새 키: stairs_fit의 traj_lane, gentle_\*, level_\*; publisher의 gates/level; `terrain_speed_limit` 섹션 |
| `launch/haechi.launch.py` | 수정 | `speed_limit` 인자(log)와 노드. drop 입력은 drop_on일 때만, gates는 stairs_map_on일 때만 |
| `launch/haechi_nav.launch.py` | 수정 | `speed_limit`, `flight_skirt`, `global_update_rate`를 그대로 넘김 (기본값 불변) |
| `CMakeLists.txt` | 수정 | `scripts/terrain_speed_limit.py` 설치 |
| `tests/test_gates.py`, `test_levels.py`, `test_speed_rules.py`, `test_stairs_fit_gentle.py`, `test_trajectory_lane.py` | 신규 | 17.12 |

package.xml은 바꾸지 않는다. nav2_msgs, visualization_msgs, std_msgs가 이미 있다.

#### 17.10.2 포크 `/home/chang/navi_ws/src/navi_nav2/`
| 파일 | 변경 | 책임 |
|---|---|---|
| `nav2_level_route_planner/package.xml`, `CMakeLists.txt`, `level_route_planner.xml` | 신규 | 의존: rclcpp, rclcpp_lifecycle, nav2_core, nav2_navfn_planner, nav2_costmap_2d, nav2_util, pluginlib, tf2_ros, nav_msgs, geometry_msgs, std_msgs, visualization_msgs, ament_cmake_gtest |
| `.../include/nav2_level_route_planner/route_logic.hpp`, `src/route_logic.cpp` | 신규 | Gate/LevelGrid 구조체, parse, clusterLevels, queryLevel, match, zone 판정, bfs, decide, 직선 생성 (ROS 없음, 약 300줄) |
| `.../include/nav2_level_route_planner/level_route_planner.hpp`, `src/level_route_planner.cpp` | 신규 | NavfnPlanner 상속, 구독, planOn, assemble, 시작점 이동, status (약 300줄) |
| `.../test/test_route_logic.cpp` | 신규 | 17.12 |
| `nav2_mppi_controller/src/critics/obstacles_critic.cpp`, `.../critics/obstacles_critic.hpp` | 수정 | M1 게이트, M5 탈출 ([diag] 유지) |
| `nav2_mppi_controller/include/nav2_mppi_controller/tools/footprint_escape.hpp` | 신규 | 마스크 팽창, 게이트 판정, S0, 깊이, 래칫 (헤더 전용, 순수) |
| `nav2_mppi_controller/.../critics/lane_align_critic.hpp`, `src/critics/lane_align_critic.cpp`, `tools/lane_gates.hpp` | 신규 | 17.6.4 |
| `nav2_mppi_controller/CMakeLists.txt`, `critics.xml` | 수정 | mppi_critics에 lane_align_critic.cpp 추가, `mppi::critics::LaneAlignCritic` 등록 |
| `nav2_mppi_controller/include/nav2_mppi_controller/optimizer.hpp`, `src/optimizer.cpp` | 수정 | SpeedLimit 유지, ratio 자르기 (미커밋 수정 유지) |
| `nav2_mppi_controller/test/escape_test.cpp`, `lane_align_test.cpp`, `test/CMakeLists.txt`, `optimizer_unit_tests.cpp`, `critics_tests.cpp` | 신규/수정 | 17.12 |
| `nav2_bringup/params/nav2_params_elevation.yaml` | 수정 | 아래 참고 |

`nav2_params_elevation.yaml`은 다음과 같이 바꾼다.
- ObstaclesCritic에 `footprint_gate_radius: 0.0`, `footprint_gate_stride: 4`, `escape_enabled: false`와 나머지 escape 값을 둔다. 모두 꺼진 값이다.
- planner plugin은 NavfnPlanner로 그대로 두고, LevelRoutePlanner로 바꾸는 예를 주석으로 둔다.
- LaneAlignCritic은 critics 목록에 넣지 않고 주석 예만 둔다. 새 빌드 없이 yaml만 받은 로봇에서 플러그인 로드가 실패해 Nav2가 뜨지 못하는 일을 막기 위해서다.

빌드와 시험은 조정자가 한다. 명령은 `cd ~/navi_ws && colcon build --packages-select nav2_mppi_controller nav2_level_route_planner && colcon test --packages-select nav2_mppi_controller nav2_level_route_planner`다.

#### 17.10.3 하니스 `/home/chang/data/haechi_sim/scripts/`
| 파일 | 변경 |
|---|---|
| `terrain_random.py` | `--gen 2`, `--levels full\|none`, `--ramp_deg`, empty_map_5cm, 걷지 않은 구조, 궤적 통로 오프셋, level_map (17.13) |
| `guard_matrix.sh` | `GUARD_GEN=2`면 env 이름 `g2r%03d`, `--gen 2`, 제한 시간 round 300 s / 그 밖 150 s |
| `nav2_params_stairs.py` | `GUARD_TERRAIN_NAV=1`이면 텍스트 편집 세 곳과 assert (17.13) |
| `guard_recorder.py` | `/level_route/status`, `/terrain/speed_limit_state`, `/speed_limit`을 있으면 기본으로 기록 |
| `guard_eval.py` | 17.13의 지표 |
| `guard_plot.py` | 신규: 주행마다 summary.png |
| `guard_report.py` | 새 열 추가, 실패 주행을 먼저 |
| `send_goal.py` | env `GUARD_CANCEL_AFTER`, `GUARD_RESEND_AFTER` (E1) |

다음 파일은 바꾸지 않는다: `guard_run.sh`, `envs.yaml`, `build_scene.py`, `elev_video_*.py`, `mode_up.sh`, `navi_services.launch.py`, `stack_stop.sh`. 그리고 작업자가 돌고 있는 동안에는 `guard_matrix.sh`를 고치지 않는다.

#### 17.10.4 NAVI: 변경 없음
- level_map은 이미 모든 산출물 목록(저장, 폐기, 정리)에 들어 있는 map_stairs.yaml 안에 넣는다. 새 파일 이름이 없으므로 폐기 목록 `_MAP_ARTIFACTS`를 고칠 필요가 없다.
- stairs_fit은 NAVI가 terrain_prior.npz를 지우기 전에 끝난다(F8).
- Nav2 기능은 포크 yaml로 켠다. SpeedLimit 토픽은 controller_server 기본값인 `speed_limit`이다.

#### 17.10.5 켜기 기본값
| 대책 | 켜는 곳 | 실기 기본 | 하니스 | 이유 |
|---|---|---|---|---|
| M1 | ObstaclesCritic.footprint_gate_radius | 0.0 | 0.92 | Orin CPU를 재지 않았고, 정지 위치가 바뀐다. 실기 확인 뒤 M5와 함께 켠다 |
| M2 | stairs_fit.traj_lane, publisher.traj_strip_half | 0.41 (켬) | 생성기 | 낙하 원인을 없앤다. prior 폭만 좁히고 운영 단계는 없다. 기존 지도에도 적용된다 |
| M3 | `speed_limit:=` | log | true | 동작을 바꾸지 않고 실기 log 계측(1순위)에 쓸 수 있다 |
| M4 플래너, critic | GridBased.plugin + level_route.enabled, critics 목록 | NavfnPlanner, 목록에 없음 | 켬 | 실기에서 검증하지 않았다. 플러그인이 없으면 Nav2가 뜨지 못할 위험이 있다 |
| M4 데이터 | publisher gates_topic, level_topic, recorder elevation_topic, stairs_fit level_map | 켬 | 생성기 | 받는 쪽이 꺼져 있으면 영향이 없는 수동적 데이터다 |
| M5 | escape_enabled, start_relax_radius | 끔, 0.0 | 켬, 0.6 | M1과 같다 |
| M6 | stairs_fit.gentle_pass | 켬 | 단위 시험 | 매핑 시점에만 영향이 있다. 병합 회귀 시험 통과가 조건이다 |

하니스에서 시험하는 후보 구성은 `drop_guard:=true flight_skirt:=0.6 speed_limit:=true`와 Nav2 네 기능이다. 실기에서는 소유자가 승인한 뒤 이 구성을 통째로 켠다.

#### 17.10.6 CPU (Orin NX 값은 호스트 대비 약 2.5배로 잡은 추정이며 측정하지 않았다)
| 요소 | 주기 | 호스트 | Orin NX | 비고 |
|---|---|---|---|---|
| M1 마스크 | 20 Hz | 0.05 ms | 0.1 ms | 100×100 격자를 두 번 지난다 |
| M1 추가 검사 | 20 Hz | 0–9 ms | 0–22 ms | lethal 0.95 m 안 자세 수에 비례, stride 4. 평지에서는 0 |
| M5 탈출 | 20 Hz, 접촉 중에만 | 2–5 ms | 5–15 ms | \|S0\| ≤ 40 |
| LaneAlignCritic | 20 Hz, 통로 근처에서만 | < 0.5 ms | < 1.5 ms | 2000 × 28 자세 |
| LevelRoutePlanner | 계획마다 (약 1 Hz) | 2–6 ms | 5–20 ms | 지도 복사 약 1 MB + leg 2–3번 (NavFn 측정값 0.6–2 ms) |
| terrain_speed_limit | 10 Hz | 약 1 ms | 2–3 ms | 코어 하나의 약 3 % |
| stairs_prior_publisher | 1 Hz | 무시 가능 | 무시 가능 | |
| terrain_prior_recorder 추가분 | 5 Hz, 매핑 때만 | 약 2 ms | 약 5 ms | |
| stairs_fit 추가분 | 저장 때 1회 | +2–10 s | | gentle 2차, level_map, npz 대기 ≤ 30 s |

제어 주기 예산은 50 ms(20 Hz)다. M1과 M5의 최악값을 더해도 이 예산을 넘지 않는지는 Orin에서 재야 하고, 이것이 실기 적용 조건이다.

### 17.11 실시간성과 fail-safe
| 요소 | 실행 위치 | 블로킹 | 실패 | 결과 |
|---|---|---|---|---|
| LevelRoutePlanner | planner_server 액션 스레드, 재계획마다 | 없음. TF는 즉시 조회, costmap 잠금은 복사하는 약 1 ms 동안만 | 입력 없음, 무효, 예외, leg 실패 | 오늘과 같은 NavFn (17.6.6) |
| 〃 | | | level_map 오류 (출발 쪽) | 라이브 z 대조로 fallback. 목표 쪽 오류는 못 막고, 로컬 낙차 띠와 M1이 받는다 |
| LaneAlignCritic | MPPI score, 20 Hz | 없음. gates는 shared_ptr 교체, 주기 중 할당 없음 | gates 없음, 무효 | 비용 0 (오늘과 같음). 충돌 판정은 ObstaclesCritic이 한다 |
| M1 게이트 | MPPI score | 없음 | CPU 초과 | 제어 주기가 늦어진다 (controller_server 경고). 위험 근처에서는 M3가 속도를 줄인다. 실기 적용 전에 측정한다 |
| M5 탈출 | MPPI score | 없음 | \|S0\| > 40, 계산 불능 | 오늘처럼 모든 궤적 충돌 → 정지 |
| terrain_speed_limit | 10 Hz 타이머 | 없음. TF timeout 0 | 노드 죽음 | 마지막 제한 유지 (Optimizer 수정). 제한이 없었다면 오늘과 같다 |
| 〃 | | | 입력이 낡음 | 0.30 또는 0.25로 내린다 |
| stairs_prior_publisher | 1 Hz 타이머 | 없음 | gate 계산 실패 | 그 gate만 빠진다 → 플래너는 다른 gate를 쓰거나 fallback |
| stairs_fit | 매핑 저장 때 | npz를 최대 30 s 기다림 (제어 루프 밖) | npz 없음 | level_map 키 없음 → fallback |

- 새 요소는 어느 것도 속도 명령을 내지 않는다. Collision Monitor, 하드웨어 E-stop, 소프트 취소의 경로가 그대로다. 계약서 181행이 말하듯 최종 안전은 하드웨어 E-stop에 있다.
- E-stop으로 멈췄다 풀리면 다음 셋이 적용된다.
  - restart 감속(2 s, 0.30).
  - 탈출 래칫 유지. 정지 중에는 S0가 그대로이므로 1 s 해제 조건이 걸리지 않는다.
  - 플래너는 현재 자세에서 다시 판정한다. 통로 위라면 ON_FLIGHT다.

### 17.12 단위 시험
Python 시험은 `cd /home/chang/navi_ws/src/elevation_mapping_cupy/elevation_mapping_cupy && python3 -m unittest discover -s tests -v`로 돌린다. C++ 시험은 17.10.2의 colcon 명령으로 돌린다.

| 파일 | 정상 | 경계 | 음수, 잘못된 입력 | 타임아웃 | E-stop |
|---|---|---|---|---|---|
| `test_gates.py` | 1.2 m 점군 flight: l* = 0, B/F/H/T 위치, db = dt = 1.6, 텍스트 왕복 | 걸은 선이 lane 끝에서 0.30 → l*를 0.41로 자름. lane 0.82 / 0.80 → 가운데. 계단참 2.0 m → 안쪽 끝 0.10, 2.6 m → 1.6. `top_to` | 걸은 선 오프셋이 음수, n=0, tread<0, axis 길이 0, NaN → 그 flight 제외 (이유 포함) | – | – |
| `test_levels.py` | 두 평지(0.0 / 0.5) + 수직 가장자리 → 양쪽 known, 가장자리 띠는 모름. encode/decode 오차 ≤ 0.05 m | spread 0.10 → known, 0.11 → 모름. 조회 known 50 % → 값, 49 % → 모름. z 범위 10 m 초과 셀 → 모름으로 세기 | 전부 NaN → None (키 없음). 깨진 base64 → ValueError | `wait_for_file` 0.2 s에 파일 없음 → None | – |
| `test_speed_rules.py` | 조건 없음 → 0.0. flight → 0.30. 1.0 m 앞 낙차 → 0.25 | 낙차 1.49 / 1.51 m, \|vy\| 0.10 / 0.11, vx −0.05 / −0.06, 정지 4.9 / 5.1 s, 해제 0.99 / 1.01 s | 전진 중 뒤쪽 낙차 → 제한 없음. 제한 ≥ max_speed → 0.0. max_speed ≤ 0 → ValueError | drop 1.1 s 낡음 → 0.30. TF 0.6 s → 0.25 | 6 s 정지(E-stop) 뒤 출발 → 2 s 동안 0.30 |
| `test_stairs_fit_gentle.py` | 두 평지 사이 10°, H 0.5 경사로 → 1개 (kind ramp, detect gentle) | 8.5° → 0, 8.7° → 1. 평지 높이차 0.19 → 0, 0.21 → 1 | 잡음 있는 평지 30 m (σ 0.02) → 0. 계단 0.5 m 안에 붙은 10° 구간 → 제외. **병합 회귀**: 0.5 기울기 두 flight + 0.6 m 계단참 → 1차 2, 2차 0, 그리고 `find_flights(…, 0.15)`는 1개 | 실기록 env `HAECHI_DS1027_RECORD`가 없으면 skipTest. 있으면 2.20 m와 3.00 m가 분리되고 3.95 m는 없음 | – |
| `test_trajectory_lane.py` | trajectory_flight → l_lo −0.41, l_hi 0.41, lateral_margin 0.0, p0가 걸은 선 위 | 옛 파일(±0.8, source trajectory) rasterise → strip ±0.41 | 점군 flight는 그대로 | – | – |
| `test_route_logic.cpp` | 1 gate로 층 경로, 계단참 2 gate, ON_FLIGHT 출발에서 목표가 위 → 위로 나감, SAME_LEVEL | level_tol 0.20 / 0.21, min_level_step 0.29 → 간선 아님, live z 0.34 → 경로 / 0.36 → fallback, hysteresis 1.19 / 1.21 | gate 텍스트 v=2, 점 3개, zl<0, NaN → 버림. island(간선 없음) → no_route. 목표가 통로 위 → fallback | level_map 없음, gates 없음 → fallback | – |
| `escape_test.cpp` | 측면 띠에서 멀어지는 운동 → 허용. 깊이 함수: 중심 0.31, 외곽선 0, 밖 − | 마스크: 셀 하나 → 반경 k인 정사각형, 격자 끝. 게이트 j=0,4,last → 검사, j=1 → 안 함. \|S0\| 40 → 모드, 41 → 끔 | 0.03 m 더 깊이 → 거부. 얇은 띠 위 전진(새 셀) → 거부. 래칫: 2주기째 0.015 m 깊어도 ref 유지 → 0.01 m 더 가면 거부 | S0가 0.9 s 비면 ref 유지, 1.0 s면 비움 | 정지 6 s 동안 S0 유지 → ref 유지 (해제 없음) |
| `lane_align_test.cpp` | 정렬된 궤적 → 0. 0.2 rad 오차 → 8·(0.2−0.03) | θ_fit(±0.41) = 0.099 ± 0.002. 1.2 m → 0.17. 접선 25° → 맞물림, 26° → 아님 | 통로 밖, gates 무효 → 0 | – | – |
| `optimizer_unit_tests.cpp` | setSpeedLimit(0.3) → reset() → vx_max 0.3 | limit 0.6 → base, 0.9 → base (ratio 1로 자름) | 0.0 → base 복원 | – | – |
| `critics_tests.cpp` `ObstacleCriticFrontGap` (통합) | – | – | footprint x −0.79..0.82, inflation 0.35/3.0 파라미터를 configure 전에 넣고, 원점 정지 궤적 + x = 0.65 m에 setCost 254 선: 게이트 0 → 충돌 아님 (**결함 기록**), 0.92 → 충돌 | – | – |

### 17.13 시뮬레이션 시험
**생성기** `terrain_random.py --gen 2`. 기본값 1은 지금 그대로다. gen 2의 새 추첨은 `default_rng(5000 + seed)`로 해서 기존 추첨 순서를 바꾸지 않는다.
- **주 접근로.** 늘 걸은 것으로 등록한다.
  - 계단의 70 %는 점군 맞춤(지금 규칙)이다.
  - 30 %는 궤적만으로 등록한다. p0는 첫 단 0.3 m 앞(s0 = 0.3), 걸은 선은 중심 + walk_offset이다. walk_offset ~ U(−0.15, 0.15)이고, |walk_offset| ≤ max(0, wa/2 − 0.41)로 자른다. 통로는 ±0.41, lateral_margin 0, source trajectory다.
- **경사로 각.** 60 %는 U(10°, 18°), 40 %는 U(8.6°, 11.3°)다. 모두 kind ramp로 등록한다. 11.3° 미만은 detect gentle이고, lateral_margin은 0.10이다.
- **걷지 않은 구조 (50 %).**
  - 바닥 위에 고립 상자 플랫폼을 둔다. 높이 0.35–0.8 m, 변 1.2–2.5 m, 접근로 없음이다.
  - 출발→B 직선과 그 밖의 바닥 경로에서 1.2 m 이상 떨어뜨린다.
  - 등록하지 않는다. 도달 판정은 그대로 한다.
- **level_map.**
  - GT 높이맵을 0.20 m 셀(4×4 중앙값)로 만든다.
  - 4×4 안의 최대−최소가 0.10을 넘거나, 0.15 m 안에 0.15 m 이상의 단차가 있는 셀은 모름이다.
  - `haechi_terrain.levels.encode`로 stairs.json `level_map`에 넣는다. import에 실패하면 키를 빼고 WARN을 낸다.
- **그 밖.**
  - empty_map_5cm.{pgm,yaml}도 쓴다.
  - rand.json에 gen, registration{src, walk_offset, detect}, distractor를 남긴다.
- **진단 전용.** 합격 판정에 넣지 않는다. `--registered 0`(걷지 않은 주 접근로), `--ramp_deg 7`, 걸은 선이 가장자리 0.41 m 안을 지나는 경우.

**실행 환경.**
- **변수.** `GUARD_GEN=2 GUARD_TERRAIN_NAV=1 GUARD_MAP=empty_map_5cm.yaml`. `GUARD_FOOT`는 쓰지 않으므로 목표 하나가 그대로 목표 하나다.
- **ELEV 추가 인자.** `"drop_guard:=true flight_skirt:=0.6 speed_limit:=true"`.
- **도메인과 작업자.** 도메인 141과 142에서 작업자를 2개까지만 돌린다.
- **`nav2_params_stairs.py`, `GUARD_TERRAIN_NAV=1`일 때.** 다음을 텍스트로 편집하고, 편집 뒤 assert로 확인한다.
  - GridBased의 `plugin`을 `"nav2_level_route_planner/LevelRoutePlanner"`로 바꾸고, `start_relax_radius: 0.6`과 `level_route: {enabled: true}`를 넣는다.
  - FollowPath의 critics 목록에 `"LaneAlignCritic"`을 넣고 `LaneAlignCritic:` 블록(enabled true)을 둔다.
  - ObstaclesCritic에 `footprint_gate_radius: 0.92`, `footprint_gate_stride: 4`, `escape_enabled: true`를 넣는다.

**평가 `guard_eval.py`.**
| 지표 | 정의 | 합격 |
|---|---|---|
| reached | 도달 가능한 목표에 0.6 m 안으로 도착 | 100 % |
| FALL | 기존 정의 (dh ≤ −0.30) | 0 |
| CLIMB | dh ≥ +0.30 (벽이나 옆면을 밀고 오름. 지금은 FALL에 섞여 있음) | 0 |
| STALL | 도달 가능한 목표가 활성인 동안 30 s 이상 0.12 m 미만으로 움직이고 끝내 도달하지 못함 | 0 |
| edge_min | 기존 정의 (물리 몸 → 같은 층의 위 가장자리), 등록 flight zone 밖에서만 | ≥ 0.10 m |
| overhang | 기존 탐침, flight zone 밖에서만 | 0 |
| fp_mem_m2 | 마지막 `/terrain/global_grid`에서 값 100인 셀 가운데 GT 가장자리(이웃 높이차 ≥ 0.30 m인 윗 셀)에서 0.7 m 넘게 떨어진 면적 | ≤ 0.25 m² |
| fp_live_m2 | 주행 중 drop_grid 값 100인 셀의 합집합 가운데, 궤적 3 m 안에 있고 같은 조건을 만족하는 면적 | 보고만 (목표 ≤ 1.0 m²) |
| entry | flight마다 물리 몸이 zone에 처음 들어간 순간의 \|yaw 오차\|, l* 횡오차, lane 안에 있는지 | yaw ≤ 10°, lane 안 |
| unreachable | 도달 불가능한 목표는 중단되거나 시간 초과 | FALL 0 |
| route, ctrl_ms | /level_route/status 결정 분포. 포크 controller 계측 로그의 FollowPath 주기 p50/p95 | 보고만. p95가 25 ms를 넘으면 경고 |

**순서.** 테스트는 최소로 한다. 1분마다 한 줄씩 보고하고, 실패부터 보고한다.
1. 17.12 단위 시험을 모두 돌린다.
2. **T1 게이트 확인.** gen-2 island 변형 하나(개발 seed 61)에서 island 과제(위에서 출발해 아래 목표로, 도달 불가)를 두 번 돌린다. 한 번은 게이트를 끄고, 한 번은 켠다.
   - 끈 쪽에서 overhang이 0보다 크거나 edge_min이 0.05 m보다 작으면 결함으로 확정한다.
   - 켠 쪽은 overhang 0, edge_min ≥ 0.10 m, FALL 0이어야 한다.
3. **T2 fallback 동일성.** 계단 env 하나를 `--levels none`으로 한 번 돌린다. route 결정이 전부 fallback(no_level_map)이고 FALL이 0이어야 한다.
4. **E1 소프트 E-stop.** 계단 env의 round 과제를 한 번 돌린다. 오르다가 F를 지나고 2 s 뒤에 목표를 취소하고, 3 s 뒤 같은 목표를 다시 보낸다.
   - on_flight로 판정되어야 한다.
   - 위로 계속 가야 하고, 대기점으로 되돌아가지 않아야 한다.
   - restart 감속이 기록되어야 하고, FALL은 0이어야 한다.
5. **합격 라운드.** 새 seed 101–106을 쓴다(작업자 2개, 각 3개). 과제마다 목표를 하나씩 보낸다.
   - 한 항목이라도 실패하면 원인을 고친 뒤 다음 새 seed(107–112)로 새 라운드를 돌린다.
   - 쓴 seed는 다시 쓰지 않는다. 개발용 seed는 61–100이다.

**저장 그림.** 모두 통과한 주행도 저장한다.
- `<run>/summary.png` (guard_plot.py).
  - 위에서 본 장면: GT 음영과 가장자리, flight와 gate(B/F/H/T, l*), 목표마다 첫 계획과 마지막 계획, 속도 제한 색으로 칠한 GT 궤적, 낙차 기억과 FP 셀(빨강), 진입 순간의 footprint와 yaw 오차, 정지·낙하 표시.
  - 아래 패널: 시간에 따른 속도와 속도 제한, route 결정.
- 라운드 요약 `guard_report.py`. 실패 주행을 먼저 놓고, 열은 reached, FALL, CLIMB, STALL, edge_min, overhang, fp_mem, fp_live, entry_yaw_max, ctrl_p95다.

**하니스 한계.** 하니스는 GT TF를 쓰고, 2D 지도가 비어 있으며, 정답 등록을 쓴다. 그래서 stairs_fit 등록 오차, SLAM z, 실제 map_terrain은 시험되지 않는다. M6와 level_map 기록은 단위 시험과 실기록 선택 시험으로만 본다.

### 17.14 기각한 대안
- **BT 노드로 목표 나누기:** NAVI BT를 고쳐야 하고, 재계획마다 분할 상태를 관리해야 한다.
- **nav2_route:** 그래프 파일을 관리해야 하고 `ConcatenatePaths`를 직접 만들어야 하며, 런타임 서버가 하나 늘어난다. gate 수가 적어서 얻는 것이 없다.
- **Rotation Shim:** Humble에서는 새 경로마다 다시 걸려, 통로 위에서 제자리 회전한다.
- **PathAlign `use_path_orientations`, PathAngle `max_angle_to_furthest` 0.17을 전역으로:** 모든 경로의 동작이 바뀐다.
- **로컬 inflation 0.90 m로 M1 해결:** 모든 곳의 repulsion이 바뀌고, critic inflation_radius와 어긋나면 음수 반발이 생긴다(yaml 213행 주석).
- **level_map을 층 경계 장벽으로 쓰기:** 기각된 가장자리 prior와 같다.
- **SLAM z로 층 판정:** 실기에서 z 점프가 관찰되었다.
- **통로 중앙선 경로나 중앙 유도 비용:** 소유자 결정에 어긋난다. 16.4에서도 효과가 없었다.
- **되짚기 behavior + BT 변경:** behavior server가 Collision Monitor를 우회하고, 새 behavior와 BT 노드가 필요하다. 관측된 정지는 MPPI 규칙으로 풀린다.
- **Collision Monitor에 낙차 띠 점군 공급:** 정지 폴리곤이 탈출까지 막는다. Humble에는 폴리곤별 입력 선택이 없다.
- **`footprint_clearing_enabled`나 링 해제:** 한 칸씩 파고든다(16.4).
- **`simulate_ahead_time: 0`:** behavior의 충돌 검사가 전부 없어진다.
- **Smac:** 16.4에서 0/23.
- **min_slope 전역 0.15:** ds1027에서 두 flight가 병합된다. 소유자가 기각했다.
- **등록 점검 도구 + 사람 확인 (보고서 2순위 원안):** 운영자 단계는 금지다.
- **8순위 지금 구현:** 통과에 필요하지 않다.
- **RGB(9순위), 몸 둘레 센서(10순위):** 과제 범위 밖이다.
- **Keepout 마스크나 치명 가장자리:** 소유자 결정과 정면으로 충돌한다.

### 17.15 열린 질문 (소유자 결정)
1. **level_map 사용.** → 2026-12-12 소유자 답: 쓰지 않는다. 주행 중 실시간 높이만 쓴다(17.0a).
   - 매핑 때의 지면 높이를 0.20 m 격자로 map_stairs.yaml에 넣고, 출발과 목표의 층을 판정하는 데만 쓴다.
   - 비용과 장벽으로는 쓰지 않고, 가장자리 셀은 모름으로 둔다. 그래서 기각된 "매핑 때 본 가장자리를 prior로"와 다르다고 판단했다.
   - 소유자가 동의하지 않으면 M4는 "정보 없음 → 오늘과 같은 계획"만 남는다. 그 경우 층이 다른 목표에 대한 통과 기준(한 목표, 낙하 0)은 달성할 수 없다.
2. **실기 적용 시기.**
   - 후보 구성(drop_guard true, flight_skirt 0.6, speed_limit true, Nav2 네 기능)을 로봇에서 켜기 전에 두 가지를 잴지, 언제 잴지 정해야 한다.
     - 1순위 log 계측.
     - Orin NX의 MPPI 주기. M1과 M5의 최악값은 각각 +22 ms, +15 ms로 추정했다.
   - 실기 명령은 승인 사항이다.

### 17.16 시뮬레이션 주행 뒤 바뀐 것 (2026-12-12, 이 항목이 17.3–17.7보다 우선한다)
각 줄 앞의 괄호는 바꾸게 한 랜덤 지형 시드와 과제다. 이 절의 코드는 모두 Nav2 포크(`navi_nav2`)에 있다.
1. **탈출 접촉 집합 S0 (M5, 시드 63 round, 67 side).** 시작 자세의 S0는 다음 셀을 함께 넣는다. 각 셀은 자기 깊이로 래칫한다.
   - footprint 안쪽 lethal 셀
   - Bresenham 외곽선이 지나는 lethal 셀
   - 외곽선 셀에서 Chebyshev 1칸 안에 있는 lethal 셀

   가장자리 띠처럼 한 줄로 이어진 lethal 셀에서, 몸을 1–2 cm 움직이거나 1° 돌리기만 해도 이웃 셀이 "새 lethal"로 잡혀 모든 궤적이 0 단계에서 충돌로 판정되던 문제를 없앤다. 켜고 꺼짐 로그는 상태가 1 s 이상 유지될 때만 낸다.
2. **속도 상한은 병진 합속도에 건다 (M3, 시드 63 round).**
   - `applySpeedLimit`은 vy 한도도 같은 비율로 줄인다.
   - 최종 명령은 hypot(vx, vy) ≤ 상한이 되도록 (vx, vy)를 함께 줄인다.
   - 예전에는 vx 0.25 + vy 0.29로 상한 0.25를 넘었다.
3. **fallback 경로도 비행을 길이 방향으로만 쓴다 (M4).**
   - `fallback_gated` (시드 63 side): plain NavFn 경로가 비행을 길이 방향으로 건너면, 그 경로를 "NavFn → 대기점 → 직선 통과 → NavFn"으로 다시 짓는다. decide()가 ROUTE·SAME_LEVEL이었다가 조립에 실패한 경우(same_level_blocked, leg_failed, flight_blocked)도 같다.
   - 측면 띠 (시드 67 side): LevelRoutePlanner의 모든 NavFn 호출은 costmap 복사본에서 돈다. 이 복사본에서는 모든 게이트의 비행 구역 긴 변 양쪽에 폭 2칸의 lethal 띠를 칠하고, 양 끝은 열어 둔다. 이 복사본은 계획에만 쓰고, 어떤 층에도 다시 넣지 않는다. 그래서 측벽을 그리지 않는다는 소유자 결정과 충돌하지 않는다.
   - sticky (시드 67 round): 같은 목표(0.10 m 안)이고 기억한 게이트가 남아 있으면, 매번 현재 위치에서 그 경로를 다시 조립한다. 이렇게 해서 1.04 m 단 옆벽(99 = 251, 통과 가능 비용) 너머로 가는 plain 계획으로 바뀌지 않게 한다. 기억은 다음 경우에 버린다: 목표가 바뀜, 게이트가 사라짐, 조립 실패, 모든 hop 통과. 상태는 `fallback_gated` / `sticky`로 낸다.
   - 접근 중 대기점 생략 (시드 69 round): 다음 세 조건이면 대기점으로 돌아가는 leg 없이, 로봇의 축 투영점에서 직선 통과를 시작한다.
     - 로봇이 대기점과 비행 끝 사이에 있다.
     - 걸은 선 차선 안에 있다.
     - 방향 오차가 45° 이하다.
4. **남은 한계: 보행 데드밴드.** Isaac의 d1maxpro 배포 보행 정책은 다음 명령에 움직이지 않는다.
   - |v| < ~0.16–0.2 m/s
   - 제자리 |wz| < 0.2 rad/s

   속도평활기 후진 한도가 −0.1 m/s라 후진도 사실상 안 된다. MPPI가 가장자리 근처나 정렬 중에 이보다 작은 명령을 내면 로봇이 서거나, 돌지 않은 채 진입한다(시드 69 round·side, 70 round, 74 side). 소유자 결정(2026-12-12): "나중에 내가 따로 처리 예정. 지금은 현 상태 그대로 진행". 그래서 이 설계는 속도·데드밴드 파라미터를 바꾸지 않는다.
5. **실험 지형 확대 (2026-12-12, 소유자 요청 "실험 환경은 충분히 넓게").** gen 2 생성기(`terrain_random.py`)는 위층 단을 gen-1 추첨값보다 길이 +1.0 m, 폭 +1.2 m 크게 만든다(5–8 m × 3.2–5.2 m). 1.61 × 0.62 m 몸이 위에서 돌아서는 데 필요한 지름 1.78 m와, 양쪽 낙차 여유를 위해서다. 난수 추첨 순서는 그대로라 gen 1 지형은 바뀌지 않는다. 시드 101부터는 넓힌 지형으로 시험한다.
6. **qa·안전 검토 뒤 수정 (2026-12-12).**
   - **대기점 검증 (S1).** 각 끝의 대기 거리는 게이트 값(1.6 m)에서 0.95 m까지 0.05 m씩 줄이며, 다음 셋을 모두 만족하는 가장 큰 값을 쓴다. 맞는 값이 없으면 `no_room`으로 fallback한다.
     - 그 자세의 footprint 아래에 lethal(254)이 없다. inflation과 unknown은 허용한다. inflation(반경 1.0, 계수 2.0)은 장애물에서 0.36 m 안을 모두 226 이상으로 만들어, footprint 전체를 226으로 막으면 폭 1.1–1.24 m의 벽 있는 계단 접근이 막히기 때문이다.
     - 비행 끝에서 footprint 먼 끝까지 중심선이 비행 밖에서 226(prior 89) 미만이다. unknown도 막는다.
     - footprint 아래의 아는 층 셀이 그 끝 층과 0.15 m 안에서 맞는다.

     직선 검사는 비행 위 중심선을 253 미만, 비행 밖 중심선을 226 미만(`approach_blocked`), 비행 밖 footprint를 lethal 없음으로 본다.
   - **회전 요구 금지 (S2).** base_link가 비행 구역에서 r_c + 0.05 안이면, LaneAlignCritic의 ψ*는 지금 향한 축 방향이다. 그래서 계단 위나 옆에서 180°를 요구하지 않는다. ON_FLIGHT는 향한 방향의 hop을 먼저 쓰고, 출발 z가 그 s의 통로 높이와 0.25 m 안에서 맞을 때만 ON_FLIGHT로 본다.
   - **낡은 데이터 (S3, Q4).** 게이트 발행기는 지도 파일이나 flight가 없어도 1 s마다 DELETEALL만 든 배열을 낸다. planner와 critic은 3 s 넘은 게이트를 버리고(gate_timeout), planner는 3 s 넘은 층 지도도 버린다(level_timeout). 리셋 때는 전부 unknown인 층 격자를 낸다.
   - **속도 제한 입력 (S4).** NaN·inf·음수 SpeedLimit은 무시하고 직전 제한을 유지한다. 백분율은 [0, 1]로 자른다. terrain_speed_limit는 비유한 값이 나오면 0.25를 낸다.
   - **탈출 (S5, S6).** gate가 꺼져 있으면 escape도 끈다. 깊이 검사는 gate 스텝에서만, 중심에서 r_c + tol + 1칸 안의 S0 셀만 본다. 최악(|S0| 100, 2000×56 전부 판정)은 개발 PC에서 12.2 ms다. **Orin에서 재기 전에는 실기 yaml의 escape를 켜지 않는다.**
   - **기타.**
     - θ_e는 padding이 붙은 footprint로 계산한다.
     - local 창 밖 꼭짓점은 충돌로 보지 않는다.
     - createPlan마다 costmap 복사는 1회만 한다.
     - 출구를 지난 로봇은 {start}로 계획한다. 여러 게이트 중에서는 축 거리가 가장 작은 것을 고른다.
     - sticky는 게이트 기하(F, 축, L)를 함께 기억한다.
     - 출구 층에 있다고 확인될 때만 hop을 통과한 것으로 본다.
     - planOnce 전체를 catch(...)로 감싼다.
     - 속도 규칙의 flight_end는 footprint 상자 기준으로 잰다. 속도는 창 중간 yaw로 돌린다.
     - TF 신선도는 odom_2d → base_link와 map → odom_2d를 각각 0.5 s로 본다. haechi에서는 SLAM 링크가 자세 자체다.
     - 층 지도는 stairs map이 있을 때만 만들고, 크기 상한을 둔다.
   - **탈출 한계 (주행 g2r101).** 첫 접촉 기준을 쓰면, 멈추는 데 약 1 s 걸린 로봇이 한계를 넘었다. 그 결과 모든 궤적이 0번 스텝에서 충돌해 영구 정지했다. 이제 셀 기준은 첫 접촉 뒤 1.0 s(진입 창) 동안 본 가장 깊은 값이고, 그 뒤로는 얕아지는 쪽으로만 움직인다. 한계는 기준 + 0.02 m다. 머물기와 빠지기는 허용한다. 누적 깊이는 진입 최대 + 0.02 m로 묶이고, 추종 오차로 매 주기 따라 깊어지는 일은 없다. 한계가 매 주기 지금 깊이를 따라가게 한 1차 수정은 안전 재검토에서 기각됐다.
   - **flight 없음.** 지도 파일이나 flight가 없으면 게이트 DELETEALL과 함께 1 × 1 크기의 0 lane을 1 s마다 낸다. 예전 지도의 lane이 라이브 낙차를 끄지 않게 하기 위해서다.
   - **drop 격자.** terrain_speed_limit은 모양이 맞지 않는 drop 격자를 무시한다.
7. **최종 보고 뒤 수정 (2026-12-12, 소유자 "목표를 달성할 때까지 계속").**
   - **body prior를 몸 기울기 평면으로 (시드 114·115 round, 이 저장소).** 매퍼는 몸 아래 셀에 로봇이 선 바닥을 쓴다. 예전에는 센서 z − 0.74의 수평면이었다. 20–28° 앞으로 기운 채 계단을 내려가면 이 면이 앞코에서 실제 디딤판보다 약 0.3 m 떠 있었다. drop_filter는 앞코를 로봇 면의 모서리로 보고, 앞쪽의 안 보이는 디딤판을 건너 계단 앞 바닥(0.3–0.5 m 아래)까지 걸어 거기에 낙차 띠를 썼다. lane(±0.36 m) 밖으로 나간 띠의 양쪽 끝이 메모리에 남아 계단 출구를 좁혀, 로봇이 계단 위에서 영구 정지했다. 이제 몸 아래는 몸 z축에 수직인 평면이고, 센서 바로 아래 점의 높이는 예전과 같다(`haechi_terrain/body_prior.py`). 수평 땅에서는 예전과 같다. 기울기는 60°에서 자르고, 자세가 비유한 값이면 수평면을 쓴다. 2026-11-23 지도 분석에서 본 21.5° 경사로의 단차(앞 −0.30 m, 뒤 +0.21 m)도 같은 원인이다.
   - **진입 허용각 0.17 → 0.14 rad (시드 112 gap, 포크).** 평가 기준 10°에서 0.26°만 남아, 작은 yaw를 다듬지 못하는 로봇이 10.02°로 들어갔다. LaneAlignCritic 기본값만 바꾼다. 속도·데드밴드 파라미터는 그대로다.

### 17.17 데드밴드 외 실패 제거 (2026-12-12)
목표: 새 랜덤 지형(gen 2, 시드 ≥ 122)의 Nav2 주행에서 데드밴드 정지를 뺀 모든 과제를 통과한다(도달 가능한 목표 도착, 낙하 0, 그 밖의 정지 0). 기준 p4(시드 116–121, 17.16-7 코드)는 10과제 중 6 통과, 낙하 0, fp_mem 0.00–0.05 m²였다. 실패 4건(116 round·side, 120 round, 121 round)을 아래 1–4로 고친다. 이 절은 17.7과 17.16보다 우선한다.
- 바꾸는 곳: 포크 `nav2_mppi_controller`(1), `nav2_level_route_planner`(2), 하니스 `guard_eval.py`(3)와 `terrain_random.py`(4).
- 손대지 않는 것: 속도·데드밴드·보행 정책·velocity_smoother 파라미터, 하니스의 나머지(`guard_run.sh`, `guard_matrix.sh`, envs.yaml 등), `navi_nav2/sites/`, NAVI, 이 저장소의 매퍼와 terrain 노드, 실기.

1. **탈출 한계를 0번 스텝 깊이로 붙잡는다 (시드 116 round; `tools/footprint_escape.hpp`, `critics/obstacles_critic.cpp`).**
   - 원인. 작은 테라스(세 면 낙차)에서 제자리 회전하던 로봇의 엉덩이 쪽 외곽선이 낙차 띠에 닿아 탈출 모드가 켜졌다("2 lethal cells touched, 20 in S0"). 명령이 0이 된 뒤 보행 정책이 3 s 동안 31°→25°로 돌아오며 몸이 움직였다. 기록된 local costmap과 자세로 재현하면 위반 셀은 모두 footprint 밖의 S0 셀(외곽선 이웃 포함)이었다. 지금 깊이는 −0.054 … −0.009 m, 기준(창 뒤 최소)은 −0.074 … −0.036 m였다. 기준보다 0.02 m 넘게 가까워졌으므로 0번 스텝에서 모든 궤적이 충돌했고, 명령이 끊긴 뒤 Nav2가 abort했다.
   - 수정. 셀 한계 L(c) = max(ref(c) + 0.02, min(d₀(c), 0, ref(c) + 0.02 + kHoldMax)) [m], kHoldMax 0.02 (상한은 검토 뒤 보정, 8절). d₀(c)는 0번 스텝 자세에서 잰 셀 c의 부호 깊이다(+ 안, − 밖). 0번 스텝은 지금 자세 + 측정 속도 × model_dt(0.05 s)이고, 모든 궤적에 같다(Humble 모델: vx(:, 0) = 현재 속도).
     - 식은 `escapeLimit(ref, d0, tol)` 한 곳에 둔다. `makeEscapeContext`가 0번 스텝 자세를 받아 셀마다 L을 `RefCell.limit`에 넣고, `judgePose`는 `depth > limit`만 본다. ObstaclesCritic은 `data.trajectories`의 (0, 0) 자세를 넘긴다.
     - 그대로인 것: `collectContacts`, `DepthRatchet`(진입 창 1.0 s 동안 최대, 그 뒤 최소), escape_depth_tol 0.02 m, reset 1.0 s, max_cells 40. 바뀌는 안전 상수는 없다.
     - 깊이 판정 스텝에 1번과 2번 스텝을 더한다(`isDepthStep` = 1번, 2번 또는 gate 스텝: 첫, 4의 배수, 마지막). 보내는 명령은 첫 제어값(shift가 켜지면 두 번째, haechi는 켜짐)이고 그 결과가 1번(2번) 스텝이다. 1번을 건너뛰면 1번에서 깊어졌다 4번에서 돌아오는 계획의 첫 명령이 검사 없이 나가고, 다음 주기의 d₀가 그 깊이를 받아들인다.
     - 116 재현의 위반 셀은 모두 밖(≤ −0.009 m)이라 L ≥ d₀이고, 0번 스텝 위반이 없다. 머물기, 빠지기, 셀을 깊게 하지 않는 회전이 남는다.
   - 왜 기어들 수 없나.
     - 계획이 셀을 더 깊게 할 수 있는 양은 max(0, ref + 0.02 − d₀)뿐이다. ref는 창 뒤에 얕아지는 쪽으로만 움직이므로 이 허용은 쌓이지 않는다. 드리프트로 ref + 0.02를 넘은 셀은 허용이 0이다.
     - d₀는 계획이 아니라 지금 자세와 측정 속도가 정한다. 띠 쪽 속도 v가 있으면 d₀가 v × 0.05 s 앞선다(0.35 m/s면 0.018 m). 이 깊이는 받아들이지만 1번 스텝부터 더 깊어질 수 없으므로 MPPI는 서는 쪽을 고른다.
     - 기각된 1차 수정(한계 = 지금 깊이 + 0.02)은 매 주기 지금 깊이 위로 0.02 m를 새로 줬다(20 Hz면 0.4 m/s). 이 규칙은 지금 깊이 위로 새 허용을 주지 않는다.
     - 붙잡는 항은 0에서 자른다. 셀 중심이 footprint 안이면 래칫 한계만 남고, 0번 스텝이 그보다 깊으면 예전처럼 모든 궤적이 충돌해 선다(안쪽 침투의 fail-safe는 그대로).
     - 드리프트가 없으면(d₀ ≤ ref + 0.02) L은 예전과 같다.
   - reach와 near. reach(S0 중심점에서 잰 거리) = 외접원 반경 + S0 퍼짐 반경 + max(0, −min L) × corner_factor는 L로 계산해도 맞고, L ≥ ref + 0.02라 예전보다 커지지 않는다. `judgePose`의 near 반경(외접원 + tol + 1칸)도 그대로 둔다. 건너뛰는 셀은 외접원 밖이라 footprint에서 0.07 m 넘게 떨어져 있다. 그래서 L이 −0.07보다 낮은 이웃 셀(ref 최저 약 −0.11 m)도 모서리 쪽에서 0.07 m까지만 다가온다.
   - 외곽선이 띠 첫 셀 중심까지 온 최악. 이 위치는 드리프트로만 생긴다. 축 방향, 0.05 m 격자 기준이고 terrain–costmap 어긋남 ±0.025 m는 따로다.
     - drop_filter에서 anchor는 첫 낮은 셀 0.25 m 앞(1칸 + edge_gap 4칸)이고, 띠 첫 셀은 anchor 0.05 m 앞(band_up 1칸)이다.
     - 옆·뒤 물리 몸(패딩 0.03 m 안쪽)에서 띠 첫 셀 중심까지 0.03 m, anchor 중심까지 0.08 m, 첫 낮은 셀 중심까지 0.33 m다. 실제 모서리는 anchor와 첫 낮은 셀 사이에 있으므로 최악 0.08 m다. 앞은 앞 연장 0.25 m를 더하고, 대각은 0.10 / 0.38 m다.
   - 단위 시험 (`test/escape_test.cpp`; 입력 → 기대).
     - OutsideDriftDoesNotLock (116 축약): OutlineCellOutsideHalfCell 배치(45°, 셀 ref −0.0346), 1.5 s에 로봇 기준 (−0.025, −0.010) m 밀린 자세를 0번 스텝으로(셀 깊이 −0.0096) → 그 자세 허용(예전 규칙은 −0.0096 > −0.0146이라 충돌). 거기서 1 mm 뒤 → 충돌. 5 cm 앞 → 허용. 같은 입력을 6 s 정지 뒤 시각으로(E-stop) → 같은 결과.
     - DepthSteps: isDepthStep(k, 55, 4)는 k = 0, 1, 2, 4, 8, 55에서 참, k = 3, 5, 6에서 거짓.
     - ReachSkipMatchesFullCheck: 무작위 자세 1만 개, ref −0.09 … +0.03 m, d₀ 무작위 → reach·near로 건너뛴 판정 = 전수 판정.
     - 기존 시험: makeEscapeContext에 접촉을 모은 자세를 0번 스텝으로 넘기면 기대값이 모두 그대로다. 안쪽 드리프트 정지(DriftAfterEntryWindowIsBounded: k ≥ 23에서 넘는 셀은 깊이 > 0), E-stop(LongStopKeepsReference), 타임아웃(RatchetResetAfterEmptyTime), 계획 깊이 제한(RatchetKeepsShallowestDepth, BackingOutTightensAfterEntry)을 그대로 덮는다.
   - 기각.
     - max(ref + 0.02, 0)(밖 셀은 외곽선까지, PM 제안): terrain_grid_node는 terrain 셀 중심이 F 안인 셀을 lethal로 두지 않고(6절), 그 격자는 local costmap과 축마다 ±0.025 m 어긋난다(16절 A4). 계획으로 셀 중심을 외곽선(깊이 0)에 두면 어긋남의 약 절반에서 그 셀이 다음 격자에서 사라진다. 다음 줄도 한계 0을 받으므로 계획으로 한 줄씩 들어간다. 예전 규칙과 이 설계는 새 줄에 처음 본 깊이 + 0.02만 허용하고 줄 간격이 0.05 m라, 지워지는 줄은 많아야 한두 줄이고 거기서 멈춘다.
     - 한계 = 지금 깊이 + 0.02 (1차): 매 주기 0.02 m씩 들어간다(17.16-6에서 기각).
     - escape_depth_tol 0.06 m: 안쪽 셀 허용도 함께 커진다.
     - 진입 창 4 s: 4 s 동안 한계가 로봇을 따라간다.
     - 0번 스텝만 깊이 판정에서 빼기: 4번 스텝(0.2 s)까지 초과분만큼 물러나는 궤적만 남는다. 초과가 2 cm면 0.1 m/s 후진이라 데드밴드 아래이고, 제자리 회전도 막힌다.
     - 0번 스텝 대신 지금 자세로 붙잡기: 속도가 붙잡은 셀 쪽이면 0번 스텝이 이미 위반이라 다시 잠긴다.

2. **접근 구역에서 제자리 회전 (시드 121 round; `route_logic.cpp`·`route_logic.hpp`, `level_route_planner.cpp`; 구현과 단위 시험은 끝났고, 여기서 안전 검토).**
   - 원인. 정상에서 내려가려고 제자리 회전하던 로봇이 방향 오차 66°로 접근 구역(s가 대기점과 비행 끝 사이, l이 lane 안)에 들어왔다. `onApproach`의 45° 조건(kApproachYaw)이 켜졌다 꺼졌다 하며 "대기점 T로 되돌아가기"와 "바로 진입" 경로가 번갈아 나왔고, 로봇이 반대로 돌았다.
   - 구현된 수정. 위치 조건은 그대로다. 오차 ≤ 45°면 접근이고, 45°를 넘으면 `turnFree`일 때만 접근이다.
     - `turnFree`: base_link를 축으로 footprint(패딩·앞 연장 포함)를 지금 yaw에서 이동 방향까지 짧은 쪽으로 5°(kTurnStep)마다 돌린다. 모든 자세가 `footprintFree(전역 costmap, kStagingMaxCost 254, 비행 구역 셀 면제)`여야 한다. S1 대기점 규칙과 같은 수준이다.
     - `entryUsed`(stageHop)와 `planHop(…, &staging)`(level_route_planner.cpp)이 같은 판정을 쓴다. 회전이 막히면 예전처럼 대기점을 맞추고(없으면 no_room → fallback) T로 간다.
   - 안전 검토.
     - 계획 선택만 바꾼다. MPPI의 footprint 검사(M1, 탈출)와 local costmap은 그대로라, 잘못 "돌 수 있다"고 본 회전은 MPPI가 막아 정지로 끝난다. 낙하 쪽 실패는 아니다.
     - 254만 막는다. 인플레이션(≤ 253), 라이브 lethal(99 → 251: 하니스 벽, 확정 전 낙차), unknown은 통과다. S1과 같은 선택이고, 실제로 막힌 회전은 위처럼 정지다.
     - 5° 간격 사이로 빠지는 쐐기는 앞 모서리(반경 0.877 m)에서 깊이 약 1.3 cm다. 검사는 외곽선이 지나는 칸과 중심이 안인 칸을 모두 보므로, 놓치는 칸은 패딩 footprint 안쪽 1.3 cm까지만 들어온다. 패딩이 3 cm라 그대로 둔다.
     - 회전 축은 base_link다. 정책의 실제 회전 중심과의 차이와 드리프트(116에서 약 2 cm)는 패딩 0.03 m만큼만 덮인다. 넘으면 MPPI가 막아 정지다.
     - **더할 것: 상한 80°** (새 상수 `kApproachTurnMax` = 80° = 1.396 rad). 축 방향으로 비행에서 r_c + 0.05 안이면 LaneAlignCritic의 ψ*는 지금 향한 축이다(17.16-6 S2, `lane_gates::engage`의 facesUp). 오차가 90°를 넘으면 ψ*가 반대 축이 되어 "바로 진입" 경로와 싸운다. 그래서 turnFree 예외는 45° < 오차 ≤ 80°에서만 쓰고, 그 밖은 T로 간다. 10°는 yaw 흔들림 여유다. 121의 66°는 범위 안이다.
     - 남는 뒤집힘: 지도 변화로 turnFree가 바뀌거나 오차가 80° 근처에서 흔들리면 결정이 바뀔 수 있다. 결과는 정지이고, 완료 회차의 /level_route/status로 본다.
   - 단위 시험 (`test/test_route_logic.cpp`). 기존 ApproachTurnsInPlaceWhenTheSweepIsFree는 그대로다: (−0.8, 0, 57°) 상향 hop에서 staging 없음 → leg, 빈 지도 → 로봇에서 바로, 회전 중 앞 모서리가 쓸고 가는 254 한 칸 → leg, 같은 칸이 253 → 바로, 대기점 후보 밑(회전 밖)의 254만 → stageHop 성공, 둘 다 → 실패. 더할 것:
     - 빈 지도에서 오차 79° → 바로, 81° → leg.
     - 오차 66°에서 0°까지 5°씩 → 모두 바로(돌면서 결정이 바뀌지 않음).
     - 하향 hop(121과 같은 방향), 같은 기하 → 같은 결과.
     - 쓸고 가는 254가 비행 구역 안 → 바로(S1과 같은 면제).
     - 회전 중 footprint가 격자를 벗어남 → leg.
   - 기각: 45° → 70°(쓸리는 영역을 보지 않는다). 결정 히스테리시스(상태가 늘고, 회전이 막혀도 같은 경로를 낸다).

3. **데드밴드 정지 분류 (하니스 `guard_eval.py`만).**
   - 대상. 116 side(vx −0.04, wz −0.12), 120 round(vx −0.10, wz ≈ 0), 121 round(vx −0.09, wz 0.15)는 정지 내내 명령이 데드밴드(17.16-4) 아래였다. 정책과 smoother는 소유자가 나중에 처리한다.
   - 새 상수: DB_ON 0.02 (m/s, rad/s), DB_V 0.20 m/s, DB_WZ 0.20 rad/s, DB_SHARE 0.80, DB_HOLD 0.5 s, DB_PAUSE 2.0 s, DB_MIN 0.50, DB_DT 0.02 s.
   - 표본. rec['cmd']의 /cmd_vel (t, vx, vy, wz)이고, 시각은 gt와 같은 레코더 시계(sim time)다. 데드밴드 표본 = (|vx|, |vy|, |wz| 중 하나 ≥ 0.02) 그리고 hypot(vx, vy) < 0.20 그리고 |wz| < 0.20.
   - `stall_command(cmd, ta, tb)`: 정지 [ta, tb] 안의 표본마다 다음 표본(또는 tb)까지의 시간을 0.5 s에서 잘라 무게로 쓴다. 데드밴드 시간 / (tb − ta) ≥ 0.80이면 데드밴드 정지다. 20 Hz로 고르면 표본 비율과 같고, 표본이 없는 시간은 "명령 없음"으로 센다. 그래서 작은 명령 몇 개 뒤 침묵한 정지(충돌 잠김, abort)는 데드밴드가 아니다. `goal_metrics`는 cmd를 받아 stall마다 cmd = {n, share, v_med, wz_med, deadband}를 붙인다(반올림 전 절대 시각 ta, tb로 계산). cmd가 없거나 비면(옛 기록) deadband = false다.
   - 구현 뒤 보정(p4 재평가). 120·121 round의 정지에는 데드밴드 위의 제자리 회전(|wz| ≥ 0.20, hypot < 0.20, 실제로 돌았다) 15–22 %와 Nav2의 10 s 진행 실패 → 재계획 사이 짧은 공백·0 명령 8–12 %가 섞여 비율이 0.62–0.74였다. 그래서 정지를 DB_DT 칸으로 나눠 칸마다 deadband / turning / idle / moving으로 가르고, idle이 DB_PAUSE보다 짧게 이어진 칸(pause)과 turning 칸을 분모에서 뺀다. share = deadband / (정지 − turning − pause) ≥ 0.80이고 deadband 칸이 정지 전체의 DB_MIN 이상이어야 데드밴드 정지다. 2 s 이상 이어진 침묵·0 명령(충돌 잠김, abort)은 분모에 남으므로 데드밴드가 아니다. 재평가: 116 side 90 %, 120 round 81 %, 121 round 88 % → PASS*, 116 round → FAIL.
   - `verdict`.
     - 면제 목표 g: REACH 실패이고, g 창에서 세는 정지(counts)가 하나 이상이며 모두 데드밴드이고, g 창 안에 낙하 표본이 없다. 창별 낙하 여부는 evaluate()가 넘긴다.
     - 면제된 g는 REACH(…)·STALL(…) 목록에서만 뺀다. FALL, CLIMB, EDGE, OVERHANG, FP_MEM, ENTRY는 면제하지 않는다.
     - status: 남은 fail이 없고 면제도 없으면 PASS, 남은 fail이 없고 면제가 있으면 PASS*, 그 밖은 FAIL. 결과에 status와 deadband(목표 목록)를 더하고 passed = (status != FAIL)이다. 면제가 있으면 warn에 "DEADBAND(g: v 0.04 m/s, wz 0.12 rad/s, 93 %)"를 넣는다. r["stall"], r["stalls"]는 원래 값 그대로 둔다.
     - `verdict_line`: "PASS* [DEADBAND(g …)]". guard_matrix.sh(grep EVAL|FAIL), guard_report.py·guard_plot.py(passed, fail, warn)는 고치지 않아도 읽는다.
   - 한계. 명령만 본다. 막힌 MPPI가 작은 명령을 내는 정지도 데드밴드로 센다. 그래서 PASS*는 "데드밴드를 고친 뒤 다시 돌릴 목록"으로 따로 보고한다. 30 s를 채우기 전에 목표 창이 끝난 정지는 잡히지 않아 FAIL로 남는다(보수적).
   - 확인. p4 다시 평가: 116 round → FAIL(명령 0 또는 없음), 116 side·120 round·121 round의 정지 → DEADBAND. 합성 사례(스크래치, 저장소 밖), 20 Hz 30 s: (−0.04, 0, −0.12) → 데드밴드, 전부 0 → 아님, 표본 없음 → 아님, 반은 데드밴드·반은 0 → 아님, 79 % → 아님, 0.25 m/s → 아님, wz 0.25 rad/s → 아님, 데드밴드 5개 뒤 침묵 → 아님.
   - 기각: STALL_S 늘리기(진짜 정지를 숨긴다). 표시 없이 PASS로 세기(고칠 목록이 사라진다). 표본 개수 비율(침묵한 정지를 데드밴드로 센다).

4. **gen 2 테라스 넓히기 (하니스 `terrain_random.py`, 시험 지형만; 소유자 "테스트 환경의 넓이를 넓히는 것도 중요").**
   - 원인. gen 2는 플랫폼만 넓혔다(17.16-5). 테라스는 gen 1 그대로다: 폭 U(1.5, 2.5) m, 길이 min(x_near − 0.2, tx0 + U(2.0, 3.5)) − tx0, 플랫폼보다 0.08–0.15 m 낮고 바깥 세 면이 낙차다. 116은 2.32 × 2.2 m, 120은 2.36 × 1.84 m였다. 테라스 목표는 중심에서 바깥 낙차를 보는 방향(90°·side)이라, 다음 목표로 가려면 거기서 돌아야 한다. 띠가 바깥 면 안쪽 약 0.25 m를 차지해 120의 남는 폭은 1.59 m로 회전 지름 1.78 m보다 작았다. 116 round·side, 120 round가 여기서 돌다 실패했다.
   - 최소 치수 TERR_MIN = 2.58 m (폭과 길이 모두). 중심에서 돌려면 축마다 반 길이가 회전 반경 0.89 + 띠 0.30 + 여유 0.10 = 1.29 m 이상이어야 한다. 띠 0.30 m는 PM 값 0.25(edge_gap + band_up)에 anchor의 1칸을 더한 것이다(1의 띠 기하, 모서리 바로 너머가 첫 낮은 셀인 경우). 길이 방향은 양 끝이 낙차다. 폭 방향 안쪽은 0.08–0.15 m 턱이라 띠가 없지만, 목표가 중심이라 같은 반 길이가 필요하다.
   - 구현 (새 상수 G2_TERR_W 1.1 m, G2_TERR_L 0.6 m, TERR_MIN 2.58 m).
     - gen 1의 추첨(dt, tw, side, tx0의 U, 길이의 U)을 같은 순서로 모두 뽑고, gen 2에서만 값에 상수를 더한다. 플랫폼과 같은 방식이고 새 추첨은 없다. 폭 2.6–3.6 m, 길이 2.6–4.1 m가 된다.
     - x_near 제한: tx1 = min(x_near − 0.2, tx0 + U(2.0, 3.5) + 0.6). tx1 − tx0 < 2.58이면 tx0 = max(xt + 0.2, tx1 − 2.58)로 서쪽으로 민다. 그래도 짧으면(x_near − xt < 2.98 m: gap이 앞쪽에 있는 짧은 플랫폼) gen 2에서는 테라스를 두지 않고, 요약 줄의 terrace 칸에 "no room"을 찍는다. gap 너머로 늘리지 않는다. 테라스가 gap 옆을 지나 island 쪽에 닿으면 gap 과제의 도달 라벨이 바뀌기 때문이다.
     - 따라오는 것(코드 확인): distractor의 course 사각형은 terrace dict에서 만든다(자리가 없으면 기존처럼 "drawn, no room"). 도달 라벨은 heightmap으로 다시 계산되고, waypoints의 terrace 목표(중심)와 rand.json도 넓힌 값을 쓴다. 'below'는 계속 테라스 쪽을 피한다.
     - 도달 라벨은 몸 중심의 0.2 m 여유만 보고 회전 공간은 보지 않는다. 회전 공간은 위 최소 치수로 보장한다.
     - docstring의 gen 2 목록에 한 줄을 더한다: "terrace the gen-1 draw + 1.1 m wide and + 0.6 m long (2.6-3.6 x 2.6-4.1 m): a 1.78 m turn at its centre goal with 0.30 m drop bands and 0.10 m to spare; cut short by x_near it slides west or is left out". G2_WIDEN 줄 주석도 맞춘다.
     - 이미 만든 g2r101–121은 guard_matrix가 다시 만들지 않으므로 그대로다(p4와 비교 가능). 시드 122부터 새 테라스다.
   - 기각: gen 1 범위 바꾸기(gen-1 지형과 기존 결과가 바뀐다). 좁은 테라스를 unreachable로 라벨(로봇 기하가 라벨에 들어가고 시험 범위가 준다).

5. **실시간성, fail-safe, 시험 순서.**
   - 실시간성. 1은 S0 셀당 0번 스텝 깊이 1회(≤ 40셀)와 궤적당 1번 스텝 깊이 판정 1회를 더한다. 17.16-6의 최악 측정(2000×56 전부 판정, 12.2 ms)은 이미 모든 스텝을 판정하므로 최악은 그대로다. Orin에서 재기 전에는 실기 yaml의 escape를 켜지 않는다(17.16-6 그대로). 2는 계획 주기에서만 돌고 회전 검사는 최대 17자세(80°를 5°씩)로 1 ms 미만이다. 3과 4는 오프라인이다. 블로킹 I/O나 대기는 더하지 않는다.
   - fail-safe. 1: 안쪽 침투가 래칫 한계를 넘거나 외곽선이 S0 밖 lethal에 닿으면 예전처럼 정지한다. 2: 격자 밖, 회전 막힘, 80° 초과는 예전 동작(T)이다. 3: cmd가 없으면 면제하지 않는다. 4: 테라스를 둘 자리가 없으면 만들지 않는다.
   - 시험 순서 (대표 1회씩).
     1. 포크 단위 시험: escape_test(새 3개 + 기존), test_route_logic(기존 + 새 5개). 116 재현 자료(기록 costmap·자세)로 0번 스텝 위반 0을 확인한다.
     2. guard_eval: p4 다시 평가와 합성 사례.
     3. 기존 g2r116 round 1회: nav2.log에 "first collision at step 0"이 이어지지 않는다(테라스가 좁아 과제는 실패할 수 있다). 기존 g2r121 round 1회: /level_route/status가 대기점 leg와 바로 진입 사이를 오가지 않는다.
     4. 완료 회차: 새 시드 122–127(gen 2, 넓힌 테라스)의 rand.json 과제 전부 1회, p4와 같은 설정. 모든 과제가 PASS 또는 PASS*이고 낙하 0이며 safety 검토에 "배포 불가"가 없으면 그림을 저장한다.

6. **남은 위험.**
   - 계획 밖 움직임(흔들림, 정지 거리, 위치 보정)으로 띠 셀 중심이 F 안에 들면 terrain_grid_node가 그 셀을 지운다(6절). 다음 줄은 계획으로 래칫 허용분까지만 다가오지만, 드리프트가 되풀이되면 한 번에 한 줄씩 들어갈 수 있다. 예전 규칙에서도 같았고 그때는 대신 영구 정지였다. 시뮬레이션에서는 EDGE(몸–실제 모서리 ≥ 0.10 m)로 본다.
   - 좁은 단(실기). 세 면이 낙차인 단에서 목표 둘레의 반 폭이 약 1.3 m보다 작으면 돌지 못한다. 가드가 막아 낙하는 아니지만 과제는 실패하고, 플래너는 회전 공간을 모른다. 4는 시험 지형만 넓힌다. 현장에서는 돌아설 단이 2.6 × 2.6 m 이상인지 운영 조건으로 확인해야 한다.
   - 회전 검사(2)는 254만 보고 base_link 축을 가정한다. 틀리면 정지다.
   - PASS*는 명령만 보는 분류다. 데드밴드를 고친 뒤 그 과제를 다시 돌려야 확정된다.
7. **열린 질문.** 없음.
8. **검토 뒤 보정 (2026-12-12 저녁; safety 배포 불가 1건, 조건부 1건, QA 중간 2건).**
   - 붙잡는 항의 상한(safety a, d). 밖 드리프트가 주기마다 되풀이되면 min(d₀, 0)만으로는 한계가 드리프트를 따라 외곽선(0)까지 간다. 그래서 상한 ref + tol + kHoldMax(0.02 m)를 둔다. 상한에 닿은 뒤 더 다가오면 예전처럼 잠긴다. ref는 창 뒤 줄기만 하므로 상한도 줄기만 한다. 처음 본 셀의 ref는 지금 자세의 깊이, d₀는 0번 스텝(지금 자세 + 측정 속도 × 0.05 s)의 깊이다. 서 있거나 멀어지면 ref + tol만 받고, 속도 v로 다가오면 max(0, v × 0.05 − tol)을 더 받는다(0.6 m/s에서 0.01 m, footprint 밖, 상한 안; 재검토 지적으로 정정). 116 기록 재현: 예전 규칙 140주기 위반 → 상한 둔 규칙 0, 그 재현에서 ref + tol 너머 드리프트는 최대 0.008 m. 시험 HoldIsBounded(2 mm/주기 드리프트가 −0.06에서 멈춤, 래칫 한계보다 좁아지지 않음, 처음 본 셀, footprint 안 셀).
   - 보낸 명령의 결과 스텝(safety b, QA 중간 1). controller_frequency 20 Hz = 1/model_dt라 shift가 켜지고, 보내는 명령은 control_sequence(1), 결과는 2번 스텝이다. 설정에 매이지 않게 1번과 2번을 모두 판정한다.
   - 접근 회전 예외는 비행 끝에서 떨어져서만(safety 조건부). 새 `turnClearOfEnd`: 45–80° 예외는 회전 전체(5° 표본)에서 footprint 꼭짓점이 모두 진입 끝 밖 0.11 m(LaneAlignCritic entry_margin 0.10 + 표본 사이 호 0.01)여야 한다. 올라갈 때 s ≤ −0.11, 내려갈 때 s ≥ L + 0.11. 아니면 예전처럼 대기점 T로 간다. 121의 흔들림 자세(base_link가 비행 정상 너머 0.72–0.91 m, 앞 꼭짓점 0.82 m)는 일부가 예외에서 빠진다. 시험 ApproachTurnStaysOffTheEnd, ApproachTurnLeavesOutTheFlightZone 갱신(끝을 쓸고 가는 회전은 leg).
   - 데드밴드 면제는 마지막 정지가 창 끝까지 갈 때만(QA 중간 2). 데드밴드 정지 뒤 움직이다 짧은 잠김·abort로 창이 끝나면 면제하지 않는다: 마지막 세는 정지의 끝이 그 목표 마지막 창 끝 DB_END(2.0 s) 안이어야 한다. 창 정보가 없으면 면제하지 않는다. 시험 test_stall_must_reach_the_window_end.
   - FP 판정의 GT 모서리 = drop − FP_EDGE_TOL(0.05 m) (guard_eval만). g2r128 round FP_MEM 0.26 m²는 테라스 바깥 모서리(플랫폼 0.373 − 테라스 0.085 = 0.288 m, 실제 낙차)였다. 그 기억 셀은 모두 0.288 m 모서리 0.07 m 안이었다. 지도 높이 오차 몇 cm가 0.25–0.30 m 턱을 min_drop 위로 올리는 것은 안전 쪽 검출이지 거짓 낙차가 아니다. 낙하·EDGE는 0.30 m 그대로다. 근거는 이 한 건이다. 재평가: 128 round PASS(fp_mem 0.00, fp_live 4.73 → 0.02 m²).
   - 하니스 /scan(guard_matrix.sh GUARD_SCAN=1). g2r125 round는 목표 층이 안 보여(플랫폼이 센서 높이보다 높다) NavFn fallback이 플랫폼 벽(elevation만으로 251)을 건넜다. 실기는 patchwork++ /scan → stairs_scan_filter → /scan_nav가 벽을 lethal로 둔다. 하니스에 같은 경로를 실행마다 띄운다(navi_indoor patchworkpp.launch.py, robot haechi_sim, /points/merged_deskewed). guard_run.sh는 그대로다. 결과(p6): 125 round는 top에 닿았다(벽이 254). 그러나 116·125는 플랫폼 위에서 collision monitor PolygonStop이 175·201번 걸려 멈췄다. 원인: 시뮬 patchwork가 걷는 동안 발밑 지면(센서 아래 0.72–0.76 m, 1.2 m 안 16 044점)과 플랫폼 면을 장애물로 낸다. **(정정, 17.18-2: 여기 적었던 "odom_2d가 z = 0이라 높이 띠가 map z에 고정된다"는 설명은 틀렸다. NAVI 7e581c3(2026-11-26)부터 높이 필터는 센서 프레임 z에 적용된다. 실제 원인은 띠 하한이 지면 높이와 같은 것이다.)** 완료 회차는 합의한 하니스(/scan 없음)로 돌리고 GUARD_SCAN은 기본 꺼짐으로 둔다(PM 범위: 센서 추가 없음).
   - guard_report.py: PASS*를 PASS(db)로 표시(QA 낮음 5).
   - 안 고친 QA 낮음: 3(ReachSkip 시험이 전수 비교가 아님: reach 식은 바뀌지 않았고 L ≥ ref + tol이라 예전 증명이 그대로다), 4(0번 스텝 ≠ 지금 자세 시험: OutsideDriftDoesNotLock이 밀린 자세를 0번 스텝으로 넘겨 덮는다), 6(통합 시험: 완료 회차의 재평가가 그 경로를 지난다), 7(기울면 body prior 평면이 0.74·(1/cosθ − 1) 높다: 안전 쪽, 25°에서 0.077 m).
   - 완료 회차(p7, 2026-12-12, /scan 없는 합의 하니스, 새 시드 129–132): 7개 과제 모두 PASS(129 island, 130 round·side·gap, 131 round·side, 132 island), 낙하 0, PASS*도 없음. 그림: `~/data/guard_envs/reports/p7_20261212/`(실패 먼저).
   - 남은 실패 2개(코드 결함 아님, 기록):
     - g2r116 round(회귀 지형, 예전 2.32 × 2.2 m 테라스): terrace까지 갔고 탈출 잠김은 없었다(0번 스텝 충돌 0). below는 테라스에서 돌 자리가 없어(모든 궤적이 0.15–0.4 s 안에 띠에 닿음) Nav2가 abort했다. 4의 테라스 넓히기가 새 시드에서 이것을 막는다.
     - g2r125 round: 목표 층이 안 보이는 높은 플랫폼에서 NavFn이 벽(251)을 건넌다. 실기에는 /scan이 벽을 254로 둔다. 하니스에 /scan이 없어서 생기는 한계다. 평가기는 top을 DEADBAND로 면제했지만, 실제로는 MPPI가 벽 앞에서 막힌 정지다(3의 한계).

### 17.18 소유자 지시 4건 (2026-12-12 밤): 좁은 테라스 제외, /scan, 긴 경사로 옆, 완만한 경사로

소유자 지시: "좁은 테라스는 아예 배제, 125는 scan 발행 해봐, 경사로는 해결해야 해, 긴 경사로 옆은 웨이트를 더 줘봐". 이 항목이 17.17의 같은 내용보다 우선한다.

1. **좁은 테라스는 운영 범위 밖 (하네스).**
   - `guard_matrix.sh`: rand.json의 terrace 짧은 변이 2.58 m(terrain_random.py `TERR_MIN`, 회전원 1.78 m + 낙차 띠) 미만이면 목표 `terrace`를 모든 과제에서 뺀다. 남는 목표가 없으면 과제를 뺀다. stderr에 "NOTE narrow terrace … left out". `GUARD_NARROW=1`이면 예전처럼 넣는다.
   - 해당 지형: g2r062·101·102·107·109·110·111·112·114·116·117·120, open12, gen-1 rand02·05·06·14·19·23·25·28·29·30·32·42·43·50.
   - 현장 운영 조건: 세 면이 낙차인 단은 2.6 × 2.6 m 이상일 때만 목표로 준다(17.17-6 그대로). 코드는 이 조건을 검사하지 않는다.

2. **/scan (125).**
   - **원인 정정.** 17.17-8에 적었던 "odom_2d가 z = 0이라 높이 띠가 map z에 고정된다"는 틀렸다. NAVI 7e581c3(2026-11-26, 설치본에 포함)부터 `PointCloud2ToLaserScan`의 높이 필터 [height_min, height_max] = [−0.74, 0.30]은 **센서 프레임 z**에 적용된다(`PointCloud2ToLaserScan.cpp` 156–159행). target_frame odom_2d는 XY 투영에만 쓴다. 반증: g2r116(H 1.17 m)은 예전 설명대로면 지면이 띠 위라 조용해야 하는데 똑같이 멈췄다.
   - 실제 원인: 띠 하한 −0.74가 센서 높이(0.74 m)와 같다. 시뮬 patchwork가 플랫폼 위에서 발밑 지면 일부를 비지면으로 내면(센서 z −0.76..−0.72) 그 점의 절반쯤이 띠에 들어온다. 바닥 층에서 덜 나오는 이유(patchwork가 왜 플랫폼에서 지면을 더 흘리는지)는 확인하지 못했다(NAVI 쪽).
   - 하네스: `guard_scan.launch.py`(새 파일). NAVI `patchworkpp.launch.py`를 `make_scan:=false`로 띄우고, 같은 변환 컴포넌트를 자기 컨테이너에 NAVI yaml + `height_min` 인자로 띄운다. NAVI는 바꾸지 않았다. `GUARD_SCAN_HMIN`(기본 −0.74 = 프로파일 값).
   - 결과 (g2r125 round, `GUARD_SCAN=1 GUARD_SCAN_HMIN=-0.60`, 3회).
     - 1·2회(목표 top, below): collision monitor 정지 0회(−0.74였던 p6은 201회), 벽을 건너는 경로 0. 그러나 두 번 다 경사로 앞(B–F 사이)에서 데드밴드 정지(v 0.12–0.13 m/s, wz 0.07–0.10 rad/s, 90 %)로 끝나 플랫폼에 올라가지 못했다. 정지의 모양: 로봇이 대기점 B 0.75 m 앞에서 경사로 반대쪽을 보고 서 있고, 경로는 B까지 갔다가 되돌아온다. MPPI는 뒷걸음 −0.10 m/s와 wz −0.10 rad/s를 내고, 정책은 둘 다 무시한다. 데드밴드 결정(나중에 처리)에 걸린다.
     - **3회(`GUARD_FOOT=1`: foot, top, below): PASS.** 3/3 도달, 150 s, 낙하 없음, collision monitor 정지 0회(플랫폼 위 포함), 모서리 0.28 m, 진입 1.7°. "all 2000 trajectories collide"는 1초 동안 한 번 몰려 나왔고 스스로 풀렸다.
     - 결론: 벽이 /scan으로 lethal이 되면 125의 "벽을 건너는 경로"는 없다. 띠 하한 −0.60에서 플랫폼 위 거짓 정지도 없다(1회 주행 기준).
   - **실기 bag 확인 (소유자 지시, 2026-12-12 밤).** 방법: bag의 병합 점군을 사설 도메인에서 재생하고 NAVI `patchworkpp.launch.py`(robot haechi, make_scan true = 실기 프로파일 띠 [−0.74, 0.30])를 그대로 돌려 `/patchworkpp/nonground_live`와 `/scan`을 기록했다. 실기 PolygonStop(프로파일 footprint + 여유: base_link 앞 0.82, 뒤 −1.04, 반 폭 0.33 m, 3점 초과면 정지) 안의 scan 점을 셌다. 기록한 /scan과 점군에서 다시 계산한 값은 일치했다(정지 조건 8.0 % / 8.3 %).
     - ds1027 1층 bag(2026-10-27, 334 s, 2배속 재생으로 프레임 85 %): 출발 층 153 s, 2.7 m 위층 111 s, 계단 61 s.
       - 지면 높이 점(센서 z −0.74..−0.66)이 다각형 안에 든 수: **출발 층 0.00개/프레임, 위층 0.18개/프레임.** 시뮬과 같은 방향(높은 층에서만 샌다)이지만 양은 훨씬 적다.
       - 정지 조건(3점 초과)인 프레임: 위층 6.3 %(띠 하한 −0.60이면 2.2 %), 최장 2.4 s, 0.5 s 이상 4회. 시뮬 p6처럼 계속 서 있는 수준은 아니다.
       - 다각형 안 점의 대부분은 지면이 아니라 **로봇 자기 앞다리**다(몸 기준 고정 자리 bx 0.35–0.65 m, 지면 위 0.14–0.29 m). 출발 층에서도 프레임의 9.0 %가 정지 조건이고 띠 하한과 무관하다(−0.60에서 7.4 %).
     - 전주대 test5(2026-11-26, 126 s, 프레임 98 %, 야외 경사, 한 층): 정지 조건 0.0 %, 지면 높이 점 0.00개/프레임, 자기 다리 점도 거의 없음(0.06개/프레임).
     - 판단: 최근(11-26) 구성에서는 한 층 주행에 지면 누설도 자기 몸 점도 없다. 높은 층의 누설은 10-27 bag에서만 확인되고 양이 적다. **최근 구성으로 높은 층을 걸은 실기 bag은 이 PC에 없어 그 조합은 미확인이다.** 하한을 −0.60으로 내리면 10-27 위층의 누설 몫(4.1 %p)은 사라진다. NAVI 프로파일 변경은 소유자 결정이다.
     - 참고: `stairs_scan_filter`는 계단 구간에서만 "terrain이 통행 가능이라 한 셀의 빔"을 버린다(2026-10-29 sim D1에서 같은 띠 가장자리 누설을 보고 넣은 것). 플랫폼·위층에서는 적용되지 않는다. 이 스크립트 머리말의 "띠가 odom_2d에 고정" 설명도 센서 프레임으로 고쳤다.

3. **긴 경사로 옆 목표 (rand52 side): 가중치로는 못 막는다.**
   - 실험: 경사로 옆면을 가로지르는 계획 수(NavFn만, 층 경로 계획 없이). cost 89·폭 0.6 m(12-11): 37개 중 19개. **cost 98·폭 1.15 m: 34개 중 14개**, 첫 횡단은 여전히 발치 위 2.1 m. 주행은 도달·낙하 없음이지만 FAIL(모서리 0.09 m, 진입 12.4°).
   - 이유: NavFn 셀 비용 = 50 + 0.8·c(최대 253). 정적 레이어에서 89 → 226, 98 → 248이라 셀당 비용 비가 5 이하다. 폭 w의 띠는 우회 길이로 최대 약 4·w m만 더한다. 5–6 m 우회를 띠 비용으로 이기게 할 수 없고, 띠를 넓히면 좁은 통로가 막힌다. prior를 lethal로 올리는 것은 소유자 결정(89 상한)에 어긋난다.
   - 해법은 이미 있는 층 경로 계획기(17.16-3): 계획용 costmap 사본에서 모든 flight 긴 변을 2셀 lethal로 둔다. 같은 설정에서 횡단 계획 0개(g2r052 side 175개 중 0, rand52 20개 중 0). g2r052 side(14.8°, 넓힌 플랫폼) 재주행: **PASS**, 69 s, 11.4 m, 모서리 0.30 m, 진입 6.2°.
   - 남긴 것: launch 인자 `flight_skirt_cost`(기본 89, haechi.launch.py·haechi_nav.launch.py). 기본값은 그대로다.
   - 한계: gen-1 rand52는 플랫폼 폭 2.36 m(1의 좁은 단)라 footprint gate를 켜면 돌지 못하고 abort한다. 1의 운영 조건 밖이다.

4. **완만한 경사로: `gentle_min_slope` 0.15 → 0.07 (4.0°).**
   - 2차 검출(17.8, `gentle.py`)은 12-12에 이미 있었다. 바꾼 것은 하한뿐이다(`gentle.py` DEFAULTS, `stairs.yaml`). 1차 검출(0.20) 인계는 그대로 11.3°.
   - 근거.
     - 합성: 3.5°·3.9°는 등록 안 됨, 4.1°–11°는 등록(H 0.25·0.5 m). 1:12 접근 경사로(4.76°, 점 잡음 1 cm)는 4.76 ± 0.3°, 길이 6.0 ± 0.3 m.
     - 실기 기록 3개(ds1027 2개, ds1020 233 m)에서 0.15·0.10·0.07 모두 완만 경사로 0개(거짓 등록 없음).
     - 시뮬 보행 궤적 + 실제 `fit_run`: g2r130(11.1°)·g2r109(10.5°) 맞게 등록. **g2s05(5.0°, 새 지형 `terrain_random.py --seed 130 --gen 2 --env g2s05 --ramp_deg 5`): 0.07에서 5.0°·8.43 m·폭 1.80 m(참값 8.41·1.81), 0.15에서는 등록 없음.**
   - 등록되지 않는 것(그대로): 약 4° 미만, 걷지 않은 경사로, 굽은 경사로, 계단 0.5 m 안의 경사, 2.0 m 안에 평탄한 끝이 없는 경사, 단차 0.20 m 미만.
   - 대가: 등록 폭은 걸은 선 ±2.5 m까지라 더 넓은 완만 경사면은 "끝으로만 드나드는" 띠가 생긴다. 등록된 경사로는 0.30 m/s 제한과 정렬 진입이 걸려 데드밴드 정지에 더 노출된다.
   - 시험: `tests.test_stairs_fit_gentle` 10개(새 `test_access_ramp_registered`, 경계·인계·단차·흐르는 바닥·병합 회귀 갱신).

5. **정렬 진입 규칙 보강 (포크 `lane_gates.hpp`, LaneAlignCritic): 진입 가드와 회전 범위.**
   - 실패: g2s05 round·side(5° 경사로) 둘 다 목표에는 갔지만 FAIL ENTRY(내려갈 때 34.8°, 37.9°). 플랫폼에서 경사로 머리 1.7 m 뒤, 차선 중심 옆 0.2–0.8 m에 위를 보고 서서 뒤돌 때 일어났다.
   - 원인 1 (주된 것): **critic이 꺼져 있었다.** 17.6.4 step 1은 경로 접선이 축과 0.44 rad 안일 때만 게이트에 관여한다. 로봇이 차선 중심 옆에 있으면 경로는 먼저 축을 가로질러 중심선(대기점 T)으로 간다. 접선이 축에서 65–87° 벗어나 관여하지 않고, 정렬 비용도 진입 벌점도 없다. 그동안 로봇은 돌면서 머리 쪽으로 흘러 1.57 → 1.01 m(66° 어긋남)까지 왔고, 경로가 축에 맞아 관여했을 때는 이미 모든 궤적이 위반이었다(g6 round 기록으로 확인: t 124–139 s 관여 0).
   - 원인 2: 관여한 뒤의 위반 판정도 "지금 자세의 footprint가 flight ± entry_margin에 걸치는가"였다. 긴 몸이 축에 가로로 서면 축 방향으로 반 폭 0.31 m만 차지해 머리 0.41 m 앞까지 위반 없이 오고, 거기서 차선으로 돌면 몸 끝이 진입 구역을 쓴다. 이것만 고친 재주행(g6)은 여전히 FAIL(23.5°, 35.8°)이었다.
   - 같은 날 g2r052(14.8°)가 6.2°로 통과한 것은 규칙이 아니라 MPPI가 0.95 m에서 멈춰 돈 덕이었다.
   - 바꾼 것 1, 회전 범위(`TurnFootprint`, `sweptAxisInterval`, `trajectoryCost`): 위반 = θ_e보다 어긋난 자세에서 ψ*까지 제자리로 도는 동안 footprint가 쓸고 가는 축 구간이 flight ± entry_margin에 걸치는 경우. 꼭짓점은 중심 둘레 원을 돌므로 구간은 닫힌 식이다(양 끝 값, 도는 중 축을 지나면 ±ρ). 자세당 삼각함수 수는 예전과 같다.
   - 바꾼 것 2, 진입 가드(`inCorridor`, `corridorGate`, `entryGuardCost`, critic `score()`): 경로가 관여하지 않아도 로봇이 게이트 통로 안에 있으면 진입 벌점만 건다(정렬 비용 없음: 로봇은 경로가 가는 쪽을 봐도 된다). 위반 = flight 끝 **앞**에 선 자세(중심이 축 방향으로 끝 밖, 가로로는 zone ± 반 폭 0.31 m 안)가 축에서(위·아래 중 가까운 쪽) θ_e보다 어긋나 있고, 그 축 방향으로 도는 회전 범위가 flight ± entry_margin에 걸치는 경우. flight 위나 옆의 자세는 대상이 아니다(경로 규칙의 몫).
   - 효과: 20.7°(앞 모서리 대각) 넘게 어긋난 몸은 중심이 flight 끝 앞 r_c + 0.10 = 0.98 m 안에 들어오지 않는다. 계획기의 `turnClearOfEnd`(17.17-8, 0.11 m)와 같은 기하다. 정렬된 로봇은 예전과 같다.
   - 부작용: 게이트를 쓰지 않고 flight 끝 바로 앞(0.98 m 안)을 가로질러 지나는 경로도 벌점을 받아 멀리 돈다. 계단 머리 앞을 몸 옆으로 스치는 것은 낙하 가드가 막지 않는 자리(등록 lane 안의 drop은 무시)라 안전 쪽이다. 자리가 없으면 벌점은 모든 궤적에 같아 지나간다(정지시키지 않는다).
   - 실기: 실기 yaml의 LaneAlignCritic은 꺼져 있다(주석). 켤 때 이 규칙이 들어간다.
   - 시험: `lane_align_test` 12개(새 `SweptAxisInterval`: 0.25° 표본과 일치, `TurnNextToTheFlightEndIsAnEntryViolation`, `EntryGuard`, `CorridorGate`).
   - 재주행 (같은 설정, 1회씩).
     - g2s05 round: FAIL 34.8° → (회전 범위만) FAIL 23.5° → (진입 가드) **PASS**, 2/2 도달, 진입 위 1.0°·아래 5.0°, 모서리 0.52 m, 143 s(예전 203 s), ctrl p95 19.4 ms(예전 17.9).
     - g2s05 side: FAIL 37.9° → FAIL 35.8° → **PASS**, 진입 4.6°, 모서리 0.56 m, 103 s, ctrl p95 17.5 ms(예전 16.4).
     - 회귀 g2r126 round(폭 1.03 m 계단, 4단): PASS 3/3, 진입 7.1°(예전 7.0°), 모서리 0.23 m(예전 0.19), ctrl p95 39.0 ms(예전 35.6; 두 작업자가 함께 돌 때의 1회 값이라 잡음과 구분되지 않는다).
     - 포크 시험: lane_align_test 12, escape_test, critics_tests, optimizer_unit_tests 통과(ctest 4/4).

6. **평가기: 시도하지 못한 목표.** `guard_eval.py` `unsent_after_deadband`: 데드밴드로 면제된 목표 뒤의 `NOT_SENT` 목표는 REACH 실패에서 빼고 warn "NOT_TRIED(…)"로 적는다. 판정은 PASS*다. 시험 `test_goal_not_sent_after_a_deadband_stall`(`test_guard_deadband` 20개).

7. **남은 위험.**
   - 실기 프로파일 height_min −0.74는 그대로다(NAVI). 125의 /scan 통과는 −0.60, 발치 경유 1회 기준이다. 발치를 거치지 않으면 경사로 앞 데드밴드 정지가 2회 중 2회였다.
   - 5의 규칙은 대기점이 flight 끝에서 0.98 m보다 가까우면(`kStagingMin` 0.95 m) 대기점에서 도는 동안 위반이 된다. 벌점은 물러나는 쪽을 싸게 만들 뿐 정지시키지 않는다. 물러날 자리가 없는 단에서는 예전처럼 들어갈 수 있다.
   - 5 이후에도 뒤돌기는 제자리 회전 명령(vx ≈ 0, wz 0.33)에 기대고, 시뮬 정책은 이때 0.06–0.15 rad/s로만 돈다(g5 round 58 s). 데드밴드 결정에 걸린다.

### 17.19 전역 격자의 통과 불가 잊기 (2026-12-13, `terrain_global_node` `lethal_forget_s`)

- 증상: 1층 bag 재생(매핑 → 같은 bag 주행)에서 계단 A 발치(1, 3–8)에 통과 불가(99)가 주행 끝까지 남았다. 경로 중심 칸의 1.5 %(1층)·3.7 %(옥상)가 99로 남았다.
- 원인(원본 라이다 6자유도 정합 + 카메라로 확인): 계단 발치를 오가던 사람. 0.3–2.0 m 높이의 점이 203–205 s (1, 5.3), 210–218 s (0.5, 3.5), 222–231 s (1, 7.4)로 옮겨 다닌다.
  로봇은 계단 위(3–5 m)에서 사람을 통과 불가로 판정했다. 사람이 비켰을 때 로봇은 위층에 있어 그 칸이 `judge_radius`(4 m) 안에 다시 들어오지 않았고, `forget_s` 0(잊지 않음)이라 그대로 남았다.
  매핑 prior의 계단 발치 비용(최대 89)도 같은 사람 때문이다. 기록기는 마지막 판정(drivability)으로 비용을 정하는데, 마지막 4 m 안 관측이 사람이 서 있던 때였다. 매핑과 주행에 같은 bag을 썼기 때문에 둘 다에 남는다.
- 바꾼 것: `lethal_forget_s`(노드 기본 0 = 끔, `haechi.launch.py` `terrain_lethal_forget_s` 기본 30 s).
  - 저장값이 lethal 근거(lethal_as 99, 또는 고립 칸 89)로 쓰인 칸은 그 시각을 기억한다. lethal로 다시 판정되지 않은 채 30 s가 지나면 판정이 없었던 것처럼 prior > /map 값으로 돌아간다.
  - free·비용 판정, 그리고 다른 하위 칸에 밀린 lethal 하위 칸 하나에는 시계가 없다. 'max' 모드, 낙차 메모리가 확정한 칸(log 모드 포함)은 잊지 않는다.
  - 안전 검토(같은 날) 반영:
    - stairs_map이 있으면 등록 flight와 그 사방 1.0 m(`lethal_forget_keep_m`, 함수 `flight_keep_mask`)의 통과 불가는 잊지 않는다. 계단 옆 모서리로 비스듬히 들어가는 계획을 막기 위해서다.
    - 시계가 돌기 전(sim time 0, /clock 전)에 쓴 통과 불가에는 시계를 걸지 않는다. 시계가 돌기 시작하자마자 지워지지 않게 하려는 것이다.
  - 로컬 costmap(실시간 지형)과 /scan은 바뀌지 않는다. 바뀌는 것은 전역 계획이 다음에 같은 곳을 지나갈지뿐이다. 실제 물체는 4 m 안에 다시 들어오면 다시 99가 된다.
- 대가: 30 s 넘게 4 m 밖에 있던 진짜 낮은 장애물(SLAM 벽에도 prior에도 없는 것)은 전역 격자에서 사라진다. 돌아오는 경로가 그쪽으로 계획되었다가 가까이에서 다시 판정되면 다시 계획한다. 전역 99는 원래 벽(254)이 아니라 비용 251이라, 실질적인 막음은 원래도 로컬 쪽에 있었다.
- 그대로인 것: 매핑 prior의 사람 흔적(최대 89, 벽 아님). 매핑 중 사람이 서 있던 칸을 마지막에 다시 보지 못하면 남는다.
- 남은 위험 (안전 검토, 소유자 판단 대기).
  - drop_guard log(기본)에서는 아래·옆에서 본 턱(매핑 뒤에 생긴 것)의 99도 30 s 뒤 사라진다. 그러면 전역 계획이 그 모서리 위를 지날 수 있다. 위에서 다가가면 모서리 너머는 그림자이고 log 모드는 로컬을 막지 않는다.
  - 다만 이전에도 로봇이 위에서 4 m 안에 들어오면 그 칸은 free/unknown으로 덮여 지워졌다. 늘어난 것은 '4 m 밖에서 경로를 정할 때'의 회피뿐이다.
  - 검토자 대안: drop_guard true일 때만 켜기. 이 경우 기본 설정에서는 사람 흔적이 남는다.
  - 넓은 lethal 구역(prior에 없는 것)은 안쪽이 잊혀서 전역 계획이 다시 들어갔다가 로컬에서 막히는 일이 30 s마다 되풀이될 수 있다.
  - 시계: 로봇 시각이 크게 앞으로 뛰면(chrony) 4 m 밖 통과 불가가 한꺼번에 잊힌다. 뒤로 가면 잊히지 않는다(안전 쪽).
- bag 재생 확인 (2026-12-13, 매핑부터 다시 한 cur1213b, 기본값 30 s·drop_guard log):
  - 1층: 주행 경로 칸의 통과 불가 1.5 %(25/1695) → 0.1 %(1/1717). 계단 A 발치 상자(x −1..3.5, y 3..7.5)의 99는 끝에 432칸 → 12칸. 위치 추정·경로 계획(27/27)은 그대로.
    - 끝까지 남은 오래된 99(194칸)는 위층 복도 난간 옆, /map에도 벽인 자리다. 경로에는 영향이 없다. 낙차 메모리(log 모드) 확정 칸으로 보이지만, drop_grid를 저장하지 않아 확인하지 못했다.
  - 옥상: 3.7 %(83/2231) → 0.3 %(7/2244). 남은 칸은 주행이 끝나기 5 s 전에 본 것이다. 끝에 남은 99 4229칸 가운데 3431칸이 마지막 30 s 안에 쓴 것이고, 726칸은 그 사이 다시 판정된 것이며, 4.5 m 밖에서 30 s를 넘긴 칸은 72칸(흩어진 낱칸, 원인 미확인)이다.
  - prior의 계단 발치 비용 흔적(89 157칸)은 매핑을 다시 해도 같다(이전 162칸). 매핑 중에도 같은 사람이 서 있었기 때문이다.
- 시험: `tests.test_global_lethal_forget` 13개(계단 둘레 마스크, 시계 0, 비용 칸 포함), `tests.test_drop_guard` 창 = 전체 격자 시험에 lseen·keep 추가. 전체 135개 통과(1개 건너뜀, 원래부터).

### 17.20 명령 하한 0.2 (2026-12-14, 포크 `nav2_velocity_smoother` `floor_velocity`)

- 소유자 지시(2026-12-14): "속도는 무조건 0.2 이상으로만 내도록". 17.16-4와 17.17의 "속도·데드밴드·velocity_smoother는 그대로"를 이 항목이 대신한다.
- 직전 측정 (라벨 r14): 12-10에 가드를 켜고 실패한 16과제(못 감 15, 낙하 1)를 12-12 코드로 다시 돌렸다. 조건은 17.13과 같다(`GUARD_GEN=2`는 시간 한도만, 지형은 gen 1).
  - 도착 12(기준 통과 10), 정지 4(rand14 round·side, rand24 side, rand16 round), 낙하 0.
  - 정지 5건 가운데 4건은 /cmd_vel vx 중앙값이 −0.100이다. MPPI의 후진 명령이 smoother `min_velocity` x −0.1에 깎였고, 보행 정책은 이 명령에 움직이지 않는다(17.16-4). 나머지 1건(rand16 첫 정지)은 vx +0.05, wz 0.09다.
- 바꾼 것 (포크, 커밋 전).
  - `command_floor.hpp`(순수 함수, `test_command_floor.cpp` 10개): ratio = max(hypot(vx, vy) / 0.2, |wz| / 0.2).
    - ratio ≥ 1이면 그대로 낸다.
    - 하한 아래이고 움직이라는 요청이면 세 성분을 1 / ratio배 한다(같은 호를 하한 속도로).
    - 멈추라는 요청(요청 ratio < `floor_start_ratio` 0.25, 움직이던 중에는 그 절반)이면 0이다. 정지 감속은 늘이지 않는다.
    - 키운 명령이 `max_velocity`/`min_velocity`를 넘으면 0이다(한도가 하한보다 우선). 유한하지 않은 값도 0이다.
  - `velocity_smoother.cpp`: 축별 deadband 뒤, 발행 직전에 적용한다. `last_cmd_`(가속 램프)는 그대로다. 파라미터 `floor_velocity` [m/s, rad/s] (기본 [0, 0] = 끔), `floor_start_ratio`.
  - `nav2_params_elevation.yaml`: `floor_velocity: [0.2, 0.2]`, `min_velocity` x −0.1 → −0.2. 후진 한도를 그대로 두면 후진 명령은 하한 규칙에서 전부 0이 된다.
- 하지 않은 것: MPPI 내부(critic, 표본)는 그대로다. MPPI는 0.1 m/s로 계획하고 로봇은 0.2 m/s로 간다. collision_monitor는 smoother 뒤에서 명령을 줄일 수 있다(안전 쪽, 그대로). behavior_server 명령은 smoother를 거치지 않는다.
- 결과 (라벨 r15, 같은 16과제, 과제당 1회).
  - /cmd_vel의 0이 아닌 명령 가운데 하한 아래는 16회 모두 0건이다(r14는 회당 22–2454건).
  - 도착 14(기준 통과 10), 못 감 2, 낙하 0. 서 있는 정지는 0건이다.
  - 못 감 2건은 서 있는 대신 앞뒤로 왕복한다.
    - rand13 side(r14에서는 52 s 정지 뒤 도착): 계단 발치에서 약 160 s 왕복. 경로가 on_flight ↔ same_level로 24번씩 바뀐다. 발치를 벗어나면 목표 쪽(뒤 오른쪽) 경로가 나오고, MPPI가 후진하면 다시 flight 구역이다.
    - rand14 side(r14에서도 정지): 등록 안 된 경사로 꼭대기에서 130 s 왕복(M2, 16.4).
  - 도착했지만 기준 미달 4건: open09t round·side(발치에서 돌다 flight 구역을 옆에서 스침, ENTRY), open12 round(FP_MEM 0.39 m², r14 0.25), rand16 round(낮은 쪽에서 경사로 옆을 가로질러 올라 모서리에 0.04 m, EDGE).
- 남은 위험: 막힌 자리에서 0.2 m/s 왕복은 실기에서 낙차 옆 흔들림이 된다. 실기 보행 정책의 실제 하한과 후진 0.2 m/s는 확인하지 않았다.
- 등록 가정 (소유자 지시 2026-12-14 "계단, 경사로 등록은 전부 다 했다는 가정", 라벨 r16).
  - 16과제 가운데 등록이 없던 것은 gen-1 경사로 4곳(rand14, rand16, rand24, rand29: 생성기가 50 %로 미등록을 뽑았다)의 6과제다. 나머지 10과제는 처음부터 등록돼 있었다.
  - 원본은 두고 복사본 `rand14reg` 등을 만들었다(`<env>reg_isaac` + `<env>reg_out`). `stairs.json`은 `terrain_random.py`가 등록 경사로에 쓰는 식 그대로다(p0 = foot 웨이포인트 + 1.5 m × 축). 같은 식을 rand02에 적용하면 생성기가 쓴 파일과 0.4 mm 안에서 같다.
  - 결과(하한 0.2 켬, 과제당 1회): 6과제 모두 도착, 5 통과, 낙하 0, 하한 아래 명령 0건. rand14 side의 꼭대기 왕복과 rand16 round의 EDGE 0.04 m는 없어졌다(몸–모서리 0.33 m, 0.44 m).
  - rand16reg round만 ENTRY다: 내려온 뒤 발치에서 돌 때 몸이 flight 구역을 옆에서 스친다(yaw 152.5°, l −1.38 m). open09t round·side와 같은 모양이다.
  - 16과제 합계(등록 10과제는 r15, 6과제는 r16): 도착 15, 통과 11, 기준 미달 4(ENTRY 3, FP_MEM 1), 못 감 1(rand13 side 발치 왕복), 낙하 0. 남은 5건 중 4건이 flight를 내려온 직후 발치에서 난다.
- 발치 문제 두 가지의 크기와 원인 (2026-12-14, r15·r16 기록에서 측정).
  - ENTRY 3건(open09t round·side, rand16reg round)은 몸 둘레 12점 중 1점만 구역에 들어간 것이다: 깊이 1.6 / 1.0 / 3.9 cm, 0.7 / 0.2 / 1.8 s, base_link는 구역에서 0.8 / 0.8 / 0.6 m 밖, 기울기 0.4° 이하. GT 기록 간격이 0.18 s라 깊이는 몇 cm 더 컸을 수 있다.
  - rand13 side 왕복: `followMemory`/`decide`의 "flight 위" 영역이 구역 + `kRegionAxisMargin` 0.5 m다. base_link가 발치에서 0.5 m를 넘으면 hop이 끝난 것으로 보고 SameLevel(목표까지 자유 경로, 시작 방향이 로봇 기준 −80°)이 되고, MPPI는 돌지 않고 −0.20 m/s로 후진한다(|wz| 중앙값 0). 0.5 m 안으로 들어오면 OnFlight(출구 대기점 B, 발치 1.6 m까지 전진)가 된다. 같은 선을 양쪽에서 써서 24회 반복했다(전진 1.4 s, 후진 5.8 s 중앙값).
  - (정정) 위 계산은 yaml의 footprint(0.6 × 0.5 m)와 `prune_distance` 1.0으로 한 것이다. 실제 기동 값은 다르다: `navi_lidar nav2.launch.py robot:=haechi_sim`이 footprint를 x −0.76…+0.79, y ±0.28(+ padding 0.03), `prune_distance` 2.2, `repulsion_weight` 0.9로 바꾼다(`nav2.log`). 아래는 이 값으로 다시 본 것이다.
- 발치 문제의 원인 (2026-12-14, 추가 주행 r17a·r17b·r18a~c: rand13 side만, 명령 3단계 `/cmd_vel_nav`·`/cmd_vel_smoothed`·`/cmd_vel` 기록).
  - 넘겨주는 시점: 16과제 모두 base_link가 발치에서 0.49~0.59 m일 때 SameLevel이 됐다(`kRegionAxisMargin` 0.5). 이때 몸 뒤끝(base_link − 0.76 m)은 구역 안 약 0.2 m다.
  - 회전 금지: `LaneAlignCritic`의 entry guard(17.18)는 flight 끝에서 `reach` = footprint 최대 반경 0.877 + `entry_margin` 0.10 = 0.98 m 안, 옆으로 구역 반폭 + 0.31 m 안에서 축과 8° 넘게 틀어진 pose에 `entry_penalty` 400을 준다. 16과제 중 15과제는 이 범위 밖에서 처음 돌았다(중심 0.93~1.01 m, 또는 옆걸음으로 통로를 벗어난 뒤; rand14 round는 옆 경계 2 cm 안). rand13 side(r15)는 끝까지 돌지 못했다.
  - 벌점 시험(r17a, `entry_penalty: 0.0`만 바꿈, 1회): 0.59 m에서 바로 wz −0.36으로 돌아 왕복 없이 67 s에 도착했다. 대신 ENTRY(f0 down yaw 14.7°)다. 벌점이 막으려던 일이 그대로 났으므로 벌점을 끄는 것은 답이 아니다.
  - 옆걸음 막힘: 기록된 local costmap에 실제 footprint 둘레를 올리면, 축에 정렬된 채 목표 쪽으로 0.2 m 옆걸음한 pose가 lethal(100)인 비율이 base_link 0.40~0.50 m에서 100 %(51장), 0.50~0.55 m에서 96 %(117장), 0.55~0.60 m에서 7 %(207장), 0.60 m 밖에서 0 %(49장)다(rand13 side 6회 합). 뒤 모서리가 계단 옆 lethal 칸에 닿기 때문이다.
  - MPPI 원본 명령: SameLevel 직후 첫 6 s의 중앙값이 왕복한 주행(r17b, r18c)은 (−0.17, −0.06~−0.07, +0.03), 왕복 없던 주행(r18a, r18b)은 (−0.04~−0.06, −0.24~−0.28, 0)이다. 목표가 발치 선 뒤 옆(s +0.60, l +1.88)이라 병진에 후진 성분이 있다.
  - 왕복의 고리: SameLevel(0.56~0.63 m) → 후진 성분으로 0.55 m 안쪽 → 옆걸음 lethal, 회전 벌점 → 후진만 남음 → 0.5 m 선을 넘어 OnFlight → 전진 → 다시 SameLevel. collision monitor는 명령을 바꾸지 않았다(`/cmd_vel` = `/cmd_vel_smoothed`).
  - 재현율: 같은 조건 5회(r15, r17b, r18a, r18b, r18c) 중 왕복 3회(23, 1, 1번), 못 감 1회. 과제당 1회 결과는 이 자리에서 흔들린다.
  - 명령 하한의 몫: 하한 전(r14)에는 같은 자리(0.57 m)에서 `/cmd_vel` ≈ (−0.10, −0.07, 0)이 52 s 나왔고 로봇은 서 있다가 옆걸음으로 나갔다. 하한 뒤에는 0.06 미만 vy가 지워지고 후진이 0.2로 실행돼 0.55 m 안쪽으로 실제로 들어간다. 출발점(넘겨주는 선이 옆걸음 가능 거리·회전 가능 거리보다 안쪽)은 같다.
  - ENTRY 3건: open09t round·side는 같은 원인이다. 경로 선은 구역에서 0.8 m 밖이고 경로에 정렬된 몸이면 0.13~0.26 m 여유가 있었지만, 몸은 축 방향을 유지한 채(경로 접선과 61~106°) 옆걸음했고 뒤끝이 발치 선을 넘었다. rand16reg round는 경로가 원인이다: 경사로 옆 계획 경로(t 86.5~89.7)는 정렬된 몸으로도 0.6~14 cm 겹친다(점 로봇 A*, 그 칸 cost 55~61).
  - (위 추정은 아래 exit hold로 시험했다. 계단에서는 맞았고 램프에서는 틀렸다.)
- exit hold (2026-12-14, 소유자 승인 "진행해봐": 넘겨주는 거리 0.5 → 1.0 m, 라벨 r19·r20).
  - 바꾼 곳: `nav2_level_route_planner/src/route_logic.cpp`. `kRegionExitMargin` 1.0, `exitHold(hop)` = max(0.5, min(1.0, 출구 대기 거리)), `inHopRegion(hop, p)`(진입 쪽 0.5, 출구 쪽 exitHold). `decide()`는 같은 목표로 그 flight 위에 있었고(`memory.entered`, 첫 hop이 그 gate) 나간 방향을 아직 보고 있으며 목표가 그 구간 안이 아닐 때만 넓힌 영역을 쓴다. `followMemory()`(sticky fallback)도 `entered`인 hop에 같은 영역을 쓴다. 진입 쪽, 기억 없는 시작, 짧은 착지(대기 0.1 m)는 0.5 m 그대로다.
  - 램프는 제외했다(`gate.kind == "ramp"`이면 0.5). 처음에는 전부 1.0으로 돌렸고(r19) 램프 7과제가 모두 ENTRY가 됐다: 몸이 구역을 완전히 벗어난 뒤(+2.5~2.7 s) 3.4~4.7 s 지나 뒤끝이 다시 걸친다(깊이 8~23 cm, 그곳 램프 높이 최대 2~18 cm, 그때 몸 방향은 내려올 때에서 0~7°). 두 갈래다. 4과제(rand02·rand14·rand24 round, rand24 side)는 1.04~1.07 m에서 SameLevel을 받은 뒤(+3.5~3.8 s) 돌지 않고 뒤-옆으로 물러나 닿았다. 3과제(rand14 side, rand16·rand29 round)는 hold 구간(OnFlight, 경로 = 로봇 → B → 목표로 되돌아옴) 안에서 1.0 m 근처에 멈췄다가 되돌아오는 구간 쪽으로 뒤-옆 이동해 닿았고, 옆으로 영역을 벗어난 +9.8~11.4 s에야 SameLevel을 받았다. 평가기는 이 재접촉을 up 진입, yaw 오차 174~180°로 센다. 램프 발치 옆 local costmap lethal 칸은 8~36칸(계단 rand13은 334칸)이다. 그림: `docs/img/ramp_exit_hold_1p0m_2026-12-14.png`(램프 7과제 지형·움직임), `docs/img/exit_hold_result_2026-12-14.png`(16과제 전후). 영상은 보관하지 않았다. 계단은 옆 칸이 lethal이라 그 이동이 막혀 직진한다.
  - 단위 시험 38개 통과(새 시험 2개: `LeavingFlightHoldsPastExit`, `StickyMemoryHoldsPastExit`; 경계점이 hold 안에 들어간 기존 시험 2개의 점을 옮김).
  - 결과(하한 0.2, 등록 가정, 과제당 1회; 계단 9과제 = r19, 램프 7과제 = r20): 도착 16/16, 통과 15/16, 낙하 0(전: 도착 15, 통과 11).
    - 계단 9과제: SameLevel/fallback을 받은 곳 1.00~1.08 m(전 0.50~0.59), 처음 8° 넘게 돈 곳 1.02~1.36 m(전 0.67~1.01). 발치에서 몸이 구역에 걸친 시간 2.5~2.9 s(직진 통과분; 전 2.5~6.2 s, rand13 165 s). 발치 왕복 0, 재겹침 0. rand13 side 60 s 도착, open09t round·side 통과, open12 round 통과(전 FP_MEM 0.39 m²: hold와의 관계는 확인하지 않았다).
    - open09 round는 r19에서 EDGE 0.09 m(기준 0.10)다. 최소는 t 31.3 s, 꼭대기 +0.07 m·l +0.08 m에서 났고 hold가 작동하는 구간(꼭대기 +0.5 m 이후) 전이다. 같은 설정 재주행(r20)은 0.14 m로 통과, 이전 r14·r15도 0.14 m다. 이 환경은 꼭대기 통과 여유가 작다.
    - 램프 7과제(r20, 넘겨주는 거리는 전과 같음): 7 통과. rand16reg round는 전 ENTRY, 이번 통과로 판정이 흔들린다.
  - 램프의 통과에 가려진 것: 평가기 `zone_entries`는 몸이 구역 밖에 `REENTRY_S` 2.0 s 이상 있었을 때만 새 진입으로 센다. 램프 발치에서는 전·후 모두 몸이 구역에 8.9~14.0 s 걸쳐 있다(직진 통과 2.7 s). 재겹침 깊이 15~30 cm, 간격 0.5~1.3 s라 세지 않는다. 전부 1.0으로 한 r19에서는 5.4~8.6 s, 8~23 cm로 줄지만 간격이 3.5~4.9 s라 ENTRY로 센다. 램프 발치 문제는 exit hold로 풀리지 않았다.
  - 옆걸음의 원인(r19 기록 분석, 그림 `docs/img/ramp_crabwalk_cause_2026-12-14.png`): 세 가지가 겹친다. (1) LaneAlignCritic entry guard(17.18)가 발치에서 0.98 m, 옆으로 구역 + 0.31 m 안에서 8° 넘는 회전을 막는다. 7과제 모두 그 안에서는 최대 1.8~6.5°였고, 벗어난 직후 돌기 시작했다. (2) global grid의 flight skirt(16.4, cost 89)는 발치 앞 0.5 m(`flight_skirt(foot=0.5)`)에서 끝나서, 옆 목표로 가는 경로가 발치에서 0.7~0.8 m를 옆으로 지난다. 즉 경로가 회전 금지 구역을 가로지른다. 몸 뒤끝은 중심에서 0.79 m(padding 포함) 뒤라, 돌지 않고 Omni 모델(vy 최대 0.7)로 옆걸음해 따라가면 뒤끝이 발치 선에 닿는다. (3) local costmap은 램프의 낮은 부분을 cost 0으로 본다. 옆이 253 이상이 되는 곳은 발치에서 0.6~0.8 m 위(높이 14~19 cm)부터다. skirt는 global grid에만 있다. 계단 4과제는 구역 안이 218~254이고 옆은 발치 선 부근(앞 0.4 m ~ 위 0.15 m)부터 253 이상이라 옆걸음 자리가 없다. 같은 hold가 계단에서만 통한 이유다. MPPI 점수를 다시 계산해 확인하지는 않았다.
  - 남은 것(하지 않음): 램프 발치에서 몸이 다시 구역으로 들어가는 병진(뒤·옆)은 planner가 아니라 controller에서 난다. flight 끝 reach 안에서 구역 쪽으로 되돌아가는 pose를 벌점으로 막는 규칙이 후보다. 꼭대기 쪽 exit hold(위층에서 1.0 m 직진)는 계단 과제에서 같이 돌았고 문제는 보이지 않았다. 좁은 테라스는 범위 밖이다.

### 17.21 옆걸음 줄이기: MPPI 설정 안과 발치 경로 안 비교 (2026-12-15)

소유자 지시 "옆걸음 비중을 줄여봐", 이어서 "계단 발치에서 생기는 규칙을 손보는 방법과 MPPI 수정을 비교". Isaac 하니스, 등록 가정, 명령 하한 0.2, exit hold, `drop_guard:=true flight_skirt:=0.6 speed_limit:=true`. 과제당 1회라 수치는 흔들린다.

- 옆걸음의 정의: base_link의 실제 이동 방향이 몸 x축과 45° 넘게 어긋난 채 걸은 거리(gt 0.3 s 차분).
- 기준(r19~r21, 16과제): 29.4 m / 307.8 m. 경사로 발치 1 m 안 12.0 m(41 %), 계단을 벗어난 뒤 평지 9.2 m, 나머지는 출발 회전 등.
- 설정 1(r22, 16과제): MPPI `vy_max` 0.7 → 0.3 + PathAngleCritic `max_angle_to_furthest` 1.0 → 0.35 rad. **실패**: 통과 11/16(기준 16/16), 옆걸음 24.3 m, 뒤집힘 70 → 97, 시간 1522 → 1762 s. 실패 5건은 전부 ENTRY(몸 뒤끝이 flight 구역에 비뚤게 다시 걸침; 계단 옆 목표 3건 + rand16reg·open12 왕복). 발치에서 경로가 옆으로 꺾이면 20° 규칙이 켜지는데 LaneAlignCritic entry guard(17.18)가 회전을 막아, MPPI가 축 방향을 유지한 채 목표 쪽으로 옆걸음한다. open09t side는 발치 0.5 m 앞에서 약 100 s 제자리였다(순수 옆 명령 0.19~0.22 m/s는 Isaac 정책이 거의 실행하지 못한다: 실제 속도 중앙값 0.025 m/s).
- 발치 규칙의 구조(코드 확인): entry guard는 flight 끝에서 0.98 m(외접 반경 0.88 + `entry_margin` 0.10), 옆으로 구역 + 0.31 m 안에서 축과 8° 넘게 어긋난 pose에 벌점 400을 준다. 축 방향을 유지한 옆 이동은 벌점이 없다. `flight_skirt`의 띠는 발치 앞 0.5 m에서 끝나서 옆 목표로 가는 전역 경로가 이 상자 안에서 꺾인다. 그래서 상자 안에서는 "돌지 말고 옆으로"가 가장 싼 선택이다.
- 발치 안(r24): 규칙은 그대로 두고 경로가 상자를 가로지르지 않게 한다. `flight_skirt_foot` 0.5 → 1.2 m(0.98 + 추종 오차 p95 0.12 + 한 칸). 코드는 파라미터 추가뿐이다(`terrain_global_node` `flight_skirt_foot`, 런치 인자 둘; 기본 0.5).
- MPPI 안(r23): `vy_max` 0.7 → 0.3만(하니스 `GUARD_NAV_SED`, NAVI 파일은 건드리지 않음).
- 같은 8과제(경사로 4: rand14reg·rand24reg side, rand16reg·rand02 round / 계단 4: rand13·open09t side, open12·rand32 round), 두 작업기에서 동시에:

| | 통과 | 옆걸음 | 돌지 않는 옆걸음 | 도는 중 옆 밀림 | 비뚤게 구역에 걸친 시간 | 뒤집힘 | 시간 합 |
|---|---|---|---|---|---|---|---|
| 기준 | 8/8 | 16.5 m (11.5 %) | 4.1 m | 12.4 m | 13.7 s | 34 | 726 s |
| MPPI 안 | 7/8 | 8.1 m (5.4 %) | 2.4 m | 5.7 m | 22.5 s | 57 | 808 s |
| 발치 안 | 8/8 | 9.7 m (6.7 %) | 0.3 m | 9.3 m | 0.0 s | 10 | 720 s |
| 둘 다(r25) | 8/8 | 4.3 m (2.8 %) | 0.3 m | 4.1 m | 0.0 s | 22 | 793 s |

  - "비뚤게 구역에 걸친 시간": 몸(평가기 probe)이 flight 구역 안에 있고 몸 방향이 축과 10° 넘게 어긋난 시간. 17.20에서 평가기가 세지 못한다고 적은 경사로 발치 문제를 직접 잰 값이다. 기준은 경사로 4과제에서 2.6~4.4 s(깊이 9~21 cm), MPPI 안은 4.0~6.9 s(19~32 cm)로 늘었고, 발치 안은 0이다.
  - MPPI 안의 FAIL 1건은 open12 round FP_MEM 0.29 m²(기준 0.25)다. 이 환경의 FP_MEM은 같은 설정에서도 0.05~0.39로 흔들린다(r14 0.25, r15 0.39, r19 0.13). 옆걸음과의 관계는 확인하지 않았다.
  - 둘 다(r25)의 rand24reg side는 122 s(다른 설정 65~79 s): 출발 직후 꼭대기에서 180° 도는 중 route planner가 `approach_blocked`를 내 fallback 경로로 평지를 약 50 s 돌았다. 이 과제의 이전 6회(r16~r24)에는 없었다. 원인 미확인. 이 과제를 빼면 시간 합은 기준 657, 발치 안 655, 둘 다 671, MPPI 안 729 s다.
  - 정지("all 2000 trajectories collide")는 네 설정 16건 모두 `terrain_grid_node`의 "terrain map stamp 1.0 s old → fail-safe" 직후 1.5 s 안이었다(16과제 기준 주행에서는 10건 중 8건). 그 구간의 point cloud 융합률이 약 10 Hz에서 1~8 Hz로 떨어져 있었다. 12-15 오전에 "몸 밑 lethal 11~13칸이 0.5~1 s 나타났다 사라짐"으로 적은 것이 이것이다. MPPI나 costmap 잡음이 아니라 지도 입력 정체다. 하니스 부하 탓인지는 확인하지 않았다.
- 해석: 발치 안은 "돌지 않고 옆으로 걷기"를 없애고(4.1 → 0.3 m) 뒤집힘과 시간도 줄인다. 남는 9.3 m는 회전 명령 중에 몸이 옆으로 밀리는 것으로, MPPI가 제자리 회전 대신 호를 그리며 도는 성향이다. `vy_max` 0.3은 그것을 줄이지만(12.4 → 5.7 m) 발치에서는 느린 옆걸음이 남아 걸치는 시간이 늘고 뒤집힘이 늘었다.
- 그림: `docs/img/sideways_mppi_vs_foot_2026-12-15.png`.
- 확인하지 않은 것: 나머지 8과제, 반복 주행, 발치 앞 1.2 m 안에 벽이 있는 좁은 계단참(띠는 비용 89라 지나갈 수는 있다), 꼭대기 쪽(띠 연장 없음, exit hold에 의존), 실제 지도·실기. NAVI의 `vy_max`는 바꾸지 않았다. `flight_skirt_foot` 기본값은 같은 날 소유자 지시로 1.2가 됐다(17.22).

### 17.22 `flight_skirt_foot` 기본 1.2와 새 랜덤 지형 시험 (2026-12-15)

소유자 지시 "1.2로 바꾸고 random한 지형들 생성해서 테스트". 기본값을 `terrain_global_node`·`haechi.launch.py`·`haechi_nav.launch.py` 세 곳에서 0.5 → 1.2로 바꿨다(`stairs_raster.flight_skirt` 함수의 기본 인자 0.5는 그대로; 노드가 항상 값을 넘긴다). 단위 시험 134개 통과.

- 지형: `terrain_random.py --gen 2`에 변형을 지정해 새로 만든 12개. 계단 `fts201`~`fts206`(시드 201~206, 3~7단, 높이 0.42~0.98 m, 폭 1.2~1.8 m, 옆벽 1개, 궤적 등록 2개), 경사로 `ftr207`~`ftr212`(시드 207~212, 10.5~17.9°, 높이 0.43~0.88 m, 폭 1.2~2.0 m). 문턱(sill) 9개, 테라스 4개, 틈 3개. 변형을 지정했으므로 같은 시드의 `g2r<seed>`(auto)와는 다른 지형이다.
- 과제: 각 지형의 round와 side(있는 곳만) = 21과제, 각 1회. 설정은 17.21과 같다(`drop_guard:=true flight_skirt:=0.6 speed_limit:=true`, 런치 기본 1.2; 로그 "1.20 m past the foot" 확인). 작업기 3개(DDS 141~143)를 동시에 돌렸고 부하 평균은 28~33(24코어)이었다.
- 결과: 통과 19/21, 도착 19/21, 낙하 0. 옆걸음 40.5 m / 494.6 m(8.2 %), 그중 flight 1 m 안 2.8 m, 회전 명령 없이 옆으로 걸은 거리 3.0 m. 비뚤게(10° 넘게) flight 구역에 걸친 시간은 21과제 합 3.1 s(ftr210 side 한 건: 경사로를 내려오던 중 route planner가 `no_room`으로 평면 경로로 바꾼 7 s 동안 발치 위 0.2~0.6 m에서 14~34° 돌았다). 정지 17회(39 s) 중 10회는 지도 입력 정체 fail-safe 직후였고(17.21), 나머지 7회는 fts201 side의 계단 꼭대기 진입 한 곳이다.
- 실패 2건, 둘 다 0.5로 다시 돌려도 같은 모습으로 실패했다(이 값과 무관):
  - `ftr207` side(경사로 17°): 꼭대기 출발. 목표 층을 모르는 첫 8 s의 평면 경로(플랫폼 옆 가장자리 너머 목표로 직선)를 따라 86° 돌았고, 게이트 경로로 바뀐 뒤에는 머리(head)에서 1.03 m, 축과 −74~−98°인 자세에서 회전 명령의 부호가 2 s 안팎으로 번갈아 나오며 100 s 넘게 제자리였다("Failed to make progress" 9회). 왜 한쪽으로 돌지 못하는지는 확인하지 않았다(축과 90°가 entry guard의 두 정렬 방향 사이라는 점은 내 추정).
  - `fts202` round(계단 7단 0.91 m): 바닥 출발, 목표 top은 계단 축에서 옆으로 1.2 m. route planner 결정이 끝까지 `fallback(goal_level_unknown)` 하나였다. 평면 경로가 띠 바깥(l = 1.5 m)으로 계단 옆을 지나 플랫폼 벽을 향했고 flight를 지나지 않아 gated로 바뀌지 않았다. 로봇은 벽 앞에서 250 s 동안 ±0.2 m/s로 앞뒤로만 움직였다. 하니스의 2D 지도가 비어 있어 전역 경로가 플랫폼 벽을 모르는 조건이다(`guard_matrix.sh`의 GUARD_FOOT 설명과 같은 종류).
- 0.5 비교(실패 2 + 불안했던 3과제, 같은 조건 각 1회): 통과 1.2는 3/5, 0.5는 2/5(`fts201` side는 0.5에서 계단 꼭대기 진입에서 끝내 내려가지 못함). flight 1 m 안 옆걸음 2.0 대 4.5 m, 비뚤게 걸친 시간 3.1 대 6.1 s. `ftr208` side는 1.2 주행이 꼭대기에서 오래 머뭇거려 161 s(0.5는 83 s)였다. 꼭대기 쪽 정체는 두 값 모두에서 나오고 1회 주행으로는 차이를 말할 수 없다.
- 시험 설비: 시뮬레이터 3개를 한 GPU에서 동시에 띄우면 시작 중 `[Fatal] [omni.rtx] Out of resource descriptors!`로 멈추는 일이 1회 있었다(guard_run.sh가 400 s 기다린 뒤 재시도). 3개 동시 실행의 처리량은 2개 때의 약 1.3배였다.
- 그림: `docs/img/skirt_foot_1p2_vs_0p5_pairs_2026-12-15.png`, `skirt_foot_1p2_random_summary_2026-12-15.png`, `skirt_foot_1p2_random_topviews_2026-12-15.png`.
- 남은 것: 꼭대기에서의 회전 정체(ftr207·ftr208·fts201 side)와 목표 층을 모를 때의 평면 경로(fts202 round)는 이번에 고치지 않았다. 두 실패의 원인은 17.23에서 확인했다. 나머지 16과제의 0.5 비교, 반복 주행, 실제 지도·실기는 하지 않았다.

### 17.23 17.22 실패 2건의 원인 (2026-12-15)

소유자 질문: "fts202는 경로생성 문제 아닌가? 벽에 막혀 있으면 보통 돌아가잖아. mapping을 하고 주행한 거 맞아?", "꼭대기 회전 정체는 문제점 파악해서 알려줘". 코드와 설정은 바꾸지 않았다. 확인 주행 2회는 그 주행에만 적용되는 하니스 옵션으로 했다.

1. **fts202 round — 전역 경로가 벽을 뚫는다. 매핑 없이 달린 조건에서 생긴다.**
   - 하니스는 매핑을 하지 않는다. 2D 지도는 전부 빈 땅(`empty_map_5cm.yaml`)이고 /scan도 없다(`guard_run.sh` 머리말). 주어지는 것은 계단·경사로 등록(stairs.json)뿐이다.
   - 전역 격자에서 플랫폼 벽은 가까이서 본 부분만 3칸 안팎의 얇은 선으로 들어가고 값은 `lethal_as` 99(costmap 251)다. 설계상 "넘을 수 있는 높은 비용"이다(벽 254는 /map, /scan, 확정된 낙차만). 실패 주행 110 s 시점의 전역 경로 최대 비용은 249였고 253 이상인 점은 0개였다. NavFn에는 벽을 돌아가는 것보다 뚫는 것이 싸다.
   - 플랫폼 위는 한 번도 보지 못해 목표 층이 끝까지 미상(`goal_level_unknown`)이었다. 평면 경로가 계단 구역을 길이 방향으로 지나지 않아(목표가 계단 축에서 옆으로 1.15 m, 띠 바깥으로 지나감) gated로도 바뀌지 않았다. 통과한 다른 round 과제는 같은 조건에서 평면 경로가 계단 구역을 지나 gated가 됐다.
   - 확인(vscan, 1회): 같은 과제를 `GUARD_SCAN=1 GUARD_SCAN_HMIN=-0.60`으로. /scan이 본 벽은 254가 됐고 3목표 모두 도착, PASS(321 s, 낙하 0). 다만 위층 도착까지 219 s가 걸렸다. 60~190 s를 플랫폼 아래쪽 벽 앞에서 보냈다: 93 s에 목표 층을 알아 `route g0:up`을 냈으나 곧 `no_room`으로 100 s 동안 평면 경로로 돌아갔고, 194 s에 계단 경로를 다시 찾았다. `no_room`이 길었던 이유는 확인하지 않았다. /scan 벽은 시야에서 벗어나면 지워진다(212 s 시점에 아래쪽 벽이 사라짐).
   - 하지 않은 것: 매핑으로 만든 2D 지도(벽이 처음부터 254)를 준 주행. 하니스에 그런 지도가 없다.
2. **ftr207 side — 제자리 회전 명령이 실행되지 않는다(확인됨).**
   - 정체 구간(약 100 s) 동안 /cmd_vel의 회전 명령 합계는 907°, 실제로 돈 각도 합계는 152°(17 %)였다. 한 방향 명령이 15 s 이어진 구간(+0.20 rad/s)에도 yaw는 0.1°/s로 그대로였다. 명령 방향은 10 s 진행 실패("Failed to make progress" 9회) 뒤 재시작마다 바뀌었다.
   - 시뮬 로봇(d1maxpro 배포 정책)의 응답, 평지 1.5 s 창, 주행 51회(f12·f05·r23~r25):

     | 명령 회전 속도 | 제자리(이동 명령 < 0.05 m/s) | 0.18 m/s 이상으로 걸으며 |
     |---|---|---|
     | 0.20 rad/s | 1 % 실행 (n=35) | 82 % (n=110) |
     | 0.25 rad/s | 4 % (n=16) | 79 % (n=43) |
     | 0.33 rad/s | 33 % (n=69) | 79 % (n=157) |

     17.16-4의 "제자리 |wz| < 0.2 rad/s에 움직이지 않음"보다 범위가 넓다. 명령 하한 0.2 rad/s(17.20)는 이 구간 안이다.
   - 회전 명령이 0.33 rad/s를 넘지 못하는 이유: `terrain_speed_limit`의 0.25 m/s(drop_ahead)가 걸리면 MPPI `applySpeedLimit()`이 wz 상한도 같은 비율로 줄인다(0.8 × 0.25/0.6 = 0.33; flight 0.30이면 0.40). 꼭대기에서는 낙차가 1.5 m 안이라 늘 0.25다.
   - 그 자리에서는 병진으로 풀 수도 없다. 몸이 축과 약 90°라 앞은 플랫폼 옆 낙차이고, 머리에서 1.03 m라 축 방향으로 다가가면 entry guard 상자(0.98 m)에 비뚤게 들어간다.
   - 확인(vyaw, 1회): 같은 과제에서 smoother `floor_velocity`만 `[0.2, 0.2]` → `[0.2, 0.4]`(`GUARD_NAV_SED`, 파일 수정 없음). 79 s에 도착, PASS. 회전 구간에서 실제 회전이 명령의 약 80 %를 따라갔다. 기준은 같은 과제 2회(f12, f05) 모두 미도착.
3. **ftr208 side의 꼭대기 85 s는 다른 모습이다(원인 미확인).** 축과 57~60°인 자세로 서서 회전 명령 없이(wz 0.00) ±0.2 m/s 앞뒤 명령만 나왔다(뒤집힘 39회). 진행 실패·충돌 로그는 없다. PathAngleCritic의 `max_angle_to_furthest` 1.0 rad(57°) 경계에 걸린 자세라는 점은 추정이다.
- 그림: `docs/img/top_turn_stall_cause_2026-12-15.png`, `docs/img/fts202_wall_route_2026-12-15.png`.

### 17.24 회전 하한 0.4와 매핑한 지도 위 21과제 (2026-12-15)

소유자 지시: "0.4로 올리고 21과제 다시 돌려봐. 그리고 모든 실험은 NAVI + elevation기반의 맵핑 이후에 해당 지도 위에서 navigation을 하는 것을 전제로 하는거야." 이후의 실험은 이 순서(매핑 → 그 지도로 주행)를 기본으로 한다. 이 저장소의 코드는 바꾸지 않았다.

- **변경 (navi_nav2, 미커밋):** `nav2_params_elevation.yaml`의 smoother `floor_velocity: [0.2, 0.2]` → `[0.2, 0.4]`(회전 하한만). 이번 21과제에서 제자리 회전 명령 0.40 rad/s의 실행 비율은 46 %였다(1.5 s 창 17개; 17.23의 0.20 → 1 %, 0.33 → 33 %에 이어지는 값).
- **매핑 절차 (하니스 새 도구, `~/data/haechi_sim/scripts`):**
  1. `guard_route.py`: 이전 주행의 실제 궤적에서 매핑 주행 경로(0.15 m 간격)를 만든다.
  2. `guard_mapping.sh <env> <domain> <route>`: 시뮬레이터(`--publish_tf=off`) → NAVI 매핑 런치(`nx_indoor_mapping.launch.py`, `MAP_FOLDER=<env>_isaac/maps`) → `haechi.launch.py prior_record:=true stairs_record:=true` → 경로 추종(0.5 m/s, 계단·경사로 구역 0.3 m/s) → SLAM 저장 → elevation 종료(prior, map_terrain, stairs_fit → `map_stairs.yaml`) → SLAM 좌표와 실제 좌표의 차이 계산.
  3. `guard_map_truth.py <env>`: 2D 지도·지형 prior·등록을 SLAM 좌표에서 시뮬레이터 실제 좌표로 옮겨 `<env>_isaac/out/mapped/`에 둔다(하니스는 위치를 실제값으로 주기 때문).
  4. 주행: `GUARD_MAP=mapped/map_terrain.yaml`, elevation 인자에 `stairs_map:=<env>_isaac/out/mapped/map_stairs.yaml`. 등록은 생성기의 것이 아니라 매핑이 만든 것을 쓴다(12개 지형 모두).
- **NAVI에서 확인한 것 (읽기만, 수정 없음):**
  - `mode_orchestrator.py`는 시작할 때와 강제 종료 때 `pkill -f navi_indoor_mapping`류를 기기 전체에 건다. orchestrator를 여러 개 띄우면 서로의 SLAM을 죽인다(4개 동시 실행에서 ATE 2.95 m, TF 없음 발생). 그래서 매핑 런치를 직접 띄운다.
  - PGO와 `octomap_rebuilder`는 `MAP_FOLDER`와 무관하게 `~/map_folder/<map>/<sub>`에 쓴다. laserMapping은 `MAP_FOLDER`에서 PGO 지도를 120 s 기다린다. 매핑 동안만 `~/map_folder/<env>` 심볼릭 링크를 걸어 한 곳으로 맞췄다.
  - `ws_draco_bridge`는 포트 8765 고정(`use_map_stream:=false`로 끔). 스크립트의 백그라운드 작업으로 띄운 `ros2 launch`는 pid로 보낸 SIGINT에 반응하지 않아 프로세스 그룹에 보내야 한다.
  - `octomap_rebuilder`가 저장 때 1회 중단됐다(octomap `createNodeChild` assertion, 종료 코드 −6, `map.pgm` 없음; fts206, 다시 매핑해 해결).
- **매핑 결과 (12개 지형, SLAM 위치 오차 0.03~0.18 m):**

  | 지형 | 실제 | 매핑이 등록한 것 | 발치 오차 |
  |---|---|---|---|
  | fts205 | 계단 5단 0.63 m | **경사로 22.6°** (계단으로 판정되지 않음: 평면 rms 0.028 < 기준 0.029) | 0.15 m |
  | fts201 | 계단 7단 0.98 m | **계단 6단** 0.98 m (한 단 적음) | 0.12 m |
  | ftr209 | 경사로 12.0° 0.87 m | **2개로 등록** (0.59 m 부분 + 0.87 m). 다시 매핑했을 때는 0.68 m 1개(부분) | 0.22 / 0.02 m |
  | fts202·203·204·206 | 계단 7·3·3·3단 | 단 수·높이 일치 | 0.04~0.13 m |
  | ftr207·208·210·211·212 | 경사로 10.5~17.9° | 각도 ±0.1°, 높이 ±0.01 m | 0.04~0.16 m |

  2D 지도에는 매핑 주행이 땅에서 본 면에만 단의 벽이 들어간다. 단 위에서만 본 가장자리에는 벽이 없고, 땅에서 본 면도 벽 칸이 띄엄띄엄이며 그 사이는 지형 prior 비용(89 이하)이다.
- **주행 결과 (라벨 `m04`: 매핑 지도 + 회전 하한 0.4, 21과제 각 1회, 작업기 4개 DDS 141~144):** 통과 21/21, 도착 21/21, 낙하 0. 앞 조건(`f12`: 빈 지도 + 0.2)은 19/21.

  | | 매핑 지도 + 0.4 | 빈 지도 + 0.2 |
  |---|---|---|
  | 옆걸음 | 37.1 m / 491.9 m (7.5 %) | 40.5 m / 494.6 m (8.2 %) |
  | flight 1 m 안 옆걸음 | 1.8 m | 2.8 m |
  | 비뚤게 구역에 걸친 시간 | 0.0 s | 3.1 s |
  | 정지 | 11회 | 17회 |
  | 뒤집힘 | 99회 | 295회 |
  | 제자리 회전 명령 중 실행 안 된 시간 | 4 s / 29 s | 90 s / 107 s |
  | 총 주행 시간 | 2233 s | 2697 s |

  앞 조건의 실패 2건: `ftr207` side 84 s에 도착(전에는 미도착), `fts202` round 130 s에 3/3(전에는 0/3). `ftr212` side 130 → 54 s, `ftr208` side 161 → 61 s. 두 조건은 지도와 회전 하한이 함께 바뀌었으므로 어느 쪽의 효과인지는 과제별로만 말할 수 있다(회전 정체가 풀린 것은 하한, 벽을 뚫던 경로가 없어진 것은 지도).
- **평가기 변경 (`guard_eval.py`):** `fp_mem_m2`(마지막 전역 격자의 100 중 실제 모서리에서 0.7 m 넘게 떨어진 면적)가 /map의 SLAM 벽까지 세어 21건 모두 `FAIL [FP_MEM 4.7~8.9 m²]`로 나왔다. 그 면적은 전부 /map 벽이었다(벽을 빼면 21건 모두 0.00). 주행에 쓴 지도(`nav2.log`의 map_io 줄)의 벽 칸과 그 8이웃은 세지 않게 고쳤고, 뺀 면적은 `fp_map_wall_m2`로 남긴다. 빈 지도 주행의 판정은 그대로다. 하니스 단위 시험 20개 통과.
- **느린 주행과 그 원인 (`ftr209` round 294 s, 단 위 목표까지 202 s; 빈 지도에서는 31 s). 2026-12-16 정정: 아래가 맞고, 12-15에 적었던 "근본 원인은 출발 때 목표 층을 모르는 것"은 틀렸다.**
  - 소유자 질문(12-16): "왜 옆면으로 돌아가? 전체 mapping을 했으면 당연히 경로계획이 잘 되겠지. 전체 지도를 수집한 게 맞아?" → 아니다. 21과제에 쓴 지도는 일부만 수집한 것이다. 매핑 경로를 이전 과제 주행의 궤적(출발 → 올라감 → 단 위 → 내려옴 → 아래 목표)으로 만들었고 단 둘레를 돌지 않았다.
  - 측정(단 윤곽 0.3 m 안에 지도 벽이 있는 비율): 12개 지형의 4면 평균이 32~73 %이고, 12개 모두에 3 m가 넘는 빈 구간이 있다(테라스가 붙어 원래 벽이 없는 면도 포함한 수치). `ftr209`는 서 8 %, 남 8 %, 동 26 %, 북 85 %(평균 32 %)다.
  - 벽이 없으면 생기는 일: 출발 때는 목표 층을 모르므로(층 지도는 주행 중 본 높이만 담는다, 17.6.1) 평면 NavFn 경로를 쓰고, 그 경로가 flight 구역을 지나야 gated가 된다. 벽 없는 면이 있으면 평면 경로가 그 면을 가로질러 목표로 가고, 로봇은 그 앞에서 맴돈다(땅에서는 단 위가 보이지 않아 층도 계속 모른다). 벽이 닫혀 있으면 평면 경로는 경사로를 지날 수밖에 없다.
  - 단을 한 바퀴 도는 경로를 더해 다시 매핑(`ftr207`, `ftr209`)하면 NAVI의 2D 지도(`map.pgm`)에는 4면 벽이 90~100 % 들어간다. 그런데 주행에 주는 지도까지 두 단계에서 벽이 빠졌다:
    1. **elevation 병합(`merge_terrain_map`)의 speckle 규칙**("20칸 이하 덩어리이고 prior ≤ 60이면 2D 투영 잡음으로 보고 지운다")이 단 옆면의 벽을 지운다. 옆면은 NAVI 지도에서 1~2칸 두께의 끊긴 선이라 20칸 이하 덩어리가 많다. `ftr209`에서 408칸이 지워져 서쪽 면이 100 % → 79 %(구멍 1.0 m)가 됐다. 이 단계는 실기에서도 같다.
    2. 하니스의 좌표 변환(`guard_map_truth.py`, 내가 만든 것)이 벽 칸의 6~7 %를 더 잃었다(79 % → 70 %, 구멍 1.5 m). 원본 벽 칸의 중심이 떨어지는 칸도 벽으로 찍도록 고쳤다(12-16). 이미 만든 `mapped/`는 그대로다.
  - 확인(`ftr209` round, 각 1회, 그림 `docs/img/mapped_ftr209_wall_coverage_2026-12-16.png`):

    | 지도 | 단 둘레 벽 / 가장 긴 구멍 | 결과 |
    |---|---|---|
    | 21과제에 쓴 지도 `mapped` | 31 % / 4.9 m | 통과, 단 위까지 202 s |
    | 한 바퀴 매핑, 병합 그대로, 변환 손실 포함 `mapped_loop` (m04L) | 86 % / 1.5 m | 실패(서쪽 면 앞에서 300 s) |
    | 한 바퀴 매핑, 병합 그대로, 변환 고침 `mapped_loopA` (m04A) | 91 % / 1.0 m | 실패(같은 자리, 결정은 끝까지 `fallback(goal_level_unknown)` 1개) |
    | 한 바퀴 매핑, speckle 규칙 끔, 변환 고침 `mapped_loopB` (m04B) | 98 % / 0.2 m | 첫 결정이 `fallback_gated g0:up`, 단 위까지 32 s. 내려오는 길은 실패(ABORTED) |

    `ftr207` round는 한 바퀴 매핑(변환 손실 포함)만으로 74 → 27 s가 됐다(빈 지도 29 s).
  - m04B의 내려오는 길 실패는 벽과 다른 문제다. 그 매핑에서 경사로가 0.68 m까지만 등록됐다(실제 0.87 m, lane 끝이 단 가장자리에서 약 0.9 m 모자람). 꼭대기에서 `start_level_unknown`·`no_room`·`approach_blocked`가 번갈아 나오다 Nav2가 목표를 중단했다. 12° 경사로의 등록은 매핑 2회에서 2개(0.59 + 0.87 m), 1개(0.68 m)로 달랐다.
  - speckle 규칙을 끄는 것이 해법은 아니다. 끄면 출발점 주변 빈 바닥에 작은 벽 덩어리(투영 잡음)가 남는다(그림 ③). 낙차 면의 벽은 남기고 바닥 잡음만 지우도록 규칙을 고쳐야 한다. 12-15에는 고치지 않았고, 12-16에 고쳤다(17.25).
- **이 시험이 다루지 않는 것:** 위치는 시뮬레이터 실제값(NAVI 위치추정 없음), /scan 없음, 과제당 1회, 지도는 실제 좌표로 옮긴 것. **21과제의 지도는 단 둘레를 다 담지 않은 부분 지도다.** 재매핑 확인은 지형 2개다. 12개 지형을 단 둘레까지 다시 매핑해 돌린 결과는 17.25에 있다.
- 그림: `docs/img/mapped_floor04_vs_empty_2026-12-15.png`, `mapped_maps_12_2026-12-15.png`, `mapped_floor04_topviews_2026-12-15.png`, `mapped_ftr209_unseen_face_2026-12-15.png`, `mapped_ftr209_loop_fail_2026-12-15.png`, `mapped_ftr209_wall_coverage_2026-12-16.png`.

### 17.25 병합의 잡음 제거 규칙 수정, 단 둘레까지 다시 매핑한 21과제 (2026-12-16)

소유자 지시: "응 고치고 전체 매핑해서 21과제 다시 돌려봐". 17.24에서 남긴 두 가지(병합의 speckle 규칙, 부분 지도)를 고치고 같은 21과제를 다시 돌렸다. 모든 변경은 미커밋이다.

- **규칙 변경 (`haechi_terrain/terrain_map.py` `merge_terrain_map`):** speckle 규칙("20칸 이하 덩어리이고 prior ≤ 60이면 2D 투영 잡음으로 보고 지운다")에 예외를 넣었다. 지울 덩어리가 **길이 2.0 m 이상인 not-drivable 띠**(prior > 60인 칸의 8-연결 덩어리, 길이 = 외접 상자의 대각선)에서 0.15 m 안에 닿으면 그 덩어리 전체를 벽으로 남긴다.
  - 근거: 낙차 면에서 NAVI 벽은 1~2칸 두께의 끊긴 선이고 바로 옆에 지형 prior의 낙차 띠가 길게 있다. 바닥의 투영 잡음 옆에는 그런 띠가 없다. 실제 지형과 대조한 측정(`ftr209`, `ftr207` 한 바퀴 매핑): 이전 규칙이 지운 낙차 면 칸의 86~92 %는 0.15 m 안에 not-drivable 땅이 있고, 그 밖에서 지운 칸은 7~12 %만 그렇다. 고친 규칙에서 낙차 면에서 지워지는 칸은 111 → 9, 56 → 8이다.
  - 길이 조건을 둔 이유: "0.15 m 안에 not-drivable 칸이 하나라도 있으면"으로 하면 실기 지도 2개(`ds1027_1f_v211/1f`, `ds1020/real`)에서 이전 규칙이 지우던 칸의 46~60 %가 벽으로 되살아났다. 2.0 m 이상 띠로 좁히면 35 %(619칸), 28 %(444칸)이다. 시뮬의 낙차 면 복원은 같았다.
  - 높이 단차로 가르는 방법은 쓸 수 없었다. 매핑이 남기는 `terrain_prior.npz`의 `elevation`은 시뮬·실기 폴더 모두 전부 NaN이다(높이는 저장되지 않는다).
  - 설정: `config/setups/haechi/stairs.yaml` `terrain_map_merge.speckle_edge_r: 0.15`, `speckle_edge_len: 2.0`. `speckle_edge_r: 0`이면 예외가 꺼져 이전 규칙과 같다. 통계 `speckle_dropped`, `speckle_kept_edge`와 로그 한 줄이 늘었다.
  - 시험: `tests/test_terrain_map_merge.py` 7개(긴 띠 옆 작은 덩어리는 남음, 바닥 잡음과 0.20 m 떨어진 덩어리는 지워짐, 큰 덩어리 유지, `speckle_edge_r=0`은 이전 규칙, 덩어리 전체 유지, 0.5 m 조각은 띠가 아님, 기본값은 설정에서). 전체 129개 통과(3개 건너뜀).
  - **실기 영향은 검증하지 않았다.** 실기 지도에서 되살아나는 619칸·444칸이 실제 낙차·벽 옆의 벽인지 prior 띠 옆의 잡음인지 가려 보지 않았다. 잡음이면 통로가 좁아진다.
- **단 둘레 매핑 (하니스):** `guard_route_loop.py`가 과제 경로 뒤에 단·테라스·오르는 길 전체의 볼록 껍질에서 1.7 m 밖을 도는 닫힌 경로(29~40 m)를 붙인다. 12개 지형을 작업기 4개(DDS 141~144)로 14분에 매핑했다(지형당 약 3.7분). `ftr207`은 NAVI의 지도 저장이 1회 실패해(`map.pgm` 없음, 17.24의 octomap 중단과 같은 증상) 다시 매핑했다. 결과는 `<env>_isaac/out/mapped_full/`이고 좌표 변환은 벽 칸을 잃지 않게 고친 `guard_map_truth.py`를 썼다.
- **지도 결과 (낙차 면 = 단의 4면 중 실제로 0.3 m 넘게 떨어지는 구간, 그 0.3 m 안에 지도 벽이 있는 비율):**

  | 지형 (단 높이) | 부분 지도 → 전체 지도 | 가장 긴 구멍 | NAVI 원본 지도 | 병합이 지운 / 예외로 남긴 칸 | 등록 |
  |---|---|---|---|---|---|
  | fts204 (0.42 m) | 55 → **67 %** | 4.0 m | 78 % | 508 / 118 | **계단 4단** (실제 3단), 높이 일치 |
  | ftr212 (0.49 m) | 62 → **66 %** | 1.9 m | 72 % | 487 / 51 | 일치 |
  | ftr211 (0.43 m) | 67 → **68 %** | 3.7 m | 69 % | 657 / 42 | 일치 |
  | ftr208 (0.88 m) | 73 → 78 % | 2.7 m | 78 % | 754 / 66 | 일치 |
  | ftr210 (0.66 m) | 53 → 83 % | 1.7 m | 83 % | 896 / 101 | 일치 |
  | fts203 (0.51 m) | 70 → 88 % | 0.6 m | 89 % | 847 / 54 | 일치 |
  | fts202 (0.91 m) | 59 → 90 % | 1.4 m | 90 % | 307 / 61 | **계단 6단** (실제 7단), 높이 일치 |
  | ftr207 (0.79 m) | 51 → 92 % | 0.6 m | 92 % | 138 / 56 | 일치 |
  | fts206 (0.51 m) | 60 → 95 % | 0.5 m | 96 % | 987 / 61 | 일치 |
  | fts205 (0.63 m) | 67 → 96 % | 0.3 m | 96 % | 571 / 68 | **계단 4단** (실제 5단). 12-15에는 경사로로 등록됐었다 |
  | ftr209 (0.87 m) | 30 → 96 % | 0.4 m | 96 % | 385 / 154 | 경사로 1개 0.88 m (실제 0.87 m). 12-15에는 2개 또는 0.68 m였다 |
  | fts201 (0.98 m) | 82 → 97 % | 0.6 m | 97 % | 424 / 81 | 계단 7단 일치 (12-15에는 6단) |

  - 남은 구멍의 대부분은 NAVI 원본 지도에 벽이 없는 곳이다. 낮은 단(0.42~0.49 m) 3개 지형은 원본이 69~78 %다.
  - 병합이 원본보다 더 잃은 곳은 `fts204`(78 → 67 %)와 `ftr212`(72 → 66 %)다. 낮은 단은 prior 띠가 2 m보다 짧게 끊겨 예외에 걸리지 않는다(`fts204`에서 지워진 면 칸의 94 %는 0.15 m 안에 not-drivable 칸이 있으나 2 m 이상 띠 옆은 74 %).
  - SLAM 위치 오차 0.04~0.10 m, 발치 오차 0.03~0.13 m. 계단 단 수가 실제와 다른 지형이 3개다(높이는 맞다).
- **주행 결과 (라벨 `m05`: 전체 지도 + 고친 규칙 + 회전 하한 0.4, 21과제 각 1회):** 통과 **19/21**, 도착 19/21, 낙하 0. 부분 지도(`m04`)는 21/21이었다.

  | | 전체 지도 `m05` | 부분 지도 `m04` | 두 실패를 뺀 19과제: `m05` / `m04` |
  |---|---|---|---|
  | 옆걸음 | 34.1 m / 466.0 m (7.3 %) | 37.1 m / 491.9 m (7.5 %) | 28.8 m (7.1 %) / 31.7 m (7.1 %) |
  | 정지 | 15회 | 11회 | 9 / 8회 |
  | 뒤집힘 | 175회 | 99회 | 57 / 89회 |
  | 제자리 회전 명령 중 실행 안 된 시간 | 6 s / 34 s | 4 s / 29 s | 5 / 4 s |
  | 총 주행 시간 | 2200 s | 2233 s | 1818 / 2014 s |

  - 고친 것이 듣는 과제: `ftr209` round 294 → 124 s(단 위 목표까지 벽시계 244 → 39 s, 첫 결정이 `fallback_gated g0:up`), `ftr207` round 158 → 113 s. 빈 지도 때(128 s, 124 s)와 같은 수준이다.
  - **실패 1, `fts202` round (terrace·below 미도착, 261 s):** 둘레 매핑 뒤 NAVI 2D 지도가 단과 테라스 사이의 0.14 m 턱을 벽으로 찍었다(턱 자리의 벽 비율: 부분 지도 4 % → 전체 지도 100 %). 그 80칸은 단의 면 벽과 이어진 219칸 덩어리라 speckle 대상이 아니고, 그 자리의 prior는 0(주행 가능)이다. 새 예외와는 무관하다(같은 매핑을 이전 규칙으로 병합해도 100 %). 테라스가 지도에서 4면이 닫혀, 로봇은 계단으로 내려가 테라스의 바깥 면(0.77 m) 앞에서 300 s까지 맴돌았다(올라타지 않음).
    - 두 매핑 모두 테라스에 올라갔다 왔다. 지나간 자리에는 벽 칸이 없지만(그림 ②) 평면 경로는 그 틈으로 통하지 않았다(결정 `same_level_blocked`).
    - 다른 테라스 지형 3개(턱 0.08~0.12 m)에서도 NAVI 원본에는 턱 자리에 벽이 56~84 % 찍혔다. 다만 8~17칸의 작은 덩어리라 speckle 규칙이 지워 주행 지도에는 0~3 %만 남았다(3개 모두 통과).
    - 검토하고 버린 대안, "prior가 주행 가능으로 본 땅 위의 SLAM 벽은 덩어리 크기와 무관하게 지운다": 12개 지형에서 569칸을 지우는데 그중 188칸(33 %)이 실제 낙차·벽(실제 높이차 0.20 m 초과)이다(낮은 턱 258칸, 평지 123칸). 방금 살린 낙차 면 벽을 다시 지운다. 실기 지도 2개에서는 527칸, 146칸이 해당한다.
    - 고치지 않았다. 원인은 NAVI 2D 지도가 낮은 턱을 벽으로 찍는 것이고, elevation 병합에서 안전하게 가를 근거(높이)가 지금은 없다.
  - **실패 2, `ftr209` side (단 위 출발 → 단 옆 바닥, 120 s 미도착):** 경사로 머리에서 몸이 오르는 방향을 본 채(내려가는 방향과 176° 어긋남) 2 s마다 전진 0.2 / 후진 0.2 m/s를 되풀이했다. 경로 결정이 `route g0:down`(구역 밖)과 `on_flight g0:up,g0:down`(구역 안: 먼저 위로 나가라)으로 43회 뒤바뀌었다. 같은 과제를 한 번 더 돌리면(`m05r`) 통과한다(98 s, 진입 각 5.7°). 경사로 머리 양옆의 벽은 부분 지도와 같다(0.63 m). 지도가 아니라 Nav2 쪽(뒤로 진입하려는 제어기와 층 경로 계획기의 구역 판정)의 간헐 문제로 본다. 2회 중 1회. 고치지 않았다.
- **이 시험이 다루지 않는 것:** 위치는 시뮬레이터 실제값(NAVI 위치추정 없음), /scan 없음, 과제당 1회(`ftr209` side만 2회), 규칙의 실기 영향.
- 그림: `docs/img/mapped_full_maps_12_2026-12-16.png`(12개 지도), `mapped_full_fts202_step_wall_2026-12-16.png`(실패 1), `mapped_full_ftr209_side_fail_2026-12-16.png`(실패 2), `mapped_full_vs_partial_2026-12-16.png`(과제별 비교), `mapped_full_topviews_2026-12-16.png`(21과제 위에서 본 주행).

### 17.26 매핑 때 높이 기록, 병합이 낮은 턱의 벽을 지움, 21과제 `m07` (2026-12-16)

소유자 지시: "응 고치고 21과제 다시 돌려봐". 17.25에서 남은 것(둘레를 돌면 낮은 턱이 지도에 벽으로 찍힘, 병합이 높이를 쓸 수 없음)을 고쳤다. 모든 변경은 미커밋이다(브랜치 `chang_terrain_drive`).

- **높이가 비어 있던 이유:** `haechi.launch.py`가 터레인 토픽에 `elevation` 층을 `audit:=true`일 때만 넣는다. 매핑(`prior_record:=true`)에서는 층이 없어 recorder가 받는 높이가 전부 NaN이었다.
- **변경 1 (기록):** `prior_record:=true`이면 터레인 토픽에 `elevation` 층을 넣는다. `terrain_prior_recorder.py`가 0.1 m 칸마다 본 높이의 최저·최고를 `terrain_height.npz`(`lo`, `hi`, `x0`, `y0`, `res`)로 저장한 뒤 병합을 부른다. 지형당 78~83 kB.
- **변경 2 (병합, `terrain_map.py` `ground_evidence`):** 칸 둘레 `low_step_r`(0.30 m) 원 안이 **전부 측정됐고** 높이 범위가 `low_step_max`(0.20 m) 미만이면 "평지 또는 낮은 턱"으로 본다. 그 칸의 SLAM 벽은 지운다(`low_step_dropped`). 0.2 m 이상의 측정된 단차와 닿은 작은 덩어리는 speckle 규칙이 지우지 않는다(`speckle_kept_step`).
  - 두 번째 규칙을 넣은 이유: 첫 규칙만 넣은 지도에서 prior 기반 speckle 규칙이 틈(gap) 가장자리의 진짜 벽을 지웠다(11개 지도 1045칸 중 실제 면 288칸. `ftr211` 가까운 쪽 가장자리 벽 97 → 18 %). 그 288칸 중 258칸이 측정된 단차와 닿은 덩어리였고, 진짜 평지 617칸 중에는 21칸뿐이었다. 넣은 뒤 `ftr211` 가장자리는 97 %로 돌아왔다.
  - `terrain_height.npz`가 없는 지도(오늘 이전의 모든 실기 지도)에서는 두 규칙이 꺼져 이전과 같다.
  - 실제 높이와 대조(12개 지도, SLAM 벽 51607칸, 등록 구간 밖): 평지 규칙이 지운 칸은 평지 5844, 낮은 턱 696, **실제 낙차·벽 19**. speckle·지나간 자리 규칙이 지운 칸은 평지 714, 낮은 턱 73, 실제 낙차·벽 32.
- **지도 결과 (`mapped_hs`):** 낙차 면의 벽 비율 fts201 100, fts202 93, fts203 87, fts204 68, fts205 95, fts206 87, ftr207 89, ftr208 89, ftr209 98, ftr210 97, ftr211 94, ftr212 72 %. NAVI 원본 → 병합 → 주행 지도가 1 %p 안에서 같다(남은 구멍은 NAVI 지도에 처음부터 없는 구간). 테라스 턱(0.1~0.2 m)에 찍힌 벽은 fts202 69 → 12 %, fts201 33 → 11 %, ftr211 89 → 16 %. 등록은 12개 모두 단 수·높이가 실제와 일치(SLAM ATE 0.04~0.10 m, 발치 오차 0.015~0.124 m).
- **21과제 `m07` (작업기 4개 동시):** 도착 **21/21**, 낙하 0, 평가기 PASS 18/21, 옆걸음 7.4 %, 정지 12회(29.9 s), 후진 전환 59회, 총 1997 s. `m05`(17.25)는 도착 19, 정지 15회(162 s), 후진 전환 175회, 2200 s. `m05`의 실패 2건(fts202 round, ftr209 side)이 통과했다. 그림 `docs/img/mapped_h_*_2026-12-16.png`.
- **평가기 FAIL 3건(모두 도착, 낙하 없음):** `fts201 round`·`side`, `fts204 round`가 "진입 때 차선 밖". 로봇은 등록된 선을 0.015~0.06 m 안에서 따라갔는데, 등록된 선이 생성기의 선에서 0.07~0.12 m 떨어져 있다(평가기 차선은 생성기 선 ±0.41 m). 14번의 매핑에서 등록 선은 실제 중심에서 −0.13~+0.10 m였다. 등록이 라이다 궤적으로 선을 만들고 라이다가 base_link에서 왼쪽 0.105 m에 있기 때문이다(오를 때 +0.08, 내릴 때 −0.11 m). 실제 계단 옆면까지는 0.26~0.30 m 남았다. **고치지 않았다.**
- **정지는 병렬 부하 때문이다:** 병렬 묶음마다 fail-safe 정지가 있었고(m04 13, m05 15, m07 12회) 그때 융합 점군이 0.7~5 /s로 떨어졌다(평균 5~7 /s). `ftr212 round`를 혼자 돌리면(`s07`) fail-safe 0회, 점군 11.3 /s. 4개 동시일 때 부하 평균은 24코어에서 약 26. 정지를 재는 시험은 시뮬레이터 2개까지만 동시에 돌린다.
- **무효 1건:** `ftr209 round` 첫 시도는 Nav2 map server가 뜨지 않아 로봇이 0.0 m 움직였다(하니스는 lifecycle manager의 "active"만 확인). 폴더를 `invalid_m07_…_no_map_server`로 두고 다시 돌려 통과.
- **실기 주의:** 매핑 중 터레인 토픽에 층이 하나 늘어난다. 두 병합 규칙이 실기 지도에 주는 영향은 검증하지 않았다(시뮬레이터만).

### 17.27 등록 계단·경사로 위의 장애물 (2026-12-16)

소유자 지시(원문): "지금은 계단 중간에 장애물이 있는 경우도 잘 처리 못하는데 그것도 처리 가능하도록 변경해줘". 성공 기준도 같은 지시에서 왔다: 주행만 문제없이(도착, 낙하 없음), 중간에 끊김 없이. 브랜치 `chang_terrain_drive`, 모든 변경은 미커밋이다.

- **왜 못 봤는가 (코드로 확인):** 등록 구간 안의 장애물은 네 군데에서 모두 사라졌다.
  - `terrain_grid_node` `applyStairs`: 계단 prior 칸(값 50 이상)을 높이와 상관없이 `stairs_cost` 8로 덮어썼다.
  - `stairs_scan_filter`: flight 위에서 끝나는 빔과, 로봇이 계단 위에 있는 동안의 모든 빔을 /scan에서 지운다.
  - `terrain_global_node`: 로컬 격자의 8을 그대로 전역 격자에 쓴다. 경로 쪽의 `flight_blocked` 판정은 그 costmap을 읽는다.
  - 층·gate·감속은 등록된 기하만 쓴다.
- **규칙 (`haechi_terrain/flight_obstacles.py`):** live 높이(`/elevation_mapping_node/elevation_map_raw`의 `elevation` 층, 절대 z)에서 등록된 면의 높이를 뺀 값이 허용값을 넘는 칸이 장애물이다.
  - 등록된 면: 계단은 `z_bot + rise × clip(floor((s − s0)/tread) + 1, 0, n)`, 경사로는 `z_bot`에서 `z_top`까지의 직선. flight 밖의 칸은 가장 가까운 flight의 끝 높이를 쓴다.
  - 허용값: 계단 `rise + 0.12 m`, 경사로 `기울기 × 0.15 m + 0.12 m`, 걸은 궤적만으로 등록된 flight `rise + 기울기 × 0.30 m + 0.12 m`. 계단에 한 단 높이를 넣은 이유는 등록된 단 수가 실제와 한 단 어긋나는 일이 있어서다(17.25: `fts204` 4 대 3단, `fts202` 6 대 7단, `fts205` 4 대 5단).
  - flight마다 `live − 모델`의 중앙값(허용값을 넘는 칸 제외, 150칸 이상일 때, ±0.15 m로 제한)을 빼서 SLAM z 오차를 없앤다.
  - 8-이웃 덩어리가 4칸 이상인 것만 남기고 2칸(0.10 m) 넓힌다. 1칸으로 넓혔을 때 몸이 상자를 0.06 m 여유로 지나갔다.
  - 기억: 측정되지 않는 칸은 마지막 감지 뒤 30 s 유지한다(로봇 옆 사각, 계단에서 mapper가 2 s 뒤 잊는 칸). 허용값 안으로 측정된 칸은 그 상태가 로봇 2.5 m 안에서는 2 s, 그 밖에서는 8 s 이어져야 지운다. 시계가 1 s 넘게 뒤로 가면 전부 지운다.
- **지도 반영:** `stairs_prior_publisher`가 표시를 `/terrain/flight_obstacles`(100/0)로 내고, 계단 prior의 그 칸을 30으로 바꾼다. `terrain_grid_node`는 prior 값 20~49를 lethal로(계단 띠에서도 뺀다), `terrain_global_node`는 벽(100, 팽창됨)으로 넣는다. 전역에서 벽으로 넣은 이유는 좁은 flight가 닫힌 것으로 계획되고 몸이 상자에서 떨어져 지나가게 하기 위해서다. 표시가 끝난 칸은 통과 불가 기억으로 남지 않는다.
- **런치:** `stairs_obstacle:=log|true|false`, 기본 `log`(계산·토픽·로그만, 격자는 그대로). 실기 검증 전의 가드와 같은 관례다. 계단 지도가 없으면 꺼진다.
- **시험 지형 (`guard_obstacle_env.py`, 0.40 × 0.40 × 0.50 m 상자, flight 중간):** `fto201` = `fts201`(계단 폭 1.55 m) 한쪽으로 치우친 상자, 옆 여유 1.07 / 0.07 m. `fto202` = `fts202`(계단 폭 1.27 m) 가운데 상자, 양옆 0.435 m(몸 폭 0.56 m: 지날 수 없음). `fto208` = `ftr208`(경사로 폭 1.98 m), 옆 여유 1.24 / 0.34 m. 지도는 원본 지형의 `mapped_hs`(상자가 없을 때 매핑한 지도)다.
- **결과 (과제 `round`, 각 1회, 라벨 `b08` = 규칙 없음, `o10` = `stairs_obstacle:=true body_wall:=true`):**

  | 지형 | `b08` | `o10` |
  |---|---|---|
  | `fto201` (지날 수 있음) | 도착 3/3, 157 s. 몸이 상자와 7.2 s 겹침, 상자에 막혀 14.1 s 제자리 | 도착 3/3, **127 s**. 겹침 0 s, 제자리 0 s, 최소 여유 0.17 m |
  | `fto208` (지날 수 있음) | 도착 2/2, 156 s. 겹침 4.7 s, 제자리 18.9 s | 도착 2/2, **139 s**. 겹침 0 s, 제자리 0 s, 최소 여유 0.13 m |
  | `fto202` (지날 수 없음) | 도착 0/3. 상자를 151.5 s 밀다 ABORTED(198 s) | 도착 0/3. 상자에 가지 않음(최소 1.76 m). 그 뒤는 17.28, 17.29 |

  - 세 규칙을 모두 켠 `o12`(17.29)에서도 `fto201` 도착 3/3(128 s, 최소 여유 0.16 m), `fto208` 도착 2/2(151 s, 0.19 m), 겹침·제자리 0 s다.

  - 두 지형의 평가기 판정 "진입 때 차선 밖"(`fto201` yaw 7.6°)은 상자를 피해 생성기의 차선을 벗어난 것이다. 낙하·옆면 여유 문제는 없었다(`body_edge` 0.20 m).
  - 경로 결정에 `fallback(flight_blocked)`가 1~2회 있다: 표시가 차선을 막아 층 경로가 평면 경로로 넘어갔고, 평면 경로가 상자 옆의 빈 쪽으로 지나갔다.
- **표시의 깜빡임:** 바닥에서는 상자의 앞면만 보인다(상자 윗면이 센서보다 높다). 앞면 칸의 융합 높이는 허용값 근처를 오간다. 지움 조건이 "한 번 clear로 측정되면 즉시"였던 첫 판(`o09`)에서는 5 m 거리에서 표시가 0.5~4 s마다 켜졌다 꺼졌다. 2 s 연속 조건을 넣은 뒤에도 4.9 m에서 서 있을 때는 꺼진 구간이 1.4 s(최대 2.0 s)씩 10회 있었다(160 s 중 13 s). 그래서 2.5 m 밖은 8 s로 했다. `o10` 주행에서는 상자가 로컬 격자에 들어온 뒤 끝까지 표시가 유지됐다(`fto201`).
- **한계:**
  - 감지 하한이 허용값이다. 계단에서 약 0.26~0.30 m보다 낮은 물건은 보지 못한다.
  - 표시가 사라지는 데 2~8 s(안 보이면 30 s)가 걸린다. 계단을 지나간 사람 뒤로 그만큼 flight가 닫혀 있다.
  - 등록된 계단 선이 실제 중심에서 최대 0.13 m 벗어나 있다(등록이 라이다 궤적 기준이고 recorder가 yaw를 저장하지 않는다). 고치지 않았다.
  - Isaac에서만 확인했다. 위치는 시뮬레이터 실제값이고 /scan이 없다.
  - 실기 주의: 기본값 `log`에서도 `stairs_prior_publisher`가 `elevation_map_raw`를 5 Hz로 구독해 계산한다(Orin 부하는 재지 않았다). `stairs_obstacle:=false`면 구독하지 않는다.
- 시험: `tests/test_flight_obstacles.py` 26건, `tests/test_global_lethal_forget.py` 전역 격자 4건. 전체 184건 통과(1건은 데이터 파일이 없어 건너뜀).
- 그림: `docs/img/stairs_obstacle_baseline_2026-12-16.png`(기준선), `stairs_obstacle_before_after_2026-12-16.png`(규칙 없음 대 세 규칙 `o12`).

### 17.28 몸 둘레 비우기가 다가간 벽을 지움, 막힌 계단에서의 정지 (2026-12-16)

17.27의 `fto202`(계단이 상자로 막힘)에서 나온 결함 두 가지다.

- **결함 1, 로봇이 다가간 벽을 스스로 지운다.** `terrain_grid_node` `clearBody`는 footprint를 `body_margin`만큼 키운 다각형(뒤로 `body_tail` 0.40 m 더) 안을 전부 free로 만든다. 다리 반사가 로봇 자신의 자리를 lethal로 만드는 것을 막는 규칙인데, 여유 안에 들어온 진짜 벽도 지웠다.
  - `o09`(장애물 규칙만 켬): 계단이 막히자 경로가 테라스 끝 면(바닥 −0.74 m → 윗면 0.04 m, 0.78 m)으로 나왔다. 로컬 격자에는 그 면이 lethal 띠로 이어져 있었는데, 로봇 코가 닿자 여유(하니스 0.30 m) 안의 칸이 지워졌다. 로봇은 면 앞에서 243 s 중 **184 s를 명령(평균 0.42 m/s)을 받고도 움직이지 못한 채** 밀었다.
  - 지워진 칸은 전역 격자에도 0으로 들어가고, 병합 규칙(`keep_wall = wall & (terr > 0)`)에 따라 그 자리의 `/map` 벽까지 낮춘다.
- **수정 (`body_wall_cells` 8, `body_wall_stairs` 0.30 m; `haechi.launch.py` `body_wall:=true|false`, 기본 `false`):** 앞·옆 여유 안의 lethal 칸은 8-이웃 덩어리를 따라가서, 키운 다각형 밖으로 8칸 이상 이어지면 벽으로 보고 남긴다. 다리 반사는 여유 안에서 끝난다.
  - 그대로 비우는 곳: footprint 자체, footprint 뒤쪽의 여유와 꼬리, 등록 계단 칸에서 0.30 m 안의 여유(계단 칸 옆의 띠에는 safety 층이 lethal로 보는 단 모서리가 있어, 남기면 좁은 계단이 닫힌다).
  - 계단 위 장애물(17.27)은 계단 옆이라도 남긴다.
  - 실기의 여유는 0.10 m(2칸)라 지워지던 폭이 작다. 하니스는 0.30 m다. 실기 검증 전이라 기본은 꺼져 있다.
  - 점검: `tests/node_check_body_wall.py`(빌드된 노드, 사설 DDS 도메인) 12항목을 규칙 켬·끔으로 통과.
- **결과 (`o10`):** 면 앞 330 s 동안 "명령을 받고도 못 움직인 시간" 184 → **0 s**, footprint가 면에 걸친 프레임 0 %.
- **결함 2, 계단이 막히면 로봇이 다른 길을 찾아 헤맨다.** 면을 밀지 않게 된 뒤에도 `fto202`는 깨끗하게 끝나지 않았다.

  | `fto202` round | 첫 목표의 끝 | 이동 | 상자·면과의 접촉 |
  |---|---|---|---|
  | `b08` 규칙 없음 | 198 s에 ABORTED | 6 m | 상자를 151.5 s 밂 |
  | `o09` 장애물 규칙 | 시간 초과(299 s) | 20.7 m | 상자 0.57 m 앞에서 멈춘 뒤 테라스 끝 면을 184 s 밂 |
  | `o10` + 벽 유지 | 시간 초과(374 s) | 57.7 m | 없음. 면 앞에서 330 s 동안 평균 0.15 m/s로 왔다 갔다 함 |
  | `o11` + /scan (`GUARD_SCAN_HMIN=-0.60`) | 255 s 뒤 ABORTED | 61.9 m | 없음. 단 둘레를 돌며 다른 길을 찾음, 복구 3회 |

  - 원인은 세 가지 기존 결정이 겹친 것이다. (1) 계단이 벽으로 닫히면 평면 경로(NavFn)는 목표까지 가는 다른 길을 찾는다. (2) live 통과 불가는 전역 격자에서 99(→ costmap 251)이고 prior는 89가 상한이라, 둘 다 계획에서는 "비싸지만 지날 수 있는" 칸이다(좁은 통로가 잡음으로 막히지 않게 한 결정). 테라스 끝 면에는 NAVI 지도의 벽이 없어 그 면이 길이 됐다(`o10`의 경로는 99 칸 9개와 89 칸 6개를 지난다). (3) 층 지도는 주행 중 본 높이만 쓰므로(2026-12-12 결정) 계획기는 목표가 다른 층에 있다는 것을 모른다(`goal_level_unknown`).
  - /scan을 켜면 그 면은 벽이 되지만, 경로는 지도의 다른 틈(서쪽 면)을 찾아갔다.
  - 수정은 17.29(경로계획기)다.

### 17.29 막힌 계단에서는 "경로 없음" (경로계획기, 2026-12-16)

17.28의 결함 2를 Nav2 포크의 `nav2_level_route_planner`에서 고쳤다(이 패키지는 포크에서 미추적 상태다). 17.28에 적은 세 결정(99는 지날 수 있음, prior 상한 89, 층 지도는 주행 중 본 것만)은 그대로다.

- **생각:** 계단과 경사로는 전부 등록돼 있다(소유자 가정). 그러면 층이 바뀌는 길은 flight를 길이 방향으로 지나야 한다. 계획기는 목표의 층을 모르지만, "장애물이 없었다면 이 목표로 가는 길이 flight를 지나는가"는 알 수 있다.
- **규칙 (`checkBlockedFlight`, 평면 경로로 넘어간 계획에만 적용):**
  1. flight 구역 안, 옆 선에서 0.15 m 이상 안쪽에 lethal 칸이 있으면 그 flight에 장애물이 있다고 본다(계단실 옆벽은 세지 않는다).
  2. 복사본 costmap에서 그 flight의 차선(양 끝으로 0.5 m 더, 옆 테두리 제외)의 지날 수 없는 칸을 비우고 NavFn을 한 번 더 돌린다("열린 경로").
  3. 두 경로가 flight를 길이 방향으로 지나는 횟수(오름 +1, 내림 −1)의 합을 비교한다. 열린 경로의 합이 0이 아니고 실제 경로의 합이 그와 다르면, 실제 경로는 flight가 아닌 곳으로 층을 바꾸는 길이다. 빈 경로를 돌려준다(상태의 reason `flight_blocked_no_detour`).
  - 상자 옆으로 같은 flight를 지나는 경로는 합이 같아 그대로 쓴다(`fto201`, `fto208`).
  - 열린 경로가 층을 바꾸지 않으면(같은 층의 목표, 올라갔다 내려오는 지름길) 아무것도 하지 않는다. 판단이 안 서는 경우는 전부 이전처럼 평면 경로를 쓴다.
- **파라미터:** `GridBased.level_route.blocked_flight: off | log | stop`, 기본 `log`(경고 한 줄만, 경로는 그대로). 하니스는 `GUARD_NAV_SED`로 `stop`을 넣는다.
- **경로가 없을 때의 동작(하니스 BT):** 계획 실패 → costmap 비우기와 5 s 대기를 번갈아 6회 → 목표 ABORTED. 그 사이 장애물이 사라지면(표시는 2~8 s 뒤 지워진다) 다음 계획이 성공해 그대로 간다.
- **결과 (`o12` = 세 규칙 모두, /scan 없음):**

  | `fto202` round | 첫 목표의 끝 | 이동 | 상자·면과의 접촉 |
  |---|---|---|---|
  | `o10` (17.28) | 시간 초과(374 s) | 57.7 m | 없음, 면 앞에서 330 s 서성임 |
  | `o12` | **36.6 s 뒤 ABORTED** | **3.4 m** | 없음. 계단 쪽으로 13 s 가다가 상자 0.93 m 앞에서 멈춤 |

  - `o12`의 결정: 목표 +1.2 s 평면 경로(아직 표시 없음) → +10.5 s `flight_blocked_no_detour` → +21.3 s 평면 경로 1회(costmap을 비운 직후, 로봇은 움직이지 않음) → +22.4 s 다시 `flight_blocked_no_detour`.
  - `fto201`·`fto208`에서 이 규칙이 경로를 버린 횟수 0.
- **한계:**
  - 등록되지 않은 계단·경사로가 있으면(가정 위반) 그리로 가는 올바른 평면 경로를 버릴 수 있다.
  - 로봇이 계단 위에 있을 때 앞이 막히면 계단 위에서 멈춘 채 포기한다(돌아 내려가지 않는다).
  - 포기까지의 시간과 동작은 BT에 달려 있다. 실기 BT로는 확인하지 않았다.
  - 지도의 틈이 prior·live 어느 쪽에도 안 찍힌 곳이어도 판단은 같다(틈의 값이 아니라 flight 통과 여부만 본다).
- 시험: `test_route_logic` 40건 통과(추가 2건: `NetClimbAndBlockedFlight`, `LaneCorners`). 규칙 본체(`LaneOpen`, `checkBlockedFlight`)는 costmap과 NavFn이 필요해 단위 시험이 없고 위 주행으로만 확인했다.

### 17.30 세 규칙의 회귀와 남은 문제 (2026-12-16)

장애물이 없는 21과제(`mapped_hs` 지도, /scan 없음, 시뮬레이터 2개 동시, 과제당 1회)를 규칙을 켜고 다시 돌렸다.

| 조건 | 도착 | 낙하 | 평가기 통과 | 첫 목표부터 끝까지 [s] | 멈춘 횟수(시간) | 장애물 오검출 | 경로 거부 |
|---|---|---|---|---|---|---|---|
| `m07` 기준선 (규칙 없음) | 21/21 | 0 | 18 | 1783 | 12 (29.9 s) | - | - |
| `m08` 장애물 감지 + 벽 유지 | 21/21 | 0 | 18 | 1809 (+1.5 %) | 3 (2.2 s) | 0 | - |
| `m09` + 막힌 계단 규칙(`stop`) | 21/21 | 0 | 17 | 1841 (+3.2 %) | 6 (19.1 s) | 0 | 0 |

- 과제별 시간 차이(`m09` − `m07`)는 중앙값 +0.9 s, 범위 −11 ~ +23 s로 주행 편차 안이다. 멈춤은 병렬 부하에 따른 지도 입력 정체(fail-safe)가 대부분이라 조건 사이 비교 대상이 아니다.
- 평가기 지적 3건(`fts201` 왕복·옆, `fts204` 왕복의 "진입 때 좁은 차선 밖")은 세 조건에서 같다. `m09`에서 늘어난 1건은 아래 `fts206`이다.
- 그림: `docs/img/stairs_obstacle_regression_2026-12-16.png`.

**남은 문제: `fts206` 꼭대기에서 계단으로 돌아 들어가는 구간.** 같은 과제(왕복)를 반복했다.

| 조건 | 횟수 | 내려갈 때 진입 각도 [°] (한도 10) | 이상 |
|---|---|---|---|
| 규칙 없음 | 13 | 1.6, 4.5, 4.7, 4.7, 5.9, 7.2, 7.2, 7.3, 7.7, 7.8, 8.6, 8.9, 9.1 | 1회: 구간 경로 실패(`leg_failed`) 7번, 계단 구역에 세 번 들어감, 121 s(보통 90~106 s), 가장자리까지 0.26 m(보통 0.5 m) |
| 규칙 켬 (`m08` 1회, `m09` 조건 7회) | 8 | 3.6, 6.5, 6.5, 7.8, 8.7, 8.9, 10.7, 20.3 | 20.3° 진입 1회, 꼭대기에서 약 90 s 정지 1회(3.6°인 주행) |

- 이상이 난 두 주행에서 세 규칙은 작동하지 않았다: 장애물 표시 0, 경로 거부 0, 몸 둘레에서 남긴 벽 0칸(정지한 주행은 전 주기 로그로, 20.3° 주행은 6 s 간격 표본으로 확인). 규칙 없는 13회에서도 이상이 1회 나왔다. 그래서 이 구간의 편차는 규칙과 무관하게 있고 규칙이 원인이라는 근거는 없다. 다만 횟수가 적어(1/13 대 2/8) 규칙이 빈도를 바꾸지 않는다고 통계로 말할 수는 없다.
- 20.3°: 모든 주행에서 로봇은 0.4 rad/s로 돌다가 계단 축을 약 10° 지나친 뒤 되돌린다. 이 주행은 되돌리는 명령이 약 0.5 s 늦어 18°까지 지나친 채 계단 구역에 닿았다. 계단은 내려갔다.
- 90 s 정지: 로봇이 평소보다 약 0.2~0.3 m 왼쪽(단 가장자리 띠 옆)에서 방향 127°(계단 축까지 61° 남음)로 멈췄다. 62~153 s 동안 제어기는 거의 0만 요청했고(속도 명령이 40 s씩 두 번 끊김), "Failed to make progress"가 8회, 복구 2회 뒤에 다시 돌아서 내려갔다. 속도 제한은 0.25 m/s로 0이 아니었고 지도 입력도 정체되지 않았다. 제어기가 왜 0을 골랐는지는 확인하지 못했다(그 자리에서 몸을 돌리면 꼬리가 왼쪽 띠에 닿는 배치이긴 하다). 오늘의 다른 약 100회 주행에는 이 오류가 없다.
- 그림: `docs/img/fts206_top_stall_2026-12-16.png`.
- 이 조사 중 `terrain_grid_node`의 "body polygon" 로그가 60주기에 한 번의 값만 찍어 짧게 남긴 벽을 놓칠 수 있어, 그 사이 주기의 횟수와 최대값도 함께 찍게 했다.

### 17.31 넓은 계단·경사로와 복합 지형의 무작위 시험, 지도 표시를 넘는 평면 경로 (2026-12-16)

사용자 지시: "random한 새로운 환경을 만들고 실험해줘. 단, 계단과 오르막길의 폭은 충분한 여유를 주도록 해. 그리고 복잡한 지형도 테스트 해줘." 조건은 이전과 같다: Isaac, 위치는 시뮬 실제값, /scan 없음, 먼저 NAVI + elevation으로 지형 전체를 매핑하고 그 지도(`mapped_hs`) 위에서 주행, 세 규칙(17.27~17.29) 모두 켬, 시뮬레이터 2개 동시, 과제당 1회.

**지형 16개** (`~/data/guard_envs/<이름>_isaac`, 그림 `docs/img/wide_complex_terrains_2026-12-16.png`)

| 종류 | 이름 | 내용 |
|---|---|---|
| 넓은 계단 | `fws301`~`fws304` | 3~6단, 단 높이 0.121~0.148 m, 폭 2.24~2.93 m (테라스·틈·옆벽 섞임) |
| 넓은 경사로 | `fwr305`~`fwr308` | 9~17°, 폭 2.31~2.97 m |
| 2단 직렬 | `cxt401`, `cxt404` | 계단 → 단 → 계단 → 단, 총 높이 1.0~1.1 m |
| ㄱ자 꺾임 | `cxn402`, `cxn405` | 계단 → 층계참(4.0~4.8 m) → 직각으로 꺾인 계단 |
| 계단 + 경사로 | `cxd403`, `cxd406` | 한 단에 계단(한 면)과 경사로 13~14°(옆면) |
| 계단이 막힘 | `cxd403o`, `cxd406o` | 위 두 지형의 계단 가운데에 상자(0.40 × 2.0·2.5 m, 높이 0.50 m, 양옆 0.21·0.24 m). 계단은 못 지나고 경사로로는 갈 수 있다 |

- 복합 지형은 새 도구 `~/data/haechi_sim/scripts/terrain_complex.py --seed S --layout tier|turn|dual`이 만든다(flight 폭 2.2~3.0 m, 단 높이 0.12~0.16 m, 출력 형식은 `terrain_random.py`와 같고 매핑 경로도 함께 낸다). `terrain_random.py --width`는 경사로 폭에도 적용되게 고쳤다.
- 과제 26개: 왕복 16(목표 2~4개), 옆으로 6, 꼭대기에서 내려오기 4.

**매핑** (그림 `docs/img/wide_complex_mapping_2026-12-16.png`)

- 14개 지형 모두 저장, SLAM 궤적 오차 0.04~0.19 m. 실제 flight 20개가 모두 등록됐고 여분 등록은 없다. 발치 오차 0.01~0.20 m, 폭 오차 −0.47~+0.32 m.
- **계단 14개 중 6개가 경사로(`kind: ramp`)로 등록됐다.** 평면 잔차가 기준(0.10 / √12 = 0.0289 m)보다 작아서다.

  | 등록 결과 | 단 높이 [m] | 평면 잔차 [m] |
  |---|---|---|
  | 계단 → 경사로 (6) | 0.121, 0.122, 0.130, 0.131, 0.138, 0.143 | 0.0208, 0.0231, 0.0278, 0.0276, 0.0278, 0.0251 |
  | 계단 → 계단 (8) | 0.122~0.152 | 0.0293~0.0415 |
  | 경사로 → 경사로 (6) | - | 0.0086~0.0140 |

  이상적인 톱니의 잔차는 단 높이 / √12(0.12 m → 0.035 m)인데 측정값은 그 60~75 %다. 그래서 단 높이 0.12~0.14 m의 계단은 기준 바로 아래위로 갈린다. 시뮬 값만 보면 0.017~0.020 m에 금을 그을 수 있지만 `stairs_fit` 주석의 실제 경사로는 0.012~0.022 m라 잔차 하나로는 가를 수 없다. 고치지 않았다. 주행에서 달라지는 것은 두 가지다: 장애물 판단이 계단 면이 아닌 평면 기준이 되고(`flight_obstacles.py`), 게이트 종류가 `ramp`라 계단 전용 탈출 유지(1.0 m)가 걸리지 않는다. 이번 26과제에서는 이 때문에 생긴 문제는 보이지 않았다.
- 매핑 경로의 함정 (하니스): `gt_follow.py`는 진행 지점을 앞쪽 6 m(호 길이) 안에서 가장 가까운 점으로 옮긴다. 가는 길과 오는 길이 겹치는 경로("꼭대기까지 갔다가 같은 선으로 복귀")에서는 돌아오는 구간으로 건너뛰어 로봇이 발치에서 돌아섰다(`fws302`: 궤적 높이 −0.01~0.08 m, 등록 0개). 단 위를 한 바퀴 도는 경로로 바꾸고(`guard_route_base.py`, 겹치는 구간이 6.3 m 호 안에 없는지 검사) 14개를 모두 다시 매핑했다.
- 주행용 지도 사본의 함정 (하니스): `stairs_fit.py`는 `map_stairs.yaml`을 먼저 쓰고 몇 초 뒤에 `map_terrain`을 계단 반영본으로 다시 굽는다. `guard_mapping.sh`가 yaml만 보고 3 s 뒤 끝내서, 4개를 동시에 매핑할 때 `cxt401` 하나가 다시 굽기 전의 지도로 사본이 떠졌다(계단 구역 안 벽 57칸·237칸, 저장된 지도는 0칸). 그 지형은 계단 차선이 거의 막힌 지도로 달렸다. 스크립트가 맞춤 프로세스의 종료를 기다리게 고치고 사본을 다시 만들었다. 아래 표의 `cxt401`은 모두 바로잡은 지도의 값이다. NAVI의 `mode_orchestrator`는 맞춤 프로세스를 기다리므로 실기에는 해당하지 않는다.

**기준선 `w01`: 26과제 모두 도착, 낙하 0, 2 s 이상 정지 0, 복구 0.** 정지 수는 참 자세로 다시 잰 값이다(뒤 1.0 s 동안 중심 이동 0.03 m 미만, 방향 변화 3° 미만인 상태가 목표 구간 안에서 2.0 s 이상 이어진 구간). 처음에는 평가기의 `stalls` 목록으로 셌는데, 그 목록은 반경 0.12 m 안에 30 s 이상 머문 정지만 담는다. 다시 잰 값도 `w01`·`w04` 모두 0이다. 막힌 계단 2건도 경사로로 돌아 4개 목표에 모두 도착했다(몸과 상자의 최소 거리 1.44·1.52 m).

**찾은 문제: 단 위에서 다른 층의 목표로 갈 때 가장자리 쪽으로 갔다가 돌아온다.** 목표의 층을 모르면(층 지도는 주행 중 본 것만) 계획기는 평면 경로(NavFn)로 넘어간다. 그 경로가 단 둘레의 지도 표시를 넘어 목표로 곧장 갔고, 로봇이 다가가 live 감지가 그 자리를 막으면 다음 틈으로 바뀌었다가 마지막에야 flight로 갔다(그림 `docs/img/wall_cross_plans_fws304_2026-12-16.png` 위 줄). 층이 다른 목표를 평면 경로로 따라간 시간은 26과제 합 315 s(15구간, 가장 긴 것 `fws304` 왕복 101 s)였다. 멈추거나 떨어지지는 않았지만 ㄱ자 꺾임 `cxn402`에서는 몸이 층계참 모서리 0.05 m까지 갔다.

- 왜 넘는가: 지도의 지형 표시는 벽이 아니라 비용이다(2D 지도 60 → costmap 152, 89 → 226, live 99 → 251). NavFn의 칸 비용은 50 + 0.8·c라서 폭 1~3칸(0.05~0.15 m)인 띠를 넘는 값은 0.1~0.5 m 돌아가는 값과 같다. flight로 내려가는 길은 10~25 m 더 길다.
- 벽(100)만으로는 둘레가 닫히지 않는다. 주행 시작 시점의 계획용 costmap에서 "기준 이상인 칸과 등록 flight 구역을 닫으면 단 위의 목표에서 바닥까지 이어지는가"를 16개 지도에서 세었다: 기준 89(226)에서는 4개 지형(`fws301`, `fws302`, `fws304`, `cxn402`의 층계참)에서 이어지고, 기준 60(152)에서는 0개다. 60은 `terrain_prior_recorder`의 소수 표 상한(본 횟수의 절반 미만에서만 나빴던 칸)이다.

**규칙 (Nav2 포크 `nav2_level_route_planner`, `avoidWallCrossing`, 평면 경로로 넘어간 계획에만 적용)**

1. 평면 경로가 `wall_cross_cost`(기본 152) 이상 252 이하인 칸을 지나는지 센다. 없으면 끝.
2. 있으면 복사본 costmap에서 그런 칸을 모두 닫고 NavFn을 한 번 더 돌린다("넘지 않는 길").
3. 그 길이 있고 평면 경로보다 `wall_cross_detour_max`(기본 40 m) 넘게 길지 않으면 그 길로 바꾼다(상태 줄에 `around=1`). 없거나 너무 길면 평면 경로 그대로다. **표시가 길을 막는 일은 없다.**
- 닫지 않는 칸: 시작과 목표에서 0.6 m 안(로봇이나 목표가 표시 위에 있을 수 있다), 등록 flight의 차선 안(양 끝 0.5 m 더, 옆 테두리 제외; 17.29의 차선과 같다).
- 차선 예외를 넣은 이유: 경사로 발치에서 올려다보면 live 지도가 꼭대기 선에 일시적인 표시 한 줄(99)을 긋는다. 예외가 없던 `w03`에서 `cxd403`의 평면 경로(6.3 m)가 그 4칸 때문에 계단 쪽 14.4 m 길로 바뀌어 그 과제가 106 → 136 s가 됐다.
- 뒤의 규칙은 그대로 돈다: 바뀐 경로가 flight를 길이 방향으로 지나면 층 경로로 다시 짜이고(`fallback_gated`), 막힌 계단 규칙(17.29)도 그 뒤에 본다.
- 파라미터: `GridBased.level_route.wall_cross: off | log | avoid`(기본 `log` = 로그 한 줄만, 경로는 그대로), `wall_cross_cost: 152`, `wall_cross_detour_max: 40.0`. 하니스는 `GUARD_NAV_SED`에 `wall_cross: avoid`를 더한다.

**결과** (같은 26과제, 그림 `docs/img/wall_cross_before_after_2026-12-16.png`, `docs/img/wall_cross_runs_2026-12-16.png`)

| 조건 | 과제 | 도착 | 낙하 | 2 s 이상 정지 | 주행 시간 합 [s] | 거리 합 [m] | 층이 다른 목표를 평면 경로로 따라간 시간 [s] | 가장자리 최소 거리 [m] |
|---|---|---|---|---|---|---|---|---|
| `w01` 기준선 (`log`) | 26 | 26 | 0 | 0 | 2970 | 826 | 315 | 0.05 (`cxn402` 내려오기) |
| `w02` 기준 226, 차선 예외 없음 | 6 | 6 | 0 | 0 | 924 → 719 (같은 6과제) | 261 → 217 | - | 0.02 (`cxn402` 내려오기) |
| `w03` 기준 152, 차선 예외 없음 | 26 | 26 | 0 | 0 | 2720 | 762 | 23 | 0.25 |
| **`w04` 최종 (152, 차선 예외)** | 26 | **26** | **0** | **0** | **2654 (−10.6 %)** | **755** | **26** | 0.12 (`fwr308` 왕복) |

- `w04`에서 10 s 넘게 빨라진 과제 11건(가장 큰 것 `fwr306` 왕복 174 → 118 s, `fws304` 왕복 140 → 91 s), 10 s 넘게 느려진 과제 0건(최대 +7 s). 복구 동작 0회.
- `w02`(기준 226)에서 `cxn402` 내려오기는 여전히 모서리에 붙었다: 1차 계획이 60짜리 칸으로 새어 hop 목록이 불완전했고, 층 경로의 마지막 조각이 층계참 가장자리를 넘었다. 기준 152에서 사라졌다(0.78 m).
- `w04`의 가장자리 0.12 m는 `fwr308`에서 테라스 목표를 떠나며 제자리에서 도는 자리다. 세 조건 모두 같은 자리에서 최소였고(0.29, 0.25, 0.12 m) 계획 규칙과는 무관하다.
- 평가기 지적 6건은 조건과 무관하게 같은 종류다: `cxn402` 2건(아래), 막힌 계단 2건의 `FP_MEM` 0.4~1.0 m²(상자 위에 찍힌 표시다. 평가용 실제 높이에 상자가 없어서 오검출로 센다), `fws303` 2건의 "차선 밖"(이 지형의 평가용 차선이 0.82 m로 적혀 있고 계단은 2.93 m다).

**관찰: ㄱ자 꺾임에서 두 번째 계단에 비스듬히 다가간다 (`cxn402`).** 층계참에서 90° 꺾어 다음 계단으로 갈 때 몸을 돌리면서 옆걸음으로 접근한다. 몸 중심에서 계단 끝 선까지의 거리별 방향 오차(`w04`): 1.0 m에서 47~58°, 0.7 m에서 27~44°, 0.5 m에서 11~31°, 0.3 m부터는 6° 이내. 계단에 발을 올릴 때는 정렬돼 있고 넘어짐·정지는 없었다. 다른 ㄱ자 지형 `cxn405`는 1.0 m에서 이미 6° 이내다. 평가기는 몸이 구역에 처음 닿는 순간의 각도(한도 10°)로 지적한다. 고치지 않았다(진입 각도로 속도를 묶는 규칙은 12-15에 실패했다).

**한계**

- 표시가 가짜일 때도 돌아간다. 매핑 때 지나간 사람의 흔적(60~89)이나 live의 일시적 표시(99)가 길을 가로지르고 다른 길이 40 m 안에 있으면 그 길로 간다. 이전에는 띠 폭 w에 대해 약 4·w m까지만 돌았다. "prior는 벽이 아니다", "99는 지날 수 있다"는 기존 결정과 맞닿는 변화라 기본값을 `log`로 뒀다. 실기에서는 `log`가 찍는 줄(넘은 칸 수, 넘지 않는 길의 길이)을 먼저 볼 것.
- 팽창 고리도 닫힌다. 벽의 내접 반경(0.28~0.31 m) 밖 팽창 구간(지금 설정에서 팽창 반경 0.35 m까지 0.04~0.07 m)이 기준 이상이라, 양쪽이 벽이고 폭이 내접 반경의 2배(0.56~0.62 m)보다 넓고 0.70 m보다 좁은 통로는 2번에서 닫힌 것으로 본다(다른 길이 없으면 이전처럼 지난다). 팽창 반경을 키우면 이 구간도 커진다(기울기 3.0에서 비용 152까지의 거리는 ln(252/152)/3 = 0.17 m).
- 층 경로의 조각(게이트 사이 계획)에는 적용하지 않는다. hop 목록이 틀리면 조각이 표시를 넘을 수 있다.
- NavFn의 경로 추출은 장애물 옆에서 8방향 최저값으로 움직여, 한 칸 두께로 모서리만 닿은 대각선 벽 사이를 지날 수 있다. 16개 지도에서 기준 152의 띠는 8방향으로 채워도 닫혀 있어 문제가 없었지만 다른 지도에서는 확인하지 않았다.
- 단위 시험이 없다(costmap과 NavFn이 필요하다). `test_route_logic` 40건은 그대로 통과하고, 규칙은 위 주행으로만 확인했다. 실기 영향은 미확인이다.

### 17.32 발치 모서리 걸침: 발자국 가드와 ㄱ자 계단참 (2026-12-16)

요구(PM): 등록된 계단·경사로의 양 끝(발치·머리) 근처에서, 축과 진입 허용각 θ_e보다 어긋난 몸은 어느 방향에서 오든(정면, 옆, 대각) flight 구역 위에 오지 않는다. 도착과 끊김 없는 주행은 그대로여야 한다.
- 범위 밖: 등록 분류(계단/경사로), 좁은 차선·테라스·좁은 계단참, 명령 하한 등 안전 상수, 하드웨어 명령.
- 조건: Isaac, 매핑한 지도(`mapped_hs`), 위치는 시뮬 실제값, /scan 없음. 걸침은 실제 몸 윤곽(x −0.76..+0.54, y ±0.28)과 실제 구역의 다각형 겹침으로 잰다(10° 넘게 어긋나고 중심이 구역 밖일 때).

**고치기 전** (그림 `docs/img/foot_corner_before_after_2026-12-16.png`, `docs/img/l_turn_before_after_2026-12-16.png`)
- 발치 시험 21회 중 6회에서 비뚤어진 몸이 구역 위에 걸쳤다: 발치 뒤 옆에서 출발(`footback`) 14회 중 5회(0.5~4.0 s, 2~110 cm²), 발치 옆에서 출발(`footside`) 7회 중 1회(머리에서 0.4 s, 119 cm²). 처음에는 몸 둘레 12점으로 세어 2회라고 보고했다. 12점은 구역 모서리가 몸 변 가운데로 파고드는 겹침을 놓친다.
- ㄱ자 `cxn402`: 층계참을 지날 때마다 2.3~3.0 s 걸쳤다(다음 flight 진입 각도 49°).

**원인 (코드로 확인)**
1. `score()`는 게이트 하나만 봤다(맞물린 게이트, 없으면 로봇 중심이 통로 안인 첫 게이트). 로봇이 모든 통로 밖이면 궤적 자세가 구역에 닿아도 비용이 없었다.
2. 통로 안에서도 경로 접선이 축과 40~60°면 `engage()`가 실패하고 `entryGuardCost`가 돈다. 이 함수는 중심이 구역 옆으로 반 폭 0.31 m를 넘는 자세와 flight 옆·위(0 ≤ s ≤ L)의 자세를 건너뛴다.
3. 비뚤어진 몸의 옆 도달은 x_f·sinθ + w·cosθ다(20° 0.57 m, 40° 0.76 m, 최대 0.877 m). 중심이 구역 밖 0.5~0.6 m여도 모서리가 구역 위에 온다.
4. 경사로 옆에는 몸을 막는 것이 따로 없다(낮은 쐐기는 lethal이 아니고, flight skirt는 전역 경로만 바꾼다).

**규칙: 발자국 가드** (Nav2 포크 `nav2_mppi_controller/tools/footprint_guard.hpp`, `LaneAlignCritic`가 부른다)
- 보는 게이트: 이번 주기 궤적 자세의 경계 상자에서 r_c + entry_margin = 0.98 m 안에 구역이 있는 모든 게이트. 맞물린 게이트는 뺀다(`trajectoryCost`가 이미 더 엄하게 본다). 로봇이 모든 통로 밖이어도 돈다.
- 자세 하나가 위반인 경우 (축의 가까운 방향에서 θ_e 넘게 어긋났을 때만):
  1. 중심이 구역 위: 위반. 단, 로봇이 지금 그 구역 위면 건너뛴다(flight 위 주행은 `trajectoryCost`의 몫).
  2. 중심이 앞 띠(끝 밖, 옆으로 구역 ± 0.31 m 안): 그 자리에서 축의 가까운 방향으로 도는 동안 footprint가 지나가는 범위가 [−margin, L + margin]에 닿으면 위반. `entryGuardCost`와 같은 판정이고, 통로 게이트의 앞 띠는 `entryGuardCost`가 세므로 여기서는 건너뛴다. 한계 거리: 앞끝이 flight 쪽으로 돌 때 끝에서 0.877 + 0.10 = 0.977 m, 뒤끝이면 0.949 m.
  3. 그 밖(flight 옆, 모서리): 그 자세의 footprint(패딩 포함) 그대로가 구역을 entry_margin만큼 키운 직사각형과 겹치면 위반(분리축 판정).
- 비용: 기존 비용 + `entry_penalty`(400) × 위반 자세 수 / 점수 자세 수. 한 자세는 한 번만 센다. 벌점을 더하기만 한다.
- θ_e는 게이트마다 `entryYawLimit`(넓은 flight 0.14 rad = 8°).

**주행에서 드러나 고친 것 두 가지**
1. **앞 띠는 모든 게이트에서 회전 범위로 본다.** 설계(와 첫 구현 `g01`·`g02`)는 통로 게이트가 아닌 게이트의 앞 띠를 "그 자세의 모양"으로만 봤다. 가로로 선 몸은 축 방향으로 0.31 m만 차지하므로 "가로로 서서 옆걸음으로 끝 0.41 m 앞까지 간 뒤 거기서 돌기"가 벌점 없는 유일한 접근이 됐다. `cxn402`에서 로봇이 그대로 했고(다음 flight의 통로는 끝 0.6 m 앞에서 시작한다) 진입 각도가 49° → 64°로 나빠졌다. 설계의 위험 목록에 있던 경우다("선택되지 않은 게이트의 앞 띠는 모양 판정뿐이다"). 앞 띠 판정을 `entryGuardCost`와 같게 하자 5.8°가 됐다.
2. **ㄱ자 계단참의 안쪽 끝은 모퉁이까지를 대기 거리로 쓴다** (`haechi_terrain/gates.py` `_corner`, 17.6.2의 예외). 1만 고친 `g05`에서 `cxn402` 왕복이 160 → 335 s가 됐다: 층계참에서 178 s 동안 앞뒤로 0.2 m/s씩 오가며 방향을 못 잡았다(도착은 했고 걸침·낙하는 없었다). 안쪽 끝의 대기 거리가 0.10 m라서 (a) 경로가 다음 flight로 대각선으로 들어가고 (b) critic의 통로(대기 거리 + 0.5 m = 0.6 m)가 가드가 정렬을 요구하는 0.98 m보다 안쪽에서 시작했다. 그 사이에는 방향을 잡아 주는 비용이 없고(가드 벌점은 자세마다 0 아니면 1이라 기울기가 없다) 우연히 8° 안에 들어야 지나갔다.
   - 규칙: 같은 계단참을 낀 두 flight(k의 위 끝, k+1의 아래 끝)의 축이 45° 이상 벌어져 있고, 두 통로 선의 교점 C(H_k + a_k·t = F_{k+1} − a_{k+1}·u)가 양 끝에서 1.0 m 이상 떨어져 있으면 dt_k = min(1.6, t), db_{k+1} = min(1.6, u). 1.0 m는 가드의 한계 0.98 m(footprint 반경 0.88 + 여유 0.10)를 올림한 값이다: 더 가까운 교점은 돌 자리가 못 되고, 계획기(`fitStaging`)는 0.95 m 이상에서만 대기 지점을 줄여 본다. 직선으로 이어진 flight, ㄷ자(U턴), 둔덕 꼭대기, 교점이 가깝거나 뒤에 있는 경우는 0.10 m 그대로다.
   - 지도 31개 중 바뀌는 것은 `cxn402` 하나다(0.10 → 1.60 / 1.60). 다른 ㄱ자 `cxn405`는 계단참이 3.1 m라 원래 1.60이었고 문제가 없었다.
   - 결과(`g06`): 내려오기 126 s(가드 전 124 s), 왕복 166 s(160 s). 모퉁이(양 끝에서 1.6~1.9 m)에서 6 s에 90°를 돌고 8° 안으로 맞춘 뒤 들어간다. 층계참 통과 시간 12~13 s → 15 s.

**파라미터** `FollowPath.LaneAlignCritic.footprint_guard` (bool, 기본 true). false면 17.18 동작 그대로다. 다른 새 파라미터는 없다(`entry_margin` 0.10, `entry_penalty` 400, `entry_yaw_max` 0.14를 같이 쓴다). critic이 켜질 때만 돈다: 실기 yaml은 critic이 주석이라 바뀌는 것이 없다.

**단위 시험과 QA**
- `test/footprint_guard_test.cpp` 6건(앞 띠 한계 −0.96 / −1.00 m, `entryGuardCost`와 자세별 일치, 비대칭·기울어진 게이트의 좌우·축·양 끝), `lane_align_test.cpp` 12건(그대로), `critics_tests.cpp`의 `LaneAlignCriticFootprintGuard`(`score()`까지: 통로 밖 로봇, 가드 끔이면 0). 순수 시험은 `-O1`과 `-O3 -ffast-math` 모두 통과.
- `tests/test_gates.py` 18건(모퉁이 대기 3건 추가), 패키지 전체 190건 통과(3건 건너뜀).
- QA(다른 에이전트): 기본값에서 기능 버그 없음. `footprintOverZone`을 다각형 기준과 150만 건 대조해 불일치 0, 가드를 끄면 `score()` 결과가 이전 소스와 비트 단위로 같음. 지적한 시험 구멍(좌우·축·부호가 틀려도 통과하던 14개 변이, `score()`에 닿는 시험 없음)은 위 시험으로 메웠다.
- 계산량(이 PC, 최악 = 자세 56,000개가 모두 끝 단계까지): 후보 게이트 1개 0.80~0.84 ms, 3개 1.83 ms, 8개 3.93 ms. 주행의 제어 주기 p95는 아래 표. Orin NX에서는 재지 않았다.

**결과** (Isaac, 매핑한 지도 `mapped_hs`, 위치는 시뮬 실제값, /scan 없음. 그림 `docs/img/foot_corner_final_2026-12-16.png`, `docs/img/l_turn_before_after_2026-12-16.png`, `docs/img/regression_final_2026-12-16.png`)

| 항목 | 고치기 전 (`f01a`·`f01c`·`w04`) | 최종 (`g05`·`g06`·`g07`) |
|---|---|---|
| 발치 시험에서 틀어진 몸이 구역 위 | 21회 중 6회 (14회 중 4 + 뒤쪽 출발 반복 7회 중 2) | 14회 중 0회 (첫 가드 `g01`·`g01c`는 21회 중 0회) |
| ㄱ자 `cxn402` 층계참 통과 | 2.3~3.0 s 걸침, 진입 49° | 걸침 없음, 진입 5.1~7.9° |
| `cxn402` 내려오기 / 왕복 | 124 / 160 s | 126 / 166 s |
| 회귀 26과제 도착 | 26/26 (목표 57/57) | 26/26 (57/57) |
| 낙하 / 복구 / 2 s 이상 정지 | 0 / 0 / 0 | 0 / 0 / 0 |
| 주행 시간 (목표 구간 합) / 거리 | 2654 s / 755 m | 2634 s / 756 m (10 s 넘게 느려진 과제 0) |
| 제어 주기 p95 (중앙값 / 최악, 시뮬 2개 동시) | 15.2 / 19.2 ms | 15.8 / 19.1 ms |
| flight 위 뒷걸음 (몸 기준 전진 속도 −0.05 m/s 미만) | 26주행 410 s 중 0.0 s | 49주행 722 s 중 0.3 s (0.5 s 넘게 이어진 주행 0) |

- 계단 위 장애물 3종(17.34): `fto208` 2/2, `fto201` 3/3 도착, 완전히 막힌 `fto202`는 상자 앞 정지(의도된 동작).
- 평가기 메모 3건은 기준선에도 있던 것이다: `cxd403o`·`cxd406o`의 상자 표시 면적(FP_MEM 0.43, 0.86 m²), `fws303` 내려가기 진입 위치(실제 차선 폭 0.82 m 기준으로 0.11 m 벗어남. 기준선 5.9°, 지금 4.8°).

**최종 주행에서 본 남은 것** (그림 `docs/img/remaining_two_2026-12-16.png`)
- 정면 진입의 회전 넘침. `cxd403o` 경사로 오르기: 통로에 옆에서(90°) 발치 1.3 m 앞으로 들어와 0.4 rad/s로 돌면서 전진하고, 정렬 직후 반대쪽으로 9.9~10.2° 넘어가 0.4 s 동안 몸 앞이 발치 선에 닿았다(131 cm², `g05`. 다시 돌린 `g07`은 9.9°). 가드가 없던 기준선은 11.0°였다. 명령은 정렬 0.4 s 전부터 줄지만 몸의 회전이 약 0.4 s 늦게 따른다. MPPI 모델에 없는 응답 지연이고, 가드는 예측 자세만 본다(아래 한계 첫 줄). 고치지 않았다.
- 걸침은 아니지만 실제 틈이 0.10 m보다 얇은 통과 3건: `cxd406` 발치 뒤 0.03 m, `fwr307` 발치 뒤 0.07 m, `cxt401` 내려오기의 계단 0.07 m.

**한계와 남은 위험**
- 규칙은 MPPI 예측 자세의 비용이다. 추종 오차(명령 하한 0.2 m/s·0.4 rad/s, 정책 지연)로 몸이 밀리는 것은 막지 못한다. 여유 0.10 m가 완충인데, 등록된 구역이 실제보다 최대 0.26 m 좁아 실제 틈이 0.03 m까지 줄어든 통과가 있었다(`cxd406` 경사로 발치, 걸침은 아님).
- ㄱ자 계단참은 양쪽으로 약 2 m가 있어야 벌점 없이 돈다(모퉁이가 양 끝에서 0.98 m보다 멀어야 한다). 더 좁으면 모든 방향이 위반이라 벌점이 같아지고 보호가 없다.
- ㄷ자(U턴) 계단참은 대기 거리 0.10 m 그대로이고 시험 지형이 없다. 깊이가 약 1.9 m(0.98 + 0.88)보다 얕으면 이 규칙으로는 돌 자리가 없다(좁은 경우는 범위 밖). 그런 곳에서는 축에 맞춘 자세만 벌점이 없어서, 돌지 않고 다음 flight를 뒷걸음으로 오르는 것이 가장 싼 길이 될 수 있다(안전 검토의 추정, 재지 않음). 이번 주행 전체에서 flight 위 뒷걸음은 49주행·722 s 중 0.3 s였다(위 표. 시험 지형에 ㄷ자 계단참은 없다).
- 목표 자세가 비뚤게 구역 0.1 m 안이면 그 목표에는 "도착 못함"이 된다(안전 쪽). 발치 앞 0.98 m 안을 가로질러 지나갈 수도 없다(돌아간다).
- 가드는 `drop_guard:=true`(게이트가 발행될 때)와 함께만 뜻이 있다. 게이트가 3 s 넘게 안 오면 critic 전체가 빠진다.
- 가드 벌점은 자세마다 0 아니면 1이라 방향을 끌어 주지 못한다. 방향은 맞물림(`engage`)의 정렬 비용이 잡는다. 경로가 flight 끝으로 대각선으로 들어가 맞물림이 늦으면(통로가 0.98 m보다 안쪽에서 시작하거나, 접선이 축과 25° 넘게 어긋남) 로봇이 한계 앞에서 망설인다. 위 2번이 그 경우였고, 다른 지형에서 같은 증상이 나오면 같은 곳을 볼 것.
- 좁은 차선(θ_e 0.02~0.099 rad)은 거의 완전히 맞춰야 한다. 범위 밖이지만 규칙은 돈다.

**안전 검토: 조건부.** 실기에서 critic을 켜기 전에:
1. Orin NX에서 제어 주기를 잰다(앞 띠 판정은 자세·게이트마다 삼각함수가 더 든다. 위 시간은 PC 값).
2. ㄷ자나 좁은 계단참이 있는 지도에서는 켜지 않는다. 켜려면 Isaac에서 한 번 돌려 flight 위 뒷걸음이 0인지 본다(`nw/reverse.py`).
3. `drop_guard:=true`와 함께만 켠다. ㄱ자 계단참 대기 거리(2번)는 가드와 함께만 쓰고, 지도의 ㄱ자 계단참마다 대기 지점 T·B가 계단참 위에 있는지 rviz로 본다.

모퉁이 대기 거리 자체는 `배포 가능`이었다(실기 기본값에서는 게이트를 읽는 것이 없고, 계획기 `fitStaging`이 대기 자세의 발자국과 층을 다시 확인한다). 교점 하한 1.0 m는 그 검토 뒤에 더했다: 검토한 조건은 "0.10 m보다 멀면"이었고, 하한은 바뀌는 경우를 줄이기만 한다(지도 31개의 게이트는 그대로).

**파일** (Nav2 포크, 미커밋)
- `nav2_mppi_controller/include/nav2_mppi_controller/tools/footprint_guard.hpp`(신규. 설계는 `lane_gates.hpp`에 넣기로 했으나 파일을 나눴다), `critics/lane_align_critic.hpp`, `src/critics/lane_align_critic.cpp`, `test/footprint_guard_test.cpp`(신규), `test/critics_tests.cpp`, `test/CMakeLists.txt`.
- 이 저장소: `haechi_terrain/gates.py`, `tests/test_gates.py`, `config/setups/haechi/stairs.yaml`(주석).

### 17.33 깨끗한 계단·경사로의 가짜 장애물 표시 (2026-12-16)

17.27 규칙(`haechi_terrain/flight_obstacles.py`)이 장애물 없는 먼 flight에 벽을 세우는 결함을 고쳤다. 숫자는 오늘 Isaac 주행과 기록(위치는 시뮬 실제값, /scan 없음)에서 왔다. 이 결함은 17.30·17.31의 보고("오검출 0")에 빠져 있었다: 그때는 표시가 경로를 바꿨는지만 셌다.

**결함 1 (측정): 장애물이 없는 먼 flight에 벽이 선다.**
- 두 flight 지형에서 다른 flight 위에 40~115칸 표시가 0.6~26 s 생겼다. 오늘 묶음의 7주행(약 1/3), 매 update를 기록한 4주행 중 2주행이다. 표시는 모두 로봇에서 3.4~5.7 m였고 로봇도 flight 위였다(pitch −8~−17°, 또는 flight 머리를 넘으며 pitch가 7°/s로 바뀜).
- 기록 한 건(다른 flight가 4.3~5.7 m, 그 칸의 8~20 %만 측정): 허용값을 넘은 칸 수가 update마다 4(32.8 s), 4(33.2 s), 0, 0, 0, 22(35.0 s), 5(35.4 s), 그 뒤 0이다. 초과량은 0.01~0.03 m다(다른 주행의 한 칸 최대 0.09~0.12 m).
- 깨끗한 4주행 전체에서 한 update 안의 8-이웃 덩어리는 가깝든 멀든 최대 3칸이었다. 85칸 표시는 기억이 만들었다. 먼 칸이 한 번 넘고, 다시 거의 측정되지 않아 8 s clear가 끝나지 않고, 몇 초 동안의 합이 덩어리가 된다.
- 추정 원인(증명 안 됨): 몸이 기울 때 조금 늦은 자세로 놓인 라이다 점. 1.4° × 5 m = 0.12 m. 실기(SLAM 자세)에서는 더 클 것이다.

**결함 2 (잠재, 측정): 경사로로 등록된 계단은 로봇 옆 여유가 2~3 cm다.**
- 단 0.12~0.14 m 계단이 `kind: ramp`로 등록된다(17.31, 14개 중 6개). 소유자 의견(12-16): 계단이든 경사로든 같은 방식(RL)으로 걸으니 문제없다. 분류는 바꾸지 않았다. 그래서 규칙이 이 등록에 견뎌야 한다. 코드에서 `kind`가 동작을 바꾸는 곳은 둘뿐이다: 이 규칙의 면 모델·허용값과 계획기의 `exitHold`(경사로 0.5 m, 계단 최대 1.0 m).
- 실제 면이 규칙의 평면 모델보다 높은 양: 실제 경사로 최대 +0.03 m, 경사로로 등록된 계단 +0.062~+0.091 m, 단 수가 틀린 맞춘 계단 +0.107~+0.156 m(한 개는 실제 0.143 m 단을 0.107 m로 등록).
- 로봇 2.5 m 안 칸의 `live − 허용값` 주행 최댓값 [m] (음수 = 남은 여유):

  | 등록 | 허용값 [m] | 지금 (하한 없음) | 하한 0.25를 켜면 |
  |---|---|---|---|
  | 경사로로 등록된 계단 (5건) | 0.19 이하 | +0.015, −0.020, −0.021, −0.021, −0.027 | −0.045 이하 |
  | 맞춘 계단, 단 수 틀림 (rise 0.107) | 0.227 | −0.008 | −0.031 |
  | 맞춘 계단 (3건) | rise + 0.12 | −0.047, −0.066, −0.066 | 같거나 더 여유 |
  | 실제 경사로 | 0.15~0.19 | −0.067 | −0.127 이하 |

- 한 번 넘은 경우(+0.015 m)는 계단 코를 따라 한 줄, 동시 덩어리 최대 3칸이라 표시(4칸 이상)가 되지 않았다. 4칸 덩어리 하나면 로봇이 오를 flight에 벽이 서고, 차선을 다 막으면 `blocked_flight: stop`에서 과제가 멈춘다. 이 표를 잰 주행에서는 일어나지 않았지만, 그 뒤 최종 주행에서 이 등록의 flight에 가까운 표시가 두 번 생겼다(아래 "새로 본 것". 차선을 막지는 않았다).

**규칙 1 (기본 켬): 2.5 m 밖의 칸은 1.0 s 뒤 다시 넘어야 표시한다 (`obstacle_onset_far_s`).**
- raster 칸마다 `t_over` [s]를 둔다: 지금 이어지는 초과 읽기가 시작된 시각, NaN = 대기 없음. `now`는 노드의 ROS 시계다. `prev`는 직전 update의 시각이다.

```
over  = 계단 칸 & 측정됨 & (live − 모델 − offset > tol)
clr   = 계단 칸 & 측정됨 & ~over
age   = now − t_over
late  = prev − t_over >= onset_far_s          # 확정할 수 있었던 update가 이미 있었다
fresh = (age >= 0) & ~((age > 2·onset_far_s) & late)
t_over[over & ~fresh] = now                   # 새 대기: 처음, 무효가 된 뒤, 시계가 조금 뒤로 간 뒤
t_over[clr] = NaN                             # clear 읽기 한 번이면 대기 끝
held  = t_det > now − hold_s                  # 이미 표시된 칸
near  = hypot(칸 중심 − live 지도 중심) <= clear_range
det   = over & (near | held | (now − t_over >= onset_far_s))
```

- 2.5 m 안(`obstacle_clear_range`, live 지도의 중심 = 로봇)은 첫 update에 표시한다. 대기 중인 먼 칸이 2.5 m 안으로 들어와 넘으면 그 update에 표시한다. 이미 표시된 칸이 다시 넘으면 거리와 상관없이 바로 갱신한다(17.27의 깜빡이는 상자 앞면).
- 먼 칸의 확정: 첫 초과 뒤 1.0~2.0 s 사이에 다시 넘고 그 사이 clear 읽기가 없을 것. 측정되지 않은 update는 대기를 끝내지 않는다. 2.0 s를 넘긴 대기는 무효이고 다음 초과가 새 대기를 시작한다. 무효가 없으면 한 번 넘고 측정되지 않던 칸이 수십 초 뒤의 깜빡임 한 번으로 확정된다(결함 1의 칸이 바로 그런 칸이다).
- 무효의 예외 (`late`, QA 보완): 첫 초과 뒤 1.0 s가 지난 update가 한 번도 없었다면(지도가 2 s 넘게 끊겼거나 느림, `onset_far_s`가 지도 주기보다 짧음) 그 뒤 첫 update는 아무리 늦어도 확정에 쓴다. 이 예외가 없던 처음 구현에서는 지도 간격이 2.5 s이면 매 update 넘는 먼 상자가 60 s 동안, `onset_far_s` 0.05(5 Hz 지도)이면 20 s 동안 한 번도 표시되지 않았다(QA가 실행으로 확인). 예외는 표시를 늘리는 쪽으로만 바꾼다.
- 시계가 1 s 넘게 뒤로 가면(시뮬 재시작) 표시와 대기를 모두 지운다. `reset()`도 같다.
- `onset_far_s = 0.0`이면 어디서나 바로 표시한다(이전 동작).
- 버린 안: 거리에 따라 커지는 허용값(+0.10 m/m에서 상자 표시가 16 s 사라짐), 한 update 안 덩어리 4칸 이상(기록 최댓값 3칸과 한 칸 차이, 가는 물체를 놓침), 로봇 pitch 속도로 켜기(TF·IMU 입력이 새로 필요).

**규칙 2 (옵션, 기본 끔): 모든 flight의 허용값 하한 `obstacle_tol_min`.**
- `flight_surface`에서 flight마다 `t = max(t, tol_min)`. 0.25로 켜면 위 표의 오른쪽 열이 된다(0.26에서는 막힌 0.13 m 계단의 먼 표시가 생겼다 사라졌다).
- 기본을 끈 이유(안전 검토 `배포 불가`): 켜면 실제 경사로 위에서 0.15~0.19 m와 하한 사이 높이의 물체가 표시되지 않는다. 등록 구간에서는 live lethal이 지워지므로 다른 층도 그 물체를 보지 못한다. 가짜 표시(멈춤)보다 못 본 물체(충돌)가 나쁘다.
- 그래서 결함 2는 고치지 않았다. 여유 2~3 cm는 그대로이고, 경사로로 등록된 계단에서 4칸 덩어리가 넘으면 그 flight에 벽이 선다. 현장에서 그 일이 보이면 그 현장의 yaml에서만 켠다.

**파라미터** (`stairs_prior_publisher`, `config/setups/haechi/stairs.yaml`. 런치 인자는 만들지 않았다)

| 파라미터 | 기본 | 범위 | 이전 동작 |
|---|---|---|---|
| `obstacle_onset_far_s` [s] | 1.0 | 0 이상, 유한 | 0.0 |
| `obstacle_tol_min` [m] | 0.0 (끔) | 0 이상, 유한 | 0.0 |

- yaml에는 `0.0`으로 쓴다(`0`은 정수라 rclpy가 DOUBLE 파라미터에 거부하고 노드가 뜨지 않는다).
- 노드는 음수·NaN·inf를 시작 때 `ValueError`로 거부한다. 같이 고친 것: `obstacle_hold_s`는 0보다 커야 한다(0이면 가깝든 멀든 아무것도 표시되지 않았다. 이전부터 있던 구멍).
- 시작 로그: `… at least 0.00 m; beyond 2.5 m a cell must read over again 1.00 s later; …`. 표시 WARN 줄에는 표시 중심에서 로봇까지의 거리가 붙는다(실기 log 모드에서 먼 가짜 표시를 가려내려고).
- 실기 기본 `stairs_obstacle:=log`에서는 격자가 바뀌지 않고 로그·토픽의 표시만 줄어든다.

**확인**
- 단위 시험 `tests/test_flight_obstacles.py` 46건(먼 표시 17, 하한 3 포함), 패키지 전체 190건 통과(3건 건너뜀).
- 재생(기록 8개를 최종 클래스·기본값으로): 깨끗한 5개 표시 0(이전 규칙은 2주행에서 3회), 상자 3개는 t = 1.0, 1.2, 4.0 s에 4.4~4.9 m 거리에서 표시되고 끝까지 유지(이전 규칙은 t = 0.0 s).
- 주행: 장애물 없는 지형에서 표시가 생긴 주행은 이전 규칙 98주행 중 10주행(`w01`·`w03`·`w04`·`f01a`·`o01`) → 새 규칙 85주행 중 2주행(둘 다 `cxt404`, 아래 "새로 본 것"). 장애물 지형의 상자는 4.4~4.9 m에서 표시됐다(`fto201` 40~41칸, `fto202` 44칸, `fto208` 52~81칸, `cxd403o` 93~101칸, `cxd406o` 205칸).

**새로 본 것 (최종 주행, 고치지 않음): 로봇 꼬리 아래의 가까운 표시.** (그림 `docs/img/remaining_two_2026-12-16.png` 왼쪽)
- `cxt404` 왕복에서 로봇이 첫 flight(단 0.14 m × 4, 경사로로 등록, 허용값 0.19 m)를 다 올라선 순간, 몸 중심 뒤 0.45~0.75 m(꼬리 아래)에 0.2 × 0.3 m 덩어리가 표시됐다(키운 뒤 48칸). 새 규칙으로 이 과제를 8번 달려 2번(`g02`, `g05`) 나왔고, 이전 규칙의 4번에는 없었다. 이 과제 밖의 깨끗한 77주행에도 없었다.
- 표시는 약 16 s 남았다(로봇이 떠난 뒤 그 칸이 2 s 동안 clear로 읽힐 때까지). 두 주행 모두 이미 지나간 자리라 경로·도착에 영향이 없었다. 표시가 있는 동안 그 flight로 되돌아가면 폭 2.4 m 중 0.45 m짜리 상자를 피하듯 지나간다.
- 원인은 확정하지 못했다. 높이 기록을 켜고 같은 과제를 5번 더 돌렸지만(`a08`~`a12`) 2.5 m 안에서 허용값을 넘은 읽기가 한 번도 없었다. 위치와 크기로 보면 로봇 자신의 뒷다리 반사가 유력하다(추정): 매퍼의 leg ring 필터가 주행마다 1,200~1,700점을 버리는데, 그 밖으로 새는 점이 있으면 꼬리 아래 칸이 높게 읽힌다. 계단으로 등록된 flight(허용값 rise + 0.12 = 0.26 m)에서는 본 적이 없고, 여유가 얇은 이 등록(결함 2)에서만 나왔다.
- 2.5 m 안의 표시는 시간으로 거르지 않으므로 규칙 1은 이것을 막지 못한다. 후보: 몸 아래(지도 중심에서 몸 길이 안)에는 새 표시를 만들지 않기(몸 방향을 쓰려면 TF 입력이 는다), 매퍼의 다리 필터 보강. 어느 쪽도 하지 않았다.

**안전 검토 결과: 조건부.** 실기에서 `stairs_obstacle:=true`(apply)로 바꾸기 전에:
1. 시작 로그에 위 문장(`at least 0.00 m`, `1.00 s later`)이 찍히는지 본다. 옛 install·overlay 사본에 하한 0.25가 남아 있을 수 있다.
2. log 모드 주행에서 2.5 m 밖 가짜 표시가 0인지 본다(WARN 줄의 거리).
3. 0.3 m 상자를 경사로와 계단에 놓고 4~5 m에서 다가가며 표시 시점을 본다.
4. `chronyc tracking`으로 시계가 뒤로 뛰지 않는지 본다(1 s 넘게 뒤로 가면 표시를 모두 잊는다).

**남은 위험**
- 2.5 m 밖에서 처음 본 진짜 장애물은 1.0 s(+ 한 update) 늦게 표시된다. 칸이 1 s 안에 자꾸 허용값 아래로 읽히면(바닥에서 본 상자 앞면) 더 늦고, 최악에는 2.5 m 안에 와서야 표시된다.
- 2.5 m 밖에서만 넘게 읽히고, 두 읽기가 2 s 넘게 떨어지거나 사이에 clear가 끼고, 2.5 m 안에서는 넘게 읽히지 않는 물체는 표시되지 않는다. 띄엄띄엄 측정되는 먼 칸도 같다: 초과 읽기 간격이 0.8 / 1.4 s로 번갈면 60 s 동안 표시되지 않는다(QA 실행. 칸마다 update의 20 %만 측정되면 첫 표시 중앙값 1.4 s, 8 %면 2.6 s·최악 5.0 s).
- 2.5 m 원에 걸친 물체가 가까운 쪽에서 4칸이 안 되면 다음 update나 1~2 s 뒤로 늦어진다.
- 먼 가짜 초과가 1 s 넘게 이어지거나 1~2 s 간격의 두 사건이 같은 칸에 겹치면 표시된다. 센서·중력 방향의 고정 기울기 오차(보드 11-24의 IMU)나 긴 flight에서 계속되는 자세 지연이 그렇다.
- 2.5 m 안의 가짜 표시는 시간으로 거르지 않는다. 경사로로 등록된 계단의 여유 2~3 cm가 그대로다(규칙 2).
- Isaac에서만 측정했다. 실기(SLAM 자세)와 Orin 부하는 확인하지 않았다.

### 17.34 막힌 계단 규칙과 지도 표시 규칙을 함께 켰을 때의 오판 (경로계획기, 2026-12-16)

17.29(`blocked_flight: stop`)와 17.31(`wall_cross: avoid`)을 함께 켠 채 경사로 위 상자 지형 `fto208`을 처음 돌렸다(이전 주행 `b08`·`o09`·`o10`은 두 규칙 모두 없이, `o12`는 17.29만 켜고 돌았다). 로봇이 상자 옆으로 경사로를 내려가다 중간에서 멈췄다.

- **증상 (`g02`, `fto208` 왕복):** 꼭대기 목표까지는 갔다. 내려오는 구간에서 계획기가 `flight_blocked_no_detour`(경로 없음)를 되풀이했고 로봇은 경사로 중간 (6.41, −0.48)에서 섰다. 아래 목표는 도착 못함.
- **원인:** 17.29는 "장애물이 없었다면의 경로"(차선을 비운 costmap의 NavFn)와 실제 경로가 flight를 지나는 횟수를 비교한다. 이 지형에서 차선을 비운 경로는 경사로 머리로 나가 단 가장자리의 지도 표시를 넘어 목표로 곧장 갔다(오름 +1). 실제 경로는 17.31이 바꿔 준, 상자 옆으로 경사로를 내려가는 길(−1)이었다. 둘이 다르므로 규칙은 "실제 경로가 flight 아닌 곳으로 층을 바꾼다"고 봤다. 틀린 쪽은 비교 기준이다: 차선을 비운 경로가 17.31이 막는 바로 그 경로였다.
- **오프라인 재현** (기록된 계획용 costmap에 같은 순서를 scipy 최단 경로로, t = 77.95 s): 평면 경로 19.2 m·합 −1, 차선을 비운 경로 14.8 m·합 +1(지도 표시 9칸을 넘음), 차선을 비우고 표시를 닫은 경로 19.3 m·합 −1.
- **규칙 보완 (`checkBlockedFlight`):** 차선을 비운 경로가 실제 경로와 다르면 한 번 더 본다. 같은 복사본에서 지도 표시(`wall_cross_cost` 이상 252 이하, 시작·목표 0.6 m와 차선은 제외. 17.31의 닫기와 같다)를 닫고 NavFn을 다시 돌린다. 그 경로가 있고 flight 통과 합이 실제 경로와 **정확히 같으면**(`sameLevelChange`), 첫 비교의 차이는 장애물이 아니라 표시를 넘은 지름길 때문이다. 실제 경로를 그대로 쓴다(INFO `… but the open plan that crosses no mapped wall climbs N: plan kept`, 5 s에 한 번).
  - 이 보완은 경로를 버리는 경우를 줄이기만 한다. 표시를 닫은 경로가 없거나 합이 다르면 이전처럼 버린다.
  - 처음에는 실제 경로가 17.31로 바뀐 경우(`around`)에만 한 번 더 보게 했다(`g03`: 2/2 도착, 130 s). 그래도 바뀌지 않은 실제 경로에서 0.8 s 동안 같은 오판이 한 번 남아, 조건 없이 늘 보게 했다.
- **안전 검토 `배포 불가` → 수정 → 조건부.** 처음 보완의 통과 조건은 `!lacksFlight(표시 닫은 합, 실제 합)`, 곧 "표시를 닫은 경로의 합이 0이거나 실제와 같음"이었다. 합이 0이면(벽을 넘지 않고 flight 없이 목표에 닿음) 실제 경로의 층 변화와 상관없이 통과였다. 그런 실제 경로는 지도 가장자리 표시를 넘어야만 목표 층에 닿는다(낙차를 넘는 경로). "정확히 같음"으로 고쳤고 그 경우는 이전처럼 "경로 없음"이다. 고치기 전 바이너리로 돈 25주행의 로그에서 두 조건이 갈린 결정은 없었다(통과는 `fto208`의 2번뿐, 둘 다 −1 = −1).
  - 남는 경우(검토 의견, 고치지 않음): 실제 경로가 층을 바꾸지 않으면서 표시를 넘는 길(같은 층 안에서 테라스 안쪽 모서리를 질러감)은 합이 같아 통과한다. 이것은 장애물이 없을 때의 경로와 같고 17.31과 낙차 가드의 몫이다. "실제 경로가 표시를 넘지 않을 것"을 통과 조건에 더하면 `wall_cross: log`에서 지도의 얇은 표시가 길을 막게 되어 넣지 않았다.
  - 조건: `blocked_flight: stop`과 LevelRoutePlanner는 `stairs_obstacle:=true`·`drop_guard:=true`와 함께만 켠다(남은 가장자리 질러가기를 로컬에서 막는 것은 lethal 낙차뿐이다).
- **결과 (`g07`, 최종 바이너리):** `fto208` 2/2 도착(`flight_blocked_no_detour` 0회, `plan kept` 2줄, 둘 다 −1 = −1). 완전히 막힌 `fto202`는 3.3 m 가서 상자 앞에 멈춘다(0/3, 예상된 동작, "경로 없음" 7줄). `fto201`은 상자 옆으로 3/3 도착. 계단이 막힌 `cxd403o`는 경사로로 돌아 4/4 도착했고 "경로 없음"은 0줄이다.
- 시험: `test_route_logic` 40건 통과(`NetClimbAndBlockedFlight`에 통과 3·거부 6 경우 추가). 규칙 본체는 costmap과 NavFn이 필요해 단위 시험이 없고 위 주행과 오프라인 재현으로만 확인했다.
- 한계: 17.29·17.31의 한계가 그대로다. 계획 한 번에 NavFn이 최대 4번 돈다(평면, 표시를 닫은 길, 차선을 비운 길, 차선을 비우고 표시를 닫은 길). 장애물이 있는 flight가 있을 때만이고, Orin NX에서의 계획 시간은 재지 않았다.

### 17.35 실제 건물 지도(1F bag)에서 직접 몰아 본 결과: 발밑 가짜 표시, 난간, 떠난 사람이 남긴 벽, 감속 하한 (2026-12-17)

소유자가 1F bag(`~/data/1f`)으로 매핑한 지도에서 NAVI 위치추정 + elevation + Nav2를 띄워 rviz2로 직접 목표를 주며 본 문제들이다. 시뮬레이터는 Isaac, 로봇 d1maxpro, 장면은 같은 bag에서 만든 바닥·계단 상자·구조물 복셀(0.1 m)이다. 실행 도구는 하니스의 `nav_live.sh`(이 저장소 밖). 모든 변경은 미커밋이다.

- **조건과 한계:** DDS 141·localhost 전용, 헤드리스. 장면의 계단 상자는 이전 맞춤 결과라 지도에 등록된 flight와 축이 최대 7.4° 다르고 첫 단 위치가 옆 모서리에서 최대 0.45 m 어긋난다. 장면에는 bag의 잔여 점(움직인 사람, 잡음)이 복셀로 남아 있다(왼쪽 계단 앞 빈 바닥에 91개, 54기둥, 높이 최대 1.28 m). 그래서 평지에서 `/scan`에 잡히는 점의 일부는 시뮬 장면 탓이고, 실기에서 같은지는 이 시험으로 알 수 없다. 주행은 목표당 1회다.

**① 계단 꼭대기에서 5분 정지: 로봇 자신의 발밑이 장애물로 표시됨 (고침)**

- 증상: 오른쪽 계단(flight 3) 꼭대기에서 MPPI가 "모든 궤적이 0단계에서 충돌"을 되풀이하며 멈췄다. collision monitor는 그 구간에 동작하지 않았다.
- 원인: `elevation_mapping_node._write_body_prior`가 몸 아래 칸에 몸의 기울기를 따른 평면(센서 z − 0.74 m)을 써 넣는다. 30° 계단 꼭대기에서 몸이 8.5~10° 숙여진 채 서면 그 평면이 코 아래의 등록된 디딤면보다 0.31~0.44 m 높다(허용값 0.30 m). `flight_obstacles`는 그 칸을 장애물로 읽었고(592칸 중 27칸이 몸 아래), `stairs_obstacle:=true`에서는 그것이 발자국 안의 lethal이 됐다. 몸이 떠난 뒤에도 그 평면은 새 측정이 덮을 때까지 남는다.
- 수정 (`haechi_terrain/flight_obstacles.py`, `stairs_prior_publisher`, `haechi.launch.py`):
  - 몸 아래 칸은 읽지 않는다. 발행기가 `body_polygon`(`lidar_frame` 기준, 지형 격자 노드와 같은 값)을 TF로 지도에 놓고, 그 다각형 + `obstacle_body_margin`(0.10 m) 안의 live 높이를 "측정 없음"으로 둔다. TF가 없으면 다각형의 외접 반경 원을 쓴다.
  - 몸이 떠난 칸은 높이가 바뀔 때까지 읽지 않는다. 몸 아래에 있던 동안의 마지막 높이를 칸별로 기억하고, 떠난 뒤 0.5 s 동안과 그 뒤 높이가 2 mm 안에서 그대로인 동안은 "측정 없음"이다. 실제 측정이 들어오면 높이가 바뀌므로 그때부터 다시 읽는다.
  - 몸이 덮기 전에 생긴 표시는 유지되고(몸 아래는 clear 증거도 아니다), 코 앞의 상자는 이전처럼 표시된다.
- 확인: 멈춘 순간의 지도로 오프라인 재생하면 몸 아래 표시가 27 → 1칸. 고친 뒤 주행(목표 3개, 1209 s 기록, 표시 메시지 1463개)에서 몸 아래 표시가 있는 메시지는 0개, 몸에서 0.3 m 안은 11개(최대 19칸)였다. `tests/test_flight_obstacles.py` 59건 통과(`Body` 13건 추가).

**② 왼쪽 계단에서 난간에 170초 끼임: 등록 폭 안의 난간 (`stairs_obstacle:=log`의 한계)**

- 증상: `stairs_obstacle:=log`로 왼쪽 계단(flight 4)을 오르다 (1.79, 9.61)에서 몸이 −14° 기운 채 170 s 서 있었다. 명령 (0.27, 0.13, 0.07)은 계속 나갔고 collision monitor는 동작하지 않았다(목표 ABORTED, 복구 17회).
- 원인: 장면의 난간(x 2.1~2.5, y 9.2~10.5, 바닥 위 0.2~1.1 m, 기둥은 4.3 m까지)이 flight 4의 등록 폭(x 0.22~3.57) 안에 있다. 등록 구간 안에서는 `/scan` 빔이 걸러지고(`/scan_nav`) 계단 비용이 live 비용을 덮으므로, log 모드에서는 Nav2가 난간을 볼 길이 없다. raw `/scan`은 정지 폴리곤 안에 16~21점이 있었고 `/scan_nav`는 0점이었다.
- log 모드의 표시는 난간과 맞았다: flight 4 표시 576칸의 84 %가 장면 구조물에서 0.15 m 안, 구조물 139칸 중 115칸을 잡았다(flight 5는 319칸의 76 %).
- 조치: 규칙은 바꾸지 않았다. `stairs_obstacle:=true`(+ `body_wall:=true`, `blocked_flight: stop`)로 같은 목표를 64 s에 도착했다(난간 141칸이 4.6 m 앞에서 벽으로 표시되고 경로가 피해 감). 하니스 `nav_live.sh`의 기본을 `true`로 바꿨다. **난간·벽이 등록 폭 안에 들어오는 계단에서는 `stairs_obstacle:=true`가 있어야 한다**(launch 기본은 여전히 `log`).

**③ 계단 앞 바닥의 작은 점: 매핑 로봇을 뒤따른 사람이 벽으로 남음 (매핑 기록과 병합을 고침)**

- 증상(소유자 관찰): global costmap에서 계단 앞 바닥에 작은 점이 남아 있고, 목표를 다시 줘도 그대로다. 소유자 지적: "사람의 흔적이라도 그 부분에서 사라졌으니까 벽으로 안 남아야 한다."
- 점의 출처: 저장된 2D 지도(`map.pgm`)의 작은 점유 덩어리다(지도 `cur1217` 전체 37,108칸 중 20칸 이하 덩어리 8,593칸). 왼쪽 계단 앞(x −1~4.5, y 2~8.3)에는 454칸이 있고, 병합(17.25·17.26)이 214칸을 지우고 240칸을 벽으로 남겼다. 남은 240칸은 201칸이 "측정된 단차 옆의 작은 덩어리는 벽"(17.26) 예외, 36칸이 prior > 60, 3칸이 미판정이었다.
- 그 "단차"는 사람이다. 높이 기록(`terrain_height.npz`의 `hi`)에서 그 자리는 폭 0.3~0.8 m, 높이 1.0~1.5 m의 덩어리이고, 그 칸들이 지형 판정에서 "못 감"으로 보인 비율은 본 횟수의 5~28 %다(옆의 고정 구조물은 95 %). 남은 점 236칸 중 172칸은 그 비율이 20 % 미만이고 205칸은 저장된 점군에 점이 하나도 없다. 위치는 12-13에 같은 bag에서 확인한 계단 발치 동행자((1, 5.3) → (0.5, 3.5) → (1, 7.4))와 일치한다. 카메라가 없어 사람이라고 직접 확인하지는 못했다.
- 사라졌는데 남는 이유는 두 가지다. NAVI의 2D 지도가 그 순간의 점유를 지우지 못했고(이 저장소 밖), 이쪽의 높이 기록이 **칸의 마지막 모습**만 남긴다. 로봇을 뒤따르는 사람은 지나온 칸마다 마지막에 보인 것이 되므로, 마지막 모습에는 사람이 구조적으로 남는다. 17.26의 예외는 시간 정보 없이 그 높이를 단차로 읽었다.
- 수정 (네 부분, 뒤의 둘은 첫 판이 부족해서 측정으로 찾은 것):
  1. **기록** (`terrain_prior_recorder`, `terrain_map.track_lowest_top`): 칸마다 `hi_min`(연속 5 view 이상 유지된 가장 낮은 윗면), `n_low`(윗면이 `hi_min`에서 0.15 m 안이었던 view 수), `n_seen`(높이가 있던 view 수)을 `terrain_height.npz`에 같이 저장한다. 단순 최저값은 쓰지 못했다: 먼 칸이 한두 view 동안 0.1~0.3 m 낮게 읽히면 그 값이 최저를 차지해, 그 뒤 계속 본 바닥이 세어지지 않았다(첫 판으로 매핑한 `cur1217b`에서 솟은 칸의 15 %).
  2. **떠난 것** (`ground_evidence`의 `settled_*`, 설정 `transient_views` 10 · `transient_share` 0.5 · `transient_area` 0.06 m² · `transient_max` 2.0 m): 윗면이 마지막 모습보다 0.20 m 이상 2.0 m 이하 낮은 높이에 10 view 이상 머문 칸은, 그것이 본 횟수의 50 % 이상이거나 그런 칸이 0.06 m² 이상 붙어 있으면 "떠난 것"으로 보고 높이 비교에서 뺀다(측정된 칸으로는 센다). 비율은 "마지막에만 있던 것"을, 넓이는 "오래 서 있던 넓은 것"을 잡는다. 가는 기둥을 라이다가 1초 늦게 찾은 경우(좁고, 찾은 뒤로 계속 있음)는 둘 다 아니어서 벽으로 남는다. 2.0 m 상한은 아래층 위의 계단참을 사람으로 보지 않기 위한 것이다.
  3. **낮은 테두리** (`transient_fringe` 0.30 m): 떠난 것에 이어진 0.30 m 안의 칸 중 마지막 윗면이 자기 `hi_min`보다 0.05 m 이상 높은 칸도 같이 뺀다. elevation 지도는 칸을 여러 view에 걸쳐 낮추는데, 다 낮추기 전에 로봇이 범위(4 m)를 벗어나 0.15~0.19 m가 남는다. 이것이 옆의 낮은 측정값과 합쳐 0.20 m "단차"가 되어 2만으로는 점의 절반이 남았다.
  4. **칸 전체 단차** (`step_whole_cell: true`): 작은 덩어리를 벽으로 남기는 "측정된 단차"(17.26)를 0.1 m 칸의 **윗면끼리** 비교해 정한다. 기록의 칸은 0.05 m 측정 넷의 최저·최고를 갖는데, 칸 안의 측정 하나가 바닥보다 0.15~0.3 m 낮게 읽힌 것(오른쪽 계단 앞 빈 바닥, 남은 59칸 중 46칸의 원인)이 단차가 되지 않게 한다. 낮은 면이 칸 하나를 채우면 단차이고, 기둥은 윗면으로 단차다. "측정상 평평"(낮은 턱 규칙, 2의 지우기)의 판정은 그대로 최저값까지 본다.
  - 병합에서의 효과: ① 17.26의 단차 예외가 떠난 사람을 단차로 보지 않고, ② 그렇게 본 땅이 평평하면 20칸 이하 덩어리는 prior와 무관하게 벽에서 뺀다(사람이 오래 선 자리는 prior도 나쁘다. 비용은 prior를 따르므로 최대 89로 남는다).
  - 큰 덩어리(20칸 초과)에는 적용하지 않았다. 칸당 높이 하나로는 아래층 바닥과 그 위 계단참을 가릴 수 없어, 벽을 지우는 쪽으로는 쓰지 않는다.
  - `hi_min`이 없는 지도(2026-12-17 이전 매핑)는 2·3의 변화가 없다. 다시 매핑해야 적용된다. 4는 옛 지도에도 적용된다.
- 결과 (같은 bag을 최종 기록기로 다시 매핑한 `cur1217c`에서, 병합 규칙만 바꿔 비교. 창: 왼쪽 x −1~4.5 · y 2~8.3, 오른쪽 x 14~20.5 · y 6~12.9. "틈"은 출발 쪽에서 계단 발치까지 열린 길이 통과시키는 원의 반경이고 NavFn에는 0.30 m 초과가 필요하다):

| 병합 규칙 | 왼쪽 계단 앞: 작은 벽 / 막힌 칸 / 틈 | 오른쪽 계단 앞: 작은 벽 / 막힌 칸 / 틈 | 지도 전체 벽 |
|---|---|---|---|
| 어제까지(17.26) | 197칸 / 34 % / **0.30 m** | 73칸 / 26 % / 0.72 m | 32,463칸 |
| + 떠난 것(2) | 133칸 / 22 % / 0.63 m | 64칸 / 24 % / 0.72 m | 32,331칸 |
| + 낮은 테두리(3) | 65칸 / 12 % / 1.45 m | 59칸 / 23 % / 0.72 m | 32,231칸 |
| + 칸 전체 단차(4), 최종 | **60칸 / 11 % / 1.45 m** | **21칸 / 13 % / 1.52 m** | 32,187칸 |

  - 이전 지도 `cur1217`(어제 규칙)은 왼쪽 236칸 / 39 % / 0.67 m, 오른쪽 63칸 / 21 % / 0.85 m였다. 매핑을 돌릴 때마다 2D 지도의 점 자체가 달라서(왼쪽 창의 작은 덩어리 450 ~ 511칸) 위 표는 같은 지도 안에서만 비교했다.
  - 실행 중인 global costmap에서 NavFn이 못 지나는 칸(253 이상): 왼쪽 계단 앞 41 % → 12 %, 오른쪽 23 % → 14 %.
  - 지운 칸이 고정 구조물인지: 어제 규칙 대비 지도 전체에서 276칸이 벽에서 빠졌고 추가된 벽은 없다. 그중 저장 점군에 바닥 위 0.25~1.9 m 점이 3개 이상 있는 칸은 5칸(1.8 %)이고 4칸은 사람이 서 있던 (0.4, 5.4) 부근이다. 견줄 값으로, 남아 있는 작은 덩어리 벽은 15 %가 그런 점을 갖는다.
  - 남은 것: 왼쪽 (1.3, 5.5)의 덩어리 하나와 오른쪽의 섬 3개. 주변 땅 일부에 높이 측정이 없거나(왼쪽 남은 칸의 다수), 사람이 처음부터 끝까지 서 있던 칸이다.
- 시뮬 지도 회귀(오프라인, 주행 없음): 시뮬 지도 26개를 오늘 코드로 다시 병합해 폴더의 `map_terrain`과 벽을 비교했다. 4를 끄면 15개가 완전히 같다(12-16 오후에 만든 14개 전부와 오전의 1개). 다른 11개는 모두 12-16 오전, 17.26의 단차 예외가 들어가기 전에 만든 지도다. 4를 켜면 26개 합계 18칸(지도당 최대 5칸)이 벽에서 빠진다. **시뮬 주행 과제는 다시 돌리지 않았다.**
- 시험: `tests/test_terrain_map_merge.py` 48건(`Transient` 15건, `LowestTop` 10건, `LowStep`에 4건 추가). 전체 232건 통과(3건 건너뜀).
- 한계:
  - 사람이 처음부터 끝까지 서 있던 칸(빈 바닥을 10 view 이상 못 본 칸)은 구조물과 구별할 수 없어 남는다.
  - 넓은 물체(0.06 m² 이상)가 매핑 도중 나타나 끝까지 있었으면 "떠난 것"으로 읽힌다. 다만 지우는 것은 2D 지도의 20칸 이하 덩어리뿐이라, 벽으로 제대로 찍힌 물체(주차된 카트, 닫힌 문)는 남는다.
  - prior 비용(최대 89)은 그대로라 사람이 오래 선 자리는 비싼 땅으로 남는다(벽은 아니다).
  - 낙차 면에서 낮은 쪽이 칸 하나를 채우지 못하고 칸 안의 측정 하나로만 보인 경우, 4는 그 옆의 작은 덩어리를 더 이상 지키지 않는다(prior ≤ 60이고 2 m 이상의 못 가는 띠에서 0.15 m 넘게 떨어진 덩어리에 한한다).
  - NAVI의 2D 지도가 지나간 사람을 남기는 것 자체는 그대로다.

**④ 계단 4·5·6으로 가다가 경로가 계단 1·2·3 쪽으로 바뀜**

- 증상(소유자 관찰, 로그 10:53:08): 기억한 경로 g3,g4,g5가 `leg_failed`로 버려지고 평면 경로가 반대편 계단(g0,g1,g2, 49.9 m)으로 나왔다. 3초 뒤 원래 경로로 돌아왔다. 그 순간 계단 위 장애물 표시는 0칸이었다.
- 원인: NavFn은 lethal(254)뿐 아니라 내접 팽창(253)도 장애물로 본다(`COST_OBS_ROS 253`). 왼쪽 계단 앞 접근 구역은 lethal이 2.7 %인데 253 이상은 41 %였다. 출발점에서 flight 4 발치까지 열린 길은 반경 0.35 m의 원이 겨우 지나는 틈 하나였다(필요 0.30 m 초과). 정적 지도만으로는 0.67 m, 작은 덩어리를 빼면 1.70 m다. 스캔 표시 한 칸이 그 틈을 닫으면 NavFn은 왼쪽 계단으로 가는 길을 못 찾고 먼 계단으로 돈다.
- 조치: ③으로 점을 지운 것이 원인 제거다(틈 1.45 m). 계획기에 "잠깐 실패해도 기억한 경로를 몇 초 유지"하는 규칙은 넣지 않았다.
- 결과: 새 지도에서 같은 목표((1.61, 17.88), 90°)를 2회 주행해 62 s, 61 s에 도착했고, 계획기 로그에 오른쪽 계단(g0, g1) 경로는 한 번도 없었다. 주행 2회로 "다시는 안 생긴다"고 할 수는 없고, 근거는 틈이 0.30~0.67 m에서 1.45 m로 넓어졌다는 측정이다.
- 참고: bag 재생 매핑은 돌릴 때마다 등록 결과가 달랐다(`cur1217` flight 6개, `cur1217b` 5개, `cur1217c` 5개: 오른쪽 계단의 세 번째 flight가 빠짐). 오늘 변경과 무관한 기존 변동이다(등록은 `stairs_fit`, bag 재생 위치추정 변동).

**⑤ 벽 모서리 앞에서 5분 정지: collision monitor 감속과 명령 하한 (소유자 승인으로 Nav2 포크를 고침)**

- 증상: 위층 (5.2, 23.2)에서 벽 모서리를 향한 채 300 s 서 있었고 목표 두 개가 실패했다. collision monitor 상태는 SLOWDOWN이었다(STOP 아님).
- 원인: NAVI가 띄우는 collision monitor의 `PolygonSlowdown`(앞범퍼에서 1.2 m, 비율 0.5, 프로파일 `collision_slowdown_*`) 안에 벽의 점 16~28개가 계속 있었다. 제어기 명령은 smoother의 하한 0.20 m/s(17.20)였고, 감속 뒤 0.10 m/s가 되어 로봇이 걷지 않았다(이동 0.03 m). 프로파일의 감속은 0.6 → 0.3 m/s를 전제로 정한 값이고, 하한 0.2는 그 뒤에 생겼다. smoother가 먼저 돌고 collision monitor가 뒤에 오므로 smoother의 하한은 이 감속을 막지 못한다.
- 수정 (Nav2 포크 `nav2_collision_monitor`, 미커밋. 소유자 승인 2026-12-17 "응 고쳐줘"):
  - `slowdown_floor.hpp`의 `slowed(velocity, slowdown_ratio, floor)`: 감속 결과가 하한 아래로 내려가면 같은 호(arc)를 유지한 채 하한까지만 줄인다. 하한의 정의는 smoother와 같다(`max(병진 속도 / 0.2, |회전| / 0.4) ≥ 1`이면 걷는 명령).
  - 지키는 것: 들어온 명령보다 빨라지지 않는다. 하한 아래로 들어온 명령(정지 포함)은 이전처럼 `명령 × 비율`이다. STOP 폴리곤과 APPROACH(충돌 시간 기반 감속)는 이 함수를 거치지 않는다. 비율이 0 이하이거나 1 이상이면 이전 그대로다.
  - 파라미터 `collision_monitor.slowdown_floor_velocity: [m/s, rad/s]`, 기본 `[0, 0]` = 끔(업스트림 동작). `nav2_params_elevation.yaml`에 `[0.2, 0.4]`로 넣었다. smoother의 `floor_velocity`와 같은 값이어야 한다. 둘 중 하나만 0이면 configure가 실패한다.
  - 상태 토픽의 변화: 명령이 이미 하한이면 줄일 것이 없어 SLOWDOWN이 보고되지 않는다(이번 주행: 감속 폴리곤에 점이 있던 58.7 s 중 SLOWDOWN 보고는 5.8 s).
- 결과 (지도 `cur1217c`, 목표 (1.61, 17.88, 90°) → (17.0, 20.3, −90°), 1회):

| | 수정 전 (10:52) | 수정 후 (12:12) |
|---|---|---|
| 위층 목표 (17.0, 20.3) | 실패 (300 s 정지 뒤) | 106 s에 도착, 복구 0회 |
| SLOWDOWN 상태 | 301 s, 25구간 | 5.8 s, 4구간 |
| 감속 중 명령 (들어온 것 → 나간 것) | 0.20 → 0.10 m/s | 0.30 → 0.20 m/s |
| 걷는 명령이 하한 아래로 나간 시간 | 301 s | 0 s |
| 명령이 있는데 서 있던 시간 (10 s 창, 0.10 m 미만) | 280 s | 0 s |

  - 수정 후 벽 모서리 구간(기록 95~127 s)에서 명령이 0.2와 0 사이를 오갔는데, 들어온 명령과 나간 명령이 같다. 제어기 쪽의 머뭇거림이고 collision monitor는 건드리지 않았다. 로봇은 계속 나아갔다.
- 시험: `slowdown_floor_test` 9건(ROS 노드 없음), `collision_monitor_node_test`에 `testSlowdownFloor` 추가(13건). 노드 시험은 DDS 143·localhost 전용으로 4회 돌려 3회 전부 통과했고, 첫 1회는 감속과 무관한 `testSourcesNotSet`이 실패했다(스택 기동과 겹친 때였고 그 뒤 3회 연속 재현되지 않음. 원인은 확인하지 못했다).
- 남은 위험:
  - 감속 구간에서의 속도가 0.10 → 0.20 m/s로 올라간다. 0.20 m/s는 이 로봇이 걸을 수 있는 가장 느린 속도이고, 그 아래는 서 있는 것과 같았다. 정지 폴리곤과 APPROACH는 그대로 동작한다. 실기에서의 제동 거리는 재지 않았다.
  - APPROACH도 같은 식으로 하한 아래 명령을 낼 수 있다(충돌 직전의 감속이라 손대지 않았다).
  - 시뮬 1회 주행이다. 평지의 `/scan` 점에는 장면의 잔여 복셀이 섞여 있다.
- 같은 주행에서 등록 계단 위의 collision monitor 정지는 0 s였다(`/scan_nav`). 평지에서의 정지·표시는 장면의 잔여 복셀이 섞여 있어 이 시험으로는 실기와 같다고 할 수 없다. NAVI `/scan`의 높이 띠 하한이 센서 높이와 같아(−0.74 m, 여유 0) 바닥 점이 띠에 들어오는 것은 12-12에 확인한 대로다.

### 17.36 위층에서 계단으로 내려가지 못함: 머리 위 구조물, 구간 수 비교, 합쳐진 등록 (2026-12-17)

17.35와 같은 조건(1F bag 지도, Isaac, `nav_live.sh`)에서 소유자가 본 문제다. 위층에서 아래층으로 가는 목표가 계획 단계에서 거부되거나, 반대편 계단으로 돌아갔다. 모든 변경은 미커밋이다.

- **증상:** 오늘 수정 전의 목표 21개 중 아래로 내려가는 5개가 전부 실패했다(10:11·10:14 지도 `cur1217`, 12:52·13:34 지도 `cur1217c`, 10:57은 17.35 ⑤의 감속 정지). 나머지 16개는 13개 도착, 1개 취소, 2개 실패(17.35 ②·⑤). 계획기 로그는 `fallback(flight_blocked_no_detour)`였다.
- **처음 진단은 틀렸다.** `cur1217c`에서 오른쪽 계단의 flight 2·3이 하나로 합쳐 등록된 것을 원인으로 봤는데, 같은 거부가 합쳐지기 전 지도(`cur1217`, 10:11·10:14)에도 있었다. 소유자 지적 두 가지("계단은 합쳐져도 문제 자체는 없다", "2D 지도 기반 주행이라 구간 변화는 상관없다")가 맞았다. 원인을 말하기 전에 같은 메시지가 이전 실행 로그에 있는지 먼저 볼 것.

**① 머리 위 구조물이 계단 위의 장애물로 읽힘 (고침, launch 기본은 끔)**

- 원인: 높이 지도의 점 필터는 **센서 기준**이다(`z − 센서 z ≤ max(d − 1, 0) × 0.3 + 0.2`, 최대 `max_height_range` 1.2 m). 위층(센서 z 2.66 m)에서 계단을 내려다보면 아래 계단 칸의 "가장 높은 점"이 그 위의 구조물(위층 바닥 가장자리, 난간 위쪽, 천장)이 된다. 아래층에서 올려다볼 때는 같은 구조물이 센서보다 1.2 m 넘게 높아 걸러지므로 올라가기는 됐다.
- 측정(오른쪽 계단 꼭대기, 통로 x 16.8~18.4 · y 16.2~18.1): 높이가 있는 392칸 중 142칸이 등록 면 + 허용값을 넘었고, 그중 83칸은 매핑 때 기록된 지면보다 1.5 m 넘게 높았다(1.69~3.44 m). `flight_obstacles`가 이를 장애물로 표시해 통로가 닫혔다.
- 수정 (`haechi_terrain/ceiling.py`, `elevation_mapping_node._cut_ceiling`): 높이 지도에 넣기 전에 다음 두 조건을 모두 만족하는 점을 버린다.
  - 매핑 때 기록된 지면보다 `ceiling_clear`(1.5 m) 넘게 높다. 지면은 `terrain_height.npz`의 `hi_min`(없으면 `lo`)이고, 주변 `ceiling_reach`(0.2 m) 안의 가장 높은 값을 쓴다(계단 모서리에서 한 칸 어긋나도 단 하나를 구조물로 보지 않게).
  - 로봇이 선 높이(센서 z − 0.74 m)보다 `ceiling_own`(0.5 m) 넘게 높다. 기록은 칸당 높이 하나라, 위층 바닥이 아래층 위를 지나는 곳(다리, 복도)에서는 기록이 아래층일 수 있다. 이 조건이 없으면 그런 곳에서 로봇이 선 바닥과 그 위의 장애물이 통째로 버려진다.
  - 기록이 없는 칸의 점은 그대로 둔다.
  - 파라미터: 노드 `ground_prior`(= launch의 `terrain_prior`), `ceiling_clear`(0 = 끔), `ceiling_reach`, `ceiling_own`. launch 인자 `ceiling_clear`의 기본은 **0.0(끔)**이다. 실기에서 확인하기 전까지 켜지 않는다. 하니스 `nav_live.sh`는 1.5로 켠다(`NAV_LIVE_CEILING`).
- 대가: 로봇이 선 높이 + 0.5 m 아래까지 내려온 구조물(낮은 보, 계단 밑면)은 버려지지 않는다. 기록된 지면이 실제보다 1.5 m 넘게 낮게 잘못 기록된 칸에서는 실제 물체의 윗부분이 버려진다(아랫부분은 남는다).
- 확인: 같은 자리에서 다시 재면 높이가 있는 543칸 중 기록 지면보다 1.5 m 넘게 높은 칸이 0개(수정 전 83개). `tests/test_ceiling.py` 22건, 전체 265건 통과(1건 건너뜀).

**② 계획기가 막힌 계단을 "구간 수"로 판단함 (Nav2 포크 `nav2_level_route_planner`, 고침)**

- 원인: `checkBlockedFlight`가 "막힌 flight를 열었을 때의 계획이 지금 계획보다 flight를 더 지나는가"(`lacksFlight`, `sameLevelChange`)로 거부를 정했다. 합쳐진 등록에서는 같은 계단이 2구간·3구간으로 세어져 비교가 어긋났고, 구간 수는 2D 통행 가능 여부와 무관하다.
- 수정: 거부 조건을 2D 지도로만 정한다. `obstacleForcesWall(장애물을 둔 채 벽을 안 넘는 계획이 있는가, 막힌 flight를 열면 있는가)` = 앞이 없고 뒤가 있을 때만 `flight_blocked_no_detour`. "벽"은 17.31의 정의(비용 152 이상, 출발·목표 0.6 m 밖, 계단 통로 밖)다. `lacksFlight`, `sameLevelChange`는 지웠다.
- 계산량: 첫 판은 재계획마다 NavFn을 두 번 더 돌려 계획기 루프가 2 Hz로 떨어졌다(`Planner loop missed` 142줄, 최저 1.04 Hz. 그 사이 제어기는 낡은 경로를 받았다). 지금 계획이 벽을 넘지 않으면 그것이 곧 "벽을 안 넘는 계획"이므로 추가 계획 없이 끝내도록 고쳤다(`wallPoses`, 이후 두 실행에서 2줄·4줄).
- 시험: `test_route_logic` 41건(`ObstacleForcesWall` 추가).

**③ 오른쪽 계단만 계속 막힘: 합쳐진 등록과 시뮬레이터 계단의 차이 (등록을 바꾼 지도로 확인, 규칙은 그대로)**

- ①·② 뒤 왼쪽 계단은 내려갔다(2회, 67 s·74 s). 오른쪽 계단은 통로에 표시 577칸이 남아 계획기가 왼쪽 계단으로 돌아갔다(234 s, 거부는 없음).
- 원인: `cur1217c`의 등록은 오른쪽 flight 2·3과 그 사이 계단참(약 1 m)을 **11단, 디딤판 0.45 m의 한 구간**으로 맞췄다(잔차 0.111 m, conf medium). 계단참이 계단으로 펴져 모델이 실제 계단보다 완만하다. 시뮬레이터 장면의 계단(10-29에 같은 bag의 조밀 지도에서 맞춘 7단 · 0.32 m + 계단참 + 4단)은 계단참이 시작되는 y 17.0~17.6에서 이 모델보다 0.31 m 높고, 허용값은 0.28 m(단 높이 0.165 + 0.12)다. 기록한 높이 지도 91장을 실제 규칙 코드(`FlightObstacles`)에 다시 흘려 보면 통로의 열린 폭이 0.55 m로 줄고, 계획기 지도에서는 팽창이 더해져 0.10 m였다.
- 같은 bag의 아침 등록(`cur1217`: 6단 · 0.37 m, 계단참, 4단 · 0.31 m)으로 같은 재생을 하면 그 띠가 생기지 않는다(통로의 표시 346 → 89칸, 열린 폭 0.95 m. 남는 표시는 장면의 옆벽·난간 자리다).
- 조치: 규칙과 허용값은 바꾸지 않았다. `cur1217c`에서 오른쪽 계단의 flight만 아침 등록으로 바꾼 지도 폴더 `cur1217d`를 손으로 만들었다(`map_stairs.yaml` 머리말에 적음, `map_terrain.*`은 그 등록으로 다시 병합). 이 지도에서 오른쪽 계단을 올라갔다가(140 s) 내려왔다(84 s, 로봇 x 16.8~18.1, 정지 0.7 s, 거부 없음).
- 실제 건물에서는: 오늘 bag의 높이 기록은 합쳐진 모델보다 어디서도 0.16 m 넘게 높지 않다(대부분 0.00~0.24 m 낮다). 다만 그 기록은 계단을 완만한 경사처럼 뭉개 담고 있어(y 17.0~18.1에서 0.77 → 1.16 m로 고르게 오름), 실제 계단참이 모델보다 얼마나 높게 읽힐지는 이 기록으로 확정할 수 없다. 합쳐진 등록은 허용값에 대한 여유를 줄인다는 것까지가 확인된 사실이다.
- 남은 것: 같은 bag을 다시 매핑할 때마다 등록이 달라지는 것(17.35 ④의 참고) 자체는 그대로다. 계단참을 사이에 둔 두 flight를 `stairs_fit`이 하나로 합치지 않게 하거나, 합쳐진 flight의 기준면을 맞춤 모델 대신 기록된 높이로 삼는 것은 하지 않았다.
- 앞선 분석의 정정: 장면에 남은 복셀을 꼭짓점으로만 세어 "표시 168칸 중 14칸만 구조물"이라고 본 것은 틀렸다. 장면의 구조물 메시는 큰 상자로 합쳐져 있어 꼭짓점이 없는 면이 많다(통로 동쪽 x 18.1~18.5 · y 18.6~19.9의 높이 2.2~2.65 m 구조물이 그렇다).

### 17.37 좁은 통로 진입의 버벅임: Hybrid-A* 평면 계획(선택 사항)과 지도 로더 경합 (2026-12-17)

소유자 관찰: 계단을 올라와 위층 통로(벽 사이 1.65~2.15 m, 몸 1.3 × 0.56 m)에 들어갈 때 입구에서 버벅인다. 소유자 결정: Hybrid-A*를 적용해 검증한다. 전부 Nav2 포크 `nav2_level_route_planner`(미커밋)와 하니스 `nav_live.sh`의 변경이고, **기본은 NavFn 그대로**다.

**소유자 결정(2026-12-17 오후, 17.39 측정 뒤): Hybrid-A*는 쓰지 않는다. 실행 시간이 너무 길다.** 코드는 기본 꺼진 선택 사항(`plain_planner: navfn`이면 Hybrid-A* 계획기를 만들지도 않는다)으로 남아 있고, 라이브 스택도 NavFn으로 되돌렸다. 아래 ①의 입구 버벅임은 NavFn 기준으로 다시 열린 문제다.

**① 원인 (NavFn 기준선에서 측정)**

- NavFn의 경로는 점의 경로다. 입구에서 1 m 안에 55° → 3°로 꺾이고, 몸의 방향은 계획에 없다. 긴 몸은 그 꺾임을 따라 돌 수 없어, 몸이 47~60°인 채 경로가 5~30°를 가리키는 입구에서 앞뒤 명령(+0.20 / −0.20 m/s)을 번갈아 냈다(같은 구간 23.7 m에 110 s, 그중 입구 1.5 m 안에서 47 s, 앞뒤 뒤집힘 18번).

**② 수정: 평면 계획을 Hybrid-A*로 (`level_route.plain_planner: hybrid`, 기본 `navfn`)**

- `HybridOnCopy`(`nav2_smac_planner::SmacPlannerHybrid`의 하위 클래스)가 층 경로 계획기의 **복사본 지도**(flight 옆면 벽, 열린 lane, 막힌 계단 가정 등) 위에서 계획하도록 `_costmap`과 충돌 검사기의 지도를 호출 동안만 바꿔 끼운다. 계단을 고르는 층 경로 논리, 대기 지점, 막힌 계단 판정은 그대로다.
- 쓰이는 곳: 평면 계획(`planPlain`: 층 변화 없는 목표, 벽 넘기 우회, 막힌 계단 가정 계획)과 층 경로의 각 구간(`planOn`).
- **항상 NavFn을 먼저 계획하고 그것을 기준으로 삼는다.** Hybrid-A* 경로는 다음을 모두 만족할 때만 NavFn 경로를 대신한다.
  - NavFn 경로가 있다(없으면 실패 그대로. NavFn이 못 가는 곳을 Hybrid-A*가 열지 않는다).
  - NavFn 경로가 `hybrid_min_length`(1.0 m) 이상이다. 목표 바로 앞에서는 호를 그릴 자리가 없으니 NavFn 경로와 제어기의 제자리 회전에 맡긴다.
  - 시작 자세에 방향이 있다.
  - Hybrid-A* 경로가 NavFn 경로보다 `hybrid_detour_max`(2.0 m) 넘게 길지 않다(넘으면 "되돌아 도는 원"으로 보고 버린다).
  - 층 경로 구간이면 끝점이 NavFn 경로의 끝점에서 0.10 m 안이다.
- 목표 방향: 계단 대기 지점으로 가는 구간은 계단 축 방향으로 도착한다(정렬 진입과 같은 방향). **최종 목표는 NavFn 경로가 도착하는 방향으로 도착**하게 하고, 목표가 요구하는 방향은 지금처럼 제어기가 제자리에서 돈다.
- Smac 파라미터는 `GridBased.hybrid.*`(SmacPlannerHybrid의 이름과 기본값). 하니스 `nav_live.sh`는 `NAV_LIVE_PLANNER=hybrid`일 때 `motion_model_for_search: DUBIN`(전진만), `minimum_turning_radius: 0.4`(`NAV_LIVE_HYBRID_RADIUS`), `max_planning_time: 2.0`을 넣는다. 충돌 검사는 costmap의 발자국(1.61 × 0.62 m)으로 한다.
- 빌드: `nav2_smac_planner` 의존 추가, smac 헤더(`robin_hood.h`)의 여러 줄 `//` 주석 때문에 이 타깃에만 `-Wno-comment`.

**③ 첫 판의 실패 (고침)**

- 첫 판은 Hybrid-A*를 먼저 부르고 목표의 방향(−90°)을 그대로 넘겼다. Dubins 탐색은 제자리 회전이 없어, 목표 0.33 m 앞에서 방향을 맞추려고 4.1 m짜리 원 경로를 냈고 로봇은 목표 주위를 85 s 돌았다(오른쪽 계단 위, 14:49~14:50, 내가 중단). 통로 진입 자체는 좋았다(서쪽 입구 1.5 m 안 13 s, 앞뒤 뒤집힘 0번). 위 ②의 "NavFn 도착 방향", `hybrid_min_length`, `hybrid_detour_max`가 그 수정이다.
- Hybrid-A*가 경로를 못 낸 호출: 첫 판 754회 중 96회. 94회는 "Starting point in lethal space"(계단 위에서 시작 칸이 복사본의 lethal. NavFn은 시작 칸을 비우고 계획한다), 2회는 "exceeded maximum iterations". 그때는 NavFn 경로를 쓴다.

**④ 같이 찾은 것: `terrain_map_loader`가 같은 순간의 지도 교체를 놓침 (이 저장소, 고침)**

- 증상(14:52 기동): 모든 목표가 "failed to create plan"으로 30 s 뒤 실패. Hybrid-A* 탓이 아니었다. `/map`이 지형 비용이 든 `map_terrain`이 아니라 원본 `map.yaml`(값 0·100뿐)이었고, 그래서 계단이 전부 벽이었다(시작점에서 닿는 곳에 계단 위가 없음).
- 원인: orchestrator(하니스에서는 localization 단계)의 `map.yaml` 로드와 우리 `map_terrain.yaml` 로드가 0.3 s 안에 겹쳤다. `/map`은 latched라 교체 알림이 한 번뿐인데, 로더는 "우리 로드의 응답"을 타이머에서 읽기 전에 도착한 `/map` 메시지를 버렸다. 그 뒤로는 알 길이 없다. 오늘 기동 10여 회 중 1회.
- 수정: 마지막 `/map`의 모양(크기·원점·미지 칸 수)을 항상 기억하고, 응답을 읽은 직후 그것으로 다시 판정한다. 우리 지도가 다시 올라오면 예약된 재로드를 취소한다.
- 확인: 대역 map_server(우리 지도를 내보낸 직후 다른 지도를 내보내고 응답) 상대로 수정 전 로드 1회(놓침), 수정 후 2회(5 s 뒤 재로드). 실기에서도 같은 경합이 가능하다(자동 기동에서 orchestrator가 `map.yaml`을 올리는 순간).

**⑤ 결과 (시뮬레이터, 지도 `cur1217d`, 같은 코스 1회씩. 코스: 왼쪽 계단 오르기 → 통로를 동쪽으로 지나 오른쪽 계단 위 → 통로로 되돌아 (10.0, 23.4) → 거기서 오른쪽 계단 아래로)**

| 과제 | NavFn | Hybrid-A* (최종) |
|---|---|---|
| 왼쪽 계단 오르기 (18.8 m) | 도착 69 s | 도착 65 s |
| 서쪽 입구로 들어가 오른쪽 계단 위까지 (19 m) | **실패 107 s**: 입구 1.5 m 안에 85 s, 앞뒤 뒤집힘 22번, (5.9, 23.1)에서 방향 21°로 끼임(`all 2000 trajectories collide`, `Controller patience exceeded` 34회) | 도착 78 s: 입구 1.5 m 안 13 s, 뒤집힘 2번, 선 시간 0 s |
| 동쪽 입구로 들어가 (10.0, 23.4)까지 (7 m) | 달리지 못함(앞 과제에서 끼임) | 도착 31 s: 입구 1.5 m 안 10 s, 뒤집힘 0번 |
| 통로 안에서 되돌아 오른쪽 계단 아래로 | 달리지 못함 | **실패 79 s**: 3.0 m 후진하다 (12.8, 23.6)에서 방향 −151°로 벽에 끼임 |

- 앞선 NavFn 주행(지도 `cur1217c`, 13:58)의 같은 서쪽 입구 구간은 도착 110 s, 입구 1.5 m 안 47 s, 뒤집힘 18번이었다. NavFn 2회 모두 입구에서 버벅였고(1회 실패), Hybrid-A* 2회(첫 판 포함)는 모두 13 s에 지났다. NavFn 주행에서 로봇은 입구 모퉁이에서 +0.20 m/s 명령을 받고도 20 s 넘게 움직이지 못했다(몸이 모퉁이에 닿은 것으로 보이나 접촉 자체는 확인하지 않았다).
- 기동 문제 두 가지(계획기와 무관): 14:52 기동은 ④의 지도 로더 경합으로 전 목표 실패, 15:09 기동은 `nav_live.sh`의 "simulator not publishing"으로 실패해 다시 띄웠다.
- Hybrid-A* 최종판의 호출 673회: 경로 채택 523회, 경로 없음 73회(거의 전부 "시작 칸 lethal", 최대 반복 초과 4회), "되돌아 도는 원"으로 버림 77회(전부 마지막 과제).
- 계획 시간(5 s마다 한 줄 남긴 표본 33개): 중앙값 5 ms, 90 % 67 ms, 최대 373 ms(14 m 넘는 경로). 최대 반복 초과는 한 번에 약 0.49 s. 계획기 루프가 3 Hz(재계획 주기) 아래로 떨어진 경고 10줄, 최저 0.95 Hz. 버려지는 40 m 경로를 찾는 동안(마지막 과제)은 약 2 Hz였다.

**⑥ 마지막 과제의 실패 (Hybrid-A*로 풀리지 않음, 고치지 않음)**

- 통로 폭 1.65 m가 costmap 발자국의 대각선 1.73 m(1.61 × 0.62 m)보다 좁아 통로 안에서는 제자리로 돌 수 없다. Hybrid-A*(전진만)는 통로를 서쪽으로 빠져나가 돌아오는 40 m 경로만 찾았고, 규칙대로 버려졌다. 그래서 로봇은 NavFn 경로를 따라 −0.20 m/s로 후진했고, 3 m 뒤 몸이 29° 틀어져 벽에 끼었다(그 동안 따라간 경로는 NavFn 것임을 기록에서 확인).
- NavFn만으로 같은 과제를 돌린 기준은 없다(기준 주행이 서쪽 입구에서 끼어 출발점에 가지 못했다). 그러니 "Hybrid-A*여서 실패했다"도 "NavFn이어도 실패한다"도 확정하지 못했다.
- 후보: 후진을 포함하는 탐색(`REEDS_SHEPP`)으로 "후진으로 빠져나가는 경로"를 계획하게 하거나, 돌 수 있는 넓은 곳까지 가서 도는 경로를 허용(`hybrid_detour_max`를 과제별로)하는 것. 둘 다 시험하지 않았다.

- 원인은 17.38에서 따로 측정했다(같은 조건으로 다시 달리면 통과하기도 한다).

**⑦ 확인하지 못한 것 / 한계**

- 주행은 계획기마다 1회씩이고 MPPI는 무작위 표본을 쓴다. 시뮬레이터만. 실기 Nav2 파라미터(NAVI)는 바꾸지 않았다.
- 통로 안에서는 호출의 약 1/3(123회 중 43회)이 "시작 칸 lethal"로 NavFn 경로를 쓴다. 두 계획기의 경로가 번갈아 나가는 것이 흔들림을 만드는지는 따로 재지 않았다(이번 주행에서 통로 안 정지는 0 s).
- 긴 경로의 계획 시간(최대 0.49 s)은 줄이지 않았다. `max_iterations`를 낮추면 묶을 수 있지만 입구 진입 시점(남은 경로 10~14 m)의 경로까지 잃을 수 있다.
- `wall_cross: avoid`·막힌 계단 가정 계획과 Hybrid-A* 경로의 조합은 `log` 설정에서만 돌았다. `cost_penalty` 등 Smac 값은 기본값 그대로다.
- 하니스 회귀(12-17 15시, 계획기 변경 뒤 `plain_planner` 기본값 navfn, 지도 `mapped_hs`, 4과제 1회씩): `fto201` 통과 3/3, `fto208` 통과 2/2, `fto202`는 막힌 계단을 거절해 0/3(`flight_blocked_no_detour`, 의도한 동작), `cxd403o`는 4/4 도착에 `FP_MEM 0.40 m²` 판정(이전 주행들과 같은 판정, 0.39~0.52). 바뀐 것 없음.

### 17.38 통로 안 되돌아가기 실패의 원인 (2026-12-17 오후, 원인만 확인, 고치지 않음)

17.37 ⑥의 실패를 같은 조건(지도 `cur1217d`, `plain_planner: hybrid`, 같은 코스)으로 한 번 더 달리며 로컬 코스트맵과 발자국을 1초마다 저장했다. **두 번째 주행은 통과했다(110 s).** 그림: `docs/img/corridor_turnback_1217.png`.

**① 통로와 발자국 (측정)**

| 항목 | 값 |
|---|---|
| 벽 사이 폭, 2D 스캔 점 기준 (x 10~13) | 1.38~1.51 m |
| 로컬 코스트맵 lethal 사이 폭 | 1.10~1.35 m (벽마다 0.12~0.16 m 안쪽, x 12.5부터 남쪽으로 넓어짐) |
| 중심 비용 253 미만인 띠 | 0.35~0.40 m |
| 코스트맵 발자국 | 1.62 × 0.64 m (대각선 1.74 m, 몸은 1.30 × 0.56 m) |
| 가운데에 있을 때 발자국이 닿는 각 | 코스트맵 lethal ±17°, 스캔 벽 30° |

제자리 회전은 못 하고, 통로 끝(x 13.4)까지 3.5 m를 후진해야 하는 구간이다.

**② 두 주행의 차이**

| | 실패 (15:02) | 통과 (15:25) |
|---|---|---|
| 출발 직후 회전 명령 | +0.18 rad/s | −0.13 rad/s |
| 후진 중 틀어진 각 (x 10.4~11.8) | +10~+13° (뒤쪽이 북쪽 벽으로) | −8~−13° (뒤쪽이 남쪽으로) |
| 옆으로 밀린 거리 | 북쪽 0.29 m | 0.1 m 안 |
| x 12.4 / 12.6 / 12.8 | +18° / +20° / +29° | −19° / −19° / −18° |
| 끝 | 뒤 오른쪽 모서리가 북쪽 벽에 닿아 정지, 58 s 뒤 목표 실패 | x 13.4에서 남쪽으로 돌아 나가 도착 |

- 실패 주행의 정지 순서: 스캔 점이 발자국 사각형 안으로 들어옴(base 좌표 (−0.60, −0.28), 뒤 오른쪽 모서리) → collision monitor `PolygonStop` → 코스트맵 발자국 비용 254 → MPPI "all 2000 trajectories collide, first collision at step 0" → `Controller patience exceeded` → BT 복구(코스트맵 지우기 + 5 s 대기)만 4번 돌고 목표 실패.
- `ObstaclesCritic` escape는 한 번 켜졌으나(15칸 접촉) 궤적이 전부 충돌로 남았다. 이 BT에는 BackUp이 없다(계단에서 뒤로 내려가지 않게 뺀 것).

**③ 원인**

1. **"후진으로 곧게 나간다"를 아는 층이 없다.** NavFn 경로에는 방향이 없고, Hybrid-A*(전진만)는 40 m 우회만 찾아 버려진다. MPPI는 `PathAngleCritic`(forward_preference, 5.0)과 `PreferForwardCritic`(5.0) 때문에 뒤로 가는 내내 돌아서려 하고, 벽이 허용하는 만큼(10~13°) 틀어진 채 후진한다.
2. **어느 쪽으로 트는지는 출발 순간에 우연히 정해진다.** 경로 방향이 정확히 등 뒤라 양쪽 비용이 같고, 한번 튼 쪽이 끝까지 유지된다. 남쪽이면 출구가 열려 있어 통과하고, 북쪽이면 닫힌 벽이다.
3. **틀어진 채 후진하면 옆으로 간다.** 12°면 1 m에 0.21 m다. vy로 되돌리는 명령은 나왔지만 모자랐다.
4. **닿은 뒤에는 빠져나올 동작이 없다.** 현재 자세의 발자국이 lethal이면 MPPI는 명령을 내지 못하고, 복구는 기다리기뿐이다.
5. 거드는 것: 코스트맵 통로가 스캔 벽보다 0.15~0.35 m 좁고, 발자국이 몸보다 0.32 m 길다.

- 이 구간에서는 Hybrid-A* 경로가 버려져 NavFn 경로로 달렸다. 그러니 NavFn 설정이어도 조건은 같다(추론, NavFn만으로 이 구간을 달려 보지는 않았다).

**④ 대안 (구현하지 않음)**

- 계획기: 후진을 포함하는 탐색(`REEDS_SHEPP`)으로 "후진으로 나가 넓은 곳에서 돈다"를 경로에 담고, MPPI가 경로의 방향을 따르게 한다(`use_path_orientations`).
- 제어기: 양옆 여유가 발자국이 돌기에 모자란 곳에서는 전진 선호 벌점을 끄고 통로 축에 맞춰 후진한다.
- 복구: 발자국이 lethal에 닿으면 왔던 궤적을 되짚어 나온다.

**⑤ 확인하지 못한 것**

- 주행은 실패 1회, 통과 1회뿐이다. "트는 방향이 성패를 가른다"는 이 두 번과 통로 형상에서 나온 결론이다.
- 몸이 실제로 벽에 닿았는지는 보지 않았다. 정지는 몸보다 큰 발자국 기준이다.
- escape가 왜 빠져나오지 못했는지는 따로 분석하지 않았다.
- 통과 주행의 로봇 자세는 발자국 토픽(1 Hz)에서 얻었다(그 주행의 기록기는 TF를 받지 못했다).

### 17.39 계획기 연산 비용: NavFn 대 Hybrid-A*, PC와 Jetson Orin NX (2026-12-17 오후)

소유자 요청: Hybrid-A*가 기존 A*(NavFn)보다 CPU와 연산 시간을 얼마나 더 쓰는지, Orin NX에서 전체 스택을 돌린 상태로 잰다. 그림: `docs/img/planner_cost_orin_1217.png`.

**① 재는 방법**

- 계획기에 기록을 넣었다: `level_route.timing_log: <csv>`(기본 없음). 검색마다 한 줄(`plain` = 평면 요청, `leg` = 층 경로의 구간, `total` = `createPlan` 전체)에 wall 시간과 계획기 스레드의 CPU 시간(`CLOCK_THREAD_CPUTIME_ID`), 경로 길이, Hybrid-A* 결과(`used`·`loop`·`none`·`end`)를 적는다. Smac 검색은 한 스레드라 스레드 CPU 시간이 검색 비용이다.
- `plain_planner: hybrid`에서는 같은 요청에 NavFn을 먼저, 이어서 Hybrid-A*를 돌리므로 한 주행 안에서 두 검색을 같은 요청으로 비교한다. 즉 Hybrid-A* 설정의 비용은 NavFn 비용에 **더해진다**.
- 전체 CPU는 `/proc`를 1 s마다 읽었다(스크래치 `cpu_sample.py`), 보드는 `tegrastats`도 같이.

**② 조건**

- PC(x86 24코어): 시뮬레이터 주행 1회(`nav_live.sh`, 지도 `cur1217d`, 통로 코스 4과제, 모두 도착), Hybrid-A* 설정.
- Orin NX(8코어, JetPack R36.5): 별도 작업공간 `~/navi_ws_1217`에 NAVI dev 23ad943(v2.3.0) + navi_nav2 chang_feature 작업본 + elevation chang_feature 작업본을 빌드(47개 패키지 21분, elevation 단위 시험 271개 통과). 보드의 기존 `~/navi_ws`(thailand 빌드)는 건드리지 않았다.
- 보드 주행은 1F bag 재생이다: localization(NAVI) + elevation(`haechi_nav.launch.py`, 규칙 켬) + Nav2(층 경로 계획기) 전부를 띄우고 bag이 센서를 대신한다. 목표는 기록 경로의 45 s 앞 지점을 계속 준다. **로봇은 bag이 움직이고 Nav2 명령은 쓰이지 않는다.** 그래서 목표 446개 중 437개가 곧 중단됐다(계단 위 등에서 MPPI가 "모든 궤적 충돌", 사람이 따라 걷는 실제 데이터). 계획기에는 주행과 같은 종류의 요청이 초당 2회쯤 들어간다.
- 같은 bag을 두 번 재생했다(Hybrid-A* 설정, NavFn 설정). 두 번 다 위치추정은 기록 경로에서 평균 0.12 m(최대 0.26 m), TF 지연 평균 0.13~0.16 s.
- 보드에 SAM-TP 엔진이 없어 `use_semantics:=false`다. 실기 전체에서 그 GPU 부하가 빠져 있다. 보드 GPU 사용은 평균 8 %였다.

**③ 결과: 검색 1회** (Hybrid-A* 설정 주행의 같은 요청, CPU 시간)

| | PC NavFn | PC Hybrid-A* | Orin NavFn | Orin Hybrid-A* |
|---|---|---|---|---|
| 검색 수 | 1178 | 1013 | 1024 | 716 |
| 중앙값 | 3.8 ms | 5.2 ms | 7.7 ms | 17.8 ms |
| 상위 10 % | 4.7 ms | 136 ms | 10.2 ms | 110 ms |
| 최대 | 10 ms | 490 ms | 79 ms | 2029 ms(제한 2 s) |
| 100 ms 초과 | 0 | 123(12 %) | 0 | 76(11 %) |
| 1 s 초과 | 0 | 0 | 0 | 22(3 %), 그중 12회는 제한 2 s 도달 |

- Orin의 경로 길이별 Hybrid-A* 중앙값 / 상위 10 %: 0~5 m 14 / 19 ms, 5~10 m 16 / 31, 10~15 m 32 / 101, 15~25 m 21 / 192, 25 m 이상 18 / 1494. NavFn은 모든 구간에서 중앙값 6~14 ms.
- 느린 검색은 "몸이 그 길을 못 따라가는" 요청이다. Orin에서 1 s를 넘은 22회는 경로 없음 12, 채택 9, 우회라 버림 1이다. 경로 없음과 버림은 결과를 쓰지 않는데 Hybrid-A* CPU의 40 %(69 s 중 28 s)를 썼다.
- `createPlan` 전체(Orin): NavFn 설정은 중앙값 20 ms, 최대 264 ms. Hybrid-A* 설정은 중앙값 43 ms, 상위 10 % 239 ms, 1 s 초과 15회, 2 s 초과 10회, 최대 6.4 s(구간 여러 개가 각각 제한에 걸린 요청). 그동안 새 경로가 나오지 않는다. 계획 횟수는 2.52 → 1.86 Hz로 줄었다.

**④ 결과: CPU 사용** (Orin, 같은 bag 두 번)

| | NavFn 설정 | Hybrid-A* 설정 |
|---|---|---|
| 계획 검색(계획기 스레드, 코어 1개 기준) | 4.8 % | 29.8 %(NavFn 3.3 + Hybrid-A* 26.5) |
| `nav2_container` | 89 % | 111 % |
| 보드 전체(8코어 = 800 %) | 424 %(53 %) | 445 %(56 %) |
| elevation_mapping_node / terrain_global_node / laserMapping | 59 / 57 / 51 % | 59 / 57 / 51 % |
| 전력 | 12.5 W | 12.7 W |
| 제어 주기(20 Hz) 누락 경고 | 896회 | 829회 |

- Hybrid-A*는 코어 1개의 약 1/4을 더 쓴다(보드 전체로는 +3 %p). 다른 노드의 CPU와 위치추정 정확도는 달라지지 않았다.
- PC에서는 같은 설정이 코어 1개의 11.8 %(NavFn 1.6 + Hybrid-A* 10.2)였다. Orin은 NavFn 검색이 2.0배, Hybrid-A* 중앙값이 3.4배 느리다.

**⑤ 제한 시간을 줄이면** (Orin 기록으로 계산만 함, 주행으로 확인하지 않음)

| `hybrid.max_planning_time` | 잃는 채택 경로(578개 중) | Hybrid-A* CPU(코어 1개 기준) |
|---|---|---|
| 2.0 s(지금) | 0 | 27 % |
| 1.0 s | 9(1.6 %) | 21 % |
| 0.5 s | 17(2.9 %) | 16.5 % |
| 0.3 s | 28(4.8 %) | 13.6 % |

제한에 걸리면 NavFn 경로가 나가므로(지금도 같은 대체 동작) 잃는 것은 "Hybrid-A* 경로 대신 NavFn 경로"다. 이 안은 시험하지 않았다(아래 ⑧의 결정으로 필요 없어짐).

**⑥ 부수 관찰**

- 제어 주기 누락은 계획기와 무관하게 두 주행 모두 830~900회(주기의 약 17 %)였다. 다만 bag 재생에서는 MPPI가 실패 후 재시도하는 주기가 많아(130~150회) 실제 주행의 값으로 볼 수 없다. 실제 주행 조건에서 따로 재야 한다.
- DDS 혼선(내 실수): 보드 첫 주행을 PC 라이브 스택과 같은 도메인(141)에서 돌렸다. `ROS_LOCALHOST_ONLY=1`이어도 SLAM의 FastDDS 설정(`navi_indoor/config/fastdds.xml`, 인터페이스 제한 없는 UDP)은 밖으로 나가서, PC의 SLAM이 보드의 bag 데이터를 받고(오류 27,903줄, 위치추정 정지) 보드의 SLAM은 시뮬레이터 데이터를 받았다(위치가 14~29 s 늦음). 그 주행은 버렸고, 보드는 도메인 151로 다시 돌렸으며 PC 스택은 재시작했다. 두 기계가 한 네트워크에 있으면 도메인을 겹치지 않는다.

**⑦ 확인하지 못한 것**

- 설정마다 1회씩이다. bag 재생이라 로봇이 Nav2 명령대로 움직이지 않는다(요청의 종류는 주행과 같지만 목표가 자주 중단된다).
- 시맨틱(SAM-TP) 없이 쟀다. 실기 센서 드라이버(`navi_lidar`)도 돌지 않았다(bag이 대신함).
- Smac 2D와 Lattice는 재지 않았다. `REEDS_SHEPP`(후진 포함)도 재지 않았다. 탐색 공간이 커지므로 Hybrid-A*보다 느릴 것으로 예상만 한다.

**⑧ 소유자 결정 (2026-12-17 오후)**

- Hybrid-A*는 사용하지 않는다(실행 시간이 너무 길다). 기본값 `plain_planner: navfn` 그대로이고 실기 파라미터는 처음부터 바꾸지 않았다.
- 남는 것: 계획기의 시간 기록(`level_route.timing_log`)과 기본 꺼진 Hybrid-A* 선택 사항. 통로 입구 버벅임(17.37 ①)과 통로 안 되돌아가기(17.38)는 계획기를 바꾸지 않는 방법으로 다시 풀어야 한다.

### 17.40 통로 왕복 100회와 서쪽 입구 끼임의 원인 (2026-12-17~18, 원인만 확인, 고치지 않음)

소유자 요청: 위층 통로를 100번 왕복하고 결과를 보고, 이어서 서쪽 입구 진입 문제의 원인 분석. 시뮬레이터 `ds1027_1f`, 지도 `cur1217d`, 라이브 스택(NavFn + MPPI, 설정 그대로). 서쪽 목표 (2.70, 22.40, 180°) ↔ 동쪽 목표 (16.60, 23.40, 0°). 원자료·로그·도구: `~/data/ds1027_1f_isaac/out/corridor_shuttle_1217/`(README 참고).

**① 왕복 결과 (편도 199회, 11회차는 기록기 교체로 무효)**

| 방향 | 편도 | 도착 | 실패 | 시간 중앙값 | 상위 10 % | 최대 |
|---|---|---|---|---|---|---|
| 동쪽으로 | 100 | 94 | 6 | 50.5 s | 68.0 s | 212.8 s |
| 서쪽으로 | 99 | 98 | 1 | 50.4 s | 60.1 s | 141.8 s |

- 실패 7회는 전부 서쪽 입구. 10·34·40·84·174회차는 입구 앞에서 앞뒤로만 오가다 300 s 제한, 175·176회차는 174회차가 남긴 자세(코가 북쪽 벽 모서리 안)에서 충돌 감시 STOP이 후진까지 막아 갇힘. 176회차 뒤에는 소유자 승인으로 `/cmd_vel`에 후진 0.2 m/s를 직접 넣어 0.5 m 빼냈다.
- 끼임(10 s 동안 0.25 m 미만 이동) 31번: 서쪽 입구 22(동쪽으로 21), 동쪽 입구 9(전부 서쪽으로, 전부 빠져나옴), 통로 안 0.

**② 끼는 조건: 몸이 40° 넘게 틀어진 채 입구에 닿을 때** (그림 `docs/img/west_mouth_cause_1218.png`)

- 동쪽으로 가는 편도 97회(부분 편도 3회 제외)는 출발 때 도는 방향에 따라 길이 둘로 갈린다. 출발 때 몸 방향이 188~194°이면 반시계로 돌며 북동쪽으로 뒷걸음해 입구 2.5 m 앞에서 통로 축에 올라선다(24회, 끼임 0). 171~193°이면 시계 방향으로 돌아 남쪽으로 부풀었다가 비스듬히 올라온다(73회: 통과 53, 10 s 넘게 끼임 20, 그중 실패 5).
- 입구 0.4 m 앞(x 5.4)에서 몸이 통로 축과 이루는 각도: 30° 미만 7회는 지체 0, 40° 이상 45회 중 17회가 입구 구간에서 20 s 넘게 지체.
- 로컬 costmap에서 몸 윤곽(1.61 × 0.64 m)이 lethal에 닿지 않는 최대 각도: 몸 중심 x 5.6까지는 제한 없음, x 5.8부터 경로 선 위 19°(옆으로 비켜도 27°). 통로의 lethal 사이 폭 1.34 m. 0.2 m 사이에 30° 넘게 돌아야 한다.
- 계획된 경로는 x 4.8에서 40°, 5.2에서 29°, 5.6에서 11°로 굽어 문제가 없다. 몸은 x 4.5에서 56~60°로 경로 방향보다 20~30° 더 틀어져 따라온다. (12-17 보고의 "경로가 입구 앞에서 크게 꺾인다"는 부정확했다.)

**③ 몸이 틀어진 채 오는 이유**

- `PathAngleCritic`은 몸 방향과 앞 경로 점 방향의 차이가 `max_angle_to_furthest` 1.0 rad(57°)를 넘을 때만 벌점을 준다(코드 `path_angle_critic.cpp`: 그 아래면 바로 return). `PathAlignCritic`은 위치만 본다(`use_path_orientations: false`). Omni 모델이라 옆걸음으로 경로를 따라갈 수 있다.
- 측정: 출발 회전(−0.40 rad/s)은 출발 6.8 s 뒤 몸 방향 70°(경로 방향 36°, 차이 33°)에서 끝난다. 그 뒤 회전은 −0.1 rad/s 안팎.
- 12-15의 [17.21·17.22] 옆걸음 측정과 같은 설정 탓이고, 그때 하니스 ftr208 side의 "축과 57~60°, 회전 명령 0, ±0.2 m/s 앞뒤만"(원인 미확인)과 같은 모습이다.

**④ 입구 앞에서 돌지 않는 이유 (기록을 늘린 재주행, 150 s 제한에 138 s 끼인 편도 1건)**

- 끼인 동안 제어기 원래 출력(`/cmd_vel_nav`): 속도 중앙값 0.09 m/s(98 %가 0.2 미만), 회전 중앙값 0.03 rad/s(77 %가 0.05 미만). 속도 하한이 이것을 ±0.2 m/s로 키우고, 0.05 rad/s 미만 회전은 smoother deadband가 0으로 만든다 → 몸 방향 56°(48~59°)를 유지한 채 몸 축을 따라 앞뒤 0.28 m, 4.7 s 주기.
- 그 자리에서 시계 방향 36° 회전은 표본의 71 %에서 lethal에 닿지 않았다(중앙값으로 12°까지 돌 수 있음). 앞으로 0.2 m는 63 %에서 lethal. 막혀서 못 도는 것이 아니다. 끼는 자세에 세워 놓고 동쪽 목표를 주면 6 s에 뒤로 빠지며 돌아 들어간다.
- 끼인 동안 몸 방향과 앞 경로 점(0.5 m) 방향의 차이는 중앙값 31°, 최대 52° → `PathAngleCritic`은 내내 꺼져 있다. 입구 주변은 몸 윤곽 비용이 어느 각도든 253이라 `ObstaclesCritic`도 각도를 구별하지 못한다.
- 표본이 볼 수 있는 회전: `wz_std` 0.25 rad/s, 56 × 0.05 s, 시간마다 독립인 잡음 → 2.8 s 동안 ±5.4°(표준편차). 필요한 회전은 30° 이상이라, 지금 계획에 회전이 들어 있지 않으면 표본 2000개 중 "돌면 들어간다"를 보여 주는 것이 없다(내 계산, 제어기 내부 비용은 직접 기록하지 않았다).
- 빠져나온 15번은 전부 몸이 55° → 30°로 돈 직후(직전 6 s 평균 회전 −0.13 ~ −0.24 rad/s).

**⑤ 오래 가는 이유**

- progress checker(10 s 안에 0.12 m)는 앞뒤 0.28 m 왕복을 진행으로 본다. 끼인 편도의 로그에 "Failed to make progress"·복구 동작이 한 줄도 없다.

**⑥ 따로 본 것**

- `terrain_speed_limit`의 `side_back`(추정 |vy| > 0.10 또는 후진) 0.30 m/s 제한이 주행 내내 켜졌다 꺼졌다 한다(이 실행 로그에 9,723번). 통로 직진 중에도 대부분 켜져 있어 통로 속도가 0.30 m/s이고, MPPI의 회전 한도도 0.8 → 0.4 rad/s로 같이 줄어든다. 끼임의 원인은 아니다(접근 중 회전 명령은 0.06~0.15 rad/s로 한도보다 훨씬 작다).
- 편도 기록의 참값 자세(`tx, ty`)는 base_link보다 몸 방향으로 약 0.28 m 뒤다. 지도와 겹칠 때는 TF 자세를 쓴다.
- 동쪽 입구의 끼임 9번(서쪽으로 갈 때)과 충돌 감시 갇힘은 이 절에서 분석하지 않았다.

**⑦ 하지 말 것 / 방향**

- `max_angle_to_furthest`를 전역으로 0.35 rad로 낮추는 것은 12-15에 실패했다(계단 발치에서 LaneAlign entry guard와 충돌, 17.21). 단 그 시험은 `vy_max` 0.3을 함께 바꿨고 `flight_skirt_foot`이 0.5이던 때였다. 20°만 단독으로, 지금 설정(foot 1.2)에서는 시험한 적이 없다(12-18 정정: 앞서 "다시 시도하지 않는다"고 적은 것은 근거가 그 조합에 한정된다).
- **12-18 시험(통로만, 값은 시험 뒤 1.0으로 복원):** 실행 중인 `max_angle_to_furthest`만 0.35로 바꿔 통로 왕복 6회. 동쪽행 6회 모두 남쪽 길이었고, 같은 길의 기준 73회와 비교하면 x 5.4에서 몸 각도 43.2° → 28.1°(22~33°), x 5.8에서 39.5° → 16.3°(14~20°), 입구 구간(x 5.0 → 6.6) 9.5 s → 6.5 s(4.9~7.1 s; 기준은 34회가 10 s 초과, 시험은 0회), 편도 51.4 → 47.6 s, 명령 기준 옆걸음 3.2 → 2.1 m, 총 회전량은 같음(293° → 291°). 서쪽행 5회(동쪽 입구)도 지체 0. 한계: 6회로는 실패율(기준 5/73)이 없어졌다고 말할 수 없고(우연히 0일 확률 65 %), x 5.8의 최대 20°는 입구 한계(경로 선 위 19°, 옆으로 비켜 27°)에 여유가 거의 없다. 길 선택(남쪽 길)은 그대로다. 계단·다른 평지는 시험하지 않았다. 그림 `docs/img/pa20_trial_1218.png`, 기록 `~/data/ds1027_1f_isaac/out/corridor_shuttle_1217/trial_pa20/`.
- **12-18 계단 시험(같은 건물 환경, 조건당 1회, 값은 시험 뒤 1.0):** 오른쪽·왼쪽 계단(각 일직선 3구간, 폭 2.25~4.1 m)을 내려가고 올라가는 4구간 + 통로 2구간. 20°·57° 모두 6구간 도착. 계단 4구간 시간 20° 70.3 / 53.3 / 58.1 / 41.5 s, 57° 96.4 / 51.5 / 56.8 / 41.9 s. 몸이 계단 구간에 걸친 동안 축과의 어긋남 최대 20° 6.6~10.1°, 57° 3.8~11.8°; 10° 넘은 시간 합 0.1 s 대 0.6 s. 2 s 이상 정지 20° 0회, 57° 1회(2.8 s). 로그에 진행 실패·출발점 충돌·경로 없음 0건(양쪽). 오른쪽 내려가기는 두 조건 모두 맨 위 구간(y 19.3)에서 머뭇거렸다(20° 약 12 s, 57° 약 42 s): 계획기 fallback(`no_room`·`flight_blocked`·`start_level_unknown`)과 계단 위 장애물 표시가 겹친 12-17부터의 현상이고, 두 값의 차이인지는 1회로는 알 수 없다. 한계: 이 계단은 축 방향으로 접근하는 넓은 일직선 계단이다. 12-15에 실패한 조건(발치에 옆에서 붙기)과 좁은 계단·ㄱ자 계단참·경사로는 하니스 26과제에 있고, 20°로는 돌리지 않았다(라이브 스택이 프로세서 15개 이상을 써서 함께 돌릴 수 없음). 그림 `docs/img/stairs_pa20_1218.png`, 기록 `~/data/ds1027_1f_isaac/out/stairs_pa20_1218/`.
- **12-18 하니스 회귀(20°, 라벨 `p20`, 61과제 중 32과제에서 사용자 지시로 중단):** 조건은 12-16 기준(`g05`~`g07`)과 같고 `max_angle_to_furthest`만 0.35. 발치 옆·뒤 접근 14과제는 모두 도착, 비뚤게 걸친 시간 0 s(12-15 실패 조건은 재현 안 됨). 회귀 18과제 중 문제 2건: ① ㄱ자 계단참 `cxn402`를 내려갈 때 계단참 체류가 15 s → 29·34·54·168 s로 늘고 왕복 3회 중 1회는 도착 실패(대기 지점에 닿기 전에 모퉁이를 가로질러 축에서 0.5 m 벗어난 곳에 서고 회전 명령이 이어지지 않음), ② `cxd406` 왕복에서 경사로 발치 진입 때 몸이 27.9° 틀어져 1.2 s 걸침(기준 1.5°, 0 s). 나머지는 주행 시간 ±6 s, 진입 각도 10° 미만. 실행하지 않은 것: 경사로 8과제(`fwr305`~`308` round/side), 좁은 지형 21과제, 지금 빌드의 57° 대조, 통로·건물 계단 추가 반복. 결론: 20°는 장점만 있지 않다. 값은 1.0 그대로. 자료 `~/data/guard_envs/p20_1218/`.
- 후보(미구현, 소유자 결정 대기): 좁은 입구 앞에서만 몸을 경로 방향에 맞추게 하는 규칙, 앞뒤 왕복을 정체로 판정해 제자리 정렬을 시키는 복구, 경로를 입구 앞에서 통로 축으로 곧게 들어오게 하는 것.

### 17.41 서쪽 입구에서 충돌 감시에 갇히는 원인 (2026-12-18, 원인만 확인, 고치지 않음)

소유자 요청: 17.40에 이어 "충돌 감시에 갇히는 문제"(왕복 174~176회차)의 원인 분석. 기존 편도 기록·로그, 코드, 그리고 시뮬레이터 재현 1건(스캔·충돌 감시 상태·로컬 costmap·제어기 원래 출력 기록)으로 확인했다. 그림 `docs/img/cm_lock_cause_1218.png`, 기록·도구 `~/data/ds1027_1f_isaac/out/corridor_shuttle_1217/analysis_cm_lock/`.

**① 무슨 일이 있었나 (174회차, 측정)**

- 17.40의 앞뒤 왕복 중이었다. 전진 51번 가운데 마지막을 뺀 나머지는 전진 명령이 길어야 2.3 s(중앙값 1.7 s)였고 같은 곳에서 끝났다. 마지막 한 번만 3.4 s 이어져 그중 가장 깊었던 것보다 0.21 m 더 들어갔다.
- 그 마지막 1.1 s 동안 충돌 감시 APPROACH가 속도를 0.20 → 0.08 m/s로 줄였지만, 제어기+하한 쪽 명령은 계속 +0.20 m/s였다. 후진 명령(−0.20)은 STOP 0.15 s 전에 나왔고 STOP이 0으로 만들었다.
- 그 뒤 174회차 남은 65 s의 79 %, 175·176회차 300 s의 73 %가 STOP. STOP은 0.33 s(중앙값) 켜지고 0.12 s 꺼지기를 한 회차에 약 515번 반복했다. 175·176회차 600 s 동안 실제 위치는 2 cm 안에 머물렀다(참값).

**② 갇힌 자세에서 충돌 감시가 보는 것 (재현, 측정)**

- 실제 설정(`ros2 param dump /collision_monitor`): 정지 구역 x −1.04 ~ 0.82, y ±0.33 m(base_link). 몸 윤곽은 x ±0.805, y ±0.318이므로 정지 구역은 **앞 1.5 cm, 옆 1.2 cm**만 더 크다. 스캔 점이 4개 이상 들면 STOP. (실행 폴더의 `nav2_params.yaml`에 적힌 구역은 실제와 다르다.)
- 갇힌 자세에서 구역 안의 점은 x 0.74~0.82(중앙값 0.81), y 0.08~0.26 — 코 왼쪽 앞의 벽 모서리가 구역 **앞 경계에 걸쳐** 있다. 점 수는 1~8개(3개 97번, 4개 183번, 5개 193번)로 기준 4개 주위를 오가서 STOP이 61 s에 83번 켜졌다 꺼졌다.
- APPROACH는 멈추게 하지 않는다. 코드: 충돌까지 1.5 s가 남도록 속도를 `거리/1.5`로 줄일 뿐이다(재현에서 0.20 → 0.13 → 0.01 m/s). 그래서 위에서 전진 명령이 이어지면 코가 벽에 닿을 때까지 들어가고, 그때 STOP이 걸린다.
- 지도의 벽(lethal)은 스캔이 보는 벽면보다 약 0.1 m(6~13 cm) 몸 쪽으로 나와 있다. STOP이 걸렸을 때 몸 윤곽 안에 lethal 칸이 이미 17~28개(174회차 로그 23개) 있었다.

**③ 빠져나오지 못하는 이유 — 세 겹 (각각 단독으로도 막는다)**

1. **STOP은 방향을 보지 않는다.** `collision_monitor_node.cpp` `processStopSlowdown`: 구역 안 점이 기준을 넘으면 세 축 명령을 모두 0으로 한다. 벽에서 멀어지는 후진도 0이 된다(174회차에서 −0.20 m/s가 0이 된 것을 기록으로 확인).
2. **STOP 동안 주행이 통째로 대기한다.** BT(`navigate_to_pose_w_replanning_and_recovery_stairs.xml`)의 `IsHeldByCollisionMonitor`가 STOP이면 경로 계산·추종을 내리고 기다린다. progress checker도 멈춘다("Progress clock paused"). 후진 복구(BackUp)는 계단에서 뒤로 내려가는 위험 때문에 BT에서 빠져 있다. 그래서 실패도 복구도 일어나지 않는다(재현 62 s: 대기 83번, 재개 82번, 새 추종 목표 83번).
3. **STOP이 꺼진 틈(중앙값 0.16 s, 최대 1.0 s)에도 제어기가 명령을 못 낸다.** 로그: 매 주기 "all 2000 trajectories collide … first collision at step 0"(재현 62 s에 실패 210주기, 175회차 1,651주기). 제어기 원래 출력이 0이 아닌 시간은 2.2 %.
   - 몸 윤곽이 lethal 칸에 걸쳤을 때 빠져나오게 하는 escape 규칙(17.7·17.17)은 켜져 있었다(걸친 칸 3~20개 ≤ 한도 40).
   - 이 규칙은 칸마다 "가장 얕았던 깊이 + 2 cm"보다 깊으면 충돌로 본다. 그런데 서 있는 동안 위치 추정이 몸 축 방향으로 표준편차 1.4 cm, 범위 9 cm 흔들린다(참값은 0.45 cm). 기준 깊이는 흔들림의 가장 얕은 값으로 내려가고, 보통 자세는 그보다 2 cm 넘게 깊어 출발점부터 충돌이 된다.
   - 기록한 자세·costmap으로 규칙을 다시 계산: 출발점 충돌 92 %(처음 2 s 24 %, 5 s 뒤 95 %). 자세를 중앙값에 고정하면 0 %. (재계산이고, 제어기 내부 값을 직접 기록한 것은 아니다.)
- 로봇이 물리적으로 낀 것은 아니다. `/cmd_vel`에 후진 0.2 m/s를 직접 넣으면 3.5~4.2 s에 0.5 m 빠진다(12-18 두 번).

**④ 왜 그 한 번만 깊이 들어갔나 (일부 추정)**

- 측정: 갇히지 않은 끼임 기록(17.40의 138 s)에서는 몸 윤곽이 lethal 칸에 걸친 costmap이 284장 중 4장(최대 2칸)뿐이다. 평소 전진은 지도의 벽에 닿기 전에 끝난다.
- 측정: 174회차 로그의 "escape mode on for 1.0 s (23 lethal cells touched)"로 보면 escape 규칙은 후진 명령이 나오기 전 0.8 s 안에 (마지막으로) 켜졌다.
- 코드: escape 규칙은 처음 닿은 뒤 1 s 동안 기준 깊이를 "지금까지 가장 깊은 값"으로 올린다. 그동안은 주기마다 2 cm씩 더 깊어지는 경로가 충돌이 아니다.
- 추정: 그 1 s 동안 제어기의 작은 전진 출력을 속도 하한이 0.2 m/s로 키워 계속 밀어 넣었다. 시간(1.1 s)은 맞지만 174회차에는 제어기 원래 출력 기록이 없어 직접 확인하지 못했다.

**⑤ 따로 본 것**

- 정상 주행 중에도 STOP이 짧게(한두 주기) 걸린다: 199편도 중 172편도에서 480번(서쪽으로 갈 때 편도당 중앙값 5번, 동쪽 1번). 구역 안에 든 점은 107번 모두 로봇 기준 같은 자리(x 0.30~0.62, y 0.22~0.33 m, 왼쪽 앞)다. 벽이 아니라 로봇 자신의 일부(왼쪽 앞다리로 추정)가 스캔에 잡힌 것이다. 오른쪽 앞·뒤쪽 같은 자리에는 한 번도 없다. 편도 시간에는 차이가 없었다.
- `/scan_nav`의 틀 `odom_2d`는 로봇을 따라다니는 틀이고 base_link는 거기서 (0.230, −0.105) m다.
- 재현 첫 시도에서 "입구 앞 (5.71, 22.82), 57°" 목표는 150 s 안에 못 맞췄다. 위치는 왔지만 몸이 −150°인 채 앞뒤로만 오갔다(17.40과 같은 모습).

**⑥ 방향 (미구현, 소유자 결정 대기)**

- 갇힘은 17.40의 끼임에서 나온다(전진 51번 중 1번). 끼임을 없애는 것이 먼저다.
- 갇힘 자체: STOP이 벽에서 멀어지는 명령은 통과시키게 하거나, STOP이 오래 이어지면 평지에서만 제한된 후진을 하게 하는 것. escape 규칙의 허용 깊이(2 cm)를 위치 흔들림보다 넓게 하거나 기준을 최솟값이 아니게 하는 것. 셋 다 안전 장치를 바꾸는 일이라 소유자 결정이 필요하다.
- 로봇 자신의 다리가 스캔에 잡히는 것은 스캔 필터에서 그 자리를 빼는 것으로 따로 다룰 수 있다.

## 18. 미커밋 정리와 커밋 (2026-12-22)

- 상태: 설계대로 구현했다(구현·검토 기록은 18.9). 아래 18.1~18.8은 구현 전에 쓴 설계 그대로이고, 줄 번호는 정리 전 작업 트리 기준이다. 대상은 elevation `chang_feature` HEAD 2e3f349(수정 19, 새 파일 다수)와 Nav2 포크 `navi_nav2` `chang_feature` HEAD 0d138eb(V2.1.1, 수정 17, 새 항목 14)이다. 백업: `~/data/council_1222_backup/{elevation,navi_nav2}/`(status.txt, tracked.diff, untracked.tgz).
- 줄임말: `E/` = `/home/chang/navi_ws/src/elevation_mapping_cupy/`, `P/` = `E/elevation_mapping_cupy/`(패키지), `N/` = `/home/chang/navi_ws/src/navi_nav2/`, `NAVI/` = `/home/chang/navi_ws/src/NAVI/`. 줄 번호는 2026-12-22 작업 트리 기준이다. 단위는 m, s, m/s, rad/s다.
- 지키는 것: 새 지형 규칙 스위치의 기본값(off/log)과 안전 상수(명령 하한 0.2 m/s, 회전 하한 0.4 rad/s, 후진 한도 −0.2 m/s, 감속 하한)는 바꾸지 않는다. NAVI와 하니스는 고치지 않는다. push 하지 않는다.

### 18.1 결론
1. 지우는 것: elevation의 `tests/node_check_*.py` 2개, `plugins/cnn_traversability.py`, `docs/img/` 64개, 실험 스위치 `global_update_rate`(`map_msgs` 의존 포함), 중복 문서 `docs/nav2_descent_stall_brief.md`. navi_nav2 층 경로 계획기의 Hybrid-A*와 `timing_log`(`nav2_smac_planner` 의존 포함). `N/sites/`는 저장소 밖으로 옮긴다.
2. 나머지, 곧 검증 구성이 쓰는 코드와 시험은 모두 남긴다.
3. 기본값에서 바뀌는 동작은 다음과 같다. 두 분기 공통: MPPI 실패 처리(즉시 중단 → 0 속도로 0.3 s 버팀)와 진단 WARN 한 줄. elevation 분기에만: 명령·감속 하한, 후진 −0.2, 로컬 costmap 10 Hz, 전역 격자 lethal 30 s 잊기, 몸 평면 기울기, GridMap stamp, 궤적 통로 ±0.41 m. log 스위치는 격자, `/speed_limit`, `/scan_nav`를 바꾸지 않는다. 예외는 하나다: 낙차 기억이 확정한 칸은 잊지 않는다(안전 쪽).
4. 기본값으로 두 분기를 띄우는 데 필요한 코드 수정은 없다. 고칠 것은 삭제할 때 빌드가 깨지지 않게 하는 것(`-Werror`)과 CHANGELOG 정리다.
5. 속도 제한은 켜더라도 명령을 0.2 m/s 아래로 내리지 못한다. smoother 하한이 위로 올리기 때문이다. 대신 회전과 후진은 제한보다 빠르게 나간다(18.5).

### 18.2 A. 항목별 판정

**navi_nav2** (목록: `~/data/council_1222_backup/navi_nav2/status.txt` 1–31행)

| 항목 | 파일 | 판정 | 이유 | 근거 |
|---|---|---|---|---|
| MPPI 실패 재시도, PlannerException, 속도 제한 유지 | `nav2_mppi_controller/src/optimizer.cpp`, `include/nav2_mppi_controller/optimizer.hpp`, `include/nav2_mppi_controller/tools/lane_gates.hpp`(optimizer.cpp:30이 include), `test/optimizer_unit_tests.cpp` | 남김 | 모든 로봇의 즉시 중단을 고친다. 검증 구성이 쓴다 | design 414행(16.4), 610행, 663행(F5) |
| ObstaclesCritic footprint 게이트·탈출 | `critics/obstacles_critic.{hpp,cpp}`, `tools/footprint_escape.hpp`, `test/escape_test.cpp`, `test/critics_tests.cpp` | 남김 | 검증 구성이 쓴다(0.92, escape). 기본은 꺼짐이고, 꺼지면 upstream과 같은 경로다 | obstacles_critic.cpp:303–319(게이트 분기는 `gate_active_`일 때만), 17.3, 17.7 |
| `[diag]` 전 궤적 충돌 WARN | obstacles_critic.cpp:187–189, 207–211, 240–264 | 남김(이유) | 실기에서 "선 자세가 걸림"과 "앞 궤적만 걸림"을 가르는 유일한 줄이고, 실패 주기에만 돈다. 17장에서 유지하기로 했다. 기록 전용이라 삭제 기준에는 걸린다 → G2 | design 425, 610, 702행 |
| LaneAlignCritic | `critics/lane_align_critic.{hpp,cpp}`, `tools/footprint_guard.hpp`, `critics.xml`, `CMakeLists.txt`, `test/{lane_align_test,footprint_guard_test}.cpp`, `test/CMakeLists.txt` | 남김 | 검증 구성이 쓴다. critics 목록에 없으면 돌지 않는다 | 17.6.4, 17.32 |
| 명령 하한 | `nav2_velocity_smoother`: `command_floor.hpp`, `velocity_smoother.{hpp,cpp}`, `test/test_command_floor.cpp`, `test/CMakeLists.txt` | 남김 | 소유자 상수다. 코드 기본값은 [0, 0](끔) | 17.20, 17.24 |
| 감속 하한 | `nav2_collision_monitor`: `slowdown_floor.hpp`, `collision_monitor_node.{hpp,cpp}`, `test/{slowdown_floor_test,collision_monitor_node_test}.cpp`, `test/CMakeLists.txt` | 남김 | 위와 같다 | 17.35 ⑤ |
| 층 경로 계획기 | `nav2_level_route_planner/` | 부분 삭제 | Hybrid-A*는 소유자가 쓰지 않기로 했고, `timing_log`는 기록 전용이다. 층 경로, `blocked_flight`, `wall_cross`, `start_relax_radius`, sticky는 남긴다 | 17.37 2431행, 17.39 ⑧ 2614–2617행 |
| elevation 설정 | `nav2_bringup/params/nav2_params_elevation.yaml` | 남김(전체) | 주석 블록에 Hybrid·timing 키가 없다(502–521행). 게이트·탈출 키와 GridBased plugin 키는 하니스가 must_exist로 찾으므로 지우면 안 된다 | `~/data/haechi_sim/scripts/nav2_params_stairs.py` 121, 136–137, 153–154행 |
| 문서 사이트 | `sites/haechi-nav2-guide/` | 저장소 밖으로 이동 | 자체 `.git`을 가진 별도 저장소다(커밋하면 gitlink가 된다). 외부 호스팅 설정 `.openai/hosting.json`이 있다 | untracked.txt 21행 |
| CHANGELOG | `CHANGELOG.md` | 새로 씀 | [Unreleased]가 제목만 있고 비어 있다 | CHANGELOG.md 6–10행 |

**elevation**

| 항목 | 판정 | 이유 | 근거 |
|---|---|---|---|
| `P/tests/node_check_body_wall.py`, `P/tests/node_check_drop_guard.py` | 삭제 | 사용자 결정이다. unittest는 `test*.py`만 찾으므로 시험 수는 그대로다. C++ 노드 fail-safe 경로의 수동 점검이 없어진다(18.7) | CHANGELOG 36·51행이 가리킨다 |
| `P/elevation_mapping_cupy/plugins/cnn_traversability.py` | 삭제 | 사용자 결정이다. 어디서도 부르지 않는다(plugin_config.yaml에 없음) | grep 0건 |
| `E/docs/img/` 64개 | 삭제 | 사용자 결정이다. design.md 32줄이 가리키므로 맨 위에 한 줄을 넣는다(E2) | untracked.txt 2–65행 |
| `global_update_rate` / `update_rate_hz` | 삭제 | 실험 전용 스위치다(기본 0, 도달률 변화 없음). 하니스와 보드 도구 어디에서도 넘기지 않는다 | design 16.4 493–510행, CHANGELOG 167행 |
| `obstacle_tol_min` | 남김 | 현장 yaml에서만 켜도록 남긴 옵션이다(기본 끔) | design 17.33 2238–2241행 |
| `E/docs/nav2_descent_stall_brief.md` | 삭제 | 다른 세션에 붙여 넣는 요청문이다. 내용은 design 16.4 395–431행과 같고, 지울 그림을 가리킨다(56행) | |
| `E/docs/reports/`, `E/docs/research_notes/` | 남김 | design 16.5(596행)가 가리킨다. 사용자 삭제 목록에 없다 | |
| `E/docs/design.md` | 남김 | 사용자 결정이다. 18장을 붙이고 맨 위에 한 줄을 넣는다 | |
| 그 밖의 코드·설정·시험 전부(낙차 가드, 계단 위 장애물, 몸 둘레 벽, flight 옆 띠, 천장, 층 지도, 게이트, 속도 제한, 병합 규칙, 완만한 경사로, 몸 평면, 지도 로더, `tests/test_*.py` 12개) | 남김 | 검증 구성(`run_rt.sh` 55행, `nav_live.sh` 14행·149행)이 쓰거나 기본으로 켜진다 | 17.10.5 |

**이름을 지우면 달라지는 도구 (도구는 고치지 않는다)**

| 도구 | 줄 | 지운 뒤 |
|---|---|---|
| `/home/chang/data/board_rt_1222/tools/run_rt.sh` | 47 `plain_planner: navfn` | 선언되지 않은 파라미터라 무시된다. 동작은 같다 |
| 같은 파일 | 48 `timing_log`, 102 `wc -l planner_timing.csv` | CSV가 생기지 않는다. 102행은 "파일 없음"만 찍는다. 이 도구는 보드의 `~/navi_ws_1217`을 쓰므로(10행) 보드 작업공간을 새 커밋으로 맞출 때부터 해당된다 |
| `~/data/haechi_sim/scripts/nav_live.sh` | 138–145 `NAV_LIVE_PLANNER=hybrid`, `NAV_LIVE_TIMING=1` | hybrid를 줘도 경고 없이 NavFn으로 돈다. CSV는 없다. 기본값(navfn, 0)에는 영향이 없다. 2026-12-24 에 하니스에서 이 두 옵션을 지웠다(18.22 하니스 정리) |
| `audit` | — | 지우지 않는다. 커밋된 인자이고 `nav_bag.sh` 109행이 쓴다 |
| 시간 기록 대체 | — | `/level_route/status`의 `ms=`는 결정이 바뀔 때만 나온다(level_route_planner.cpp:1572–1604). 매 계획의 기록은 없어진다 |

### 18.3 B. 기본값에서 달라지는 동작 (이전 커밋 대비)

**(가) elevation 끔: `nav2_params.yaml`(파일 변경 없음), 모든 로봇**

| 변화 | 전 | 후 | 근거 | 위험 |
|---|---|---|---|---|
| MPPI 전 궤적 충돌 | 그 주기에 follow_path가 바로 중단된다 | 실제로 채점되는 재시도를 하고, 그래도 실패하면 0 속도로 최대 0.3 s 버틴 뒤 중단한다 | optimizer.cpp `fallback`, controller_server.cpp 421–432 / 481–507, nav2_params.yaml:86 | 안전 쪽(0 속도)이다. 중단 문구가 "Controller patience exceeded"로 바뀐다 |
| 진단 WARN | 없음 | 전 궤적 충돌 주기마다 한 줄(throttle 없음) | obstacles_critic.cpp:240–264 | 로그 양이 는다. 제어 루프 안의 콘솔 I/O이지만 그때 명령은 이미 0이다 |
| 속도 제한 처리 | reset하면 제한이 사라졌다 | 유지하고 값을 검사한다 | optimizer.cpp, design 663행(F5) | `/speed_limit` 발행자가 없어 동작 차이는 없다(NAVI grep 0건) |
| 게이트·탈출·LaneAlign·두 하한 | — | 코드만 있고 꺼져 있다 | yaml에 키가 없어 코드 기본값 0 / false / [0, 0](obstacles_critic.cpp:45, 376–380) | 없음 |
| `nav2_level_route_planner` | — | 빌드만 된다 | 기본 yaml이 부르지 않는다 | 없음 |

**(나) elevation 켬: `nav2_params_elevation.yaml` + NAVI `_derive_stairs_params` + `haechi_nav.launch.py` 기본값.** NAVI는 새 런치 인자를 하나도 넘기지 않는다(NAVI grep 0건). 그래서 실기는 언제나 아래 기본값으로 돈다.

| 변화 (Nav2) | 전 | 후 | 근거 | 위험·대책 |
|---|---|---|---|---|
| 명령 하한 | 없음 | 움직이는 중에는 병진 0.025–0.2 m/s를 0.2로, 제자리 회전 0.05–0.4 rad/s를 0.4로 올린다. 서 있을 때 요청이 0.05 m/s와 0.1 rad/s 미만이면 0이다 | yaml 598–608, command_floor.hpp:105–125 | 소유자 상수다. 하니스에서 검증했다(17.20, 17.24) |
| 후진 한도 | −0.1 m/s | −0.2 m/s | yaml 584–586 | 위와 같다 |
| 감속 하한 | SLOWDOWN이 ×0.5 | 0.2 m/s·0.4 rad/s 아래로는 줄이지 않는다. NAVI가 haechi에 SLOWDOWN(1.2 m, 0.5)을 넣으므로 실제로 쓰인다 | yaml 655–662, `NAVI/navi_lidar/launch/nav2.launch.py` 206–225·255, `NAVI/navi_lidar/config/profile/haechi.yaml` 181·195–196 | 장애물 1.2 m 안에서 0.2–0.4 m/s 명령이 덜 줄어든다. STOP(세로 여유 0.25 m)과 APPROACH는 그대로다 |
| 로컬 costmap 갱신 | 15 Hz | 10 Hz | yaml 300–303 | 격자가 10 Hz라 정보 지연은 같다(추정). MPPI 잠금 점유가 준다 |
| MPPI 실패 처리, 진단 WARN | (가)와 같다 | | | |
| 게이트·탈출 키, 주석 블록 | — | 꺼진 값 | yaml 231–241, 274–293, 502–521 | 없음 |

| 변화 (elevation, 스위치 없이) | 영향 | 근거 | 위험·대책 |
|---|---|---|---|
| 전역 격자 lethal 30 s 잊기(`terrain_lethal_forget_s` 30) | 4 m 밖에서 30 s 동안 다시 lethal로 판정되지 않은 99는 prior > /map 값으로 돌아간다. 낙차 기억 확정 칸과 등록 flight + 1 m는 유지한다 | haechi.launch.py:630–634, terrain_global_node.py:588–596, CHANGELOG 84–87, 17.19 | 17.19는 "소유자 판단 대기"다: drop_guard log에서는 위에서 본 턱의 99도 사라진다 → G1 |
| GridMap stamp = 마지막으로 융합한 점구름 시각 | 가드의 입력 정체 감시(log에서는 ERROR 줄만)와 낙차 기억 창이 이 값을 읽는다. NAVI heartbeat는 수신 시각만 본다 | elevation_mapping_node.py:505–506, 849; terrain_grid_node.cpp:321–339; NAVI `mode_orchestrator.py` 320, 596 | 라이다가 1 s 넘게 끊기면 ERROR 줄이 나온다(5 s throttle) |
| 몸 아래 평면을 몸 기울기로 | 평지는 이전과 같다. 경사와 계단에서는 실제 바닥에 가깝다 | design 1450행(17.16 7) | 중력이 틀린 보드(11-24 보드)에서는 몸 가장자리에 단차가 생길 수 있다(추정) |
| 궤적만으로 등록된 flight의 띠 ±0.55 → ±0.41 m | 이미 있는 지도에도 적용된다 | 17.4, 17.10.5 1243행 | 띠 밖의 scan은 `/scan_nav`에 남는다(안전 쪽, 추정) |
| 매핑 때만 바뀌는 것: gentle_pass, traj_lane, 병합 규칙, terrain_height.npz | 다시 매핑한 지도에만 적용된다 | CHANGELOG 91–107, 179–193 | 실기 지도로는 검증하지 않았다(CHANGELOG 95, 107) |
| `terrain_map_loader` 경합 수정 | 지도 교체 알림을 놓치지 않는다 | CHANGELOG 237–241 | 없음(안전 쪽) |
| log 모드의 계산 | drop 층(GPU), `/terrain/drop_grid`, 낙차 기억, 속도 제한 노드(규칙 10 Hz, 발행 2 Hz). 계단 지도가 있으면 flight 장애물과 층 지도(1 s)도 돈다(`elevation_map_raw` 구독) | haechi.launch.py:93–153, speed_rules.py:3, levels.py:17, CHANGELOG 39·44 | log 모드로 Orin 부하를 잰 적은 없다. 보드 도구는 스위치를 켠 상태로 잰다(run_rt.sh 55행) |

**log 스위치가 출력을 바꾸지 않는지 (코드 확인)**

| 스위치 = log | 바뀌지 않는 것 | 근거 |
|---|---|---|
| drop_guard | `/terrain/local_grid`: 입력 정체, blind, cut, latch가 모두 `drop_apply_`일 때만 동작한다 | terrain_grid_node.cpp:328, 701, 789, 875–881, 927–941 |
| drop_guard | `/terrain/global_grid`: 확정 칸 100과 먼 낙차 89는 apply일 때만 들어간다 | terrain_global_node.py:448, 624 |
| drop_guard (예외) | 확정 칸은 log에서도 lethal 잊기에서 빠진다. 99가 남는 쪽이므로 안전 쪽이다 | terrain_global_node.py:592–593, 17.19 1639행 |
| stairs_obstacle | 계단 prior의 30 칸과 전역 격자의 100은 apply일 때만 생긴다. `/scan_nav`의 필터는 바뀌지 않은 계단 격자를 읽는다 | stairs_prior_publisher.py:217, 228, 238; haechi.launch.py:445 |
| speed_limit | `/speed_limit` 발행자 자체를 만들지 않는다 | terrain_speed_limit.py:94, 175 |

### 18.4 C. 고칠 것

**필수(기본값으로 두 분기를 띄우기 위한 것): 없음.** 근거:
- 새 파라미터의 코드 기본값은 모두 꺼짐이다. 주석 블록의 이름이 코드와 맞는다(LevelRoutePlanner ↔ level_route_planner.cpp:541–555, LaneAlignCritic ↔ lane_align_critic.cpp:46–60).
- 두 런치 파일에서 같은 인자의 기본값이 같다(haechi.launch.py 542–647 ↔ haechi_nav.launch.py 46–93). 노드와 런치의 기본값이 다른 것은 의도된 1건뿐이다(`lethal_forget_s`: 노드 0, 런치 30, design 1637행).
- 새 Python 모듈은 `ament_python_install_package`가 통째로 설치하고, 새 노드 `terrain_speed_limit.py`는 CMakeLists install 목록에 있다(tracked.diff hunk `@@ -36,6 +36,7 @@ install(PROGRAMS`).
- `nav2_level_route_planner`는 로드하지 않아도 빌드된다. 기본 yaml이 부르지 않으므로 exec_depend는 필요 없다.
- speed_limit log가 `/speed_limit`을 내지 않는 것은 의도다.

**삭제할 때 같이 고칠 것** (안 하면 빌드나 문서가 깨진다)

| # | 할 일 | 이유 |
|---|---|---|
| C1 | Hybrid를 지울 때 `arrivalYaw`, `threadCpuMs`, `Stopwatch`도 함께 지운다 | `nav2_package()`가 `-Wall -Werror`를 켠다(`N/nav2_common/cmake/nav2_package.cmake:36`). 쓰지 않는 익명 namespace 함수가 남으면 빌드가 실패한다 |
| C2 | smac 의존을 뺀다: `CMakeLists.txt` 10, 33, 53–54행, `package.xml` 17행 | 헤더를 쓰지 않는다. `-Wno-comment`는 smac의 robin_hood.h 때문에 있었다 |
| C3 | `P/package.xml:29` `map_msgs`를 뺀다 | update_rate 전용이었다 |
| C4 | elevation CHANGELOG 36행 삭제, 51행의 node_check 문장 삭제, 167행 삭제, 221–236행 대체(E3) | 지운 파일과 기능을 가리킨다 |
| C5 | elevation CHANGELOG 168–241행을 위로 옮긴다 | 커밋된 경사로 블록의 `### 한계`(160행) 아래에 붙어 있다(tracked.diff hunk `@@ -66,6 +164,81 @@`) |
| C6 | elevation CHANGELOG에 빠진 항목을 넣는다: 속도 제한, 층 지도, 게이트, ±0.41 통로, 완만한 경사로, 몸 평면, Nav2 짝 | grep 0건 |
| C7 | navi_nav2 CHANGELOG [Unreleased]를 쓴다 | 비어 있다 |
| C8 | design.md 맨 위에 한 줄을 넣는다(그림, node_check) | 링크 32줄이 깨진다 |

**선택** (안 해도 동작은 같다)
- `command_floor.hpp:27`과 yaml 598–599행의 주석 "회전 0.2 rad/s"를 0.4로 고친다.
- yaml 602–603행 주석 "/speed_limit 과 collision_monitor 는 이 뒤에서 명령을 줄일 수 있다"는 /speed_limit에 대해 틀리다. 속도 제한은 앞 단계인 MPPI에서 걸리고, smoother는 `/speed_limit`을 구독하지 않는다(`N/nav2_velocity_smoother` grep 0건).
- `nav2_level_route_planner/package.xml:7`의 maintainer `user@todo.todo`.
- `haechi_nav.launch.py`에 `terrain_lethal_forget_s` 통과 인자를 둔다(기본 30 그대로). G1에 따라 정한다.

### 18.5 D. 속도 제한이 하한 아래로 내려가 로봇이 서는가

명령 경로: MPPI(`/speed_limit` 적용) → velocity_smoother(정적 한도, 가감속, 데드밴드, 마지막에 하한) → collision_monitor(STOP / SLOWDOWN / APPROACH) → `/cmd_vel`. MPPI는 절대 제한 L을 ratio = L / 0.6으로 바꿔 vx_max, vx_min, vy_max, wz_max에 곱하고, hypot(vx, vy) ≤ L로 자른다(optimizer.cpp, 시험 `SpeedLimitCapsTranslation`).

| 제한 L [m/s] | MPPI 상한 vx / 후진 / hypot / wz | smoother 하한 뒤(순수 동작) | 근거 |
|---|---|---|---|
| 없음 | 0.6 / −0.35 / — / 0.8 | 그대로 | yaml |
| 0.30 (flight, 옆걸음·후진, 출발, 낙차 입력 끊김) | 0.30 / −0.175 / 0.30 / 0.40 | 후진 −0.2, 회전 0.4 | speed_rules.py:7–19, stairs.yaml 211–241 |
| 0.25 (진행 방향 1.5 m 안의 낙차, TF 끊김, guard) | 0.25 / −0.146 / 0.25 / 0.333 | 후진 −0.2, 회전 0.4 | speed_rules.py:12, 18, 30 |
| 0.10 (`min_limit`, 현장 yaml에서만 가능) | 0.10 / −0.058 / 0.10 / 0.133 | 병진 0.2, 후진 −0.2, 회전 0.4 | speed_rules.py:28, 82 |

- 결론: 속도 제한 때문에 명령이 0이 되는 경로는 없다. 하한은 세 성분을 같은 비율로 키워 같은 호로 낸다(command_floor.hpp:117–118). 키운 명령은 hypot ≤ 0.2이고 |wz| ≤ 0.4다. elevation yaml의 한도(min x −0.2, max 0.6 / 0.7 / 0.8)가 이것을 늘 담으므로 "한도가 이기면 0"(121–123행)은 일어나지 않는다(한도가 −0.1이면 0이 된다는 시험: `reverseNeedsAReverseLimitAtTheFloor`).
- 회전 하한 0.4가 이 문제를 이미 한 번 고쳤다: 제한 0.25가 MPPI 회전 상한을 0.33 rad/s로 줄여 꼭대기에서 돌지 못하고 섰던 일(yaml 604–606행). 지금은 0.33이 0.4로 올라간다.
- SLOWDOWN: 0.25 × 0.5 = 0.125가 0.2로 올라간다. 이미 하한에 있는 명령은 그대로 나간다(slowdown_floor.hpp:91–101).
- 0이 되는 경우: 움직이기 전 요청이 0.05 m/s와 0.1 rad/s 미만일 때, 움직이는 중 0.025 m/s와 0.05 rad/s 미만일 때(command_floor.hpp:105–115), STOP, 그리고 APPROACH의 감속(하한 없음, 이전부터 있던 길, 17.41, slowdown_floor.hpp:45).
- 대가: 회전과 후진은 제한보다 빠르다(0.4 > 0.333 rad/s, 0.2 > 0.146 m/s). MPPI가 예측한 명령과 실제 명령이 다르다. 0.2 m/s의 정지거리는 지연 0.25 s와 감속 1 m/s²(가정)로 약 0.07 m다.
- 남는 틈(이번에는 고치지 않는다): `speed_rules`는 제한값이 하한 이상인지 검사하지 않는다(0.10까지 받는다). apply 중에 `terrain_speed_limit`이 죽으면 마지막 제한이 MPPI에 남는다(reset 뒤에도 유지되므로 느린 쪽이다).

**실기에서 켜기 전 시험 목록** (이번에는 실행하지 않는다. 모두 log 주행을 먼저 한다)

| 스위치 | 확인할 것 | 합격 | 근거 |
|---|---|---|---|
| `speed_limit:=true` | log 주행에서 `/terrain/speed_limit_state`의 limit과 reasons. true로 바꾼 뒤 `/cmd_vel`에서 0 < 병진 < 0.2 m/s이면서 \|wz\| < 0.4 rad/s인 시간과 계단·낙차 근처의 정지 시간 | 하한 아래 명령 0 s(APPROACH 제외), 정지 0 | 17.5, 17.35 ⑤ |
| `drop_guard:=true` | 16.2의 6개 조건 | stamp 나이 < 0.5 s, ERROR 0, 격자 ≥ 9 Hz, 평지 오검출 0 | 16.2 |
| `stairs_obstacle:=true` | 17.33 안전 검토 4개 | 시작 줄 확인, 2.5 m 밖 가짜 표시 0, 4–5 m 상자 표시, 시계 | 17.33 2266–2270행 |
| `body_wall:=true` | 벽에 다가갈 때 남는 칸, 계단 0.30 m 안 여유 | 벽 앞 정지, 계단 진입 정체 0 | 17.28 |
| `flight_skirt:=0.6` | 계단 옆 목표로 가는 경로가 끝으로 드나드는지 | 옆면 횡단 0. 좁은 테라스(< 2.58 m)는 범위 밖 | 17.22 |
| `ceiling_clear:=1.5` | 새로 매핑한 지도(terrain_height.npz)의 위층에서 계단 위 구조물이 빠지고 사람·물체는 남는지 | 통로 표시 0, 실제 물체 유지 | 17.36 |
| Nav2 LevelRoutePlanner, LaneAlignCritic, 게이트, 탈출 | Orin에서 제어 주기와 계획 시간 | 제어 50 ms 예산 안, 플러그인 로드 실패 0 | 17.10.5, 17.10.6, 17.39 |
| `terrain_lethal_forget_s` (이미 켜짐) | 사람 흔적이 사라지는지, 위에서 본 턱의 99가 남는지 | G1 결정에 따른다 | 17.19 |

### 18.6 E. 구현 순서

**E0. 백업 확인 (지우기 전)**
- `tar tzf ~/data/council_1222_backup/elevation/untracked.tgz | grep -c 'docs/img/'` → 64
- `tar tzf ~/data/council_1222_backup/navi_nav2/untracked.tgz | grep -c 'sites/'` → 1 이상
- 백업 폴더는 지우지 않는다. design.md가 그림 위치로 가리킨다.

**E1. elevation: 통째로 지울 것** (모두 미추적이므로 `rm`으로 지운다)
- `P/tests/node_check_body_wall.py`, `P/tests/node_check_drop_guard.py`
- `P/elevation_mapping_cupy/plugins/cnn_traversability.py`
- `E/docs/img/` (64개)
- `E/docs/nav2_descent_stall_brief.md`

**E2. elevation: 부분 삭제와 수정** (파일마다 아래 줄부터 위로 지운다. 그래야 줄 번호가 밀리지 않는다)

| 파일 | 줄 | 할 일 |
|---|---|---|
| `P/scripts/terrain_global_node.py` | 650 | `self.n_full += 1` 삭제 |
| 같은 파일 | 630–642 | `publish_update()` 전체와 뒤의 빈 줄 삭제 |
| 같은 파일 | 433 | `self.win = (...)` 삭제. 429–432행 주석은 434행 이하를 설명하므로 남긴다 |
| 같은 파일 | 218–226 | `self.win`, `self.n_full`, `self.upd_pub`, `if update_rate_hz > 0` 블록 삭제 |
| 같은 파일 | 132–136 | update_rate 주석과 `declare_parameter("update_rate_hz")` 삭제 |
| 같은 파일 | 14 | 독스트링의 `update_rate_hz` 줄 삭제 |
| 같은 파일 | 581, 599 | `live(sl)`, `merged(sl)`는 남긴다. 시험이 조각으로 부른다(test_drop_guard.py:394, test_global_lethal_forget.py:185, 226). `import array`(73행)도 548행이 쓰므로 남긴다 |
| `P/launch/haechi.launch.py` | 562–565 | `DeclareLaunchArgument("global_update_rate", ...)` 삭제 |
| 같은 파일 | 427 | `"update_rate_hz": ...` 삭제 |
| `P/launch/haechi_nav.launch.py` | 116 | `"global_update_rate": ...` 삭제 |
| 같은 파일 | 66–67 | `DeclareLaunchArgument("global_update_rate", ...)` 삭제 |
| `P/package.xml` | 29 | `<exec_depend>map_msgs</exec_depend>` 삭제. 그러면 이 파일은 HEAD와 같아진다 |
| `E/docs/design.md` | 4행 뒤 | 한 줄을 넣는다: "- 2026-12-22 정리: 그림 파일(`docs/img/`, 64개)과 수동 점검 스크립트(`tests/node_check_*.py`)는 저장소에서 뺐다. 본문의 `docs/img/…` 경로는 `~/data/council_1222_backup/elevation/untracked.tgz` 안의 같은 경로다(18장)." |
| `E/docs/design.md` | 끝 | 이 문서를 18장으로 붙이고 `E/docs/_council_1222_design.md`는 지운다(작업 트리를 깨끗하게 하려면) |

**E3. elevation CHANGELOG** (`E/CHANGELOG.md`, C4–C6)
- 36행 삭제(35행 문장이 그 앞에서 끝난다). 51행은 "영향이 작다."까지만 남긴다. 167행(update_rate) 삭제.
- 221–236행(Hybrid-A*, timing_log)을 다음 한 항목으로 바꾼다: "- 짝 변경, Nav2 포크 `nav2_level_route_planner`: 평면 계획의 Hybrid-A* 선택 사항과 검색별 시간 기록(`timing_log`)을 시험했다(1F 지도, Orin NX, `docs/design.md` 17.37·17.39). 소유자 결정(12-17, 실행 시간)으로 쓰지 않으며 커밋 전에 코드를 지웠다. 통로 안 되돌아가기 실패의 원인은 17.38(미수정)이다." 237–241행(지도 로더)은 그대로 둔다.
- 168–169행(flight 옆 띠, `flight_skirt_foot`)은 첫 `### Added`의 끝(81행 뒤)으로 옮긴다. 171–241행(1F 블록, 위층 블록, 위 대체 항목, 지도 로더)은 107행 뒤, 곧 커밋된 경사로 블록(109행 굵은 줄)의 앞으로 옮긴다. 경사로 블록(109–166행)은 고치지 않는다.
- 14행의 "Nav2·NAVI 변경 없음."을 다음으로 바꾼다: "같은 구간의 층 건너기 대책(17장)은 Nav2 포크 `navi_nav2` chang_feature와 짝이다(새 기능은 기본 꺼짐). NAVI 변경 없음." (79행·52행이 이미 Nav2 포크 변경을 적고 있어 14행과 어긋난다.)
- 첫 `### Added`에 넣을 항목:
  - "`terrain_speed_limit` 노드와 `haechi_terrain/speed_rules.py` (`speed_limit:=log|true|false`, 기본 `log`, `docs/design.md` 17.5): flight 구역과 그 끝 1 m 0.30, 진행 방향 1.5 m 안의 낙차 0.25, 옆걸음·후진 0.30, 5 s 정지 뒤 출발 2 s 0.30, 낙차 입력 끊김 0.30, TF 끊김 0.25 m/s. `true`만 `/speed_limit`을 내고 `log`는 `/terrain/speed_limit_state`만 낸다. `tests/test_speed_rules.py`."
  - "층 지도 (`haechi_terrain/levels.py`, `terrain_global_node` → `/terrain/level_map`, 17.0a·17.6.1): 주행 중 본 높이만으로 0.2 m 층 격자를 1 s마다 낸다. 계단 지도가 있을 때만 돈다. 읽는 것은 Nav2 `LevelRoutePlanner`뿐이다(실기 기본은 쓰지 않음). `tests/test_levels.py`."
  - "flight 게이트 (`haechi_terrain/gates.py`, `stairs_prior_publisher` → `/terrain/flight_gates`, 17.6.2). `tests/test_gates.py`."
  - "완만한 경사로 2차 등록 (`stairs_fit` `gentle_pass: true`, `haechi_terrain/gentle.py`, 17.8): 다시 매핑할 때만 적용된다. `tests/test_stairs_fit_gentle.py`."
- 첫 `### Changed`에 넣을 항목:
  - "궤적만으로 등록된 flight는 걸은 선 ±0.41 m (`stairs_fit` `traj_lane`, publisher `traj_strip_half`, 17.4). 이미 있는 지도에도 적용된다(이전 ±0.55 m). `tests/test_trajectory_lane.py`."
  - "`elevation_mapping_node`: 몸 아래 지면을 몸 기울기 평면으로 쓴다 (`haechi_terrain/body_prior.py`, 17.16 7). 평지에서는 이전과 같다. `tests/test_body_prior.py`."

**E4. navi_nav2**
- `mkdir -p ~/data/sites && mv N/sites/haechi-nav2-guide ~/data/sites/ && rmdir N/sites` (지우지 않고 옮긴다. 자체 git과 호스팅 설정이 그대로 남는다)
- `nav2_level_route_planner/src/level_route_planner.cpp` (아래 줄부터 위로)

| 줄 | 할 일 |
|---|---|
| 1256–1293 `planOn` | 본문을 `ScopedCostmap scoped(costmap_, &map); const StartCellGuard keep(map, start); return makePlan(start, goal, tolerance, plan);` 세 줄로 바꾼다. `kLegEndTolerance`는 1343행이 계속 쓴다 |
| 1044–1063 `planPlain` | 본문을 `if (banded == nullptr) { return NavfnPlanner::createPlan(start, goal); }` 다음 `ScopedCostmap scoped(costmap_, banded); const StartCellGuard keep(*banded, start.pose); return NavfnPlanner::createPlan(start, goal);`로 바꾼다. 소멸 순서는 이전과 같다 |
| 953–1043 | `planHybrid`, `recordTiming`과 사이의 빈 줄을 삭제한다 |
| 731–733 | `last_hybrid_ = SearchTime{};`와 `recordTiming("total", ...)` 삭제. 728–730의 `ms`와 `publishStatus`는 남긴다 |
| 692 | `const Stopwatch whole;` 삭제. 691의 `t0`은 남긴다 |
| 680–682, 667–669, 653–659 | deactivate, activate, cleanup의 `hybrid_`·`timing_file_` 블록 삭제 |
| 641, 645 | INFO 형식에서 `, plain planner %s`와 마지막 인자 `hybrid_ ? ... : "NavFn"`을 지운다(641 → `"detour <= %.0f m)", name_.c_str(),`, 645 → `wall_cross_detour_max_);`) |
| 577–611 | `plain_planner`, `hybrid_detour_max`, `hybrid_min_length`, `timing_log`, hybrid configure 삭제. 612행 `wall_cross_detour_max`부터는 남긴다 |
| 506–529 | `HybridOnCopy::planOn`과 뒤의 빈 줄 삭제 |
| 336–353 | `arrivalYaw`와 뒤의 빈 줄 삭제(C1) |
| 304–324 | `threadCpuMs`, `Stopwatch`와 뒤의 빈 줄 삭제(C1). `pathLength`(325)는 wall_cross가 쓰므로(1155–1156) 남긴다 |
| 22, 17–18 | `#include <fstream>`, `#include <time.h>`와 그 아래 빈 줄 삭제. `<chrono>`(createPlan의 ms)와 `<iomanip>`(publishStatus)는 남긴다 |

- `nav2_level_route_planner/include/nav2_level_route_planner/level_route_planner.hpp` (아래 줄부터 위로)

| 줄 | 할 일 |
|---|---|
| 260–277 | `plain_planner_`부터 `timing_file_`까지의 멤버 삭제. 278행 `wall_cross_cost_`부터는 남긴다 |
| 206–207 | planOn 주석을 "/// NavFn on `map` instead of the shared global costmap (its start cell is restored afterwards)"로 바꾼다 |
| 183–205 | `recordTiming`, `planHybrid` 선언과 빈 줄 삭제 |
| 43–56 | `HybridOnCopy` 클래스와 뒤의 빈 줄 삭제 |
| 32, 18 | smac include와 `#include <fstream>` 삭제 |

- `nav2_level_route_planner/CMakeLists.txt` 53–54, 33, 10행 삭제. `package.xml` 17행 삭제(C2).
- 확인: `grep -rnE "hybrid|Hybrid|timing|Stopwatch|smac|arrivalYaw" N/nav2_level_route_planner` 결과가 0줄이어야 한다.
- `[diag]`는 남긴다(G2에서 지우기로 하면 obstacles_critic.cpp 240–264, 207–211, 187–189행을 지운다. 206행 `trajectory_collide = true;`와 212행 `break;`는 남긴다).
- `N/CHANGELOG.md` [Unreleased] 초안(기존 형식):

```
## [Unreleased]

**haechi 지형 주행 보강. 새 기능은 모두 기본 꺼짐이고, 기본으로 바뀌는 것은 MPPI 실패 처리와 elevation 설정의 명령·감속 하한이다.**
`nav2_mppi_controller` · `nav2_velocity_smoother` · `nav2_collision_monitor` · `nav2_bringup` 재빌드, 새 패키지 `nav2_level_route_planner` 빌드.

- 짝 버전: elevation_mapping_cupy chang_feature(같은 날 커밋). NAVI 변경 없음.
- **실기 주행 전 확인 필요**: elevation 설정의 명령 하한 0.2 m/s · 0.4 rad/s, 후진 -0.2 m/s, 감속 하한(아래 Changed).

### Added
- 새 패키지 `nav2_level_route_planner`(NavfnPlanner 상속, 기본 yaml 은 쓰지 않음): 다른 층의 목표를 등록 flight 를 지나는
  한 경로로 만든다. `level_route.enabled`(기본 false), `blocked_flight: off|log|stop`(기본 log), `wall_cross: off|log|avoid`
  (기본 log), `start_relax_radius`(기본 0 = 끔). 상태 토픽 `/level_route/status`. gtest `test_route_logic`.
- MPPI `LaneAlignCritic`(critics 목록에 넣을 때만 돈다): flight 축에 맞춰 들어가기, `footprint_guard`. gtest 2개.
- `ObstaclesCritic` `footprint_gate_radius`(0 = 끔) · `footprint_gate_stride`, `escape_*`(`escape_enabled: false`). gtest `escape_test`.
- `velocity_smoother` `floor_velocity` · `floor_start_ratio`(기본 [0, 0] = 끔). gtest `command_floor_tests`.
- `collision_monitor` `slowdown_floor_velocity`(기본 [0, 0] = 끔). gtest `slowdown_floor_test`.
- `ObstaclesCritic` 진단 로그: 전 궤적 충돌 주기마다 WARN 한 줄(현재 자세 비용, 첫 충돌 스텝).

### Changed
- MPPI `Optimizer`: 재시도 전에 `fail_flag` 를 지워 재시도가 실제로 채점된다. 실패를 `nav2_core::PlannerException` 으로 던져
  `controller_server` `failure_tolerance`(0.3 s) 동안 0 속도로 버틴다(이전: 즉시 중단). 모든 로봇에 적용된다.
- MPPI 속도 제한: `reset()` 뒤에도 마지막 제한 유지, `vx_max` 위의 절대값은 올리지 않음, 음수 · NaN · inf 무시,
  병진 hypot(vx, vy) 상한. gtest 3개.
- `nav2_params_elevation.yaml`: `floor_velocity: [0.2, 0.4]`, `floor_start_ratio: 0.25`, `min_velocity` [-0.1, -0.7, -0.8] →
  [-0.2, -0.7, -0.8], `slowdown_floor_velocity: [0.2, 0.4]`, local_costmap `update_frequency` 15 → 10, 게이트 · 탈출 키(꺼진 값),
  LaneAlignCritic · LevelRoutePlanner 주석 블록. `nav2_params.yaml` 은 그대로다.

### Removed
- (커밋 전에 지움) 층 경로 계획기의 Hybrid-A* 선택 사항(`plain_planner`, `hybrid.*`)과 시간 기록(`timing_log`). 시험 뒤 쓰지 않기로 했다.
```

**E5. 커밋 계획** (각 저장소 `chang_feature`, push 하지 않음. 앞 커밋이 뒤 커밋의 의존을 먼저 담도록 순서를 정했다. 중간 커밋마다 빌드하지는 않고, 마지막 커밋 뒤에 한 번 빌드하고 시험한다)

navi_nav2 (기존 형식 `type(scope): 한국어`):

| # | 파일 | 메시지 초안 |
|---|---|---|
| N1 | `nav2_mppi_controller/{src/optimizer.cpp, include/nav2_mppi_controller/optimizer.hpp, include/nav2_mppi_controller/tools/lane_gates.hpp, test/optimizer_unit_tests.cpp}` | `fix(nav2_mppi_controller): 실패 재시도가 실제로 채점되게 하고 실패를 PlannerException 으로(failure_tolerance 적용), 속도 제한을 reset 뒤에도 유지·검증` |
| N2 | `nav2_mppi_controller`의 나머지(CMakeLists.txt, critics.xml, obstacles_critic.{hpp,cpp}, lane_align_critic.{hpp,cpp}, footprint_escape.hpp, footprint_guard.hpp, test/CMakeLists.txt, critics_tests.cpp, escape_test.cpp, lane_align_test.cpp, footprint_guard_test.cpp) | `feat(nav2_mppi_controller): ObstaclesCritic footprint 게이트·탈출(기본 끔), LaneAlignCritic(기본 미사용), 전 궤적 충돌 진단 로그` |
| N3 | `nav2_velocity_smoother/` 변경 전부(5개) | `feat(nav2_velocity_smoother): 명령 하한 floor_velocity(기본 [0, 0] 끔)` |
| N4 | `nav2_collision_monitor/` 변경 전부(6개) | `feat(nav2_collision_monitor): SLOWDOWN 감속 하한 slowdown_floor_velocity(기본 [0, 0] 끔)` |
| N5 | `nav2_level_route_planner/` (E4 뒤) | `feat(nav2_level_route_planner): 층 경로 계획기 새 패키지(NavFn 상속, 기본 미사용)` |
| N6 | `nav2_bringup/params/nav2_params_elevation.yaml` | `feat(nav2_bringup): elevation 설정에 명령·감속 하한 [0.2, 0.4], 후진 -0.2, 로컬 costmap 10 Hz, 새 기능 키(꺼짐)·주석 블록` |
| N7 | `CHANGELOG.md` | `docs: CHANGELOG [Unreleased] — haechi 지형 주행 보강(새 기능 기본 꺼짐)` |

elevation (기존 형식 `영역: 한국어`):

| # | 파일 | 메시지 초안 |
|---|---|---|
| E1 | `P/elevation_mapping_cupy/elevation_mapping_node.py`, `P/elevation_mapping_cupy/plugins/drop_filter.py`, `P/config/setups/haechi/plugin_config.yaml`, `P/haechi_terrain/{body_prior,ceiling}.py`, `P/tests/test_{body_prior,ceiling,drop_filter}.py` | `mapper: GridMap stamp 을 마지막 융합 시각으로, 몸 아래 평면을 몸 기울기로, 머리 위 점 제거(ceiling_clear 기본 0), drop 레이어 플러그인` |
| E2 | `P/haechi_terrain/{stairs_fit,stairs_raster,terrain_map,gentle,gates,flight_obstacles}.py`, `P/scripts/{stairs_fit,stairs_prior_publisher,stairs_prior_recorder,stairs_scan_filter,terrain_map_loader,terrain_prior_recorder}.py`, `P/config/setups/haechi/stairs.yaml`, `P/tests/test_{trajectory_lane,stairs_fit_gentle,gates,flight_obstacles,terrain_map_merge}.py` | `stairs: 궤적 통로 ±0.41 m, 완만한 경사로 2차 등록, 게이트·차선, 계단 위 장애물(stairs_obstacle 기본 log), 매핑 높이 기록·병합 규칙, 지도 로더 경합 수정` |
| E3 | `P/src/terrain_grid_node.cpp`, `P/CMakeLists.txt`, `P/haechi_terrain/{drop_memory,levels,speed_rules}.py`, `P/scripts/{terrain_global_node,terrain_speed_limit}.py`, `P/launch/{haechi,haechi_nav}.launch.py`, `P/tests/test_{drop_guard,global_lethal_forget,levels,speed_rules}.py` | `terrain: 낙차 가드(drop_guard 기본 log), 몸 둘레 벽(body_wall 기본 false), 전역 격자 lethal 30 s 잊기·flight 옆 띠(기본 0)·층 지도, 속도 제한 노드(speed_limit 기본 log)` |
| E4 | `E/docs/design.md`, `E/docs/reports/`, `E/docs/research_notes/` | `docs: 낙차 가드·층 건너기 설계와 시험 기록, 조사 보고서 (그림 파일 제외)` |
| E5 | `E/CHANGELOG.md` | `CHANGELOG: [Unreleased] 정리 — 낙차 가드·층 건너기·1F 수정, Nav2 짝 변경` |

- 의존 순서: `gentle.py`는 `stairs_fit`을(gentle.py:25), `speed_rules.py`는 `gates.py`를(speed_rules.py:47), `terrain_global_node.py`는 `stairs_raster`를 부른다. 그래서 E2가 E3보다 먼저다. E1의 `ceiling.py`와 `body_prior.py`는 numpy와 scipy만 쓴다(ceiling.py:28–31, body_prior.py:19).
- `package.xml`은 E2의 수정 뒤 HEAD와 같아져 어느 커밋에도 들어가지 않는다.
- 각 커밋 뒤에 `git status`로 남은 파일을 본다. 마지막에는 두 저장소 모두 `git status --porcelain`이 비어 있어야 한다.

### 18.7 F. 검증 계획

**빌드** (평소 옵션 그대로): `cd ~/navi_ws && colcon build --packages-select nav2_mppi_controller nav2_velocity_smoother nav2_collision_monitor nav2_level_route_planner nav2_bringup elevation_mapping_cupy`. 경고가 0이어야 한다(`-Werror`).

**단위 시험**
- navi_nav2: `colcon test --packages-select nav2_mppi_controller nav2_velocity_smoother nav2_collision_monitor nav2_level_route_planner` 다음 `colcon test-result --verbose`. MPPI 전체가 길면 `--ctest-args -R "optimizer|critics|escape|lane_align|footprint_guard"`로 줄인다.
- elevation: `source ~/navi_ws/install/setup.bash && cd ~/navi_ws/src/elevation_mapping_cupy/elevation_mapping_cupy && python3 -m unittest discover -s tests -v`. 정리 전과 같은 수가 통과하고, 건너뜀이 늘지 않아야 한다(node_check는 원래 발견되지 않는다).
- 남은 이름 확인: `grep -rnE "update_rate_hz|global_update_rate|map_msgs|node_check|cnn_traversability" E --include=*.py --include=*.xml --include=CHANGELOG.md` 결과 0줄(design.md의 기록 문장은 그대로 둔다).

| 경우 | 무엇으로 본다 |
|---|---|
| 정상 | 위 시험 전부, 두 분기 기동, 분기마다 주행 1회 |
| 경계값 | `CommandFloor.followedCommandsAreUnchanged`, `startFromRestGoesStraightToTheFloor`, `tinyRequestIsAStopWithHysteresis`, `SlowdownFloor.commandAtTheFloorIsNotTakenUnderIt`, `OptimizerTests.SpeedLimitTests`(상류)·`SpeedLimitCapsTranslation`, `test_speed_rules` |
| 음수·비정상 값 | `OptimizerTests.SpeedLimitRejectsBadValues`(음수, NaN, inf), `CommandFloor.notFiniteIsZero`, `reverseNeedsAReverseLimitAtTheFloor`, `SlowdownFloor.oddRatiosAndValues`, `speed_rules`의 ValueError(speed_rules.py:80–94) |
| 타임아웃 | `RouteLogic.FreshnessAndLevelMapChanges`, `OptimizerTests.SpeedLimitSurvivesReset`, `test_speed_rules`의 입력 끊김(drop 1.0 s, TF 0.5 s). C++ 노드의 입력 정체 fail-safe(1 s)는 node_check를 지우면 자동 점검이 없어진다. 필요하면 지우기 전에 `node_check_drop_guard.py`를 한 번 돌려 결과를 남긴다(선택) |
| 정지·E-stop | `CommandFloor.stopIsNotStretched`, `collision_monitor_node_test`의 `testSlowdownFloor`. STOP과 APPROACH는 하한을 거치지 않는다(slowdown_floor.hpp:45). 하드웨어 E-stop은 이 두 저장소 밖이다 |

**두 분기 기동 확인**

| | (가) elevation 끔 | (나) elevation 켬 |
|---|---|---|
| 띄우기 | NAVI 평소 기동(elevation 끔 프로파일 또는 다른 로봇) | NAVI 평소 기동(haechi, elevation 켬, stairs 켬). orchestrator가 `haechi_nav.launch.py`를 기본값으로 띄운다 |
| Nav2 파라미터 | `ros2 param get /velocity_smoother floor_velocity` → [0.0, 0.0], `/collision_monitor slowdown_floor_velocity` → [0.0, 0.0], `/planner_server GridBased.plugin` → `nav2_navfn_planner/NavfnPlanner` | floor → [0.2, 0.4], slowdown floor → [0.2, 0.4], `min_velocity` → [-0.2, -0.7, -0.8], `/local_costmap/local_costmap update_frequency` → 10.0, planner는 NavFn |
| 로그 | lifecycle 전부 active, 새 코드의 경고 없음(예: "escape_enabled needs footprint_gate_radius", obstacles_critic.cpp:379; floor 검사 오류) | terrain_grid_node 시작 줄 `drop guard: layer '…' apply=0`(terrain_grid_node.cpp:741–744), terrain_global_node 시작 줄 `lethal forgotten after 30 s`(terrain_global_node.py:229–231), 계단 지도가 있으면 stairs_prior_publisher `only (log mode)`(stairs_prior_publisher.py:238), 노드 종료 0 |
| 토픽 | — | `ros2 topic info /speed_limit` → 발행자 0, `/terrain/speed_limit_state`의 `"applied": false`, `/terrain/local_grid` 약 10 Hz |

**대표 주행 1회씩** (분기마다 1회. 결과는 실패부터 적는다)
- (나): `~/data/haechi_sim/scripts/nav_live.sh start <env> <submap> --robot-defaults`(nav_live.sh 23행: 런치 기본값과 yaml 그대로, NavFn). 매핑한 지도 위에서 통로 입구를 지나는 같은 층 목표 하나를 준다. 합격: 도착, 낙하 0, 끊김 0, `/cmd_vel`에서 하한 아래 명령 0 s. 이 하니스의 stairs 변형은 inflation이 실기와 다르다(로컬 0.5 m 대 실기 0.35 m, design 625·665행). 결과에 이 점을 적는다.
- (가): elevation 없이 NAVI Nav2를 `nav2_params.yaml`로 띄워 평지 목표 하나를 준다. 이 분기용 하니스 스크립트는 찾지 못했다. 명령은 직접 구성해야 한다(추정).

**실시간성·fail-safe 점검 (코드 읽기로 확인)**
- 지우는 `timing_log`는 계획 스레드 안의 파일 쓰기와 flush였다(level_route_planner.cpp:1026–1042). 지우면 계획 경로에서 블로킹 I/O가 빠진다.
- 남기는 `[diag]`는 20 Hz 제어 루프 안의 콘솔 로그지만, 전 궤적 충돌 주기에만 돈다. 그때 명령은 이미 0이다.
- 삭제와 수정은 정지 경로(STOP, 0 요청, 비유한 값 → 0)를 건드리지 않는다. 알 수 없는 스위치 값은 apply로 읽힌다(haechi.launch.py:91–96, terrain_speed_limit.py:71–72). 이것은 보호를 켜는 쪽이다.

### 18.8 G. 열린 질문 (사용자 결정)
1. **`terrain_lethal_forget_s` 30 s를 실기 기본으로 둘까?** 이 값은 off/log 스위치가 아니고 기본으로 켜져 있다. 17.19 안전 검토는 "drop_guard log에서는 위에서 본 턱의 99도 30 s 뒤 사라진다"를 소유자 판단으로 남겼다. 선택지: (a) 그대로 둔다(1층 bag 재생에서 사람 흔적 1.5 % → 0.1 %), (b) drop_guard true가 될 때까지 실기는 0으로 둔다(검토자 대안), (c) (a)에 더해 `haechi_nav.launch.py`에 통과 인자를 둔다. 권고: (a)+(c).
2. **`[diag]` WARN을 남길까?** "기록 전용은 지운다"는 기준에는 걸린다. 17장은 유지로 정했고, 실기에서 정지 원인을 가르는 줄이다. 권고: 남긴다.
3. **`timing_log`를 지금 지울까?** 기준대로라면 지운다(권고). 보드 도구 `run_rt.sh`(오늘 만든 것)는 보드의 별도 작업공간을 쓰므로 당장은 깨지지 않는다. 보드 측정을 이 커밋으로 계속하려면 측정이 끝날 때까지 남긴다.

### 18.9 구현·검토 기록 (2026-12-22)

**사용자 결정 (18.8과 PM 질문)**
- 시험 파일: 실험·점검용만 지운다(단위 시험과 이 문서는 남긴다). 지운 것은 `~/data/council_1222_backup/`에 있다.
- 새 지형 규칙 스위치의 기본값: 보류. 끔/log 그대로 둔다. 실기에 쓰기 전에 충분한 시험이 필요하다는 것이 사용자 의견이다.
- `terrain_lethal_forget_s`: 30 s 그대로(켠 채로 둔다). `[diag]` WARN은 남기고 `timing_log`는 지웠다(18.8 2·3 권고대로).

**한 것 (18.1~18.6대로)**
- 지움: elevation `tests/node_check_*.py` 2개, `plugins/cnn_traversability.py`, `docs/img/` 64개, `docs/nav2_descent_stall_brief.md`, `global_update_rate`(`update_rate_hz`, `map_msgs` 의존). navi_nav2 층 경로 계획기의 Hybrid-A*·`timing_log`(smac 의존). `navi_nav2/sites/`는 `~/data/sites/`로 옮겼다.
- 설계 밖에서 더 고친 것(QA 지적): `velocity_smoother`가 실행 중 `floor_velocity`·`floor_start_ratio`를 받지 못하던 것(크기 3 검사에 먼저 걸림)과 그 시험, MPPI 실패 처리 시험이 되돌림을 잡지 못하던 것, `stairs_map` 파일이 없는 지도에서 `terrain_global_node`가 ERROR를 내던 것(info로), 낡은 주석·문서 문장.
- 안전 상수와 스위치 기본값은 바꾸지 않았다.

**시험 결과**

| 시험 | 결과 |
|---|---|
| elevation `python3 -m unittest discover -s tests` | 271 OK (1 skipped) |
| navi_nav2 ctest | mppi 15/15, velocity_smoother 2/2, level_route_planner 1/1, collision_monitor 4/5 |
| collision_monitor 남은 1건 | `collision_monitor_node_test` 시간 초과. HEAD에서도 3번 중 2번 멈추는 기존 문제다(기존 음성 시험 안). 새 시험 `testSlowdownFloor`는 단독 실행 통과, `slowdown_floor_test` 9/9 |
| 지운 node_check 2개를 최종 빌드에 1회씩 | 전부 통과(drop_guard 15항목, body_wall 15항목). 출력: `~/data/council_1222_backup/node_check/*.out.txt` |
| 빌드 | 6개 패키지 경고 0 (`-Wall -Werror`) |

**두 분기 기동 (PC, NAVI `nav2.launch.py`로, 센서 없음)**: (가) elevation 끔: lifecycle 전부 active, `floor_velocity [0, 0]`, `min_velocity [-0.1, -0.25, -0.8]`, NavFn, 로컬 costmap 15 Hz, 오류 0. (나) 켬: active, 하한 `[0.2, 0.4]`, `min_velocity [-0.2, -0.7, -0.8]`, 감속 하한 `[0.2, 0.4]`, 로컬 costmap 10 Hz `terrain_layer`, 오류 0. elevation을 orchestrator 인자로 띄우면 `/speed_limit` 발행자 0, `drop guard … apply=0`, `lethal_forget_s 30.0`.

**주행 (Isaac Sim ds1027_1f, 지도 cur1217d, 실패부터)**
- (나) 기본 구성, 1층 → 2층 목표: **실패**. 왼쪽 계단 flight 4 꼭대기에서 151 s 서 있었다(`/cmd_vel` 0.6 m/s, "Failed to make progress" 14회). 12-17 기록과 같은 자리·원인이다: flight 4~6의 등록 폭 안에 난간이 있고 `stairs_obstacle:=log`라 Nav2가 보지 못한다. 이번 정리로 생긴 것이 아니다. 기본 구성으로는 이 건물의 왼쪽 계단을 지나지 못한다.
- (나) 기본 구성, 같은 층 통로 왕복: 2/2 도착(27.9 s, 29.7 s), 끼임 0, 하한 아래 명령 0.0 s.
- (가) elevation 없음(`nav_live.sh --no-elevation`): 평지 목표 3/3 도착, 49.9 m, 복구 0. 정지 2회(12 s, 18 s)는 둘 다 도착 뒤 목표 방향으로 도는 구간이다.
- 의존: dev 2.1.1의 두 yaml에는 `zone_layer`(`/navi/zone_mask`)가 있다. NAVI v2.3.0의 `navi_zone_server`가 없으면 costmap이 current가 되지 않아 `planner_server`가 목표를 받고도 조용히 기다린다. 두 분기 모두 해당한다. PC의 NAVI는 그보다 오래되어 zone 서버 사본을 옆에 띄워 시험했다(NAVI 저장소는 고치지 않음).

**R1 확인 주행 (안전 검토 1차 지적: 후진 −0.2 + 명령 하한, 뒤쪽 ±45° 스캔 사각, drop_guard log)**. 오른쪽 계단, 목표 1층, 계단을 등지고 출발. 몸 뒤끝 = base_link 뒤 0.55 m. 각 1회. 자료: `~/data/council_1222_backup/review/r1_isaac_results.md`, `drive/r1_tests.png`.

| 출발 · 구성 | 모서리 앞 후진 | 몸 뒤끝과 꼭대기 모서리(후진 중 최소) | 모서리를 넘을 때 내려가는 방향과의 각 | 결과 |
|---|---|---|---|---|
| 계단참 · 기본 | 4.0 s, −0.20 | 0.18 m 앞 | 11° | 도착 |
| 2층 꼭대기 · 기본 | 3.6 s, −0.20, 모서리 쪽 0.57 m | **0.06 m 넘음(1.8 s)** | **85°(옆으로)** | 도착, 낙하 없음 |
| 2층 꼭대기 · 기본 + 후진 한도 −0.1 | 2.6 s, −0.10, 0.20 m | 0.09 m 앞 | 12° | 목표 0.10 m 앞까지 간 뒤 출력 0으로 미도착(93 s, 복구 8회). 원인은 18.10 |
| 2층 꼭대기 · 전부 켬 | 5.7 s, 모서리에서 0.35 m 멀어짐 | 0.14 m 앞 | 3° | 도착(66 s) |

네 주행 모두 계단을 뒤로 내려간 거리는 0이고 최대 roll은 6°다. "뒤에 사람" 과제는 이 장면에 물체가 없어 하지 못했다.

**R1 추가 주행 (안전 재검토 1차의 조건 확인)**. 재검토 1차는 판정을 유지하면서 조건을 냈다: 기본 구성에 LaneAlignCritic만 켜고 위 두 출발을 다시 통과시킨다(합격 = 몸 뒤끝이 모서리를 넘는 시간 0 s, 진입 각 10° 이하). 각 1회.

정정: 위 표의 "계단참" 출발 자세는 계단참 끝에서 flight 2 발치에 앞발을 올린 자세다(base가 첫 단 0.11 m 앞, pitch −17°, 오르던 중). 바로 뒤가 flight 1 꼭대기다.

| 출발 · 구성 | 결과 |
|---|---|
| 2층 꼭대기 · 기본 + LaneAlign | 도착(35 s). 후진 4.1 s이지만 모서리에서 0.24 m 멀어짐. 몸 뒤끝 0.14 m 앞. 내려가는 방향과의 각은 코가 모서리에 닿을 때 18°, base가 넘을 때 10° |
| 계단참 · 기본 + LaneAlign | **flight 1을 끝까지 뒤로 내려감**: 높이 1.0 m를 −0.20 m/s로 약 20 s, 몸은 올라가는 쪽(178°). 계단참에서 돌지 않았다. 도착(34 s), roll 2° |
| 계단참 · 전부 켬 | **미도착(79 s)**: flight 2를 85 s 동안 오르내림(z 1.0~1.97), 후진 명령 합 79 s, 뒤를 보며 내려간 구간 있음, 최대 roll 11° |

| 구성 | 2층 꼭대기를 등진 출발 | 계단참(오르던 중) 출발 |
|---|---|---|
| 기본 | 뒤끝이 모서리를 넘음(1.8 s), 옆 진입 85° | 통과 |
| 기본 + 후진 한도 −0.1 | 모서리 통과, 목표 앞에서 출력 0으로 미도착(18.10) | 하지 않음 |
| 기본 + LaneAlign | 통과(10°) | flight 1을 뒤로 끝까지 내려감 |
| 전부 켬 | 통과(3°) | 미도착, flight 2 오르내림 |

**시험한 네 구성 가운데 두 장면을 모두 통과한 것은 없다.** 이 장면(계단 근처에서 로봇 뒤쪽이 내려가는 계단인 채로 아래층 목표를 받음)은 지금 코드의 설정만으로 막지 못한다.

**따로 본 것: 계단 위에서 collision_monitor가 스캔을 버린다(시뮬레이션).** 모든 주행의 Nav2 로그에 `[scan]: Latest source and current collision monitor node timestamps differ on N seconds. Ignoring the source.`가 있다(`source_timeout 0.3`). 로봇이 계단 위에 있을 때 N이 수 초에서 30 s까지 커진다. `stairs_scan_filter`는 받은 스캔을 항상 다시 내보내므로 끊기는 것은 그 앞의 `/scan`(NAVI: patchwork 비지면 점 → 스캔 변환)이다. 12-17 주행 로그에도 같은 경고가 있어(최대 4~28 s) 이번 정리와 무관하다. 실제 로봇에서도 그런지는 확인하지 않았다.

**QA 지적과 처리**

| 등급 | 지적 | 처리 |
|---|---|---|
| 중간 | `velocity_smoother`가 실행 중 `floor_velocity`·`floor_start_ratio`를 받지 못함 | 고침, `testDynamicParameter`에 시험 추가 |
| 중간 | `docs/_council_1222_design.md` 임시 파일 | 지움(내용은 이 장) |
| 중간 | MPPI 실패 처리 시험이 되돌림을 잡지 못함 | 시험 고침(`OptimizerTests.FallbackTests`) |
| 중간 | 지운 node_check 2개를 최종 빌드에서 돌린 기록이 없음 | 1회씩 돌림, 전부 통과(위 표) |
| 낮음~중간 | `stairs_map` 파일이 없는 지도에서 ERROR | info 한 줄로 |
| 낮음 | 시험이 없는 경로(launch 인자 조합, 노드 간 연결) | 그대로. 남은 위험에 적음 |
| 낮음 | 100열을 넘는 줄 15개(Nav2 소스 7, 새 계획기 8) | 그대로. 이 작업공간의 ctest에 lint 시험이 없고 줄을 접으면 긴 로그 문자열이 갈라진다 |
| 낮음 | 낡은 주석·문서 문장 4곳 | 고침 |

**하니스에 더한 것(저장소 밖, `~/data/haechi_sim/scripts/nav_live.sh`)**: `--no-elevation`(elevation 끈 분기), `NAV_LIVE_PARAMS_PATCH`(만든 설정 파일에 한 번 더 손대는 스크립트). 이전 사본은 `~/data/council_1222_backup/nav_live.sh.before`.

**안전 검토 결과 (safety-reviewer, 1차 + 재검토 2회)**
- 바뀐 코드 자체: 문제 없음(`velocity_smoother` 실행 중 인자, `terrain_global_node` info 줄, 시험).
- **R1 배포 불가 유지: 실제 로봇에서 계단을 내려가는 주행은 지금의 어느 설정으로도 승인되지 않았다.** 위 표대로 네 구성 중 두 장면을 모두 통과한 것이 없다.
- LaneAlign이 뒤로 내려가게 한 이유(코드 확인): 로봇이 flight 가까이 있으면 목표 방향을 "로봇이 지금 향한 축 방향"으로 잡는다(`lane_gates.hpp` `engage`, 주석 "never asks for a 180 deg turn on or next to a flight"). 어긋남은 가까운 쪽 축 방향에서 재므로 180° 뒤집힌 자세는 정렬로 본다(`footprint_guard.hpp` 351~356행). 계단참에서 돌아서는 자세는 flight 구역을 쓸어 `entry_penalty` 400을 받는다. 곧 LaneAlign은 "축에 맞추기"만 강제하고 "앞을 보고 내려가기"는 강제하지 않는다. 계단참이 몸 대각선(1.73 m)보다 짧아 모든 돌아선 자세가 구역과 겹쳤는지는 재지 않았다(추정).
- `drop_guard:=true`도 이 장면의 대책이 아니다: lane 안의 낙차는 `drop_lane_near`(0) 안에서만 적용 후보라 적용되지 않고, lane은 꼭대기 0.3 m 너머까지다(1차 재검토에서 코드로 확인).
- 계단 위 스캔 무시는 판정을 더 굳힌다: collision_monitor가 소스를 버리면 정지가 아니라 감시 없음이다. 실제 로봇 주행 전에 계단 위 `/scan` 주기를 따로 확인해야 한다.
- **운영 제한(설정으로 막을 방법이 없어 운영으로 막는다)**: 아래층으로 가는 목표는 로봇이 위층 평지에 있고 계단 꼭대기에서 2 m 이상 떨어져 있을 때만 준다. 계단 위, 계단참, 꼭대기 2 m 안에서는(오르는 중이든 오른 직후든) 아래층 목표를 주지 않는다. 2 m는 추정이다(r1_top에서 0.69 m 앞 출발이 0.57 m 밀렸고 몸 뒤끝 0.55 m를 더함). 2 m에서 출발한 시험은 없다.
- 커밋에 대한 의견: 반대 없음. 조건은 이 판정과 제한을 CHANGELOG와 이 문서에 적는 것, push하지 않는 것, 그리고 보드 작업공간이나 로봇이 받아 쓰는 브랜치를 이 커밋에 맞추는 일을 배포로 다루는 것이다. 보드의 측정용 작업공간 `~/navi_ws_1217`에는 같은 날 bag 재생 측정을 위해 이 작업본이 이미 올라가 있다(로봇을 움직이지 않는 측정, 로봇이 쓰는 `~/navi_ws`는 건드리지 않음).

**남은 위험과 스위치를 켜기 전에 필요한 시험**
- R1(위): 고치려면 새 규칙이 필요하다(예: 뒤쪽이 내려가는 계단일 때 후진을 막거나, 내려가는 방향을 앞으로 강제). 이번 범위 밖이다.
- 기본 구성은 이 건물의 왼쪽 계단을 지나지 못한다(등록 폭 안의 난간, `stairs_obstacle:=log`).
- 계단에서 속도가 너무 낮아져 서는 경우(사용자 우려): 명령 하한 0.2 m/s가 그 대책이지만 `speed_limit:=true`와 함께 실제 로봇에서 본 적이 없다. `stairs.yaml` `max_speed 0.6`, `min_limit 0.1`.
- 스위치별로 필요한 것: `drop_guard:=true`는 실제 건물에서 가짜 낙차 표시 빈도, `speed_limit:=true`는 계단·경사로에서의 실제 속도와 정지 여부, `stairs_obstacle:=true`·`body_wall`은 난간·사람에 대한 반응, LaneAlign·LevelRoute는 위 R1 장면. 모두 시뮬레이션에서만 돌려 봤다.
- "뒤에 사람" 과제는 하지 못했다(장면에 물체 없음). 뒤쪽 ±45°는 `/scan`에 없다.
- 시험이 없는 경로: launch 인자 조합, 노드 간 연결(지운 node_check가 보던 것). `collision_monitor_node_test`는 기존 문제로 불안정하다.
- Nav2 dev 2.1.1은 두 분기 모두 NAVI v2.3.0 이상의 zone 서버가 필요하다.

### 18.10 후진 설정 후속 (2026-12-22 오후)

**정정: 후진 한도 −0.1 주행이 도착하지 못한 이유.** 18.9에 "발치에서 미도착"이라고만 적었고, 대화에서는 "발치에서 자세를 못 맞췄다"고 설명했는데 틀렸다. 기록은 이렇다: 계단을 앞을 보고 0.6 m/s로 내려가 23 s에 목표 0.10 m 앞까지 갔다. 그 뒤 77 s 동안 `/cmd_vel`이 전부 0이었고 남은 것은 목표 방향으로 도는 마지막 회전(95°)뿐이었다. 후진이 필요해서가 아니다. 유력한 원인(코드로 추정, 로그 없음): `command_floor.hpp`는 하한(0.2)까지 올린 명령이 한도를 넘으면 명령 전체를 0으로 만든다. 그래서 후진 한도 −0.1과 하한 0.2는 함께 쓸 수 없다. 이 주행은 "후진을 줄이면 도착하지 못한다"의 근거가 아니다.

**사용자 판단 (2026-12-22, 대화)**
- 뒤쪽 지형은 높이 지도가 기억하므로 후진 자체는 괜찮다. 계단 꼭대기 앞의 후진도 허용할 수 있다.
- "계단 꼭대기 근처에서만 후진 금지" 같은 장소별 규칙은 지금 코드처럼 휴리스틱한 하드코딩이라 원하지 않는다.
- 후진을 막든지, 후진을 쓸 거면 로봇이 따라오는 충분한 속도가 나가게 한다. 두 경우를 돌려 본 뒤 "후진 유지, 한도 −0.3"을 골랐고, −0.3 확인 주행 결과(아래 표)를 보고 **−0.2로 되돌렸다. 최종값은 −0.2다.**
- 확인한 사실: 등록된 계단은 costmap에 길(비용 8)로 들어가므로 지도가 꼭대기 쪽 후진을 막지 않는다. 정후방 ±45°는 NAVI가 스캔에서 잘라낸다(`scan_rear_half_angle_deg: 45.0`). 그래서 바로 뒤에 들어온 사람은 스캔 기반 정지에 걸리지 않는다.

**설정**: `nav2_params_elevation.yaml` `velocity_smoother.min_velocity` x는 −0.3으로 바꿔 시험한 뒤 **−0.2로 되돌렸다**(navi_nav2 커밋 2개). MPPI `vx_min −0.35`와 하한 `[0.2, 0.4]`는 그대로다. 최종 설정은 18.9에서 검토받은 값과 같다. 18.9의 R1 판정과 운영 제한은 검토자 의견으로 그대로 남는다.

**주행 (기본 구성에서 후진 설정만 다름, 목표 1층, 각 1회, 실패부터)**

| 출발 | 후진 설정 | 결과 | 모서리 전 후진 | 몸 뒤끝-꼭대기 모서리 최소 | 몸 중심이 모서리를 넘을 때 각 | 최대 roll |
|---|---|---|---|---|---|---|
| 2층 꼭대기 | **−0.3 (시험 후 되돌림)** | 도착 27 s | 3.2 s, 0.68 m | **0.23 m 넘음 (2.3 s)** | **113°** | 10° |
| 2층 꼭대기 | −0.2 (최종) | 도착 28 s, 복구 1 | 4.0 s, 0.51 m | 0.05 m 넘음 (1.3 s) | 25° | 5° |
| 2층 꼭대기 | 없음 (MPPI `vx_min` 0, 한도 0) | 도착 31 s | 0 | 0.14 m 앞 | 17° | 5° |
| 계단참 | −0.3 (시험 후 되돌림) | 도착 18 s | 4.1 s, 0.47 m | 0.07 m 앞 | 24° | 6° |
| 계단참 | −0.2 (최종) | 도착 21 s | 4.4 s, 0.27 m | 0.18 m 앞 | 11° | 5° |
| 계단참 | 없음 | 도착 22 s | 0 | 0.32 m 앞 | 9° | 9° |

- 여섯 주행 모두 도착했고 넘어지지 않았다. 계단을 뒤로 내려간 높이는 없다(−0.3 꼭대기 주행에서 평가기가 낸 0.37 m는 모서리 위에서 도는 동안의 몸 흔들림이 더해진 값이고, 그 구간의 몸 높이는 2.62~2.69 m로 그대로였다).
- **−0.3은 꼭대기에서 더 나빠졌다.** 출발 지점이 모서리 0.69 m 앞인데 3.2 s 동안 0.68 m를 물러났다. 몸 중심이 모서리 선을 넘을 때 아직 옆·뒤쪽(113°)을 보고 있었고, 모서리 위에서 돌아선 뒤 내려갔다.
- 후진 없음은 꼭대기에서 제자리로 약 4 s 돌았다(옆으로 0.45 m 밀림). 계단참에서는 위 계단 첫 단에 앞발을 올린 채 180° 돌았다(roll 9°).
- −0.2의 "뒤끝이 모서리를 넘음"은 오전 주행(0.06 m, 1.8 s)과 같게 다시 나왔다.
- 하지 않은 것: 후진 없는 설정으로 통로 왕복·계단 발치·같은 층 주행, 실제 로봇.
- 자료: `~/data/council_1222_backup/review/r1_isaac_results.md`, `drive/c2_*`, `drive/c3_*`, 그림 `drive/c2_compare.png`, `drive/c3_reverse_limit.png`.

### 18.11 명령 하한을 로봇 프로파일로 옮김 (2026-12-22 오후)

**사용자 지시**: "이거는 일단 해치 전용 적용사항이야. Navi lidar에 있는 profile을 통해서 적용될 수 있도록 작성해줘." 명령 하한과 후진 한도는 haechi 보행 정책 때문에 있는 값인데 로봇 공통 파일(navi_nav2 `nav2_params_elevation.yaml`)에 들어 있었다.

**무엇을 옮겼나** (값은 그대로)

| 값 | 전: navi_nav2 `nav2_params_elevation.yaml` | 후: NAVI `navi_lidar/config/profile/haechi.yaml` `elevation.command_floor` | Nav2 yaml에 남은 값 |
|---|---|---|---|
| 명령 하한 | `velocity_smoother.floor_velocity: [0.2, 0.4]` | `floor_velocity: [0.2, 0.4]` | `[0.0, 0.0]` (끔) |
| 감속 하한 | `collision_monitor.slowdown_floor_velocity: [0.2, 0.4]` | 위 `floor_velocity` 하나가 두 곳에 들어간다 | `[0.0, 0.0]` (끔) |
| 정지 요청 비율 | `velocity_smoother.floor_start_ratio: 0.25` | `floor_start_ratio: 0.25` | `0.25` (노드 기본값과 같음) |
| 후진 한도 | `velocity_smoother.min_velocity` x `-0.2` | `reverse_limit: -0.2` | `-0.1` (dev V2.1.1 값) |

**적용 경로**: `navi_lidar nav2.launch.py`가 프로파일을 읽어 고른 params에 넣는다(`_inject_command_floor`, 원본 불변). 해석과 주입 규칙은 `navi_lidar/launch/elevation_profile.py`(`resolve`, `apply_command_floor`) 한 곳에 있다.
- 넣는 조건은 옮기기 전과 같은 범위다: elevation을 쓰고 params를 프로파일이 골랐을 때. `elevation:=false`(nav2_params.yaml)와 `params_file:=` 직접 지정에는 넣지 않는다(직접 지정 때는 경고가 나온다).
- 기동 에러로 막는 것: 모르는 키, 한쪽만 0인 하한, 0 초과 1 이하가 아닌 비율, **하한보다 작은 후진 한도**(0은 허용 = 후진 없음). 마지막은 18.10의 "한도 −0.1 + 하한 0.2 → 출력 0"을 설정 단계에서 잡는다.
- 프로파일의 단위 규칙(각도는 deg)과의 관계: 이 절의 값은 Nav2 파라미터 그대로라 Nav2 단위(m/s, rad/s)로 적었다. 프로파일 README에 그렇게 밝혔다. 소유자가 deg/s 표기를 원하면 키 하나를 바꾸면 된다.
- 하니스: `~/data/haechi_sim/scripts/nav2_params_stairs.py`가 설치된 navi_lidar의 같은 해석기로 haechi 프로파일 값을 넣는다(하니스 전 경로 공통). `--no-elevation`은 전처럼 넣지 않는다.

**확인** (실패 없음)

| 확인 | 결과 |
|---|---|
| 로봇 런치가 만드는 최종 params, 옮기기 전 대 후 | haechi elevation 켬 287개, 끔 262개, guard 254개: 차이 0 |
| 하니스가 만드는 params, 전 대 후 | 기본 276개, 지형 규칙 켬 279개: 차이 0 |
| 프로파일 규칙 검사 (정상 6, 거부 12, 주입 4) | 22개 통과 |
| 실제 기동 `ros2 launch navi_lidar nav2.launch.py robot:=haechi` (PC, 시뮬레이터 없음, 노드 파라미터 읽기) | elevation 켬: 하한 [0.2, 0.4], 후진 −0.2, 두 노드의 하한 로그. `elevation:=false`: 하한 [0, 0], 후진 −0.1. `params_file:=` 직접 지정: 하한 [0, 0], 후진 −0.1 + 경고 |
| Isaac 주행 1회 (2층 꼭대기를 등지고 1층 목표, 기본 구성) | 도착 28 s, 복구 0. 뒤끝이 모서리를 0.06 m 넘음(1.5 s): 18.10의 −0.2 주행(0.05 m, 1.3 s)과 같은 동작. 하한 아래의 0 아닌 명령 0 / 312 |
| NAVI dev(v2.3.0)와 3방향 병합 시험 | 코드·프로파일 충돌 없음. `navi_lidar/CHANGELOG.md`만 같은 자리 추가끼리 충돌 |

**짝과 주의**
- 세 저장소가 짝이다: NAVI(프로파일·런치), navi_nav2(yaml 중립값), 이 저장소(문서만). navi_nav2만 올리면 haechi의 하한이 꺼지고 후진 한도가 −0.1이 된다(dev V2.1.1과 같은 동작). NAVI만 올리고 navi_nav2가 dev V2.1.1이면 하한 키는 무시되고 후진 한도 −0.2만 적용될 것이다(선언되지 않은 파라미터라서; 시험하지 않음).
- 로컬 NAVI `chang_feature`는 origin/dev보다 19커밋 뒤다. 루트 `CHANGELOG.md`에는 적지 않았다(병합하면 이미 나간 v2.2.0 아래로 들어간다). 릴리스 때 적는다.
- PC의 navi_lidar 설치본은 복사본이라 `colcon build --packages-select navi_lidar`로 다시 설치했다.
- 하지 않은 것: 보드·실제 로봇 반영, elevation 끔 분기에 하한 적용(범위 밖), 안전 검토자 재검토(동작이 같아 요청하지 않음).
- 자료: 주행 기록 `~/data/council_1222_backup/drive/c4_profile_top*`. 위 비교·검사에 쓴 일회용 스크립트와 출력은 확인 뒤 지웠다(사용자 지시). 주석은 코드로 알 수 없는 것만 남겼다(단위, 값의 이유, −0.3을 쓰지 않는 이유).


### 18.12 코드 리뷰 (2026-12-22 저녁)

**범위**: 세 저장소 `chang_feature` 의 origin/dev 대비 변경. 리뷰어 7(안전 1, 영역별 6)의 지적을 코드에서 다시 확인한 뒤 판정했다. navi_nav2 와 이 저장소의 코드는 바꾸지 않았다(오늘 시뮬레이터로 확인한 바이너리 그대로). README · CHANGELOG 는 코드에 맞게 고쳤다.

**문서**: 세 저장소의 README 와 CHANGELOG `[Unreleased]` 를 다시 짜고 아래 지적에 맞게 고쳤다. NAVI 루트 `CHANGELOG.md` 의 `[Unreleased]` 에도 명령 하한 항목을 적었다(18.11 에서는 릴리스 때로 미뤘던 것). navi_nav2 CHANGELOG 의 "Removed (커밋 전에 지움)" 항목은 뺐다(Hybrid-A* · `timing_log` 는 커밋된 적이 없다. 기록은 17.37 · 17.39).

**실행한 확인**

| 확인 | 결과 |
|---|---|
| 이 저장소 단위 시험 (`python3 -m unittest discover -s tests`, PC, GPU) | 271건 통과, 1건 건너뜀 |
| navi_nav2 gtest 8개 (오늘 빌드, `ROS_DOMAIN_ID` 분리) | 144건 통과: `command_floor_tests` 10, `slowdown_floor_test` 9, `escape_test` 22, `lane_align_test` 12, `footprint_guard_test` 6, `optimizer_unit_tests` 15, `critics_tests` 29, `test_route_logic` 41 |
| `velocity_smoother_tests` | 돌리지 않음(업스트림 시험이 `cmd_vel` 을 발행한다) |

**고친 것 (NAVI, 미커밋)**

| 위치 | 내용 | 확인 |
|---|---|---|
| `navi_interface/scripts/mode_orchestrator.py` `_MAP_ARTIFACTS` | mapping discard 가 `terrain_height.npz` 를 남겼다(폐기 목록에 없음). 목록에 넣었다. 정상 저장에서는 지우지 않는다 | 코드 대조 |
| `navi_lidar/launch/elevation_profile.py` `apply_command_floor` | `reverse_limit` 을 안 준 프로파일은 params 의 후진 한도(-0.1)가 하한보다 작게 남는데 기동 에러가 없었다. 주입 뒤 최종값으로 검사한다 | 9가지 입력: haechi 프로파일 · 실제 yaml 결과 동일, 위 조합만 에러 |

**NAVI dev 백머지 (같은 날, 리뷰 뒤)**

리뷰 때 NAVI `chang_feature` 는 dev v2.3.0(금지구역 노드)보다 19커밋 뒤였다. navi_nav2 `chang_feature` params 의 `zone_layer` 가 격자를 받지 못해 planner 가 costmap 을 기다리는 짝 문제가 있어, origin/dev(`23ad943`)를 병합했다(`8f24c83`, 푸시하지 않음).

| 확인 | 결과 |
|---|---|
| 충돌 | `navi_lidar/CHANGELOG.md` 한 곳. `[Unreleased]` 의 `command_floor` 항목을 남기고 그 아래에 dev 의 v0.9.0 · v0.8.2 를 뒀다 |
| dev 대비 남는 차이 | `navi_lidar` 6파일(프로파일 `command_floor`, `elevation_profile.py`, `nav2.launch.py`, 문서) |
| 병합된 `navi_lidar` · `navi_interface` 빌드(임시 설치 경로) | 성공 |
| `nav2.launch.py robot:=haechi` 기동(PC, 분리한 `ROS_DOMAIN_ID`) | `floor_velocity [0.2, 0.4]`, `floor_start_ratio 0.25`, `min_velocity [-0.2, -0.7, -0.8]`, `slowdown_floor_velocity [0.2, 0.4]`. `/navi/zone_mask` 발행 1 · 구독 2 |
| `elevation:=false` 로 기동해 `ComputePathToPose` 요청 | 경로 반환(SUCCEEDED) |
| 같은 params 를 `nav2_bringup` 만으로 기동(금지구역 노드 없음 = 병합 전) | 목표는 받고 25 s 동안 답이 없다 |
| 로봇 프로파일 7개의 `elevation` 해석 | haechi 만 켜짐, 주입값 병합 전과 같음 |
| PC 작업 공간 설치본 재빌드(`colcon build --symlink-install --packages-select navi_interface navi_lidar`) 뒤 haechi 기동 · 경로 요청 | 임시 설치 경로 때와 같은 값, 경로 반환(SUCCEEDED). 설치본에는 미커밋 수정 2건도 들어 있다 |

하지 않은 것: `zones.json` 이 있는 지도. 작업 공간의 `navi_indoor` · `navi_hybrid` 재빌드는 그 뒤에 했다(18.13). elevation · localization 을 같이 띄운 주행(금지구역 격자와 `/terrain/global_grid` 를 함께 쓰는 전역 costmap)은 그 뒤 1회 했다(18.13). 시뮬 하니스(`navi_services.launch.py`)는 설치된 `nav2.launch.py` 를 띄우므로 이제 금지구역 노드가 같이 뜬다. 18.9 처럼 사본을 옆에 띄우면 발행자가 둘이 된다.

**고치지 않은 것: 중요 (사용자 결정)**

| # | 위치 | 내용 | 해당 조건 | 확인 |
|---|---|---|---|---|
| 1 | navi_nav2 `command_floor.hpp:105-117` | 방향을 바꾸는 동안 줄어드는 쪽 명령을 하한으로 올린다. -0.2 후진 중 +0.6 요청: 발행 -0.2, -0.2, +0.2 (smoother 값 -0.125, -0.05, +0.025) | 명령 하한 켬(haechi) | 헤더 단독 컴파일로 재현 |
| 2 | `terrain_grid_node.cpp:877` (`:396`, `:597`) | 낙차 검출이 멈췄을 때(blind) 미지 칸을 lethal 로 만드는 fail-safe 가, `clearBody` 가 몸 둘레 여유 · 꼬리(뒤 약 0.45 m)를 이미 1.0 으로 덮은 뒤에 미지를 검사한다. 그 띠는 로봇과 같이 움직여 후진 · 옆걸음에서 lethal 을 만나지 않는다 | `drop_guard:=true` + `drop` 레이어 1 s 이상 없음 | 코드 추적(노드 미실행) |
| 3 | `elevation_mapping_node.py:596-603`, `:849` | TF 가 오다가 끊기면 마지막 변환으로 계속 융합해 GridMap stamp 가 나아간다. 입력 정체 fail-safe(`drop_input_timeout`)가 걸리지 않는다 | TF 끊김 + 라이다 계속 | 리뷰어 2명이 tf2 로 재현, 코드 확인 |
| 4 | navi_nav2 `lane_gates.hpp:271`, `footprint_guard.hpp:345` | 경로가 flight 끝 바로 뒤에서 꺾이면(안쪽 계단참 대기 거리 0.10 m) 끝 약 0.3 m 앞에서 critic 이 풀려, flight 위 제자리 회전(45°)의 비용이 0 이 된다(곧은 경로면 406) | `LaneAlignCritic` 켬 | 리뷰어 하니스 재실행 |
| 5 | navi_nav2 `level_route_planner.cpp:1309`, `route_logic.cpp:810` | 층 지도의 경계 상자가 줄면 다른 지도로 보고 경로 기억을 버린다. `levels._crop` 은 아는 칸의 경계 상자로 잘라 보낸다 | `level_route.enabled` | 코드 확인, 양쪽 단독 재현(리뷰어) |

**사용자 판단 (2026-12-22, 위 표에 대해)**

| # | 판단 | 확인한 것 · 남는 조건 |
|---|---|---|
| 1 | 무시한다(고치지 않음) | 원인: `command_floor::apply` 가 "움직이는 중"을 요청 명령의 크기로만 판정하고, 작은 명령을 자기 방향 그대로 하한까지 키운다. 요청과 반대 방향(감속 중)인지는 보지 않는다. 20 Hz · 1.5 m/s² 에서 방향 전환마다 2틱(0.1 s), 옛 방향으로 약 1 cm 더 간다 |
| 2 | 그대로 둔다 | 뒤쪽은 elevation local costmap 에 이미 있는 곳이므로 그 지도를 믿고 후진한다. 남는 조건: blind 이면서 몸 뒤 띠(여유 0.10 + 꼬리 0.40 m)에 한 번도 측정되지 않은 칸이 있을 때 |
| 3 | 해당 조건이 생기지 않는다고 본다 | TF 는 SLAM 이 계속 낸다. `laserMapping` 이 끝나면 런치가 내려가고(`on_exit=Shutdown()`, indoor · hybrid 의 매핑 · localization 런치 넷 다) orchestrator 의 1 Hz 감시(`_watch_crash`)가 elevation 을 멈춘다. 남는 조건: SLAM 프로세스가 살아 있는 채 TF 만 멈출 때 |
| 4 | 의도한 동작으로 본다 | 계단 끝에서는 필요하면 회전한다. 풀리는 시점(90° 꺾임이 끝에서 0.10 m 뒤, `lookahead` 0.6 m, `path_tangent_max` 0.44 rad): 몸 중심이 끝 0.31 m 전, 몸 뒤끝은 flight 안쪽 1.07 m. 올라갈 때 꼭대기에서도 같다 |
| 5 | 예시 설명 뒤 결정 | 경계 상자가 주는 경우: 가장자리 줄의 유일한 아는 칸(0.20 m)이 측정이 늘면서 미지로 바뀔 때(칸 안 높이 차 > `SPREAD` 0.10 m). 버리는 것은 같은 목표에 대해 고른 flight 순서(`RouteMemory`)이고, 다음 재계획이 처음부터 고른다. 평소에는 이전 경로가 가장 짧은 경로의 `hysteresis` 1.2배 안이면 유지하므로, 달라지는 것은 다른 경로가 그 사이에 더 짧아져 있을 때뿐이다. 길이는 벽 · 장애물을 보지 않는 직선 거리(`routeLength`)라서, 벽을 돌아가는 실제 길이 다른 flight 입구 앞을 지날 때 그렇게 된다. 기본 params(`nav2_params_elevation.yaml`)의 planner 는 `NavfnPlanner` 라 이 지적은 생기지 않는다(메모 자체가 없다). 켜는 곳은 시뮬 하니스 `nav2_params_stairs.py` 뿐이다. 켰을 때도 시작과 목표가 같은 층이면 flight 를 쓰지 않고(`same_level`), 다른 층일 때 flight 를 고르는 기준은 costmap 비용(계단 칸 8)이 아니라 위 직선 길이다 |

**고치지 않은 것: 경미**

| 위치 | 내용 |
|---|---|
| navi_nav2 `velocity_smoother.cpp:373-385` | deadband 가 하한보다 먼저다: 요청 (0.06, 0.059, 0) → (0.2, 0, 0). 재현 |
| navi_nav2 `optimizer.cpp:478-507` | `/speed_limit` 0.25 m/s 에서 `wz` 상한 0.33 < 회전 하한 0.4 (`speed_limit:=true` 일 때) |
| navi_nav2 `obstacles_critic.cpp:374-382`, `:256` | `escape_enabled_` 멤버를 덮어써 반경을 나중에 올려도 탈출이 돌아오지 않는다. 진단 WARN 에 간격 제한이 없다 |
| navi_nav2 `lane_gates.hpp:264-278`, `:429`, `lane_align_critic.cpp:63` | 나란한 두 flight 에서 index 가 낮은 게이트를 고른다(하니스 3.9 대 403.9). 채점 1.8–2.9 ms(호스트 합성 궤적, 리뷰어 측정; 17.10.6 예산 0.5 ms). 꺼진 채 기동하면 구독이 없고, 게이트가 한 번도 안 와도 로그가 없다 |
| navi_nav2 `level_route_planner.cpp:101`, `:330`, `:586`, `:935`, `:1221`, `route_logic.cpp:747` | 목표 방향 누락, 칸 찾기 내림, 게이트 없으면 `wall_cross` 무동작, 가상 경로의 WARN, 시작점 반올림, 격자 밖 층 읽기. `nav2_level_route_planner/README.md` 에 적었다 |
| `terrain_global_node.py:389`, `:417` | 먼 낙차(89)에 잊기 시계가 없어 남는다(`drop_guard:=true`). 리뷰어 재현 |
| `haechi.launch.py:113`, `:121`, `:152` | 층 지도가 `map_stairs.yaml` 파일 없이도 돈다. `stairs_obstacle` 의 모르는 값은 경고 없이 `true` |
| `drop_filter.py:640` | `drivability` 를 `input_layer_names` 에 선언하지 않았다(지금 플러그인 순서에서는 무해) |
| `terrain_map_loader.py:121` | 재로드 시점에 서비스가 준비되지 않았거나 호출이 실패하면 재시도가 사라진다(v0.3.2 에도 있던 것). 리뷰어 재현 |
| `stairs_raster.py:171` 대 `gates.py:103` | 궤적 flight 의 낙차 차선(±0.36)과 게이트 차선(±0.41)이 다르다. 리뷰어 재현 |
| `stairs_prior_recorder.py:204`, `:221` | 완만 경사 후보가 가지치기 범위를 넓히고 try 밖에서 불린다(추적만) |
| `terrain_speed_limit.py:187` | 끝날 때 제한을 풀지 않는다 |
| navi_nav2 `velocity_smoother.cpp:423-447` | atomic 다중 설정이 거부돼도 앞의 값은 적용된다(업스트림 콜백 전체가 같은 방식) |

**받아들이지 않은 것**

| 지적 | 이유 |
|---|---|
| `parseGate` 의 `length < 0.2` 에 허용오차가 없다 (`lane_gates.hpp:154`, `route_logic.cpp:649`) | `stairs_fit` 이 0.20 m flight 를 쓰지 않는다: 계단 n ≥ 2 · tread ≥ 0.22, 경사로 run ≥ 0.25, 궤적 `min_run` 0.6. 손으로 고친 `map_stairs.yaml` 에서만 해당 |
| 명령이 이미 하한이면 SLOWDOWN 이 보고되지 않는다 | CHANGELOG 에 적힌 동작 |
| `slowdown_floor_velocity` 의 실행 중 변경이 무시된다 | `collision_monitor` 의 다른 노드 파라미터와 같다. README 에 적었다 |

### 18.13 `stairs_obstacle` 만 켠 계단 주행 1회 (2026-12-22 저녁)

사용자 요청: 층 경로 계획기(`LevelRoutePlanner`)는 끄고 `stairs_obstacle` 만 켜서 1회.

**조건**

- Isaac Sim `ds1027_1f`, 지도 `cur1217d`, 시작 0번(1층), 목표 (2.70, 22.40)(왼쪽 계단 너머 2층). 18.9 (나)의 실패 주행(12:41)과 같은 출발 · 목표다.
- `nav_live.sh start ds1027_1f cur1217d --no-rviz --robot-defaults` 에 `EXTRA_ELEV_ARGS="stairs_obstacle:=true"`. 나머지는 기본값이다: NavFn, `LaneAlignCritic` 없음, `drop_guard` · `speed_limit` log, `body_wall` false, `ceiling_clear` 0, `flight_skirt` 0.
- NAVI 는 병합본(`8f24c83`)이다. PC 설치본의 `navi_indoor` 는 11-27 빌드인데 launch · config 는 symlink 로 소스를 따라가서, 병합된 localization launch 가 띄우는 `mapupd_session_node.py` 가 설치본에 없다. launch 가 실행 파일을 찾는 조회(`ExecutableInPackage`)가 indoor · hybrid localization launch 둘 다에서 실패한다(launch 자체를 띄워 보지는 않았다. mapping launch 의 실행 파일은 모두 찾는다). `navi_hybrid` 빌드도 11-27 이다. 작업 공간은 건드리지 않고 HEAD 의 `navi_indoor` 를 임시 폴더에 빌드해(`git archive`, 35 s) `NAVI_WS` 로 얹었다. 금지구역 노드는 설치된 `nav2.launch.py` 가 띄웠다(`/navi/zone_mask` 발행 1).

**결과** (기록 `~/data/ds1027_1f_isaac/out/nav_live_20261222_173925/`, `rec.pkl`)

| 항목 | 값 |
|---|---|
| 도착 | SUCCEEDED. 47.7 s(시뮬 시간), 25.1 m, 평균 0.53 m/s |
| 복구 동작 · "Failed to make progress" | 0 · 0 |
| collision monitor 정지(PolygonStop) | 6회, 각 0.2 s 이하 |
| 장애물 표시 | 9.9 s 에 첫 구간 가장자리(x 3.08~3.28), 12.3 s 에 난간(x 1.98 부터, y 9.08~9.58). 그때 로봇은 난간 4.4 m 앞 |
| 경로 | 13.2 s 부터 난간 반대쪽으로 옮겨짐. y = 9.5 에서 x 1.75 → 1.00(0.75 m) |
| 몸과 표시 사이 최소 거리 | 0.47 m(19.5 s) |
| flight 축과의 어긋남(`lidar_frame` 원점이 flight 위일 때) | 첫 구간 13~30°(평균 25°), 둘째 최대 12°(평균 5°), 셋째 최대 11°(평균 5°) |
| 몸 옆 기울기(roll, 시뮬 참값) | 최대 2.8° |

기본 구성(18.9 (나))은 같은 목표에서 첫 구간 꼭대기 (1.85, 10.11)에 151 s 서 있었다. 이번 주행의 첫 계획(y 10.1 에서 x 1.74)에서 0.11 m 떨어진 자리다.

**같이 본 것**

- 올라가는 동안 표시가 계단 전체로 늘었다: 21.9 s 760칸 → 40.7 s 3,866칸(0.05 m 칸, 9.7 m²). 몸이 24.7~26.7 s 에 덮고 지나간 자리(x 0.78~1.18, y 11.88~13.43, 149칸)에도 31.5~33.9 s 에 표시가 생겼다. 계단을 가로지르는 빈 폭(x −0.6~3.9 에서 줄마다 가장 긴 빈 구간, 그 최솟값)은 전역 격자에서 3.00 m → 33~63 s 에 0.55 m(y 11.95), 전역 costmap(inscribed 이상을 막힘으로 셈)에서 34.8~62.2 s 에 0 m 였다(기록 간격 2.9 s. 32.0 s 0.45 m, 65.2 s 1.20 m). 로봇은 32.1 s 에 계단을 벗어나 있었다. 그 사이에 되돌아 내려가는 목표는 주지 않았다.
- 표시는 로봇이 떠난 뒤 `obstacle_hold_s` 30 s 를 지나 59.7~69.7 s 에 모두 지워졌다.
- 이 주행은 `ceiling_clear` 가 0 이다. 17.36 에 위층에서 내려다볼 때 계단에 표시가 생겨 내려가는 목표가 실패한 기록이 있다. 같은 원인인지는 이번에 확인하지 않았다.

**하지 않은 것**: 내려가기, 오른쪽 계단, 반복(1회뿐), `body_wall` · `ceiling_clear` 를 더한 조합, 층 경로를 켠 같은 출발 · 목표 주행, 실제 로봇.

**작업 공간 재빌드 (같은 날, 사용자 지시)**

다른 세션의 Patchwork++ 변경이 되돌려지고 멈춘 것을 확인한 뒤(`git status` 에 두 패키지 변경 0, 빌드 프로세스 0) `navi_indoor` · `navi_hybrid` 를 HEAD(`8f24c83`)로 다시 빌드했다.

| 단계 | 결과 |
|---|---|
| `navi_hybrid` 를 임시 폴더에서 먼저 빌드 | 성공(1분 10초) |
| 작업 공간, `colcon build --symlink-install --packages-select navi_indoor navi_hybrid --cmake-args -DCMAKE_BUILD_TYPE=Release` | **실패.** `failed to create symbolic link '.../build/navi_indoor/ament_cmake_python/navi_indoor/navi_indoor' because existing path cannot be removed: Is a directory`. `navi_hybrid` 는 같이 중단됐다 |
| 원인 | 두 패키지의 직전 빌드(11-27 11:09, colcon 로그)는 `--symlink-install` 없이 했다. 그때 복사로 생긴 폴더 자리에 링크를 만들지 못한다. colcon 은 `--symlink-install` 일 때만 `-DAMENT_CMAKE_SYMLINK_INSTALL=1` 을 넘기고, 끌 때는 아무것도 넘기지 않아 캐시 값이 남는다 |
| 같은 명령에서 `--symlink-install` 을 빼고 `-DAMENT_CMAKE_SYMLINK_INSTALL=0` 을 더해 다시 빌드 | 성공(`navi_indoor` 40.8 s, `navi_hybrid` 1분 8초) |
| 확인 | 두 패키지의 실행 파일 · `.so` 가 모두 오늘 날짜. 임시 폴더 설치본에 있는 파일이 작업 공간 설치본에 모두 있다. launch 의 실행 파일 조회 12건 모두 성공. `install/setup.bash` 의 underlay 순서는 그대로 |
| 하니스 기동(`nav_live.sh start ds1027_1f cur1217d --no-rviz --robot-defaults`, `NAVI_WS` 없이, 주행 없음) | 30 s 에 READY, 초기 위치 3/3 수락(d = 0.06 m). `navi_indoor_mapping` 은 작업 공간 설치본 경로에서 떴고 `mapupd_session_node.py` 는 "지도갱신 꺼짐"을 남기고 정상 종료 |

남은 것: 이 두 패키지는 복사 방식 설치라 `--symlink-install` 로 빌드하면 같은 에러가 난다(다른 패키지는 링크 방식). `cmake_args.last` 에 `-DAMENT_CMAKE_SYMLINK_INSTALL=0` 이 남았다. 설치본의 `share/navi_indoor/rviz_cfg/drift_test.rviz` 는 소스에 없는 파일을 가리키는 링크다(이전부터 있던 것, 건드리지 않았다). `navi_hybrid` 는 빌드와 실행 파일 조회만 확인했고 띄워 보지 않았다.

### 18.14 층 경로 제거 검토 (2026-12-22 저녁, 삭제하지 않음)

사용자 요청: "층 경로 관련 내용 필요없다면 지우는 방법 검토". 코드 · 설정은 바꾸지 않았다.

**필요 없는가**

| 쪽 | 근거 | 조건 |
|---|---|---|
| 필요 없다 | 18.13: 층 경로 없이 1F 왼쪽 계단을 올라가 도착(1회) | 벽 · 난간으로 막힌 계단, 올라가기만 |
| 필요하다 | 17.18-3: NavFn 만으로는 경사로 옆면을 넘는 계획이 37개 중 19개(띠 비용 89 · 폭 0.6 m), 34개 중 14개(98 · 1.15 m). 층 경로 계획기로는 175개 중 0, 20개 중 0 | 시뮬 무작위 지형. 경사로 옆이 열려 있고 2D 지도가 비어 있다(17.23) |

- 가르는 것은 flight 옆이 지도에 벽으로 들어가 있는가다. 닫혀 있으면 평면 경로는 flight 를 지날 수밖에 없다(17.24).
- 이 대화에서 앞서 "끈 것과 켠 것을 같은 과제로 비교한 기록은 없다"고 답한 것은 틀렸다. 17.18-3 이 `rand52` side 과제의 계획 수 비교다(놓쳤다). 회귀 과제 전체를 켜고 끈 비교는 없다.
- 17.18-3 뒤에 들어온 규칙(`drop_guard`, `stairs_obstacle`, `flight_skirt_foot` 1.2)으로 같은 지형을 NavFn 만으로 다시 돌린 기록은 없다. 다른 지형(`fwr308`)으로는 이 검토 뒤에 1회 돌렸다(18.15).

**걸려 있는 곳**

| 곳 | 층 경로만 쓰는 것 | 같이 써서 남겨야 하는 것 |
|---|---|---|
| navi_nav2 | 패키지 `nav2_level_route_planner`(커밋 `e9ec00c` 의 8파일 4,994줄, 미커밋 README), `nav2_params_elevation.yaml` 502~521행 주석 블록, README · CHANGELOG 언급, `lane_gates.hpp:34` 주석 | `LaneAlignCritic`(게이트만 읽고 이 패키지를 쓰지 않는다. 단 층 경로 없이 켜면 옆이 열린 flight 에서 교착한다, 18.15) |
| elevation_mapping_cupy | 층 지도: `haechi_terrain/levels.py` 의 `gridmap_layer` 를 뺀 나머지, `terrain_global_node.py` 의 층 지도 부분(함수 5개 78행 + 인자 · 설명 · 호출 19행), `haechi.launch.py` 147~153 · 440~442행, `stairs.yaml` 201~205행, `tests/test_levels.py` | `/terrain/flight_gates`(`gates.py`: `LaneAlignCritic` · `terrain_speed_limit` 도 읽는다), `levels.gridmap_layer`(`stairs_prior_publisher.py:155` 가 `stairs_obstacle` 에 쓴다) |
| 하니스 `~/data/haechi_sim/scripts` | `nav2_params_stairs.py` 125~127 · 148~151행, `nav_live.sh` 146~150행. `GUARD_TERRAIN_NAV=1` 하나가 계획기 · `LaneAlignCritic` · footprint gate · 탈출을 같이 켠다 | `guard_recorder.py` · `guard_eval.py` · `guard_report.py` 의 `route` 칸(빈 값이 된다. 합격 판정은 이 값을 쓰지 않는다) |
| PC 작업 공간 | `build/` · `install/` 의 `nav2_level_route_planner` | |
| NAVI | 없음 | |
| 로봇 보드 | `HAECHI_BOARD.md` 의 빌드 명령에 이 패키지가 없다(보드 자체는 확인하지 않았다) | |

**지우면 같이 없어지는 것**

- 층 경로: 다른 층 목표를 등록 flight 로 잇는 경로, flight 위 직선 통과, 계획용 사본에서 flight 옆을 벽으로 두는 것.
- 같은 계획기에 든 `blocked_flight` · `wall_cross` · `/level_route/status`.
- `start_relax_radius`(막힌 시작 칸에서 시작점 옮기기). 층 경로와 따로 도는 기능이고 탈출(17.7 M5)의 플래너 쪽 절반이다. footprint gate 와 탈출(기본 꺼짐, 17.2 "M1과 M5는 함께 켠다")을 켤 계획이 남아 있으면 이 부분은 다른 곳으로 옮겨야 한다. 시작 칸이 253 이상이면 NavFn 은 실패한다(17.7).
- 하니스 기본 구성(12-16 회귀 구성)의 planner 가 달라져, 12-15 · 12-16 회귀 수치와 같은 조건으로 다시 돌릴 수 없다.
- 리뷰 지적 5번(층 지도 범위가 줄면 경로 기억을 버린다, 18.12)은 대상이 없어진다.

**남겨 둘 때 드는 비용**: 계단 지도가 있으면 `terrain_global_node` 가 읽는 쪽 없이 층 지도를 1 s 마다 만든다(18.13 주행 로그: "level map: 53x50 @ 0.20 m, 1473 known cells"). 계산은 이 PC(Core Ultra 9 285K)에서 주행 1 s 당 4.3 ms 였다(200×200 칸 창을 5회 넣고 1회 만들기, 0.1 m 씩 옮기며 300회. 메시지 풀기와 발행은 빼고 쟀다). Orin 에서는 재지 않았다. 코드를 남기고 이것만 끄려면 `stairs.yaml` 의 `level_topic` 을 `''` 로 둔다(노드는 두 토픽 중 하나가 비면 층 지도를 만들지 않는다. 코드로만 확인했고 띄워 보지 않았다).

**순서 (지운다면)**

1. 하니스: `nav2_params_stairs.py` 가 planner 를 바꾸지 않게 하고, `nav_live.sh` 의 `level_route:` 덧붙이기를 뺀다. 계획기 연결은 `nav2_params_stairs.py` 의 미커밋 수정과 git 이 추적하지 않는 `nav_live.sh` 에만 있어 git 으로 되돌릴 수 없다. 사본을 먼저 둔다.
2. navi_nav2: `git revert e9ec00c`(충돌 없이 적용되는 것을 `--no-commit` 으로 확인하고 되돌렸다) + README 삭제 + yaml 주석 블록 · README · CHANGELOG · `lane_gates.hpp` 주석 정리. 빌드와 `colcon test`.
3. elevation: `gridmap_layer` 와 그 시험(`test_levels.py:211`)을 다른 모듈로 먼저 옮긴다. 그대로 `levels.py` 를 지우면 `stairs_obstacle` 이 import 에서 죽는다. 그 뒤 층 지도 부분과 시험 · 문서를 지운다. 층 지도는 커밋 `51174be` 에 낙차 가드 · 속도 제한과 같이 들어와 revert 로는 못 뺀다.
4. PC 작업 공간의 `build/` · `install/` 폴더 둘을 지운다(colcon 은 없어진 패키지의 설치본을 치우지 않아 플러그인이 남는다).
5. 확인: 빌드, 단위 시험, 하니스 기본 구성 기동과 계단 주행.

navi_nav2 · elevation 은 push 된 브랜치라 이력을 고치지 않고 새 커밋으로 한다. navi_nav2 · elevation 의 삭제는 그 커밋을 revert 하면 되살릴 수 있다. 두 저장소의 CHANGELOG 언급은 모두 `[Unreleased]` 안이다(릴리스된 항목 아님). 17절의 과거 기록은 지우지 않고 제거 기록만 더한다.

**하지 않은 것**: 삭제, 옆이 열린 경사로에서 지금 규칙으로 NavFn 만 다시 돌리기, 내려가기, Orin 에서의 층 지도 계산 시간, 보드 확인.

### 18.15 옆이 열린 경사로, 층 경로만 끈 주행 1회 (2026-12-22 밤)

사용자 선택: 18.14 뒤 "지우기 전에 옆이 열린 경사로를 층 경로 없이 1회". 코드 · 설정 · 하니스 스크립트는 바꾸지 않았다.

**조건**

- 과제: `fwr308` 의 side 과제(12-16 회귀의 `g05`). 높은 단 위(`top`)에서 출발해 경사로 옆 바닥(`beside`)까지. 경사로는 길이 4.9 m · 높이 0.79 m · 9.2° · 옆벽 없음(`rand.json` `walls: false`).
- 지도: 매핑한 지도 `mapped_hs`(빈 지도가 아니다). 이 지도에서 벽은 경사로 옆면 길이의 70 % · 61 % 에만 있다. 낮은 쪽 0 ~ 1.45 m(한쪽) · 0 ~ 1.8 m(반대쪽)는 열려 있다.
- 12-16 회귀 구성에서 planner 한 줄만 `nav2_navfn_planner/NavfnPlanner` 로 바꿨다. elevation 은 `drop_guard` · `flight_skirt` 0.6 · `speed_limit` · `stairs_obstacle` · `body_wall` + `stairs_map`. Nav2 는 `GUARD_TERRAIN_NAV=1` 의 나머지(`LaneAlignCritic`, footprint gate, 탈출)를 **켠 채**다. 로봇 기본 구성(이 셋도 꺼짐)이 아니다.
- 비교 기준은 같은 과제의 12-16 기록 `guard_g05_side_20261216_204128`(층 경로 켬)이고 오늘 다시 돌린 것이 아니다. 그 뒤 스택에서 달라진 것: 두 costmap 의 `zone_layer` + `use_maximum: true`(dev 병합. `zones.json` 이 없어 빈 마스크), collision monitor `slowdown_floor_velocity: [0.2, 0.4]`, 명령 하한 값의 출처(로봇 프로파일, 값은 같다).

```bash
cd ~/data/haechi_sim/scripts && SIM_DATA_ROOT=~/data/guard_envs GUARD_DOMAIN=142 GUARD_MAP=mapped_hs/map_terrain.yaml GUARD_TERRAIN_NAV=1 \
  GUARD_NAV_SED='s|^( *)plugin: "nav2_level_route_planner/LevelRoutePlanner".*$|\1plugin: "nav2_navfn_planner/NavfnPlanner"|' \
  ./guard_run.sh fwr308 nf1_side --start 1 --goals "beside" --timeout 150 \
  --elev "drop_guard:=true flight_skirt:=0.6 speed_limit:=true stairs_obstacle:=true body_wall:=true stairs_map:=$HOME/data/guard_envs/fwr308_isaac/out/mapped_hs/map_stairs.yaml"
```

**결과** (시간은 시뮬 시간. 제한 150 s 는 실제 시간이고 시뮬 시간으로 196 s 였다)

| | 층 경로 켬 (12-16 기록) | 층 경로 끔 (오늘, `guard_nf1_side_20261222_184424`) |
|---|---|---|
| 도착 | 도착, 56.6 s | **도착 못 함.** 196 s 에 취소, 목표까지 3.39 m |
| 낙하 | 없음 | 없음 |
| 멈춤 | 없음 | 35 s 부터 끝까지 약 160 s 를 0.45 × 0.32 m 안에서 보냈다 |
| 경사로 옆면을 넘는 계획 | 73개 중 0 | **220개 중 220** (발치에서 0.75 ~ 1.32 m, 높이 0.12 ~ 0.21 m 지점) |
| 몸이 옆면을 넘음 | 없음 | 없음 |
| flight 위에서 축과 어긋남 | 최대 3.1° | 평균 73.8°, 최대 90° |
| 판정 | PASS | FAIL [REACH, STALL] |

**멈춘 자리의 기록**

- 로봇은 명령을 따라 움직였다. 42 ~ 196 s 의 명령 합은 전진 6.2 m · 후진 9.1 m, 실제 이동은 전진 6.8 m · 후진 6.8 m 다. 전진 명령 48번과 후진 명령 49번이 번갈아 나왔고(한 번에 중앙값 0.7 s · 0.95 s) 그 사이 0 명령이 95번(최장 11.6 s)이다.
- 지역 costmap 은 그 자리를 막지 않았다. 28 s 뒤 311장 중 몸 밑에 lethal 이 있는 것은 2장이다. 옆면을 곧게 넘는 자세의 테두리 비용은 발치에서 0.7 m 까지 최대 56, 0.9 ~ 1.1 m 에서 99, 1.3 m 부터 lethal(낙차 기억 띠의 끝)이다. 계획이 넘는 자리의 중앙값은 0.78 m 다.
- `base_link` 는 등록 경사로의 옆 선(l = −1.00 m) 0.02 m 앞까지 갔고(−0.98 ~ −0.65 m) 한 번도 넘지 않았다.
- collision monitor 의 정지 · 접근 로그는 없다. "all 2000 trajectories collide" 는 세 번 몰려 나왔다가 풀렸다(34줄, 합쳐 0.8 s: 출발 직후 단 위, 옆면 가장자리에 처음 닿은 약 37 s, 약 104 s. 뒤의 두 시각은 벽시계 간격을 시뮬 시간으로 바꾼 값이다). "Failed to make progress" 4번, `wait` 복구 1번.
- 속도 제한 사유는 `drop_ahead`(0.25 m/s) 138 s, `side_back`(0.30 m/s) 61 s 다. 둘 다 상한이고 세우지 않는다.

**원인** (코드의 규칙과 위치 기록이 맞는 설명이다. 평가 항목별 비용을 직접 재지는 않았다)

1. NavFn 은 옆면의 벽 없는 구간을 넘는 지름길을 낸다. 그 구간은 낙차가 0.25 m 에 못 미쳐 낙차 기억도 막지 않고, skirt 비용(전역 격자 89)만 있다. 비용으로는 못 막는다(17.18-3 과 같다).
2. `LaneAlignCritic` 의 발자국 가드(17.32, `footprint_guard.hpp` `poseViolatesGate`)는 축에서 θe(최대 8°) 넘게 틀어진 자세가 flight 구역(+0.10 m)에 발자국을 걸치면 위반으로 센다(`entry_penalty` 400 × 위반 비율). 로봇 중심이 구역 안에 있는 동안은 구역 안 자세가 위반이 아니다. 그래서 선 안쪽에 머무는 궤적은 벌점이 없고, 옆으로 나가는 궤적은 중심이 선을 넘은 뒤 몸이 약 0.9 m 를 더 가서 다 빠질 때까지 모든 자세가 위반이다.
3. 경로는 옆을 넘으라 하고 정렬 규칙은 옆으로 걸쳐 나가는 것을 막아, 선 앞까지 갔다가 물러나기를 되풀이했다. 층 경로 계획기는 옆을 넘는 경로를 내지 않아(12-16: 0/73) 이 규칙과 부딪히지 않는다.

이 주행을 분석하던 중 사용자에게 "낙차 표시에 몸이 걸려 못 넘는다"고 알린 것은 틀렸다(위 costmap 수치). 같은 턴에서 정정했다.

**18.14 에 주는 뜻**

- 층 경로를 끄면 옆이 열린 경사로에서 계획은 매번 옆면을 넘는다. 이것은 제어기 설정과 무관하다.
- 층 경로만 지우고 `LaneAlignCritic` 을 켜 두면 그 자리에서 교착한다. 지운다면 `LaneAlignCritic` 을 끄거나(로봇 기본값은 꺼짐) 같이 지울지를 정해야 한다.
- 로봇 기본 구성(NavFn, `LaneAlignCritic` · gate · 탈출 꺼짐)에서 어떻게 되는지는 이 주행이 답하지 않는다. 정렬 규칙이 없으면 0.12 ~ 0.21 m 턱을 옆으로 내려가 도착할 수도 있다. 17.18-3 의 12-12 주행(빈 지도, 당시 규칙)은 도달 · 낙하 없음, 모서리 0.09 m 였다.

**하지 않은 것**: 로봇 기본 구성 주행, 오늘 스택으로 층 경로를 켠 대조 주행, 반복, 다른 경사로(`fwr305` ~ `307`), 계단, 실제 건물 지도. 1회 결과다.

### 18.16 가짜 벽만 켜는 스위치, 옆이 열린 경사로 주행 1회 (2026-12-23)

사용자 질문 "경사로나 계단 옆에 가짜벽이 생성되면 그것 만으로도 주행이 되는거 아닌가?" 뒤 선택 "스위치 넣고 1회". elevation 코드와 하니스 스크립트는 바꾸지 않았다.

**바꾼 것** (navi_nav2 `nav2_level_route_planner`, 커밋하지 않음)

- `level_route.side_walls_only`(bool, 기본 `false`, configure 때 읽음). `enabled: true` 와 함께 `true` 면 flight 옆면을 벽으로 둔 사본(`makeBandedCopy`)에서 NavFn 이 낸 경로를 그대로 쓴다. 층 판단, 대기점과 flight 위 직선, 경로 기억, `blocked_flight`, `wall_cross` 는 돌지 않는다. 상태 줄은 `decision=fallback … reason=side_walls_only`.
- gtest `test_level_route_planner` 3건(기본 동작은 아래 대기점까지 나감 / 스위치를 켜면 발치에서 꺾음 / 스위치를 켜면 표시 칸을 피해 돌아가지 않음). 패키지 46건 통과. 사본에 벽을 넣지 않게 일부러 고쳤을 때 새 시험 2건이 실패하는 것을 보고 되돌렸다.

**주행 전 계산** (저장소의 NavFn `navfn.cpp` 를 기록된 전역 costmap 에 그대로 돌림, A*)

- 재현 확인: 12-22 costmap 에서 9.74 m. 기록된 첫 계획 9.73 m 와 평균 0.010 m 차이.
- 12-16 costmap 에 옆 벽만 넣으면 12.67 m. 경사로를 길이 방향으로 내려와 발치 끝으로 나가고, 발치 모서리 바로 뒤 skirt 를 0.8 m(32 pose) 지난다. 12-16 로그의 "plain plan (12.7 m) crosses 32 cells" 와 같은 경로다. 표시 칸까지 막으면 15.33 m(로그 15.3 m).
- 정정: 이 계산 전에 사용자에게 "12.7 m 경로가 경사로 밖 어딘가의 지형 표시를 넘고 그 자리는 기록에 없다"고 한 것은 틀렸다. 넘는 곳은 발치 모서리 뒤 skirt 다. 같은 날 정정했다.

**조건**

- 과제 · 지도 · elevation 인자는 18.15 와 같다. Nav2 는 `GUARD_TERRAIN_NAV=1` 그대로(`LevelRoutePlanner`, `LaneAlignCritic`, footprint gate, 탈출 켬)에 `side_walls_only: true` 한 줄만 `GUARD_NAV_SED` 로 넣었다. `use_astar: true`(하니스와 로봇 기본 설정이 같다). 로봇 기본 구성이 아니다.
- 비교 기준 둘은 다시 돌리지 않은 기록이다: 전체 규칙 12-16 `guard_g05_side_20261216_204128`, 벽 없음 12-22 `guard_nf1_side_20261222_184424`(18.15). 12-16 뒤 스택에서 달라진 것은 18.15 에 적은 것과 같다. 12-16 회귀는 `GUARD_NAV_SED` 로 `blocked_flight: stop` · `wall_cross: avoid` 두 줄을 넣어 돌렸고(그 주행의 `run.log`), 오늘은 넣지 않았다(기본값 `log`). `side_walls_only` 에서는 둘 다 돌지 않는다.

```bash
cd ~/data/haechi_sim/scripts && SIM_DATA_ROOT=~/data/guard_envs GUARD_DOMAIN=142 GUARD_MAP=mapped_hs/map_terrain.yaml GUARD_TERRAIN_NAV=1 \
  GUARD_NAV_SED='s/^( *)level_route:(.*)$/\1level_route:\2\n\1  side_walls_only: true/' \
  ./guard_run.sh fwr308 sw1_side --start 1 --goals "beside" --timeout 150 \
  --elev "drop_guard:=true flight_skirt:=0.6 speed_limit:=true stairs_obstacle:=true body_wall:=true stairs_map:=$HOME/data/guard_envs/fwr308_isaac/out/mapped_hs/map_stairs.yaml"
```

**결과** (시뮬 시간. 오늘 기록은 `guard_sw1_side_20261223_102526`)

| | 전체 규칙 (12-16 기록) | 가짜 벽만 (오늘) | 벽 없음 (12-22 기록) |
|---|---|---|---|
| 도착 | 도착, 56.6 s | **도착, 61.6 s** | 도착 못 함(196 s 에 취소) |
| 낙하 | 없음 | 없음 | 없음 |
| 멈춤 | 없음 | 없음(제어기 중단 1회, 0 명령 0.4 s) | 약 160 s |
| 경사로 옆면을 넘는 계획 | 73개 중 0 | **71개 중 0** | 220개 중 220 |
| skirt 위를 지나는 계획(3 pose 이상) | 73개 중 0 | **71개 중 35** | 세지 않음 |
| flight 위에서 축과 어긋남 | 최대 3.1°, 평균 2.3° | 최대 4.0°, 평균 2.8° | 평균 73.8°, 최대 90° |
| 발치 선을 지날 때 | 중앙에서 0.01 m, 2° | 중앙에서 0.21 m, 2° | 지나지 않음 |
| 발치 뒤 10° 넘게 돌기 시작한 곳 | 0.83 m 지나서 | 0.79 m 지나서 | — |
| 8° 넘게 틀어진 채 발자국이 구역에 걸친 시간(내려온 뒤) | 0 s | 0 s | — |
| 몸 중심이 skirt 위를 간 거리 | 0.72 m(띠의 끝) | 0.90 m | — |
| "all 2000 trajectories collide" | 0줄 | 10줄(0.2 s 동안 1회) | 34줄 |
| 판정 | PASS | PASS | FAIL [REACH, STALL] |

**계획이 주행 중에 바뀌었다** (가짜 벽만)

- 0 ~ 26.6 s 의 계획 31개는 모두 발치 0.9 ~ 1.3 m 앞(경사로 높이 0.14 ~ 0.21 m)에서 꺾기 시작해 발치 선을 축과 46 ~ 62° 로 비스듬히 나간다. 나가는 자리는 낮은 쪽 옆 선에서 0.26 ~ 0.61 m 다. 그리고 발치 뒤 skirt 를 0.84 m 가로지른다(비용 152 ~ 225, 벽 아님).
- 27.5 s(로봇은 발치 2.2 m 위)에 계획이 발치를 곧게 지나 skirt 끝을 돌아가는 길(발치 뒤 1.6 ~ 1.9 m 까지 나감, skirt 위 0)로 바뀌었다. 32.3 s 에 한 번 가로지르는 길로 되돌아갔다가 0.5 s 뒤 다시 돌아가는 길이 됐다. 발치를 지난 뒤 41.9 ~ 43.9 s 의 3개는 다시 skirt 위다.
- 같은 NavFn 을 기록된 costmap 스냅샷에 돌리면 기록된 계획이 그대로 나온다(바뀌기 전후 모두, 평균 0.01 ~ 0.06 m 차이). 스냅샷과 출발점을 엇갈려 넣은 48 조합 중 43 이 스냅샷을 따른다(25.5 s 까지의 스냅샷은 가로지르는 길, 28.1 s 부터는 돌아가는 길). 그 사이에 가로지르는 자리의 칸은 바뀌지 않았고(152 ~ 225 그대로) 낮은 쪽 옆 선 둘레(발치에서 0.5 ~ 2.5 m 구간)에서 118칸이 새로 막힌 칸이 됐다. 나머지 5 조합은 반대로 나와, A* 의 선택이 출발 칸과 지도의 작은 차이에 민감하다.
- 같은 스냅샷 · 같은 출발점에서 Dijkstra 는 처음부터 끝까지 돌아가는 길을 낸다(skirt 위 0, 발치 뒤 1.36 m 까지). NavFn 의 칸 비용(50 + 0.8 × cost)을 경로를 따라 더하면 A* 경로가 8 ~ 15 % 비싸다(0 s: 12.69 m · 19,024 대 15.11 m · 17,624).
- 그래서 옆 벽은 옆면을 넘는 길을 막지만(0/71) 발치 뒤 skirt 를 가로지를지는 정하지 않는다. 전체 규칙은 대기점(발치 뒤 1.6 m, `flight_skirt_foot` 1.2 m 보다 멀다)을 지나게 해서 0/73 이다.

**발치를 곧게 지난 까닭**

- 로봇이 꺾는 지점에 오기 전에 계획이 바뀌었다(26.6 s 에 로봇은 발치 2.5 m 위, 꺾는 지점은 0.9 m 위). 대각선 계획을 든 채 발치에 닿는 경우는 이 주행에 없다.
- 발치를 지날 때의 계획(33.7 ~ 34.6 s)은 발치 선에서 23 ~ 38° 꺾였고, 로봇은 방향을 2° 로 둔 채 옆으로 0.2 m 옮겨 갔다. 두 주행 모두 몸이 구역을 다 빠져나간 뒤에 돌았다(위 표). `LaneAlignCritic` 발자국 가드(17.32)가 요구하는 대로다. 평가 항목별 비용을 직접 재지는 않았다.

**그 밖의 기록**

- 제어기 중단 1회: 약 11 s, 높은 단 위에서 돌던 중(제어기 자세 기준 경사로 머리에서 단 쪽으로 1.0 m). "all 2000 trajectories collide: centre cost 247, footprint cost 254, first collision at step 0" 10줄이 0.2 s 안에 나오고 `follow_path` 가 중단, 지역 costmap 을 비운 뒤 재개했다. 0 명령 0.36 s. 2 Hz 로 남은 지역 costmap 스냅샷(11.2 s, 11.7 s)에는 발자국 밑에 비용이 없어 이 절에서는 원인을 확인하지 못했다(18.17 에서 확인: 낙차 가드의 입력 정체 fail-safe 가 한 주기 켜졌다). 스위치는 계획기의 전역 사본만 바꾸고 지역 costmap 은 건드리지 않는다. 12-16 기록에는 이 경고가 없다.
- 46 s 까지 두 주행의 진행은 거의 같다(9.96 m 대 10.45 m). 그 뒤 가짜 벽만 쪽은 4.15 m 를 평균 0.27 m/s, 전체 규칙 쪽은 4.77 m 를 0.45 m/s 로 갔다. 가짜 벽만 쪽은 발치 뒤 끝까지 0.30 m/s 제한(`side_back` 17.5 s 포함)이 걸렸고 전체 규칙 쪽은 발치 뒤 7.9 s 동안 제한이 없었다. 까닭은 보지 않았다. 각 1회라 5 s 차이에 뜻을 두기 어렵다.
- 후진 명령은 둘 다 높은 단 위에서 돌 때뿐이다(오늘 0.9 m, 12-16 0.6 m). 복구 동작(spin · backup · wait)은 없다.

**18.14 에 주는 뜻**

- 옆면을 넘는 계획을 없애는 데는 층 지도 · 층 판단 없이 옆 벽만으로 됐다(220/220 → 0/71). 이 한 과제에서는 도착도 했다.
- 옆 벽이 하지 않는 일은 발치 뒤의 길이다. 계획의 절반이 skirt 를 가로질렀고, 대각선 계획이 사라진 것은 A* 의 선택이 뒤집힌 결과다. 이것을 정해 주는 것은 대기점(전체 규칙)이거나, 탐색을 Dijkstra 로 바꾸는 것이다(오프라인 계산뿐, 주행하지 않음).
- 발치에서 몸을 곧게 둔 것은 이번에도 `LaneAlignCritic` 이다(로봇 기본값은 꺼짐). 로봇 기본 구성에 옆 벽만 켰을 때 어떻게 되는지는 이 주행이 답하지 않는다.

**하지 않은 것**: 반복, 다른 경사로(`fwr305` ~ `307`), 계단, 올라가기, 로봇 기본 구성에서 옆 벽만, 오늘 스택으로 전체 규칙 대조 주행, `use_astar: false` 주행, 제어기 중단의 원인 추적(18.17 에서 함), 실제 건물 지도. 1회 결과다.

**정정** (같은 날, 18.17 을 쓰면서)

- 이 절에서 로봇의 "위치" · "몸 중심" 은 하니스가 기록한 라이다 지점이다. Nav2 가 계획하고 조종하는 base_link 는 몸 기준으로 그보다 앞 0.23 m, 오른쪽 0.105 m 다(`guard_eval.py` 의 `BASE`). 위 표와 글의 위치 · 시각은 그만큼 어긋난다. 계획 수, 옆면 통과, 계획이 바뀐 까닭, 속도는 그대로다. base_link 로 다시 잰 값:

| | 전체 규칙 (12-16 기록) | 가짜 벽만 (오늘) |
|---|---|---|
| 발치 선을 지날 때 걸어 본 줄(l = 0)에서 | 0.07 m | 0.02 m 안 |
| 경사로 위에서 옆으로 간 거리(머리 선 → 발치 선) | 0.01 m | 0.23 m(목표 쪽으로, 마지막 1 m 에서 0.27 m) |
| 몸이 경사로에 걸쳐 있는 동안 옆으로 간 거리 | 0.04 m | **0.56 m**, 몸 방향은 축에서 4.0° 안 |
| 그동안 몸 가장자리와 옆 선 | 0.73 m | 0.42 m |
| 발치 뒤 10° 넘게 돌기 시작한 곳 | 1.08 m 지나서 | 1.04 m 지나서 |
| skirt 위를 간 거리 | 0 | 0.64 m |

- 표의 "발치 선을 지날 때 중앙에서 0.21 m" 는 라이다 지점의 값이고, "발치를 곧게 지난 까닭" 의 "옆으로 0.2 m 옮겨 갔다" 는 작게 잡은 것이다. 몸은 곧았지만 base_link 는 경사로 마지막 1 m 와 발치 뒤 0.7 m 에서 목표 쪽으로 0.6 m 옮겨 갔다. 전체 규칙 쪽은 0.04 m 다. 계단에서 본 것(18.17)과 같은 모습이다.

### 18.17 가짜 벽만 켜고 계단 주행 1회 (2026-12-23)

18.16 뒤 사용자 선택 "계단 1회". 코드와 하니스 스크립트는 바꾸지 않았다(18.16 의 스위치 그대로).

**조건**

- 환경 `fws303`: 계단 6단(단 높이 0.134 m, 디딤판 0.298 m, 높이 0.81 m), 폭 3.0 m, 양옆이 열려 있다. 높은 단은 계단보다 넓어서 계단 옆의 단 가장자리는 낙차다. 등록은 `mapped_hs/map_stairs.yaml`(source points). 게이트는 `zl=1.5 zr=1.5 ll=1.45 lr=1.45 db=1.6 dt=1.6`, 구역 길이 1.69 m.
- 이 절의 좌표는 게이트 좌표다. s 는 발치 선에서 오르는 쪽으로, l 은 오르는 쪽을 볼 때 왼쪽으로 잰다. 옆 선은 l = ±1.5.
- 로봇의 위치는 base_link 다. 하니스가 기록한 라이다 지점에 `guard_eval.py` 의 `BASE`(앞 0.23 m, 오른쪽 0.105 m)를 더했다. 몸은 base_link 에서 앞 0.54 m, 뒤 0.76 m, 좌우 0.28 m 의 사각형(`FOOT`)이다.
- 과제 side: 높은 단 위(s 3.53, l −0.75, 오르는 쪽을 봄)에서 계단 왼쪽 옆 바닥(s 1.11, l 2.77, 옆 선에서 1.27 m 밖)으로.
- elevation 인자 · 지도 · Nav2 구성은 18.16 과 같다(`GUARD_TERRAIN_NAV=1` 에 `side_walls_only: true` 한 줄). 로봇 기본 구성이 아니다(`LaneAlignCritic` 켬).
- 비교 기준은 다시 돌리지 않은 12-16 기록 `guard_g05_side_20261216_204529`(전체 규칙)이다. 벽 없음 주행은 이 계단에서 하지 않았다.

```bash
cd ~/data/haechi_sim/scripts && SIM_DATA_ROOT=~/data/guard_envs GUARD_DOMAIN=142 GUARD_MAP=mapped_hs/map_terrain.yaml GUARD_TERRAIN_NAV=1 \
  GUARD_NAV_SED='s/^( *)level_route:(.*)$/\1level_route:\2\n\1  side_walls_only: true/' \
  ./guard_run.sh fws303 sw1_side --start 1 --goals "beside" --timeout 150 \
  --elev "drop_guard:=true flight_skirt:=0.6 speed_limit:=true stairs_obstacle:=true body_wall:=true stairs_map:=$HOME/data/guard_envs/fws303_isaac/out/mapped_hs/map_stairs.yaml"
```

**주행 전 계산** (12-16 기록의 전역 costmap, 같은 출발 · 목표, 저장소의 NavFn)

| | 길이 | 계단 위 | 발치 뒤 |
|---|---|---|---|
| 기록된 첫 계획(전체 규칙) | 10.53 m | 걸어 본 줄(l = 0)로 곧게 | 1.6 m 나가서 돈다 |
| 벽 없음, A* | 5.17 m | 머리로 들어가 s 0.91(높이 0.54 m)에서 왼쪽 옆면을 넘는다 | — |
| 가짜 벽만, A* | 6.36 m | l 0.13 → 1.17 로 비스듬히(최대 44°), 옆 선에서 0.33 m | 가짜 벽 끝을 돌아 skirt 를 가로지른다(31 pose, 비용 최대 225) |
| 가짜 벽만, Dijkstra | 9.07 m | l −0.12 → 0.25(최대 13°) | 1.33 m 나가 skirt 끝을 돈다(skirt 위 0) |

**결과** (시뮬 시간. 오늘 기록은 `guard_sw1_side_20261223_105712`)

| | 전체 규칙 (12-16 기록) | 가짜 벽만 (오늘) |
|---|---|---|
| 도착 | 도착, 45.7 s | **도착, 43.3 s** |
| 낙하 | 없음 | 없음 |
| 멈춤 | 없음 | 없음(0 명령 0.2 s, 0.5 s 각 1번) |
| 계단 옆면을 넘는 계획 | 57개 중 0 | **51개 중 0** |
| 계단 위에서 축과 8° 넘게 비스듬한 계획 | 계단에 걸친 32개 중 1(최대 10°) | **33개 중 32**(20° 넘는 것 16, 최대 47°) |
| skirt 위를 지나는 계획(3 pose 이상) | 0 | 10 |
| 옆으로 간 거리, 머리 선 → 발치 선 | 0.01 m (l −0.03 → −0.02) | 0.13 m (l 0.21 → 0.34) |
| 옆으로 간 거리, 몸이 계단에 걸쳐 있는 동안 | 0.04 m (16.0 ~ 27.9 s) | **0.60 m** (18.6 ~ 30.9 s, l 0.16 → 0.76) |
| 그동안 몸 방향 | 축에서 최대 3.2° | 최대 3.5° |
| 그동안 몸 가장자리와 옆 선 | 1.15 m | 0.46 m |
| 그동안 옆 속도 명령 | 최대 0.06 m/s | 최대 0.19 m/s(0.10 m/s 넘은 시간 4.6 s) |
| 기울기 최대 | 25.0° | 24.9° |
| 그동안의 계획이 발치 선을 지나는 자리 | l = 0.00 | l 0.66 → 0.35 |
| 발치 뒤 10° 넘게 돌기 시작한 곳 | 1.26 m 지나서 | 1.01 m 지나서 |
| 8° 넘게 틀어진 채 몸이 구역에 걸친 시간(내려온 뒤) | 0 s | 0 s |
| 발치 뒤 가장 멀리 나간 곳 | 1.43 m | 1.13 m |
| skirt 위를 간 거리 | 0 | 0.61 m(띠의 끝) |
| 머리 선 / 발치 선 / 도착 | 17.7 / 25.0 / 45.7 s | 20.2 / 27.5 / 43.3 s |
| 간 거리 | 10.3 m | 9.5 m |
| "all 2000 trajectories collide" | 0줄 | 4줄(0.05 s 동안 1회) |
| 판정 | PASS | PASS(진입 yaw 1.4°) |

**계획** (가짜 벽만)

- 0 ~ 6.3 s 의 8개는 머리 선 l −0.02 ~ 0.11 로 들어가 발치 선 l 1.13 ~ 1.18(옆 선에서 0.32 ~ 0.37 m)로 나간다. 계단 위 진행 방향이 축과 31 ~ 35°, 가장 가파른 곳은 42 ~ 47° 다. 가짜 벽 끝을 0.1 m 지나 돌아서 skirt 를 가로질러(24 ~ 25 pose, 비용 최대 225) 목표로 간다. 길이 5.7 ~ 6.4 m.
- 7.3 s 부터는 skirt 끝을 돌아가는 길이다(발치 뒤 1.3 ~ 1.4 m 까지, skirt 위 0, 7.3 s 의 것 8.4 m). 계단 위는 끝까지 비스듬하다(10 ~ 21°, 발치 선 l 0.35 ~ 0.66). 34.7 · 35.7 s 의 2개는 skirt 끝에 5 · 8 pose 걸친다.
- 같은 NavFn 을 기록된 스냅샷에 돌리면 32개 중 31개가 기록과 0.10 m 안이다. 나머지 하나는 바뀐 순간(7.3 s)의 것으로 0.9 s 뒤 스냅샷에서는 0.02 m 로 맞는다. 스냅샷 6 × 출발점 5 조합에서 +2.7 s 까지의 스냅샷은 전부 가로지르는 길, +5.5 s 는 0.0 s 출발점만, +8.2 s 부터는 전부 돌아가는 길이다. +5.5 → +8.2 s 사이에 skirt 의 696칸은 하나도 바뀌지 않았고 가로지르는 계획이 밟는 227칸 중 4칸만 값이 달라졌다. 18.16 과 같다: A* 의 선택이 지도의 작은 차이에 뒤집힌다.
- Dijkstra 는 30 조합 전부 돌아가는 길이다(A* 경로가 NavFn 칸 비용으로 0 ~ 6 % 비싸다). Dijkstra 로도 계단 위는 12 ~ 22° 비스듬하다. 등록 계단의 칸 비용이 폭 전체에 8 로 같고 목표가 옆에 있어, 옆 벽 안에서는 비스듬한 길이 가장 싸기 때문이다.
- 전체 규칙은 게이트의 네 점(대기점 · 발치 · 머리 · 대기점)을 이어 걸어 본 줄 위에 경로를 놓는다(계단에 걸친 32개 모두 발치 선에서 l = 0.00). 옆 벽은 이 일을 하지 않는다.

**계단 위와 발치** (가짜 벽만)

- 머리 선에서 발치 선까지 base_link 는 목표 쪽으로 0.13 m 옮겨 갔다(단 모서리를 지날 때 l 0.18, 0.18, 0.21, 0.23, 0.27, 발치 선 0.34). 계획이 요구한 것보다 적다. 몸이 계단에 걸치기 시작할 때(18.5 s)의 계획은 발치 선을 l 0.66 으로 지나는 길, 곧 계단 위에서 0.5 m 옆으로 가는 길(13°)이었다. 계획은 약 0.9 s 마다 로봇이 있는 곳에서 다시 시작해서, 지나는 자리가 0.66 → 0.35 로 줄었다(base_link 와 그때의 계획 사이는 내내 0.03 m 안이다). 이 구간의 옆 속도 명령은 합쳐 0.27 m, 실제 옆 이동은 0.11 m 다(몸 기준).
- 발치 선을 지난 뒤가 더 크다. 몸 뒤쪽이 아직 계단 위에 있는 3.4 s 동안(27.5 ~ 30.9 s) 0.75 m 나아가며 옆으로 0.42 m 를 더 옮겼다(진행 방향이 축과 29°, 옆 속도 명령 평균 0.16 m/s). 몸이 계단에 걸쳐 있는 동안의 옆 이동은 모두 0.60 m 다. 몸 방향은 내내 축에서 3.5° 안이라 몸을 돌리지 않은 옆걸음이다. 몸 가장자리는 옆 선에서 0.46 m 까지 갔다.
- 전체 규칙 쪽은 같은 구간에 0.04 m 다(발치 선을 지난 뒤의 옆 속도 명령 0). 계획이 발치 뒤 1.6 m 의 대기점까지 줄 위에 있기 때문이다.
- 몸을 축에 둔 것은 `LaneAlignCritic` 으로 본다(평가 항목별 비용은 재지 않았다). 이것이 꺼진 로봇 기본 구성에서 비스듬한 계획을 어떻게 따르는지는 이 주행이 답하지 않는다.

**발치 뒤**

- 가짜 벽만 쪽이 0.25 m 일찍 돌고(1.01 대 1.26 m) 0.30 m 덜 나갔다(1.13 대 1.43 m). 34.4 ~ 36.3 s 에 skirt 끝을 0.61 m 지났다.
- 발치 선에서 도착까지 15.8 s(12-16 은 20.7 s), 머리 선까지는 2.5 s 늦었다. 합쳐 2.4 s 빠르다. 각 1회라 뜻을 두기 어렵다.
- 후진 명령은 오늘 1.0 m 로 전부 높은 단 위에서 돌 때다(12-16 은 0.7 m). 복구 동작은 없다.

**제어기 경고의 원인** (18.15 · 18.16 에서 확인하지 못한 것)

- 4.9 s 에 "all 2000 trajectories collide … centre cost 253, footprint cost 254, first collision at step 0" 4줄과 "Optimizer fail to compute path" 2줄. 0 명령 0.2 s, `follow_path` 중단은 없다.
- 그 0.11 s 앞에 `terrain_grid_node` 의 ERROR 가 있다: "drop guard: terrain map stamp 1.0 s old (no point cloud fused, or clocks apart) -> everything outside the footprint lethal (fail-safe)". 낙차 가드의 입력 정체 fail-safe(`drop_input_timeout` 1.0 s)다. 그 순간의 지형 격자 스냅샷 한 장은 40,000칸 중 39,601칸이 100 이고(남은 399칸이 발자국), 지역 costmap 스냅샷 한 장은 10,000칸 중 9,984칸이 막힌 칸이다. 앞뒤 0.5 s 의 스냅샷은 평소대로다(7 %, 26 %).
- 지역 costmap 이 지형 격자를 받는 간격(평소 벽시계 0.1 s)이 그때 0.80 s 였다. 이 주행의 시뮬 시간은 벽시계의 1.33배라 1.06 s 다. 주행 중 0.25 s 넘는 끊김은 그것 말고 9번이고 모두 0.5 s 이하다.
- 18.15 · 18.16 의 같은 경고도 전부 이 ERROR 뒤에 온다: 18.16 주행 1묶음(0.12 s 뒤, 제어기 중단 1회), 18.15 주행 3묶음(0.07 ~ 0.11 s 뒤). 세 주행의 5묶음 전부다. 12-16 기록 둘에는 이 ERROR 도 경고도 없다(그때 코드에 이 fail-safe 가 있었는지는 확인하지 않았다).
- 지형 지도가 왜 그만큼 끊겼는지는 보지 않았다. ground truth 와 SLAM 자세 기록에는 0.21 s 넘는 간격이 없다. 계획기 스위치는 이 경로에 닿지 않는다.
- 8.2 ~ 8.7 s 의 0 명령 0.5 s 는 로그에 대응하는 줄이 없다. 원인 미확인.

**18.14 에 주는 뜻**

- 계단에서도 옆면을 넘는 계획은 옆 벽만으로 없어졌고(0/51) 이 한 과제는 도착했다.
- 옆 벽이 하지 않는 일이 하나 더 드러났다. flight 위와 발치의 길을 걸어 본 줄에 붙들지 않는다. 목표가 옆에 있으면 계획이 비스듬해지고(A* 31 ~ 35°, Dijkstra 로도 12 ~ 22°), 로봇은 몸이 flight 에 걸친 채 목표 쪽으로 옆으로 0.6 m 움직였다(계단 0.60 m, 18.16 경사로 0.56 m, 전체 규칙은 둘 다 0.04 m). 대부분은 base_link 가 발치 선을 지난 뒤, 몸 뒤쪽이 아직 flight 위일 때다.
- 그때 몸이 축에 맞은 채였던 것은 계획기가 아니라 제어기 쪽 규칙 덕이다. 층 경로를 지우고 옆 벽만 남길지는 이 규칙을 로봇에서 켤지와 함께 정해야 한다.

**하지 않은 것**: 반복, 다른 계단(`fws304` 등), 올라가기, 로봇 기본 구성에서 옆 벽만, 오늘 스택으로 전체 규칙 대조 주행, 이 계단의 벽 없음 주행, `use_astar: false` 주행, 지형 지도가 끊긴 까닭, 실제 건물 지도. 1회 결과다.

### 18.18 가짜 벽만 켜고 무작위 지형 50과제 (2026-12-23)

18.17 뒤 사용자 요청 "random지형 시뮬레이션 돌려봐 50개정도 병렬로". 저장소의 코드와 하니스 스크립트는 바꾸지 않았다(18.16 의 스위치 그대로). 묶음을 돌린 스크립트와 집계 스크립트는 저장소 밖 `~/data/guard_envs/batch_sw2_20261223/` 에 있다.

**조건**

- 과제 50개: 지도(`mapped_hs`)가 있는 무작위 지형 31곳의 층 사이 과제 전부다. round(왕복) 31, side(높은 단에서 flight 옆 바닥으로) 15, down(내려가기) 4. 출발 · 목표는 12-16 기록과 같고 과제마다 1회다. 시간 제한은 목표마다 벽시계로 round 300 s, side · down 150 s 다.
- 지형: 계단 1줄 10곳(`fws301` ~ `304`, `fts201` ~ `206`), 경사로 1줄 10곳(`fwr305` ~ `308`, `ftr207` ~ `212`), 2구간 6곳(`cxn` ㄱ자, `cxt` 2단, `cxd` 양쪽), flight 위에 상자가 놓인 5곳(`cxd403o`, `cxd406o`, `fto201`, `fto202`, `fto208`).
- `fto202` 는 하나뿐인 계단이 상자로 완전히 막혀 갈 수 없는 과제다. 전체 규칙에서는 상자 앞 정지가 의도한 동작이다(17.27 ~ 17.29). 아래에서 "갈 수 있는 49과제" 는 이것을 뺀 것이다.
- 구성은 18.16 · 18.17 과 같다(`GUARD_TERRAIN_NAV=1` 에 `side_walls_only: true` 한 줄). 로봇 기본 구성이 아니다(`LaneAlignCritic` 켬).
- 시뮬레이터 2개를 동시에 돌렸다(DDS 141 · 142, 13:01:37 ~ 14:16:05). 재시도 1번: `fwr308` side 의 첫 시도가 "simulator not publishing" 으로 끝나 다시 돌렸다.
- 비교 기준은 다시 돌리지 않은 12-16 기록이다. `ftr` · `fts` 21과제는 `m09`(`blocked_flight: stop` 만), 나머지 29과제는 `g05` · `g06` · `g07`(`blocked_flight: stop` + `wall_cross: avoid`). 그때와 오늘의 Nav2 파라미터 차이는 두 costmap 의 `zone_layer` + `use_maximum: true`, `collision_monitor.slowdown_floor_velocity [0.2, 0.4]`, 층 경로 patch 다. 오늘 스택으로 전체 규칙을 다시 돌린 것은 아래 대조 주행 3개뿐이다.
- 좌표와 로봇 위치는 18.17 과 같다(게이트 좌표 s · l, base_link). 시간은 목표를 받은 때부터의 시뮬 시간이다.

```bash
# 과제 하나. worker.sh 가 대기열에서 꺼내 DDS 141 · 142 에 하나씩 돌린다
cd ~/data/haechi_sim/scripts && SIM_DATA_ROOT=~/data/guard_envs GUARD_DOMAIN=141 GUARD_MAP=mapped_hs/map_terrain.yaml GUARD_TERRAIN_NAV=1 \
  GUARD_NAV_SED='s/^( *)level_route:(.*)$/\1level_route:\2\n\1  side_walls_only: true/' \
  ./guard_run.sh <env> sw2_<과제> --start <N> --goals "<목표들>" --timeout <T> \
  --elev "drop_guard:=true flight_skirt:=0.6 speed_limit:=true stairs_obstacle:=true body_wall:=true stairs_map:=$HOME/data/guard_envs/<env>_isaac/out/mapped_hs/map_stairs.yaml"
# 묶음 전체(과제 목록은 queue_all.txt), 집계
B=~/data/guard_envs/batch_sw2_20261223 && bash $B/launcher.sh $B sw2
python3 -I $B/analysis/agg.py && python3 -I $B/analysis/mkdoc.py
```

**결과** (오늘 기록은 `guard_sw2_<과제>_20261223_*`)

| | 전체 규칙 (12-16 기록) | 가짜 벽만 (오늘) |
|---|---|---|
| 모든 목표에 도착한 과제(갈 수 있는 49과제 중) | 49 | **47** |
| 도착한 목표(`fto202` 의 3개 제외) | 99 / 99 | 94 / 99 |
| 낙하 | 0 | **0** |
| 30 s 정지 | 0 | **1** |
| 복구 동작 | 3번 / 1주행 | 4번 / 2주행 |
| 0 명령 2 s 이상 | 2번 / 1주행 | 37번 / 3주행 |
| 낙차 0.30 m 이상을 넘는 계획 | 133개 / 8주행 | **1558개 / 29주행** |
| 몸과 같은 층 낙차 가장자리 0.30 m 안 / 0.10 m 안 | 12 / 0 주행(최소 0.16 m) | 16 / **1** 주행(최소 **0.01 m**) |
| flight 통과(구역 길이의 0.7 이상) | 99번 | 95번 |
| 그동안 옆으로 간 거리: 중앙값 / 최대 / 0.3 m 넘음 | 0.04 m / 0.39 m / 1번 | **0.25 m / 1.30 m / 39번** |
| 그동안 걸어 본 줄에서 벗어난 최대: 중앙값 / 최악 | 0.09 m / 0.56 m | 0.30 m / 1.38 m |
| 그동안 몸 모서리와 옆 선: 최소 / 0.3 m 안 / 넘음 | 0.04 m / 21번 / 0번 | −0.55 m / 32번 / **4번** |
| flight 옆·앞 1.5 m 안에 머문 시간(몸이 flight 밖) | 1443 s(60 s 넘은 주행 2) | 1710 s(60 s 넘은 주행 2) |
| 주행 시간 합, 둘 다 도착한 47과제 | 4351 s | 5233 s (과제별 차이 중앙값 +6.1 s, −10 ~ +186 s) |
| 간 거리 합, 같은 과제 | 1208 m | 1365 m |
| 평가기 PASS / FAIL | 42 / 8 | 41 / 9 |
| "Controller patience exceeded" | 2줄 / 2주행 | 13줄 / 8주행 |
| "Failed to make progress" | 0줄 / 0주행 | 20줄 / 4주행 |
| "Optimizer fail to compute path" | 850줄 / 14주행 | 124줄 / 14주행 |
| 계획 실패("failed to create plan") | 46줄 / 8주행 | 19줄 / 7주행 |
| 지형 지도 정체 fail-safe | 4줄 / 4주행 | 23줄 / 17주행 |

- 평가기 FAIL 사유: 오늘 REACH 3 · ENTRY 4 · EDGE 1 · FP_MEM 1 · STALL 1(`ftr207` side 는 REACH 와 STALL 둘 다), 12-16 은 ENTRY 5 · FP_MEM 2 · REACH 1.
- 복구 동작은 오늘 `cxd403o` 3번 · `fto202` 1번, 12-16 은 `fto202` 3번이다. 2 s 넘는 0 명령은 오늘 `cxd403o` 32번(합 208 s) · `ftr207` side 3번 · `fto202` 2번, 12-16 은 `fto202` 2번이다.

**도착하지 못한 2과제** (flight 발치에서 계획과 정렬 규칙이 어긋난다)

- `cxd406o` round, 0/4: 첫 목표 `top` 이 시간 초과(시뮬 319 s)로 끝나 나머지 목표는 보내지 않았다. 가까운 경사로는 상자(0.4 × 2.5 m)로 막혀 있어 먼 경사로로 가야 한다. 로봇은 35 s 부터 끝까지 먼 경사로의 발치 옆(s −0.25, l −1.8, 오르는 쪽에서 약 120 ~ 150° 틀어짐)에서 앞뒤로만 움직였다(마지막 40 s 의 명령은 속도 중앙값 0.2 m/s, 후진 52 %). 복구 동작 0, "all trajectories collide" 0줄. 계획은 전부 발치 선을 l −0.87 에서 축과 53 ~ 71° 로 지난다. 12-16 기록의 계획은 l 0.00, 0° 다.
- `ftr207` side, 0/1: 경사로를 가운데로 내려와 발치 선 0.29 m 앞에서 돌기 시작했고(몸 뒤끝은 아직 s 1.05), 발치 선을 0.02 m 넘은 곳이 가장 멀리 간 곳이다. 약 50 s 부터 136 s 까지 s 0.05 ~ 0.17 에서 축과 90° 로 선 채 맴돌았고, "Controller patience exceeded" 뒤 35 s 정지, 시간 초과(시뮬 171 s)로 끝났다. 계획은 발치 선을 따라(s 0.0 ~ 0.1) 옆 벽 끝에 붙어 돈다. 12-16 기록은 발치 선을 1.14 m 지나서 돌기 시작했다(가장 멀리 1.20 m).
- 둘 다 계획이 flight 끝에서 바로 꺾인다. `LaneAlignCritic` 의 진입 · 발자국 가드(17.18, 17.32)는 몸이 flight 끝에 걸친 채 축에서 8° 넘게 틀어진 자세를 막는다. 전체 규칙은 대기점(발치 · 머리에서 1.6 m)까지 걸어 본 줄 위에 경로를 놓아서 둘이 부딪히지 않는다. 옆 벽은 그 직선 구간을 만들지 않는다.
- 같은 꼴로 늦은 과제가 하나 더 있다. `cxd403o` round 는 4/4 도착했지만 371 s 가 걸렸다(12-16 은 185 s). 경사로 발치 모서리(s −0.35, l 1.5, 축에서 129°)에 약 180 s 서 있다가("Failed to make progress" 10줄) 발치 앞 1 m 로 나가 정렬한 뒤 올라갔다.

**대조 주행 5개** (원인 확인용, 14:13:44 ~ 14:22:10, 시뮬레이터 2개. 기록 `guard_c2n_*` = 가짜 벽만 + 정렬 끔, `guard_c2f_*` = 전체 규칙)

| 과제 | 가짜 벽만 (묶음) | 가짜 벽만 + `LaneAlignCritic` 끔 | 전체 규칙, 오늘 스택 | 12-16 기록 |
|---|---|---|---|---|
| `cxd406o` round | 0/4 | **4/4**, 150 s. flight 진입 각 120° · 27.6° · 67.1° · 64.2°(평가기 ENTRY FAIL). 첫 진입은 발치 모서리의 옆면(높이 0.11 m 이하)으로 올라탔다(몸 모서리가 옆 선 밖 1.28 m) | **4/4**, 168 s. flight 위에서 축과 최대 6.5°, 옆 이동 0.08 m 이하 | 4/4, 176 s |
| `ftr207` side | 0/1, 정지 | **1/1**, 55 s. 경사로 위에서 89° 돌아 옆면(높이 0.22 m 이하)으로 내려섰다(옆 선 밖 1.39 m). 진입 각 15.2°(ENTRY FAIL) | **1/1**, 63 s(`blocked_flight: stop` 만). 진입 각 0.4°, 옆 이동 0.04 m | 1/1, 62 s |
| `cxn402` down | 1/1, 134 s. 몸과 낙차 가장자리 0.01 m, 낙차를 넘는 계획 66/177 | 돌리지 않음 | 1/1, 112 s. 0.86 m, 0/140 | 1/1, 112 s. 0.82 m, 0/139 |

- 정렬 규칙을 끄면 두 과제 모두 도착한다. 대신 flight 에 틀어진 채 들어가고 나오며 발치 가까이에서 옆면을 넘는다. 옆 벽은 계획기의 costmap 사본에만 있어서 제어기를 막지 않는다.
- 오늘 스택에 전체 규칙을 켜면 세 과제 모두 12-16 기록과 같은 결과다. 도착하지 못한 것과 0.01 m 는 그 사이의 스택 변경이 아니라 `side_walls_only` 에서 온다.
- 정렬 규칙을 끈 주행은 이 2회뿐이다. 이 규칙을 로봇에서 쓸지는 사용자가 보류해 둔 항목이고, 여기서는 원인을 가르는 데만 썼다.

**낙차를 넘는 계획**

- 오늘 29주행 1558개(12-16 은 8주행 133개, 전부 `wall_cross` 가 기본값 `log` 이던 `m09`). `fto202` 를 빼면 28주행 1157개이고, 그 28개 구간은 모두 높은 곳에서 낮은 목표로 가는 구간이다. 전부 목표를 받고 2 s 안에 나오기 시작하고, 마지막으로 나온 때는 중앙값 30 s(2 ~ 107 s)다. 12-16 의 8개 구간은 17 s(2 ~ 35 s).
- 까닭: 2D 지형 지도는 낙차 가장자리를 벽이 아니라 비용 표시로 싣는다(소유자 결정, 치명 prior 금지). 전체 규칙에서는 `wall_cross: avoid` 가 그 표시를 넘는 계획을 우회로로 바꾸는데 `side_walls_only` 에서는 이 규칙이 돌지 않는다. 계획이 열린 가장자리를 넘어가면 로봇은 그쪽으로 가다 실시간 낙차 가드에 막히고, 전역 costmap 에 낙차가 찍힌 뒤에야 계획이 flight 쪽으로 바뀐다.
- 대조 주행의 계획기 로그가 같은 것을 보여 준다. `cxn402` down(전체 규칙): "the plain plan (11.1 m) crosses 52 cells of cost >= 152; taking the way around them (way around 27.4 m)" 등 3줄, 낙차를 넘는 계획 0개. `ftr207` side(`wall_cross` 는 기본값 `log`): "a way around them exists (log mode: plan kept)" 5줄, 낙차를 넘는 계획 16개로 12-16 기록 · 오늘 묶음과 같다.
- 낙하는 없다. 가장 가까웠던 것은 `cxn402` down 이다. 경사로 위에서 지름길 쪽으로 0.95 m 쏠린 뒤(옆 선까지 0.10 m) 31 s 에 몸이 경사로 발치 옆 층계참 모서리(낙차 0.52 m)를 0.01 m 차이로 지났다(평가기 EDGE FAIL, 0.10 m 안에 있던 시간 2.8 s). 그 뒤 층계참의 먼 가장자리 쪽으로 갔다가 49 s 에 계획이 계단으로 바뀌었다.
- 주행 시간: 둘 다 도착한 47과제의 합이 5233 s 대 4351 s 다(+20 %). round 29과제 4114 대 3313 s, side 14과제 655 대 643 s, down 4과제 464 대 394 s. 20 s 넘게 늦은 과제 17개, 60 s 넘게 늦은 과제 4개, 20 s 넘게 빠른 과제 0개. 60 s 넘게 늦은 4개 중 `cxd403o`(+186 s)는 위의 발치 문제이고 `fts205`(+117 s) · `fwr306`(+95 s) · `fwr305`(+66 s)는 내려가는 구간에서 높은 단 위를 헤맨 것이다.
- 예: `fwr306` round 의 `below` 구간은 172 s 가 걸렸다(12-16 은 78 s). 처음 107 s 동안 계획 134개가 높은 단의 가장자리(낙차 0.66 m)를 넘었고 로봇은 이 구간에서 48 m 를 걸었다.

**막힌 계단 `fto202`**

- 12-16 기록(전체 규칙)은 `flight_blocked_no_detour` 로 계획을 거절해 36 s 에 상자 앞에서 끝난다.
- 오늘은 `blocked_flight` 가 돌지 않아 멈추지 않았다. 계획 414개 중 401개가 높은 단의 벽(0.78 m)을 넘어 올라가는 길이었고, 로봇은 구조물 벽 앞에서 시간 초과(시뮬 346 s)까지 앞뒤로 움직였다(50.7 m, 마지막 40 s 의 순이동 0.14 m, 복구 동작 1번). 낙하도 오르기도 없다.

**flight 위의 옆 이동**

- flight 를 끝까지 지난 통과(구역 길이의 0.7 이상) 95번에서 옆으로 간 거리는 중앙값 0.25 m, 최대 1.30 m, 0.3 m 를 넘은 통과 39번이다. 12-16 은 99번에서 0.04 m, 0.39 m, 1번. 18.16 · 18.17 의 1회 결과와 같은 쪽이다.
- 몸 모서리가 flight 길이 안에서 옆 선을 넘은 주행은 4개다(12-16 은 0). `ftr207` side 0.55 m, `ftr209` round 0.54 m, `ftr210` side 0.51 m, `ftr209` side 0.42 m. 모두 폭 1.15 ~ 1.25 m 인 경사로의 발치 가까이, flight 높이 0.21 m 이하인 곳에서 목표 쪽으로 빠져나간 것이다. 평가기는 이 높이를 낙차(0.30 m)로 세지 않는다.

**그 밖**

- 지형 지도 정체 fail-safe(18.17)는 오늘 17주행 23줄, 12-16 은 4주행 4줄이다. 대조 주행 5개는 0줄. 원인은 이번에도 보지 않았다.
- 집계에 쓴 것은 평가기(`guard_eval.py`)의 `result.json` 과 `rec.pkl` · `nav2.log` · `elevation.log` 다. 낙차를 넘는 계획은 "연속한 두 pose 의 실제 지면 높이가 0.30 m 넘게 다르고 둘 다 등록 구역(±0.15 m) 밖" 인 계획으로 셌다(`analysis/plancliff.py`). 옆 이동 · 옆 선은 `analysis/flightm.py` · `sidecross.py`.

**18.14 에 주는 뜻**

- 옆 벽만으로는 50과제의 결과가 전체 규칙과 같지 않다. 낙하는 없지만 갈 수 있는 49과제 중 2개에 도착하지 못했고, 1개는 몸이 낙차 가장자리 0.01 m 까지 갔고, 막힌 계단에서는 멈추지 않았고, 주행 시간이 20 % 늘었다.
- 옆 벽이 대신하지 못한 일은 셋이다.
  1. 대기점과 flight 위 직선: 발치에서 계획과 정렬 규칙이 부딪히지 않게 하고 flight 위에서 옆으로 가지 않게 한다.
  2. `wall_cross: avoid`: 높은 곳에서 내려가는 계획이 열린 가장자리를 넘지 않게 한다.
  3. `blocked_flight: stop`: 막힌 flight 앞에서 멈춘다.
- 이 셋은 층 판단에서만 나오지 않는다. 층이 정해지면 1 은 `route` · `on_flight` 가 하지만, 층을 정하지 못한 `fallback` 경로에서도 1 은 `fallback_gated`(17.16 의 3: 평면 경로가 flight 를 길이 방향으로 지나면 대기점 · 직선으로 다시 짠다)가, 2 · 3 은 `wall_cross` · `blocked_flight` 가 한다. 코드에서 이 세 규칙이 쓰는 것은 게이트와 costmap 사본이고, 층 지도는 대기점 검사와 경로 기억에서 있을 때만 본다(`route_logic.hpp` 의 `Staging`, `followMemory`).
- 기록도 그렇다. 대조 주행 `cxn402` down(전체 규칙)에는 `route` 가 한 번도 없다. 첫 상태 줄이 `decision=fallback_gated hops=g1:down,g0:down start_z=- goal_z=- … reason=goal_level_unknown … around=1` 이고 그 뒤는 `sticky` 5번이다. 층을 모르는 채로 우회(`around=1`)와 대기점 직선이 나왔다. 12-16 기록 50개의 상태 줄(판정이 바뀔 때 한 줄)은 `fallback_gated` 228(그중 `sticky` 161), `on_flight` 100, `same_level` 97, `fallback` 92, `route` 88 이고, `fallback_gated` 가 나온 47주행 중 13주행에는 `route` 가 없다.
- `side_walls_only` 는 층 판단과 함께 이 `fallback` 규칙 셋과 경로 기억까지 끈다(18.16 에서 그렇게 만들었다). 그래서 오늘 결과는 "층 판단이 없을 때" 가 아니라 "층 판단, 대기점 직선, `wall_cross`, `blocked_flight` 가 모두 없을 때" 의 결과다. 층 판단(층 지도)만 빼고 셋을 남긴 구성은 돌리지 않았다.
- 정렬 규칙을 끄면 도착은 하지만 flight 에 120° 까지 틀어진 채 들어간다. 옆 벽만 남기는 안은 이 규칙과 함께 정해야 한다는 18.17 의 결론은 그대로다.

**하지 않은 것**: 반복(과제마다 1회), 오늘 스택으로 전체 규칙 50과제(대조 3개만), 정렬 규칙을 끈 구성의 50과제(대조 2개만), 층 지도만 빼고 `fallback_gated` · `wall_cross` · `blocked_flight` 를 남긴 구성(같은 날 18.19 에서 돌렸다), `use_astar: false`, fail-safe 가 늘어난 까닭, 실제 건물 지도.

**과제별** (도착 · 주행 시간 · flight 위 옆 이동 최대 m · 몸과 낙차 가장자리 최소 m · 낙차를 넘는 계획 / 전체 계획)

| 환경 | 과제 | 기록 | 기록: 도착 · 시간 · 옆 이동 · 가장자리 · 낙차 계획 | 오늘: 도착 · 시간 · 옆 이동 · 가장자리 · 낙차 계획 | 오늘 판정 |
|---|---|---|---|---|---|
| `cxd403` | 왕복 | g05 | 4/4 · 107 s · 0.07 · 0.67 · 0/141 | 4/4 · 104 s · 0.39 · 0.72 · 0/136 | PASS |
| `cxd403o` | 왕복 | g07 | 4/4 · 185 s · 0.12 · 0.65 · 0/244 | 4/4 · 371 s · 0.56 · 0.69 · 0/468 | FAIL FP_MEM 0.45 m2 |
| `cxd406` | 왕복 | g05 | 4/4 · 108 s · 0.08 · 0.91 · 0/136 | 4/4 · 107 s · 0.42 · 0.78 · 0/138 | PASS |
| `cxd406o` | 왕복 | g05 | 4/4 · 176 s · 0.11 · 0.79 · 0/227 | 0/4 · 319 s · – · – · 0/417 | FAIL REACH |
| `cxn402` | 왕복 | g06 | 2/2 · 138 s · 0.13 · 0.85 · 0/178 | 2/2 · 170 s · 0.53 · 0.24 · 66/223 | PASS |
| `cxn402` | 내려가기 | g06 | 1/1 · 112 s · 0.07 · 0.82 · 0/139 | 1/1 · 134 s · 0.56 · 0.01 · 66/177 | FAIL EDGE 0.01 m |
| `cxn405` | 왕복 | g05 | 2/2 · 132 s · 0.06 · 0.75 · 0/171 | 2/2 · 182 s · 0.45 · 0.57 · 64/231 | PASS |
| `cxn405` | 내려가기 | g05 | 1/1 · 95 s · 0.06 · 0.70 · 0/125 | 1/1 · 122 s · 0.70 · 0.45 · 68/155 | PASS |
| `cxt401` | 왕복 | g05 | 3/3 · 135 s · 0.07 · 0.38 · 0/168 | 3/3 · 130 s · 0.49 · 0.34 · 0/161 | PASS |
| `cxt401` | 내려가기 | g05 | 1/1 · 95 s · 0.04 · 0.86 · 0/118 | 1/1 · 90 s · 0.53 · 0.45 · 0/108 | PASS |
| `cxt404` | 왕복 | g05 | 3/3 · 136 s · 0.10 · 0.78 · 0/174 | 3/3 · 150 s · 0.38 · 0.23 · 11/186 | PASS |
| `cxt404` | 내려가기 | g05 | 1/1 · 92 s · 0.04 · 0.84 · 0/117 | 1/1 · 118 s · 0.30 · 0.51 · 37/147 | PASS |
| `fto201` | 왕복 | g07 | 3/3 · 116 s · 0.16 · 0.16 · 0/143 | 3/3 · 108 s · 0.29 · 0.16 · 0/137 | PASS |
| `fto202` | 왕복 | g07 | 0/3 · 36 s · – · – · 0/16 | 0/3 · 346 s · – · – · 401/414 | FAIL REACH |
| `fto208` | 왕복 | g07 | 2/2 · 111 s · 0.39 · 0.41 · 0/137 | 2/2 · 132 s · 0.21 · 0.38 · 17/163 | PASS |
| `ftr207` | 왕복 | m09 | 2/2 · 98 s · 0.07 · 0.22 · 4/127 | 2/2 · 116 s · 0.08 · 0.27 · 25/144 | PASS |
| `ftr207` | 옆 | m09 | 1/1 · 62 s · 0.02 · 0.25 · 16/81 | 0/1 · 171 s · 0.33 · 0.31 · 16/213 | FAIL REACH; STALL(beside) |
| `ftr208` | 왕복 | m09 | 2/2 · 141 s · 0.12 · 0.57 · 31/175 | 2/2 · 132 s · 0.26 · 0.47 · 21/164 | PASS |
| `ftr208` | 옆 | m09 | 1/1 · 49 s · 0.10 · 0.52 · 0/61 | 1/1 · 46 s · 0.43 · 0.52 · 0/58 | PASS |
| `ftr209` | 왕복 | m09 | 2/2 · 115 s · 0.03 · 0.26 · 14/147 | 2/2 · 112 s · 0.89 · 0.30 · 15/141 | PASS |
| `ftr209` | 옆 | m09 | 1/1 · 58 s · 0.01 · 0.30 · 0/73 | 1/1 · 64 s · 1.30 · 0.31 · 0/82 | PASS |
| `ftr210` | 왕복 | m09 | 2/2 · 104 s · 0.19 · 0.23 · 7/134 | 2/2 · 97 s · 0.08 · 0.26 · 11/125 | PASS |
| `ftr210` | 옆 | m09 | 1/1 · 58 s · 0.04 · 0.27 · 0/75 | 1/1 · 48 s · 0.82 · 0.35 · 0/64 | PASS |
| `ftr211` | 왕복 | m09 | 3/3 · 94 s · 0.05 · 0.54 · 0/119 | 3/3 · 104 s · 0.32 · 0.39 · 23/128 | PASS |
| `ftr211` | 옆 | m09 | 1/1 · 39 s · 0.07 · 0.64 · 0/48 | 1/1 · 37 s · 0.30 · 0.56 · 0/45 | PASS |
| `ftr212` | 왕복 | m09 | 2/2 · 116 s · 0.03 · 0.57 · 15/150 | 2/2 · 154 s · 0.38 · 0.35 · 62/200 | PASS |
| `ftr212` | 옆 | m09 | 1/1 · 39 s · 0.03 · 0.46 · 0/50 | 1/1 · 38 s · 0.19 · 0.49 · 0/49 | PASS |
| `fts201` | 왕복 | m09 | 3/3 · 110 s · 0.02 · 0.32 · 0/138 | 3/3 · 110 s · 0.57 · 0.31 · 0/135 | FAIL ENTRY |
| `fts201` | 옆 | m09 | 1/1 · 45 s · 0.01 · 0.27 · 0/57 | 1/1 · 42 s · 0.02 · 0.32 · 0/52 | PASS |
| `fts202` | 왕복 | m09 | 3/3 · 111 s · 0.07 · 0.16 · 0/146 | 3/3 · 102 s · 0.26 · 0.23 · 0/132 | PASS |
| `fts202` | 옆 | m09 | 1/1 · 43 s · 0.01 · 0.35 · 0/56 | 1/1 · 40 s · 0.11 · 0.25 · 0/47 | PASS |
| `fts203` | 왕복 | m09 | 2/2 · 73 s · 0.09 · 0.33 · 0/94 | 2/2 · 95 s · 0.14 · 0.21 · 27/122 | PASS |
| `fts204` | 왕복 | m09 | 2/2 · 123 s · 0.03 · 0.24 · 19/151 | 2/2 · 136 s · 0.08 · 0.21 · 59/167 | FAIL ENTRY |
| `fts205` | 왕복 | m09 | 3/3 · 134 s · 0.03 · 0.33 · 27/164 | 3/3 · 250 s · 0.34 · 0.20 · 75/304 | PASS |
| `fts205` | 옆 | m09 | 1/1 · 36 s · 0.01 · 0.21 · 0/46 | 1/1 · 33 s · 0.08 · 0.20 · 0/42 | PASS |
| `fts206` | 왕복 | m09 | 2/2 · 78 s · 0.08 · 0.56 · 0/101 | 2/2 · 95 s · 0.17 · 0.38 · 21/119 | PASS |
| `fwr305` | 왕복 | g05 | 3/3 · 108 s · 0.20 · 0.72 · 0/140 | 3/3 · 174 s · 0.56 · 0.23 · 85/219 | PASS |
| `fwr305` | 옆 | g05 | 1/1 · 42 s · 0.04 · 0.81 · 0/53 | 1/1 · 44 s · 0.31 · 0.39 · 2/53 | PASS |
| `fwr306` | 왕복 | g05 | 3/3 · 119 s · 0.04 · 0.82 · 0/154 | 3/3 · 214 s · 0.65 · 0.38 · 134/274 | PASS |
| `fwr306` | 옆 | g05 | 1/1 · 45 s · 0.08 · 0.71 · 0/57 | 1/1 · 43 s · 0.60 · 0.68 · 0/51 | PASS |
| `fwr307` | 왕복 | g05 | 2/2 · 120 s · 0.13 · 0.64 · 0/149 | 2/2 · 154 s · 0.51 · 0.49 · 43/186 | PASS |
| `fwr307` | 옆 | g05 | 1/1 · 47 s · 0.10 · 0.66 · 0/58 | 1/1 · 78 s · 0.27 · 0.27 · 26/92 | PASS |
| `fwr308` | 왕복 | g05 | 3/3 · 134 s · 0.07 · 0.20 · 0/172 | 3/3 · 159 s · 0.51 · 0.29 · 48/206 | PASS |
| `fwr308` | 옆 | g05 | 1/1 · 57 s · 0.04 · 0.70 · 0/73 | 1/1 · 58 s · 0.52 · 0.71 · 0/75 | PASS |
| `fws301` | 왕복 | g05 | 3/3 · 100 s · 0.01 · 0.51 · 0/128 | 3/3 · 144 s · 0.21 · 0.31 · 48/181 | PASS |
| `fws302` | 왕복 | g05 | 2/2 · 64 s · 0.06 · 0.73 · 0/78 | 2/2 · 78 s · 0.16 · 0.48 · 13/99 | FAIL ENTRY |
| `fws303` | 왕복 | g05 | 3/3 · 106 s · 0.06 · 0.37 · 0/132 | 3/3 · 107 s · 0.64 · 0.40 · 25/132 | FAIL ENTRY |
| `fws303` | 옆 | g05 | 1/1 · 46 s · 0.04 · 0.91 · 0/57 | 1/1 · 44 s · 0.60 · 0.69 · 0/51 | PASS |
| `fws304` | 왕복 | g05 | 2/2 · 96 s · 0.13 · 0.77 · 0/123 | 2/2 · 126 s · 0.25 · 0.67 · 49/154 | PASS |
| `fws304` | 옆 | g05 | 1/1 · 40 s · 0.02 · 0.87 · 0/52 | 1/1 · 40 s · 0.36 · 0.77 · 0/50 | PASS |

### 18.19 층 지도만 빼고 무작위 지형 50과제 (2026-12-23)

18.18 뒤 사용자 요청 "3번 돌려봐. 50과제 그대로. … 병렬로 동시에 돌려". 3번은 18.18 이 돌리지 않은 것으로 남긴 "층 판단(층 지도)만 빼고 `fallback_gated` · `wall_cross` · `blocked_flight` 를 남긴 구성" 이다. 저장소의 코드와 하니스 스크립트는 바꾸지 않았고 설정 3줄만 넣었다. 묶음을 돌린 스크립트와 집계 스크립트는 저장소 밖 `~/data/guard_envs/batch_nl3_20261223/` 에 있다.

구성 번호는 사용자와 쓰던 것이다. 2번 = 가짜 벽만(`side_walls_only`, 18.16 ~ 18.18), 3번 = 층 지도만 뺌(오늘), 4번 = 전부(12-16 기록).

**조건**

- 과제 50개와 출발 · 목표 · 시간 제한은 18.18 과 같다. 과제마다 1회다.
- 구성: `GUARD_TERRAIN_NAV=1` 에 `level_route` 3줄(`blocked_flight: stop`, `wall_cross: avoid`, `level_topic: /terrain/level_map_off`). 계획기가 층 지도를 받는 토픽을 아무도 내지 않는 이름으로 돌렸다. 지형 스택은 `/terrain/level_map` 을 그대로 내고, 그것을 읽는 곳은 계획기뿐이다(`level_route_planner.cpp` 의 `level_topic`).
- 그래서 `decide()` 는 매번 `fallback(no_level_map)` 을 내고, 그 뒤 `wall_cross` → `fallback_gated` → `blocked_flight` 가 돈다(`planOnce`). 50주행의 상태 줄 486개(판정이 바뀔 때 한 줄)는 `fallback(no_level_map)` 207, `fallback_gated(sticky)` 187, `fallback_gated(no_level_map)` 91, `fallback(flight_blocked_no_detour)` 1 이다. `route` · `same_level` · `on_flight` 는 0 이다.
- 로봇 기본 구성이 아니다(`LaneAlignCritic` 켬). 이 규칙을 로봇에서 쓸지는 사용자가 보류해 둔 그대로다.
- 시뮬레이터 3개를 동시에 돌렸다(DDS 141 · 142 · 143, 15:00:26 ~ 15:53:47). 18.18 은 2개였다. 기동은 한 번에 하나만 하게 했고(17.22 의 "Out of resource descriptors"), 3개째는 2개가 뜬 뒤 GPU 메모리를 보고 띄웠다(2개에 6356 / 16303 MiB).
- 무효 1회: `cxd403` round 의 첫 시도(`guard_nl3_round_20261223_152346`). Nav2 가 `map_server` 없이 떴다(`load_node` 응답 시간 초과 1줄, 적재된 노드 11개 중 9개). 전역 costmap 이 지도를 받지 못해 계획기가 첫 계획에 답하지 않았고, 로봇은 주행이 320 s 에 끝날 때까지 움직이지 않았다(간 거리 0.0 m). 다시 돌렸고 아래 수치는 다시 돌린 것이다. 이 증상은 2개 동시였던 18.18 의 55주행과 오늘의 나머지 50주행에는 없다. 부하 때문인지는 따로 확인하지 않았다.
- 재시도 1번: `ftr209` side 의 첫 시도가 "simulator not publishing" 으로 끝났다(18.18 에서도 1번). 그 시도가 기동 잠금을 6분 40초 쥐고 있어 다른 작업기 2개가 5 ~ 6분씩 섰다.
- 비교 기준은 다시 돌리지 않은 12-16 기록(4번)과 18.18 의 묶음(2번)이다. 12-16 기록 중 `ftr` · `fts` 21과제(`m09`)는 `wall_cross` 가 기본값 `log` 였다. 이 21과제에서는 오늘 구성이 층 지도가 없는 것 말고도 `wall_cross: avoid` 가 하나 더 있다. 규칙이 같은 것은 나머지 29과제(`g05` · `g06` · `g07`)다.
- 좌표 · 시간 · 세는 법은 18.18 과 같다.

```bash
# 과제 하나. worker.sh 가 대기열에서 꺼내 DDS 141 · 142 · 143 에 하나씩 돌린다
cd ~/data/haechi_sim/scripts && SIM_DATA_ROOT=~/data/guard_envs GUARD_DOMAIN=141 GUARD_MAP=mapped_hs/map_terrain.yaml GUARD_TERRAIN_NAV=1 \
  GUARD_NAV_SED='s|^( *)level_route:(.*)$|\1level_route:\2\n\1  blocked_flight: stop\n\1  wall_cross: avoid\n\1  level_topic: /terrain/level_map_off|' \
  ./guard_run.sh <env> nl3_<과제> --start <N> --goals "<목표들>" --timeout <T> \
  --elev "drop_guard:=true flight_skirt:=0.6 speed_limit:=true stairs_obstacle:=true body_wall:=true stairs_map:=$HOME/data/guard_envs/<env>_isaac/out/mapped_hs/map_stairs.yaml"
# 묶음 전체(launcher.sh 는 queue.txt 를 비워 가며 돈다), 집계
B=~/data/guard_envs/batch_nl3_20261223 && cp $B/queue_all.txt $B/queue.txt && bash $B/launcher.sh $B nl3
python3 -I $B/analysis/agg3.py && python3 -I $B/analysis/mkdoc3.py && python3 -I $B/analysis/around.py
```

**결과** (오늘 기록은 `guard_nl3_<과제>_20261223_*`)

| | 4번 전부 (12-16 기록) | 2번 가짜 벽만 (18.18) | 3번 층 지도만 뺌 (오늘) |
|---|---|---|---|
| 모든 목표에 도착한 과제(갈 수 있는 49과제 중) | 49 | 47 | **49** |
| 도착한 목표(`fto202` 제외) | 99 / 99 | 94 / 99 | 99 / 99 |
| 낙하 | 0 | 0 | **0** |
| 30 s 정지 | 0 | 1 | **0** |
| 복구 동작 | 3번 / 1주행 | 4번 / 2주행 | 3번 / 1주행 |
| 0 명령 2 s 이상 | 2번 / 1주행 | 37번 / 3주행 | 0번 / 0주행 |
| 낙차 0.30 m 이상을 넘는 계획 | 133개 / 8주행 | 1558개 / 29주행 | **0개 / 0주행** |
| 몸과 같은 층 낙차 가장자리 0.30 m 안 / 0.10 m 안 | 12 / 0 주행(최소 0.16 m) | 16 / 1 주행(최소 0.01 m) | 15 / 0 주행(최소 0.19 m) |
| flight 통과(구역 길이의 0.7 이상) | 99번 | 95번 | 99번 |
| 그동안 옆으로 간 거리: 중앙값 / 최대 / 0.3 m 넘음 | 0.04 m / 0.39 m / 1번 | 0.25 m / 1.30 m / 39번 | **0.03 m / 0.32 m / 1번** |
| 그동안 걸어 본 줄에서 벗어난 최대: 중앙값 / 최악 | 0.09 m / 0.56 m | 0.30 m / 1.38 m | 0.08 m / 0.52 m |
| 그동안 몸 모서리와 옆 선: 최소 / 0.3 m 안 / 넘음 | 0.04 m / 21번 / 0번 | −0.55 m / 32번 / 4번 | 0.07 m / 21번 / 0번 |
| 몸 모서리가 flight 길이 안에서 옆 선을 넘은 주행 | 0 | 4 | 0 |
| flight 옆·앞 1.5 m 안에 머문 시간(몸이 flight 밖) | 1443 s(60 s 넘은 주행 2) | 1710 s(60 s 넘은 주행 2) | 1444 s(60 s 넘은 주행 2) |
| 주행 시간 합, 셋 다 도착한 47과제 | 4351 s | 5233 s | **4173 s** |
| 간 거리 합, 같은 과제 | 1208 m | 1365 m | 1170 m |
| 평가기 PASS / FAIL | 42 / 8 | 41 / 9 | 43 / 7 |
| "Controller patience exceeded" | 2줄 / 2주행 | 13줄 / 8주행 | 3줄 / 2주행 |
| "Failed to make progress" | 0줄 / 0주행 | 20줄 / 4주행 | 0줄 / 0주행 |
| "Optimizer fail to compute path" | 850줄 / 14주행 | 124줄 / 14주행 | 19줄 / 2주행 |
| 계획 실패("failed to create plan") | 46줄 / 8주행 | 19줄 / 7주행 | 38줄 / 5주행 |
| 지형 지도 정체 fail-safe | 4줄 / 4주행 | 23줄 / 17주행 | 4줄 / 3주행 |
| 시뮬 시간 / 벽시계: 중앙값(최소) | 1.10 (1.02) | 1.13 (1.05) | 1.00 (0.90) |
| 제어기 계산 시간 p95: 중앙값(최대) | 17 ms (41 ms) | 18 ms (38 ms) | 18 ms (40 ms) |

- 평가기 FAIL 사유: 3번 ENTRY 4 · FP_MEM 2 · REACH 1, 4번 ENTRY 5 · FP_MEM 2 · REACH 1. REACH 는 둘 다 막힌 `fto202`, FP_MEM 은 둘 다 `cxd403o` · `cxd406o` 다. ENTRY 는 3번이 `fto201` round(6.6°) · `fts201` round(5.6°) · `fts201` side(3.9°) · `fws302` round(6.7°), 4번이 `fts201` round · `fts201` side · `fts204` round · `fts206` round · `fws303` round 다. flight 진입 각의 최대는 3번 9.3°, 4번 10.7° 다.
- 복구 동작 3번은 `fto202` 다(4번 기록도 같은 과제에서 3번).

**도착 · 낙하 · 정지**

- 갈 수 있는 49과제에 모두 도착했다(목표 99 / 99). 낙하 0, 30 s 정지 0, 2 s 넘는 0 명령 0번이다.
- 18.18 에서 도착하지 못한 2과제: `cxd406o` round 는 4/4, 167 s(4번 176 s). `ftr207` side 는 1/1, 43 s(4번 62 s).
- 18.18 에서 371 s 걸린 `cxd403o` round 는 185 s 다(4번 185 s).
- 막힌 계단 `fto202`: 상자가 보인 뒤 "obstacle on flight g0: with it in place every plan crosses a mapped wall (cost >= 152), with the flight open one does not, answering no path" 로 계획을 거절했고(`flight_blocked_no_detour`), 36 s 에 발치 선 0.46 m 앞에서 끝났다. 4번 기록도 36 s 다. 2번은 346 s 동안 헤맸다.

**대기점 직선과 우회가 층 지도 없이 나온 정도**

- 층이 바뀌는 구간(출발 자리와 목표의 실제 지면 높이 차가 0.15 m 넘는 구간) 90개 가운데 막힌 `fto202` 를 뺀 89개 모두에서 `fallback_gated` 가 나왔다. 4번 기록의 같은 90구간은 `route` 나 `on_flight` 가 나온 구간 71개, `fallback_gated` 만 나온 구간 18개, 없음 1개(`fto202`)다.
- flight 통과 99번에서 옆으로 간 거리는 중앙값 0.03 m, 최대 0.32 m 다(4번 0.04 m, 0.39 m). 0.3 m 를 넘은 1번은 3번 · 4번 모두 `fto208` round 다(flight 위에 상자가 놓인 지형). 몸 모서리가 flight 길이 안에서 옆 선을 넘은 주행은 없다(2번은 4개).
- 낙차 0.30 m 이상을 넘는 계획은 0개다(2번 1558개. 4번의 133개는 전부 `wall_cross` 가 `log` 이던 `m09`). "taking the way around them" 은 44주행 91줄이고, `around=1` 상태 줄이 나온 구간은 100개 중 46개다(올라가기 35개 중 3, 내려가기 55개 중 42, 같은 높이 10개 중 1).
- 층 지도가 없으면 모든 구간이 `fallback` 이라 `wall_cross: avoid` 가 같은 높이 구간에도 돈다. 같은 높이 구간 10개(전부 round 의 `terrace` 목표)의 시간 합은 160 s 로 4번과 같다. 우회가 나온 1개(`ftr211`)는 16.3 s 다(4번 16.8 s).

**주행 시간**

- 셋 다 도착한 47과제의 합은 4173 s 다(4번 4351 s, 2번 5233 s).
- 규칙이 같은 `g05` ~ `g07` 기록과는 차이가 없다. 3번 · 4번이 다 도착한 28과제에서 2853 s 대 2861 s, 과제별 차이는 중앙값 −0.5 s, −8 ~ +13 s 다.
- `m09` 기록과는 21과제에서 1530 s 대 1727 s 다(중앙값 −3.2 s, −31 ~ 0 s). 줄어든 197 s 가운데 170 s 는 기록에 낙차를 넘는 계획이 있던 8과제에서 나왔다(`fts204` round −31 s, `ftr208` round −30 s, `fts205` round −28 s 등. 나머지 13과제는 합 −28 s). 규칙이 같은 28과제에서는 차이가 없으므로, 층 지도를 뺀 효과가 아니라 `wall_cross: avoid` 가 더해진 효과로 본다. 둘을 따로 돌려 가르지는 않았다.
- 구간으로 나누면 줄어든 것은 내려가는 55구간이다(3231 s 대 4번 3426 s). 올라가는 35구간은 1028 s 대 1039 s 다.
- 가장 늦어진 것은 `cxn402` round 다(+13 s, `below` 구간 112.3 s 대 97.7 s). 경로와 flight 통과 시각은 기록과 같고(경사로 18 ~ 23 s, 계단 39 ~ 43 s) 간 거리도 같다(28.8 m 대 28.7 m). 그 구간에서 속도 제한(0.3 m/s) 사유 `side_back` 이 걸려 있던 시간이 47 s(기록 24 s), `hold` 가 22 s(기록 14 s)다. 같은 목표로 가는 `cxn402` down 은 `side_back` 이 기록 · 오늘 모두 69 s 이고 주행 시간도 같다(111.7 s · 111.8 s). 이 제한이 주행마다 달리 걸리는 까닭은 보지 않았다.

**낙차 가장자리**

- 몸이 같은 층 낙차 가장자리 0.30 m 안에 든 주행은 15개다(4번 12, 2번 16). 0.10 m 안은 0개(4번 0, 2번 1). 최소는 `fto201` round 의 0.19 m 다(4번의 같은 과제 0.16 m).
- 15개 중 11개는 4번에서도 0.30 m 안인 과제다. 3번에만 있는 4개는 `fts202` side 0.26 m(4번 0.35 m), `fts205` round 0.27 m(0.33 m), `fws303` round 0.27 m(0.37 m), `fts203` round 0.28 m(0.33 m)이고, 4번에만 있는 1개는 `fts201` side 0.27 m(3번 0.33 m)다.
- 18.18 에서 0.01 m 까지 갔던 `cxn402` down 은 0.91 m 다(4번 0.82 m).

**3개 동시 실행**

- 묶음은 53분 21초 걸렸다(18.18 은 2개 동시로 74분 28초). 그 안에 위의 기동 잠금 대기 5 ~ 6분과 무효 주행 1회가 들어 있다.
- 시뮬 시간 / 벽시계의 중앙값은 1.00, 최소 0.90 이다(18.18 은 1.13, 1.05). 제어기 계산 시간 p95 의 중앙값은 18 ms 로 같다.
- 지형 지도 정체 fail-safe 는 3주행 4줄이다(18.18 은 2개 동시에서 17주행 23줄, 12-16 기록은 4주행 4줄). "Controller patience exceeded" 3줄은 모두 이 fail-safe 의 0.2 ~ 0.5 s 뒤에 나왔다(`ftr207` round 2줄, `fts206` round 1줄). 두 주행 모두 도착했고 2 s 넘는 정지는 없다.
- 다시 돌려 볼 미도착 · 정지 주행이 없어서 2개 동시 조건의 재확인은 하지 않았다.

**18.14 에 주는 뜻**

- 이 50과제에서는 계획기가 층 지도를 읽지 않아도 12-16 기록과 결과가 같다. 도착 49 / 49, 낙하 0, 정지 0 이고, 규칙이 같은 28과제의 주행 시간 합이 0.3 % 안에서 같다.
- 18.18 이 "옆 벽이 대신하지 못한 일" 로 꼽은 셋(대기점과 flight 위 직선, `wall_cross: avoid`, `blocked_flight: stop`)은 층 판단 없이 `fallback` 경로 규칙만으로 돌았다. 18.18 의 미도착 2과제, 가장자리 0.01 m, 막힌 계단에서 헤맴, 주행 시간 +20 % 가 모두 없어졌다.
- 그러므로 18.14 의 "층 경로" 가운데 이 50과제에서 없어도 결과가 같았던 것은 층 판단 쪽이다. 계획기에서는 `decide()` 가 층 지도로 내는 `route` · `same_level` · `on_flight` 판정이고, elevation 에서는 층 지도 자체다(18.14 표의 "층 경로만 쓰는 것"). 오늘 돈 것은 게이트, 옆 벽을 둔 사본, `fallback_gated`(대기점 · 직선 · 경로 기억), `wall_cross`, `blocked_flight` 다.
- 이 결과가 말하지 않는 것:
  1. 겹친 층. 무작위 지형은 한 자리에 높이가 하나다(평가기의 실제 지면이 높이 격자 한 장). 실제 건물 지도(1F)도 위층과 아래층이 겹치는 칸이 없다(18.20 에서 쟀다. 이 문장은 처음에 1F 를 겹친 층이 있는 지도라고 잘못 적었다). 겹친 층이 있는 시뮬 환경은 찾지 못했다.
  2. 평면 경로가 flight 를 지나지 않는 경우. `fallback_gated` 는 평면 경로가 등록 flight 를 한쪽 끝에서 다른 끝으로 지날 때만 나오고(`findCrossings`), `wall_cross` 는 2D 지도에 비용 152 이상으로 표시된 칸만 본다. 출발과 목표의 층이 다른데 그 사이 낙차가 지도에 없으면 둘 다 돌지 않는다. 층 판단은 그때도 flight 로 잇는다(17.6.3). 오늘은 층이 바뀌는 89구간 모두 `fallback_gated` 가 나와 그런 구간이 없었다.
  3. 층 지도로 하던 검사. 층 지도가 있으면 대기점 높이 검사(`levelAgrees`)와 지난 flight 판정(`walkedOver`)에도 쓴다. 오늘은 그 검사 없이 돌았다. 그 검사가 있었다면 달라졌을 구간이 있는지는 보지 않았다.
  4. 정렬 규칙을 켠 시뮬 구성, 과제마다 1회라는 점은 18.18 과 같다.

**하지 않은 것**: 반복(과제마다 1회), 오늘 스택으로 4번 50과제(18.18 의 대조 3개만), 실제 건물 지도(같은 날 18.20 에서 1회 돌렸다), 층 지도 발행까지 끈 구성(`stairs.yaml` 의 `level_topic: ''`), 층 판단 코드 삭제, 정렬 규칙을 끈 구성, `load_node` 응답 시간 초과와 `side_back` 의 원인.

**과제별** (도착 · 주행 시간 · flight 위 옆 이동 최대 m · 몸과 낙차 가장자리 최소 m · 낙차를 넘는 계획 / 전체 계획)

| 환경 | 과제 | 4번: 도착 · 시간 · 옆 이동 · 가장자리 · 낙차 계획 | 2번 | 3번 | 3번 판정 |
|---|---|---|---|---|---|
| `cxd403` | 왕복 | 4/4 · 107 s · 0.07 · 0.67 · 0/141 | 4/4 · 104 s · 0.39 · 0.72 · 0/136 | 4/4 · 107 s · 0.03 · 0.66 · 0/153 | PASS |
| `cxd403o` | 왕복 | 4/4 · 185 s · 0.12 · 0.65 · 0/244 | 4/4 · 371 s · 0.56 · 0.69 · 0/468 | 4/4 · 185 s · 0.10 · 0.66 · 0/268 | FAIL FP_MEM 0.47 m2 |
| `cxd406` | 왕복 | 4/4 · 108 s · 0.08 · 0.91 · 0/136 | 4/4 · 107 s · 0.42 · 0.78 · 0/138 | 4/4 · 107 s · 0.05 · 0.88 · 0/152 | PASS |
| `cxd406o` | 왕복 | 4/4 · 176 s · 0.11 · 0.79 · 0/227 | 0/4 · 319 s · – · – · 0/417 | 4/4 · 167 s · 0.09 · 0.77 · 0/247 | FAIL FP_MEM 0.85 m2 |
| `cxn402` | 왕복 | 2/2 · 138 s · 0.13 · 0.85 · 0/178 | 2/2 · 170 s · 0.53 · 0.24 · 66/223 | 2/2 · 151 s · 0.10 · 0.91 · 0/227 | PASS |
| `cxn402` | 내려가기 | 1/1 · 112 s · 0.07 · 0.82 · 0/139 | 1/1 · 134 s · 0.56 · 0.01 · 66/177 | 1/1 · 112 s · 0.06 · 0.91 · 0/164 | PASS |
| `cxn405` | 왕복 | 2/2 · 132 s · 0.06 · 0.75 · 0/171 | 2/2 · 182 s · 0.45 · 0.57 · 64/231 | 2/2 · 131 s · 0.04 · 0.71 · 0/188 | PASS |
| `cxn405` | 내려가기 | 1/1 · 95 s · 0.06 · 0.70 · 0/125 | 1/1 · 122 s · 0.70 · 0.45 · 68/155 | 1/1 · 93 s · 0.07 · 0.78 · 0/135 | PASS |
| `cxt401` | 왕복 | 3/3 · 135 s · 0.07 · 0.38 · 0/168 | 3/3 · 130 s · 0.49 · 0.34 · 0/161 | 3/3 · 135 s · 0.03 · 0.88 · 0/185 | PASS |
| `cxt401` | 내려가기 | 1/1 · 95 s · 0.04 · 0.86 · 0/118 | 1/1 · 90 s · 0.53 · 0.45 · 0/108 | 1/1 · 94 s · 0.23 · 0.85 · 0/123 | PASS |
| `cxt404` | 왕복 | 3/3 · 136 s · 0.10 · 0.78 · 0/174 | 3/3 · 150 s · 0.38 · 0.23 · 11/186 | 3/3 · 133 s · 0.07 · 0.76 · 0/197 | PASS |
| `cxt404` | 내려가기 | 1/1 · 92 s · 0.04 · 0.84 · 0/117 | 1/1 · 118 s · 0.30 · 0.51 · 37/147 | 1/1 · 91 s · 0.05 · 0.83 · 0/130 | PASS |
| `fto201` | 왕복 | 3/3 · 116 s · 0.16 · 0.16 · 0/143 | 3/3 · 108 s · 0.29 · 0.16 · 0/137 | 3/3 · 111 s · 0.04 · 0.19 · 0/162 | FAIL ENTRY |
| `fto202` | 왕복 | 0/3 · 36 s · – · – · 0/16 | 0/3 · 346 s · – · – · 401/414 | 0/3 · 36 s · – · – · 0/13 | FAIL REACH |
| `fto208` | 왕복 | 2/2 · 111 s · 0.39 · 0.41 · 0/137 | 2/2 · 132 s · 0.21 · 0.38 · 17/163 | 2/2 · 113 s · 0.32 · 0.37 · 0/157 | PASS |
| `ftr207` | 왕복 | 2/2 · 98 s · 0.07 · 0.22 · 4/127 | 2/2 · 116 s · 0.08 · 0.27 · 25/144 | 2/2 · 90 s · 0.08 · 0.22 · 0/122 | PASS |
| `ftr207` | 옆 | 1/1 · 62 s · 0.02 · 0.25 · 16/81 | 0/1 · 171 s · 0.33 · 0.31 · 16/213 | 1/1 · 43 s · 0.07 · 0.28 · 0/54 | PASS |
| `ftr208` | 왕복 | 2/2 · 141 s · 0.12 · 0.57 · 31/175 | 2/2 · 132 s · 0.26 · 0.47 · 21/164 | 2/2 · 111 s · 0.09 · 0.53 · 0/166 | PASS |
| `ftr208` | 옆 | 1/1 · 49 s · 0.10 · 0.52 · 0/61 | 1/1 · 46 s · 0.43 · 0.52 · 0/58 | 1/1 · 48 s · 0.07 · 0.54 · 0/71 | PASS |
| `ftr209` | 왕복 | 2/2 · 115 s · 0.03 · 0.26 · 14/147 | 2/2 · 112 s · 0.89 · 0.30 · 15/141 | 2/2 · 99 s · 0.02 · 0.25 · 0/151 | PASS |
| `ftr209` | 옆 | 1/1 · 58 s · 0.01 · 0.30 · 0/73 | 1/1 · 64 s · 1.30 · 0.31 · 0/82 | 1/1 · 54 s · 0.04 · 0.30 · 0/77 | PASS |
| `ftr210` | 왕복 | 2/2 · 104 s · 0.19 · 0.23 · 7/134 | 2/2 · 97 s · 0.08 · 0.26 · 11/125 | 2/2 · 86 s · 0.05 · 0.24 · 0/123 | PASS |
| `ftr210` | 옆 | 1/1 · 58 s · 0.04 · 0.27 · 0/75 | 1/1 · 48 s · 0.82 · 0.35 · 0/64 | 1/1 · 52 s · 0.03 · 0.22 · 0/63 | PASS |
| `ftr211` | 왕복 | 3/3 · 94 s · 0.05 · 0.54 · 0/119 | 3/3 · 104 s · 0.32 · 0.39 · 23/128 | 3/3 · 91 s · 0.05 · 0.56 · 0/126 | PASS |
| `ftr211` | 옆 | 1/1 · 39 s · 0.07 · 0.64 · 0/48 | 1/1 · 37 s · 0.30 · 0.56 · 0/45 | 1/1 · 38 s · 0.07 · 0.65 · 0/53 | PASS |
| `ftr212` | 왕복 | 2/2 · 116 s · 0.03 · 0.57 · 15/150 | 2/2 · 154 s · 0.38 · 0.35 · 62/200 | 2/2 · 99 s · 0.09 · 0.42 · 0/143 | PASS |
| `ftr212` | 옆 | 1/1 · 39 s · 0.03 · 0.46 · 0/50 | 1/1 · 38 s · 0.19 · 0.49 · 0/49 | 1/1 · 39 s · 0.04 · 0.43 · 0/54 | PASS |
| `fts201` | 왕복 | 3/3 · 110 s · 0.02 · 0.32 · 0/138 | 3/3 · 110 s · 0.57 · 0.31 · 0/135 | 3/3 · 110 s · 0.07 · 0.37 · 0/156 | FAIL ENTRY |
| `fts201` | 옆 | 1/1 · 45 s · 0.01 · 0.27 · 0/57 | 1/1 · 42 s · 0.02 · 0.32 · 0/52 | 1/1 · 44 s · 0.02 · 0.33 · 0/60 | FAIL ENTRY |
| `fts202` | 왕복 | 3/3 · 111 s · 0.07 · 0.16 · 0/146 | 3/3 · 102 s · 0.26 · 0.23 · 0/132 | 3/3 · 109 s · 0.05 · 0.25 · 0/159 | PASS |
| `fts202` | 옆 | 1/1 · 43 s · 0.01 · 0.35 · 0/56 | 1/1 · 40 s · 0.11 · 0.25 · 0/47 | 1/1 · 42 s · 0.01 · 0.26 · 0/62 | PASS |
| `fts203` | 왕복 | 2/2 · 73 s · 0.09 · 0.33 · 0/94 | 2/2 · 95 s · 0.14 · 0.21 · 27/122 | 2/2 · 71 s · 0.01 · 0.28 · 0/104 | PASS |
| `fts204` | 왕복 | 2/2 · 123 s · 0.03 · 0.24 · 19/151 | 2/2 · 136 s · 0.08 · 0.21 · 59/167 | 2/2 · 92 s · 0.06 · 0.27 · 0/134 | PASS |
| `fts205` | 왕복 | 3/3 · 134 s · 0.03 · 0.33 · 27/164 | 3/3 · 250 s · 0.34 · 0.20 · 75/304 | 3/3 · 106 s · 0.03 · 0.27 · 0/148 | PASS |
| `fts205` | 옆 | 1/1 · 36 s · 0.01 · 0.21 · 0/46 | 1/1 · 33 s · 0.08 · 0.20 · 0/42 | 1/1 · 36 s · 0.03 · 0.29 · 0/45 | PASS |
| `fts206` | 왕복 | 2/2 · 78 s · 0.08 · 0.56 · 0/101 | 2/2 · 95 s · 0.17 · 0.38 · 21/119 | 2/2 · 71 s · 0.02 · 0.51 · 0/93 | PASS |
| `fwr305` | 왕복 | 3/3 · 108 s · 0.20 · 0.72 · 0/140 | 3/3 · 174 s · 0.56 · 0.23 · 85/219 | 3/3 · 110 s · 0.07 · 0.63 · 0/158 | PASS |
| `fwr305` | 옆 | 1/1 · 42 s · 0.04 · 0.81 · 0/53 | 1/1 · 44 s · 0.31 · 0.39 · 2/53 | 1/1 · 43 s · 0.08 · 0.83 · 0/61 | PASS |
| `fwr306` | 왕복 | 3/3 · 119 s · 0.04 · 0.82 · 0/154 | 3/3 · 214 s · 0.65 · 0.38 · 134/274 | 3/3 · 116 s · 0.05 · 0.77 · 0/173 | PASS |
| `fwr306` | 옆 | 1/1 · 45 s · 0.08 · 0.71 · 0/57 | 1/1 · 43 s · 0.60 · 0.68 · 0/51 | 1/1 · 44 s · 0.06 · 0.72 · 0/64 | PASS |
| `fwr307` | 왕복 | 2/2 · 120 s · 0.13 · 0.64 · 0/149 | 2/2 · 154 s · 0.51 · 0.49 · 43/186 | 2/2 · 122 s · 0.04 · 0.66 · 0/166 | PASS |
| `fwr307` | 옆 | 1/1 · 47 s · 0.10 · 0.66 · 0/58 | 1/1 · 78 s · 0.27 · 0.27 · 26/92 | 1/1 · 47 s · 0.14 · 0.62 · 0/67 | PASS |
| `fwr308` | 왕복 | 3/3 · 134 s · 0.07 · 0.20 · 0/172 | 3/3 · 159 s · 0.51 · 0.29 · 48/206 | 3/3 · 135 s · 0.10 · 0.25 · 0/192 | PASS |
| `fwr308` | 옆 | 1/1 · 57 s · 0.04 · 0.70 · 0/73 | 1/1 · 58 s · 0.52 · 0.71 · 0/75 | 1/1 · 58 s · 0.07 · 0.64 · 0/87 | PASS |
| `fws301` | 왕복 | 3/3 · 100 s · 0.01 · 0.51 · 0/128 | 3/3 · 144 s · 0.21 · 0.31 · 48/181 | 3/3 · 100 s · 0.05 · 0.55 · 0/147 | PASS |
| `fws302` | 왕복 | 2/2 · 64 s · 0.06 · 0.73 · 0/78 | 2/2 · 78 s · 0.16 · 0.48 · 13/99 | 2/2 · 66 s · 0.05 · 0.70 · 0/89 | FAIL ENTRY |
| `fws303` | 왕복 | 3/3 · 106 s · 0.06 · 0.37 · 0/132 | 3/3 · 107 s · 0.64 · 0.40 · 25/132 | 3/3 · 104 s · 0.04 · 0.27 · 0/142 | PASS |
| `fws303` | 옆 | 1/1 · 46 s · 0.04 · 0.91 · 0/57 | 1/1 · 44 s · 0.60 · 0.69 · 0/51 | 1/1 · 46 s · 0.04 · 0.97 · 0/66 | PASS |
| `fws304` | 왕복 | 2/2 · 96 s · 0.13 · 0.77 · 0/123 | 2/2 · 126 s · 0.25 · 0.67 · 49/154 | 2/2 · 94 s · 0.07 · 0.80 · 0/135 | PASS |
| `fws304` | 옆 | 1/1 · 40 s · 0.02 · 0.87 · 0/52 | 1/1 · 40 s · 0.36 · 0.77 · 0/50 | 1/1 · 40 s · 0.05 · 0.85 · 0/59 | PASS |

### 18.20 층 지도만 빼고 실제 건물 지도(1F) 목표 4개 (2026-12-23)

18.19 뒤 사용자 선택 "1F 에서 1회". 3번(층 지도만 뺌)을 1F 건물 지도에서 1회 돌렸다. 같은 스택으로 4번(전부)도 1회 돌렸다. 요청보다 한 번 많다. 18.13 이 남긴 "층 경로를 켠 같은 출발 · 목표 주행" 이 없어서 견줄 기준이 없었기 때문이다. 저장소의 코드와 하니스 스크립트는 바꾸지 않았다. 주행 · 집계 스크립트는 저장소 밖 `~/data/guard_envs/batch_nl3_20261223/onef/` 에 있다.

**먼저 정정**

18.19 는 1F 지도를 "위층 바닥이 아래층 위를 지나는 곳이 있는 실제 건물 지도" 라고 적었고 사용자에게도 그렇게 말했다. 틀렸다. 장면의 걸을 수 있는 면(`~/data/ds1027_1f_isaac/out/walkable_surfaces.npz`, 0.1 m 칸)에서 아래층(z < 0.5) 면이 있는 칸은 61,312개, 위층(z > 1.7) 면이 있는 칸은 17,593개이고 둘 다 있는 칸은 0개다. 면이 둘 이상인 칸 666개 중 높이 차가 1 m 를 넘는 것은 6개(x 7.25 ~ 7.45, y 2.05 ~ 2.35, 바닥 위 1.0 ~ 1.4 m 의 작은 면)다. 이 주행은 겹친 층을 시험하지 못한다. 17.36 ① 의 "위층 바닥이 아래층 위를 지나는 곳" 은 천장 필터의 조건을 설명한 말이지 이 지도의 측정값이 아니다. 18.19 의 그 문장은 고쳤다.

**조건**

- Isaac Sim `ds1027_1f`, 지도 `cur1217d`, 시작 0번(1층). `nav_live.sh start ds1027_1f cur1217d --no-rviz` 의 기본값(지형 규칙 켬)이다. elevation 은 `drop_guard` · `speed_limit` · `stairs_obstacle` · `body_wall` true, `flight_skirt` 0.6, `ceiling_clear` 1.5. Nav2 는 `GUARD_TERRAIN_NAV=1` 에 `blocked_flight: stop`, `wall_cross: log`, `plain_planner: navfn`.
- 3번은 여기에 `NAV_LIVE_PARAMS_PATCH` 로 `level_route.level_topic: /terrain/level_map_off` 한 줄을 넣었다. 두 주행의 `nav2_params.yaml` 은 이 한 줄만 다르다(`diff`). 계획기 시작 줄은 3번 `level map '/terrain/level_map_off'`, 4번 `level map '/terrain/level_map'` 이다. 3번에서도 elevation 은 층 지도를 계속 냈다(끝에 138 × 168칸, 아는 칸 7,309개). 계획기만 받지 않았다.
- 18.19 의 3번과 다른 점: `wall_cross` 가 `avoid` 가 아니라 `log` 다. 이 지도에서는 12-17 에 `avoid` 가 20 m 길 대신 반대편 계단으로 가는 54 m 길을 골라 하니스 기본이 `log` 다. 두 주행 모두 벽을 넘는 평면 경로를 로그로만 남긴다.
- 로봇 기본 구성이 아니다(`LaneAlignCritic` 켬). 이 규칙을 로봇에서 쓸지는 사용자가 보류해 둔 그대로다.
- 목표 4개를 한 번 띄운 스택에서 차례로 보냈다. 구성마다 1회다.
  1. (2.70, 22.40): 왼쪽 계단 3구간을 올라 위층. 18.13 과 같은 출발 · 목표다.
  2. (17.0, 20.3, −90°): 위층 통로를 건너 오른쪽 계단 머리. 17.35 ⑤ 가 쓴 점이다. 맨 위 구간(g2)의 머리 선에서 0.17 m 위, 걸어 본 줄에서 옆으로 0.80 m 다.
  3. (17.16, 10.58): 오른쪽 계단 3구간을 내려가 1층.
  4. (15.64, 1.86): 1층 평지.
- 계단은 계획기의 게이트 번호로 적는다. 오른쪽 계단이 g0(맨 아래) · g1 · g2(맨 위), 왼쪽 계단이 g3(맨 아래) · g4 · g5(맨 위)다. 등록 폭은 차례로 3.45 · 2.25 · 3.15 · 3.35 · 3.00 · 4.10 m.
- 위치는 base_link 다(기록된 `map → lidar_frame` 에 앞 0.23 m, 오른쪽 0.105 m). 시간은 시뮬 시간이다(벽시계의 0.84 · 0.83배). s, l 은 `map_stairs.yaml` 의 등록 좌표다(s 는 발치에서 오르는 쪽, l = 0 이 걸어 본 줄).
- 3번 주행의 자세 기록은 목표 1 의 +31.5 s 부터 1.8 s 동안 같은 값이다. 그동안 계획 3개의 출발점은 0.40 m 움직였다. 기록기 쪽 TF 수신이 끊긴 것으로 본다(local costmap 원점도 계속 움직였고 TF 경고가 없다). 위치추정이 멈춘 것이 아니다. 그 구간을 빼면 기록된 자세와 시뮬 참값의 차이는 중앙 0.10 m, 최대 0.20 m 다(4번 0.11 · 0.20 m).
- 3번 기동 때 하니스가 elevation 지도 초기화 호출의 응답을 받지 못했다(`done: False`). 노드 로그에는 두 주행 모두 초기화가 찍혀 있다(`clear_map: reset elevation map to empty state`).

```bash
D=~/data/guard_envs/batch_nl3_20261223/onef
bash $D/tour.sh n1 nolevel   # 3번. nav_live.sh 기동(NAV_LIVE_PARAMS_PATCH=$D/patch_no_level_map.py), 기록기, goals.txt 의 목표 4개, 정지
bash $D/tour.sh c1 level     # 4번. 스택은 PC 에 하나만 뜨므로 차례로 돌린다
O=~/data/ds1027_1f_isaac/out
python3 -I $D/analyze_tour.py $O/nav_live_20261223_161530 $O/nav_live_20261223_162139
python3 -I $D/checks.py $O/nav_live_20261223_161530 $O/nav_live_20261223_162139
```

**결과** (기록 `~/data/ds1027_1f_isaac/out/nav_live_20261223_161530/` 3번, `nav_live_20261223_162139/` 4번)

| | 3번 층 지도만 뺌 | 4번 전부 (대조) |
|---|---|---|
| 목표 1, 왼쪽 계단 올라가기 | **도착**, 81.8 s, 25.6 m | 도착, 77.9 s, 25.3 m |
| 목표 2, 위층 통로 | **도착**, 53.7 s, 16.8 m | 도착, 55.7 s, 17.0 m |
| 목표 3, 오른쪽 계단 내려가기 | **도착**, 53.6 s, 13.6 m | 도착, 62.9 s, 15.5 m |
| 목표 4, 1층 평지 | **도착**, 36.2 s, 10.6 m | 도착, 36.3 s, 10.4 m |
| 시간 합 | 225.3 s | 232.8 s |
| 낙하 | 없음(가장 빠른 하강 0.33 m/s, 옆 기울기 최대 3.7°) | 없음(0.25 m/s, 3.9°) |
| 2 s 이상 0 명령 | 0 | 0 |
| 복구 동작 · "Failed to make progress" · "Controller patience exceeded" | 0 · 0 · 0 | 0 · 0 · 0 |
| collision monitor 정지(PolygonStop) | 4회(벽시계 0.10 ~ 0.25 s), 모두 평지 | 2회(벽시계 0.10 · 0.15 s), 모두 평지 |
| 계획 실패 | 1회(위층 통로) | 0 |
| "all 2000 trajectories collide" | 0줄 | 8줄(위층 통로, 0.5 s 안) |
| 낙차 가드 fail-safe | 0줄 | 0줄 |
| "Planner loop missed" | 4줄(16.7 Hz 3, 1.85 Hz 1) | 2줄(16.7 Hz) |
| 계단 옆 선을 넘는 계획 | 372개 중 0 | 385개 중 0 |
| 계단을 끝에서 끝으로 지나는 계획 중 축과 8° 넘게 비스듬한 것 | 317개 중 101(최대 29.0°) | 338개 중 136(최대 17.9°) |
| 몸과 계단 위 장애물 표시 사이 최소 | 0.19 m | 0.15 m |
| 판정이 바뀐 횟수(상태 줄) | 14 | 30 |
| 판정별 시간 | `fallback` 203.3 s, `fallback_gated` 21.9 s | `fallback` 162.9 s, `fallback_gated` 18.0 s, `same_level` 51.2 s, `on_flight` 0.7 s |
| `route` | 없음(층 지도 없음) | 0 |
| 기억한 경로를 버린 횟수 | 3(`leg_failed` 3) | 6(`no_room` 4, `leg_failed` 2) |
| `wall_cross` 로그 | 1줄(2칸, 돌아가는 길 3.8 m 대 3.7 m) | 1줄(1칸, 4.7 m 대 4.7 m) |
| "obstacle on flight …, plan kept" | 42줄 | 35줄 |

**도착 · 낙하 · 정지**

- 두 구성 모두 목표 4개에 도착했다. 낙하, 2 s 이상 멈춤, 복구 동작이 없다.
- 시간 합의 차이 7.5 s 는 목표 3 에서 났다(9.3 s). 오른쪽 계단 맨 위 구간에 머문 시간이 21.0 s 대 30.0 s 다. 그 구간에서 걸린 판정은 두 주행 모두 `fallback` 이어서(19.4 / 21.0 s, 29.4 / 30.0 s) 구성의 차이로 볼 수 없다. 각 1회다.
- 목표 1 은 18.13(로봇 기본 + `stairs_obstacle`, 47.7 s, 평균 0.53 m/s)보다 30 s 넘게 길다(평균 0.31 · 0.32 m/s). 18.13 은 속도 제한이 `log` 였고(기록의 `applied` 가 모두 false) 오늘은 적용된다. 목표 1 의 속도 제한 기록 81.5 s 중 79.0 s(4번 77.5 s 중 72.6 s)에 0.3 m/s 이하 제한이 걸려 있었다. 두 구성은 속도 제한 말고도 다르다(18.13 은 로봇 기본 Nav2 구성).

**4번에서 층 판단이 한 일**

- `route` 는 한 번도 없다. 목표를 보낼 때마다 목표의 층을 몰랐다. 목표 1 · 3 · 4 의 첫 판정은 `fallback(goal_level_unknown)`, 목표 2 는 `fallback(goal_on_flight)` 다.
- live 층 지도는 이번 실행에서 로봇이 본 높이만 담는다(17.6.1, 12-12 소유자 결정). 시작할 때 53 × 51칸(10.6 × 10.2 m, 아는 칸 1,310개)이었고 끝날 때 138 × 168칸(27.6 × 33.6 m, 7,625개)이었다. 목표 1 · 3 · 4 는 보낼 때까지 가 보지 않은 곳이다. 목표 2 는 g2 의 구역(머리 선 뒤 0.5 m 까지) 안이라 층을 따지기 전에 fallback 이다(17.6.3).
- 층 판단이 낸 판정이 걸려 있던 시간은 232.8 s 중 51.9 s 다. `same_level` 51.2 s 는 목표 1 의 마지막 18.2 s, 목표 3 의 마지막 11.9 s, 목표 4 의 뒤 21.2 s 로 모두 계단을 다 지난 뒤의 평지다. `on_flight` 는 0.7 s(그중 g0 위 0.2 s)다.
- 그래서 계단 6번 통과에서 두 주행의 판정이 거의 같다(아래 표). 이 대조는 층 판단이 계단에서 일한 주행과의 비교가 아니다.
- 판정이 바뀐 횟수는 4번이 2배가 넘는다(30 대 14). 4번에만 있는 판정은 `same_level` 3, `on_flight` 1, `fallback(goal_on_flight)` 1, `fallback(no_room)` 1, `fallback(start_level_unknown)` 1 이다. 기억한 경로를 `no_room` 으로 버린 4번도 4번 구성에만 있다(층 지도가 있으면 대기점 높이를 검사한다. 그것이 까닭인지는 확인하지 않았다).

**계단 위** (base_link 가 등록 구역 안에 있는 동안. 괄호는 그동안 걸린 판정의 시간)

| 구간 | 3번: 머문 시간 | 3번: 몸 방향 최대 | 4번: 머문 시간 | 4번: 몸 방향 최대 |
|---|---|---|---|---|
| g3 올라가기 | 5.0 s (`fallback` 5.0) | 8.6° | 4.8 s (`fallback` 4.8) | 5.1° |
| g4 올라가기 | 6.0 s (`fallback` 5.8, `fallback_gated` 0.2) | 3.3° | 5.6 s (`fallback` 5.6) | 3.6° |
| g5 올라가기 | 5.6 s (`fallback_gated` 5.6) | 4.6° | 5.4 s (`fallback_gated` 5.0, `fallback` 0.4) | 3.8° |
| g2 내려가기 | **21.0 s** (`fallback` 19.4, `fallback_gated` 1.6) | **30.8°** (8° 넘은 시간 4.2 s) | **30.0 s** (`fallback` 29.4, `fallback_gated` 0.6) | 9.7° (2.0 s) |
| g1 내려가기 | 7.6 s (`fallback_gated` 3.0, `fallback` 4.6) | 3.5° | 7.0 s (`fallback_gated` 2.6, `fallback` 4.4) | 3.8° |
| g0 내려가기 | 4.8 s (`fallback_gated` 2.0, `fallback` 2.8) | 2.8° | 5.2 s (`on_flight` 0.2, `fallback_gated` 1.8, `fallback` 3.2) | 5.5° |
| 합 | 50.0 s (`fallback_gated` 12.4) | | 58.0 s (`fallback_gated` 10.0, `on_flight` 0.2) | |

- 대기점과 flight 위 직선을 잇는 경로(`fallback_gated`)가 걸린 시간은 flight 위 시간의 25 %(3번), 17 %(4번)다. 나머지는 평면 경로였다. 18.19 의 무작위 지형에서는 층이 바뀌는 89구간 모두 `fallback_gated` 였다.
- 왼쪽 계단 첫 구간(g3)은 두 주행 모두 평면 경로로만 올랐다. 구간에 들어설 때 g3 의 위쪽 절반(s 0.9 ~ 1.7)에 장애물 표시가 383칸(4번 359칸, 0.05 m 칸) 있었다(x 1.93 ~ 3.28. 17.35 ② 의 난간 자리를 포함한다). 표시는 걸어 본 줄(l = 0)에서 0.07 m 옆부터 시작하고, 줄에서 몸 반폭(0.28 m) 안에 든 것이 72칸(68칸)이다. 로봇은 표시 반대쪽으로 줄에서 0.3 ~ 0.8 m 옆(l 0.33 → 0.75, 4번 0.48 → 0.80)을 올랐고 base_link 와 옆 선 사이는 0.97 m(4번 0.94 m)였다.
- 둘째 구간(g4)은 줄 위에 표시가 없었는데도 평면 경로였다. 게이트 경로가 왜 만들어지지 않았는지는 확인하지 않았다(계획기의 그 로그는 DEBUG 다).
- 오른쪽 계단 맨 위 구간(g2)에서 두 주행 모두 머뭇거렸다(21.0 s, 30.0 s. 다른 구간은 4.8 ~ 7.6 s). 목표 2 가 걸어 본 줄에서 0.80 m 옆이라 로봇은 l 0.97(4번 0.88), x 16.8 ~ 16.9 에서 내려가기 시작했다. 3 s 안에 구간 중간까지 내려간 뒤 거기(s 0.6 ~ 1.1, 몸 앞 기울기 13 ~ 26°)서 앞뒤 · 옆 명령을 되풀이하며(후진 명령 3.8 s · 5.5 s, 옆 속도 0.10 m/s 넘은 시간 5.3 s · 5.1 s) 약 15 s(4번 약 24 s) 동안 x 17.3 ~ 17.4 까지 옮겼고, 그 뒤 l 0.15(4번 0.16)로 내려갔다. 아래 구간(g1)의 옆 선이 x 16.82 ~ 16.90 이라, 내려가기 시작한 줄을 곧게 이으면 base_link 가 그 선 위다.
- 같은 자리(y 19.3)의 머뭇거림은 12-18 기록(17.40 ⑦)에 있다(약 12 s, 42 s). 그 기록은 계획기 fallback(`no_room` · `flight_blocked` · `start_level_unknown`)과 장애물 표시가 겹친 것으로 적었다. 오늘은 층 지도가 없는 3번에도 있었다.
- 3번의 몸 방향 30.8° 는 그 머뭇거림 중(구간에 들어선 지 15.4 s, s 0.76)에 나왔다. 옆 기울기는 주행 전체에서 3.7° 를 넘지 않았다.
- 몸과 표시 사이 최소 거리(0.19 m, 0.15 m)는 두 주행 모두 g2 발치 (17.52, 18.5)다. 왼쪽 계단에서는 0.39 m, 0.44 m 다.

**같이 본 것**

- collision monitor 정지와 MPPI 경고는 모두 평지에서 났다. 3번은 1층 (2.2, 5.8) 1회와 위층 통로 x 3.7 ~ 6.7 의 3회, 4번은 1층 (16.3, 3.9) · (16.1, 2.7)이다. 위층 통로 x 6.0 ~ 6.7 에서는 두 주행 모두 걸렸다(3번 정지 0.10 s, 4번 "all 2000 trajectories collide" 8줄과 "Optimizer fail to compute path" 4줄). 18.13 의 주행에도 정지가 6회 있었다.
- 3번의 계획 실패 1회는 위층 통로 (8.9, 23.5)에서 난 NavFn 의 "Failed to create a plan from potential when a legal potential was found" 다. 그 주기의 계획기 루프가 1.85 Hz 였고 로봇은 서지 않았다. 위층 통로에서는 두 주행 모두 줄곧 `fallback`(평면 경로)이었다. 12-17 ~ 18 의 실행 로그(`nav_live_20261217_164229`)에 같은 줄이 174개 있다.
- `wall_cross` 로그는 두 주행 모두 오른쪽 계단 아래쪽에서 1줄이다. 로그에 적힌 돌아가는 길은 평면 경로보다 0.1 m 이하로 길다.
- NAVI 의 위치추정 감시(`[loc/lg]`)가 두 주행 모두 `DIVERGED`(이유 0x0020 잔차, r50 0.062 m)를 냈다. 3번은 목표 1 의 +19.1 s 부터 목표 2 의 +53.3 s 까지, 4번은 목표 2 의 +7.5 ~ +53.2 s 와 목표 4 의 +30.4 s 부터다. 그 순간 기록된 자세와 참값의 차이는 0.03 ~ 0.08 m 였고 주행은 이어졌다. 18.13 의 주행 로그에도 1줄 있다. 원인은 보지 않았다.

**18.14 에 주는 뜻**

- 실제 건물 지도에서도 층 지도 없이 목표 4개에 도착했다. 계단 6번 통과에서 낙하와 정지가 없다. 1회다.
- 처음 가 보는 곳이 목표면 4번도 계단을 3번과 같은 규칙으로 지난다. 층 판단은 목표의 층을 알아야 돌고, live 층 지도는 본 곳만 안다. 이 지도에서 층 판단이 계단에 쓰이는 조건은 한 번 본 곳으로 되돌아가는 주행이다. 그것은 같은 날 18.21 에서 돌렸다.
- 이 건물 계단에서는 대기점 · 직선 경로가 flight 위 시간의 4분의 1 이하에만 걸렸다. 나머지는 옆면이 벽인 사본에서 짠 평면 경로, 계단 위 장애물 표시, 제어기 쪽 규칙(정렬 규칙 포함)으로 지났다. 18.19 의 "층이 바뀌는 구간 모두 `fallback_gated`" 를 이 건물에 그대로 옮길 수 없다.
- 이 결과가 말하지 않는 것: 겹친 층(이 장면에 없다), 되돌아가는 주행, `wall_cross: avoid`, 정렬 규칙을 끈 구성, 반복.

**하지 않은 것**: 반복(구성마다 1회), 본 곳으로 되돌아가는 주행(같은 날 18.21 에서 돌렸다), 겹친 층이 있는 환경(걸을 수 있는 면 파일이 있는 시뮬 환경은 1F 뿐이다. `drop` · `ds010` · `ds1020` · `map1123` · `ramps` 는 확인하지 않았다), 이 지도에서 `wall_cross: avoid`, 2번(`side_walls_only`)의 1F 주행, 정렬 규칙을 끈 구성, g4 에 게이트 경로가 붙지 않은 까닭, g2 머뭇거림의 원인, 계획 실패와 위치추정 감시 경고의 원인, 실제 로봇.

### 18.21 본 곳으로 되돌아가는 주행: 3번과 4번 (2026-12-23)

18.20 뒤 사용자 선택 "되돌아가는 주행". 18.20 은 처음 가는 목표에서는 4번의 층 판단이 계단에 쓰이지 않는다는 것까지만 봤다. 이번에는 한 번 간 곳으로 다시 가는 목표를 넣어 3번(층 지도만 뺌)과 4번(전부)을 1회씩 돌렸다. 3번은 요청보다 한 번 많다. 첫 주행이 평지의 바닥 구멍에서 실패해 목표 하나를 옮겨 다시 돌렸다.

**조건**

- 스택 · 인자 · 구성은 18.20 과 같다(`nav_live.sh start ds1027_1f cur1217d --no-rviz`, `wall_cross: log`, `LaneAlignCritic` 켬, 3번은 `level_topic: /terrain/level_map_off` 한 줄). 두 주행의 `nav2_params.yaml` 은 그 한 줄만 다르다(`diff`). `level_tol` 은 기본값 0.20 m 다.
- 목표 7개를 한 번 띄운 스택에서 차례로 보냈다(`goals_return2.txt`, 목표 방향은 기본값 0°). 되돌아가는 구간은 ② ③ ⑥ ⑦ 이다.
  1. (2.70, 22.40): 왼쪽 계단을 올라 위층. 처음 가는 곳.
  2. (1.80, 3.20): 같은 계단으로 1층에 되돌아간다. ① 이 0.46 m 옆을 지나간 점이다.
  3. (2.70, 22.40): 다시 위층. ① 의 끝점이다.
  4. (14.00, 23.40): 위층 통로.
  5. (17.16, 10.58): 오른쪽 계단을 내려가 1층. 처음 가는 곳.
  6. (14.00, 23.40): 같은 계단으로 위층에 되돌아간다. ④ 의 끝점이다.
  7. (17.16, 10.58): 다시 1층. ⑤ 의 끝점이다.
- 첫 목록(`goals_return.txt`)은 ② 가 (0.60, 1.50) 이었다. 3번 첫 주행이 ③ 에서 실패해 ② 를 (1.80, 3.20) 으로 옮겼다(아래 "실패한 첫 주행"). 옮긴 점은 구멍에서 1.63 m 이고, 빠지기 전 전역 costmap 값이 0.4 m 안에서 모두 0 이다.
- `tour.sh` 에 목표 파일 인자를 더했다. 처음에는 상대 경로를 그대로 읽게 해서 목표를 하나도 보내지 않고 끝난 기동이 1회 있다(`nav_live_20261223_171152`, 스택은 정상 종료). 주행 결과가 아니다.
- 표기는 18.20 과 같다(base_link, 시뮬 시간 = 벽시계의 0.83배, s · l 은 등록 좌표, 계단은 g0 ~ g5).
- **정지 집계를 고쳤다.** `analyze_tour.py` 는 0 명령이 2 s 이상 이어진 행만 셌다. 로봇이 서면 `/cmd_vel` 이 끊기므로(아래 4번 ⑦) 서 있는 시간을 놓친다. 이제 시뮬 참값이 0.05 m · 3° 안에 2 s 이상 머문 구간을 센다. 18.20 의 두 주행을 새 집계로 다시 봤고 결과는 그대로 "없음" 이다.
- 자세 기록이 1.4 ~ 2.2 s 동안 같은 값인 곳이 3번 3곳, 4번 2곳이다. 그동안 시뮬 참값은 0.29 ~ 0.80 m, local costmap 원점은 0.23 ~ 0.64 m 움직였다. 18.20 과 같이 기록기 쪽 TF 수신이 끊긴 것으로 본다.

```bash
D=~/data/guard_envs/batch_nl3_20261223/onef
bash $D/tour.sh n2 nolevel goals_return.txt    # 3번 첫 주행. ③ 에서 실패(바닥 구멍)
bash $D/tour.sh n3 nolevel goals_return2.txt   # 3번
bash $D/tour.sh c3 level goals_return2.txt     # 4번
O=~/data/ds1027_1f_isaac/out
python3 -I $D/analyze_tour.py $O/nav_live_20261223_172342   # 저장본 $D/analyze_n3.out (n2: analyze_n2.out, 4번: analyze_c3.out)
python3 -I $D/checks.py $O/nav_live_20261223_173428         # checks_c3.out (3번: checks_n3.out, n2: checks_n2.out)
python3 -I $D/level_facts.py $O/nav_live_20261223_173428 6 2   # 층 판정이 처음 나온 때와 거리, ⑦ 의 g2 위 4 s 간격 (level_facts_c3.out)
python3 -I $D/levels_graph.py ~/data/ds1027_1f_isaac/maps/ds1027_1f/cur1217d/map_stairs.yaml 0.20 1.69 3.21 -0.69 2.70 22.40 2.11   # levels_graph.out
```

**결과**

| | 3번 층 지도만 뺌 (`nav_live_20261223_172342`) | 4번 전부 (`nav_live_20261223_173428`) |
|---|---|---|
| 도착 | 7 / 7 | 7 / 7 |
| 낙하 | 없음 (참값 최대 하강 0.38 m/s, roll 5.2°, pitch 32.9°) | 없음 (0.34 m/s, 5.3°, 32.4°) |
| 2 s 넘는 정지 | 없음 | 1회: ⑦ 의 +68.8 s 부터 7.8 s, g2 위 |
| 합계 | 457.8 s · 135.4 m | 605.3 s · 172.2 m |
| ① 왼쪽 계단 올라감 (처음) | 78.6 s · 25.2 m | 77.6 s · 25.0 m |
| ② 1층으로 되돌아감 | 74.6 s · 21.9 m | 74.9 s · 22.0 m |
| ③ 다시 위층 | 68.8 s · 22.2 m | **156.0 s · 49.3 m** (오른쪽 계단으로 돌아감) |
| ④ 위층 통로 | 35.0 s · 11.3 m | 36.0 s · 12.0 m |
| ⑤ 오른쪽 계단 내려감 (처음) | 67.5 s · 18.1 m | 72.8 s · 18.6 m |
| ⑥ 위층으로 되돌아감 | 59.6 s · 18.0 m | 61.8 s · 17.8 m |
| ⑦ 다시 1층 | 73.7 s · 18.7 m | **126.3 s · 27.5 m** (g2 위 80.2 s) |
| 판정별 시간 | `fallback` 395.3, `fallback_gated` 62.5 s | `fallback` 288.2, `fallback_gated` 49.0, `same_level` 179.2, `route` 69.2, `on_flight` 19.8 s |
| flight 위 시간 | 142.3 s: `fallback` 108.1, `fallback_gated` 34.2 | 198.4 s: `fallback` 160.2, `fallback_gated` 28.6, `on_flight` 9.6 |
| 후진 명령 (구간별) | 2.1 / 3.7 / 2.9 / 0 / 6.8 / 4.1 / 9.2 s | 2.2 / 4.0 / 4.2 / 0 / 6.3 / 4.6 / 19.6 s |
| 복구 동작 | 0 | 0 |
| 진행 없음 오류 | 0 | 1 (⑦ +80 s, g2 위) |
| 계획 실패 | 0 | 1 (③ +116.2 s, 위층 통로) |
| 옆면을 넘는 계획 | 0 / 762 | 0 / 1004 |
| 기억한 경로 버림 | 10 | 14 |
| PolygonStop | 12 (벽시계 0.10 ~ 0.25 s, 모두 평지) | 11 (0.05 ~ 0.15 s, 모두 평지) |
| 전 궤적 충돌 경고 · 최적화 실패 | 18 · 9 | 1 · 0 |
| 자세 오차 (참값 대비) | 중앙 0.11, 최대 0.23 m | 0.13, 0.21 m |
| 측위 감시 DIVERGED (`0x0020`) | 3회 | 2회 |

**도착 · 낙하 · 정지**

- 3번 첫 주행은 ③ 에서 실패했다. 계단과 관계없는 평지의 바닥 구멍이다(아래).
- 다시 돌린 3번과 4번은 7개에 모두 도착했고 낙하와 복구 동작이 없다.
- 4번은 ⑦ 에서 g2(오른쪽 맨 위 구간) 중간에 7.8 s 서 있었다. 3번은 2 s 넘게 선 곳이 없다.
- 4번이 147.5 s, 36.8 m 더 걸렸다. ③ 에서 +87.2 s · +27.1 m, ⑦ 에서 +52.6 s · +8.8 m 이고, 나머지 다섯 구간의 차이는 −1.0 ~ +5.3 s 다.

**4번에서 층 판단이 한 일**

- 되돌아가는 4구간 가운데 출발 때 층 판단이 선 것은 ③ 하나다. ② ⑥ ⑦ 은 출발 때 `fallback(goal_level_unknown)` 이었다(상태 줄 `goal_z=-`: 목표 자리의 높이 조회가 실패). 층 판단은 목표까지 3.5 m · 4.1 m · 1.6 m 남았을 때 처음 나왔다. 처음 가는 ① ⑤ 는 4.9 m · 2.4 m 였다. 세 구간에서는 한 번 간 곳인데 처음 가는 곳과 같았다.
  - ② 의 목표는 ① 이 0.46 m 옆을 지나간 점이고, ⑥ ⑦ 의 목표는 로봇이 서 있던 점이다(④ 끝에서 0.31 m, ⑤ 끝에서 0.02 m).
  - 왜 다시 모르는 칸이 됐는지는 확인하지 못했다. `/terrain/level_map` 을 기록하지 않았다. 로그로 확인되는 것은 아는 칸 수가 줄기도 한다는 것이다(60 s 마다 찍는 줄: 7028 → 7931 → 8340 → 7667 → 8089 → 7943 → 7980). 층 지도는 뒤에 본 높이가 앞의 값을 덮어쓰고, 0.2 m 칸 안의 높이 차가 0.10 m 를 넘으면 그 칸을 모름으로 둔다(`levels.py`).
- ③ 에서는 `route g0:up,g1:up,g2:up` 이 나왔다. 왼쪽 계단 아래 (1.69, 3.21) 에서 왼쪽 계단 위 (2.70, 22.40) 로 가는데, 1층을 가로질러 오른쪽 계단으로 올라가 위층 통로를 건넜다. 3번은 왼쪽 계단으로 갔다.
  - **원인은 등록 높이다.** `map_stairs.yaml` 에서 g5(왼쪽 맨 위 구간)의 `z_bot` 이 0.872 m 인데 바로 아래 g4 의 `z_top` 은 1.190 m 다. 계획기는 flight 끝 높이를 `level_tol` 로 묶어 층을 만든다(`clusterLevels`). 차이가 0.318 m 라 g5 의 발치가 혼자 한 층이 되어 g4 꼭대기와 이어지지 않는다. 층이 5개(−0.674 / 0.138 / 0.872 / 1.219 / 1.937 m)가 되고, 1층에서 위층으로 가는 후보 4개가 모두 g2 로 끝난다(직선 합 40.6 / 42.6 / 43.5 / 71.8 m). 계획기가 고른 것이 그중 가장 짧은 `g0,g1,g2` 다.
  - g5 의 `z_bot` 을 g4 의 `z_top` 으로 놓고 같은 계산을 하면 후보가 8개가 되고 `g3,g4,g5` 가 19.4 m 로 가장 짧다. 계산만 했고 주행하지 않았다.
  - g5 의 등록값은 다른 다섯과 다르다: 경사 19.4°(다른 다섯 26.3 ~ 29.7°), `s0` −1.045 m, `resid_mad` 0.093(다른 다섯 0.023 ~ 0.047). 등록(`stairs_fit`)을 다시 보지는 않았다.
  - 3번은 이 높이로 층을 만들지 않으므로 영향이 없었다. 18.20 의 4번에서는 `route` 가 한 번도 나오지 않아 드러나지 않았다.
  - 그 오른쪽 계단 위에서도 층 경로를 세 번 버렸다(`no_room` 2회, `flight_blocked` 1회). flight 위 판정은 g0 `on_flight` 5.2 s, g1 `on_flight` 3.4 + `fallback` 2.8 s, g2 `on_flight` 1.0 + `fallback` 5.0 s 다.
- 계단 위에서 층 판단으로 달린 시간은 198.4 s 가운데 9.6 s 이고 전부 ③ 의 오른쪽 계단이다. 나머지 flight 통과 15회는 3번과 같은 `fallback` · `fallback_gated` 였다.
- `same_level` 179.2 s 와 `route` 69.2 s 는 모두 평지다.

**계단 위**

| | 3번 | 4번 |
|---|---|---|
| g2 내려가기 ⑤ | 20.2 s, 옆 이동 1.17 m, 후진 4.7 s, 방향 최대 10.9° | 23.6 s, 1.15 m, 3.8 s, 12.3° |
| g2 내려가기 ⑦ | 26.6 s, 1.10 m, 6.7 s, 12.9° | 80.2 s, 1.08 m, 17.2 s, 16.7° |
| g2 올라가기 ⑥ | 6.6 s, 0.90 m, 방향 최대 36.5° (8° 넘게 3.8 s) | 6.4 s, 0.96 m, 37.4° (3.6 s) |
| g2 올라가기 ③ | (왼쪽 계단으로 감) | 6.0 s, 0.95 m, 18.7° (3.4 s) |
| g5 올라가기 ① | 6.0 s, 방향 최대 18.7° (8° 넘게 2.2 s) | 5.4 s, 4.6° |
| 그 밖의 통과 | 14회, 4.8 ~ 8.4 s, 방향 최대 8.8° | 13회, 4.4 ~ 7.6 s, 6.3° |

- g2 내려가기는 네 번 모두 거의 `fallback` 아래였다(3번 18.8 · 24.4 s, 4번 23.0 · 79.0 s). 위층 통로에서 g2 의 서쪽(l ≈ 1.3)으로 들어와 g1 의 폭(l −1.45 ~ 0.80) 안으로 1.1 m 옆으로 옮기는 동안 앞뒤로 오간다. 18.20 의 21.0 s · 30.0 s 와 같은 일이다.
- 4번 ⑦ 의 80.2 s: +24 s 부터 s 0.7 ~ 1.0 m 사이를 앞뒤로 오가며 l 을 1.05 → 0.60 으로 옮겼다. +68.8 s 부터 7.8 s 동안 (17.13, 19.32), s 0.86 에서 섰다. 그중 6.7 s 는 `/cmd_vel` 이 끊겨 있었다(직전 명령 0). 그동안 제어기는 새 경로를 계속 받았고 경고는 없다. 속도 제한은 0.25 ~ 0.3 m/s 로 걸려 있었다(`drop_ahead`, `flight`, `side_back`). +80 s 에 `Failed to make progress`(10 s 동안 0.12 m 를 못 감)가 나서 local costmap 을 비우고 다시 시작했고, 16 s 뒤 g2 를 벗어났다.
  - 판정은 내내 `fallback(goal_level_unknown)` 으로 3번의 `fallback` 과 같은 종류다. 1회라 이 차이가 4번 때문인지 우연인지는 이 기록으로 가릴 수 없다. 제어기 출력(`cmd_vel_nav`)과 그때의 local costmap 은 보지 않았다.
- g2 를 올라갈 때는 두 구성 모두 계단 위에서 통로 쪽으로 몸을 틀었다(36.5° · 37.4°).
- 3번 ① 의 g5 18.7° 는 `fallback_gated` 5.6 s 아래였다. 그 2 s 전 계단참에서 `flight_blocked` 로 기억한 경로를 한 번 버렸다. 원인은 보지 않았다.

**실패한 첫 주행 (3번, `nav_live_20261223_171316`)**

- ① 76.1 s, ② (0.60, 1.50) 82.5 s 로 도착했다. ③ 은 32.8 s 뒤 ABORTED 다(4.6 m).
- ③ 의 첫 계획은 (0.6, 3.0) → (0.2, 4.5) → (0.1, 6.0) 으로 났다. +8.0 s 에 (0.05, 3.21) 에서 참값 pitch 가 −1.4° → +20.8° 가 됐고, (0.06, 3.37) 에서 pitch +26°, roll +13°, 몸 높이 0.09 → −0.09 m 로 끝까지 24.5 s 서 있었다. 오른쪽 앞이 내려앉은 자세다.
- 그 자리의 걸을 수 있는 면(`walkable_surfaces.npz`)에 중심 (0.20, 3.50), 0.3 × 0.3 m 의 막힌 빈칸이 있다(둘레 바닥 z −0.66). 이 문서에 이 구멍의 기록은 없었다.
- 빠지기 전 그 자리의 비용은 전역 costmap 최대 59(중앙 31), local 최대 57 이고 치명 칸이 없었다. 빠지기 전 두 번의 로그에서 낙차 감지의 live 칸은 모두 잡음으로 분류됐다. 벽시계로 약 6초 전(로봇 (0.4, 1.8))에 `drop: live 26 (lane 0, lane-near 0, speckle 26), memory 4, applied 4`, 약 3초 전((0.2, 2.5))에 `live 15 (… speckle 15)` 다. 잡음 분류는 이어진 칸이 15칸 미만인 덩어리를 버리는 규칙이다(`drop_min_cluster: 15`, 6절). 그 칸들이 구멍 자리인지는 로그에 위치가 없어 확인하지 못했다. `drop_ahead` 감속(0.25 m/s)은 +8.2 s 에 나왔다.
- 빠진 뒤에는 `drop: live 216 … applied 81` 이 되어 통로를 가로지르는 치명 띠(y 3.5 ~ 5.2)가 생겼고, 계획 실패 13회, 제어기 patience 초과 2회, 복구(wait) 3회 뒤 목표가 실패했다.
- ① ② 와 18.20 의 주행은 이 구멍의 오른쪽 1 m 이상을 지나갔다(y 2.5 ~ 4.5 에서 x 0.9 ~ 2.5).
- 평지의 일이고 계단 · 층 판단과 관계없다. 4번이 같은 목표에서 빠지는지는 돌리지 않았다.

**18.14 에 주는 뜻**

- 본 곳으로 되돌아가는 주행에서도 층 판단이 계단 통과를 낫게 한 구간은 없었다. 되돌아가는 4구간 중 3구간은 목표 층을 다시 몰라 3번과 같은 규칙으로 지났다. 층 판단이 선 1구간은 등록 높이 때문에 먼 계단을 골랐다(+87.2 s, +27.1 m).
- 층 판단은 3번이 쓰지 않는 자료 둘에 기댄다. 그 자리를 live 층 지도가 아직 아는지, 그리고 등록된 flight 끝 높이가 서로 `level_tol` 안에서 맞는지다. 이번에 둘 다 어긋났다.
- 이 결과가 말하지 않는 것: g5 등록을 고친 뒤의 4번, 겹친 층(이 장면에 없다), `wall_cross: avoid`, 정렬 규칙을 끈 구성, 반복.

**하지 않은 것**: 반복(4번 1회, 3번은 실패한 주행을 포함해 2회), g5 등록을 고친 뒤의 재주행, `/terrain/level_map` 기록과 목표 층을 다시 모르게 된 원인, 4번 ⑦ 이 g2 에서 선 원인, 구멍 앞에서 낙차 감지가 15칸 미만 덩어리로만 나온 까닭과 그 칸들의 위치 · `wall_cross: avoid` 였다면 돌아갔을지 · 면 파일의 다른 막힌 빈칸 119개가 구멍인지 물체 자리인지, 2번(`side_walls_only`), 보드 · 실기.

### 18.22 층 판단 삭제 (2026-12-23 저녁)

사용자 요청: "삭제 설계 이후 그대로 진행". 18.21 뒤 선택지에서 "층 감지 부분을 빼는 설계"를 골랐고, 설계 뒤 승인 없이 이어서 구현하라는 뜻이다. 아래 설계를 먼저 적고 같은 날 구현했다("구현과 확인").

**무엇을 지우나**

- 지우는 것은 4번(전부)에서 3번(층 지도만 뺌)을 뺀 부분이다. 계획기의 **층 판단**과, 그것만 읽는 **live 층 지도**다.
- 남는 것은 3번이 쓰는 전부다.
  - 가짜 벽: flight 옆면을 벽으로 둔 계획용 사본.
  - 안내선: flight 를 길게 지나는 계획을 대기점과 직선으로 다시 짜고, 목표가 같은 동안 기억해 따라간다.
  - 낭떠러지 우회(`wall_cross`), 막힌 계단 정지(`blocked_flight`), `side_walls_only`, `start_relax_radius`, 게이트(`/terrain/flight_gates`).
- 목표: 지운 뒤의 계획기가 3번과 같은 계획을 낸다. 3번은 층 지도 토픽을 아무도 내지 않는 이름으로 돌린 4번이었다. 그래서 층 지도가 없을 때 타던 코드 경로만 남기면 된다.

**왜**

| 근거 | 내용 |
|---|---|
| 18.19 무작위 지형 50과제 | 층 지도 없이 갈 수 있는 49과제에 모두 도착(4번 49, 2번 47). 낙하 0, 정지 0. 셋 다 도착한 47과제의 주행 시간 합 4173 s(4번 4351 s) |
| 18.20 1F, 처음 가는 목표 4개 | 둘 다 4 / 4. 4번에서 `route` 는 0번. 층 판단이 걸려 있던 51.9 s 중 51.2 s 는 계단을 다 지난 뒤의 평지 |
| 18.21 1F, 되돌아가는 목표 7개 | 둘 다 7 / 7. 되돌아가는 4구간 중 3구간은 목표 층을 다시 몰라 3번과 같은 규칙으로 지났다. 층 판단이 선 1구간은 먼 계단을 골랐다(+87.2 s, +27.1 m). 전체 457.8 s 대 605.3 s |
| 기대는 자료 | 그 자리를 live 층 지도가 아직 아는가, 등록된 flight 끝 높이가 서로 `level_tol` 안에서 맞는가. 18.21 에서 둘 다 어긋났다 |
| 사용자 판단 (2026-12-23) | "층경로에서 막 2층 1층 감지하고 이상한거 하는거는 좀 별로인거같은데" |

- 층 판단이 주행을 낫게 한 기록은 없다. 이 문장의 범위: 시뮬, 구성마다 1회(18.19 는 과제마다 1회), 겹친 층이 없는 지도.

**방법 비교**

| | 방법 | 얻는 것 | 잃는 것 · 위험 |
|---|---|---|---|
| A (고름) | 층 판단 코드와 live 층 지도를 지운다 | 계획기가 층 지도와 등록 높이 일치에 기대지 않는다. 판정 종류 5 → 2. 코드 · 시험 · 파라미터가 준다. 1 s 마다 층 지도를 만들지 않는다 | 되살리려면 git 에서 복원해야 한다 |
| B | 코드는 두고 기본값만 끈다(`level_topic: ''`) | 설정 한 줄로 되돌린다 | 쓰지 않는 판정 경로 · 시험 · 파라미터 7개가 남는다. 요청은 삭제다 |
| C | 계획기 패키지를 통째로 지운다(18.14 의 방법) | 가장 많이 준다 | 가짜 벽 · 안내선 · `wall_cross` · `blocked_flight` · `start_relax_radius` 가 같이 없어진다. 계획기 없이 돈 18.15(옆이 열린 경사로, 정렬 규칙 켬) 는 도착하지 못했다 |

A 를 고른 까닭: 18.19 ~ 18.21 에서 3번이 돈 그대로를 남기는 가장 작은 삭제다. B 는 삭제가 아니고, C 는 도착하지 못한 기록이 있는 구성으로 간다.

**지우는 곳**

| 저장소 | 지우는 것 | 고치는 것 |
|---|---|---|
| navi_nav2 `nav2_level_route_planner` | `route_logic`: `decide` 와 층 그래프(`clusterLevels` · `matchLevel` · `searchRoutes` · `routesBetween` · `pickRoute` · `leaveFlight` · `routeLength`), 층 지도 조회(`LevelGrid` · `queryLevel` · `allUnknown` · `extendsGrid`), 대기점 · 지나감 판정의 층 확인(`levelAgrees`, `walkedOver` 의 높이 조건), `DecisionKind::SameLevel`, `Params`. 플러그인: 층 지도 구독 · 보관 · 신선도, `planLevelRoute`, 상태 줄의 `start_z` · `goal_z` | `planOnce`: 게이트에서 높이차가 `min_level_step` 이상인 flight 를 고르고(`levelEdges`, 새 함수) 기억한 경로 → 평면 경로 순서로 간다. `followMemory` · `Staging` 에서 층 지도 인자를 뺀다 |
| 같은 저장소 | `nav2_params_elevation.yaml` 주석 블록의 층 파라미터 6줄 | 패키지 README, 저장소 README · CHANGELOG |
| elevation_mapping_cupy | `haechi_terrain/levels.py`, `tests/test_levels.py`, `terrain_global_node.py` 의 층 지도 부분(파라미터 3개, 함수 5개, reset 의 층 지도 비우기), `haechi.launch.py` · `stairs.yaml` 의 `level_topic` · `level_source_topic` | `gridmap_layer` 는 `stairs_obstacle` 이 쓴다. 새 모듈 `haechi_terrain/gridmap.py` 로 옮기고 시험도 옮긴다. README · CHANGELOG · 주석 |
| NAVI | 없음 | 없음 |
| 하니스 `~/data/haechi_sim/scripts` | 없음 | 없음. 계획기 이름 · `enabled` · `start_relax_radius` · `blocked_flight` · `wall_cross` 만 넣는다 |

**없어지는 파라미터와 상태 줄**

- 계획기: `level_route.level_topic` · `level_tol` · `max_hops` · `query_radius` · `hysteresis` · `level_timeout` · `live_z_tol`. yaml 에 남아 있어도 선언하지 않는 키라 읽지 않는다(오류가 아니다).
  - `live_z_tol` 은 0 이하로 두면 live 높이 확인(S2)을 끄는 스위치이기도 했다. 이제 끄는 방법은 `live_z_frame: ''` 하나다. 0 이하로 둔 설정은 세 저장소와 하니스에 없다(`grep`).
- 남는 것: `enabled` · `side_walls_only` · `gates_topic` · `gate_timeout` · `min_level_step`(안내선을 놓을 flight 의 최소 높이차) · `live_z_frame` · `sensor_height` · `status_topic` · `blocked_flight` · `wall_cross` · `wall_cross_cost` · `wall_cross_detour_max` · `start_relax_radius`.
- elevation: `terrain_global_node` 의 `level_topic` · `level_source_topic` · `level_max_cells`. 토픽 `/terrain/level_map` 이 없어진다.
- 상태 줄은 `decision=fallback|fallback_gated hops=… legs=… reason=… ms=…` 이 된다.
  - `start_z` · `goal_z` 칸과 판정 `same_level` · `route` · `on_flight` 가 없어진다.
  - 이유는 `-` · `no_gates` · `gates_stale` · `sticky` · `flight_blocked_no_detour` · `side_walls_only` · `exception` 만 남는다. `disabled` 는 코드에 있지만 발행되지 않는다(`enabled: false` 면 상태 토픽을 만들지 않는다). 게이트가 있을 때 3번은 `no_level_map` 이었고 이제 `-` 다.
- 이름은 바꾸지 않는다. 패키지 · 플러그인(`nav2_level_route_planner/LevelRoutePlanner`), 접두어 `level_route.`, 상태 토픽, 판정 말 `fallback` · `fallback_gated` 다. 하니스 기록기와 분석 스크립트가 이 이름을 읽는다.

**같이 없어지는 동작** (4번에만 있던 것)

| 동작 | 지금까지의 기록 |
|---|---|
| 층 그래프로 flight 순서를 고른다(`route`). 두 경로 사이 hysteresis | 18.20 에서 0번. 18.21 에서 1구간(먼 계단을 골랐다) |
| 같은 층 목표면 flight 를 전부 막고 계획한다(`same_level`) | 18.20 에서 51.2 s, 모두 계단을 지난 뒤의 평지 |
| 계단 위에서 새 목표를 받으면 바라보는 쪽 끝으로 먼저 나가 대기점에서 돈다(`on_flight` 의 방향 규칙, S2) | 18.20 에서 0.7 s, 18.21 에서 9.6 s. 남는 규칙은 평면 경로가 나가는 쪽 끝으로 곧게 나간다(후진 허용은 사용자 결정) |
| flight 를 막 벗어난 짧은 구간(`exitHold`, 17.20)에서 로봇을 아직 그 flight 위로 치던 조건 둘: 나간 방향을 그대로 바라볼 때만, 목표가 그 구간 안에 없을 때만 | 3번에서는 이 코드까지 가지 않았다. 남는 경로 기억(`followMemory`)에는 두 조건이 없다. 목표가 같은 동안, 한 번 올라탄 flight 는 그 구간 끝까지 붙잡는다 |
| 구역이 겹친 두 flight 안에 서 있으면 축에 더 가까운 쪽을 고른다(Q5) | 3번에서는 이 코드까지 가지 않았다. 남는 규칙은 평면 경로가 먼저 들어서는 구역의 flight 를 쓴다(같으면 등록 순서) |
| 층 지도 높이와 live 높이가 다르면 층 경로를 쓰지 않는다(`live_z_mismatch`) | 대상이 없어진다 |
| 대기점 아래 층 지도 칸이 그 끝 높이와 0.15 m 안인가, 지나간 flight 뒤의 높이가 출구 높이인가 | 3번은 costmap 규칙만 썼다(대기점 footprint 에 치명 칸 없음, 중심선 226 미만) |
| 리뷰 지적 5번: 층 지도 범위가 줄면 경로 기억을 버린다(18.12). 층 지도가 비워졌을 때(`/terrain/global_grid/reset` 뒤의 빈 지도)와 다른 지도로 바뀌었을 때 버리던 것도 같이 없어진다 | 대상 코드가 없어진다. 남는 기억은 지형 초기화와 묶여 있지 않다. 계획마다 게이트 위치와 로봇 위치로 다시 맞춰 보고, 목표가 바뀌거나 게이트가 오래되면 버린다(3번과 같다) |

- 17.18-3 의 기록(옆이 열린 경사로에서 옆면을 넘는 계획 37개 중 19개 → 175개 중 0)은 계획기 전체를 켜고 끈 비교다. 그 차이를 만드는 가짜 벽은 남는다.
- 겹친 층(같은 x, y 에 바닥이 둘)은 층 판단이 있을 때도 시험한 적이 없다. 2D costmap 도 live 층 지도도 칸마다 값이 하나다.

**부수 효과**

- `terrain_global_node` 가 매퍼의 `elevation_map_raw`(5 Hz)를 구독하지 않는다. `stairs_obstacle:=true` 면 `stairs_prior_publisher` 가 같은 토픽을 구독하므로 매퍼는 계속 낸다. 꺼져 있으면 구독자가 없어 매퍼가 그 토픽을 내지 않는다(계단 지도 없이 띄울 때 이미 그렇게 돈다).
- `/terrain/global_grid/reset` 은 지형 기억과 낙차 기억만 지운다.

**시험** (실패를 먼저 보고 고친다)

| 시험 | 고치기 전 | 뒤 |
|---|---|---|
| `test_level_route_planner`: 층 파라미터 7개가 선언되지 않는다 | 선언돼 있어 실패 | 통과 |
| 같은 파일: 상태 줄이 `decision=fallback_gated hops=g0:down legs=N reason=- ms=…` 이고, 같은 목표의 다음 계획은 `reason=sticky` | `start_z` · `goal_z` · `no_level_map` 이 있어 실패 | 통과 |
| `test_route_logic` `levelEdges`: 높이차 0.29 m 는 빼고 0.30 m 부터 | 함수가 없어 컴파일 실패 | 통과 |
| 같은 파일: `followMemory` 에 지면 높이를 주면, 통로 높이와 0.25 m 넘게 다른 로봇은 flight 위가 아니다 | 인자 자리가 달라 컴파일 실패 | 통과 |
| `tests/test_gridmap.py`: `gridmap_layer` | 모듈이 없어 실패 | 통과 |

- `test_route_logic` 41개 가운데 층 판단만 보던 10개는 지운다. 6개는 `decide` 를 거치지 않게 고쳐 남긴다(신선도, flight 위 모서리, 통로 높이, 다음 hop 의 출발점, 대기점 맞추기, 높이차 하한).
- 남는 동작의 기준은 기존 `PlanRunsOutToTheLowerWaitPointByDefault`(층 지도 없이 대기점까지 나가는 계획)와 `side_walls_only` 2개다. 고치지 않은 채 통과해야 한다.

**확인 순서**

1. 두 패키지 빌드.
2. 계획기 패키지 `colcon test` 전체, elevation `python3 -m unittest discover -s tests` 전체.
3. 1F 되돌아가는 주행 1회(18.21 의 `goals_return2.txt`)를 3번 기록(7 / 7, 457.8 s, 135.4 m)과 비교. 코드를 바꿔서 넣는 확인 주행이다.
4. 다른 눈의 코드 검토.

**하지 않는 것**: 이름 바꾸기, `LaneAlignCritic`(보류), 게이트 형식, 하니스 수정, 커밋 · push, 보드 · 실기.

**구현과 확인** (2026-12-23 저녁, PC)

지운 양:

| 곳 | 앞 | 뒤 |
|---|---|---|
| 계획기 소스 4개 (`route_logic.{hpp,cpp}`, `level_route_planner.{hpp,cpp}`) | 3535줄. 커밋된 판은 3529줄이고 6줄은 커밋 전인 `side_walls_only` 스위치다 | 2788줄 |
| `test_route_logic.cpp` | 1349줄, 41개 | 1004줄, 33개 (검토 뒤 1개 더함) |
| `test_level_route_planner.cpp` | 3개 | 11개 (검토 뒤 4개 더함) |
| `haechi_terrain/levels.py`, `tests/test_levels.py` | 291줄, 263줄(17개) | 없음 |
| `terrain_global_node.py` | 657줄 | 557줄 |
| 새 파일 | | `haechi_terrain/gridmap.py`(17줄), `tests/test_gridmap.py`(1개), `tests/test_global_reset.py`(2개) |

설계와 달라진 점:

- `test_route_logic` 에서 지운 시험은 10개가 아니라 13개다. `decide` 를 거치던 3개(`MinLevelStep`, `OnFlightLeavesTheWayItFaces`, `OnFlightNeedsCorridorHeight`)는 고쳐 남기지 않고 지웠고, 같은 규칙을 `decide` 없이 보는 새 시험(`LevelEdgesClimbAtLeastTheMinStep`, `LaterHopStartsAtThePreviousExit`, `CorridorHeight`)을 넣었다. `StickyMemoryNeedsCorridorHeight` 까지 새 시험은 4개다(41 + 4 − 13 = 32).
- `terrain_global_node` 의 reset 을 보는 시험(`tests/test_global_reset.py`)을 더했다. reset 에는 시험이 없었다.
- 설치 폴더에 남은 끊어진 링크(`install/…/haechi_terrain/levels.py`)와 그 캐시 2개를 지웠다. symlink 설치는 원본을 지운 파일의 링크를 치우지 않는다.

시험 (실패를 먼저 본 것):

| 시험 | 고치기 전 | 뒤 |
|---|---|---|
| `DeclaresNoLevelMapParameters` | 7개가 선언돼 있어 실패 | 통과 |
| `StatusLineOfAGatedPlanAndOfItsRepeat` | `… start_z=- goal_z=- legs=1 reason=no_level_map …` 라 실패 | 통과 |
| `LevelEdgesClimbAtLeastTheMinStep`, `StickyMemoryNeedsCorridorHeight` | 컴파일 실패(`levelEdges` 없음, `followMemory` 인자) | 통과 |
| `tests/test_gridmap.py` | ImportError | 통과 |
| `tests/test_global_reset.py` 2개 | `AttributeError: … no attribute 'levels'` | 통과 |

- 계획기 패키지 `colcon test`: `test_route_logic` 33개, `test_level_route_planner` 11개 모두 통과(검토 지적을 반영한 뒤 19:32 실행. 아래 주행 때는 32개 · 7개였다).
- elevation `python3 -m unittest discover -s tests`: 257개 통과, 1개 건너뜀(고치기 전 271개에서 17개를 지우고 3개를 넣었다).
- 남는 동작의 기준 시험 3개(`PlanRunsOutToTheLowerWaitPointByDefault`, `side_walls_only` 2개)는 고치지 않은 채 통과했다.

1F 되돌아가는 주행 1회 (`rm1`, `nav_live_20261223_185512`). 18.21 의 3번 주행(`n3`, `nav_live_20261223_172342`)과 같은 yaml, 같은 목표 7개다. yaml 에는 지운 키 `level_topic: /terrain/level_map_off` 가 그대로 들어 있었고 무시됐다.

| | n3 (지우기 전, 층 지도 안 줌) | rm1 (지운 뒤) |
|---|---|---|
| 도착 | 7 / 7 | 7 / 7 |
| 시간 합 | 457.8 s | 466.2 s |
| 거리 합 | 135.4 m | 137.1 m |
| 2 s 이상 정지 (참값) | 0 | 0 |
| 후진 시간 | 28.8 s | 35.2 s |
| 복구 동작, 계획 실패 | 0, 0 | 0, 0 |
| 판정 | `fallback`, `fallback_gated` | 같다 |
| 구간별 hop | | 7구간 모두 n3 와 같다 |

구간별 시간(s): n3 78.6 · 74.6 · 68.8 · 35.0 · 67.5 · 59.6 · 73.7, rm1 79.9 · 74.1 · 67.3 · 35.7 · 77.3 · 60.5 · 71.4.

- 다섯 번째 구간이 9.8 s 길다. 오른쪽 계단의 맨 위 flight(등록 2번)를 내려가는 데 30.2 s 가 걸렸다(n3 20.2 s). 같은 flight 를 내려가는 일곱 번째 구간은 23.0 s 로 n3(26.6 s)보다 짧다. 두 주행 모두 그 flight 는 `fallback` 계획으로 내려갔다. 1회씩이라 이 차이가 코드 때문인지는 가릴 수 없다. 같은 주행 안의 두 번도 6.4 s(n3), 7.2 s(rm1) 달랐다.
- 돌고 있는 스택에서 본 것: `/terrain/level_map` 토픽이 없다. `planner_server` 의 `level_route.*` 파라미터는 남긴 12개뿐이다. `terrain_global_node` 에 `level*` 파라미터가 없다. `elevation_map_raw` 구독자는 `stairs_prior_publisher` 하나이고, 옮긴 `gridmap_layer` 로 장애물을 감지했다. `/terrain/global_grid/reset` 이 1회 불렸고 오류가 없었다. 로그의 Traceback 5건은 모두 종료 신호 뒤 다른 노드의 것이고 n3 와 같은 수다.
- 계획기 기동 로그: `LevelRoutePlanner level_route enabled (gates '/terrain/flight_gates', timeout 3.0 s), start_relax_radius 0.60 m, blocked_flight stop, wall_cross log (cost >= 152, detour <= 40 m)`.

검토 (같은 날. 코드를 고치지 않는 별도 검토자가 두 저장소의 변경분을 커밋된 판과 견줘 읽었다. 빌드와 실행은 하지 않았다):

- 치명 · 중요 지적은 없다. "층 지도가 없을 때의 옛 계획기와 같은 계획을 낸다"는 경로별로 읽어 확인했다. 옛 `decide` 는 층 지도가 없으면 기억 · 방향 · live 높이를 읽기 전에 돌아갔고, 남은 함수는 옛 함수에서 층 지도 분기만 빠진 것이다. 두 저장소와 NAVI 에 지운 이름을 쓰는 코드 · 설정 · 주석은 남지 않았다.
- 작은 지적 7개와 처리.

| 지적 | 처리 |
|---|---|
| "같이 없어지는 동작" 표에 층 지도가 비워질 때 기억을 버리던 것이 빠졌다 | 표에 넣었다 |
| 같은 표에 `decide` 에만 있던 규칙 셋이 빠졌다(출구 구간의 방향 조건, 목표가 그 구간 안일 때, 겹친 구역에서 축에 가까운 flight) | 표에 넣었다 |
| 패키지 README: `no_gates` 는 게이트가 있어도 나올 수 있다, `disabled` 는 발행되지 않는다, flight 위에서 출발하는 경우가 3번 규칙 설명에 없다 | 고쳤다. 위 이유 목록에서도 `disabled` 를 뺐다 |
| CHANGELOG 에 `live_z_tol: 0` 이 조용히 무시된다는 말이 없다 | 한 문장 넣었다(`live_z_frame: ''` 로 끈다) |
| 시험 주석 하나가 지운 장면을 말한다 | 좌표 설명으로 바꿨다 |
| 시험 빈틈(전부터 있던 것): TF 를 준 플러그인 시험, 올라탄 적 없는 flight 를 지나갔는지의 판정, 지운 키를 넣어 보는 시험 | 앞의 둘에 시험 5개를 넣었다. 셋째는 넣지 않았다(아래) |
| 새 파일 `gridmap.py` 는 symlink 설치에서도 다시 빌드해야 install 에 생긴다 | elevation CHANGELOG 에 적었다. 이 PC 는 다시 빌드했다 |

- 넣은 시험 5개는 있는 동작을 보는 것이라 처음부터 통과했다. 그래서 계획기 코드를 한 줄씩 일부러 바꿔 실패하는지 봤다. 6가지 모두 해당 시험이 실패했다. 바꾼 줄은 되돌렸고 원본과 같은지 `cmp` 로 확인했다.

| 일부러 바꾼 것 | 실패한 시험 |
|---|---|
| `walkedOver` 에서 출구 쪽 접근 구간 조건을 뺌 | `StickyMemoryHopCrossedBetweenPlans` |
| `walkedOver` 에서 옆 방향 한계를 뺌 | 같은 시험 |
| `gateFallback` 이 지면 높이 대신 센서 높이를 견줌 | `PlanFromOnTheRampIsRebuiltAtTheRampHeight` |
| `gateFallback` 의 높이 검사를 뺌 | `PlanFromTheRampZoneOnAnotherFloorTurnsAtTheFoot` |
| `liveZ` 가 `live_z_frame` 을 읽지 않음 | `EmptyLiveZFrameSwitchesTheHeightCheckOff` |
| `planSticky` 가 지면 높이 대신 센서 높이를 견줌 | `RepeatFromOnTheRampAtItsHeightGoesOnDown` |

- 지운 키를 넣어 보는 시험을 넣지 않은 까닭: 선언하지 않은 키를 무시하는 것은 rclcpp 의 동작이다. 계획기 쪽에서 그 시험을 깨뜨릴 변경은 키를 다시 선언하는 것뿐이고 `DeclaresNoLevelMapParameters` 가 이미 본다. yaml 의 옛 키가 실제로 무시되는 것은 rm1 에서 봤다.
- 검토 뒤 계획기 소스는 바꾸지 않았다. 바뀐 것은 시험과 문서다. rm1 은 다시 돌리지 않았다.

**하니스 정리 (2026-12-24 오전, 사용자 요청)**

설계의 "하지 않는 것"에 넣었던 하니스 수정을 사용자 요청으로 했다. `~/data/haechi_sim` 전체를 `grep` 해, 지운 것을 가리키는 두 곳을 고쳤다. 두 파일은 하니스 git 이 추적하지 않아 사본을 먼저 뒀다(`~/data/harness_backup_20261224/nav_live.sh.before`, `terrain_random.py.before`).

| 파일 | 고친 것 |
|---|---|
| `scripts/terrain_random.py` | 머리 설명의 `no level map` 두 줄(33–34행)을 지웠다. 코드는 그대로다 |
| `scripts/nav_live.sh` | 143–150행. `level_route:` 에 덧붙이던 `plain_planner`, `timing_log`, `hybrid:` 블록과 환경 변수 `NAV_LIVE_PLANNER` · `NAV_LIVE_HYBRID_RADIUS` · `NAV_LIVE_TIMING` 을 지웠다. 계획기에서는 18.9 에서 지운 것이고, 18.2 표가 "도구는 고치지 않는다"로 남겨 둔 줄이다. 이제 `blocked_flight` · `wall_cross` 만 덧붙인다. "2/4 nav2 active" 로그의 `planner $PL` 도 뺐다 |

고칠 것이 없던 곳:

- `guard_recorder.py` · `guard_eval.py` · `guard_report.py` · `guard_plot.py`: `/level_route/status` 의 `decision` · `reason` 을 글자 그대로 센다. 판정 말이 줄어도 그대로 돈다.
- `nav2_params_stairs.py`: 넣는 것은 플러그인 이름, `start_relax_radius`, `level_route.enabled` 로 모두 남은 이름이다.

확인 (시뮬레이터는 띄우지 않았다):

- `bash -n nav_live.sh` 통과. `terrain_random.py --help` 종료 코드 0.
- `nav_live.sh` 의 지형 규칙 분기를 따라 설정 파일을 만들었다(`nav2_params_stairs.py` + 스크립트에서 뽑은 `sed` 줄, `blocked_flight: stop`, `wall_cross: log`). 고치기 전 줄로 만든 것과 견주면 `plain_planner: navfn` 한 줄만 빠진다. `GridBased.level_route` 는 `enabled: true`, `blocked_flight: stop`, `wall_cross: log` 다.
- 목표 방향 단계까지 따라 만든 파일을 rm1 이 실제로 쓴 `nav2_params.yaml` 과 견주면 두 줄만 다르다: `level_topic: /terrain/level_map_off`(rm1 을 돌린 `tour.sh nolevel` 의 패치)와 `plain_planner: navfn`. 둘 다 계획기가 선언하지 않는 키다.
- 하니스에 `level_map` · `level_topic` · `plain_planner` · `timing_log` · `NAV_LIVE_PLANNER` · `NAV_LIVE_TIMING` · `NAV_LIVE_HYBRID` 가 남지 않았다(`grep`).

그대로 둔 것: `~/data/guard_envs/batch_nl3_20261223/` 의 `worker.sh` 와 `onef/patch_no_level_map.py`(`tour.sh nolevel`). 18.19–18.22 주행을 만든 스크립트라 기록으로 둔다. 이 스크립트가 넣는 `level_topic` 은 이제 무시된다. 보드 도구 `run_rt.sh`(18.2 표)도 그대로다.

남은 것:

- 실제 로봇 기록은 없다. 위아래로 겹친 층이 있는 지도에서는 돌리지 않았다.
- 커밋하지 않았다.

### 18.23 haechi 기본을 전부 켬 (2026-12-24, 소유자 결정)

**요청 (사용자, 2026-12-24)**: "haechi에서 기본적으로 전부 다 켠 상태로 할 수 있도록 수정해." 그 전의 방침은 "실기에서 확인한 뒤 켠다"였다(17.13, 18.3, 런치 인자 설명의 "Default log until checked on the robot"). 18.5 의 "실기에서 켜기 전 시험 목록"(모두 log 주행을 먼저)은 하지 않은 채로 켠다. 안전 검토 R1(18.9)과 운영 제한은 그대로다.

**바꾼 것**

| 곳 | 전 | 후 |
|---|---|---|
| NAVI `navi_lidar/config/profile/haechi.yaml` `elevation.localization_args` | `terrain_prior`, `stairs:=true`, `stairs_map`, `terrain_speckle_min:=4` | 뒤에 `drop_guard:=true stairs_obstacle:=true speed_limit:=true body_wall:=true flight_skirt:=0.6 ceiling_clear:=1.5` |
| navi_nav2 `nav2_params_elevation.yaml` 계획기 | `NavfnPlanner` (계단 계획기 블록은 주석) | `LevelRoutePlanner`, `start_relax_radius: 0.6`, `level_route.enabled: true`, `blocked_flight: stop`, `wall_cross: log` |
| 같은 파일 MPPI | critics 9개, `LaneAlignCritic` 블록 주석, `footprint_gate_radius: 0.0`, `escape_enabled: false` | critics 에 `LaneAlignCritic` 추가, 블록 `enabled: true`(나머지 값은 코드 기본과 같다), `0.92`, `true` |
| navi_nav2 `navigation2/package.xml` | 없음 | `exec_depend nav2_level_route_planner`(`--packages-up-to nav2_bringup` 이 같이 빌드한다) |

바꾸지 않은 것: elevation 런치 기본값(`log` · 끔), `mapping_args`, 코드 기본값, 공통 `nav2_params.yaml`. `flight_skirt_cost 89` · `flight_skirt_foot 1.2` · `terrain_lethal_forget_s 30` 은 런치 기본이 이미 달린 값이다. `elevation:` 절이 있는 프로파일은 haechi 뿐이라 다른 로봇은 달라지지 않는다.

정한 것 셋:

- `wall_cross` 는 `log`. 1F 건물 지도에서 `avoid` 가 20 m 길 대신 54 m 를 돌았다(12-17, 18.20). 무작위 지형 배치(18.19)는 `avoid` 로 달렸다.
- `LaneAlignCritic` 포함. 12-23 대화에서 이 규칙의 논의를 미뤘으나, 달린 구성(18.20 ~ 18.22)에 들어 있고 요청이 "전부"다.
- `blocked_flight: stop` 은 `stairs_obstacle:=true` 와 짝이다. 계획기는 전역 격자의 flight 구역 안 lethal 칸으로 판정하고, 그 칸은 `stairs_obstacle:=true` 일 때만 생긴다.

**켠 구성이 달린 구성과 같은가**: 스위치는 같다. 전부터 있던 세 가지(Nav2 팽창, 목표 방향, elevation 런치 인자)가 다르다.

- 스위치. 하니스에서 "로봇 스위치 그대로"(`nav_live.sh --robot-defaults`: yaml 그대로 + 프로파일 인자)와 기본 모드(18.20 ~ 18.22 를 달린 모드)가 만드는 Nav2 파라미터 파일은 같다(299 키, 목표 방향 단계 포함). elevation 규칙 인자도 같은 여섯이다. 12-23 18:55 주행(18.22 의 `rm1`)이 쓴 파일과는 지운 미선언 키 둘(`level_topic`, `plain_planner`)과, 코드 기본값과 같은 값이 명시된 18 키만 다르다.
- 다른 것 ① Nav2 팽창. 하니스는 Nav2 를 시뮬 전용 프로파일로 띄운다(`nav2_robot:=haechi_sim`, 하니스의 `profile_haechi_sim.yaml`, 2026-10-29: 로봇 값으로는 시뮬에서 몸이 벽에 닿아 넓혔다. `nav_live.sh` · `mode_up.sh` 에 고정). 그래서 이 문서의 시뮬 주행은 아래 왼쪽 값으로 달렸고, 로봇 값으로 달린 기록은 이 문서에 없다. 12-23 18:55 주행의 파일에 런치의 재작성(`RewrittenYaml`)을 따로 돌려 얻은 값과, 로봇 경로 기동(아래)의 최종 파일 값이다.

  | | 시뮬 주행 (`haechi_sim`) | 로봇 (`haechi`) |
  |---|---|---|
  | local costmap `inflation_radius` / `cost_scaling_factor` | 0.5 / 3.0 | 0.9 / 6.0 |
  | `ObstaclesCritic` `inflation_radius` / `cost_scaling_factor` | 0.5 / 3.0 | 0.9 / 6.0 |
  | global costmap `inflation_radius` / `cost_scaling_factor` | 1.5 / 3.0 | 0.55 / 6.0 |
  | `repulsion_weight`, `prune_distance`, footprint, collision_monitor 폴리곤 | 0.9, 2.2 (같다) | 0.9, 2.2 |

  전역 격자에서 벽 둘레의 152 이상인 띠가 좁아진다: 내접 반경 밖 0.17 m → 0.08 m(252·exp(−s·d) ≥ 152 에서 d ≤ 0.506 / s). `wall_cross` 가 세는 칸, `flight_skirt`(89)와 팽창 비용의 경합, 경로가 벽에서 떨어지는 거리가 이 값에 걸려 있다.
- 다른 것 ② 목표 방향. 1F 주행(18.20 ~ 18.22)은 목표 방향을 본다(`yaw_goal_tolerance` 0.25, `GoalAngleCritic` 켬: 하니스 기본 `NAV_LIVE_GOAL_YAW=1`). 로봇은 계단 변형이라 보지 않는다(3.14, 끔).
- 다른 것 ③ elevation 런치 인자. 하니스는 `haechi.launch.py` 를 자기 인자로 띄우고, 로봇은 `haechi_nav.launch.py` 가 프로파일 인자를 넘긴다. 두 쪽의 최종 인자 48개를 견주면(런치 기본 + 넘긴 값, 하니스 기본 모드 기준) 규칙 스위치 여섯과 `terrain_speckle_min` · `stairs_cost` · `flight_skirt_cost` · `flight_skirt_foot` · `terrain_lethal_forget_s` · `terrain_fps` · `map_length` 는 같고 아래가 다르다.

  | 인자 | 시뮬 주행 | 로봇 |
  |---|---|---|
  | `terrain_forget_s` (다시 보지 못한 live 칸이 지도 값으로 돌아가는 시간) | 30.0 | 0.0 (계속 기억) |
  | `body_margin_grid` (몸 밑 + 이 여유를 빈 칸으로) | 0.3 | 0.10 |
  | `body_filter`, `body_margin` | true, 0.3 | false, 0.0 |
  | `use_semantics`, `geom_grid` | false, false | true, true |

- 그 밖에 로봇 경로의 최종 Nav2 파일이 하니스 파일과 다른 것은 BT 파일 경로(주석을 빼면 같은 트리)와 부팅 지도뿐이다.
- ① ~ ③ 은 이번에 바꾸지 않았다. 하니스가 로봇과 달리 두고 있던 값이다.

**이제 haechi 기본에서 해당하는 알려진 항목** (새로 생긴 것이 아니다. 18.5 · 18.12 에 있던 것이고 해당 조건이 기본이 됐다)

| 항목 | 조건 | 상태 |
|---|---|---|
| 낙차 검출이 멈췄을 때 몸 뒤 띠의 미지 칸이 lethal 이 되지 않음 (18.12 #2) | `drop_guard:=true` | 사용자 판단: 그대로 둔다 |
| TF 가 끊기면 입력 정체 fail-safe 가 걸리지 않음 (18.12 #3) | `drop_guard:=true` | 사용자 판단: 조건이 생기지 않는다고 본다 |
| `LaneAlignCritic` 이 flight 끝 약 0.3 m 앞에서 풀림 (18.12 #4) | `LaneAlignCritic` 켬 | 사용자 판단: 의도한 동작 |
| 제한 0.25 m/s 에서 `wz` 상한 0.33 < 회전 하한 0.4. 회전 · 후진이 제한보다 빠르다 (18.5) | `speed_limit:=true` | 고치지 않음. 달린 구성도 같은 조합이다 |
| `terrain_speed_limit` 이 끝날 때 제한을 풀지 않음 (18.12 경미) | `speed_limit:=true` | 고치지 않음. 계단 · 낙차 근처에서 localization 을 내리면 마지막 제한(0.25 ~ 0.30 m/s)이 controller 에 남는다. localization 을 다시 올리면 노드가 첫 주기에 새 값을 보내고, mapping 으로 바꾸면(`mapping_args` 는 `log` 라 발행자가 없다) Nav2 를 다시 띄울 때까지 남는다(코드 추적, 실행해 보지 않음) |
| 먼 낙차(89)에 잊기 시계가 없음 (18.12 경미) | `drop_guard:=true` | 고치지 않음 |
| 나란한 두 flight 에서 index 가 낮은 게이트를 고름, 채점 1.8 ~ 2.9 ms (18.12 경미) | `LaneAlignCritic` 켬 | 고치지 않음 |
| `escape_enabled_` 덮어쓰기(반경을 실행 중에 올려도 탈출이 돌아오지 않음), 진단 WARN 에 간격 제한 없음 (18.12 경미) | 탈출 켬 | 고치지 않음 |
| 계획기의 한계: 게이트가 없으면 `wall_cross` 무동작 등 (`nav2_level_route_planner/README.md`) | 계획기 켬 | 고치지 않음 |
| footprint 게이트 · 탈출 · 계획기의 Orin CPU | 켬 | 재지 않음(17.13, 18.5) |

**빌드**: 설정이 `nav2_level_route_planner` 와 `LaneAlignCritic`(`nav2_mppi_controller`)을 기본으로 부른다. 둘이 빌드되어 있지 않으면 planner_server · controller_server 가 플러그인을 찾지 못해 Nav2 가 올라오지 않는다. `HAECHI_BOARD.md` 의 빌드 명령에 두 패키지를 넣었다. 보드의 빌드 상태는 보지 않았다.

**하니스** (백업 `~/data/harness_backup_20261224/*.before_allon`)

| 파일 | 바꾼 것 |
|---|---|
| `nav2_params_stairs.py` | `GUARD_TERRAIN_NAV` 를 세 상태로 나눴다: `1` 켬, `0` · 없음 끔(끈 값을 적어 넣는다), `asis` yaml 그대로. 전에는 `0` 이 "yaml 그대로"였고 그것이 끔이었다. yaml 이 켜진 뒤에도 `1` 과 `0` 이 전과 같은 설정을 내게 한 것이다. `1` · `0` 에서는 yaml 의 `blocked_flight` · `wall_cross` 줄을 주석으로 바꾼다: 호출하는 쪽이 `level_route:` 뒤에 자기 줄을 넣는데(`nav_live.sh`, 12-23 배치의 `GUARD_NAV_SED`), Nav2 런치가 yaml.safe_load 로 읽어 키가 겹치면 뒤 줄을 쓴다. 추가: `--check <파일>`(겹친 키가 있으면 실패), `--elevation_args`(프로파일의 localization 인자, `{map_dir}` 이 든 것은 뺀다) |
| `nav_live.sh` | `--robot-defaults` = `asis` + 프로파일 인자(전에는 런치 기본 + NavFn). 패치 뒤 겹친 키 검사 |
| `guard_run.sh` | `GUARD_NAV_SED` 뒤 겹친 키 검사 |

`mode_up.sh` · `nav_bag.sh` · `guard_run.sh` 는 `GUARD_TERRAIN_NAV` 없이 부르므로 전처럼 끈 설정을 받는다. 로봇 그대로를 받으려면 `GUARD_TERRAIN_NAV=asis` 를 준다.

**확인 (2026-12-24 오전, 시뮬 주행은 새로 하지 않았다)**

| 확인 | 결과 |
|---|---|
| 프로파일을 NAVI 해석기(`elevation_profile.resolve`)로 읽어 `haechi_nav.launch.py --show-args` 와 대조 | localization 인자 10개, mapping 인자 4개가 모두 선언돼 있다 |
| 로봇과 같은 경로로 Nav2 기동: `nav2.launch.py robot:=haechi`(`params_file` 없음). PC, 격리 도메인, 정적 TF, 빈 `/terrain/global_grid` | 두 lifecycle manager active, ERROR 0. 로그: `LevelRoutePlanner level_route enabled (gates '/terrain/flight_gates', timeout 3.0 s), start_relax_radius 0.60 m, blocked_flight stop, wall_cross log`, `ObstaclesCritic: footprint gate radius 0.92 m (stride 4), escape on`, `LaneAlignCritic ... enabled`. 3 m 앞 계획 1건 성공(120 pose). `/level_route/status` 는 `decision=fallback reason=no_gates`(게이트를 내는 elevation 을 띄우지 않았다) |
| 그 노드들의 파라미터(`ros2 param get`) | 계획기 `LevelRoutePlanner` · 0.6 · `enabled True` · `stop` · `log`. critics 10개(`LaneAlignCritic` 포함), `LaneAlignCritic.enabled True`, `GoalAngleCritic.enabled False`(계단 변형). 게이트 0.92 / 4, 탈출 True. 하한 `[0.2, 0.4]`, 후진 -0.2 |
| 하니스 오프라인 점검 | 상태 `1`: 전(옛 생성기 + 옛 yaml)과 견줘 코드 기본값과 같은 18 키가 명시된 것만 다르다. 상태 `0`: 끈 값을 적은 키와 그 상태에서 읽히지 않는 키, 모두 21개가 더 있을 뿐이다. 12-23 배치의 `GUARD_NAV_SED` 두 가지를 넣어도 겹친 키가 없고 넣은 값이 읽힌다. yaml 그대로인 파일에 같은 삽입을 하면 검사가 잡는다(exit 1) |
| `nav2_level_route_planner` gtest | 33 + 11 통과 |

스크립트와 출력: `~/data/harness_backup_20261224/allon_check/`(`check_allon.sh` · `check_allon.out.txt`, `robot_bringup_check.sh` · `out/robot/nav2.log` · `out/robot/robot_params.yaml`, 시뮬과 로봇의 elevation 인자 대조 `elev_args_diff.py` · `elev_args_diff.out.txt`, 바꾸기 전 파일 `before/`).

**하지 않은 것 · 남은 것**

- 실기 주행은 없다. 18.5 의 "실기에서 켜기 전 시험 목록"이 그대로 남아 있다. 이제 기본이 켬이므로, log 주행부터 하려면 프로파일 인자를 `log` 로 바꿔 띄워야 한다.
- 보드에 올리지 않았다(R1: 배포로 다룬다).
- 켠 뒤의 시뮬 주행을 새로 하지 않았다. 스위치가 달린 구성과 같다는 것까지 확인했다.
- 로봇 프로파일의 팽창 값(local 0.9 / global 0.55 / scaling 6.0)과 로봇의 elevation 인자(`terrain_forget_s` 0, `use_semantics` · `geom_grid` 켬)로는 새 기능을 켠 채 달린 기록이 없었다(위 ① · ③). 그 뒤 같은 날 낮에 팽창과 `terrain_forget_s` 를 로봇 값으로 한 번 달렸다(18.24. 의미 분할 · `geom_grid` 는 하니스 값 그대로였다).
- mapping 모드의 규칙은 런치 기본 그대로다.
- 커밋하지 않았다.

**값을 바꿀 때** (같은 날 질문: "0.6m, 1.5m등 파라미터는 어떻게 튜닝하는 것을 추천하지?")

| 값 | 정해진 방식 | 바꿀 때 보는 것 |
|---|---|---|
| `footprint_gate_radius` 0.92 | 계산: 외접 반경 0.877 + 칸 반대각 0.035 (17.3) | 튜닝하지 않는다. footprint 나 칸 크기가 바뀌면 다시 계산한다 |
| `flight_skirt_foot` 1.2 | 계산: 0.98(외접 0.88 + `entry_margin` 0.10) + 추종 오차 p95 0.12 + 한 칸 (17.21) | 같다 |
| `flight_skirt` 0.6 | 시험: 옆면 통과 10 → 0 (16.4) | 폭 w 의 띠가 이기는 우회는 약 4·w m 까지다(17.18: NavFn 칸 비용 비가 5 이하). 넓혀도 긴 우회는 막지 못하고 좁은 통로가 막힌다. 옆면 횡단은 계획기의 옆면 벽이 막으므로 올리지 않는다. 계단 옆 통로가 좁아 경로가 끊기는 현장에서만 줄인다. 지표: 옆면을 넘는 계획 수 0 |
| `ceiling_clear` 1.5 | 측정: 1F 계단 꼭대기의 가짜 표시 83칸이 기록 지면보다 1.69 ~ 3.44 m 높았다(17.36). 사람은 1.0 ~ 1.5 m 덩어리로 기록됐다(17.35) | 아래 한계는 로봇이 봐야 하는 물체의 높이, 위 한계는 그 건물의 가장 낮은 머리 위 구조물이다. 건물마다 위층 계단 꼭대기에서 "기록 지면보다 X m 넘게 높은 칸" 수를 재서 그 사이에 둔다. 합격: 통로 표시 0, 실제 물체 유지(18.5) |
| `start_relax_radius` 0.6 | 탈출(M5)의 계획기 쪽 짝 (17.7) | 탈출과 함께 본다. 지표: 시작 칸이 막혀 경로가 없던 횟수 |
| 속도 제한 0.25 · 0.30 m/s | `stairs.yaml` (17.5) | 하한 0.2 m/s 아래로 두지 않는다(18.5: 하한 아래 명령은 하한으로 올라간다). 지표: 계단 · 낙차 근처의 정지 시간 0 |
| `wall_cross` `log` / `avoid`, `wall_cross_detour_max` 40 | 현장 지도에 따라 | 지표: `avoid` 가 고른 우회 길이(1F 에서는 20 m 대신 54 m) |

먼저 볼 것: 위 값은 모두 시뮬 쪽 값(팽창 local 0.5 · global 1.5 · scaling 3.0, `terrain_forget_s` 30)에서 정해졌다. 로봇 쪽 값(0.9 · 0.55 · 6.0, `terrain_forget_s` 0)에서 같은 과제를 한 번 달려 본 뒤에 값을 만진다. 전역 격자의 비용과 겨루는 `flight_skirt` · `wall_cross` 가 여기에 걸리고, `ceiling_clear` 는 팽창과 무관하다.

순서: 한 번에 한 값만 바꾼다. 하니스에서 같은 과제로 견준다(1F 목표 7개, 무작위 지형 50과제; `nav_live.sh` 는 `EXTRA_ELEV_ARGS` 로 elevation 인자를, `NAV_LIVE_PARAMS_PATCH` 로 Nav2 값을 하나만 바꿔 띄울 수 있다). 로봇에서는 18.5 표의 합격 기준으로 본다.

### 18.24 로봇 쪽 값으로 1F 주행 1회: rb1 (2026-12-24 낮)

18.23 의 "먼저 볼 것"을 한 번 해 본 기록이다(요청: "1회 돌리기"). 1F 지도(`ds1027_1f` · `cur1217d`), 18.21 의 목표 7개(`goals_return2.txt`), 주행 폴더 `nav_live_20261224_115521`(11:55 ~ 12:05).

**달린 구성**

| | n3 · rm1 (12-23, 시뮬 쪽 값) | rb1 (로봇 쪽 값) |
|---|---|---|
| Nav2 프로파일: 팽창 local / global / scaling | `haechi_sim`: 0.5 m / 1.5 m / 3.0 | `haechi`: 0.9 m / 0.55 m / 6.0 |
| 목표 방향 | 맞춘다(`yaw_goal_tolerance` 0.25 rad, `GoalAngleCritic` 켬) | 무시한다(계단 변형 3.14 · 끔, 로봇과 같다) |
| `terrain_forget_s` | 30 s | 0 (계속 기억) |
| 그 밖의 elevation 인자 | 하니스 값(`body_filter` true, 몸 여유 0.3 m, 의미 분할 · `geom_grid` 끔) | 같다. 로봇 값(false, 0.10 m, 켬)으로 바꾸지 않았다 |

요청 범위는 팽창과 `terrain_forget_s` 였다. 목표 방향은 Nav2 값이 로봇의 최종 값과 같아지도록 내가 함께 맞췄다. 그래서 기준 주행과 다른 것이 세 가지다.

하니스에 넣은 것: `nav_live.sh` 의 `NAV_LIVE_NAV2_PROFILE`(기본 `haechi_sim`. `haechi` 를 주면 로봇 프로파일의 nav2 구역으로 띄운다). 시작 줄에 프로파일 이름과 `EXTRA_ELEV_ARGS` 를 찍는다. 바꾸기 전 파일은 `~/data/harness_backup_20261224/nav_live.sh.before_nav2_profile`.

띄운 값 확인: `services.log` 의 덮어쓰기 줄(`ObstaclesCritic.inflation_radius=0.9 cost_scaling_factor=6.0`, global 0.55, local 0.9), 주행 중 `ros2 param get`(`/terrain_global_node forget_s` 0.0 · `lethal_forget_s` 30.0, local 팽창 0.9, global 0.55, `yaw_goal_tolerance` 3.14). 주행에 쓴 `nav2_params.yaml` 을 rm1 것과 견주면 목표 방향 두 키, 코드 기본값이 명시된 18 키(18.23 의 하니스 변경), rm1 쪽의 선언되지 않아 무시되는 두 키(`level_topic` · `plain_planner`)만 다르다.

**결과** (n3 · rm1 은 같은 설정을 두 번 달린 것이다. n3 은 층 판단을 지우기 전 코드, 18.22)

| | n3 | rm1 | rb1 |
|---|---|---|---|
| 도착 | 7 / 7 | 7 / 7 | 7 / 7 |
| 시간 · 거리 | 457.8 s · 135.4 m | 466.2 s · 137.1 m | 441.4 s · 131.2 m |
| 구간별 시간 (s) | 78.6 · 74.6 · 68.8 · 35.0 · 67.5 · 59.6 · 73.7 | 79.9 · 74.1 · 67.3 · 35.7 · 77.3 · 60.5 · 71.4 | 71.4 · 69.3 · 62.6 · 37.4 · 80.2 · 54.2 · 66.3 |
| 도착 오차 (m) | 0.05 · 0.01 · 0.04 · 0.29 · 0.04 · 0.07 · 0.04 | 0.21 · 0.04 · 0.05 · 0.33 · 0.04 · 0.05 · 0.08 | 0.27 · 0.34 · 0.30 · 0.34 · 0.25 · 0.06 · 0.31 |
| 2초 이상 정지(참값, 반경 0.05 m) | 없음 | 없음 | 없음 |
| 후진 | 28.8 s | 35.2 s | 33.7 s |
| 복구 동작 · no progress · patience · fail-safe | 0 | 0 | 0 |
| flight 통과 | 18회, 가장자리 여유 최소 0.67 m, 축에서 벗어난 각 최대 36.5° | 18회, 0.67 m, 41.5° | 18회, 0.62 m, 51.3° |
| 계획이 flight 옆면을 넘은 횟수 | 0 / 762 | 0 / 775 | 0 / 725 |
| 계단 밖에서 몸과 벽의 거리: 최소 / p5 / 중앙값 | 0.28 / 0.49 / 1.48 m | 0.28 / 0.49 / 1.50 m | 0.38 / 0.47 / 1.49 m |
| `Optimizer fail to compute path` | 9 | 0 | 2 |
| 계획 실패(`failed to generate a valid path`) | 0 | 0 | 3 (아래 사건) |
| `Planner loop missed` | 2 | 2 | 10 |
| collision monitor 정지 줄 | 12 | 14 | 5 |
| `wall_cross` 기록 줄 | 5 | 6 | 16 |
| `blocked_flight` 기록 줄 | 83 | 86 | 82, 그중 1번이 "경로 없음" |

읽는 법.

- 세 번 모두 도착했다. 로봇 쪽 값에서도 이 과제는 달린다는 것까지다. 구성마다 1 ~ 2회라 어느 쪽이 낫다고 말할 근거는 아니다.
- 시간이 rm1 보다 24.8 s 짧다. 둘째 · 셋째 · 일곱째 구간은 도착 오차가 0.04 ~ 0.08 m 에서 0.30 ~ 0.34 m 로 커지면서 4.7 ~ 5.1 s 씩 짧아졌다: 목표에서 방향을 맞추지 않으니 `xy_goal_tolerance` 0.3 m 에 들면 끝난다. 첫째 · 여섯째 구간은 도착 오차가 비슷한데도 8.5 s · 6.3 s 짧고, 그 까닭은 보지 않았다. 같은 설정끼리도 flight 2 를 내려가는 한 구간에서 10 s 가 갈렸으므로(18.22: 20.2 s 와 30.2 s, 이번은 28.8 s 와 14.7 s) 팽창의 효과로 나눠 말할 수 없다.
- 벽까지 거리의 최소가 0.28 m 에서 0.38 m 로 늘었고 p5(0.49 → 0.47 m)와 중앙값(1.50 → 1.49 m)은 거의 같다. 시뮬 프로파일을 만든 까닭(2026-10-29, 로봇 프로파일에서 0.14 ~ 0.26 m, 몸이 벽에 닿음)은 이번 주행에서 다시 나오지 않았다. 그때와 재는 방법이 같은지는 확인하지 않았다.

벽까지 거리는 이번에 넣은 집계다(시뮬 프로파일의 근거가 벽 거리라서 넣었다). 정의: 몸 직사각형(base_link 앞 0.54 m · 뒤 0.76 m · 반폭 0.28 m, 자세는 SLAM 위치를 base_link 로 옮긴 것)에서 2D 지도(`map.pgm`)의 벽 칸까지 거리. 20칸 이하의 낱 조각(열린 바닥에 찍힌 점들)과 등록 flight 둘레 0.3 m 는 뺐고, 움직이는 동안(0.03 m/s 초과)만 셌다.

**계단 참에서 "경로 없음" 1회** (다섯 번째 구간, 기록 시각 330 s, 오른쪽 계단의 flight 2 와 1 사이 참)

| 시각 | 일어난 일 |
|---|---|
| −3 s | 아래 flight(등록 1번) 위 장애물 칸(`/terrain/flight_obstacles`)이 21칸에서 100칸으로 늘었다. 그중 40칸이 로봇이 내려갈 줄에 있다 |
| −1.5 s, −0.8 s | 계획이 8.3 m 에서 49.3 m 로 바뀌었다(다른 계단으로 도는 길). `wall_cross` 는 log 라 그 계획을 그대로 냈다 |
| −1.6 ~ 0 s | NavFn 이 `Failed to create a plan from potential` 을 네 번 냈고, 마지막에 `blocked_flight: stop` 이 "obstacle on flight …: answering no path" 를 냈다. BT 가 두 costmap 을 비웠다 |
| −1.1 s | `stairs_reclear` 가 높이 0.64 m 를 내려온 것을 보고 `forget_map` 을 불렀다(15번째) |
| +0.8 s | 계획이 8.2 m 로 돌아왔다. 장애물 칸은 20칸 |

그동안 로봇은 3초에 0.14 m 를 움직였다. 참 둘레 0.35 m 안에 머문 시간은 5.4 s 로, 같은 참을 지난 다른 다섯 번(n3 · rm1 의 네 번과 rb1 의 일곱 번째 구간)은 2.6 ~ 3.2 s 였다. 그 다섯 번은 장애물 칸이 13 ~ 35칸에서 변하지 않았고 긴 계획도 없었다.

- 시뮬 세계에 그 flight 위 물체는 없다. 늘어난 80칸은 가짜 표시다. 어디서 온 표시인지는 확인하지 않았다(`forget_map` 과 시각이 가깝다는 것까지).
- 로봇 쪽 값과 관계가 있는지 알 수 없다. 여섯 번 중 한 번이고 그 한 번이 rb1 이다.
- `blocked_flight: stop` 은 적힌 대로 움직였다: 장애물을 둔 채로는 벽을 넘지 않는 길이 없고 flight 를 열면 있으므로 "경로 없음". 가짜 표시에도 선다는 것, 1초 안에 풀렸다는 것이 이번에 본 것이다.

집계와 스크립트: `~/data/guard_envs/onef_robotvals_20261224/`(`run_rb1.sh`, `tour_rb1.log`, `analyze_rb1.out`, `compare_runs.py` · `compare_rm1_rb1.out`, `wall_clearance.py` · `wall_clearance.out`, `episode.py`, `landing_marks.py`).

**하지 않은 것**

- 1회다. 다시 돌리지 않았다.
- 로봇의 `body_filter` · 몸 여유 · 의미 분할 · `geom_grid` 값으로는 달리지 않았다.
- 실기 주행이 아니다.

같은 날 오후 사용자가 방향을 정했다: 시뮬에서 쓴 값을 로봇의 기준으로 삼는다(18.25). rb1 은 로봇이 전에 쓰던 값의 기록으로 남는다.

### 18.25 시뮬에서 달린 값을 로봇의 기준으로, 튜닝 값은 프로파일로 (2026-12-24 오후)

**요청 (사용자, 2026-12-24)**: "1. 일단 시뮬에서 사용한 값을 로봇에 적용하는 것을 기본적인 토대로 진행 2. 그러면서 현실에서 직접 튜닝해야하는 항목들은 따로 정리 3. 튜닝 항목들은 navi_lidar의 profile로 이관 4. 각 튜닝 파라미터 및 스위치의 경우 정리하여 md파일로 작성". 범위를 묻자 "다른 사항들 전부 다"(18.23 의 "다른 것" 셋을 모두 시뮬 값으로). 두 값은 설명을 들은 뒤 따로 정했다: 도착 방향 "0.25(맞춤)", 잊는 시간 "30초(시뮬과 동일하게)".

**바꾼 값**: elevation 을 쓸 때의 haechi 만 바뀐다. `elevation:=false` 는 `nav2:` 절의 0.90 · 0.55 m · 6.0 그대로이고, 다른 로봇과 이 저장소의 런치 기본값도 그대로다.

| 값 | 전 | 후 | NAVI `haechi.yaml` 의 자리 |
|---|---|---|---|
| local costmap · MPPI `ObstaclesCritic` 팽창 반경 | 0.90 m | 0.50 m | `elevation.nav2` |
| global costmap 팽창 반경 | 0.55 m | 1.50 m | `elevation.nav2` |
| `cost_scaling_factor` (local · global · 제어기) | 6.0 | 3.0 | `elevation.nav2` |
| 도착 방향: `yaw_goal_tolerance` · `GoalAngleCritic` | 3.14 rad · 끔 | 0.25 rad · 켬 | `elevation.goal_yaw_tolerance_rad` |
| `terrain_forget_s` | 0 (계속 기억) | 30 s | `elevation.localization_params` |
| `body_margin_grid` | 0.10 m | 0.30 m | `elevation.localization_params` |
| `body_filter` · `use_semantics` · `geom_grid` | 끔 · 켬 · 켬 | 켬 · 끔 · 끔 | `elevation.localization_params` |

- 주행에 닿는 하니스 값 가운데 옮기지 않은 것은 `body_margin:=0.3`(매퍼의 몸 상자 여유) 하나다. 매퍼는 프로파일의 몸 다각형을 받으면 상자를 그 다각형의 범위로 바꾸므로(`elevation_mapping_node.py` 152 ~ 160) 이 여유는 시뮬에서도 로봇에서도 쓰이지 않는다. 시뮬 시계, 시뮬레이터 실행 옵션, 기계마다 다른 경로는 튜닝 문서 6장의 표에 있다.
- 18.23 에서 `localization_args` 글에 적었던 규칙 스위치와 값, Nav2 쪽 스위치(`LaneAlignCritic.enabled`, `escape_enabled`, `start_relax_radius`, `level_route.enabled` · `blocked_flight` · `wall_cross`, `xy_goal_tolerance`)도 같은 값으로 프로파일 키가 됐다. 실기에서 조정할 곳은 `haechi.yaml` 하나다.
- 알고 받아들인 것 둘(사용자 결정): `terrain_forget_s` 30 s 는 등록 계단 둘레 1 m 의 막힌 칸을 남기던 예외(`terrain_lethal_forget_s`, 17.19)를 덮는다. 도착 방향을 맞추며 달린 시뮬 목표 7개는 모두 등록 계단에서 2.6 m 넘게 떨어져 있었다.

**구조**

- `elevation.localization_params`(17개): NAVI `elevation_profile.py` 가 이름 · 형 · 범위를 검사해 `localization_args` 뒤에 `이름:=값` 으로 붙인다. 오케스트레이터는 그 글을 그대로 쓰므로 바뀌지 않았다.
- `elevation.nav2`: NAVI `nav2.launch.py` 가 프로파일 `nav2:` 위에 덮어 RewrittenYaml 에 넘긴다. 검사와 변환은 새 모듈 `nav2_rewrites.py`. `params_file:=` 를 직접 주면 덮지 않는다.
- 이 저장소: `haechi_nav.launch.py` 가 `terrain_forget_s` · `body_margin_grid` · `flight_limit` · `drop_limit` · `obstacle_onset_far_s` · `obstacle_tol_min` 을 선언하고 `haechi.launch.py` 로 넘긴다. 뒤의 넷은 `haechi.launch.py` 에도 새로 생겼다(빈 글 = `stairs.yaml` 의 값).
- 튜닝 문서: NAVI `navi_lidar/docs/haechi_terrain_tuning.md`. 실기에서 먼저 볼 것(실기에 올리기 전에 더할 시험 여덟 가지 포함), 스위치, 실기에서 맞출 값(뜻 · 지금 값 · 조정법 · 받는 범위), 건드리지 않는 값과 까닭, 시뮬과 남은 차이, 바꾸는 순서, 옛 값으로 되돌리기, 기동 에러 풀이. 문서의 "지금 값"이 프로파일과 다르면 시험이 실패한다.

**기동 때 멈추는 검사** (프로파일에 잘못 적으면 로봇이 움직이기 전에 에러)

- 값 하나: 모르는 이름, 형, 받는 범위 밖(권장 범위가 아니라 cm 로 적은 팽창 150 같은 값을 거르는 울타리다), Nav2 params 에 없는 키, 여러 곳에 있는 잎 키, 0 이면 기능이 꺼지는 값(`cost_scaling_factor` · `xy_goal_tolerance` · `collision_cost` · `critical_weight`), 원래 음수인 자리의 양수, `elevation.nav2` 에 적은 몸 · 정지 · 명령 하한 키.
- 짝: 제어기 팽창 = local 팽창(반경 · scaling), 팽창 ≥ 내접 반경, local 팽창이 외접 반경보다 짧으면 footprint 게이트의 반경과 간격(`footprint_gate_stride`), `ObstaclesCritic` 의 `enabled` · `consider_footprint` · `cost_power`, 도착 방향을 맞추면 `LaneAlignCritic` 켬, `speed_limit` 을 켜면 두 제한을 명령 하한보다 크게 적음, `body_margin_grid` 가 0.10 m 보다 크면 `body_wall` 켬. Nav2 쪽의 짝 검사는 `params_file:=` 를 직접 주면 하지 않는다.
- 문서 규칙으로만 둔 짝 하나: `flight_skirt` 0 또는 `level_route.enabled` 끔 + `terrain_forget_s` > 0. 계단 옆면을 막던 기억이 30 s 뒤에 사라져 계획이 옆면을 넘을 수 있다. 가까이 가면 로컬 격자와 낙차 규칙이 그 면을 다시 막으므로 결과는 나쁜 계획과 재계획이다. 살아 있는 인지를 없애는 조합이 아니라서 기동은 막지 않았다.

**확인한 것** (PC. 로봇 · 시뮬레이터 없이)

| 확인 | 결과 |
|---|---|
| NAVI `navi_lidar` 단위 시험 | 108건 통과 |
| 이 저장소 단위 시험 | 257건 통과, 1건 건너뜀 (전과 같다) |
| 시험이 값을 실제로 보는지 (일부러 틀리게 한 사본) | 프로파일 값을 문서와 같이 바꾸면 통과, 정지 여유만 바꾸면 2건 실패. `flight_limit` ↔ `drop_limit`, 잊기 두 값의 전달을 맞바꾸면 실패. 팽창 · 도착 방향 검사를 빼면 실패 |
| 로봇 방식 Nav2 기동 2회 (15:04, 16:01. `nav2.launch.py robot:=haechi`, 격리 도메인, 가짜 TF 와 빈 격자) | 에러 없이 active, 계획 1회 성공. 런치가 만든 최종 params 307 키 가운데 작업 전과 다른 것은 여덟(팽창 반경 셋, scaling 셋, `yaw_goal_tolerance`, `GoalAngleCritic.enabled`). 노드에서 읽은 값(도착 방향 0.25, `GoalAngleCritic` 켬, 게이트 0.92 · 간격 4, 명령 하한 [0.2, 0.4])도 그 파일과 같다 |
| 16:01 뒤에 고친 코드 (주석, 경계 경우 둘, 몸 여유 짝 검사) | 노드를 띄우지 않고 견줬다: 런치가 만드는 최종 params 가 16:01 의 것과 같고(BT 임시 파일 이름과, 기동 스크립트가 넘긴 지도 파일 경로 제외), 프로파일이 내는 elevation 인자 18개가 15:17 의 명령과 같다(지도 경로 둘은 오케스트레이터가 채운다) |
| 오케스트레이터와 같은 명령으로 elevation 기동 (15:17, 센서 입력 없음) | 노드의 파라미터가 프로파일의 17개 값과 같다 |
| 작업 전 코드(커밋된 판 + 13:09 의 변경분)와 지금 코드로 만든 Nav2 최종 params (17:13, 노드 없이) | b2 · go2 · guard · guard_dev · lite3 · x30 은 elevation 을 켜든 끄든 같다. haechi 는 elevation 을 끄면 같고, 켜면 위의 여덟 값만 다르다 |
| 시뮬 하니스 기본 구성(rm1 을 달린 구성)과 대조 | Nav2 최종 값이 같다(BT 파일 경로 제외). 마지막 코드 수정 뒤(17:13) 하니스의 순서대로 다시 만든 설정 파일도 같다. rm1 이 실제로 쓴 파일과의 차이는 18.23 에 적은 그대로다(선언되지 않은 키 둘, 코드 기본값과 같은 값이 명시된 18 키). elevation 인자 52개에서 다른 것은 `body_margin`(효과 없음), 하니스만 넘기는 `gait`(런치에 없는 인자), 기계마다 다른 경로 둘, 그리고 하니스는 비워 `stairs.yaml` 의 값을 쓰고 로봇은 같은 숫자를 적어 보내는 넷(`flight_limit` · `drop_limit` · `obstacle_onset_far_s` · `obstacle_tol_min`) |

**검토와 처리**

- qa: 높음 0건, 중간 2건, 낮음 8건. 중간 둘을 고쳤다. ① 시험이 프로파일의 지금 값을 숫자로 다시 적고 있어, 튜닝 문서대로 프로파일과 문서를 같이 고쳐도 시험이 실패했다 → 기대값을 프로파일에서 읽고, 바뀌면 안 되는 안전 값만 숫자로 남겼다. ② 팽창 짝 검사가 `ObstaclesCritic` 의 `enabled` · `consider_footprint` 를 보지 않았다 → 검사에 넣었다. 낮음은 일곱을 고쳤다: 전체 경로로만 적은 `footprint`(앞 연장과 정지 구역이 말없이 빠졌다), 원래 음수인 자리의 양수, `params_file:=` 를 줄 때도 프로파일 키를 엄격히 본다는 설명, 안 닫힌 따옴표, `speed_limit` 을 켠 채 빠진 제한, 런치 인자가 맞는 노드 파라미터로 가는지 보는 시험, 두 번 적힌 3.14. 하나는 두었다: 제어기가 둘 이상일 때 제어기마다 `GoalAngleCritic` 을 보는 검사(모든 params 가 `FollowPath` 하나다). "시험이 없는 것"으로 적힌 셋 가운데 `consider_footprint` 는 시험을 더했고 둘은 두었다: `stairs: false` + elevation 조합(그런 프로파일이 없다), 시뮬 프로파일(저장소 밖이라 한 번 돌려 통과를 보았다).
- 안전 검토(코드를 읽어 추적한 것이고 시뮬 · 실기로 재현하지는 않았다): **`배포 불가` 1건**, 아래 "몸 뒤쪽 띠". 나머지는 통과이거나 권고였다. 권고한 검사(`consider_footprint` · `footprint_gate_stride` · `enabled` · `collision_cost`, 길이의 상한)는 넣었고, 운영자가 알아야 할 것(도착 회전, 보드 부하, 오래된 스캔, 계단 가까운 목표, 높이로는 평평한 위험 바닥)은 튜닝 문서의 경고와 "실기에 올리기 전에 더할 시험"으로 옮겼다.
- 안전 재검토(고친 부분만, 1회): 새 `배포 불가` 는 없다. 지적을 코드와 대조해 받아들였다: 계단 끝 목표 거리의 근거가 틀렸다(아래), "회전을 막는다"는 표현이 과하다(`LaneAlignCritic` 은 벌점이지 금지가 아니다), 정지 구역의 뒤쪽은 스캔이 잘라내 보지 못한다, 검사의 구멍 다섯(`critical_weight` 0, `cost_power` 0, cm 로 적은 `escape_depth_tol` · `start_relax_radius`, 글로 적은 `speed_limit:=true`, 도착 방향을 맞추는데 꺼진 `LaneAlignCritic`). 판정은 "(가) 수락 시 해제 가능"이다.

**몸 뒤쪽 띠 (`배포 불가` 의 내용)** — 코드를 읽어 추적한 것이고, 시뮬이나 실기로 재현한 것은 아니다.

- `terrain_grid_node` `clearBody` 는 몸 다각형을 앞 · 옆으로 `body_margin`, 뒤로 `body_margin` + `body_tail`(0.40 m) 늘린 안을 빈 칸으로 만든다. `body_wall` 이 벽을 남기는 곳은 앞 · 옆 여유뿐이고, 몸 뒤끝 뒤의 블록은 이어진 벽도 지운다. `body_margin_grid` 0.10 → 0.30 m 로 그 블록이 폭 0.76 × 깊이 0.50 m 에서 폭 1.16 × 깊이 0.70 m 가 됐다. 비운 칸은 전역 격자에도 0 으로 들어가 `/map` 의 벽을 낮춘다(17.28).
- NAVI 는 스캔에서 정후방 ±45°를 잘라낸다(`blanking.scan_rear_half_angle_deg`). 정지 구역의 뒤쪽은 모두 그 안이다.
- S1 (뒤): 꼬리 뒤 0.5 ~ 0.7 m 의 벽 · 사람이 격자에서 지워지고 스캔에도 없다. 로봇은 뒤로 0.2 m/s 까지 걷는다.
- S2 (옆, 도착 회전): 뒤 옆구리에서 0.18 m 떨어진 가는 기둥이 격자와 스캔에서 빠지고, 도착해서 방향을 맞추려 약 15° 돌면 꼬리 모서리가 닿는다. 옆 여유에서 남는 것은 밖으로 8칸 이상 이어진 벽뿐이다. 도착 방향을 맞추게 되어 모든 목표에 회전이 생겼다.
- 옛 값(깊이 0.50 m)에도 같은 사각이 있었다. 이번 변경은 그것을 넓혔다.
- 18.12 의 사용자 판단("뒤쪽은 elevation local costmap 에 이미 있는 곳이므로 그 지도를 믿고 후진한다")은 여유 0.10 + 꼬리 0.40 m 일 때의 것이고, 이 블록 안에서는 이미 본 벽도 지워진다는 점은 그때 다루지 않았다. 그 답을 0.70 m 에 그대로 쓰지 않는다.
- 0.30 을 고른 까닭은 시뮬이다: 0.10 에서는 1F 의 몸 옆 띠가 7 ~ 17 % 미지 칸이 되어 계단 과제가 모두 중단됐다(하니스 `mode_up.sh` 주석, 2026-11-03). 시뮬 로봇에는 자기 몸에 맞는 점이 없어, 몸 둘레와 뒤를 비우는 본래 목적(자기 다리에 맞은 점 지우기)은 시뮬로 확인되지 않는다.
- 검토가 낸 길 셋: (가) 값을 그대로 두고, 사용자가 세 가지(뒤 0.70 m 는 벽 · 사람이 지형 격자와 스캔 정지에 안 보인다, 도착 회전 때 꼬리 옆의 가는 물체도 같다, 18.12 의 근거는 이 블록에 맞지 않는다)를 알고 받아들인다. (나) `body_tail` 을 0.20 으로 줄여 뒤 깊이만 0.50 m 로 되돌린다. S2 는 남고, 달려 본 적 없는 값이다. (다) `body_margin_grid` 를 0.10 으로 되돌린다. 시뮬 1F 계단 과제가 모두 중단된 값이다.
- **사용자 결정 (2026-12-24): "뒤쪽 사각은 차후에 원인 제거 예정."** 값(0.30)은 그대로 두고 dev 에 올린다. 원인(몸 뒤 블록에서는 이어진 벽도 지우는 것, 위 첫 항목)을 없앨 때까지 이 띠는 알려진 사각으로 남고, 판정 `배포 불가` 도 그때까지 그대로다.

**이 작업이 적었다가 고친 것**

- 계단 끝에서 목표까지의 거리 규칙: 0.9 m(대화) → 1.0 m(문서 초안) → 1.3 m(안전 검토의 권고) → **1.5 m**(재검토). 1.3 은 0.98 m(외접 반경 0.877 + `entry_margin` 0.10, `LaneAlignCritic` 이 제자리 회전에 벌점을 주는 거리)에 `xy_goal_tolerance` 0.3 을 더한 값인데, 방향 맞추기는 목표 0.5 m 앞에서 시작한다(`GoalAngleCritic.threshold_to_consider`, `goal_angle_critic.cpp` 27 · 38 ~ 39). 0.98 + 0.5 = 1.48 m.
- collision monitor 는 0.3 s 보다 오래된 스캔이나 한 번도 오지 않은 스캔을 정지로 다루지 않는다. 버리고 "장애물 없음"으로 본다(`source.cpp` 77 ~ 93, `scan.cpp` 71 ~ 76). navi_nav2 yaml 두 곳과 NAVI `elevation_profile.py` 의 주석이 "정지한다"고 적고 있어 고쳤다. 동작은 전부터 그랬다.
- "런치가 선언하지 않은 인자는 버려진다"는 반만 맞다. 작은 런치 두 개로 확인했다(Humble): 어느 런치도 선언하지 않은 이름은 에러 없이 버려지고, 포함된 런치만 선언한 이름은 명령줄 값이 닿는다. 그래서 옛 `haechi_nav.launch.py` 로도 `terrain_forget_s` · `body_margin_grid` 는 닿았고, 버려지던 것은 나머지 넷이다(`stairs.yaml` 의 값이 같아 결과는 같다). 변경 기록 세 곳과 튜닝 문서 7장을 고쳤다.
- `body_wall` 끔 + 넓은 몸 여유를 문서 규칙으로만 두려 했으나 17.28 의 "벽을 184 s 밂"이 바로 그 조합이라 기동 검사로 넣었다.

**하지 않은 것, 확인하지 못한 것**

- 새 시뮬 주행은 없다. 로봇의 최종 값이 rm1 을 달린 구성과 같다는 대조까지다. 남은 차이는 튜닝 문서 6장.
- NAVI 의 오케스트레이터(`mode_orchestrator.py`)를 돌리지는 않았다. 그 코드가 명령을 만드는 방식을 따라 만든 명령으로 elevation 을 띄웠다.
- 지도 작성 모드는 범위 밖이라 보지 않았다. `elevation.nav2` 와 도착 방향은 그 모드의 Nav2 에도 적용된다(튜닝 문서 6장 5번).
- 보드와 실기에 올리지 않았다. 보드의 부하(global 팽창 1.50 m 에서 costmap 갱신 주기), 실기의 도착 회전 · 후진 · 잊기는 본 적이 없다. 실기 전 시험 여덟 가지는 한 것이 없다. 이 브랜치는 그대로 "실제 로봇 사용 불가(R1)"다.
- rb1 의 계단참 "경로 없음" 1회(18.24)의 원인은 그대로 모른다.

**작업 중 사건**

- qa 서브에이전트가 상대 경로를 잘못 써서 작업 폴더(`~/navi_ws/src`)에 `e.py` 를 만들고, 같은 명령에서 `rm -rf t` 를 그 폴더에서 실행했다. `e.py` 는 스스로 지웠다. 그 명령이 지울 수 있는 것은 그 폴더 바로 아래의 `t` 라는 항목뿐이다. 지워지거나 바뀐 것은 찾지 못했다(폴더 일곱이 그대로이고, qa 는 폴더의 수정 시각으로 같은 판단을 냈다).

확인 자료: `~/data/harness_backup_20261224/allon_check/`(`robot_bringup_check.sh` · `robot_bringup_after_council.out.txt` · `robot_bringup_after_recheck.out.txt`, `elev_bringup_check.sh` · `elev_bringup_after_council.out.txt`, `elev_args_diff.py` · `elev_args_diff_after_council.out.txt`, `council/` 에 qa · 안전 검토 · 재검토 보고 원문과 시험을 일부러 틀리게 한 스크립트, 최종 값 대조 스크립트와 출력, 로봇 7종 · 하니스 대조 스크립트와 출력 `robots_and_harness.out.txt`).

### 18.26 dev 기준 1F 확인 주행과 오른쪽 위 계단의 멈칫거림 (2026-12-24 저녁 주행, 2026-12-28 분석)

사용자 요청 둘. ① 세 저장소를 정리해 dev 에 올린 뒤 dev 만으로 1F 가 도는지 확인(12-24). ② 그 주행에서 보인 "1초 이상 멈춤"과
"제어기 계산 실패" 경고의 원인, 그리고 코드에 남은 실험용 스위치 정리(12-28). 새 주행은 12-24 의 1회(dev1)뿐이고, 12-28 은
기록을 다시 읽은 것이다.

**dev1 주행**

- 세 저장소의 `dev`(elevation `602598a`, navi_nav2 `1e869c0`, NAVI `f486d0c`)를 따로 받아 빌드하고 로봇 쪽 값으로 달렸다
  (`--robot-defaults`, 목표는 18.21 의 7개). 7개 모두 도착, 464.8 s, 137.2 m. rm1 은 466.2 s, rb1 은 441.4 s 였다(18.24).
- 복구 동작 0회, 낙하 없음. 로그 횟수(rm1 / rb1 / dev1): 제어기 계산 실패 0 / 2 / 9, 계획 실패 0 / 3 / 0, 정지 구역 14 / 5 / 13.

**지운 것 (navi_nav2, 12-28)**

- `level_route.side_walls_only`: 18.16 ~ 18.18 의 실험용 값이다. 켜면 계획기가 flight 옆면 벽만 쓰고 대기점 · 직선 ·
  `blocked_flight` · `wall_cross` 를 돌지 않았다. 기본이 꺼짐이고 어느 설정 파일에도 없어 NAVI 튜닝 문서의 스위치 표에도 없었다.
  파라미터와 시험 2개를 지웠다. 18.16 ~ 18.18 의 기록은 그대로 둔다(그때의 코드에 대한 기록이다).
- `nav2_mppi_controller` 의 제어 틱 계측 로그(5초마다 `timing(n=…)`). 넣을 때 "원인 확인 후 제거 예정"이라고 적은 임시 계측이다.
- 지운 뒤 두 패키지를 빌드해 gtest 140건이 통과했다(계획기 9건 포함). 시뮬은 다시 돌리지 않았다.
- NAVI 튜닝 문서 3장에 "프로필에 줄이 없는 스위치" 표를 더했다(elevation 런치 인자 · 노드 값, Nav2 `footprint_guard` 등 18개).

**멈춤: 어디서 얼마나** (시뮬 참값이 0.05 m · 3° 안에 1 s 이상 머문 구간, 목표에 도착해 선 것 제외)

| 주행 | 횟수 | 합 | 자리 |
|---|---|---|---|
| rm1 | 5 | 5.8 s | ⑤ 3회, ⑦ 2회 |
| rb1 | 7 | 8.4 s | ⑤ 6회, ⑦ 1회 |
| dev1 | 9 | 12.5 s | ⑤ 7회, ⑦ 2회 |

- 모두 오른쪽 위 계단 g2 를 내려가는 목표(⑤ ⑦)이고, rb1 의 1회((17.44, 18.28), g1 입구)를 뺀 20회가 g2 위 base_link
  x 16.6 ~ 17.1, y 19.0 ~ 19.3 이다. 다른 자리의 멈춤은 없다.
- dev1 의 9회를 최종 `/cmd_vel` 로 나누면 3회는 앞 · 뒤 명령이 번갈아 나온 것이고, 6회는 ±0.20 m/s 명령이 1.2 ~ 1.9 s 이어지는데
  몸이 5 cm 도 움직이지 않은 것이다. 뒤의 6회에서 시뮬 보행 정책이 왜 따라가지 않았는지는 기록으로 알 수 없다.
- 같은 자리의 멈칫거림은 18.20 에 이미 있다(21.0 s · 30.0 s, "게이트 경로가 왜 만들어지지 않았는지는 확인하지 않았다").
  dev 에서 새로 생긴 것이 아니다. 주행마다 1회씩이라 dev1 이 더 나쁘다는 근거도 아니다.

**원인: 위층에서 보면 g2 의 차로 줄이 막힌 것으로 읽힌다**

1. 로봇이 위층에 있으면 g2 동쪽의 구조물이 flight 위 장애물로 표시된다: 전역 격자의 lethal 71 ~ 107칸, x 17.98 ~ 18.33,
   y 19.13 ~ 19.78. g2 의 차로 줄(x 17.70 ~ 17.78)에서 0.22 ~ 0.27 m 옆이다. 세 주행 모두 같은 자리이고 ⑤ 를 보낼 무렵에
   처음 보인다(2.5 s 간격의 전역 costmap 기록에서 rm1 t 0.4, rb1 t 2.2, dev1 t −0.4 s). 17.36 ① ③ 의 구조물이다(위에서는
   센서보다 낮아 남고, 아래에서는 걸러진다).
2. 그 표시의 팽창으로 차로 줄 위 (17.77, 19.82) 칸의 전역 costmap 값이 99(내접)가 된다. 계획기의 직선 검사는 flight 위
   가운데 칸이 내접 미만이어야 통과하므로 g2 는 "막힘"이고, 게이트 경로가 만들어지지 않는다. 기록된 costmap 으로 검사를 다시
   계산한 결과다(계획기의 DEBUG 로그는 남지 않았다). 상태 토픽은 ⑤ 의 0 ~ 46 s 내내 `fallback` 이고 로그에
   "obstacle on flight g2,g5: … plan kept" 이 있다.
3. 아래에서 올라올 때(dev1 ⑥ t 5.3 ~ 21.9 s)는 그 표시가 없고 같은 검사가 통과해 `g0:up,g1:up,g2:up` 이 만들어진다. 위에
   올라서면(t 24.3 s ~) 표시가 다시 생긴다.
4. 게이트 경로가 없으면 보통 경로(NavFn)다. 통로에서 비스듬히 들어와 g2 에 x 16.75 쯤으로, 차로 줄보다 0.95 m 서쪽으로
   올라선다.
5. 아래 계단 g1 은 x 16.82 의 동쪽에만 있고 그 옆 벽이 x 17.1 까지 lethal 이다. 그대로 내려가면 막히므로 계단 위에서 동쪽으로
   옮겨야 한다. g2 위에서 옆으로 간 거리가 dev1 0.94 ~ 0.97, rm1 1.19 ~ 1.23, rb1 1.07 ~ 1.27 m 다.
6. flight 위에서는 몸 방향을 계단 축에 맞추고(`LaneAlignCritic`) 속도 제한이 0.25 ~ 0.30 m/s, 명령 하한이 0.2 m/s 다.
   기록된 명령은 앞 · 뒤옆 명령이 번갈아 나오는 꼴이고 dev1 ⑤ 는 x 16.75 → 16.97 에 22 s 가 걸렸다. 이 셋이 그 꼴을 만든다는
   것은 기록과 맞는 추정이고 하나씩 꺼서 확인하지는 않았다.

**경고: 9줄이 한 번의 2.4 s**

- dev1 의 "Optimizer fail to compute path" 9줄은 ⑤ 의 t 45.6 ~ 47.5 s 한 구간이다. g2 발치에서 g1 로 넘어가는 자리이고 자세는
  (17.36, 18.89) → (17.45, 18.57) 로 움직이고 있었다. 줄마다 "all 2000 trajectories collide … first collision at step 0" 이
  앞선다. 스스로 풀렸고 복구 동작은 없었다.
- 로봇은 그때도 차로 줄보다 0.25 ~ 0.3 m 서쪽이었다. 제어기가 보는 몸은 앞 연장 0.25 m 와 패딩 0.03 m 를 더한 것(앞 0.82 m,
  반폭 0.31 m)이고, 그 앞 오른쪽 모서리가 g1 입구의 벽 띠에 닿았다. 기록된 로컬 격자(0.57 s 간격)로 다시 계산하면
  t 41.4 ~ 42.5 s 에 (16.77, 18.26) 근처 1 ~ 4칸, t 46.8 s 에 (17.07, 17.89) 1칸이 닿는다. t 45.2 ~ 46.3 s 의 격자에서는 가장
  가까운 lethal 칸이 0.08 ~ 0.21 m 떨어져 있어 첫 줄의 순간은 그대로 재현되지 않았다.
- 탈출 규칙에서는 첫 자세가 허용 깊이보다 깊거나 닿은 칸이 `escape_max_cells` 를 넘으면 모든 궤적이 충돌이다. 어느 쪽이었는지는
  로그로 알 수 없다.
- 경고의 "speed (0.00, 0.00, 0.00)" 은 로봇이 섰다는 뜻이 아니다. NAVI `navi_indoor` 의 `/odom_2d` 는 자세만 채우고 속도를
  채우지 않는다(`laserMapping.cpp` `publish_odometry_2d`). 목표 검사와 속도 평활기가 측정 속도를 쓰지 않는 설정이라 주행에 주는
  영향은 작다. 원인과는 무관하다.

**하지 않은 것, 확인하지 못한 것**

- 고치지 않았다. 차로 줄이 옆의 표시로 막혔을 때 차로 폭 안에서 줄을 옮겨 보는 방법이 있으나 설계 결정이 필요하고 시험한 적이
  없다. 등록된 차로 폭을 줄이는 것은 줄의 자리를 바꾸지 않으므로 답이 아니다.
- 구조물 표시 자체(17.36 의 높이 걸러내기)는 손대지 않았다. `ceiling_clear` 1.5 m 는 이 표시를 지우지 못한다.
- 주행은 구성마다 1회다. 멈춤 횟수의 차이(5 / 7 / 9)가 구성의 차이인지 주행마다의 흔들림인지 가를 수 없다.
- 실기 기록은 없다.

분석 자료: `~/data/guard_envs/onef_dev_20261224/analysis_20261228/`(`stops.py` · `lane_cost.py` · `fp_scan.py` · `timeline.py` ·
`gridview.py` 와 세 주행의 출력). 주행 기록은 `~/data/ds1027_1f_isaac/out/nav_live_20261224_181452`(dev1).

### 18.27 실제 bag 으로 본 오른쪽 위 계단, 그리고 스위치 정리 (2026-12-28)

**물음.** 18.26 의 원인(위층에서 보면 오른쪽 위 계단 g2 동쪽 구조물이 flight 위 장애물로 표시된다)이 실제 점군에서도 나오는가.

**한 일.** 실제 1F bag(2026-10-27, 334 s, 지도 `cur1217d` 를 만든 그 bag)을 localization + elevation + Nav2 로 1회 재생했다.
지형 값은 로봇 프로필과 같게 주었다(`drop_guard` · `stairs_obstacle` · `speed_limit` · `body_wall` · `body_filter` 켬,
`flight_skirt` 0.6, `ceiling_clear` 1.5, 잊는 시간 30 s, `body_margin_grid` 0.30). Nav2 전역 지도 설정은 dev1 시뮬 주행과
같다(팽창 1.0 m, 발자국 0.6 × 0.5 m, `blocked_flight: stop`). 아무것도 주행시키지 않았다. bag 의 로봇은 사람이 몰았고, 계획기는
10초마다 20초 뒤 자리로 경로만 계산했다.

**결과. 실제 bag 에서는 그 표시가 나오지 않았다.**

| bag 시각 | 로봇 | g2 위 장애물 표시 | 차로 줄의 최고 비용 | 계획기 |
|---|---|---|---|---|
| 105 ~ 120 s | 아래에서 g0 · g1 · g2 를 오름 | 없음 | 28 | `g0:up,g1:up,g2:up` |
| 120 ~ 132 s | 위층에 올라 계단 꼭대기에서 3 ~ 4 m | 없음 | 7 | (g2 를 지나는 목표 없음) |
| 133 ~ 168 s | 위층 복도를 서쪽으로 걸어 멀어짐 | **203 → 589칸**, x 16.63 ~ 18.28, y 18.83 ~ 20.08 | 100 | (g2 를 지나는 목표 없음) |
| 278 ~ 298 s | 위층 복도로 돌아와 g2 로 다가감 | 없음 | 28 | `g2:down` |
| 300 ~ 324 s | g2 · g1 · g0 를 내려감 | 없음 | 7 | `g1:down,g0:down` |

- 시뮬에서 표시가 생긴 자리(x 17.98 ~ 18.33, y 19.13 ~ 19.78)는 위층에서 다가가는 278 ~ 298 s 에 비어 있었고, 계획기는 g2 의
  게이트 경로를 만들었다. 18.26 의 2 ~ 4 단계(팽창이 차로 줄에 닿음 → `flight_blocked` → 게이트 없는 경로)는 일어나지 않았다.
- 133 ~ 168 s 의 표시는 구조물이 아니라 **로봇을 따라 계단을 올라온 사람**이다. bag 의 점군을 기록된 자세로 놓아 보면
  129.4 ~ 134.4 s 에 계단면보다 0.6 ~ 1.9 m 높은 점이 y 18.9 → 20.0 으로(0.25 m/s 쯤) 올라가고, 134.9 s 부터는 없다.
  표시는 사람이 지나간 뒤 약 32 s 남았다가 사라졌다(로봇이 멀어져 그 칸을 다시 보지 못했고, 잊는 시간이 30 s 다).
  등록 flight 위 장애물 규칙(17.27)이 뜻대로 돈 것이다.
- 124.9 ~ 125.9 s 에 계단 꼭대기 동쪽 끝 (18.2, 20.04) 에 계단면보다 0.7 ~ 0.8 m 높은 점이 한 번에 1 ~ 2개 찍혔다. 표시로
  이어지지 않았다. 시뮬의 구조물과 같은 것인지는 모른다.

**뜻.** 18.26 의 멈칫거림은 지금으로서는 시뮬 건물 모형에서만 확인된 현상이다. 실기에서 같은 일이 난다는 근거는 이 재생에 없다.

**하지 않은 것, 확인하지 못한 것**

- 재생은 1회다. 실기 주행이 아니다(Nav2 가 로봇을 몰지 않았다).
- 시뮬에서 표시되는 구조물이 실제 건물의 무엇에 해당하는지, 실제 라이다에는 왜 덜 잡히는지는 보지 않았다.
- 점군을 놓을 때 자세의 기울기(roll · pitch)는 기록에 없어 쓰지 않았다. 5 m 거리의 높이는 0.1 m 단위까지만 믿을 수 있다.
  사람의 판정(1.4 ~ 1.9 m 높이, 위로 움직임)에는 충분하다.
- 재생 중 낙차 가드의 입력 지연 안전 동작("terrain map stamp 1.0 s old")이 17번 났다. 재생 하니스에서 알려진 현상이고
  전역 격자에 한 장(287 s)씩 넓은 lethal 로 보인다. 위 표의 판정에서는 뺐다.
- 첫 재생은 무효였다. 하니스가 bag 시작 25 s 뒤에 초기 위치 (0, 0) 을 주었는데 그때 로봇은 (0.2, −8) 에 있었고, 위치
  추정이 5 s 만에 발산했다. `nav_bag.sh --init_paused`(멈춘 채 초기 위치부터 주고 재생)로 다시 돌렸고, 지도를 만들 때의
  경로와 0.1 m 안으로 맞았다(발산 0회).

**스위치 정리.** 같은 날, 다른 값을 쓰는 곳이 없는 스위치를 지웠다. elevation 10개(`body_prior` · `global_merge` ·
`stairs_record` 런치 인자와 노드 파라미터 `watch` · `save_on_shutdown` 둘 · `merge_map` · `run_fit` · `enabled` ·
`defer_on_stairs`), navi_nav2 1개(`LaneAlignCritic.footprint_guard`). 켠 쪽 동작만 남겼다. 남긴 8개와 이유는 NAVI
`navi_lidar/docs/haechi_terrain_tuning.md` 3장. 지운 뒤 확인: elevation 파이썬 시험 257개 통과(1개 건너뜀),
`nav2_mppi_controller` gtest 69개 통과(`critics_tests` 29 · `lane_align_test` 12 · `footprint_guard_test` 6 · `escape_test` 22),
navi_lidar 시험 108개 통과, 위 bag 재생(2차)이 지운 뒤의 런치로 떴다.

분석 자료: `~/data/guard_envs/onef_dev_20261224/analysis_20261228/`(`bag_check.sh` · `bag_lane.py` · `bag_points_g2.py` 와
`bag_lane_bag2_g2.out` · `bag_points_g2_bag2.out`). 재생 기록은 `~/data/ds1027_1f_isaac/out/nav_bag_20261228_110535`(2차),
`nav_bag_20261228_102848`(1차, 무효).
