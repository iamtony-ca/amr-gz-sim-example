# maps/ — Isaac 판에서 만든 지도 (원본 지도 폴더에는 쓰지 않는다)

| 파일 | 내용 |
|---|---|
| `net_grid34_carto.bag.pbstream` | grid34 cartographer 상태 (pure localization 용, frozen). **지도 좌표 = `net_grid34.yaml` 좌표 = Isaac world** 로 재기준한 것 |
| `net_grid34_carto_render.{pgm,yaml}` | 위 pbstream 을 `cartographer_pbstream_to_ros_map -resolution 0.05` 로 그린 것 (확인용. 하네스 Nav2 지도는 계속 `net_grid34.yaml`) |
| `net_grid34_carto_T.json` | 재기준 변환 T (매핑 프레임 C=carto_map → 지도 M). `fit_frame.py` 결과 |
| `net_grid34_carto_VALIDATION.json`, `net_grid34_carto_overlay.png` | `compare_map.py`: 렌더 대 `net_grid34.pgm` (검정 = 기준 벽, 초록 = 겹침, 빨강 = 렌더만) |
| `net_grid34_carto_fixA.bag.pbstream` | **[11-24] 고친 사본 A (새 carto 계획 기본, gen_plan `#env SIM_CARTO_PBSTREAM=@WS@/maps/…fixA`).** 위 pbstream 의 PoseGraph 덩이만 고침: 서브맵 17 개 global pose 를 매핑 참값에 맞춘 2D 강체 C_s, node global = 참값. 나머지 850 덩이 바이트 같음. 아래 '고친 사본 A' |
| `net_grid34_carto_fixA_render.{pgm,yaml}`, `net_grid34_carto_fixA_VALIDATION.json`, `net_grid34_carto_fixA_corr.json` | A 렌더 (0.05), 렌더 대 `net_grid34.pgm` 비교, 서브맵별 C_s·소속 |
| `SHA256SUMS` | 위 파일들 |

## 만든 방법 (2026-11-05, 판 폴더 `carto/runs/map_v2/`, 절차 `carto/RECIPE.md` (비공개))

- 시뮬레이터: Isaac Sim 6.2.0, `isaac/run_fleet.py` 기본값 = **레거시 gz-URDF 로봇** (바퀴 r 0.085, 라이다 2개 PhysX 12.5 Hz × 541, ±2.31 rad,
  0.10–20 m, 노이즈 없음), 물리 100 Hz, 월드 `net_grid34.sdf` (gz 하네스와 같은 SDF 를 읽기만). 스폰 (−15.5, 0.0, 180°), 도메인 172.
- cartographer: 이 워크스페이스에서 빌드한 현장 포크 (`src/amhs/software/cartographer`), 설정은 gz 하네스
  `mobile_robot_gz_sim/configs/cartographer_sim_mapping.lua` (= 현장 `mobile_robot_bringup/config/cartographer_mapping.lua` +
  sim 4줄: `map_frame carto_map`, `published_frame odom`, `provide_odom_frame false`, `publish_to_tf false`). 리맵 scan_1=f_scan, scan_2=b_scan,
  `/odom` (Isaac 참값), `/imu` (PhysX IMU 50 Hz). 스캔은 `harness/isaac_scan_restamp.py` 로 stamp 를 첫 광선 시각으로 옮긴 것 (이유는 그 파일 머리말).
- 주행: Nav2·AMCL 없이 `carto/truth_route_driver.py` (Isaac 참값으로 통로 중심선 추종, 0.4 m/s, 제자리 회전 0.6 rad/s),
  grid34 의 17 개 통로 변을 모두 지나는 고리 107 m / 6 분. gz 하네스 (depot) 는 AMCL+Nav2 로 주행했다 — 이 점이 다르다.
- `/finish_trajectory` → `/write_state` (include_unfinished_submaps false) → `raw/grid34_raw.bag.pbstream`
  (sha256 a57d7d4b…, 노드 830, 서브맵 17).
- 재기준: 매핑 중 `/tracked_pose` (C) 와 참값 (M) 3003 쌍의 2D 강체 맞춤 → T = (−15.4683, −0.0408, −179.983°), 잔차 중앙 2.1 cm (온라인 자세의 흔들림).
  현장 포크의 `LoadMultiStates` (lua `use_multi_trajectories = true`, `STATE_POSES`) 로 T 를 곱해 올린 뒤 `/write_state` 로 다시 씀
  (`carto/reframe_pbstream.sh`). 노드·서브맵 수 그대로, odometry_data 만 빠짐 (frozen 상태에 실리지 않음 — localization 에는 안 쓰임).
- 검증
  - 렌더 대 `net_grid34.pgm`: 렌더 벽 셀 100 % 가 기준 벽 ±1 셀 안 (`precision_1cell` 1.0), 최적 보정 T_corr 은 렌더 격자 위상과 같음
    (위상 빼면 −0.010 / +0.002 셀) → 남은 어긋남 < 반 셀 (2.5 cm).
    [reconcile 11-06] 반대 방향은 `recall_1cell` 0.627 이다 (`net_grid34_carto_VALIDATION.json`; 렌더 점유 셀 3,388 대 기준 7,812).
    즉 "렌더 벽은 모두 맞는 자리에 있다" 이지 "기준 벽을 모두 덮는다" 는 아니다 (빠진 37 % 가 어디인지는 따로 보지 않았다).
  - Nav2 없는 localization 판 (`carto/runs/smoke_b2`, init pose = 스폰, 전 통로 334 s): 참값 대비 오차 중앙 2.6 cm, 평균 편향 (0.5, −5.3) mm,
    yaw p95 0.22°. 반복 격자에서 오매칭 점프 2 회 (아래 RECIPE 의 한계).
  - 하네스 판 결과는 `carto/RECIPE.md` (비공개) 와 `harness/README.md` (비공개).
- 이전 판 `carto/runs/map_v1` 은 스캔 stamp 보정 없이 만든 것 (쓰지 않음, 기록만).

## 고친 사본 A (2026-11-24, `docs/history/exec_dflt2/F29_FIX.md` (비공개) 11장)

- 왜: 위 지도는 재기준 T 가 강체 하나라 자리마다 다른 어긋남이 남아 있었다 (면 대 SDF −2.1…+1.6 cm, 옛 서브맵 10 은 x +10.6 cm — 매핑 때 반복 격자 loop-closure 오매칭).
  sim 위치추정이 두 TF 모드 모두 r2 H1W 에서 along +2.3 cm 쯤 치우쳤다 (PRIV `dflt2h/ana/mapchk/`).
- 만든 법: `isaac/carto/pbs_fix.py` (입력: 위 pbstream, 매핑 판 `raw/grid34_raw.bag.pbstream` 의 INTRA_SUBMAP 소속, `pairs.jsonl` 참값 —
  매핑 판 폴더는 PRIV `history/ifw/carto/runs/map_v2/`). 서브맵 k = node 45k…45k+89. C_s 는 서브맵 내용이 스캔을 놓는 자리 (G_s·S_s⁻¹·L_n) 를 참값에 맞춤.
  gzip level 1 로 옛 덩이 851/851 바이트 재현, 바뀐 덩이는 PoseGraph 하나, 바뀐 바이트는 pose double 뿐.
- 판 0 검증: 면 대 SDF 지역 |dx|,|dy| 대개 ≤ 0.3 cm (V1S dx +0.63), `cartographer_pbstream info`·`pbstream_to_ros_map` rc 0, 독립 검토 두 건 막는 버그 없음 (PRIV `dflt2h/mapfix/`).
- 판: mapA (Isaac CAD n2 carto 15 분, `isf_scale_n2_d2fmapA_cad_a_carto`) — r2 H1W 이동 중앙 along +2.46 → −0.50 cm, |err| p95 r1 2.22 → 1.33·r2 4.16 → 2.22, 점프 0.
- 옛 `net_grid34_carto.bag.pbstream` 은 그대로 (하네스 기본 = 옛 지도 → 옛 계획 재현). 새 carto 계획은 gen_plan 이 A 를 붙인다.

