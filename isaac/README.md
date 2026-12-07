# isaac/ — Isaac Sim 6.2.0 쪽 (gz sim 대체: 월드 + 로봇 + 센서 + 브리지)

gz 하네스에서 `gz sim` + `ros_gz_bridge` + `ros_gz_sim create` 가 하던 일을 **Isaac 프로세스 하나**가 한다.
필드 스택(Nav2 포크, amhs 노드, robot_state_publisher, three_scan_merger, AMCL)은 그대로 ROS 쪽에서 돈다.
계약(토픽/프레임/주기)은 `../probe/contract/sim_contract.yaml`.

## 파일

| 파일 | 내용 |
|---|---|
| `run_fleet.py` | 헤드리스 standalone 시뮬레이터 (아래 사양) |
| `run_fleet.sh` | 실행 래퍼: 시스템 ROS env 제거 → Isaac 내장 jazzy + `rmw_cyclonedds_cpp`(libddsc 0.10.5, 필드와 동일) + 필드 `CYCLONEDDS_URI`, 기본 `ROS_DOMAIN_ID=199` |
| `import_robot.py` | xacro 로 펼친 `urdf/mobile_robot_gz.urdf` → `usd/mobile_robot_gz/mobile_robot_gz.usda` (6.2 URDF importer) |
| `urdf/` | xacro 결과 (하네스와 같은 인자: `gz_prefix:=/r1 lidar_noise:=0.01 lidar_res:=0.01`; gz_prefix 는 gz 토픽 이름만 바꿈) |
| `ament_prefix/` | xacro 가 `mobile_robot_description` 을 찾게 하는 가짜 prefix (src 복사본을 가리키는 심링크, 읽기만) |
| `tools/ros_env.sh` | 컨테이너 안 시스템 ROS(jazzy) + cyclone(추출 deb) + 필드 DDS xml. 검증 클라이언트용 |
| `tools/verify_fleet.py` | 계약 검증 클라이언트 (도메인마다 rclpy Context): 주기·프레임·스캔 형상, 벽 레이캐스트 대조, 주행, odom↔truth |
| `tools/run_verify.sh N [TAG]` | Isaac 기동 → verify → 구독 유지(HOLD_SEC) → 무구독(IDLE_SEC) → 종료, `/proc/<pid>/stat` 10 s CPU 기록 |
| `tools/box_test.sh` | relay 의 `box_req_*.json` → 상자 추가/제거 + `poses.log` 확인 |
| `tools/ablate.sh`, `tools/thread_scan.sh`, `tools/grid_poses.py` | CPU 분해/스레드 수 스캔 (구독자 없음) |
| `tools/scan_dump.py`, `tools/dump_usd.py` | 스캔 저장·비교, USD 구조 덤프 |
| `logs/` | 결과 (`verify_n1.*`, `verify_n3.*`, `verify_n2_facing.*`, `tscan_*`, `ablate_*`, `boxtest/`; 개발 중 중간본은 `logs/dev/`). CAD 모드: `logs/cad/`, `verify_{cad,drive,drive1,cpu}_*` |
| `assets/robot_cad/` | **CAD 로봇** (생성물): `amr_cad_fleet_{fixed,passive}.usda`, 스캔 밴드 `scanband_gz*.usda`, `build_report.json`, `scanband_report.json` |
| `tools/extract_scanband.py`, `tools/build_cad_fleet_robot.py`, `tools/pxr_env.sh` | CAD 생성기 (Kit 없이 Isaac 의 pxr/warp 로) |
| `tools/probe_selfhit.py` | PhysX lidar 프로브 (min range·양면·kinematic·SDF) |
| `tools/cad_drive_matrix.sh`, `tools/cad_cpu_matrix.sh`, `tools/verify_summary.py`, `tools/stage_diff.py` | CAD 대 레거시 비교 판 묶음, 요약, stage 회귀 비교 |
| `worlds/empty.sdf`, `worlds/filtertest.sdf` | 시험 월드 (빈 바닥, 띠 높이 상자) |
| `assets/sensors/` | **RTX 라이다 프로파일** nanoScan3 SOLID_STATE: `nanoScan3_front/back.usda`(prev_sim 그대로), `nanoScan3_a541.usda`(스캔 A) |
| `tools/gen_lidar_profiles.py` | 프로파일 생성기 (prev_sim 사본·수정, `--check` 로 재현 확인) |
| `tools/rtx_self_occlusion.py` | RTX 자기 가림 오프라인 검사 (CAD visual gz/hires 에 실제 빔 방위) |
| `tools/rtx_try.sh`, `tools/scan_stats.py` | RTX 단일 시험 판 (Kit 기동 → 스캔 통계 → 종료), LaserScan 내용 통계 |
| `tools/rtx_verify_matrix.sh`, `tools/rtx_regress.sh` | RTX 검증 판 묶음 (face3, n1–n3, n1b–n3b), run_fleet 수정 전후 stage 회귀 |

## 실행 (컨테이너 안, isaac-sim)

```bash
docker exec -it -u isaac-sim isaac-sim-620 bash
cd /isaac-sim/volume/work/sim_ws/isaac   # [정리 11-18] SW 배포본 (sync_src.sh 의 isaac 부분)
# 하네스 플랜처럼: MID:X:Y:YAW_deg (gz/world 좌표, grid34 는 map 과 같음). 도메인 = --domain-base + 순번
./run_fleet.sh --robot 1:-15.5:0.4:180 --robot 2:-14.4:4.4:180 --robot 3:-18.4:-3.4:-90 --domain-base 150
# 또는 gen_robot_cfg.py 의 robots.json 을 그대로 (x,y = gz 스폰 좌표, yaw = 도, domain 사용)
./run_fleet.sh --robots-json <run>/robots.json --pose-log <run>/poses.log --box-dir <run>
# 종료: Ctrl-C 또는 kill -INT/-TERM <pid>  (pid 는 로그의 "[fleet] lidar ... pid N")
```

주요 옵션: `--robot-model gz|cad`, `--scan a|b|b120`, `--odom truth|wheel`, `--lidar physx|rtx` (아래 "로봇·스캔 모드", "RTX 라이다 모드"), `--duration S`(0=무한), `--stats-out x.json`, `--pose-jsonl`, `--cmd-topic cmd_vel_plc`(SIM_SAFETY_PLC=emu),
`--imu-hz 0`, `--no-joint-states`, `--no-model-pose`, `--threads 4`, `--skirt inner|full|none`, `--wheel-collider sphere|cylinder`,
`--world-sdf`(기본 net_grid34.sdf, 읽기 전용 원본), `--map-offset`.
10 s 마다 `[fleet] RTF {...}` (RTF, fps, 프로세스 CPU %(1코어=100)) 출력.

## 로봇·스캔 모드 (2026-11-05 추가, 자세한 것은 `../docs/CAD_MODE.md` (비공개))

인자를 주지 않으면 **이전과 같은 stage** 가 만들어진다(`tools/stage_diff.py logs/cad/regress/gz_before.usda gz_final.usda`: 128 prim, 차이 0).

| 인자 | 기본 | 다른 값 |
|---|---|---|
| `--robot-model` | `gz` (아래 사양) | `cad`: 실물 CAD 로봇 (`assets/robot_cad/amr_cad_fleet_fixed.usda`, 223.96 kg, 바퀴 r 0.0675 간격 0.526, 캐스터 r 0.0375). 다른 로봇의 PhysX lidar 는 z 0.10–0.30 의 **CAD 삼각형 그대로**를 본다(접촉에서는 제외된 SDF 메시). skirt 없음 |
| `--scan` | `a` (541 빔 ±2.31, 12.5 Hz) | `b`: 앞 1551 ±2.30 / 뒤 1571 ±2.33, 30 Hz (100 Hz 물리라 30/30/40 ms). `b120`: 같고 물리 120 Hz (33.3 ms 고정, /clock 120, imu 60 Hz) |
| `--cad-rockers` | `fixed` | `passive` (±2° 관절, 지금 불안정 — 쓰지 말 것. [12-07] 하네스 판에서 명령 0 에도 30 s 에 0.27 m·−6.5° 밀림 확인, OPEN_ITEMS O47) |
| `--cad-visual` | `none` | `gz`, `hires` (CAD visual LOD; PhysX lidar 와 무관, 3 대에 CPU +50) |
| `--cad-scanband` | `sdf` | `follower` (kinematic 강체, CPU +14), `none` |
| `--odom` | `truth` | `wheel` (바퀴 관절 **각도 변화** 적분, ±π 접기 — [O48 12-07] 예전 속도 적분은 정지 중 30 s 에 5 cm 흘렀다. 지금 회전 비 1.001–1.009·직진 1.000, 판 위치추정 오차 6–9 mm) |
| `--body-half` | (없음 = 자산값 ±0.315) | [O45 12-07] 0.30–0.34: cad hull_lower/upper x·y × 값/0.315, simple 접촉 상자 ±값 (scanband 그대로; gz 모델은 거부). 하네스 `SIM_BODY_HALF` |
| `--cmd-topic` | `cmd_vel` | `cmd_vel_plc` (SIM_SAFETY_PLC=emu), `cmd_vel_wd` ([N12 12-07] SIM_CMD_TIMEOUT — amr_sim_bridge cmd_watchdog 출력) |

모델에 따라 바뀌는 기본값: `--wheel-sep` 0.445/0.526, `--caster-r` 0.047/0.0375, `--skirt` inner/none, 바퀴 반경 0.085/0.0675. 명시하면 명시값.
CAD 모드도 토픽·프레임·주기는 아래 표와 같다(`/joint_states` 이름 left/right_wheel_joint; passive 만 bogie 관절 2 개가 더 나옴).

```bash
./run_fleet.sh --robot-model cad --robot 1:-15.5:0.4:180 --domain-base 150
# 검증 (도메인 155+): FLEET_EXTRA="--robot-model cad" VERIFY_EXTRA="--robot-shape cad" DOMAIN_BASE=155 tools/run_verify.sh 3 cad_n3
```

CAD 모드 검증 요약 (2026-11-05):

| 항목 | 레거시 gz | CAD |
|---|---|---|
| 다른 로봇을 맞힌 빔 대 모델 레이캐스트 | skirt 대조 p95 6–9 mm (`verify_n2_facing`) | CAD 단면 대조 **최대 0.2 mm** (4 대 정지, `verify_cad_face4`) |
| 자기 hit (0.10 이후) | 0 | 0 |
| 0.5 m/s, 1.0 rad/s | 0.500, 0.993–0.998 | 0.495–0.508, 0.966–0.996 |
| Isaac CPU 1 대 / 3 대 (구독 중, 1코어=100) | 117.5 / 139.5 | 103.5 / 120.5 (`verify_cpu_*`) |

## RTX 라이다 모드 (`--lidar rtx`, 2026-11-05 [rtx], 자세한 것은 `../docs/CAD_MODE.md` (비공개) 10장)

1–3 대 충실도 시험용 옵션. 기본(physx)은 그대로다(수정 전후 stage 차이 0: gz 128 prim, CAD 162 prim, `logs/rtx/regress/`).

```bash
./run_fleet.sh --robot-model cad --lidar rtx --robot 1:-15.5:0.4:180 --domain-base 160            # 스캔 A 12.5 Hz
./run_fleet.sh --robot-model cad --lidar rtx --scan b --robot 1:-15.5:0.4:180 --domain-base 160   # 스캔 B 30 Hz
tools/rtx_verify_matrix.sh n1 n3        # 검증 (도메인 160–162) → logs/verify_rtx_*
source tools/pxr_env.sh; $PXR_PY tools/rtx_self_occlusion.py   # 자기 가림 오프라인 검사
```

- 로봇마다 OmniLidar 2 개(PhysX 와 같은 장착) → 렌더 프로덕트 → `ROS2RtxLidarHelper(laser_scan)` 를 로봇 그래프의 자기 `ROS2Context`(도메인)에. RTX 는 **CAD visual 메시**를 본다(`--cad-visual` 기본 gz, 띠 없음).
- `--robot-model cad` 만, 3 대까지(`--rtx-max-robots`). `run_fleet.sh` 가 `--lidar rtx` 일 때만 `ulimit -Sn 65536` (3 대에서 fd 942 개).
- 스캔 A: 25 Hz 센서 + helper `frameSkipCount 1` = **12.50 Hz**(80 ms 고정), 541 빔 ±2.31. 스캔 B: **30.00 Hz**(33.3 ms 고정, 물리 100 Hz), 1551/1571.
- 프로파일을 그대로 쓰면 안 되는 4 가지를 실행 때 고침: 발사 시각 펼침(안 하면 빔 1 개만), `minDistBetweenEchosM` 0.01(안 하면 0.40 m 안 무반환), `rayType` GAUSSIAN_BEAM(IDEALIZED 는 2–16 % 무작위 무반환), 헤더 increment span/(N−1)(6.2 helper 는 span/N).
- 반환 없는 빔 = −1.0 (PhysX 는 20.0, gz 는 inf). 모든 빔이 반환 없으면 메시지 자체가 없음(열린 바닥).

| | A 1 대 | A 2 대 | A 3 대 | B 1 대 | B 2 대 | B 3 대 |
|---|---|---|---|---|---|---|
| RTF | 1.0 | 1.0 | 0.93–0.95 | 1.0 | 0.998 | 0.73 |
| Isaac CPU (1코어=100, 구독 중) | 167 | 211 | 245 | 178 | 234 | 225 |
| 벽 대조 p95 / 무반환 | ≤ 5 mm / ≤ 2 | ≤ 6 mm / ≤ 3 | ≤ 9 mm / ≤ 3 (/541) | ≤ 5 mm / ≤ 7 | ≤ 6 mm / ≤ 5 | ≤ 9 mm / ≤ 9 (/1551·1571) |

다른 로봇(CAD 단면 대조): 정지 3 대 p95 1.6–3.8 mm, 주행 뒤 p95 ≤ 3.9 mm. 자기 hit 0. (PhysX CAD 는 1 대 103.5, 3 대 120.5.)

## run_fleet.py 가 만드는 것

- **월드**: gz 월드 SDF 의 box collision 을 그대로 정적 Cube 콜라이더로 (`net_grid34.sdf`: 벽 42 개, 높이 1.0, 두께 0.15),
  바닥 400×400 m. world frame = gz world frame, map = world − map_offset (grid34: 0 0).
- **로봇** `/World/r<MID>`: URDF importer 결과를 reference (variant Physics=physx). 질량 97 kg + 바퀴 1 kg×2 + 캐스터 0.5 kg×4 + 라이다 2 kg×2,
  바퀴 반경 0.085 m, 바퀴 간격(기하) 0.445 m, 몸체 콜리전 0.63×0.63 (z 0.21–0.45).
- **로봇마다 OmniGraph 하나 + 자기 ROS2Context**(`domain_id`, `useDomainIDEnvVar=False`). 이름공간 없음, 모두 절대 토픽:

| 토픽 | 형 | 주기 | 프레임 | 비고 |
|---|---|---|---|---|
| `/clock` | Clock | 100 Hz | – | 도메인마다 같은 sim time |
| `/odom` | Odometry | 30 Hz | odom → base_footprint | 스폰에서 0, twist 는 base 기준. **ground truth** (gz 는 바퀴 적분) |
| `/tf` | TFMessage | 30 Hz | odom → base_footprint 만 | static TF 는 ROS 쪽 robot_state_publisher |
| `/f_scan`, `/b_scan` | LaserScan | 12.5 Hz | front_laser_link / back_laser_link | 541 샘플, −2.31…+2.31 rad, inc 0.0085556, 0.10–20 m |
| `/imu` | Imu | 50 Hz | imu_link | cartographer 경로에서만 사용 |
| `/joint_states` | JointState | 30 Hz | left/right_wheel_joint | RSP 용 |
| `/model/r<MID>/pose` | TFMessage | 30 Hz | corridor_net → r<MID> | truth_localizer / 기록용 |
| `/cmd_vel` (sub) | Twist | – | – | 마지막 명령 유지 (gz 와 동일) |

- **구동**: gz DiffDrive 와 같은 SpeedLimiter 를 파이썬으로 (가속 [−2.1, +0.5] m/s², 각가속 [−7.98, +1.90] rad/s², |v|≤1, |w|≤2; 부호 있는 한계 = gz 의미),
  바퀴 속도 목표를 모든 로봇 한 번의 tensor 호출로 (`set_dof_velocity_targets`).
- **부가 채널**: `--pose-log` = `pose_logger.py` 와 같은 `HH:MM:SS.mmm rN x y yaw_deg` (map 좌표, 2 Hz),
  `--pose-jsonl`, `--box-dir` = `box_helper.py` 대체 (box_req_*.json → 정적 상자 size×size×0.8 @ z 0.4, `<req>.done` 에 ok/fail).
- 물리 100 Hz, 앱 업데이트당 물리 1 스텝, sleep 으로 벽시계에 맞춤 (busy loop 없음), Fabric on.

## gz 와 맞추려고 바꾼 것 (중요)

1. **라이다 = PhysX lidar** (`isaacsim.sensors.physx`, 6.0 부터 deprecated 지만 동작). RTX lidar 는 12.5 Hz 불가·270° 호 불가·5 대부터 RTF<1·20 대에서 crash (probe 참고).
   - PhysX lidar 는 `numCols = floor(fov/res)`, 첫 빔 −fov/2 → `fov = 541·res + ε`, `yaw_offset = +res/2` 로 **541 빔, angle_min/max = ∓2.3100** (gz 와 동일).
   - 장착 roll = π (뒤집힘) 를 그대로 재현. 벽 레이캐스트 대조에서 roll-π 규약 중앙오차 0.000 m, p95 3–10 mm; 반대 규약이면 1–2 m 오차 → 각도 순서 맞음.
   - 노이즈 없음 (gz σ 0.01 m). 강도 배열은 채워짐.
2. **다른 로봇이 스캔에 보이게**: PhysX lidar 는 콜리전만 맞힌다. gz 로봇 콜리전 박스는 z 0.21–0.45 라 스캔 평면(0.19)보다 위 →
   0.43×0.43×0.04 (z 0.175–0.215) "skirt" 콜라이더 추가. 0.63 (gz 시각 박스 크기) 로 하면 자기 라이다가 박스 안에 있어 자기 몸을 맞힌다.
   → **다른 로봇이 gz 보다 변마다 0.1 m 작게 보인다** (`--skirt full` 은 실험용).
3. **바퀴 = 구 콜라이더 r 0.085**: importer 의 원기둥(볼록 근사)은 굴러가며 들썩여 미끄러짐 (0.5 m/s → 0.478, 1.0 rad/s → 0.77, 바퀴 4.5 vs 목표 5.9 rad/s).
   구로 바꾸니 0.497 m/s, 바퀴 각속도 = 목표.
4. **바퀴 간격 0.445 (기하값)**: gz 는 자기 스크럽(~8 %)을 상쇄하려 0.41 을 써서 "명령 w = 실제 w" 가 되게 맞췄다(URDF 주석).
   Isaac 구 바퀴는 스크럽이 없어 0.41 이면 0.92 배로 돈다 → 0.445 로 같은 결과 (1.0 명령 → 0.99–1.02 rad/s).
5. 캐스터 콜리전 r 0.05 → 0.047 (gz 처럼 바닥에 딱 붙이면 캐스터가 하중을 받아 바퀴가 헛돈다), 마찰 결합 "min" (ODE 처럼; 캐스터 μ0, 바퀴 μ1.5, 바닥 μ1).
6. `/physics/collisionApproximateCylinders=True` (False 면 원기둥이 바닥을 뚫음), `setup_simulation` 이 남기는 중력 (0,0,0)/−inf 를 명시 설정.
7. odom 은 ground truth (드리프트 없음). gz odom 은 바퀴 적분이라 약간 드리프트 → AMCL 일은 조금 쉬워진다.

## 검증 결과 (2026-11-05, 호스트 한가함, `tools/run_verify.sh`)

| 항목 | 1 대 (`logs/verify_n1.*`) | 3 대 (`logs/verify_n3.*`, 도메인 150–152) |
|---|---|---|
| 주기 (header stamp 기준) | clock 100.0, odom/tf/js/pose 29.99, scans 12.50, imu 50.0 | 세 도메인 모두 동일 |
| 프레임 | odom→base_footprint 만, scan frame = front/back_laser_link, pose corridor_net→r1 | 동일 |
| 스캔 vs 벽 (roll π) | 중앙 0.000 m, p95 3.4–3.7 mm (스폰), 주행 후 2–3 mm / 7–9 mm | 중앙 ≤0.3 mm, p95 ≤ 1 cm (r3 주행 후 f_scan p95 4 cm) |
| 주행 | 0.5 → 0.497 m/s (−x 방향 = 진행 방향 맞음), 1.0 → 0.992 rad/s | r1 0.5→0.495, r2 0.3→0.299, r3 w0.8→0.790, r2 호(0.2, 0.3)→(0.200, 0.300) — 로봇마다 다른 명령 = 도메인 분리 확인 |
| odom vs truth (스폰 프레임) | ≤ 5 mm, 각 ≤ 0.01 rad | 동일 |
| 정지 | 0.5 m/s 에서 0.09 m, 1 rad/s 에서 0.12–0.14 rad (명령 지연 ~50 ms 포함) | 동일 |
| RTF | 1.000 (10 s 창 0.9998–1.0005) | 1.000 |
| Isaac 프로세스 CPU (1코어=100) | **105 %** (구독 중 105–107, 무구독 103–106) | **127 %** (구독 중 127–130, 무구독 124–127) |

- `logs/verify_n2_facing.*`: r2 를 r1 앞 1.7 m 에 마주 보게 → 두 로봇 스캔 모두 skirt 포함 레이캐스트와 p95 6–9 mm 일치 (서로 보임).
- `logs/boxtest/`: box_req add → f_scan 124 빔 / b_scan 11 빔 변화 (3.3 → 0.56 m), remove → 0 빔 변화. poses.log 형식 OK.
- 메모리 RSS ~5.6 GB (로봇 수에 거의 무관).

## CPU (구독자 없음, `logs/tscan_*`, `logs/ablate_*`)

`limit_cpu_threads` 가 지배적 (놀고 있는 Kit/PhysX 워커가 spin):

| 로봇 수 | 2 스레드 | 4 (기본) | 8 | 16 |
|---|---|---|---|---|
| 1 | 86 % | 105 % | 147 % | 234 % |
| 10 | 140 % | 185 % | 293 % | 493 % |
| 20 | 188 % (RTF 0.9995) | 271 % (0.9988) | 446 % (0.9987) | 752 % (0.958) |

1 대 16 스레드 분해: 전체 232, IMU 끔 233, model pose 끔 233, joint_states 끔 233, 라이다 끔 207, 전부 끔 206 → 센서/퍼블리셔 비용은 작고 대부분 고정비.
4 스레드 기준 **고정 ~95 % + 로봇당 ~9 %(1코어)** ≈ 호스트(20코어) 4.8 % + 0.45 %/대. (gz: 고정 ~0.2 % + 0.7 %/대.)
실제 Nav2 스택이 구독하면 퍼블리시 비용이 조금 늘 수 있음 (3 대에서 구독 유무 차이 ~+3 %p of one core).

## 남은 차이 / 주의

- 라이다 노이즈 없음, 다른 로봇 0.43 m 로 보임, odom truth, IMU 는 PhysX IMU (정지 시 x 0.14 m/s² = 캐스터 틈으로 0.8° 기울어짐).
- `isaacsim.sensors.physx` 는 deprecated. 6.2 에서는 동작.
- `TF aggregation contributor ... did not submit` 경고는 30 Hz 게이트 때문 (무해).
- CYCLONEDDS_URI 는 원본 `v2_ws/src/amhs/assets/dds/cyclonedds_participant.xml` 을 읽기만 함 (`CYCLONEDDS_URI_FIELD` 로 변경 가능).

## 시험 도구 (판 아님, 12-07)
- `measure/plc/plc_approach.sh <태그> <cad|simple> <v>`: 상자 정면 접근 — safety_plc_emu 의 warning·protective·STO 가 바퀴까지 이어지는지 (O41). 결과 `PRIV/history/o41_plc/`.
- `measure/wd/wd_test.sh <태그> <on|off> [s]` (Isaac), `wd_test_gz.sh` (gz): 명령 끊김 — SIM_CMD_TIMEOUT (cmd_watchdog) 켬/끔 정지 확인 (N12). 결과 `PRIV/history/n12_wd/`.

