# amr_sim_robots — sim 로봇 B (simple), [S7] gz 로봇 A (cad)

- [S6, D5] 주행에 필요한 부분만 프리미티브로 만든 로봇. 숫자는 CAD 로봇 (A) 에서 잰다.
- **숫자는 `spec/simple.yaml` 하나에만 적는다.** gz (`urdf/simple.urdf.xacro`) 와 Isaac (`isaac/simple_usd.py`) 이 같은 파일을 읽는다.
- B 는 CAD 메시·STL·USD 를 쓰지 않는다 (메시 0). CAD 파생 원자료는 PRIV 에만 둔다 (D3). 이 폴더에는 요약 숫자와 출처만.
- 설계: `docs/history/exec_s5b_s6/S6_DESIGN.md` (비공개). 결과: `docs/history/exec_s5b_s6/S6.md` (비공개).
- [S7] gz A (`urdf/cad.urdf.xacro`): 물리값·센서·플러그인 = B (같은 `spec/simple.yaml`, A 에서 잰 값). 다른 것은 base_link visual (CAD scanband 메시) 과 collision (CAD hull 프리즘 + 윗 상자) 뿐.
  CAD 파생 메시는 git 에 없다 — `gz/cad_gz_assets.py` 가 CAD 폴더 (`SIM_CAD_DIR` → SW 배포 사본 → PRIV) 에서 런타임에 git 밖 캐시로 만든다. CAD 가 없으면 멈춘다.
  설계·정적 검사: `docs/history/exec_s7_s8/S7_DESIGN.md` (비공개).

## 파일

| 파일 | 하는 일 | 어디서 |
|---|---|---|
| `tools/measure_cad_ref.py` | A 값 측정 (질량·관성·바퀴·캐스터·drive·솔버·라이다 자세·스캔면 단면·슬롯·footprint). CAD 파일은 읽기만. 출력 `PRIV/history/measure_layout/s6/measure/<태그>/` (SR 안이면 거부, 폴더가 있으면 거부) | 컨테이너 (`source isaac/tools/pxr_env.sh; $PXR_PY ...` 면 바퀴 visual 폭도) 또는 호스트 `python3 -I` |
| `spec/simple.yaml` | B 의 모든 숫자 (값마다 출처 주석). `measure_ref` = 측정 JSON 경로·sha256 | — |
| `urdf/simple.urdf.xacro` | gz 로봇 (메시 0). [O45 12-07] 인자 `body_half` (빈값 = spec 상자 ±0.315, 값이면 접촉 상자 x·y = ±값 — scanband 그대로). `xacro.load_yaml(spec_file)`. 센서·플러그인 블록·링크·관절 이름 = legacy (허용 차이 wheel_separation·wheel_radius) | `xacro` (컨테이너) |
| `tools/check_spec.py` | spec 정적 검사 (설계 1.4절 7 항목 + 측정 대조, `--urdf/--legacy-urdf` 면 펼친 URDF 도). PASS/FAIL/SKIP 줄, rc 0 = FAIL 0. CAD 없으면 측정 대조만 SKIP | 호스트 `python3 -I` (numpy·yaml) |
| `isaac/simple_usd.py` | spec → USD 프리미티브 (pxr 만). prim 이름·관절·drive·솔버·질량 = A. `run_fleet.py --robot-model simple` 이 import (SW 스냅샷에서). Kit python 에 yaml 이 없어 그때는 `/usr/bin/python3 -I` 로 JSON 변환만 | Kit (run_fleet) |
| `tools/build_simple_usd.py` | 점검: B usda 를 만들고 A fixed usda 와 물리 속성 대조 (같은 prim 17 개 PASS, scanband 만 예상 차이) | 컨테이너 pxr_env |
| `tools/launch_desc_check.py` | launch 파일의 RSP robot_description 을 판 없이 펼쳐 sha256 (기본값 불변 확인) | 컨테이너 env.sh |
| `tools/rsp_tf_check.py` | [S8] TF 계약 프레임 대조: 펼친 URDF·`/tf_static` echo·`run_fleet.py` (LIDARS·IMU) 중 둘 이상을 받아 base_footprint 기준 base_link·라이다 둘·imu_link 자세 차 ≤ 1e-6. 그 밖 프레임은 "한쪽에만" INFO. `--selftest`. `SIM_RSP=v5` 판이 기동 전에 부른다 | 호스트 `python3 -I` 또는 컨테이너 |
| `tools/launch_walk.py` | [S8] launch 파일을 프로세스 없이 따라가 조건이 참인 Node 마다 한 줄 (이름·output·인자·파라미터, 긴 값은 sha). include·GroupAction·OpaqueFunction 을 따른다 (Timer·이벤트는 아님). base 트리와 새 트리의 줄을 diff 해서 기본값 불변을 본다 | 컨테이너 ROS env |
| `tools/rsp_static_check.sh` | [S8] RSP 모드 정적 검사 한 번에: base 트리 (commit 또는 폴더) 대 이 트리 launch_walk diff (기본값 불변), rsp:=sim = 기본, v5 Node·gz create -string, rsp_tf_check, launch_multi.sh SIM_RSP 블록 stub 시험. 출력 `<out>/SUMMARY` (저장소 안·이미 있는 out 은 거부) | 컨테이너 (호스트 worktree 는 git 이 안 되므로 base 는 폴더로) |
| `tools/drive_test.py` | 구동 시험 (cmd_vel 직접, Nav2 없음): 정지 20 s, 제자리 회전 ±0.5/1/2 rad/s, 직진 0.5/1.0, 급감속 1.0→0. 참값·odom 비 JSON+CSV. 도메인 190–199 만 | 컨테이너 ros_env.sh |
| `tools/gz_tool_world.sh` | 시험용 gz 빈 월드 + 로봇 N 대 (판 아님, 표식 없음, 도메인 190·191+i, `GZ_PARTITION=s6tool_<pid>`). `stop` 은 자기 프로세스 그룹만 | 컨테이너 |
| `tools/gz_tool_test.sh`, `tools/isaac_tool_test.sh` | 시험 하나: 월드 → `verify_fleet.py` (자기 hit·단면·짧은 구동) → [drive_test] → 정리. 출력 `PRIV/history/measure_layout/s6/tests/<태그>/` (`S6_TEST_ROOT`) | 컨테이너 |
| `gz/cad_gz_assets.py` | [S7] gz A 의 CAD 파생 메시 (scanband skin·band, hull 프리즘 STL + `cad_gz.yaml`) 를 캐시 `<캐시>/<key>/` 로. `ensure`·`resolve` (안 씀)·`verify`·`--selftest`. spec 물리값을 fixed usda 와 다시 대조. 캐시가 git 안이면 거부. launch (`robot_model:=cad`) 와 `launch_multi.sh` 가 부른다 | 컨테이너 `python3 -I` (numpy·yaml) |
| `urdf/cad.urdf.xacro` | [S7] gz A. 인자 `cad_gz_dir` (필수), `cad_collision` hull\|box, `cad_scanband` skin\|band. [O45 12-07] `body_half` (빈값 = 예전; 0.30–0.34 면 hull x·y × 값/0.315, box 는 ±값) | `xacro` (컨테이너) |
| `tools/check_cad_urdf.py` | [S7] 펼친 A·B URDF 대조 (base_link 몸체 밖 글자 그대로), 메시 출처·sha, visibility 0, 스캔면 접촉체 0, `--section` 단면·자기 몸 가시각 | 컨테이너 `python3 -I` |
| `tools/robot_b_geom.py` | 단면 기하 (CAD 삼각형 → 선분, spec → 상자·원, r(θ), 자기 몸 가시각, 프로파일 대조) | 위 도구들이 import |

## 시험 (11-19, 판 아님 — 한 번에 하나)

```bash
R="1:0:0:0 2:1.6:0:90 3:0:2.0:45 4:-2.5:-0.5:135"; T=/isaac-sim/volume/work/v2_ws/src/amr-gz-sim-example/amr_sim_robots/tools
docker exec -u isaac-sim isaac-sim-620 bash $T/isaac_tool_test.sh <태그> simple 1 "--robot-shape simple --self-hit-range 1.0" 1:0:0:0   # 자기 hit + 구동
docker exec -u isaac-sim isaac-sim-620 bash $T/gz_tool_test.sh <태그> simple 0 "--robot-shape simple --no-drive" $R                    # 단면 (정지 4 대)
```

## 측정 (11-19)

```bash
docker exec -u isaac-sim isaac-sim-620 bash -c 'cd /isaac-sim/volume/work/v2_ws/src/amr-gz-sim-example && source isaac/tools/pxr_env.sh && $PXR_PY amr_sim_robots/tools/measure_cad_ref.py --tag 261119_s6m1'
```
