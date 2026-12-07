# 새 PC 에서 sim 시험 환경 만들기 (SETUP)

이 문서대로 하면 다른 PC 에서도 이 PC (2026-10) 와 같은 조건으로 sim 시험 (1 대 기동, 다중 로봇 하네스, 큰 지도 시험) 을 돌릴 수 있다.
경로는 어디에도 박혀 있지 않다 — 하네스는 `mobile_robot_gz_sim/scripts/verify/harness/multi/paths.sh` (bash) 와
`mobile_robot_gz_sim/scripts/verify/simpaths.py` (python) 가 저장소 위치와 환경변수로 정한다.

**이 PC 에서 쓰던 것을 git 으로 다른 PC 에 옮기는 경우는 [0 장](#0-다른-pc-로-옮기기-git-clone) 부터.**

빠른 순서: [1 장비](#1-장비와-os) → [2 두 저장소](#2-두-저장소-받기) → [3 패키지](#3-패키지) → [4 빌드](#4-빌드) →
[5 환경변수](#5-환경변수) → [6 점검](#6-점검-check_envsh) → [7 첫 시험](#7-첫-시험-순서) → [8 큰 지도](#8-큰-지도-시험).

---

## 0. 다른 PC 로 옮기기 (git clone)

> 11-05 정리. 다른 PC 에 현장 코드 **amhs** (와 orin_zed) 가 이 PC 와 같게 이미 있고, **이 저장소만 git 으로** 옮겨 10 시간 롱런 (`LONGRUN_10H.md` (비공개), 정리 11-18 에 지움 — D8 로 10 h 롱런 취소, 원문 `git show 381303b:LONGRUN_10H.md`) 을 돌리는 경우. 처음부터 까는 PC 면 1–5 장을 차례로.

1. **받기 — 브랜치 `carto`.** GitHub 기본 브랜치 `main` 은 6 월 판이라 하네스가 없다 (사용자가 다른 브랜치로 push 했으면 그 이름).
   ```bash
   cd <WS>/src                     # amhs 가 <WS>/src/amhs 에 있는 colcon 워크스페이스
   git clone https://github.com/iamtony-ca/amr-gz-sim-example.git      # → <WS>/src/amr-gz-sim-example
   # 예전에 받아 둔 것이 있으면: cd amr-gz-sim-example && git fetch origin && git checkout carto && git pull --ff-only
   ```
   - 배치는 2 장 그림 그대로 (`<WS>/src/amhs` 옆). 경로에 공백 금지. 다르게 두면 `MY_WS_DIR`·`AMHS_DIR` 를 export.
   - amhs 를 amhs README 식으로 **저장소 뿌리 = `<WS>/src`** 로 둔 PC 면 (`<WS>/src/software/...`), `export AMHS_DIR=$MY_WS_DIR/src` 로 하고 이 저장소는 그 안 `<WS>/src/amr-gz-sim-example` 에 받는다 (amhs `git status` 에 untracked 로 보인다 — amhs 에 commit 하지 말 것).
   - 다른 PC 에서는 이 저장소를 고치거나 push 하지 않는다. 결과는 `LONGRUN_10H.md` (비공개) 6 장의 '결과 회수' 묶음으로 보낸다 (정리 11-18 에 지움 — D8 로 10 h 롱런 취소, 원문 `git show 381303b:LONGRUN_10H.md`).

2. **amhs 기준 (시험 조건).** 11-05 이 PC 의 값이다. 다르면 시험은 돌지만 결과를 비교할 때 차이를 적는다.

   | 항목 | 이 PC 값 |
   | --- | --- |
   | amhs 브랜치·commit | `master` `0e13a9bba2e6d8f6cb988058e1c829e0156d9ae9` (2026-11-02, 미커밋 0, remote 없음) |
   | `software/multi_agent_behavior/config/fleet_decision.yaml` | `v2_enable: false` (md5 `c0dbee7a`) |
   | `amr_bringup/params/nav2_params.yaml` | md5 `f92b29d2` |
   | through_poses BT | `moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml` (md5 `aa5a0c7c`) |
   | `assets/dds/cyclonedds_participant.xml` | md5 `f6d85c2f` |
   | sim 로봇 등록 (이 저장소) | [S9 11-20] 현장 `common_ammr_default.yaml` + `mobile_robot_gz_sim/amhs_overrides/common_ammr/robots_sim.yaml` (합친 결과 sha256 `43ce4e591688269d`, 판 `RUN_INFO` `common_ammr` 줄; [sw68 field 12-01] 이웃 footprint sw68 뒤 `cfaefec4b6ec5e4a`, keys 26). 옛 사본 `config/common_ammr_sim.yaml` (md5 `c5b2aa5b`) 은 지움 |

   확인: `git -C $AMHS_DIR rev-parse HEAD; git -C $AMHS_DIR status --porcelain | wc -l` (저장소가 다른 uid 소유면 `git -c safe.directory='*' -C …`). `check_env.sh` 가 commit 을 이 값과 비교한다.
   판마다 `RUN_INFO`·`PV_INFO`·`FLEET_MD5` 에도 md5 가 남는다.

3. **amhs 의 gitignore 파일.** amhs README 는 `*_default` 에서 세 개를 만들라고 한다 — `software/ammr_common_config/config/common_ammr.yaml` (← `common_ammr_default.yaml`), `scripts/amr_batch/map.cfg` (← `map_default.cfg`), `scripts/amr_batch/run_all_auto.sh` (← `run_all_auto_default.sh`).
   **sim 롱런에는 셋 다 필요 없다** — 로봇 등록은 현장 git 추적 `common_ammr_default.yaml` + 이 저장소의 delta (`amhs_overrides/common_ammr/robots_sim.yaml`, S9) 로 만들고, `map.cfg`·`run_all_auto.sh` 는 실물 실행용이다 (amhs bashrc 블록이 `map.cfg` 를 source 하면 있어야 할 뿐). amhs `assets/maps/` (git 에서 비어 있음) 와 ViSP `visp-build/` 도 필요 없다 (grid34 지도·월드는 이 저장소에 있다).

4. **orin_zed.** 로봇의 Jetson Orin 쪽 ZED 카메라 코드다 (zed_wrapper·멀티 카메라 launch·watchdog, zenoh 로 x86 에 점군을 보낸다). sim 에는 ZED 가 없어 `field_stack.launch.py` 가 zenoh_server·zed_* 를 띄우지 않는다. 이 저장소도 amhs 도 **빌드·실행에 orin_zed 를 쓰지 않는다** (amhs 의 zed_msgs·zed_box_to_laser·zed_monitoring 은 amhs 안에 있고 ZED SDK 가 필요 없다).
   **`<WS>/src` 안에 두지 말 것** — colcon·rosdep 이 같이 빌드하려 들고 (ZED SDK·CUDA), `zed_msgs` 같은 패키지 이름이 겹칠 수 있다. 이미 그 안에 있으면 그 폴더에 `COLCON_IGNORE` 를 두거나 `--packages-skip` 으로 뺀다.

5. **빌드.** 워크스페이스가 이미 빌드돼 있으면 이 패키지만:
   ```bash
   cd <WS> && source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install --packages-select mobile_robot_gz_sim     # 처음이면 4 장 전체 빌드
   source install/setup.bash
   ls install/mobile_robot_gz_sim/lib/mobile_robot_gz_sim/                  # safety_plc_emu.py·truth_localizer.py 등이 보여야 한다
   ls -l install/mobile_robot_gz_sim/share/mobile_robot_gz_sim/launch/field_stack.launch.py   # '->' 링크여야 한다 (symlink 설치)
   ```
   처음 까는 PC 면 3 장 (패키지)·4 장 (빌드)·5 장 (환경변수) 을 차례로.

6. **점검.** `bash <WS>/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/check_env.sh` 그리고 한 번은 `… check_env.sh --netns`. **FAIL 0** 이어야 한다. 경로 FAIL (`amhs 저장소 없음` 등) 이면 첫 블록의 `WS`·`AMHS` 줄을 본다 — 셸의 `MY_WS_DIR`·`AMHS_DIR` 가 실제 위치와 다르면 그 값이 이긴다 (unset 하거나 고칠 것). 마지막 '롱런·이식' 절이 amhs commit, 롱런에 필요한 파일·계획 6 개 (commit 누락 확인), 로그 형식, 디스크 여유, `systemd-inhibit` 를 본다.

7. **롱런.** `LONGRUN_10H.md` (비공개) (정리 11-18 에 지움 — D8 로 10 h 롱런 취소, 원문 `git show 381303b:LONGRUN_10H.md`) — 10 분 연기 시험 `long10h_r{1,2,5}_smoke` 먼저, 그다음 `long10h_r{1,2,5}`.

---

## 1. 장비와 OS

| 항목 | 이 PC (기준) | 최소 / 주의 |
| --- | --- | --- |
| OS | Ubuntu 24.04 (Docker 컨테이너, `--privileged`, `--net=host`) | ROS 2 **Jazzy** 가 도는 Ubuntu 24.04 |
| CPU | Intel Core Ultra 7 265KF (20 threads) | 5 대 판이 호스트 CPU 1 분 평균 42–54 %. **60 % 를 넘으면 측정이 오염된다** (규칙) — 코어가 적으면 대수를 줄일 것 |
| RAM | 62 GB | 작은 지도 1 대 약 3.4 GB. **600×300 m (S3) 1 대 약 21 GB** (planner_server 12.9 GB) → 62 GB 에서 큰 지도는 2 대가 상한 |
| GPU | NVIDIA RTX 5090, 드라이버 580, 하드웨어 OpenGL | **필수.** 라이다가 `gpu_lidar` (ogre2) 라 GUI 를 꺼도 GL 문맥이 있어야 한다. `glxinfo -B` 가 `llvmpipe` 면 안 된다. EGL headless rendering 은 시험 안 함 |
| 디스플레이 | X `DISPLAY=:0` | 하네스는 `DISPLAY=${DISPLAY:-:0}` 로 띄운다 (gz GUI 는 기본 꺼짐) |
| 디스크 | — | 판 결과가 쌓인다 (판당 3–700 MB). 결과 폴더는 `SIM_RUNS` (5 장) |

### Docker 로 돌릴 때
- `--privileged` (또는 `--cap-add NET_ADMIN --cap-add SYS_ADMIN`) — 다중 로봇 하네스가 `ip netns` 와 veth 를 만든다.
- `--net=host`, `--gpus all`, X11 소켓 (`-v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY`).
- [11-05] `-e NVIDIA_DRIVER_CAPABILITIES=all` (적어도 `graphics,compute,utility`). 없으면 nvidia 런타임이 GL 을 안 넣어 `llvmpipe` 로 떨어진다 (`check_env.sh` 가 FAIL 로 잡는다).
- [11-05] X 접근: 호스트에서 `xhost +local:` (또는 `XAUTHORITY` 파일을 마운트). Ubuntu 24.04 Wayland 세션이면 `DISPLAY=:0` 은 XWayland 라 **판 동안 사용자 세션이 로그인돼 있어야 한다** (화면 잠금은 괜찮고, 로그아웃하면 gz 렌더링이 죽는다).
- 컨테이너 안에는 보통 `systemd-inhibit` 가 안 된다 — 10 h 판의 절전 막기는 호스트에서 (`LONGRUN_10H.md` (비공개) 3-2, 정리 11-18 에 지움 — D8 로 10 h 롱런 취소, 원문 `git show 381303b:LONGRUN_10H.md`).
- 하네스 netns 는 sim 가상 주소 (Isaac `10.250.0.0/24`, gz `10.251.0.0/24`, 한 대 수동 시험 `10.249.0.0/24`) 를 쓴다. 그 PC 의 실제 LAN 이 같은 대역이면 경로가 겹치니 그 망에서 빼고 돌린다.

### sudo
다중 로봇 하네스는 관제 흉내 (relay) 를 netns `fleet` 안에서 **root** 로 띄운다 (`sudo -E ip netns exec fleet ...`).
`setsid nohup` 아래라 비밀번호를 물으면 **아무 말 없이 relay 가 안 뜬다.** 비밀번호 없는 sudo 가 필요하고, `-E` 때문에 **SETENV** 가 있어야 한다.
```
# /etc/sudoers.d/<user>   (visudo -f 로 편집)
<user> ALL=(ALL) NOPASSWD:SETENV: ALL
```
확인: `sudo -n true && sudo -n -E python3 -c 'import yaml'`.

---

## 2. 두 저장소 받기

sim 은 현장 코드 (amhs) 의 패키지·params·BT 를 **그대로** 불러 쓴다. 두 저장소를 같은 colcon 워크스페이스의 `src/` 에 둔다.

```
<WS>/                      ← colcon 워크스페이스 (예: ~/work/v2_ws)
  src/amhs/                ← 현장 코드 저장소
  src/amr-gz-sim-example/  ← 이 저장소
<WS 의 부모>/sim_runs/      ← 판 결과 (자동 생성, git 에 넣지 않음)
<WS 의 부모>/sim_maps_big/  ← 큰 지도 (8 장에서 생성)
```

- 다르게 두면 `MY_WS_DIR` (워크스페이스), `AMHS_DIR` (amhs 저장소) 를 export 한다 (5 장).
- **경로에 공백이 있으면 안 된다** (하네스 셸 스크립트 다수가 따옴표 없이 경로를 펼친다).
- amhs 쪽 준비 (amhs `README.md`·`프로젝트 메모 (비공개)`): gitignore 파일 3 개를 `*_default` 에서 복사해 만든다 —
  `software/ammr_common_config/config/common_ammr.yaml`, `scripts/amr_batch/map.cfg`, `scripts/amr_batch/run_all_auto.sh`.
  sim 은 로봇 등록을 **현장 `common_ammr_default.yaml` + 이 저장소의 delta `mobile_robot_gz_sim/amhs_overrides/common_ammr/robots_sim.yaml`** (22 대) 로 판마다 합치므로
  amhs `common_ammr.yaml` 내용이 달라도 sim 판은 같은 조건으로 돈다 (`SIM_COMMON_AMMR` 로 바꿀 수 있다). [S9 11-20] 현장 파일은 대조만 한다 (`RUN_INFO` `common_ammr … site=same|diff:N|absent`).
- **amhs 를 어느 commit 으로 둘지** 가 시험 조건이다. 판마다 `RUN_INFO`·`PV_INFO`·`FLEET_MD5` 에 md5 가 남으니, 다른 PC 와 비교할 때는 amhs commit 과 `fleet_decision.yaml` 의 `v2_enable` 값을 맞출 것 (11-05 기준값은 [0 장](#0-다른-pc-로-옮기기-git-clone) 표).

---

## 3. 패키지

```bash
# ROS 2 Jazzy desktop-full 이 /opt/ros/jazzy 에 (apt) 깔려 있다고 가정 — 하네스가 이 경로를 쓴다
sudo apt-get update                     # 컨테이너 이미지는 apt 목록을 지워 둔 경우가 많다
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-interfaces \
  ros-jazzy-rmw-cyclonedds-cpp \
  python3-yaml python3-numpy python3-scipy python3-matplotlib python3-pil python3-pytest \
  iproute2 mesa-utils libqt5serialport5-dev zstd
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init     # 처음 한 번
rosdep update
cd <WS> && rosdep install --from-paths src --ignore-src -r -y
```
- `mobile_robot_gz_sim/package.xml` 이 `nav2_minimal_tb3_sim` 을 exec_depend 로 적어 두어 (amhs 에 없음) rosdep 이 apt `ros-jazzy-nav2-minimal-tb3-sim` 을 깐다 (딸린 apt nav2 패키지도 올 수 있다). 워크스페이스 overlay (amhs fork) 가 앞서므로 판에는 영향 없다.
- `SIM_SAFETY_PLC=emu` 계획 (`op_plc_emu_*`) 을 돌릴 때만 `sudo apt install ros-jazzy-sick-safetyscanners2-interfaces` (amhs 에 없음). 10 h 롱런에는 필요 없다.
- gz 는 **Harmonic** — ROS vendor 패키지 (`ros-jazzy-gz-*-vendor`) 로 들어온 것을 쓴다 (별도 gz-harmonic 설치 아님).
- Nav2·cartographer·nav2_bringup·map_server 는 apt 가 아니라 **amhs 의 fork** 를 워크스페이스에서 빌드해 쓴다.
- relay 는 root 로 돌므로 `yaml` 은 **apt** (`python3-yaml`) 로 깔아야 한다 (pip --user 는 root 가 못 본다).
- `scipy`·`matplotlib` 는 `smac_near_goal_1011` 분석에만, `numpy` 는 큰 지도 생성·costmap probe·분석에만 쓴다.

---

## 4. 빌드

```bash
cd <WS>
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS="-j4"
colcon build --symlink-install --parallel-workers 3 \
  --packages-skip isaac_ros_nvblox nvblox_examples_bringup nvblox_image_padding \
                  realsense_splitter semantic_label_conversion \
                  visp_bridge visp_marker_tracker marker_auto_docking docking_sequence_qr
source install/setup.bash
find install -xtype l | wc -l      # 0 이어야 한다 (끊어진 symlink = 지운 파일을 가리키는 옛 설치물)
```
- **`--symlink-install` 필수.** launch 는 install/share 의 `make_sim_params.py` 를, 하네스는 src 의 스크립트를 읽는다. 복사 설치면 src 를 고쳐도 launch 쪽은 다시 빌드할 때까지 옛 코드라 한 판 안에서 버전이 섞인다.
- ViSP 패키지는 sim 에 필요 없다 (도킹 실물 전용). 빌드하려면 amhs `software/visp/visp-ws/README.md` (비공개).
- nvblox 는 `params/sim_overlay.yaml` 이 빼므로 CUDA 가 필요 없다.

---

## 5. 환경변수

`~/.bashrc` 에 (amhs `README.md` 의 bashrc 블록 + 아래). 두 저장소를 2 장 배치대로 두면 `SIM_*` 는 안 줘도 된다.
**아래 줄은 amhs 블록 뒤에 둔다.** amhs 블록은 amhs 뿌리 = `$MY_WS_DIR/src` 를 전제로 `MY_WS_DIR=$HOME/ammr_ws`, `CYCLONEDDS_URI=${MY_WS_DIR}/src/assets/dds/...` 등을 쓴다 — `<WS>/src/amhs` 배치에서는 한 단계 틀리니 아래 값이 덮어써야 한다 (`MY_AMR_BATCH`·`MY_AMR_MAPS`·`VISP_*` 도 `$AMHS_DIR/...` 로. sim 은 이것들을 안 쓴다).

```bash
export MY_WS_DIR=<WS>                         # 하네스·launch 가 워크스페이스를 찾는다
export AMHS_DIR=$MY_WS_DIR/src/amhs
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=$AMHS_DIR/assets/dds/cyclonedds_participant.xml   # 없으면 5 대에서 "Failed to find a free participant index"
export ROS_DOMAIN_ID=21                       # 대화형 셸용. 43~(42+대수) 는 하네스 로봇 도메인이라 쓰지 말 것 (아래)
export ROS_LOG_DIR=~/ros2_logs                # (선택) 판마다 수백 MB 씩 쌓인다 — 가끔 비울 것
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity} {date_time_with_ms} {file_name} {line_number}] [{name}]: {message}"   # amhs 블록과 같은 값. 분석 도구가 이 시각을 읽는다 (없으면 paths.sh 가 넣는다)
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
[ -f "$MY_WS_DIR/install/setup.bash" ] && source "$MY_WS_DIR/install/setup.bash"
```

### ROS_DOMAIN_ID 예약
| 도메인 | 쓰는 곳 |
| --- | --- |
| 43 … 42+N | 다중 로봇 하네스 로봇 i (`gen_robot_cfg.py`, `run_ab.sh`, `run_plan.sh` probe 는 늘 43–47) |
| 77 | `scripts/verify/verify_*.py` 단위 시험 |
| 88, 91–98 | 옛 1 대 하네스 (`harness/env.sh`), 일부 단위 시험 |
같은 LAN 에 다른 sim PC 나 실물 로봇이 있으면 DDS (도메인이 같으면) 와 gz-transport (partition 없음) 가 섞일 수 있다 — 한 LAN 에 하네스 PC 를 둘 이상 둘 때는 주의 (`GZ_PARTITION` 은 아직 시험 안 함).

### 하네스 경로 변수 (paths.sh / simpaths.py)
| 변수 | 기본값 | 뜻 |
| --- | --- | --- |
| `MY_WS_DIR` | `<이 저장소>/../..` | colcon 워크스페이스 |
| `AMHS_DIR` | `$MY_WS_DIR/src/amhs` | amhs 저장소 |
| `SIM_RUNS` | `<WS 의 부모>/sim_runs` | 판 결과 (`run_plan.sh` 출력, `res_monitor.log`) |
| `SIM_MAPS_BIG` | `<WS 의 부모>/sim_maps_big` | 큰 지도 (계획의 `@MAPS_BIG@`) |
| `SIM_OVERLAY_ROOT` | `<WS 의 부모>` | 옛 `PV_OVERLAY` 작업공간 (계획의 `@OVERLAYS@`, 지금 쓰는 계획 없음) |
| `SIM_COMMON_AMMR` | (비움) | 로봇 등록 파일을 바꿀 때. 순서: 이것 → 현장 `common_ammr_default.yaml` + `amhs_overrides/common_ammr/robots_sim.yaml` (S9, `scripts/common_ammr_sim.py`). 파일이 없으면 기동 실패 (예전처럼 default 로 떨어지지 않음). 주면 `AMHS_DEVIATION` 에 DECL 줄 |
| `CYCLONEDDS_URI` | `$AMHS/assets/dds/cyclonedds_participant.xml` | [11-05] 셸 값이 없는 파일이면 이 기본값으로 바꾸고 한 줄 알린다 |
| `RCUTILS_CONSOLE_OUTPUT_FORMAT` | amhs bashrc 블록 값 | [11-05] 셸에 없을 때만. `{date_time_with_ms}` 가 없으면 pf_gate·longrun_report 의 로그 시각 항목이 빈다 |

### 시험 스위치 (계획 파일의 `#env` 로 주는 것)
| 변수 | 쓰는 곳 | 뜻 |
| --- | --- | --- |
| `SIM_OPS=1` | run_ab.sh | 운영 흉내 부속 (도킹 흉내, 기록기 신호 파일, 상자 도우미 box_helper) |
| `SIM_BT_THROUGH_POSES` | field_stack | through_poses BT 파일 (이름만이면 amr_bringup share, 절대경로도 됨). 비면 amhs nav2_params 값 |
| `SIM_NAV2_OVERLAY` | field_stack | nav2 파라미터 overlay yaml (쉼표로 여럿, deep-merge). `mobile_robot_gz_sim/scripts/verify/harness/multi/experiments/overlays/`: `agent_pdil045` (path_dilation −0.045, 12-01 dil E1), `agent_mask_full`, `amcl_small_map`, `global_costmap_updates`, `w1_off` |
| `AMCL_MAP` | launch_multi | AMCL 만 다른 (작은) 지도로 (큰 지도 시험) |
| `PV_OVERLAY` | launch_multi | path_validator 를 다른 install 에서 (옛 W1 단계 시험, 지금 계획 없음) |
| `PV_START_DELAY_SEC`, `PV_READY_*` | launch_multi / field_stack | path_validator 기동 지연, READY 점검 실험 |
| `GCM_PROBE=1`, `GCM_PROBE_ARGS` | run_ab.sh | global costmap probe |
| `SIM_NAV_STUCK`, `SIM_NAV_STUCK_TIMEOUT`, `SIM_DOCK_FLAG_DIR`, `SIM_CMD_SERVICES`, `SIM_MPPI_LIGHT`, `BEHAVIOR_CYCLE_HZ`, `YIELD_*` | field_stack | `mobile_robot_gz_sim/readme.md` 의 env 표 |
| `GZ_GUI` | ab_queue | `True` 면 gz GUI (기본 False) |
| `LAUNCH_WAIT_MAX` | ab_queue | relay 기동 대기 상한 초 (기본 1800). 넘거나 launcher 가 죽으면 그 판은 `LAUNCH_FAILED` 로 건너뛴다 |
| `PLAN_PRECHECK=0` | run_plan | 계획 사전 점검 끄기 (기본 켬) |
| `PROC_WATCH=1`, `PROC_WATCH_PERIOD`, `PROC_WATCH_MIN_GB` | run_ab.sh | [11-05] 프로세스별 CPU·RSS 기록 `<판>/proc_watch.csv` (기본 끔, 주기 60 s, 메모리 안전장치 0 = 끔). 분석 `rss_trend.py` |
| `SIM_BODY_HALF`, `SIM_NAV2_COMPOSITION`, `SIM_CMD_TIMEOUT` | 하네스 공통 모드 (12-07) | 접촉 몸체 0.64·Nav2 조합·바퀴 명령 시한. 하네스 빈값은 끔, `gen_plan.py` 새 계획 기본은 앞의 둘 켬 (`#env`). `docs/layout.md` (비공개) 모드 표 |
| `SIM_LONGRUN_QUIET=1` | field_stack | [11-05] winros_bridge 로그를 WARN 이상만 (`r<N>.log` 약 60 % 감소, 기본 끔) |
| `ANALYZE_TIMEOUT`, `PF_TIMEOUT_SCALE` | analyze_run.sh / pf_gate | [11-05] 분석 도구 timeout. 기본은 판 길이로 정한다 (60 분 이하면 예전 값) |
계획 칸 (`<폴더> <분> <POLICY> <MAP> <CORRIDOR> <LIMIT> -- …`) 이 내보내는 `MAP`·`MASK`·`WORLD`·`MAP_OFFSET`·`FLEET_CFG`·`CORRIDOR`·`NETWORK`·`DILATION`·`BT_XML` 은 `ab_queue.sh` 머리 주석.
`POLICY=v2`·`LAYER=v2`·`SIM_RECOVERY_MPPI=sim` 은 **더 이상 쓸 수 없다** — sim 사본 패키지 (fleet_policy_v2, recovery_mppi_sim) 를 10-30 지웠다 (v2 는 amhs 로 이관됨, v2 on/off 는 amhs `v2_enable` 로).

---

## 6. 점검 (check_env.sh)

```bash
bash amr-gz-sim-example/mobile_robot_gz_sim/scripts/check_env.sh          # 읽기만 한다
bash amr-gz-sim-example/mobile_robot_gz_sim/scripts/check_env.sh --netns  # netns 만들기·지우기까지 시험 (sudo)
```
ROS·gz 버전, 패키지 경로, BT 파일, 로봇 등록 파일, 두 저장소 commit·dirty, `v2_enable`, sudo (SETENV), GL renderer, 포트, 남은 프로세스, 끊어진 symlink, 큰 지도 md5, 도메인 충돌을 본다. [11-05] 마지막 '롱런·이식' 절: amhs commit (기준 `0e13a9bba2e6`), 롱런 필수 파일·계획 6 개, `RCUTILS_CONSOLE_OUTPUT_FORMAT`, `SIM_RUNS` 디스크 여유, `systemd-inhibit`. `FAIL` 이 없어야 시험을 돌린다.

---

## 7. 첫 시험 순서

```bash
cd amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/multi/experiments
bash run_plan.sh op_w1g_smoke     # 1 대, 작은 지도, 관제 pause 60 s — 약 10 분
bash run_plan.sh op_bt1_m33       # 같은 시나리오 (BT1 검증판)
bash run_plan.sh op_bt1_s0        # 1 대 상자 recovery, 16 분
```
- 결과: `$SIM_RUNS/<계획>/<판>/` (`queue.log`, `precheck.txt`, `RUN_INFO`, `r1.log`, `relay.log`, `poses.log` …).
- 판정: `python3 pf_gate.py <판 폴더> <이름>` (관문), `bash ../analyze_run.sh <판 폴더>`.
- 계획 파일 규칙·자리표시 (`@RUNS@ @REPO@ @WS@ @AMHS@ @MAPS_BIG@ @OVERLAYS@`) 는 `run_plan.sh` 머리 주석. **계획에 절대경로를 쓰지 말 것.**
- 판을 띄우기 전에 `plan_precheck.py` 가 계획이 가리키는 파일·패키지를 확인하고, 없으면 그 계획을 건너뛴다.
- 지금 쓸 수 없는 계획 (지운 사본·overlay 를 가리키던 것) 은 `plans/archive/` 에 있다 — 이유는 `plans/archive/ARCHIVE_REASONS.txt` (비공개).
- 회귀 묶음: `experiments/chains/pf/chain_pf.sh chains/pf/p1_list.txt` (현장 전 회귀, 관문까지), `chains/big/chain_big.sh` (큰 지도).
- 10 시간 롱런 (1·2·5 대): `LONGRUN_10H.md` (비공개) (정리 11-18 에 지움 — D8 로 10 h 롱런 취소, 원문 `git show 381303b:LONGRUN_10H.md`) — 연기 시험 `long10h_rN_smoke` 먼저, 그다음 `long10h_rN`.

### 시험 규칙 (요약 — 자세히는 `TESTING_RULES.md`)
- 판 전에 남은 ROS/gz 프로세스를 확인한다 (`bash harness/multi/stop_multi.sh` 는 **이 호스트의** 하네스 프로세스를 이름으로 전부 죽인다 — 공유 PC 에서 주의).
- 호스트 CPU 1 분 평균 60 % 미만 (`harness/multi/res_monitor.py` 를 상시로).
- 판이 도는 동안 하네스·계획 파일을 고치지 않는다.

---

## 8. 큰 지도 시험

600×300 m @0.03 (2 억 셀) 지도는 200 MB 라 git 에 없다. 한 번 만든다 (1–2 분, md5 로 이 PC 지도와 같은지 확인):
```bash
bash amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/bigmap_1009/make_big_maps.sh   # → $SIM_MAPS_BIG
```
그 뒤 `bash run_plan.sh op_bt1_s3` 등 (`@MAPS_BIG@` 가 그 폴더로 치환된다). 1 대 21 GB 를 쓴다.

---

## 9. 알려진 한계
- 기동 순서는 고정 대기 (월드 12 s, 로봇당 20 s, relay 전 60 s) 로 맞춰져 있다 — 느린 PC 나 큰 지도에서는 Nav2 가 다 뜨기 전에 relay 가 명령을 보낼 수 있다. 첫 판의 `r1.log` 에서 lifecycle active 시각을 확인할 것.
- `res_monitor.py` 의 온도는 Intel coretemp, [11-05] AMD k10temp·zenpower (Tdie/Tctl), 없으면 thermal_zone 을 읽는다. cpufreq 가 없으면 `/proc/cpuinfo`, 그것도 없으면 클럭 칸이 `-` 다 (예전에는 감시가 죽었다). 전력 제한 (rapl) 칸은 `intel-rapl` 이 있을 때만.
- 판 기록 문서 (`CHANGE_STATUS.md` (비공개) 등) 안의 `~/...`·`/tmp/<scratch>` 경로는 이 PC 의 **기록**이라 그대로 두었다. 옛 1 대 도구 일부 (`verify/verify_navigation_manager.py`, `soak_navigation_manager.py`, `harness/launch_fleet_soak.sh` 등 — 롱런·다중 로봇 하네스는 아님) 에도 이 PC 의 scratchpad 경로가 남아 있다.
- `verify/**/scratch/` (agent 분석 덤프) 는 `.gitignore` 로 이 PC 에만 둔다 (11-05).
