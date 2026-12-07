# mobile_robot_gz_sim

nav 스택을 **Gazebo (gz sim Harmonic)** 환경에서 그대로 돌리기 위한 패키지. 실물에서 쓰는 `amr_bringup` / `nav2_bringup` launch 파일들을 **수정 없이 재사용** 하는 게 핵심 목표 — sim 전용 인프라 (gz 월드, robot spawn, ros_gz_bridge, scan merger) + AMCL 로 대체하는 것만 sim 측에서 따로 처리.

## 0. 이 문서의 경로 표기

이 패키지는 **현장 코드와 별도의 git / 별도의 colcon 워크스페이스**로 관리될 수 있어서,
실행 코드 (launch, scripts, 하네스) 에 절대경로를 박아두지 않는다 — 하네스 경로는
`scripts/verify/harness/multi/paths.sh` (bash) 와 `scripts/verify/simpaths.py` (python) 가 정한다 (10-30, `SETUP.md` 5 장).
판 기록 문서 (`CHANGE_STATUS.md` (비공개) 등) 안의 `~/...` 는 그 PC 의 **기록**이다. 문서에서는 아래 두 가지만 쓴다.

| 표기 | 뜻 |
| --- | --- |
| `$PKG_SRC` | 이 패키지의 소스 디렉터리 (`.../mobile_robot_gz_sim`) |
| `$MY_WS_DIR` | 이 패키지를 빌드한 colcon 워크스페이스 루트 |

`scripts/*.sh` 는 이 값들을 **스크립트 자신의 위치에서 역산**하므로 (`$0` → `scripts/` →
패키지 → 위로 올라가며 `install/setup.bash` 또는 `src/` 를 가진 디렉터리) 별도 설정 없이
동작한다. 워크스페이스 밖에 두고 실행할 때만 `MY_WS_DIR` 를 지정하면 된다.

launch / params 는 처음부터 경로를 쓰지 않는다. 패키지 간 참조는 전부 ament 경유
(`get_package_share_directory(...)`, `$(find-pkg-share ...)`) 라서 `src/` 아래 어느
디렉터리에 있든, 현장 코드와 같은 워크스페이스든 아니든 그대로 동작한다.

### 현장 코드를 다른 워크스페이스에 둘 때

이 패키지는 현장 패키지들을 **런타임에** 필요로 한다 (`package.xml` 의 `exec_depend`).

```
ammr_common_config  amr_bringup  amr_bt_nodes  amr_controller  multi_agent_behavior
nav_safety_manager  navigation_manager  replan_monitor  robot_status_manager
safety_plc_interfaces  safety_plc_monitoring_msgs  three_scan_merger_ros2
velocity_modifier  mobile_robot_description  docking_monitoring_msgs
```

(`docking_monitoring_msgs` 는 09-28 `dock_monitoring_sim.py` 때문에 추가됐다. 그 밖에 `cartographer_ros`,
`nav2_bringup`, `ros_gz_*`, `tf2_ros` 등 ROS 배포판 패키지도 `package.xml` 에 있다.)

워크스페이스를 분리했다면 현장 워크스페이스를 **underlay 로 먼저** source 한 뒤
이 워크스페이스를 source 하면 된다.

```bash
source /opt/ros/jazzy/setup.bash
source <현장_ws>/install/setup.bash     # underlay
source <이_ws>/install/setup.bash       # overlay
```

`scripts/make_depot_carto_map.sh` 는 `MY_WS_DIR` 가
자기 워크스페이스와 다르면 위 순서대로 자동으로 두 번 source 한다.

---

## 1. 아키텍처



### Sim launch 체인 (`field_stack.launch.py`, 17절)

현재 검증에 쓰는 체인 (`field_stack.launch.py`, 17절):

```
mobile_robot_gz_sim/launch/field_stack.launch.py
  ├─ scripts/make_sim_params.py : 현장 amr_bringup/params/nav2_params.yaml + sim_overlay(.yaml / _amcl.yaml) → 임시 params
  ├─ (filter_mask:= 가 있으면) amr_bringup/costmap_filter.launch.py      (AS-IS)
  ├─ simulation.launch.py
  │    ├─ gz 월드 + 로봇 spawn + ros_gz_bridge + three_scan_merger       (sim 전용)
  │    ├─ cartographer_localization_launch.py (기본) | nav2_bringup localization_launch.py (amcl)
  │    └─ nav2_launch.py → 현장 amr_bringup/launch/navigation_launch.py 그대로 include
  └─ t+32 s: 현장 노드들 — velocity_modifier, navigation_manager, nav_safety_manager,
             robot_status_manager, roi_range_manager, fleet_decision, path_validator,
             nav_stuck_manager, safety_plc_sim(스텁), [winros_bridge], [dock_monitoring_sim], [tracked_pose_sim]
```


---

## 2. 사전 준비 (Prerequisites)

### 시스템

- Ubuntu 24.04 (또는 ROS 2 Jazzy 가 도는 환경)
- **ROS 2 Jazzy**
- **gz sim Harmonic** (`gz sim --versions` 으로 확인)
- **xacro** (URDF / 월드 SDF 빌드용)

### Docker container 사용 시 추가

X11 forwarding 이 잘 되어있어야 gz GUI / RViz 가 호스트에 뜸 (`DISPLAY=:0` 같은 환경변수).

multi-terminal launch script 를 GUI 터미널로 쓰려면:

```bash
apt install -y xterm
# 또는 헤드리스 환경이면
apt install -y tmux
```

xterm/gnome-terminal 도 없고 tmux 도 없으면 스크립트가 자동으로 background 모드로 fallback (각 launch 의 로그는 `/tmp/sim_<name>.log`).



### 단일 패키지 재빌드

소스만 바뀌었을 때:

```bash
colcon build --symlink-install --packages-select mobile_robot_gz_sim amr_bringup
```


---

## 4. 실행 (Quick Start)

### 환경 변수

```bash
source /opt/ros/jazzy/setup.bash
source $MY_WS_DIR/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp        # 하네스는 이 값으로 강제한다
export CYCLONEDDS_URI=$AMHS_DIR/assets/dds/cyclonedds_participant.xml   # 없으면 여러 대에서 participant index 부족
# export ROS_DOMAIN_ID=21   # 43~ 는 하네스 로봇 도메인 (SETUP.md 5 장)
```

### 현장 스택 그대로 — field_stack (현재 검증 기준)

```bash
ros2 launch mobile_robot_gz_sim field_stack.launch.py                         # cartographer 트랙
ros2 launch mobile_robot_gz_sim field_stack.launch.py localization:=amcl use_rviz:=True
```

현장 노드 구성·인자·환경 변수는 17절. 복수대(5대 등)는 `scripts/verify/harness/multi/README.md` 의 하네스로 띄운다.

## 5. 사용법

### Nav goal 보내기 (CLI)

```bash
source /opt/ros/jazzy/setup.bash
source $MY_WS_DIR/install/setup.bash


# spawn (5.86, 0.17) → +X 방향 ~1m
ros2 action send_goal /navigate_through_poses \
    nav2_msgs/action/NavigateThroughPoses \
    '{poses: [{header: {frame_id: "map"}, pose: {position: {x: 7.0, y: 0.17, z: 0.0}, orientation: {w: 1.0}}}]}'
```

> RViz 의 *2D Goal Pose* 툴은 기본적으로 `/goal_pose` → `NavigateToPose` 액션을 호출. `/navigate_through_poses` (실물 BT 가 사용) 를 검증하려면 위 CLI 명령 사용.

---

## 6. 활성화 검증 (정상 동작 확인)

launch 로그에서 다음 4줄이 모두 떠야 함:

```
[lifecycle_manager_localization]:        Managed nodes are active
[lifecycle_manager_costmap_filters]:     Managed nodes are active
[static_nav.lifecycle_manager_static]:   Managed nodes are active
[lifecycle_manager_navigation]:          Managed nodes are active
```

런타임 점검:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /static_nav/static_planner_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /filter_mask_server
ros2 lifecycle get /costmap_filter_info_server

ros2 topic hz /scan                  # ~12 Hz
ros2 topic echo --once /amcl_pose
ros2 run tf2_ros tf2_echo map base_link
ros2 param get /map_server yaml_filename   # 실제로 로드된 map yaml
```

---

## 7. Sim 정리 (Cleanup)

여러 번 launch 하면 **DDS participant table (domain 21) 이 포화되어 다음 launch 가 RCLError 로 실패** 함. Ctrl+C 만으론 다 안 죽는 경우 많음.

```bash
# 모든 sim 노드 강제 종료
pkill -9 -f "ros2|gz sim|nav2_|amcl|map_server|filter_mask|costmap_filter|opennav|robot_state_publisher|three_scan_merger|parameter_bridge|rviz2|velocity_modifier"

# 확인 (0 이어야 함)
pgrep -af "gz sim|nav2_|amcl|map_server" | wc -l
```

`/scripts/.../kill_all.sh` 도 쓸 수 있음 (실물 cleanup 용이지만 sim 에도 호환).

`scripts/kill_sim.sh` 는 위 `pkill` 보다 안전한 버전이다 (자기 자신과 조상 PID 를
제외하므로 호출한 스크립트를 같이 죽이지 않는다). gz / Nav2 뿐 아니라
`field_stack.launch.py` 가 띄우는 현장 노드들(`robot_status_manager`,
`path_validator_node`, `fleet_decision_node`, `velocity_modifier_node`, …)도 함께
쓸어낸다. 이 노드들은 `respawn=True` 라서 launch 만 죽이면 남는 경우가 있고, 남으면
다음 실행에서 `/robot_status` 를 이중으로 발행해 동작이 엉킨다.

---

## 8. Nav2 params 는 현장 것을 그대로 쓴다 (사본 없음)

sim 은 Nav2 params 사본을 두지 않는다. 언제나 **현장 원본**을 소스로 읽는다.

```
소스   : $(find-pkg-share amr_bringup)/params/nav2_params.yaml     <- 현장 파일 그 자체
오버레이: params/sim_overlay.yaml            (+ params/sim_overlay_amcl.yaml)
병합기 : scripts/make_sim_params.py          -> /tmp/nav2_params_sim_*.yaml
```

현장 params 가 바뀌면 sim 은 다음 실행에서 자동으로 따라간다.
`--symlink-install` 로 빌드했다면 `find-pkg-share` 경로가 현장 소스 파일을 직접 가리키므로
재빌드조차 필요 없다.

### 두 트랙

| 트랙 | localization | params | 용도 |
| --- | --- | --- | --- |
| 1 (기본) | `cartographer` | 현장 nav2_params.yaml + `sim_overlay.yaml` | **현장과 동일**. pbstream pure-localization |
| 2 | `amcl` | 위 + `sim_overlay_amcl.yaml` | sim 전용 비교/디버깅 |

```bash
ros2 launch mobile_robot_gz_sim field_stack.launch.py                    # 트랙 1 (cartographer)
ros2 launch mobile_robot_gz_sim field_stack.launch.py localization:=amcl
```

### 오버레이에 들어있는 것 = 현장과의 전부

`sim_overlay.yaml` (두 트랙 공통):

| 항목 | 이유 |
| --- | --- |
| `nvblox_layer` 제거 (local/global costmap) | `isaac_ros_nvblox` 는 CUDA 필요 — 이 환경에 빌드 없음. 남겨두면 costmap configure 실패로 Nav2 bringup 전체가 죽는다 |
| `obstacle_layer.scan_points2.topic` → `/scan` | 현장 `/scan_laserscan` 은 ZED 깊이 클라우드를 `pointcloud_to_laserscan` 이 평탄화한 것. sim 은 `three_scan_merger_ros2` 가 `f_scan`+`b_scan` 을 합친 `/scan` |
| `collision_monitor.laser_scan_source` → `type: scan`, `/scan` | 위와 같은 이유 (현장 소스는 `/scan_matched_points2` 포인트클라우드) |

`sim_overlay_amcl.yaml` (트랙 2 에서만):

| 항목 | 이유 |
| --- | --- |
| `amcl:` 섹션 전체 | 현장은 cartographer 를 쓰므로 현장 params 에 `amcl` 섹션이 아예 없다. 없으면 `set_initial_pose` 기본값이 false 라 map→odom 이 안 나오고 `planner_server` 활성화가 실패한다 |

### 현장 그대로 쓰는 것 (오버레이 대상 아님)

- `agent_layer` (`multi_agent_nav2::AgentLayer`) — 소스가 워크스페이스에 있으므로 그냥 빌드하면 된다.
  기본 빌드에서 빠져 있으니 최초 1회:
  ```bash
  colcon build --symlink-install --packages-select multi_agent_nav2
  ```
- `zed_front_object` / `zed_front_layer` / `zed_rear_layer` / `zed_right_layer` / `zed_left_layer` —
  전부 평범한 `nav2_costmap_2d::ObstacleLayer` 라 로드는 정상이다. sim 에 ZED 가 없어 데이터만 안 들어온다.
- `lane_filter` (KeepoutFilter) — 현장 params 에 `costmap_filter_info_server` / `filter_mask_server` 가
  들어있다. `field_stack.launch.py` 는 `filter_mask:=<keepout yaml>` 을 줄 때만 현장
  `amr_bringup/costmap_filter.launch.py` 를 그대로 포함해 필터 서버를 띄운다. 통로망 지도용 keepout mask 는
  `maps/*_keepout.yaml` (예: `net_grid34_keepout.yaml`, `net_ring8d_keepout.yaml`) 이다.
- BT (현장 `default_nav_through_poses_bt_xml` — 09-28 기준 `moduler32_..._pause_hold.xml`),
  컨트롤러/플래너/goal checker 플러그인, `velocity_smoother → collision_monitor → cmd_vel_adjusted →
  velocity_modifier → cmd_vel` 체인 — 전부 현장 값 그대로 동작한다. BT 이름은 현장
  `amr_bringup/params/nav2_params.yaml` 이 바뀌면 따라간다 (이 문서의 moduler 번호보다 params 파일이 기준).

---


## 9. 파일 구성

```
mobile_robot_gz_sim/
├── launch/
│   ├── field_stack.launch.py                 ★ 현장 노드 구성 그대로 (17절). 검증·하네스가 쓰는 entry
│   ├── simulation.launch.py                  ★ gz + localization(cartographer/amcl) + Nav2 (field_stack 이 포함)
│   ├── gz_world.launch.py                    복수대: gz 월드만 먼저 띄운다 (로봇은 field_stack start_gz:=False)
│   ├── cartographer_localization_launch.py   pbstream pure localization + map_server (15절)
│   ├── cartographer_mapping.launch.py        지도 생성용 (make_depot_carto_map.sh)
│   ├── spawn_robot.launch.py                 로봇 spawn·브리지 helper
│   └── nav2_launch.py                        Nav2 = 현장 amr_bringup launch 를 그대로 include
├── configs/
│   ├── cartographer_sim_localization.lua / cartographer_sim_mapping.lua / states.lua   (15절)
│   └── mobile_robot_bridge.yaml               ros_gz_bridge 설정
├── params/
│   ├── sim_overlay.yaml                     ★ 현장 params 위에 얹는 sim 공통 차이
│   ├── sim_overlay_amcl.yaml                ★ amcl 트랙 전용 추가 오버레이
│   └── sim_overlay_{cm,scan}.yaml            모드별 추가 오버레이
├── urdf/
│   └── mobile_robot_gz.urdf.xacro            gz용 URDF (gz-sim-pose-publisher-system 진단용 포함)
├── worlds/
│   ├── depot.sdf                              gz 월드 (xacro)
│   └── net_grid34.sdf / net_ring8d*.sdf      통로망 월드 (복수대 하네스: grid34, 작은 링)
├── maps/
│   ├── depot.yaml / depot_edit.pgm           AMCL 전용 옛 sim 맵
│   ├── depot_carto.{bag.pbstream,pgm,yaml}   cartographer 쌍 (15절, 두 트랙 공통 기본 지도)
│   ├── net_grid34*.yaml / net_ring8d*.yaml   통로망 지도 (원점 오프셋 0)
│   └── *_keepout.yaml                         keepout filter mask (field_stack filter_mask:=)
├── models/
│   └── map/                                   STL 형태의 월드 메쉬 (scripts/gen_map_stl.py 로 생성)
├── behavior_trees/                            하네스 실험용 BT (기본은 현장 트리를 그대로 쓴다)
├── scripts/
│   ├── make_sim_params.py                   ★ 현장 params + sim 오버레이 병합기
│   ├── safety_plc_sim.py                      SICK safety PLC 스텁 (field_stack, 설치됨)
│   ├── dock_monitoring_sim.py                 도킹 상태 흉내 (field_stack, SIM_DOCK_FLAG_DIR, 설치됨)
│   ├── tracked_pose_sim.py                    amcl 트랙용 /tracked_pose 공급 (field_stack, 설치됨)
│   ├── kill_sim.sh                            sim·현장 노드 정리 (7절)
│   ├── make_depot_carto_map.sh / drive_waypoints.py   cartographer 지도 생성 (15절)
│   ├── gen_map_stl.py                         depot.yaml → models/map/meshes/map.stl 변환기
│   ├── move_command_longrun_test.py           /move_command 롱런 (한 대)
│   ├── verify/                                검증 도구·복수대 하네스·검증 문서 (18절)
│   └── README.md                              scripts 사용 가이드
└── readme.md
```

> `★` 가 권장 사용 entry. 새 검증은 `field_stack.launch.py` 로 한다.
> ROS 실행 파일로 **설치되는 스크립트**는 `CMakeLists.txt` 의 `install(PROGRAMS …)` 에 있는 세 개
> (`safety_plc_sim.py`, `dock_monitoring_sim.py`, `tracked_pose_sim.py`) 뿐이다. 나머지는 소스 경로에서 직접 실행한다.

---


## 12. 새 맵 (map2.yaml + map2.pgm) 적용

실물 로봇에서 새로 따낸 `map2.yaml` + `map2.pgm` 을 sim 환경에서 그대로 쓰는 절차.

> **핵심**: Nav2 가 쓰는 맵 (`yaml` + `pgm`) 과 gz 의 물리/센서 월드 (`models/map/meshes/map.stl`) 가 **따로 놀면 sim 에서 로봇이 보이지 않는 벽에 부딪힘 / 통과함**. 두 개를 같이 맞춰야 함. (`worlds/depot.sdf` 가 `<uri>models://map</uri>` 로 STL 을 참조하므로, **STL 만 재생성하면 SDF 는 그대로 둬도 됨**.)

### Step 1 — 새 맵 파일 배치

```bash
cp /path/to/real/map2.yaml /path/to/real/map2.pgm \
   $PKG_SRC/maps/
```

`map2.yaml` 의 `image:` 필드가 `map2.pgm` 을 가리키는지 확인 (실물에서 그대로 가져오면 보통 OK).

### Step 2 — gz 월드 STL 재생성 (필수)

```bash
cd $PKG_SRC/scripts
python3 gen_map_stl.py ../maps/map2.yaml ../models/map/meshes/map.stl
```

`gen_map_stl.py` 가 `map2.pgm` 의 occupancy 픽셀을 읽어 gz 물리/센서 충돌 메쉬를 `models/map/meshes/map.stl` 로 덮어씀. SDF 의 `<uri>models://map</uri>` 가 그대로 새 STL 을 가리키므로 SDF 수정 불필요.

### Step 3 — spawn pose·초기 위치

gz 의 로봇 spawn pose 와 위치추정 초기 자세는 **반드시 일치** 해야 한다. `field_stack.launch.py` 인자로 준다:

```bash
ros2 launch mobile_robot_gz_sim field_stack.launch.py localization:=amcl \
    x_pose:=<X> y_pose:=<Y> yaw:=<YAW> use_rviz:=True
```

cartographer 트랙은 새 맵용 pbstream 도 필요하다 (`carto_pbstream:=`, 15절 "지도 다시 만들기").
keepout mask 가 있으면 `filter_mask:=<mask yaml>` 로 준다.

### 검증

```bash
ros2 param get /map_server yaml_filename      # → map2.yaml 절대경로
ros2 topic echo --once /amcl_pose             # → 새 initial_pose 근처
ros2 run tf2_ros tf2_echo map base_link       # → 발산 없이 안정적
ros2 topic hz /scan                           # → ~12 Hz
```

gz GUI (`HEADLESS=False`) 에서 로봇이 벽 속에 박혀 있거나 통과해버리면 **Step 2 의 STL 재생성을 빠뜨린 것**.

### Pitfall 요약

| 증상 | 원인 |
|---|---|
| gz 에서 로봇이 벽 통과 / 박힘 | STL 재생성 (Step 2) 누락 |
| `[amcl] No laser scan received` 또는 particle 발산 | 초기 자세와 spawn pose 불일치 (Step 3) |
| `Waiting for map...` 무한 | `map:=` arg 가 안 먹힘 — `ros2 param get /map_server yaml_filename` 으로 확인 |
| 필터 마스크 lifecycle 만 활성화 안 됨 | `filter_mask:=` 가 존재하지 않는 경로 |

---

## 13. gz sim 시간 가속 (테스트 빠르게)

긴 주행 시나리오 검증 시 sim 을 wall clock 보다 빠르게 돌리는 방법.

### 방법 1 — SDF 영구 수정 (재시작 필요)

`mobile_robot_gz_sim/worlds/depot.sdf` 의 physics 블록:

```xml
<physics name="1ms" type="ode">
  <max_step_size>0.003</max_step_size>
  <real_time_update_rate>1000.0</real_time_update_rate>
  <real_time_factor>1.0</real_time_factor>     <!-- ← 이 값 -->
</physics>
```

- **`<real_time_factor>` 를 N 으로 변경**: `3.0` → 3배속, `0` → 머신이 낼 수 있는 최대 속도. 가장 간단.
- 더 확실하게 가속하려면 `<real_time_update_rate>` 도 비례해서 올리기 (예: 3배속이면 `3000.0`). 실효 RTF 캡 = `max_step_size × real_time_update_rate` 이라 둘 다 맞춰주는 게 정석.
- 수정 후 sim 재실행 필요 (gz sim 재시작).

### 방법 2 — GUI 슬라이더 (런타임)

`headless:=False` 로 띄운 경우, gz GUI 우상단 톱니바퀴 → "Physics" → **Real Time Factor** 입력 박스에서 값 변경. 즉시 반영, 재시작 불필요. 시나리오 중간에 잠깐만 가속하고 싶을 때 편함.

### 주의사항

- 너무 올리면 ROS 측 nav 노드 (controller, BT, AMCL, costmap) 가 sim time 을 못 따라잡아 **TF lookup 실패 / AMCL particle 발산 / `cmd_vel` 끊김 / `Lookup would require extrapolation`** 워닝 발생. 보통 **2–3배가 안전선**, 머신 사양에 따라 다름.
- `replan_monitor` 등 `use_sim_time:=True` 로 띄우는 노드들은 sim clock 기준으로 동작하므로 가속해도 정상. wall-clock 기반 노드 (sim 외 코드) 는 영향 안 받음.
- **실물 거동 정밀 검증용이면 RTF=1.0 유지**. controller / dynamics 가 wall clock 에서 검증된 게이트라 가속 상태에서 통과해도 실물에서 같으리란 보장은 없음.
- gz GUI 좌하단의 실제 RTF 표시값 (예: `RTF 2.85`) 이 설정값보다 낮게 떠 있으면 머신 성능 한계 — 그 이상은 안 빨라짐.

---

## 14. 참고 파일

- 워크스페이스 전반: 워크스페이스 `프로젝트 메모 (비공개)`
- gz 월드 STL 생성기: `mobile_robot_gz_sim/scripts/gen_map_stl.py` (map yaml ↔ gz mesh 동기화)
- 현장 스택 그대로 돌리기: `launch/field_stack.launch.py` (17절)
- 검증 도구·복수대 하네스·검증 기록: `scripts/verify/` (18절)

---

## 15. 현장과 동일한 cartographer localization

현장은 AMCL 이 아니라 **cartographer pure localization** 으로 돌아간다
(`현장 scripts/amr_batch/mobile_robot_localization.sh` →
`mobile_robot_bringup/mobile_robot_localization_norviz.launch.py`).
sim 도 기본값을 cartographer 로 맞춰서, 현장과 같은 구성으로 검증할 수 있게 했다.

```bash
# 기본값 = cartographer (현장과 동일)
ros2 launch mobile_robot_gz_sim simulation.launch.py headless:=False use_rviz:=False

# 비교/디버깅용 AMCL 경로도 그대로 남아있다
ros2 launch mobile_robot_gz_sim simulation.launch.py localization:=amcl
```

### 역할 분담 (현장과 동일)

| | 담당 |
| --- | --- |
| `map` → `odom` TF | `cartographer_node` (`.pbstream` 로드, pure localization) |
| Nav2 costmap 의 `/map` | `nav2_map_server` (pgm + yaml) |

현장 launch 도 `cartographer_occupancy_grid_node` 는 주석 처리되어 있고 Nav2 지도는
map_server 가 공급한다. 즉 **pbstream 과 pgm/yaml 은 같은 좌표계에서 나온 한 쌍**
이어야 한다. `scripts/make_depot_carto_map.sh` 가 그 한 쌍을 함께 만들어 준다.

### sim 전용 차이 두 가지

`configs/cartographer_sim_localization.lua` 는 현장 lua 를 그대로 복사하고 두 줄만 바꿨다.

```lua
published_frame   = "odom",   -- 현장: "base_link"
provide_odom_frame = false,   -- 현장: true
```

실물에서는 cartographer 가 odom 프레임까지 직접 만들지만, sim 은 gz diff-drive
시스템이 이미 `odom -> base_footprint` TF 를 발행한다. TF 는 한 프레임에 부모가
하나뿐이라 그대로 두면 트리가 끊어진다. 그래서 sim 에서는 cartographer 가
`map -> odom` 만 담당한다.

`configs/states.lua` 는 `mobile_robot_bringup/config/states.lua` 와 **바이트 단위로
같은 사본**이다. cartographer 의 `include "states.lua"` 는 `-configuration_directory`
로 준 디렉터리 하나(+ cartographer 자체 share) 안에서만 파일을 찾기 때문에, sim lua 를
sim 패키지에 두는 이상 이 파일도 같은 디렉터리에 있어야 한다. 현장 파일이 바뀌면
이 사본도 다시 복사해야 한다.

### 지도(.pbstream + pgm/yaml) 다시 만들기

`maps/depot_carto.*` 3개는 이미 리포지토리에 들어있다. 월드를 바꿨거나 다시 만들고
싶을 때만 아래를 돌리면 된다 (10분 내외, 로봇이 창고를 한 바퀴 돈다).

```bash
cd mobile_robot_gz_sim/scripts
./make_depot_carto_map.sh              # 결과 stem 기본값: depot_carto
```

내부 동작:

1. `cartographer_mapping.launch.py` — sim + **AMCL** 로 주행하면서 cartographer 는
   mapping 모드로 submap 만 쌓는다.
   이때 cartographer 는 `publish_to_tf = false` 로 TF 를 발행하지 않는다. 주행은
   AMCL 이 `map -> odom` 을 잡고 하기 때문에, cartographer 까지 같은 `odom` 을
   붙이면 TF 트리가 두 갈래로 끊어진다.
2. `drive_waypoints.py` — `navigate_to_pose` 로 waypoint 를 순회.
3. `/finish_trajectory` + `/write_state` → `depot_carto.bag.pbstream`
4. `cartographer_pbstream_to_ros_map` → `depot_carto.pgm` / `depot_carto.yaml`
5. `maps/` 로 복사

`localization:=cartographer` 일 때 `map` 인자의 기본값은 `depot.yaml` 이 아니라
**`depot_carto.yaml`** 로 자동으로 바뀐다 (pbstream 과 짝이 맞아야 하므로).

---

## 16. BT 는 현장 것을 그대로 쓴다

through_poses·to_pose 트리 모두 현장 `nav2_params.yaml` 값 그대로다 (sim 오버레이가 이 키를 바꾸지 않는다).
실험으로 트리를 바꿀 때는 `field_stack.launch.py bt_xml:=<파일>` 을 쓴다.
BehaviorTree.CPP 4.9 는 같은 부모 아래 SubTree 이름이 겹치면 트리를 거부하므로 (`Duplicate SubTree path detected`),
옛 `moduler28` 이하 트리는 그대로 못 쓴다.

---

## 17. 현장 스택 그대로 돌리기 (field_stack.launch.py)

`현장 scripts/amr_batch/mobile_robot_localization.sh` 가 현장에서 띄우는 노드 구성을
sim 에서 그대로 재현한다. 실물 하드웨어에 붙는 노드만 gz sim / 스텁으로 대체한다.

```bash
ros2 launch mobile_robot_gz_sim field_stack.launch.py
ros2 launch mobile_robot_gz_sim field_stack.launch.py use_rviz:=True
```

params 는 현장 `amr_bringup/params/nav2_params.yaml` + sim 오버레이(8절)이고, BT 는 그 파일의
`default_nav_through_poses_bt_xml` (09-28 기준 **moduler32 `_pause_hold`**) 를 `amr_bringup` 에서
그대로 가져다 쓴다 (사본 없음, 16절 참고).

### 주요 launch 인자 (09-28 기준, 전부 `field_stack.launch.py` 의 `DeclareLaunchArgument`)

| arg | default | 뜻 |
| --- | --- | --- |
| `localization` | `cartographer` | `amcl` 이면 sim 전용 트랙 (8·15절) |
| `map` | `''` → `maps/depot_carto.yaml` | 지도 yaml (두 트랙 공통) |
| `params_file` | `''` | 비우면 현장 nav2_params + 오버레이 (권장). 명시하면 그 파일 (collision_monitor 출력만 `cmd_vel_adjusted` 로 고친다) |
| `filter_mask` | `''` | keepout mask yaml. 주면 현장 `costmap_filter.launch.py` 를 포함한다 |
| `policy` / `fleet_config` | `v1` / `''` | v1 = amhs `multi_agent_behavior`·`replan_monitor`, v2 = `fleet_policy_v2` 복제본. `fleet_config` 는 fleet_decision yaml 교체 |
| `bt_xml` / `bt_plugin_libs` | `''` / `get_yield_goal_action` | through_poses BT 를 sim 복제본으로 바꿀 때 |
| `agent_layer` / `agent_dilation` | `v1` / `0.05` | costmap agent_layer 실험군 |
| `with_navigation_manager` | `True` | False 면 navigation_manager 만 따로 띄워 A/B |
| `with_winros_bridge` | `False` | 관제 진입점(winros_bridge)까지 태울 때. 복수대 하네스는 True |
| `with_monitoring` | `False` | monitoring 노드 |
| `use_rviz` / `headless` | `False` / `False` | headless 는 False 로 둘 것 (gz Sensors) |
| 복수대: `start_gz`, `robot_name`, `gz_prefix`, `x_pose`, `y_pose`, `yaw`, `map_offset_x/y`, `common_ammr_file`, `winros_config` | 1대 구성 값 | 로봇별 이름·토픽 접두사·스폰·신원·포트 |
| MPPI·recovery 실험: `mppi_*`, `recovery_planner_tolerance` | 코드 참고 | `bt_xml` 을 줄 때만 쓰인다 |

### 환경 변수 (launch 인자가 아니라 env 로 받는 것)

| env | 효과 |
| --- | --- |
| `SIM_NAV_STUCK` | `0` 이면 nav_stuck_manager 를 끈다 (기본 켬, amhs `nav_stuck_manager.yaml` 의 `timeout_sec` 480 s) |
| `SIM_NAV_STUCK_TIMEOUT` | nav_stuck `timeout_sec` 시험용 덮어쓰기 (초) |
| `SIM_DOCK_FLAG_DIR` | 있으면 `dock_monitoring_sim.py` 를 띄운다. `<dir>/dock_<my_machine_id>` 파일이 있는 동안 `ros_dock_docking=1` |
| `SIM_CMD_SERVICES` | `true/false` — navigation_manager 의 `use_command_services` 덮어쓰기 (비면 amhs `navigation_manager.yaml` 값, 현재 true) |
| `SIM_MPPI_LIGHT` | `1` 이면 recovery·후진 MPPI 를 batch 800 / steps 40 으로 |
| `BEHAVIOR_CYCLE_HZ` | behavior_server `cycle_frequency` 덮어쓰기 |
| `PV_READY_GOAL_HORIZON_M`, `PV_READY_ESCAPE_AFTER_SEC`, `PV_READY_ESCAPE_HORIZON_M` | path_validator READY 점검 실험 (비면 현장 동작) |
| `YIELD_MPPI_THRESH`, `YIELD_TRUNC`, `YIELD_BT_TOP` | 후진 실험 (`bt_xml` 과 함께) |
| `SIM_BODY_HALF` | [O45 12-07] simple·cad 접촉 몸체 반폭 (m, 0.30–0.34, 실측 0.32). `spawn_robot.launch.py` 가 xacro `body_half:=` 로. 비면 예전 (±0.315) |
| `SIM_NAV2_COMPOSITION` | [N18 12-07] `1` 이면 nav2_launch:=amhs 의 조합 가지 (component_container_isolated `nav2_container`, 현장과 같음). 비면 비조합 |
| `SIM_CMD_TIMEOUT` | [N12 12-07] 바퀴 명령 시한 (s, 0.1–5.0; 현장 Roboteq RWD 1000 ms 흉내). field_stack 이 `amr_sim_bridge cmd_watchdog` 를 더하고 브리지가 `/cmd_vel_wd` 를 바퀴로. 비면 끔 |

### 현장 스크립트와의 대응

| 현장 | sim |
| --- | --- |
| `zenoh_server` (ZED 스트림) | 없음 — sim 에 ZED 없음 |
| `mobile_robot_bringup` (모터/라이다/IMU/QR) | gz sim + `ros_gz_bridge` |
| `three_scan_merger_ros2` | 동일 |
| `pointcloud_to_laserscan` (ZED 클라우드) | 없음 |
| `mobile_robot_localization_norviz` | `cartographer_localization_launch.py` (동일하게 pbstream) |
| `amr_bringup run_amr_bringup` | 현장 `navigation_launch.py` 그대로 include (`nav2_launch.py`) + 같은 params/BT |
| `rviz_launch` | `use_rviz:=True` |
| `velocity_modifier` | 동일 (아래 참고) |
| `winros_bridge` | `with_winros_bridge:=True` 로 선택 (관제 쪽은 `scripts/verify/fleet_relay_server.py` / `fake_fleet_server.py`) |
| `winros_bridge_to_dock` (도킹 상태 `ros2_dock_monitoring_data`) | `SIM_DOCK_FLAG_DIR` 가 있으면 `dock_monitoring_sim.py` 흉내 |
| `monitoring` | `with_monitoring:=True` 로 선택 |
| `lidar_auto_docking`, `visp_marker_tracker`, `marker_auto_docking` | 없음 — 도킹 하드웨어/ViSP |
| `navigation_manager` | 동일 (amhs `navigation_manager.yaml` 을 넘긴다 — `use_command_services: true` 면 `navigation_manager_cmd_node`) |
| `nav_stuck_manager` | 동일 (기본 켬, `SIM_NAV_STUCK=0` 이면 끔). amcl 트랙에는 `/tracked_pose` 가 없어 `tracked_pose_sim.py` 가 TF 로 채운다 |
| `safety_plc` (SICK PLC) | `scripts/safety_plc_sim.py` 스텁 |
| `nav_safety_manager` | 동일 |
| `robot_status_manager` | 동일 (현장 원본 그대로) |
| `replan_monitor` (path_validator) | 동일 |
| `multi_agent_behavior` (fleet_decision) | 동일 |
| `roi_range_manager` | 동일 |
| `zed_*` | 없음 |
| `map_editor_server` | 없음 |

### 현장 launch 파일을 include 하지 않고 노드를 다시 선언하는 이유

1. 대부분의 현장 launch 가 `use_sim_time` 인자를 받지 않는다. sim 에서 wall clock 을
   쓰면 TF 시각이 어긋나 `path_validator` 등이 동작하지 않는다.
2. `run_path_validator.launch.py` / `run_fleet_decision.launch.py` 는 launch 인자를
   받지 않고 자체적으로 `ammr_common_config/config/common_ammr.yaml` 을 읽어
   파라미터를 덮어쓴다. `field_stack.launch.py` 는 **같은 파일을 같은 방식으로 읽어**
   같은 덮어쓰기를 수행하므로 machine id / robot_ids 는 현장 값 그대로다.
   (`common_ammr.yaml` 은 gitignore 라 PC 마다 다르다. [S9 11-20] sim 은 이 파일 대신
   현장 `common_ammr_default.yaml` + `amhs_overrides/common_ammr/robots_sim.yaml` (22 대 delta) 를
   `scripts/common_ammr_sim.py` 로 합쳐 쓴다. 현장 파일은 대조만 한다 (`RUN_INFO` `common_ammr … site=`).
   예전 사본 `configs/common_ammr_sim.yaml`·`config/common_ammr_sim.yaml` 은 삭제했다.)

### velocity_modifier 를 실제 경로에 넣는 방법

현장 체인은 `velocity_smoother --cmd_vel_smoothed--> collision_monitor --cmd_vel_adjusted-->
velocity_modifier --cmd_vel--> 모터` 다. 기본(params_file 미지정)은 현장 nav2_params 를 그대로 쓰므로
이 체인이 **이미 현장과 같다** — 따로 손보지 않는다. gz bridge 는 `/cmd_vel` 을 구독하므로
velocity_modifier 의 출력이 실제로 로봇을 움직인다.

### robot_status_manager 는 현장 원본을 그대로 쓴다

예전에는 `현장 robot_status_manager_node.py` 가 기동 시 아래처럼 시각을 빼서

```python
self.last_log_time = self.get_clock().now() - Duration(seconds=self.idle_timeout_sec * 2.0)
```

`use_sim_time:=true` 에서 기동 시점 시계가 0 근처라 결과가 음수가 되고

```
ValueError: Subtraction leads to negative time.
```

로 **노드가 그대로 죽었다** (실물은 wall clock 이라 드러나지 않는다). 그래서 sim 쪽에
그 한 줄만 고친 사본을 뒀었지만, 현재는 현장 원본에 음수 시각 가드가 들어가 있어
`field_stack.launch.py` 가 `robot_status_manager/robot_status_manager_node` 를 직접
실행한다. **`scripts/robot_status_manager_node_sim.py` 사본은 삭제했다.**

### 검증

`field_stack.launch.py` 로 띄운 뒤 `move_command` 하나를 보내면
(winros_bridge 가 하던 일), 아래 흐름이 실제로 돈다:

```
move_command -> navigation_manager 대기 루프 -> BT 로그(NavigationManagerReady RUNNING)
             -> robot_status_manager -> /robot_status = READY
             -> path_validator 의 is_status_ready -> navigation_manager 조건 충족
             -> NavigateThroughPoses(현장 BT) -> 주행 -> 목적지 도달
```

### field_stack 실행 시 현장 params 와 같아지는 것

기본(params_file 미지정) 실행은 `scripts/make_sim_params.py` 가 현장 `nav2_params.yaml` 에
오버레이(8절)만 얹은 임시 파일을 쓴다. 그래서 오버레이 항목을 빼면 **현장 params 와 같다**.
그 위에 launch 인자·env 로 준 실험값(`bt_xml`, `agent_layer`, `SIM_MPPI_LIGHT`, `BEHAVIOR_CYCLE_HZ`, amcl 초기 자세 등)만
한 번 더 덮어쓴다. 아무것도 안 주면 덮어쓰는 것은 map_server 의 지도 경로뿐이다.


### default_nav_to_pose_bt_xml

현장 운용은 `navigation_manager -> NavigateThroughPoses` 만 쓴다. 현장 params 의 to_pose 트리는 현장 매니저 플래그를
기다리므로 sim 에서 `navigate_to_pose` goal (RViz "Nav2 Goal", `drive_waypoints.py`) 을 보내면 주행은 하지만 goal 이 끝나지 않을 수 있다.
그럴 때는 `bt_xml`·params 로 to_pose 트리를 따로 주거나 `/navigate_through_poses` 를 쓴다.

---

## 18. 검증 도구와 검증 기록 (scripts/verify/)

현장 코드(amhs) 변경을 sim 에서 검증하는 도구와 기록은 전부 `scripts/verify/` 에 있다.
사용법 상세는 `scripts/verify/README.md` (한 대 도구)와 `scripts/verify/harness/multi/README.md` (복수대 하네스)를 본다.
여기서는 위치만 적는다.

| 무엇 | 파일 |
| --- | --- |
| 관제 흉내 (winros_bridge UDP 상대편) | `fleet_relay_server.py` (복수대·흐름제어·교차로 관제·운영 흉내 `--dwell/--op-pause/--yaw-goal/--pause-on-maneuver/--scenario`), `fake_fleet_server.py` (한 대) |
| 상자(장애물) 놓기 | `place_box.py` (`--world`, `--offset` — 통로망 월드는 `--world corridor_net --offset 0 0`), `obstacle_manager.py` |
| 로봇별 기록기 | `sim_metrics_recorder.py` (/rosout OP·NS·RR 표지, `/nav_pause_flag`, 도킹, `--signal-file` 기동 신호) |
| 복수대 하네스·실험 계획 | `harness/multi/` (`run_ab.sh`, `ab_queue.sh`, `experiments/run_plan.sh` + `plans/`·`scenarios/`, 판정 `op_check.py` 등) |
| 결과 원자료 | 워크스페이스 옆 `sim_runs/` (`/tmp` 에 두지 않는다) |

검증 기록·분석 문서는 이 저장소에 두지 않는다 (비공개).
