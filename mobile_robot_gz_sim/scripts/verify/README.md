# 현장(amhs) 변경점 sim 검증

`src/amhs` 의 커밋 `01617ff`(init) → `HEAD` 사이 변경 7개 파일을, 현장 배포 전에
sim 에서 확인하기 위한 스크립트 모음이다. **amhs 는 읽기만 한다.**

> 09-27 이후의 amhs 이관·수정(S1~S7, 09-28 OP·NS·RR)은 사용자 승인 아래 amhs 원본에서 했다. 고치기 전에 `<이름>_bkYYMMDD` 사본을 남겼다.
> 이 폴더의 sim 쪽 검증 도구는 그 변경을 **현장 코드 그대로** 띄워 시험한다. 최근 것은 아래 "09-28 관제 우선 검증" 절에 있다.

변경 대상:

| 파일 | 변경 |
| --- | --- |
| `amr_bringup/behavior_trees/moduler29_*.xml` | 신규 (moduler28 의 중복 SubTree 이름 해소) |
| `amr_bringup/behavior_trees/moduler30_*.xml` | 신규 (moduler29 + `FollowShort` 에 `Timeout 30s`) |
| `amr_bringup/params/nav2_params.yaml` | `default_nav_through_poses_bt_xml`: moduler28 → moduler30 |
| `navigation_manager/navigation_manager_node.py` | `_reset_callback` 에서 `_goal_status` 처리 |
| `robot_status_manager/robot_status_manager_node.py` | sim 시계 음수 가드 |
| `velocity_modifier/*.hpp` `*.cpp` | 공통 배율 상한 / 바퀴 기준 데드밴드 / 콜백 직렬화 / 로그 |

## 검증 방식: 변경 전 바이너리와의 A/B

"고쳤다" 를 코드 리뷰로 믿지 않고, `git show 01617ff:<path>` 로 **변경 전 소스를 꺼내
별도로 빌드**해 같은 자극을 넣고 출력을 비교한다.

```bash
# 변경 전 velocity_modifier 를 velocity_modifier_old 로 빌드
mkdir -p /tmp/old_ws/src/velocity_modifier_old/{src,include/velocity_modifier_old}
cd "$AMHS_DIR"          # = $MY_WS_DIR/src/amhs
git show 01617ff:software/velocity_modifier/src/velocity_modifier_node.cpp \
  > /tmp/old_ws/src/velocity_modifier_old/src/velocity_modifier_node.cpp
# (include 경로/패키지명만 바꾸고 로직은 그대로. CMakeLists/package.xml 도 같은 방식)
cd /tmp/old_ws && colcon build --packages-select velocity_modifier_old
```

python 노드(`navigation_manager`, `robot_status_manager`)는 패키지 상대 import 가 없어
꺼낸 `.py` 를 그대로 실행하면 된다.

```bash
python3 navigation_manager_node_old.py --ros-args -p use_sim_time:=true \
    -r __node:=navigation_manager_node
```

## 하위 폴더

| 폴더 | 무엇 |
| --- | --- |
| [`harness/`](harness/README.md) | 롱런을 다시 띄우는 실행 래퍼 + 함정 (`setsid`, netns, `pkill -f` 자살) |
| [`harness/multi/`](harness/multi/README.md) | 복수대 하네스(`run_ab.sh`·relay·기록기), 정책 A/B, **관제 운영 흉내(`SIM_OPS=1`)·`op_check.py`** |
| [`harness/multi/experiments/`](harness/multi/experiments/README.md) | 계획 파일(`plans/*.txt` (비공개))·시나리오(`scenarios/*.json`)와 `run_plan.sh`, 판별 결과 표 |
| [`harness/multi/ops_test/`](harness/multi/ops_test/README.md) | relay 운영 흉내 자체 확인 (가짜 winros_bridge, C0~C7) |
| `amhs_tests/` | amhs 노드 대상 단위 시험·시험용 설정 사본 (아래 "09-28 관제 우선 검증") |
| [`bak/`] (비공개) | **되돌린** 수정의 백업 (B-1 정렬, B-3 전방창). 꺼내기 전에 되돌린 이유부터 읽을 것 |

항목별 현황은 [`CHANGE_STATUS.md` (비공개)] (비공개) 가 단일 출처다.

> `harness/` 에 `stopfleet.sh`(스택은 두고 관제만 내림), `launch_fleet_b67.sh`,
> `run_b67.sh`(조건 하나를 정해진 시간만큼) 가 추가됐다. 조건만 바꿔 여러 번
> 돌릴 때 스택을 다시 띄우면 비교가 깨지므로 `stopall.sh` 대신 `stopfleet.sh` 를 쓴다.

## 스크립트

| 스크립트 | 무엇을 보나 | sim 스택 필요 |
| --- | --- | --- |
| `verify_velocity_modifier.py` | 모드별 곡률 보존, 회복 데드밴드 보정, 콜백 순서/유실, 로그 위생 (32항목) | 아니오 (노드만) |
| `ab_velocity_modifier.py` | 변경 전/후 출력 나란히 비교 | 아니오 |
| `verify_velocity_modifier_edge.py` | 이번 변경과 무관한 기존 경계 항목 (scale>1.0, 제자리 선회 startup limit, 죽은 파라미터) | 아니오 |
| `verify_abort_reset.py` | `/reset_command` 수정의 효과(A, A2)와 부작용(B) | 예 |
| `verify_bt_timeout_wiring.py` | moduler30 이 추가한 `<Timeout>` 배선과 재진입 리셋 | 예 |
| `verify_pause_resume.py` | moduler30 전환 후의 pause / resume / stop | 예 |
| `verify_recovery_inline.py` | 실제 컨트롤러 cmd_vel 에 대한 회복 데드밴드 보정 | 예 |
| `fake_fleet_server.py` | **Windows 관제 서버 대역.** winros_bridge 의 UDP 프로토콜로 롱런을 구동 | 예 (+netns) |
| `verify_abort_reset_udp.py` | abort/reset 을 **관제 서버가 보는 STATUS 비트로** 검증 | 예 (+netns) |
| `verify_pause_resume_udp.py` | pause/resume/stop 을 관제 서버 경로로 검증 | 예 (+netns) |
| `verify_fleet_neighbor_udp.py` | 이웃 로봇을 주입해 **다중로봇 조정** 전체 경로를 검증 | 예 (+netns) |
| `verify_pause_latch_udp.py` | 관제 RESUME 없이 pause 가 남은 채 다음 move 가 올 때 주행 여부 | 예 (+netns) |
| `nav_pause_flag_recorder.py` | `/nav_pause_flag` 전이와 **래치 값**을 호스트 쪽에서 기록 | 예 (호스트) |
| `soak_sampler.py` | 롱런 중 노드 재기동/메모리/상태 전이 기록 | 예 |

### 2026-09-15~17 조정 로직 수정분 검증용

| 스크립트 | 무엇을 보나 | sim 스택 필요 |
| --- | --- | --- |
| `stack_ready.py` | 스택이 실제로 주행 가능한 상태인지. **모든 시험 앞에 둘 것** | 예 |
| `verify_priority_starvation.py` | **B-6.** ID 고정 우선순위 전수 스윕 — aging 유무, 호기별 기대 대기, 우회 구멍 | 아니오 (노드만) |
| `verify_agent_layer_merge.py` | **AL-1.** 이웃 여러 대가 코스트맵에 동시에 칠해지는가 (수정 전 0~1 → 후 4/4). 안 칠해진 id 목록도 찍는다 | 예 (+netns) |
| `report_b67.py` | B-6/B-7 사후 집계 — 막힘 1회당 실제 소모 시간, replan 재시도, 경로 변화 | 아니오 (jsonl) |
| `path_clearance.py` | 계획 경로 위의 **수직 통로폭**. 막을 자리를 고를 때. 클리어런스와 혼동 말 것 | 아니오 (지도) |
| `evidence_b67_2026-09-17.txt` | (자료) AL-1/B-6/B-7 실측 원자료 — 재현 명령까지 포함 | — |
| `verify_agent_replan_cap.py` | **B-7.** agent replan 재시도 상한·재진입 창 단위시험 (실제 메서드 바인딩, 가짜 시계) 12항목 | 아니오 |
| `fleet_relay_server.py` | **[복수대]** 릴레이형 가짜 관제 — 실제 로봇들의 자세·경로·상태를 서로의 이웃으로 되쏨. abort 면 다른 waypoint 경유. 09-28 부터 관제 운영 흉내(`--dwell`·`--yaw-goal`·`--op-pause`·`--pause/stop-on-maneuver`·`--scenario`, `opcmd_<mid>`)와 제어 명령 seq(`cur_seq`) — harness/multi README | 예 (+netns) |
| `harness/multi/` | **[복수대]** `gen_robot_cfg.py`(로봇별 설정) / `launch_multi.sh` / `stop_multi.sh`. 상세는 그 폴더 README | — |
| `evidence_al1_fix_2026-09-18.txt` | (자료) AL-1 수정 **후** 재측정 원자료 (누적·순서 A/B·미등록 id·CPU) | — |
| `sim_metrics_recorder.py` | pause/replan/충돌 토픽을 jsonl 로 기록 (사후 집계용). 09-28 부터 `/nav_pause_flag`·도킹·goal 제거/reroute·behavior action status 와 OP/NS/RR 로그 표지도 받는다. `--signal-file` 은 fleet 기동 시작 신호 파일 (상세는 harness/multi README) | 예 |
| `verify_stop_complete_matrix.py` | A-1 `/nav_stop_complete` 를 goal 종료 상태별로 전수 | 아니오 (노드만) |
| `verify_nav_stop_watchdog.py` | A-1b 통지 유실 시 watchdog 복구 | 아니오 |
| `verify_stop_complete_udp.py` | A-1 을 관제 경로로 (기록기 경로는 `STOPCOMP_JSONL`) | 예 (+netns) |
| `verify_agent_cache_ttl.py` | B-5 이웃 캐시 TTL 만료 | 아니오 |
| `verify_agent_target_switch.py` | B-2b 잠금 대상이 바뀔 때 재평가 | 아니오 |
| `verify_agent_redecide_thrash.py` | B-2b 가 livelock 을 만들지 않는지 (빠른 교대) | 아니오 |
| `verify_agent_state_ignored.py` | B-4 부동 phase 상대에 대한 격하 | 아니오 |
| `verify_path_validator_agent_cache.py` | PV-1 이웃 귀속률 (교체 방식이면 1/N 로 떨어진다) | 아니오 |
| `verify_goal_occupied_handover.py` | C-1 goal 점유 -> last_goal 점유 전이 인계 | 아니오 |
| `verify_static_oscillation.py` | 정적 진동 방어 A/B (합성 입력, `--window 0` 이 수정 전) | 아니오 |
| `verify_hit_ordering.py` | 다중 agent hit 의 순서. **다중 hit 이 0건이면 SKIP** | 예 |
| `verify_stop_then_move_udp.py` | stop 직후 move 겹침 (0~200ms) | 예 (+netns) |
| `place_box.py` / `obstacle_manager.py` | gz 에 정적 장애물 놓기/지우기. `place_box.py --world <월드 이름> --offset OX OY` (grid34 등 통로망 월드는 `--world corridor_net --offset 0 0`), 성공 판정은 서비스 응답 `data: true` | 예 |
| `inject_grazing_box.py` | **주행 중** 경로에 걸치는 박스 투입 (미리 놓으면 플래너가 피한다) | 예 |
| `wiggle_box.py` | 박스를 검출 경계 안팎으로 왕복시켜 **진동**을 만든다 | 예 |
| `soak_scenario.py` | 롱런 오케스트레이터. 국면을 돌며 수정분 전부에 자극을 준다 | 예 (+netns) |

`verify_velocity_modifier*.py` 와 `ab_*.py` 는 velocity_modifier 노드를 직접 띄우므로
**돌아가는 sim 과 다른 `ROS_DOMAIN_ID`** 로 실행할 것.

## 실행

```bash
source /opt/ros/jazzy/setup.bash && source "$MY_WS_DIR"/install/setup.bash

# 1) 노드 단위 (sim 불필요)
ROS_DOMAIN_ID=77 python3 verify_velocity_modifier.py
ROS_DOMAIN_ID=77 python3 verify_velocity_modifier_edge.py
ROS_DOMAIN_ID=77 python3 ab_velocity_modifier.py     # old_ws setup.bash 도 source

# 2) sim 스택
ros2 launch mobile_robot_gz_sim field_stack.launch.py headless:=False
python3 verify_abort_reset.py                        # A + A2 + B
python3 verify_bt_timeout_wiring.py                  # Timeout 배선
python3 verify_bt_timeout_wiring.py \
    --bt $PWD/../../behavior_trees/verify/timeout_reentry_test.xml --msec 6000

# 3) 롱런 (/move_command 직접 발행 - winros_bridge 를 건너뛴다)
python3 ../move_command_longrun_test.py --loops 0 --on-abort retry
python3 soak_sampler.py --interval 30 > soak.csv 2> soak_alerts.log

# 4) 롱런 (현장 진입점부터 - 아래 "관제 서버까지 태우기" 참고)
ros2 launch mobile_robot_gz_sim field_stack.launch.py \
    headless:=False with_winros_bridge:=True
sudo ip netns exec fleet python3 fake_fleet_server.py --loops 0 --on-abort retry
sudo ip netns exec fleet python3 verify_abort_reset_udp.py
sudo ip netns exec fleet python3 verify_pause_resume_udp.py
sudo ip netns exec fleet python3 verify_fleet_neighbor_udp.py \
    --neighbor -3.0 0.0 --neighbor-id 1     # id 는 self 보다 작아야 양보한다
```

## 09-28 관제 우선 검증 (OP · NS · RR)

09-28 현장 사고(이적재 뒤 출발 시 fleet unwedge 후진)와 현장 이상 2(정적 replan 재시도 누적 → cancel)에 대한 amhs 수정을 sim 에서 확인한 도구와 문서다.
- **OP:** fleet_decision 관제 명령 우선. 상태별 기동 허가, 즉시 회수, operator pause 중 판단 정지, 불허면 부수 효과 없음(`_op_may`).
- **NS:** nav_stuck_manager 가 operator pause 동안 무진전 시계를 멈춘다.
- **RR:** 정적 replan 재시도를 새 명령·goal 종료 때 초기화한다. 해제 지점에서 2.0 m 벗어나면 새 상황으로 본다.

| 문서 | 내용 |
| --- | --- |
| [`FLEET_V2_FIELD_ISSUE_0928.md` (비공개)] (비공개) | 현장 사고 분석과 OP 설계 |
| [`FLEET_STATIC_RETRY_RESET_0928.md` (비공개)] (비공개) | 현장 이상 2 분석과 RR |
| [`OP_SIM_VERIFY_PLAN.md` (비공개)] (비공개) / [`OP_TEST_SCENARIOS_0928.md` (비공개)] (비공개) | 하네스 준비(H0~H6)와 시험 계획 L1~L5·판정 지표 |
| [`OPEN_ITEMS_0928.md` (비공개)] (비공개) | 시험 중 나온 미결 4건 (1·4번 적용, 2번 수정 안 함, 3번 관제 확인 대기) |
| [`OP_L2D_REPLAN_ANALYSIS_0928.md` (비공개)] (비공개) | 걸친 장애물 옆 replan 반복 실패 분석 (보류, 재현 조건 포함) |
| [`CHANGE_STATUS.md` (비공개)] (비공개) | 판별 결과 (09-28 항목들) |

**단위 시험** (`amhs_tests/`, sim 불필요). 도는 sim 과 섞이지 않게 **`ROS_DOMAIN_ID=98`** 로 돌린다. 기본 대상은 설치된 amhs 모듈(현행)이다.

| 시험 | 대상 | 대상 바꾸기 |
| --- | --- | --- |
| `test_operator_priority_units.py` | OP 상태별 허가·회수·시계 동결 (31) | — |
| `test_op_announce_units.py` | 불허 기동이 공지·pause·시도 횟수를 쓰지 않는가 (`_op_may`) | `FDN_MODULE=<파일>` |
| `test_static_retry_reset_units.py` | RR (새 명령·goal 종료 초기화, 2.0 m 새 상황) | `FDN_MODULE=<파일>` |
| `test_nav_stuck_op_pause.py` | NS 시계 정지 (5) | `H0_NODE_FILE=<파일>` |
| `test_nav_stuck_pause_log_units.py` | 짧은 pause 로그 수준 | `NS_MODULE=<파일>` |
| `amhs_verify_fleet_v2_units.py` / `amhs_verify_retreat_v2_units.py` | v2 판정·후진 회귀 (124 / 89) | — |
| `test_cmd_node_suite.py` / `test_b1_navigation_manager.py` | navigation_manager_cmd_node (계획 `amhs_tests/CMD_NODE_TEST_PLAN.md` (비공개)) | — |

```bash
cd amhs_tests && source /opt/ros/jazzy/setup.bash && source "$MY_WS_DIR"/install/setup.bash
export ROS_DOMAIN_ID=98 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=$AMHS_DIR/assets/dds/cyclonedds_participant.xml
for t in test_operator_priority_units test_op_announce_units test_static_retry_reset_units test_nav_stuck_op_pause \
         test_nav_stuck_pause_log_units amhs_verify_fleet_v2_units amhs_verify_retreat_v2_units; do python3 $t.py | tail -1; done
```

시험용 설정 사본 (amhs 원본을 건드리지 않고 계획의 POLICY 칸 `v1@<파일>` 로 쓴다):
- `fleet_decision_op_off.yaml`: OP 끔, 대조군.
- `fleet_decision_hooks.yaml`: `test_hooks_enable` 켬, S12.

sim 통합 시험(하네스 `SIM_OPS=1`, `op_check.py`, 시나리오 모드)은 [`harness/multi/README.md`](harness/multi/README.md) 의 "관제 운영 흉내" 절에 있고, 계획 목록과 결과는 [`harness/multi/experiments/README.md`](harness/multi/experiments/README.md) 에 있다.

## 관제 서버까지 태우기 (winros_bridge 포함)

`/move_command` 를 직접 쏘면 현장 진입점과 그 위의 바이너리 패킷 인코딩, seq 처리,
monitoring 복귀 경로가 통째로 빠진다. `fake_fleet_server.py` 는 그 구간을 메운다.

**왜 network namespace 가 필요한가**: winros_bridge 는 UDP 를 "같은 포트로 bind + send"
하는 대칭 구조라, 한 호스트에서 관제 서버와 포트가 겹친다(SO_REUSEADDR 도 안 쓴다).
namespace 를 나누면 현장 config 의 IP 를 그대로 두고 실제 UDP 경로를 태울 수 있다.

```bash
sudo apt-get install -y iproute2      # 컨테이너 안에서만
sudo ip netns del fleet 2>/dev/null; sudo ip link del veth-amr 2>/dev/null
sudo ip netns add fleet
sudo ip link add veth-amr type veth peer name veth-fleet
sudo ip link set veth-fleet netns fleet
sudo ip addr add 10.249.0.15/24 dev veth-amr && sudo ip link set veth-amr up
sudo ip netns exec fleet ip addr add 10.249.0.14/24 dev veth-fleet
sudo ip netns exec fleet ip link set veth-fleet up
```

  host(기본 ns) 10.249.0.15 = winros_bridge (config 의 `my_ip` — amhs 기본 config 는 현장 주소이므로 이 값으로 만든 config 를 준다)
  netns "fleet" 10.249.0.14 = 가짜 관제 서버 (config 의 `server_ip`)

### 프로토콜 (winros_bridge 소스에서 확인 + 실측)

  헤더 10B : `type_id(2)` + `"AMR"(3)` + `machine_id(3)` + `message_id(u16 LE)`
             `checkHeader` 는 `"AMR"` 세 글자만 검사한다. 로봇->서버는 `"99ROS001"`.
  `DRIVING_CMD_INFO`(8015) : 인자 8005B = `goal_cnt(u32)` + `cmd_seq_num(u8)`
             + 250 x `[x(f64) y(f64) theta(f64) from_node(u32) to_node(u32)]`
             **구조체 `DrivingGoalData` 선언 순서(from,to,pose)와 파서가 읽는 순서
             (x,y,theta,from,to)가 다르다. 파서 기준으로 써야 한다.**
  `DRIVING_PAUSE/RESUME/STOP`(8017/8018/8019) : 인자 1B(seq)
  `DRIVING_RESET`(8039) : 인자 **0B**. `MESSAGE_LENGTH` 에 항목이 없어 `std::map` 의
             `operator[]` 가 0 을 만들어낸다 -> args 가 복사되지 않아 reset seq 는
             항상 0 으로 ROS 에 전달된다.
  `STATUS`(8000) : **서버가 요청해야 응답한다** (`handler_list_[STATUS]=statusHandler`).
             주기 발행이 아니다. 응답 60B 배치(실측):
               byte34 bit0 activation / bit1 driving / bit2 path_search / bit3 pause
                      bit6 destination_reached / bit7 obstacle_detected
               byte35 bit0 abnormal_stop / bit2 recovery / bit5 driving_abort
               36..39 current_node_id(u32), 40..43 next_node_id(u32)
               44..47 distance_remaining(f32), 48..49 poses_remaining(u16)
               50 cmd_seq_num(u8), 56..59 error_code(u32)

`field_stack.launch.py` 에 `with_navigation_manager:=False` 를 주면 navigation_manager 만
빼고 띄울 수 있다. 그 자리에 변경 전 버전을 수동으로 올려 A/B 하기 위한 것이다.

## 함정

### 측정을 오염시키는 것 (전부 실제로 걸렸던 것)

| 함정 | 증상 | 대처 |
| --- | --- | --- |
| **잔여 프로세스** | 측정 총계가 실행마다 커진다 | `ros2 run` 으로 띄우지 말 것(래퍼만 죽는다). 실행파일 직접 + `start_new_session` + `killpg` |
| **`pkill` 자기살해** | 명령이 exit 144 로 죽는다 | `pkill` 과 기동을 **다른 호출로 분리**. 같은 줄의 평문이 패턴에 걸린다. 정리는 스크립트 파일로 빼는 편이 안전하다 |
| **정리 스크립트가 호출한 셸을 죽인다** | 스크립트로 뺐는데도 exit 144 | `$$` 만 빼면 모자란다. **부모 셸의 명령줄**에 같은 경로 문자열이 있으면 그것도 매칭된다. `stopall.sh`/`stopfleet.sh` 는 이제 `/proc/<pid>/stat` 으로 **조상 전체**를 제외한다 |
| **`set -u` + ROS `setup.bash`** | 스크립트가 로그 한 줄 없이 즉시 끝난다 | ROS setup 이 미설정 변수를 참조해 `set -u` 에서 죽는다. 기동 래퍼에는 `set -u` 를 쓰지 말 것 |
| **netns 안 관제는 root** | cwd 기준 정리 스크립트에 안 걸려 살아남고, 다음 기동이 `Address already in use` 로 죽는다 | 경로 패턴으로 따로 잡고 `sudo kill` 할 것 |
| **launch 를 백그라운드 작업의 자식으로 띄움** | 작업이 정리되면 스택까지 같이 죽는다 | `setsid nohup <script> < /dev/null &` 로 세션에서 분리 |
| **launch 가 노드를 자동 재기동** | 파라미터를 바꾸려 단독 인스턴스를 띄우면 같은 이름 노드가 2개가 되어 측정이 오염된다 | `field_stack.launch.py` 가 죽은 노드를 다시 띄운다. yaml 을 바꾸고 노드를 죽여 재기동시킬 것 |
| **`nstat` 의 `UdpRcvbufErrors`** | 같은 조건인데 구간마다 0 ~ 분당 1,096 으로 널뛴다 | **호스트 전체 카운터**다. 다른 컨테이너의 ROS/DDS 트래픽이 섞여 특정 노드에 귀속시킬 수 없다. `/proc/net/udp` 의 **소켓별 `drops` / `rx_queue`** 를 볼 것 |
| **도메인 충돌** | 남의 노드가 섞여 보인다 | 빈 도메인을 골라 쓰고 양방향 확인 |
| **루프백 DDS 격리 불가** | 노드 35개 중 25개만 발견, 프로세스는 멀쩡 | `lo` 에 MULTICAST 없음. 도메인 분리로 대체 |
| **`comm` 15자 절삭** | 노드가 죽은 줄 오진 | `cartographer_no`, `navigation_mana` |
| **`--symlink-install` 잔재** | 삭제/개명된 파일의 깨진 심볼릭 | `find install -xtype l` |
| **netns 무효화** | `setting the network namespace "fleet" failed: Invalid argument` | 세션마다 재생성 (아래 "관제 서버까지 태우기" 참고) |

### 자극이 걸리지 않아 생기는 가짜 결과

| 함정 | 증상 | 대처 |
| --- | --- | --- |
| **정지 이웃으로는 B-7 이 재현되지 않는다 (AL-1 이후)** | `--hold` 이웃을 세워도 replan 1회로 빠져나감 | 코스트맵에 칠해지므로 플래너가 피해 간다. B-7 재현은 통로를 가로지르는 이동 이웃 `--roam ID:X1:Y1:X2:Y2:SPEED` (`run_b67.sh` 는 ':' 5개면 roam 으로 해석). 상한 도달 자체는 sim 운에 좌우되므로 `verify_agent_replan_cap.py` 로 결정론적으로 검사 |
| **이웃을 여러 대 세워도 한 대만 산다** (09-18 수정됨) | 막으라고 세운 이웃을 로봇이 그냥 통과한다 | **AL-1.** 09-17 까지의 `agent_layer` 는 `/multi_agent_infos` 를 누적하지 않아 **마지막에 온 1대**만 코스트맵에 넣었다. 09-18 에 `machine_id` 별 누적으로 고쳤으니 이제 `--hold` 순서는 무관하다. 다만 **`common_ammr.yaml` 에 없는 id** 는 여전히 그 한 대가 안 칠해진다 (스택 로그 `No footprint data found in YAML`) |
| **`robot_ids` 에 없는 machine_id** | 이웃이 한 대도 안 칠해진다 | 그 id 가 마지막 슬롯을 차지하면 `getFootprintForAgent` 가 빈 값을 주고 그대로 끝난다. `[WARN] No footprint data found in YAML for machine_id N` 을 로그에서 찾을 것 |
| **"클리어런스" 로 막을 자리를 고름** | 벽을 옆에 낀 개활지를 좁은 통로로 착각한다 | 클리어런스(가장 가까운 벽까지)가 아니라 **진행방향에 수직인 통로폭**을 봐야 한다. `path_clearance.py` 의 `cross_width` |
| **판정식에 자극 성립 여부가 없음** | 아무 일도 안 일어났는데 통과 | 차단/잠금이 실제로 걸렸는지 먼저 확인하고, 아니면 **`[SKIP]`** 으로 낼 것. `verify_hit_ordering.py` 가 이 형태다 |
| **이웃/장애물을 경로 계획 전에 주입** | 충돌이 아예 안 생긴다 | 플래너가 처음부터 피해 간다. **주행이 경로에 올라탄 뒤** 주입할 것 |
| **IDLE 에서는 goal 점유 판정 안 함** | 상자를 놓아도 `goal_occ` 가 계속 False | `path_validator` 가 `is_robot_in_driving_state_` 아니면 `publishSafeStatus()` 로 조기 반환. **주행 중에만 관측 가능** |
| **기록 파일 경로 불일치** | 통지가 멀쩡한데 전부 NG | 경로를 인자로 받고 **신선도 가드**를 둘 것(2분 넘은 파일이면 중단) |
| **기동 경합(map TF 없음)** | `waiting ... goals are occupied!` 150초 | `stack_ready.py` 먼저 |
| **고정 박스는 진동을 못 만든다** | 깜빡임 대신 끊김 없는 차단만 나온다 | sim costmap 은 안정적이다. `wiggle_box.py` 로 검출 경계 안팎을 왕복시킬 것. 실측 경계: footprint 반폭 0.315 + 박스 반폭 0.15 = **0.465** (0.40~0.46 검출, 0.48 깜빡임, 0.55 미검출) |
| **다중 agent hit 은 잘 안 생긴다** | 충돌 메시지의 `machine_id` 가 항상 1개 | `compare_agent_mask: true` 면 주행 판정이 `findNearestAgent`(최근접 1대)를 타서 구조적으로 1개다. `whoCoversPoint` 는 그 플래그가 false 이거나 goal 점유 경로에서만 쓰인다 |

### 그 밖


- **sim params 는 현장 `run_amr_bringup.launch.py` 와 같은 신원 덮어쓰기를 거쳐야 한다.**
  현장은 `nav2_params.yaml` 을 그대로 쓰지 않고 `common_ammr.yaml` 을 읽어
  `self_machine_id` / `self_type_id` / `robot_ids` / 로봇별 블록을 재귀적으로 덮어쓴다.
  `make_sim_params.py` 가 이 단계를 수행한다. 빠뜨리면 `agent_layer.self_machine_id` 가
  파일값(1) 로 남아 `my_machine_id`(2) 와 어긋나고, `AgentLayer::isSelf()` 가
  1번 로봇을 자기 자신으로 판정해 **통째로 건너뛴다**. 그 상태에서는 이웃을 1 m 옆에
  주입해도 agent costmap 이 전부 0 이라 다중로봇 조정을 sim 에서 검증할 수 없다.
  확인:
  ```bash
  ros2 param get /global_costmap/global_costmap agent_layer.self_machine_id   # = my_machine_id
  ros2 param get /path_validator_node self_machine_id
  ros2 param get /fleet_decision_node my_machine_id
  ```
  셋이 모두 `common_ammr.yaml` 의 `my_machine_id` 와 같아야 한다.

- **이웃 주입 시 우선권 방향에 주의.** 양보 여부는 `machine_id` 우선권으로 갈린다.
  self=2 기준 실측: 이웃 id=3 이면 내가 우선이라 **그냥 통과**하고,
  이웃 id=1 이면 **양보해서 정지**한다. "안 멈춘다" 가 곧 결함은 아니다.

- **`common_ammr.yaml` 에 로봇을 추가해도 등록이 안 됐었다 (CFG-1, 09-18 수정됨).**
  현장 launch 와 sim 의 복제(`make_sim_params.py`, `field_stack.launch.py`) 모두 params 에
  **이미 있는 키만** 덮어쓰는 구조였다. 지금은 `robot_ids` 를 가진 노드 아래에 모든
  로봇 블록을 삽입한다. sim 쪽 두 파일은 현장 launch 의 복제이므로 **현장 launch 를
  바꾸면 같이 바꿔야** 한다. 등록 확인:
  `ros2 param get /global_costmap/global_costmap agent_layer.AMMR_2P_TRAY15.machine_id`.
- **sim 의 Python 노드 CPU 는 `/clock` 비용이 얹혀 있다.** `use_sim_time` 이면 rclpy 가 gz 시계
  토픽(333 Hz)마다 깨어나 wait-set 을 다시 만든다. 빈 노드도 7.5 %(wall 0.7 %). 현장에는
  `/clock` 이 없으므로 sim 에서 잰 Python 노드 CPU 를 그대로 현장 추정에 쓰면 5~7 포인트
  과대평가다. 프로파일은 `~/.local/bin/py-spy record -p <pid> -d 60 -f raw --nonblocking`.
- **기록기 마커는 서로 배타적이어야 한다.** `LOG_MARKERS` 는 첫 매칭에서 끊는다. "소식 끊김" 처럼
  여러 노드가 같이 쓰는 문구를 패턴으로 두면 전부 앞 항목으로 귀속돼 다른 항목이 SKIP 으로
  찍힌다 (B-5 pv 가 두 롱런 내내 그랬다). 노드별 접두사(`[on_agents]`, `[agents]`, `[AgentLayer]`)로 구분.
- **복수대 첫 기동 함정 7개** (브리지 yaml 규약, 월드 분리 시 메시 경로, rcl 파라미터 우선순위
  — 노드 이름 명시 항목이 `/**` 를 파일 순서와 무관하게 이김, AMCL 지도 원점, 로봇이 올려보내는
  경로의 inf/1e308, 죽은 릴레이의 포트 점유, `pgrep -f` 앵커) 는 `harness/multi/README.md` 에.
- **노드를 이름으로 죽이지 말 것 (`pkill`/`pgrep -f <노드명> | xargs kill`).** 도메인 88 에서
  단독 점검용으로 띄운 것을 정리하다가 도메인 43 스택의 `path_validator_node` 까지 같이
  죽였다(스택 로그에는 `process has finished cleanly` 로만 남아 눈치채기 어렵다).
  단독 점검은 `setsid` 로 띄우고 **프로세스 그룹**(`kill -TERM -<pgid>`)으로 정리하거나,
  `/proc/<pid>/environ` 의 `ROS_DOMAIN_ID` 로 걸러서 죽일 것.
- **netns `fleet` 은 컨테이너/세션이 바뀌면 다시 만들어야 한다.** 묵은 것이 남아 있으면
  `ip netns exec` 가 `setting the network namespace "fleet" failed: Invalid argument` 로
  즉시 죽고, `setsid nohup … &` 뒤라 로그를 열어 보기 전에는 모른다. veth 까지 다시
  만드는 명령은 위 "관제 서버까지 태우기" 절에 있다.
- **주입한 이웃은 gz 에 실체가 없다.** 라이다에는 안 잡히고 agent_layer 가 costmap 에
  칠하는 것만으로 동작한다. 그래서 agent_layer 가 죽어 있으면 아무 반응이 없다.

- **bt_navigator 는 직전에 로드한 BT 파일명과 같으면 트리를 다시 읽지 않는다.**
  검증 트리를 고쳐도 반영되지 않으므로 매번 고유 경로로 복사해서 넘겨야 한다
  (`verify_bt_timeout_wiring.py` 가 그렇게 한다).
- **앞선 goal 이 살아 있으면 다른 BT 로의 선점이 거부된다**
  (`Preemption request was rejected since the requested BT XML file is not the same`).
  검증 전에 `/stop_command` 로 비운다.
- `FollowPath` 에 `goal_checker_id` / `progress_checker_id` 를 안 주면 controller_server 가
  즉시 abort 한다. 사용 가능한 이름은 `nav2_params.yaml` 의
  `goal_checker_plugins` / `progress_checker_plugins` 참고.
- winros_bridge 는 `STATUS` 를 스스로 밀지 않는다. 관제 쪽에서 주기적으로 요청해야
  로봇 상태가 갱신된다. 요청을 멈추면 상태가 그대로 멈춘 것처럼 보인다.
- cmd_vel 을 페이싱 없이 몰아넣으면 구독 큐(KEEP_LAST 10)가 넘쳐 유실된다. 그건 QoS 의
  성질이지 콜백 그룹의 문제가 아니다. 실제 컨트롤러 주기는 **20 Hz** 이므로 그 기준으로
  배수를 잡아 측정할 것.
- **gz sim 이 일시정지되면** `use_sim_time` 때문에 모든 ROS 타이머가 멈춘다.
  `gz service -s /world/depot/control --req 'pause: false'` 로 푼다.
- **STATUS 의 `cmd_seq` 는 1바이트**라 seq>255 가 잘려 매칭에 실패한다. seq 는 1~250 으로.
- **로봇 위치가 시험 간 이어진다.** 남은 거리가 2 m 미만이면 주행 판정이 안 되므로
  매 시험 앞에 home/reset 을 넣는다.
- **launch stdout 로그를 파싱하지 말 것.** 줄이 쪼개져 가짜 간격이 나온다. `/rosout` 을 쓴다.
- **포그라운드로 launch 하지 말 것.** 2분 타임아웃에 프로세스 그룹째 죽는다.

## obstacle_manager.py — gz 실물 장애물

롱런을 open space 에서 돌리면 경로가 너무 쉬워 회피/재계획 로직이 거의 안 밟힌다.
이 스크립트가 gz 월드에 실제 상자를 만들어 라이다 → costmap → 회피까지 태운다.
`fake_fleet_server.py --neighbors` 의 주입 이웃(가상)과 **함께** 쓰는 것을 전제로 한다.

```bash
python3 obstacle_manager.py              # 정적 4 + 동적 3, Ctrl-C 로 정리 후 종료
python3 obstacle_manager.py --static-only
```

배치 원칙과 실측으로 얻은 제약:

- **좌표계.** gz 월드 좌표 = map 좌표 + `(5.8628, 0.1704)`, 회전 없는 평행이동이다.
  이걸 빼먹으면 상자가 5.9 m 옆에 생겨 "라이다가 새 모델을 못 본다" 는 잘못된 결론에
  이른다. 라이다는 정상적으로 본다 (실측: 3.1 m 앞 상자에서 global costmap 비용 100).
- **웨이포인트에서 최소 2 m.** 목표점 옆에 두면 팽창 비용이 목표 셀을 덮어 도착 판정이
  안 되고 로봇이 그 자리에 갇힌다 (실측: P5 에서 1.1 m 지점에 두자 4 분 정지).
  `MIN_WAYPOINT_GAP` 으로 강제한다.
- **구간 분산.** 한 구간에 몰면 그 구간만 병목이 되어 다른 구간 데이터가 안 쌓인다.
  정적/동적을 P2>P3, P3>P4, P4>P5, P5>P6, P6>P7, P1>P2 로 나눠 걸었다.
- **동적 장애물 크기는 로봇(0.63 m) 이하.** 그 이상은 통로를 완전히 막아 회피가 아니라
  실패가 된다. 세 개를 0.60 / 0.45 / 0.30 으로 다르게 둬 크기별 반응을 함께 본다.
- **상자가 로봇을 통과하지 않게 한다.** `set_pose` 는 물리를 무시하고 순간이동시키므로
  그냥 두면 로봇을 뚫고 지나간다. 목표 위치가 로봇에서 `hold_dist(size)` 안이면 그 틱은
  옮기지 않고 로봇이 비킬 때까지 기다린다. 스폰 때도 같은 검사를 한다.
- **`ros2 run ros_gz_sim create` 는 쓰지 않는다.** 생성은 성공해도 노드가 종료되지 않고
  매달리는 경우가 있다(실측 40 s 초과). `gz service /world/<w>/create` 를
  `sdf_filename` 으로 직접 부르면 즉시 돌아온다.
- **`gz model --list` 는 느리다.** 월드 전체 state 를 받아오므로 15 s 를 넘길 수 있다.
  이걸 짧은 타임아웃으로 스폰 성공 판정에 쓰면 멀쩡한 배치를 실패로 읽는다.

## navigation_manager 변경 검증

```bash
# 관제 대역(netns fleet)에서 회귀 11항목
sudo -E ip netns exec fleet python3 verify_navigation_manager.py
# 재라우팅 스트레스 (데드락/누수)
sudo -E ip netns exec fleet python3 stress_reroute.py 40
# 정지 취소 중 재라우팅이 겹치는 20 ms 창 (ROS 직접 주입)
python3 verify_stop_reroute_race.py 0.004
# 무작위 혼합 부하 + 불변식 감시 (분 단위)
sudo -E ip netns exec fleet python3 soak_navigation_manager.py 25
# 남은 두 경합 창 (둘 다 아직 재현되지 않음)
python3 verify_stop_vs_arrival.py 10 0.18      # 정지 vs 도착
python3 verify_double_goal_window.py 0.003     # accept 이전 창
```

내부 `/stop_command` 주입은 `nm_probe_ros.py` 를 먼저 띄워야 한다
(트리거 파일 `nm_trigger` 에 값을 쓰면 그 값으로 1회 발행하고 파일을 지운다).

함정 세 가지 — 전부 실제로 걸렸던 것이다.

- **STATUS 는 관제가 요청해야 갱신된다.** `driving`/`dist` 만 보고 "주행 시작"을 판정하면
  직전 시험의 오래된 스냅샷에 걸린다. **`seq` 일치까지 확인**해야 한다.
- **시험 사이에 로봇 위치가 이어진다.** 매번 같은 목표로 보내면 남은 거리가 2 m 미만이 되어
  주행 시작 조건이 영영 성립하지 않는다. 각 시험 앞에서 `home()` 으로 P1 복귀시킬 것.
- **정지 취소는 20 ms 만에 끝난다.** "정지 진행 중에 새 move" 를 관제 UDP 경로로는
  재현할 수 없다. 그 분기만 `verify_stop_reroute_race.py` 로 ROS 에 직접 발행해 잰다.

### 재현되지 않은 경합 두 가지

코드상 존재하지만 sim 에서 재현하지 못했다. 현장에서 비슷한 증상이 보이면 여기부터 볼 것.

- **정지 vs 도착.** `_move_result_callback` 은 결과가 `CANCELED` 일 때만
  `/nav_stop_complete` 를 보낸다(원본 761-762행). 정지를 걸었는데 goal 이 `SUCCEEDED`
  또는 `ABORTED` 로 끝나면 `_stop_in_flight` 만 조용히 내려가고 통지는 나가지 않는다.
  fleet_decision 은 그 통지를 기다리며 충돌 처리 4경로를 멈춘다.
  → `verify_stop_vs_arrival.py` 로 0.45 m / 0.18 m 지점에서 **18회 시도, 전부 통지 나옴.**
  취소가 도착보다 항상 빨랐다.
- **accept 이전 창.** `send_goal_async()` 와 `Accepted goal` 사이(실측 4~6 ms)에는
  `_goal_handle` 이 None 이라 새 move 가 overlapped 로 잡히지 않는다. 두 goal 이 함께
  나가면 먼저 끝난 쪽의 result 콜백이 살아 있는 goal 의 핸들을 지울 수 있다.
  → `verify_double_goal_window.py` 로 3 ms / 20 ms 시도. **둘 다 안 열린다** —
  `move_command` 가 `MutuallyExclusive` 그룹이라 앞 콜백이 goal accept 뒤에 반환하기
  때문이다(로그: `Accepted goal` 136.260 → 다음 `move_callback` 136.261).

## 함정 4 — pause 는 goal 이 끝나도 안 풀린다

`controller_server` 의 `pause_flag_` 는 `/nav_pause_flag` 콜백에서만 쓰인다
(`amr_controller/src/controller_server.cpp:709` 가 **유일한 쓰기**). goal 시작·종료·취소
어디서도 초기화되지 않는다. 그리고 `false` 를 내보내던 곳은 관제 RESUME 하나뿐이었다.

- BT 의 `InitSequence` 가 goal 마다 내보내는 것은 `/controller_pause_flag` 로 **토픽이 다르다.**
- `nav_safety_manager` 는 이 토픽을 쓰지 않는다 (SICK PLC 안전영역을 `SetArea` 서비스로 바꾼다).
  즉 `/nav_pause_flag` 발행자는 관제 경로뿐이다.

그래서 `PAUSE -> STOP(취소) -> 새 MOVE` 에서 RESUME 이 빠지면 컨트롤러가 `computeControl`
의 pause 분기에 걸려 0 속도만 계속 낸다. **관제는 이걸 STATUS 로 감지할 수 없다** —
실측에서 121샘플 내내 `driving=True` 인데 `distance_remaining` 은 1도 줄지 않았다.

`verify_pause_latch_udp.py` 가 이 순서를 관제 경로로 재현한다. 판정은 STATUS 의
`distance_remaining` 감소량으로 한다(`driving` 비트는 이 결함에서 거짓으로 참이 된다).

### 래치 관측은 netns 밖에서

`verify_pause_latch_udp.py` 는 관제 대역(netns `fleet`)에서 도는데 그 안에는 domain 88 의
DDS 가 보이지 않는다. `ros2 topic echo` 를 그 안에서 부르면 무조건 `None` 이 나온다.
래치 값은 호스트에서 `nav_pause_flag_recorder.py` 를 같은 시간대에 돌려서 얻는다.

`/nav_pause_flag` 는 TRANSIENT_LOCAL 이라 **늦게 붙는 구독자**(= 재기동한
`controller_server`, 구독은 `on_configure` 에서 생성)가 마지막 값을 받는다. domain 77 실측:

| 상황 | TRANSIENT_LOCAL 구독 | VOLATILE 구독 |
| --- | --- | --- |
| 마지막 발행이 `true` | `True` 수신 → pause 유지 | 못 받음 → false 로 기동 |
| `true` 뒤 `false` | `False` (depth 1) | 못 받음 |
| `true` 뒤 **발행자도 죽음** | 못 받음 | 못 받음 |

마지막 줄이 중요하다. 래치 캐시는 **발행자 프로세스 안에** 산다. `field_stack.launch.py` 의
navigation_manager 는 `respawn=True, respawn_delay=10.0` 이라, 그게 한 번 죽으면 관제는
pause 라고 믿는데 컨트롤러는 아무것도 못 받는다. TRANSIENT_LOCAL 로는 이 방향을 못 막는다.
