# fleet_policy_v2 — 조정 정책 v2 실험군 (sim 전용)

`src/amhs` 는 손대지 않고(대조군) 필요한 두 노드만 이 폴더에 복제해 정책 v2 를 넣었다.
설계 근거는 `mobile_robot_gz_sim/scripts/verify/FLEET_DECISION_POLICY_PROPOSAL.md` (비공개),
A/B 결과는 같은 폴더 `CHANGE_STATUS.md` (비공개) 8장.

| 패키지 | 원본 (amhs/software) | 실행 파일·노드 이름 | 바뀐 것 |
| --- | --- | --- | --- |
| `multi_agent_behavior_v2` | `multi_agent_behavior` | `fleet_decision_node` (동일) | `fleet_decision_node.py` 에 `[V2]` 표시 블록, `config/fleet_decision.yaml` 뒤에 v2 파라미터 |
| `replan_monitor_v2` | `replan_monitor` (path_validator 만) | `path_validator_node` (동일) | `[V2 M-6]` 자기 발자국 안 **정적** lethal 무시 + 파라미터 2개 |
| `multi_agent_nav2_v2` | `navigation/amr_navigation2/multi_agent_nav2` | costmap 플러그인 `multi_agent_nav2_v2::AgentLayer` | **시간 인지형 경로 튜브**: 상대 속도(자세 이력)×`tube_horizon_sec`(4 s) 만큼만 칠하고, 정지 상대는 몸체만. `field_stack.launch.py agent_layer:=v2` (하네스 `LAYER=v2`, 큐 POLICY 칸 `v2l`) |

복제 시점의 원본 해시는 `SOURCE_HASHES.txt`. amhs 가 그 뒤 바뀌면 `diff` 로 v2 변경분만 골라 옮긴다:

```
diff -u $AMHS/software/multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py \
        multi_agent_behavior_v2/multi_agent_behavior_v2/fleet_decision_node.py
diff -u $AMHS/software/replan_monitor/src/path_validator_node.cpp replan_monitor_v2/src/path_validator_node.cpp
```

## 전환

`field_stack.launch.py policy:=v1|v2` (기본 v1 = amhs). 복수대 하네스는 `POLICY=v2 bash launch_multi.sh ...`.
노드·토픽 이름이 같으므로 스택의 나머지(BT, navigation_manager, velocity_modifier, winros_bridge)는 그대로다.
v1 과 v2 를 같은 로봇에 동시에 띄우지 않는다.

`fleet_decision.yaml` 의 `v2_enable: false` 면 v2 코드가 있어도 v1 과 같은 결정을 낸다 (복제 자체의 회귀 확인용).

## v2 가 v1 과 다른 점 (fleet_decision_node.py)

관제 독립: 자기 경로는 `/plan_truncated_short`, 자기 자세는 TF, 이웃 속도는 **자세 이력**으로 추정한다
(현장 winros_bridge 는 이웃 twist 를 0 으로 채우므로 v1 의 "정지/주행" 판정은 사실상 항상 정지였다).
관제가 자기 레코드를 주든, edge 예약을 하든 같은 규칙으로 동작한다.

| 항목 | v1 | v2 |
| --- | --- | --- |
| 주행 중인 상대에게 막힘 (교차·대향) | 정지 2 s → replan (우선 측), 정지 150 s (양보 측) | **감속 대기** 0.1 m/s (충돌점 0.9 m 안이면 정지). 우선 측 30 s / 양보 측 150 s 뒤 정지+replan |
| 같은 방향 호송, 선두 주행 | TYPE_2 정지 100 s (실제로는 판정 불가라 TYPE_10/12) | **속도 맞추기** velocity_modifier 제한 = 선두 속도 × 0.9 (최소 0.1) |
| 같은 경로 판정 | 시작→끝 벡터 내적 (모서리에서 깨짐) | 내 경로점 중 상대 튜브(0.6 m) 안·같은 방향(60°) 비율 ≥ 0.5 |
| 정지한 상대 | phase 가 immobile 목록이면 TYPE_11, 아니면 id 비교 | **분류**: immobile(즉시) / yielding(PAUSE 등, 60 s) / working(ARRIVED·LOADING 등, 60 s) / moving |
| 우선 로봇이 PAUSE 이고 그 경로가 내 발자국을 지남 | 150 s 대기 | **상호 차단** → 10 s 뒤 내가 replan 으로 비켜준다 (PIBT 우선순위 상속) |
| 우선순위 | machine_id 고정 | id + **aging**: PAUSE 로 60 s 단위 더 오래 기다린 쪽이 우선 (최대 2단계). 양보 중 5 s 마다 재평가 |
| 정적 상한 추적 | 5 s 창 밖이면 다른 상황 | 창 밖이라도 **같은 자리(0.3 m)** 재차단은 같은 상황 (M-11) |
| 무진전 | 없음 (관제 goal_timeout 600 s) | DRIVING 계열에서 0.3 m 안 **300 s** → STOP 보고 |
| 교차 동시 도착 | 없음 (validator 가 상대 몸체를 경로 위에서 볼 때 HIT, 0.7 m 대면까지 감) | **예측 감속**: 내 경로·상대 경로가 0.8 m 안에서 만나고 둘 다 8 s 안에 닿으며 시차 < 3 s 면 낮은 쪽이 HIT 전에 감속 (S8 2차 교착 대책) |
| 상대가 나 때문에 못 움직임 (M-8, 경로 HIT 없음) | 150 s 대기 | 우선 로봇이 내 옆 1.5 m 에서 10 s 이상 정지·회복이면 내가 replan 으로 비켜줌 |
| 정지한 상대가 **내 goal 위** | 2 s replan 반복 (플래너 실패 → BT recovery) | replan 없이 분류 시간(60 s) 대기. **마지막 goal** 이면 100 s 뒤 STOP 보고(현행 last-goal 규칙과 동일) |
| 대면 교착 (몸체 < 1 m, 서로 replan 만) | 없음 (릴레이/관제 timeout 이 유일한 탈출) | **후진 양보** 1 m: 낮은 쪽(상호 차단) 또는 goal 점유 대기 중 그 점유 로봇이 내 앞 1.5 m 에서 10 s 이상 못 움직일 때 (`yield_backoff_*`, sim 에서만 켬) |
| 속도 명령 되돌리기 | — | `/velocity_modifier/control` 을 엿봐 외부(관제·하네스)가 건 마지막 제한을 기억했다 복원 |

바뀌지 않은 것: 마지막 goal 점유(100 s → STOP), goal 점유 제거 신호(10/15/20/25 s), B-7 상한(30), reroute 분기(TYPE_3/5~8).

## path_validator_node.cpp 의 변경 (M-6)

Narrow-phase 에서 lethal 셀이 **현재 자세의 자기 발자국(+0.05 m)** 안이면 세지 않는다
(`ignore_static_hit_in_self_footprint`, `self_footprint_margin_m`). 벽에 붙은 채 로컬라이제이션 오차로
자기 발자국이 lethal 에 걸리면 replan 으로는 영영 못 풀고(출발점이 막힘) Nav2 가 스스로 빠져나와야 한다.

## 단위시험

```
source install/setup.bash
ROS_DOMAIN_ID=99 python3 mobile_robot_gz_sim/scripts/verify/verify_fleet_v2_units.py
```
속도 추정, 정지 분류, 같은 경로 겹침(호송/대향/교차/모서리), 상호 차단, aging, 결정 트리 7경우, 속도 명령 복원, 교차 예측 감속 4경우 (30/30).

[주의] 관제(릴레이)가 주는 이웃 경로는 10점이다. 같은 경로·상호 차단·예측은 모두 `_agent_future_points()` 로 진행 방향 연장한 경로를 쓴다.

## A/B 프로토콜

같은 스폰·경로·지도·시간으로 v1/v2 를 번갈아 돌리고 `pause_stats.py`(v2 의 SLOW/MATCH 도 센다), `multi_report.py`,
`longrun_watch.py` 로 비교. 지표: 충돌, 전원 잼, 로봇별 무진전 5 분, abort/h, 정지 시간(정지 vs 감속), 완주/h.
시나리오: S8(교차 3대) → S11B(호송) → S13(통로 3대) → S14(4축 4대) → S16(혼합 롱런 40분).

## 관제가 실제로 주는 이웃 데이터 (winros_bridge.cpp `makeAndPublishMultiAgentMsg`, 2026-09-19 확인)

`/multi_agent_infos` 의 MultiAgentInfo 에서 **채워지는 것**: `machine_id`, `type_id`, `current_pose`(격자→map, yaw 는 정수 도), `footprint`(YAML), `status.phase`,
`reroute`, `truncated_path`(궤적 최대 10점, 첫 (0,0) 에서 끊음), `cross_agent_id`(= 관제의 detect_amr_id), `mode`(0x10 → "auto", 그 외 "manual"),
`area_id`, `occupancy`, `transferring`, `re_path_search`. **비어 있는 것**: `current_twist`(항상 0), `current_waypoint`/`next_waypoint`, `pos_std_m`/`yaw_std_rad`.
v2 가 쓰는 것은 machine_id·current_pose·status.phase·truncated_path·mode·reroute 뿐이고, 속도는 자세 이력으로 추정한다. `cross_agent_id`(관제의 detect_amr_id) 는 **2-사이클 검출에 쓴다** (사용자 지시 09-19): 상대의 cross_agent_id 가 나이고 상대가 정지해 있으면
"상대가 나 때문에 막힘" 이 확정 → 우선순위가 낮은 내가 10 s 뒤 비켜준다(replan/BackUp). 0 이면 기하 추정(상대 경로가 내 발자국을 지남, 내 옆에서 정지)으로 폴백.
[주의] 로봇이 관제에 올리는 것은 obstacle/pause 비트뿐이라 관제가 detect_amr_id 를 어떻게 정하는지는 미확인. 릴레이는 "obstacle 또는 pause 인 로봇의 전방 ±90° 3 m 안
가장 가까운 로봇" 으로 흉내낸다 (`fleet_relay_server.detect_amr_id_for`). 현장 관제의 규칙을 확인해 릴레이를 맞출 것.

## 후진 양보 = Nav2 `BackUp` 액션 (사용자 지시 09-19)

직접 cmd_vel 을 내던 초기 구현을 behavior_server 의 `backup` 액션 호출로 바꿨다. BackUp 은 로컬 costmap 으로 **후방 충돌을 검사**하며 물러나고, 막히면 ABORTED 를
돌려준다 → v2 는 후진 없이 대기를 계속한다(상대별 1회). 파라미터 `backup_action_name`(backup), `backup_time_allowance_sec`(20), 거리·속도는 `yield_backoff_m/_speed_mps`.
sim 의 behavior_server 는 cmd_vel 을 `cmd_vel_nav` 로 내므로 velocity_smoother → velocity_modifier 를 그대로 거친다.
