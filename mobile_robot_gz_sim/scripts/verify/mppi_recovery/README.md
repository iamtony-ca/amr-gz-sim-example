# recovery MPPI 재현 rig (10-03, 로봇 1대)

사용자 증상: 현장 recovery 에서 **planner 는 경로를 만들었는데 MPPI controller(RecoveryFollowPath1)가 주행을 못 함** —
장애물이 로봇 근처지만 육안으로는 공간이 충분한데 아예 못 움직임 (로그는 104 `Optimizer fail…`→`patience exceeded` 또는 105 `not moved`).
검토 문서: `../MPPI_RECOVERY_REVIEW_1003.md` (비공개).

## 구성
| 파일 | 내용 |
| --- | --- |
| `make_rig_bt.py` | 현장 BT(moduler33, 읽기만)에서 Config + ManeuverSubtree 를 원문 그대로 뽑아 `bt/maneuver_rig_{AB,A,B}.xml` 생성. SubTree 이름 `IntelligentRecovery` → robot_status RECOVERY_RUNNING (velocity_modifier·roi_range_manager 부수효과도 현장과 같음) |
| `maneuver_rig.py` | 판 실행기. 장애물을 gz 참값 기준 로봇 상대 위치에 놓고 → 상대 goal 을 map 으로 바꿔 NavigateThroughPoses(rig BT) → /rosout·/bt_error_code·/plan·/plan_truncated_short·/cmd_vel_nav·참값 자세 기록 → 분류 |
| `summarize.py` | case 별 표 |
| `cases/*.yaml` | 판 목록 (형식은 maneuver_rig.py 머리말) |

MPPI 는 `src/amr-gz-sim-example/recovery_mppi_sim/sim_regulated_mppi_controller` (amhs 원본 복제, 이름만 바꿈) 를 쓴다.
기동 때 `SIM_RECOVERY_MPPI=sim` → RecoveryFollowPath1 만 복제본 (파라미터 값은 현장 그대로). 비우면 amhs 원본 (A/B).
`SIM_NAV2_OVERLAY=<yaml>[,<yaml>]` → 노드 파라미터 deep-merge (튜닝 A/B 용). 둘 다 `mobile_robot_gz_sim/launch/field_stack.launch.py`.

## 실행
```bash
P=~/volume/work/v2_ws/src/amr-gz-sim-example/mobile_robot_gz_sim; H=$P/scripts/verify/harness/multi; R=$P/scripts/verify/mppi_recovery
OUT=~/volume/work/sim_runs/mppi_recov
# 1대 스택 (grid34, 통로 중앙 staging, relay 는 주행 명령 없이)
export POLICY=v1 FLEET_CFG=$P/scripts/verify/amhs_tests/fleet_decision_v2off.yaml MAP=$P/maps/net_grid34.yaml \
  MASK=$P/maps/net_grid34_keepout.yaml WORLD=$P/worlds/net_grid34.sdf MAP_OFFSET="0 0" GZ_GUI=False \
  SIM_BT_THROUGH_POSES=moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml \
  SIM_RECOVERY_MPPI=sim
bash $H/run_ab.sh $OUT/stack_B --robot 1:-10.5:0.0:180 -- --no-drive
# 기동 확인 (약 95 s 뒤): ros2 param get /controller_server RecoveryFollowPath1.plugin → sim_regulated_mppi_controller::MPPIController
cd ~/volume/work/v2_ws && source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=~/volume/work/v2_ws/src/amhs/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
python3 $R/maneuver_rig.py --cases $R/cases/S1.yaml --out $OUT/S1
python3 $R/summarize.py $OUT/S1
# 정리
bash $H/stop_ab.sh $OUT/stack_B
```

## 분류
- 시도(attempt) = controller `Received a goal` 하나. 끝: `OK`(Reached the goal) · `104`(patience) · `104_FIRST`(goal 직후 0.6 s 안 Optimizer fail 시작·이동 <1 cm) · `105`(not moved 0.2 m / 15 s) · `TIMEOUT30`(BT 30 s Timeout cancel).
- 판 결과는 시도 연쇄 (PlanA → PlanB). `MPPI 실패 판` = 계획은 됐는데 104/105/TIMEOUT 이 나온 판. `느림` = OK 인데 0.45 m 기동에 10 s 넘게.

## sim 에서 못 보는 것
ZED·lidar 노이즈와 잔류 mark (가짜 LETHAL), 현장 구동계 deadband·미끄러짐, 현장 CPU 부하, agent_layer tube (1대).
