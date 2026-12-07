#!/bin/bash
# [11-03 corner_stuck] 코너 늦은 장애물 재현 — 1대 스택 기동 (amhs 기준) → corner_rig → 정리. run_prox.sh 와 같은 틀 (run_prox.sh 는 그대로 둔다).
#   bash run_corner.sh <이름> <SIM_LIDAR_NOISE> <SIM_LIDAR_RES> [rig 인자 ...]      (이상적 라이다 = 0 0.001)
#   예) bash run_corner.sh s1 0 0.001 --only 'S1_*'                 (S1 보정 6 판)
#       bash run_corner.sh s2 0 0.001 --only 'S2_*'                 (S2 기준선 24 판)
#       SEED=7 bash run_corner.sh s1s2 0 0.001                      (30 판 전부, 순서 고정)
#       SIM_LOCALIZATION=amcl bash run_corner.sh s1_amcl 0 0.001 --only 'S1_*'   (AMCL 판 — simtest §3 S1 의 둘째 스택)
#   환경: HOLD=1 (판 뒤 스택 유지, 진단용), CASES (기본 corner_cases_s1s2.yaml), MAP_OVERRIDE/MASK_OVERRIDE (기본 grid34 0.05), PLC_MODE (기본 emu),
#         SIM_LOCALIZATION (기본 truth), SIM_NAV2_OVERLAY, SEED (기본 시각)
# 결과: ${SIM_RUNS}/prox_1102/corner_<이름>/ (stack/ = run_ab 폴더, rig/ = 판 기록, rig.log, summary.md, RUN_COND)
# amhs 기준: 지도 0.05 (= 현장 global costmap 실제값), FLEET_CFG 없음 (amhs fleet 그대로), roboteq DiffDrive (xacro), 현장 BT.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"
R=$(cd "$(dirname "$0")" && pwd); H=$R/../harness/multi; P=$(cd "$R/../../.." && pwd)
[ $# -ge 3 ] || { echo "사용: bash run_corner.sh <이름> <noise> <res> [rig 인자 ...]"; exit 1; }
NAME=$1; NOISE=$2; RES=$3; shift 3
O=${SIM_RUNS}/prox_1102/corner_$NAME
if [ -e "$O/rig/summary.jsonl" ]; then echo "$O 에 이미 결과가 있다 — 다른 이름을 쓸 것"; exit 1; fi
mkdir -p "$O"
CASES=${CASES:-$R/corner_cases_s1s2.yaml}
SEED=${SEED:-$(( $(date +%s) % 100000 ))}
LOC=${SIM_LOCALIZATION:-truth}
TRUTH_SRC=$P/scripts/truth_localizer.py
TRUTH_INST=$WS/install/mobile_robot_gz_sim/lib/mobile_robot_gz_sim/truth_localizer.py
# [P3] 참값 위치추정은 field_stack 의 SIM_LOCALIZATION=truth 가 띄운다 — 지원·설치가 없으면 AMCL 로 조용히 돌게 되므로 기동 전에 막는다
if [ "$LOC" = truth ]; then
  if ! grep -q "SIM_LOCALIZATION" "$P/launch/field_stack.launch.py" || [ ! -f "$TRUTH_SRC" ] || [ ! -e "$TRUTH_INST" ]; then
    echo "[$(date +%T)] SIM_LOCALIZATION=truth 를 쓸 수 없다 (field_stack 지원 / $TRUTH_SRC / 설치본 $TRUTH_INST — colcon build 필요)" | tee "$O/RUN_COND"
    exit 6
  fi
fi
# 로봇 스폰 = case 파일 첫 줄의 staging (판마다 rig 가 순간이동한다)
read -r SX SY SYAW < <(python3 -c "import yaml,sys; c=yaml.safe_load(open(sys.argv[1]))[0]['staging']; print(*c)" "$CASES") \
  || { echo "case 파일 읽기 실패: $CASES"; exit 1; }
# [11-03 감사 B3] FLEET_CFG 없음 = amhs fleet_decision.yaml 그대로
export POLICY=v1 MAP=${MAP_OVERRIDE:-$P/maps/net_grid34.yaml} \
  MASK=${MASK_OVERRIDE:-$P/maps/net_grid34_keepout.yaml} WORLD=$P/worlds/net_grid34.sdf MAP_OFFSET="0 0" GZ_GUI=False \
  SIM_BT_THROUGH_POSES=moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml \
  SIM_SAFETY_PLC=${PLC_MODE:-emu} SIM_LIDAR_NOISE=$NOISE SIM_LIDAR_RES=$RES SIM_LOCALIZATION=$LOC
unset FLEET_CFG
NP=$AMHS/software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml
BTX=$AMHS/software/navigation/amr_navigation2/amr_bringup/behavior_trees/$SIM_BT_THROUGH_POSES
{ echo "start $(date '+%F %T')  noise=$NOISE res=$RES plc=${PLC_MODE:-emu} localization=$LOC seed=$SEED spawn=$SX,$SY,$SYAW rig_args=$*"
  echo "MAP=$MAP MASK=$MASK CASES=$CASES SIM_NAV2_OVERLAY=${SIM_NAV2_OVERLAY:-none}"
  echo "amhs_rev=$(git -C "$AMHS" rev-parse --short HEAD) amhs_diff_md5=$(git -C "$AMHS" diff | md5sum | cut -c1-8) sim_rev=$(git -C "$P/.." rev-parse --short HEAD 2>/dev/null) sim_diff_md5=$(git -C "$P/.." diff 2>/dev/null | md5sum | cut -c1-8)"
  md5sum "$R/corner_rig.py" "$R/proximity_rig.py" "$R/../mppi_recovery/maneuver_rig.py" "$CASES" \
         "$P/scripts/safety_plc_emu.py" "$P/scripts/safety_plc_emu_core.py" "$P/config/safety_plc/nanoscan3_fields_1102.json" \
         "$P/urdf/mobile_robot_gz.urdf.xacro" "$P/launch/field_stack.launch.py" "$P/params/sim_overlay.yaml" "$P/params/sim_overlay_amcl.yaml" \
         "$AMHS/software/nav_safety_manager/nav_safety_manager/nav_safety_manager_node.py" "$NP" "$BTX" "$MAP" "$MASK" \
         $( [ "$LOC" = truth ] && echo "$TRUTH_SRC" "$TRUTH_INST" ) \
         $(echo "${SIM_NAV2_OVERLAY:-}" | tr ',' ' ')
  for pk in ammr_smac_hybrid_planner amr_smac_planner ammr_navfn_escape_planner; do
    f=$(ls "$WS/install/$pk/lib/"lib*.so 2>/dev/null | head -1); [ -n "$f" ] && md5sum "$f"; done; } > "$O/RUN_COND"
bash "$H/run_ab.sh" "$O/stack" --robot "1:$SX:$SY:$SYAW" -- --no-drive || exit 1
cd "${WS}" && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
# 기동 대기: amhs 기준 점검 + navigate_through_poses action + set_area 서비스 + PLC status (최대 240 s) — run_prox.sh 와 같다
ok=0
for i in $(seq 1 48); do
  sleep 5
  if grep -q "^RESULT FAIL" "$O/stack/PREFLIGHT" "$O/stack/AMHS_DEVIATION.txt" 2>/dev/null; then   # amhs 기준 점검 실패면 기다리지 않는다
    { echo "[$(date +%T)] amhs 기준 점검 실패 — 중단"; grep -hE "^(FAIL|OTHER)" "$O/stack/PREFLIGHT" "$O/stack/AMHS_DEVIATION.txt" 2>/dev/null; } | tee -a "$O/RUN_COND"
    bash "$H/stop_ab.sh" "$O/stack" > /dev/null 2>&1; exit 5
  fi
  if grep -q "^RESULT PASS" "$O/stack/AMHS_DEVIATION.txt" 2>/dev/null && ros2 action list 2>/dev/null | grep -q '^/navigate_through_poses$' && ros2 service list 2>/dev/null | grep -q '^/set_area$' \
     && timeout 5 ros2 topic echo --once /ros2_safety_plc_status_data >/dev/null 2>&1; then ok=1; break; fi
done
if [ $ok = 0 ]; then echo "[$(date +%T)] 기동 실패" | tee -a "$O/RUN_COND"; bash "$H/stop_ab.sh" "$O/stack"; exit 2; fi
sleep 20     # lifecycle activate·위치추정 수렴 여유
# [P3] 참값 위치추정이 실제로 map->odom 을 내는지: truth_localizer 노드 + /truth_pose + AMCL tf_broadcast false
if [ "$LOC" = truth ]; then
  tb=$(timeout 20 ros2 param get /amcl tf_broadcast 2>/dev/null)
  if ! ros2 node list 2>/dev/null | grep -q '^/truth_localizer$' || ! timeout 5 ros2 topic echo --once /truth_pose >/dev/null 2>&1 \
     || ! echo "$tb" | grep -q "False"; then
    echo "[$(date +%T)] 참값 위치추정 확인 실패 (truth_localizer 노드 / /truth_pose / amcl tf_broadcast='$tb') — 중단" | tee -a "$O/RUN_COND"
    bash "$H/stop_ab.sh" "$O/stack"; exit 7
  fi
  echo "truth_localizer OK, amcl tf_broadcast: $tb" >> "$O/RUN_COND"
fi
echo "[$(date +%T)] ready" >> "$O/RUN_COND"
python3 "$R/corner_rig.py" --cases "$CASES" --out "$O/rig" --seed "$SEED" --map "$MAP" "$@" > "$O/rig.log" 2>&1
rc=$?      # [리뷰 11-03] "$(date)" 가 먼저 돌아 $? 를 0 으로 덮으므로 따로 받아 둔다 (run_prox.sh 도 같은 문제였다)
echo "[$(date +%T)] rig exit $rc" >> "$O/RUN_COND"
python3 "$R/corner_rig.py" --summarize "$O/rig" > "$O/summary.md" 2>&1
# [11-04] HOLD=1 = 판 뒤 스택을 남긴다 (진단용). 끝나면 직접: bash $H/stop_ab.sh $O/stack
if [ "${HOLD:-0}" = 1 ]; then echo "[$(date +%T)] HOLD — 스택 유지 ($O/stack)" | tee -a "$O/RUN_COND"; exit 0; fi
bash "$H/stop_ab.sh" "$O/stack"
echo "end $(date '+%F %T')" >> "$O/RUN_COND"
