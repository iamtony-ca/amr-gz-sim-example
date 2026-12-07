#!/bin/bash
# [11-02 F2] N cm 근접 시험 — 1대 스택 기동 (SIM_SAFETY_PLC=emu + 라이다 잡음/해상도) → proximity_rig → 정리.
#   bash run_prox.sh <이름> <SIM_LIDAR_NOISE> <SIM_LIDAR_RES> [rig 인자 ...]
#   예) bash run_prox.sh ideal 0 0.001                       (전체 40 판)
#       bash run_prox.sh pilot 0 0.001 --only L010_S_drive,L010_S_nav
#       MAP_OVERRIDE=.. MASK_OVERRIDE=.. CASES=.. PLC_MODE=stub SIM_NAV2_OVERLAY=a.yaml,b.yaml bash run_prox.sh <이름> 0 0.001
# 결과: ${SIM_RUNS}/prox_1102/<이름>/ (stack/ = run_ab 폴더, rig/ = 판 기록, rig.log)
# 스택 기동은 mppi_recovery/README.md 의 1대 rig 스택과 같다 (grid34, staging -10.5 0 180, 주행 명령 없음).
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"
R=$(cd "$(dirname "$0")" && pwd); H=$R/../harness/multi; P=$(cd "$R/../../.." && pwd)
NAME=$1; NOISE=$2; RES=$3; shift 3
O=${SIM_RUNS}/prox_1102/$NAME
mkdir -p "$O"
# [SAFE2] MAP_OVERRIDE/MASK_OVERRIDE (예: smac_near_goal_1011/maps/net_grid34_r003*.yaml = 현장 격자 0.03), CASES, PLC_MODE (emu|stub)
CASES=${CASES:-$R/prox_cases_1102.yaml}
# [11-03 감사 B3] FLEET_CFG 없음 = amhs fleet_decision.yaml 그대로 (예전 v2off 전체 사본은 옛 값 13 개가 남아 있었다)
export POLICY=v1 MAP=${MAP_OVERRIDE:-$P/maps/net_grid34.yaml} \
  MASK=${MASK_OVERRIDE:-$P/maps/net_grid34_keepout.yaml} WORLD=$P/worlds/net_grid34.sdf MAP_OFFSET="0 0" GZ_GUI=False \
  SIM_BT_THROUGH_POSES=moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml \
  SIM_SAFETY_PLC=${PLC_MODE:-emu} SIM_LIDAR_NOISE=$NOISE SIM_LIDAR_RES=$RES
NP=$AMHS/software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml
BTX=$AMHS/software/navigation/amr_navigation2/amr_bringup/behavior_trees/$SIM_BT_THROUGH_POSES
{ echo "start $(date '+%F %T')  noise=$NOISE res=$RES plc=${PLC_MODE:-emu} rig_args=$*"
  echo "MAP=$MAP MASK=$MASK CASES=$CASES SIM_NAV2_OVERLAY=${SIM_NAV2_OVERLAY:-none}"
  echo "amhs_rev=$(git -C "$AMHS" rev-parse --short HEAD) amhs_diff_md5=$(git -C "$AMHS" diff | md5sum | cut -c1-8) sim_rev=$(git -C "$P/.." rev-parse --short HEAD) sim_diff_md5=$(git -C "$P/.." diff | md5sum | cut -c1-8)"
  md5sum "$R/proximity_rig.py" "$CASES" "$P/scripts/safety_plc_emu.py" "$P/scripts/safety_plc_emu_core.py" \
         "$P/config/safety_plc/nanoscan3_fields_1102.json" "$P/urdf/mobile_robot_gz.urdf.xacro" \
         "$AMHS/software/nav_safety_manager/nav_safety_manager/nav_safety_manager_node.py" "$NP" "$BTX" "$MAP" "$MASK" \
         $(echo "${SIM_NAV2_OVERLAY:-}" | tr ',' ' ')
  for pk in ammr_smac_hybrid_planner amr_smac_planner ammr_navfn_escape_planner; do
    f=$(ls "$WS/install/$pk/lib/"lib*.so 2>/dev/null | head -1); [ -n "$f" ] && md5sum "$f"; done; } > "$O/RUN_COND"
bash "$H/run_ab.sh" "$O/stack" --robot 1:-10.5:0.0:180 -- --no-drive || exit 1
cd "${WS}" && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
# 기동 대기: navigate_through_poses action + set_area 서비스 + PLC status (최대 240 s)
ok=0
for i in $(seq 1 48); do
  sleep 5
  if grep -q "^RESULT FAIL" "$O/stack/PREFLIGHT" "$O/stack/AMHS_DEVIATION.txt" 2>/dev/null; then   # [11-03] amhs 기준 점검 실패면 기다리지 않는다
    { echo "[$(date +%T)] amhs 기준 점검 실패 — 중단"; grep -hE "^(FAIL|OTHER)" "$O/stack/PREFLIGHT" "$O/stack/AMHS_DEVIATION.txt" 2>/dev/null; } | tee -a "$O/RUN_COND"
    bash "$H/stop_ab.sh" "$O/stack" > /dev/null 2>&1; exit 5
  fi
  if grep -q "^RESULT PASS" "$O/stack/AMHS_DEVIATION.txt" 2>/dev/null && ros2 action list 2>/dev/null | grep -q '^/navigate_through_poses$' && ros2 service list 2>/dev/null | grep -q '^/set_area$' \
     && timeout 5 ros2 topic echo --once /ros2_safety_plc_status_data >/dev/null 2>&1; then ok=1; break; fi
done
if [ $ok = 0 ]; then echo "[$(date +%T)] 기동 실패" | tee -a "$O/RUN_COND"; bash "$H/stop_ab.sh" "$O/stack"; exit 2; fi
sleep 20     # lifecycle activate·AMCL 수렴 여유
echo "[$(date +%T)] ready" >> "$O/RUN_COND"
python3 "$R/proximity_rig.py" --cases "$CASES" --out "$O/rig" "$@" > "$O/rig.log" 2>&1
rc=$?      # [리뷰 11-03] "$(date)" 가 먼저 돌아 $? 를 0 으로 덮었다 — 예전 RUN_COND 의 "rig exit 0" 은 믿을 수 없다
echo "[$(date +%T)] rig exit $rc" >> "$O/RUN_COND"
python3 "$R/proximity_rig.py" --summarize "$O/rig" > "$O/summary.md" 2>&1
bash "$H/stop_ab.sh" "$O/stack"
echo "end $(date '+%F %T')" >> "$O/RUN_COND"
