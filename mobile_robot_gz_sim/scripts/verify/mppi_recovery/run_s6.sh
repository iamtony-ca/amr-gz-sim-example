#!/bin/bash
# [10-04] S6 — 현장 BT 전체 경로 (bt FIELD) 로 개선안 확인 (사용자: "amhs에 반영하기 전에 sim에서 더 검증")
#   스택 G: RecoveryGridBased2 = sim NavFn(escape 기본 끔), RecoveryFollowPath1 = sim MPPI 현장 값.
#   base = 그대로, imp = escape 켬 + V2 (실행 중 param set, 끝나면 원복)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
R=$(cd "$(dirname "$0")" && pwd); O=${1:-${SIM_RUNS}/mppi_recov/S6}
mkdir -p $O
cd ${WS} && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
P=RecoveryFollowPath1
IMP="--set /planner_server:RecoveryGridBased2.escape_enable=true \
 --set $P.GoalCritic.threshold_to_consider=0.3 --set $P.PathFollowCritic.threshold_to_consider=0.3 \
 --set $P.PathAlignCritic.threshold_to_consider=0.15 --set $P.PathAlignCritic.offset_from_furthest=3 \
 --set $P.PathAngleCritic.threshold_to_consider=0.15 --set $P.CostCritic.near_goal_distance=0.2 \
 --set $P.inversion_xy_tolerance=0.15 --set $P.inversion_yaw_tolerance=0.2"
run() { local v=$1; shift; echo "[$(date +%T)] ===== $v $*"; python3 $R/maneuver_rig.py --cases $R/cases/S6.yaml --out $O/$v --variant $v "$@" 2>&1 | grep '^\[' ; }
run base
run imp $IMP
echo "[$(date +%T)] ===== 끝"
