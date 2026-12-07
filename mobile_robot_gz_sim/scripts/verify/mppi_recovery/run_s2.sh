#!/bin/bash
# [10-03] S2 개선 A/B — sim 복제본 RecoveryFollowPath1 파라미터만 실행 중 바꿔(ros2 param set) 같은 판 묶음을 돈다. 끝나면 원래 값으로.
#   V0 기준 · V1 GoalAngle 끔 · V2 짧은 경로 critic 켬 · V3 = V1+V2 · V4 = V3 + VelocityDeadband 약화
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
R=$(cd "$(dirname "$0")" && pwd); O=${1:-${SIM_RUNS}/mppi_recov/S2}
cd ${WS} && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
P=RecoveryFollowPath1
GA_OFF="--set $P.GoalAngleCritic.enabled=false"
PATH_ON="--set $P.GoalCritic.threshold_to_consider=0.3 --set $P.PathFollowCritic.threshold_to_consider=0.3 \
 --set $P.PathAlignCritic.threshold_to_consider=0.15 --set $P.PathAlignCritic.offset_from_furthest=3 \
 --set $P.PathAngleCritic.threshold_to_consider=0.15 --set $P.CostCritic.near_goal_distance=0.2 \
 --set $P.inversion_xy_tolerance=0.15 --set $P.inversion_yaw_tolerance=0.2"
DB="--set $P.VelocityDeadbandCritic.cost_weight=5.0"
run() { local v=$1; shift; echo "[$(date +%T)] ===== $v $*"; python3 $R/maneuver_rig.py --cases $R/cases/S2.yaml --out $O/$v --variant $v "$@" 2>&1 | grep '^\[' ; }
run V0
run V1 $GA_OFF
run V2 $PATH_ON
run V3 $GA_OFF $PATH_ON
run V4 $GA_OFF $PATH_ON $DB
echo "[$(date +%T)] ===== 끝"
