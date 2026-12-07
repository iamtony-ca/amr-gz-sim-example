#!/bin/bash
# [10-03] S3 — S2 의 V2(짧은 경로 critic 켬)를 전체 case 에 + B형에 global costmap footprint_padding 0 (recovery 중 global 도 0 으로 낮추는 안의 근사)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
R=$(cd "$(dirname "$0")" && pwd); O=${1:-${SIM_RUNS}/mppi_recov/S3}
cd ${WS} && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
P=RecoveryFollowPath1
V2="--set $P.GoalCritic.threshold_to_consider=0.3 --set $P.PathFollowCritic.threshold_to_consider=0.3 \
 --set $P.PathAlignCritic.threshold_to_consider=0.15 --set $P.PathAlignCritic.offset_from_furthest=3 \
 --set $P.PathAngleCritic.threshold_to_consider=0.15 --set $P.CostCritic.near_goal_distance=0.2 \
 --set $P.inversion_xy_tolerance=0.15 --set $P.inversion_yaw_tolerance=0.2"
GPAD0="--set /global_costmap/global_costmap:footprint_padding=0.0"
run() { local c=$1 v=$2; shift 2; echo "[$(date +%T)] ===== $c $v $*"; python3 $R/maneuver_rig.py --cases $R/cases/$c.yaml --out $O/${c}_$v --variant $v "$@" 2>&1 | grep '^\[' ; }
run S3a V2 $V2
run S3b V0
run S3b V2 $V2
run S3b V2G0 $V2 $GPAD0
echo "[$(date +%T)] ===== 끝"
