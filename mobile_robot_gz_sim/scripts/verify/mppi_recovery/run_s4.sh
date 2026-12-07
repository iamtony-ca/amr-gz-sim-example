#!/bin/bash
# [10-03] S4 — B형 개선 (사용자: "1번과 2번을 먼저 sim에서 실험해보자")
#   스택 C: RecoveryGridBased2 = sim NavFn 복제본(escape), RecoveryFollowPath1 = sim MPPI + V2 overlay (params/mppi_recov/*.yaml)
#   E0 escape 끔 · E1 escape 켬 · E1G escape 켬 + recovery 중 global padding 0 토글 노드 · E0G escape 끔 + 토글
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
R=$(cd "$(dirname "$0")" && pwd); O=${1:-${SIM_RUNS}/mppi_recov/S4}
mkdir -p $O
cd ${WS} && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
ESC_ON="--set /planner_server:RecoveryGridBased2.escape_enable=true"
run() { local c=$1 v=$2; shift 2; echo "[$(date +%T)] ===== $c $v $*"; python3 $R/maneuver_rig.py --cases $R/cases/$c.yaml --out $O/${c}_$v --variant $v "$@" 2>&1 | grep '^\[' ; }
tog_on()  { python3 $R/recovery_global_padding.py > $O/toggle_$1.log 2>&1 & TOG=$!; sleep 3; }
tog_off() { kill $TOG 2>/dev/null; wait $TOG 2>/dev/null; ros2 param set /global_costmap/global_costmap footprint_padding 0.02 >/dev/null; }
run S3b E0
run S2  E0
run S3b E1 $ESC_ON
run S2  E1 $ESC_ON
tog_on E1G; run S3b E1G $ESC_ON; run S2 E1G $ESC_ON; tog_off
tog_on E0G; run S3b E0G; tog_off
echo "[$(date +%T)] ===== 끝"
