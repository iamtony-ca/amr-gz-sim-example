#!/bin/bash
# [10-05] S7 — amhs 반영본(D17) 확인: sim 덮어쓰기 없이 amhs nav2_params 만으로 (RecoveryGridBased2 = ammr_navfn_escape_planner, RecoveryFollowPath1 V2 값, MPPI 원본 plugin)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
R=$(cd "$(dirname "$0")" && pwd); O=${1:-${SIM_RUNS}/mppi_recov/S7}
mkdir -p $O
cd ${WS} && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
for c in S3b S2 S6; do echo "[$(date +%T)] ===== $c"; python3 $R/maneuver_rig.py --cases $R/cases/$c.yaml --out $O/$c --variant amhs 2>&1 | grep '^\[' ; done
echo "[$(date +%T)] ===== 끝"
