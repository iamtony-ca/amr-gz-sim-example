#!/bin/bash
# [10-06] S9 — fleet V2 recovery 3단계 (RecoveryGridBased2Plain) 발동 확인. 스택: amhs 설정 그대로 + fleet 기본(v2 켬) (stack_J)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
R=$(cd "$(dirname "$0")" && pwd); O=${1:-${SIM_RUNS}/mppi_recov/S9}
mkdir -p $O
cd ${WS} && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
echo "[$(date +%T)] ===== S9"
python3 $R/maneuver_rig.py --cases $R/cases/S9_stage3.yaml --out $O --variant amhs_v2on 2>&1 | grep '^\['
echo "[$(date +%T)] ===== 끝"
