#!/bin/bash
# [11-02 SAFE2 B0-R] junction 밖 기준선 (b0/synthesis.md R1).  기준선 두 판 연속: 스텁 PLC (planner·controller 분리) → emu PLC. 현장 격자 r003, ideal 라이다.
R=$(cd "$(dirname "$0")" && pwd); M=$(realpath "$R/../smac_near_goal_1011/maps")
export MAP_OVERRIDE=$M/net_grid34_r003.yaml MASK_OVERRIDE=$M/net_grid34_r003_keepout.yaml CASES=$R/prox_cases_safe2_b0r.yaml
S=$(grep -o "id: B0Rs_[A-Za-z0-9_]*" "$CASES" | cut -d' ' -f2 | paste -sd,)
E=$(grep -o "id: B0Re_[A-Za-z0-9_]*" "$CASES" | cut -d' ' -f2 | paste -sd,)
PLC_MODE=stub bash "$R/run_prox.sh" ${1:-safe2_B0R}_stub 0 0.001 --cap 100 --only "$S"
PLC_MODE=emu  bash "$R/run_prox.sh" ${1:-safe2_B0R}_emu  0 0.001 --cap 100 --only "$E"
