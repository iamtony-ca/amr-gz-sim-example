#!/bin/bash
# [11-03 SAFE2 B1] 현장 조건 기준선 두 판 연속: 스텁 PLC → emu PLC. 지도는 run_prox.sh 기본 (grid34 0.05 = 현장 지도 해상도).
R=$(cd "$(dirname "$0")" && pwd)
export CASES=$R/prox_cases_safe2_b1.yaml
unset MAP_OVERRIDE MASK_OVERRIDE FLEET_CFG
S=$(grep -o "id: B1s_[A-Za-z0-9_]*" "$CASES" | cut -d' ' -f2 | paste -sd,)
E=$(grep -o "id: B1e_[A-Za-z0-9_]*" "$CASES" | cut -d' ' -f2 | paste -sd,)
PLC_MODE=stub bash "$R/run_prox.sh" ${1:-safe2_B1}_stub 0 0.001 --cap 100 --only "$S"
PLC_MODE=emu  bash "$R/run_prox.sh" ${1:-safe2_B1}_emu  0 0.001 --cap 100 --only "$E"
