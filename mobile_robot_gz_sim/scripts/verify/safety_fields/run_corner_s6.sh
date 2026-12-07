#!/bin/bash
# [11-04 corner S6] S5 팔 C (원래 격자 위상) 설계 간격 5.0–6.5 cm × 3 = 12 판, 이상적 라이다. 목적: PAUSED·STO 없는 stall (S5C_R_ap20_g045_ph0_r1) 을 반복 판으로 굳힌다.
#   bash run_corner_s6.sh            → $SIM_RUNS/prox_1102/corner_s6
R=$(cd "$(dirname "$0")" && pwd)
CASES=$R/corner_cases_s6.yaml SEED=6 bash "$R/run_corner.sh" s6 0 0.001
