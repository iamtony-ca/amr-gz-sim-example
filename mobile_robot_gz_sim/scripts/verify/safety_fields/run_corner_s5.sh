#!/bin/bash
# [11-03 corner S5] 이상적 라이다 30 판 (S5A–D) → 기본 잡음 10 판 (S5N) 연속. 설계 ../corner_stuck_1103/s4/s5_design.md
#   결과: $SIM_RUNS/prox_1102/corner_s5, corner_s5n (예전 폴더가 있으면 이름을 바꾼 뒤 실행)
R=$(cd "$(dirname "$0")" && pwd)
CASES=$R/corner_cases_s5.yaml SEED=5 bash "$R/run_corner.sh" s5 0 0.001 --only 'S5A_*,S5B_*,S5C_*,S5D_*'
sleep 10
CASES=$R/corner_cases_s5.yaml SEED=5 bash "$R/run_corner.sh" s5n 0.01 0.01 --only 'S5N_*'
