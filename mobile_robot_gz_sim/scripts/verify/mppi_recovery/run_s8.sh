#!/bin/bash
# [10-05] S8_AB — RecoveryFollowPath1 D17 8개 값 OLD/NEW 부작용 A/B (MPPI_RECOVERY_SIDEEFFECT_PLAN_1005.md). 1대, amhs 설정 그대로 뜬 스택에서.
#   run_s8.sh pilot            C0 OLD/NEW 1회 + NEW dry run (노출·staging 확인)
#   run_s8.sh B1|B2|B3|B4|B5   블록 A/B (판 단위 OLD/NEW 교대, 끝나면 NEW 복원)
#   run_s8.sh rerun <B> <id,id> <n>   flag 난 sub-case 재실행 (n 회)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
R=$(cd "$(dirname "$0")" && pwd); O=${SIM_RUNS}/mppi_recov/S8_AB
mkdir -p $O
cd ${WS} && source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml ROS_DOMAIN_ID=43
RIG="python3 $R/maneuver_rig.py --cpu-max 55"
case $1 in
  pilot)
    echo "[$(date +%T)] ===== pilot C0"
    $RIG --cases $R/cases/S8_AB_B1.yaml --out $O/pilot --ab $R/ab_d17.yaml --only C0 2>&1 | grep '^\['
    echo "[$(date +%T)] ===== pilot NEW dry run"
    for b in B1:N6_arc_REV,G3b_HDG165_REV B2:K5_EARLY_CUSP,K1_W090_UTURN,K4_ASYM_FBOX B3:P1_NAVFN_UTURN,G1_LC135,G2_LC085,G3a_HDG195_F,G8_PEN_ROT B4:O1_STOP010_F,D1_APPEAR_F B5:F3_DE_F08; do
      $RIG --cases $R/cases/S8_AB_${b%%:*}.yaml --out $O/pilot_dry --only ${b#*:} --repeat 1 --variant NEW 2>&1 | grep '^\['
    done ;;
  B[1-5])
    echo "[$(date +%T)] ===== $1"
    $RIG --cases $R/cases/S8_AB_$1.yaml --out $O/$1 --ab $R/ab_d17.yaml 2>&1 | grep '^\[' ;;
  rerun)
    echo "[$(date +%T)] ===== rerun $2 $3 x$4"
    $RIG --cases $R/cases/S8_AB_$2.yaml --out $O/rerun_$2 --ab $R/ab_d17.yaml --only $3 --repeat $4 2>&1 | grep '^\[' ;;
esac
echo "[$(date +%T)] ===== 끝 $1"
