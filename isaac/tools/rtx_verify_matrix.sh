#!/bin/bash
# RTX lidar verification runs (inside isaac-sim-620, as isaac-sim), domains 160-162 ([rtx] range).
#   tools/rtx_verify_matrix.sh [case ...]   cases: face3 n1 n2 n3 n1b n2b n3b  (default: face3 n1 n2 n3 n1b n3b)
# face3 = empty floor, 3 CAD robots static (r2 1.7 m in front of r1 facing it, r3 at 45 deg), RTX scans vs the exact CAD
#         section of the other robots; n1..n3 = grid34 op_aw1_pf13 spawns with the verify drive sequence, scan a;
#         n1b/n3b = same with scan b. Outputs $SIM_RUNS/tools/run_verify/verify_rtx_<case>.*
set -u
HERE=$(cd "$(dirname "$0")/.." && pwd)
EMPTY=$HERE/worlds/empty.sdf
CASES=("$@"); [ ${#CASES[@]} -eq 0 ] && CASES=(face3 n1 n2 n3 n1b n3b)
for c in "${CASES[@]}"; do
  echo "== $c"
  case $c in
    face3) POSES="1:0:0:0 2:1.7:0:180 3:0.9:1.6:45" FLEET_EXTRA="--robot-model cad --lidar rtx --world-sdf $EMPTY" \
             VERIFY_EXTRA="--robot-shape cad --world-sdf $EMPTY --no-drive" DOMAIN_BASE=160 HOLD_SEC=20 IDLE_SEC=10 \
             "$HERE/tools/run_verify.sh" 3 rtx_face3 | tail -1;;
    n1|n2|n3) FLEET_EXTRA="--robot-model cad --lidar rtx" VERIFY_EXTRA="--robot-shape cad" DOMAIN_BASE=160 \
             HOLD_SEC=${HOLD_SEC:-40} IDLE_SEC=${IDLE_SEC:-40} "$HERE/tools/run_verify.sh" "${c#n}" "rtx_$c" | tail -1;;
    n1b|n2b|n3b) n=${c#n}; n=${n%b}; FLEET_EXTRA="--robot-model cad --lidar rtx --scan b" VERIFY_EXTRA="--robot-shape cad" DOMAIN_BASE=160 \
             HOLD_SEC=${HOLD_SEC:-40} IDLE_SEC=${IDLE_SEC:-40} "$HERE/tools/run_verify.sh" "$n" "rtx_$c" | tail -1;;
  esac
done
