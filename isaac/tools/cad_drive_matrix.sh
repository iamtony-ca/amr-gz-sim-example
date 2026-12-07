#!/bin/bash
# Drive calibration matrix on an empty floor (inside isaac-sim-620, as isaac-sim): legacy gz robot vs CAD variants.
# Each case = tools/run_verify.sh 3 (r1 0.5 m/s then 1.0 rad/s, r2 0.3 m/s then arc (0.2,0.3), r3 0.8 rad/s), domains 155-157.
#   tools/cad_drive_matrix.sh [case ...]    cases: gz cad_fixed cad_fixed_c365 cad_fixed_c355 cad_passive (default: all)
# Outputs $SIM_RUNS/tools/run_verify/verify_drive_<case>.*
set -u
HERE=$(cd "$(dirname "$0")/.." && pwd)
EMPTY=$HERE/worlds/empty.sdf
declare -A EX=(
  [gz]=""
  [cad_fixed]="--robot-model cad"
  [cad_fixed_c365]="--robot-model cad --caster-r 0.0365"
  [cad_fixed_c355]="--robot-model cad --caster-r 0.0355"
  [cad_passive]="--robot-model cad --cad-rockers passive"
  [cad_passive_c365]="--robot-model cad --cad-rockers passive --caster-r 0.0365"
  [cad_wheelodom]="--robot-model cad --odom wheel"
  [gz_wheelodom]="--odom wheel"
)
CASES=("$@"); [ ${#CASES[@]} -eq 0 ] && CASES=(gz cad_fixed cad_fixed_c365 cad_passive)
for c in "${CASES[@]}"; do
  shape=skirt; case "$c" in cad*) shape=cad;; esac
  echo "== $c (${EX[$c]})"
  POSES="1:0:0:0 2:0:4:0 3:0:-4:0" FLEET_EXTRA="${EX[$c]} --world-sdf $EMPTY" \
    VERIFY_EXTRA="--robot-shape $shape --world-sdf $EMPTY" DOMAIN_BASE=155 HOLD_SEC=5 IDLE_SEC=5 \
    "$HERE/tools/run_verify.sh" 3 "drive_$c" | tail -1
done
