#!/bin/bash
# Isaac process CPU / RTF / contract on grid34 at the op_aw1_pf13 spawn poses (same as logs/verify_n1, verify_n3),
# legacy gz vs CAD, back to back (inside isaac-sim-620, as isaac-sim). Domains 155+i (DOMAIN_BASE).
#   tools/cad_cpu_matrix.sh case ...   case = <model>_n<N>, model in: gz cad cadnovis cadpassive cadfollow cadb cadb120 cadwheel
# Outputs $SIM_RUNS/tools/run_verify/verify_cpu_<case>.*  (ps.txt = /proc/<pid>/stat CPU every 10 s: HOLD_SEC subscribed, then IDLE_SEC not)
set -u
HERE=$(cd "$(dirname "$0")/.." && pwd)
declare -A EX=([gz]="" [cad]="--robot-model cad" [cadnovis]="--robot-model cad --cad-visual none" [cadvisgz]="--robot-model cad --cad-visual gz"
  [cadpassive]="--robot-model cad --cad-rockers passive" [cadfollow]="--robot-model cad --cad-scanband follower"
  [cadb]="--robot-model cad --scan b" [cadb120]="--robot-model cad --scan b120" [cadwheel]="--robot-model cad --odom wheel"
  [gzb]="--scan b")
for c in "$@"; do
  m=${c%_n*}; n=${c##*_n}
  shape=skirt; case "$m" in cad*) shape=cad;; esac
  echo "== $c (${EX[$m]})"
  FLEET_EXTRA="${EX[$m]}" VERIFY_EXTRA="--robot-shape $shape" DOMAIN_BASE=${DOMAIN_BASE:-155} \
    HOLD_SEC=${HOLD_SEC:-60} IDLE_SEC=${IDLE_SEC:-60} "$HERE/tools/run_verify.sh" "$n" "cpu_$c" | tail -1
done
