#!/bin/bash
# Standalone verification of run_fleet.py (inside isaac-sim-620, as isaac-sim):
#   tools/run_verify.sh N [TAG]      N = 1..5 robots at the op_aw1_pf13 baseline spawn poses, domains 150+i
# Timeline (wall): Isaac start (~20 s) -> verify_fleet.py (rates 10 s, scan check, drive 11 s sim)
#   -> HOLD_SEC passive subscribers on every topic -> IDLE_SEC with no subscribers -> Isaac stops (duration).
# Env: POSES="1:x:y:yaw ...", FLEET_EXTRA (run_fleet args), VERIFY_EXTRA (e.g. --no-drive), HOLD_SEC, IDLE_SEC,
#      DOMAIN_BASE (default 150; robot i -> DOMAIN_BASE+i)
#   CAD: FLEET_EXTRA="--robot-model cad" VERIFY_EXTRA="--robot-shape cad" DOMAIN_BASE=155 tools/run_verify.sh 3 cad_n3
# Outputs in $SIM_RUNS/tools/run_verify/: verify_<TAG>.{fleet.log,fleet.json,verify.log,verify.json,ps.txt}
set -u
N=${1:-1}; TAG=${2:-n$N}
HOLD_SEC=${HOLD_SEC:-60}; IDLE_SEC=${IDLE_SEC:-60}; DB=${DOMAIN_BASE:-150}
: "${SIM_RUNS:?SIM_RUNS 를 준다 (판 결과 폴더, 예: /isaac-sim/volume/work/sim_ws/results/runs). [S4 11-18] 도구 출력은 SIM_RUNS/tools/<도구> 아래}"
HERE=$(cd "$(dirname "$0")/.." && pwd); L=$SIM_RUNS/tools/run_verify; mkdir -p "$L"
POSES=(${POSES:-1:-15.5:0.4:180 2:-14.4:4.4:180 3:-18.4:-3.4:-90 4:-13.4:-1.4:-90 5:-13.4:1.55:-90})  # env POSES overrides
RARGS=(); VARGS=()
for ((i=0;i<N;i++)); do RARGS+=(--robot "${POSES[$i]}"); VARGS+=(--robot "$((i+1)):$((DB+i))"); done
DUR=$((20 + 60 + HOLD_SEC + IDLE_SEC))
rm -f "$L/verify_$TAG".*
"$HERE/run_fleet.sh" "${RARGS[@]}" ${FLEET_EXTRA:-} --domain-base "$DB" --duration "$DUR" --stats-out "$L/verify_$TAG.fleet.json" \
    --pose-jsonl "$L/verify_$TAG.poses.jsonl" > "$L/verify_$TAG.fleet.log" 2>&1 &
FPID=$!
echo "run_fleet pid $FPID (wrapper), duration $DUR s"
for i in $(seq 1 120); do grep -q '\[fleet\] RTF' "$L/verify_$TAG.fleet.log" && break; sleep 1; done
KPID=$(grep -o 'pid [0-9]*' "$L/verify_$TAG.fleet.log" | head -1 | cut -d' ' -f2)
echo "kit pid $KPID"
( set +u; source "$HERE/tools/ros_env.sh"
  python3 "$HERE/tools/verify_fleet.py" "${VARGS[@]}" --hold "$HOLD_SEC" ${VERIFY_EXTRA:-} --out "$L/verify_$TAG.verify.json" ) > "$L/verify_$TAG.verify.log" 2>&1 &
VPID=$!
# process CPU snapshots (ps %CPU = lifetime average, so use /proc/<pid>/stat deltas over 10 s)
( hz=$(getconf CLK_TCK)
  while kill -0 "$KPID" 2>/dev/null; do
    a=$(awk '{print $14+$15}' /proc/$KPID/stat 2>/dev/null) || break; sleep 10
    b=$(awk '{print $14+$15}' /proc/$KPID/stat 2>/dev/null) || break
    v=""; kill -0 "$VPID" 2>/dev/null && v="verify_running"
    echo "$(date +%T) kit_cpu_pct_one_core=$(( (b-a)*100/(10*hz) )) threads=$(ls /proc/$KPID/task | wc -l) $v"
  done ) > "$L/verify_$TAG.ps.txt" 2>&1 &
wait $VPID; echo "verify exit $?"
wait $FPID; echo "run_fleet exit $?"
sleep 1
grep '\[fleet\] RESULT' "$L/verify_$TAG.fleet.log"
