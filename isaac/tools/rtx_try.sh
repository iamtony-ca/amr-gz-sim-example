#!/bin/bash
# Quick RTX-lidar experiment (inside isaac-sim-620, as isaac-sim): start run_fleet.py with the given args on domain
# DOMAIN (default 160, robot 1 only unless the args give more), wait for the first RTF report, sample the scans with
# tools/scan_stats.py for STATS_SEC, then stop Kit (SIGTERM to its own pid only).
#   tools/rtx_try.sh TAG [run_fleet args ...]
#   e.g. tools/rtx_try.sh a25s1 --robot-model cad --lidar rtx --robot 1:-15.5:0.4:180:160
# Outputs: $SIM_RUNS/tools/rtx_try/<TAG>.fleet.log, logs/rtx/<TAG>.stats.json (+ .stats_d<D>.json with DOMAINS, .fleet.json)
set -u
TAG=$1; shift
: "${SIM_RUNS:?SIM_RUNS 를 준다 (판 결과 폴더, 예: /isaac-sim/volume/work/sim_ws/results/runs). [S4 11-18] 도구 출력은 SIM_RUNS/tools/<도구> 아래}"
HERE=$(cd "$(dirname "$0")/.." && pwd); L=$SIM_RUNS/tools/rtx_try; mkdir -p "$L"
DOM=${DOMAIN:-160}; SEC=${STATS_SEC:-6}; WARM=${WARM_SEC:-3}
rm -f "$L/$TAG".*
"$HERE/run_fleet.sh" "$@" --duration ${DURATION:-240} --stats-out "$L/$TAG.fleet.json" > "$L/$TAG.fleet.log" 2>&1 &
W=$!
for i in $(seq 1 240); do grep -q '\[fleet\] RTF' "$L/$TAG.fleet.log" && break; kill -0 $W 2>/dev/null || break; sleep 1; done
KPID=$(grep -o '; pid [0-9]*' "$L/$TAG.fleet.log" | head -1 | tr -dc 0-9)
sleep "$WARM"
for D in ${DOMAINS:-$DOM}; do  # DOMAINS="160 161 162": one stats file per domain (<TAG>.stats.json for the first)
  SJ="$L/$TAG.stats.json"; [ "$D" != "$(echo ${DOMAINS:-$DOM} | cut -d' ' -f1)" ] && SJ="$L/$TAG.stats_d$D.json"
  ( set +u; source "$HERE/tools/ros_env.sh"; export ROS_DOMAIN_ID=$D; echo "domain $D"
    python3 "$HERE/tools/scan_stats.py" --sec "$SEC" --json "$SJ" ${STATS_EXTRA:-} )
done
[ -n "$KPID" ] && echo "kit pid $KPID open fds $(ls /proc/$KPID/fd 2>/dev/null | wc -l) threads $(ls /proc/$KPID/task 2>/dev/null | wc -l) nofile $(grep 'open files' /proc/$KPID/limits 2>/dev/null | awk '{print $4"/"$5}')"
[ -n "${HOLD_AFTER:-}" ] && sleep "$HOLD_AFTER"
[ -n "$KPID" ] && kill -TERM "$KPID" 2>/dev/null
wait $W
grep -h '\[fleet\] RESULT' "$L/$TAG.fleet.log" | cut -c1-250
