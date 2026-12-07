#!/usr/bin/env bash
# 10-11 staged sweep: 하네스 1회 기동 -> (dynamic random sweep) -> (같은 질의를 static 서버에) ->
#   (실패 재질의 + oracle) -> (FAIL_DUBINS_FEASIBLE 섭동 시험) -> 하네스 종료.  한 번의 호출 안에서 끝낸다.
#
# 사용: ./stage_sweep.sh <map yaml> <keepout yaml|''> <out dir> <areas> <starts/area> <random_n> [oracle_limit] [perturb_limit]
#   SWEEP_LAUNCH_ARGS 로 launch 인자 추가 (예 costmap_res:=param)
#   STAGE_SKIP_STATIC=1 이면 static 단계 생략
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/harness_lib.sh"
MAP="${1:?map}"; MASK="${2-}"; OUTD="${3:?outdir}"; AREAS="${4:?areas}"; NS="${5:?starts}"; NR="${6:?random_n}"
OLIM="${7:-30}"; PLIM="${8:-40}"
case "$MAP" in /*) ;; *) MAP="$HERE/$MAP";; esac
if [ -n "$MASK" ]; then case "$MASK" in /*) ;; *) MASK="$HERE/$MASK";; esac; fi
case "$OUTD" in /*) ;; *) OUTD="$HERE/$OUTD";; esac
mkdir -p "$OUTD"
MN="$(basename "$MAP" .yaml)"

cpu1m() {  # 호스트 전체 CPU 사용률 (/proc/stat 60 s)
  local a b
  a=($(head -1 /proc/stat)); sleep 60; b=($(head -1 /proc/stat))
  local ta=0 tb=0 i
  for i in 1 2 3 4 5 6 7 8; do ta=$((ta + a[i])); tb=$((tb + b[i])); done
  local idle=$(( (b[4] + b[5]) - (a[4] + a[5]) ))
  echo "$(date +%T) host_cpu_1min=$(( 100 * ( (tb - ta) - idle ) / (tb - ta) ))%"
}

harness_env || exit 2
# shellcheck disable=SC2086
harness_start "$MAP" "$MASK" "$OUTD/harness.log" ${SWEEP_LAUNCH_ARGS:-}
trap harness_stop EXIT
( cpu1m >> "$OUTD/cpu.log" ) &
CPIDS="$!"

SP() {  # name, args...
  local name="$1"; shift
  local t0=$(date +%s)
  nice -n 10 python3 "$HERE/sweep_planner.py" --out "$OUTD/$name" --map-name "$MN" --expect-map "$MAP" \
    --note "launch_args=${SWEEP_LAUNCH_ARGS:-} domain=$DOM stage=$name" "$@" > "$OUTD/$name.out" 2>&1
  local rc=$?
  echo "$(date +%T) $name rc=$rc $(( $(date +%s) - t0 ))s $(grep SUMMARY "$OUTD/$name.out" | sed 's/.*"counts": \({[^}]*}\).*/\1/')" \
    | tee -a "$OUTD/stages.log"
}

SP dyn --server dynamic --area-v2 --auto-starts "$NS" --areas "$AREAS" --start-yaws 0 --min-start-sep 1.5 \
   --random-n "$NR" --dists 0.3:3.0:0.1 --oracles '' --settle 3
( cpu1m >> "$OUTD/cpu.log" ) &
CPIDS="$CPIDS $!"
if [ "${STAGE_SKIP_STATIC:-0}" != "1" ]; then
  SP static --server static --area-v2 --cases "$OUTD/dyn.jsonl" --cases-cat ALL --oracles '' --settle 1
fi
# 실패 재질의 (재현성 + oracle): 곡선으로 판정 안 된 실패만 oracle 로 확인
SP dyn_fail_oracle --server dynamic --area-v2 --cases "$OUTD/dyn.jsonl" \
   --cases-cat FAIL_NO_FEASIBLE_FOUND,FAIL_RS_ONLY_FEASIBLE --cases-limit "$OLIM" --shuffle --oracles dubin,rs --settle 1
# 찾으려는 경우: 섭동 시험 (start yaw ±1.25/2.5/5°, start 위치 ±1/2 cm, goal yaw ±2.5°)
SP dyn_dfeas_perturb --server dynamic --area-v2 --cases "$OUTD/dyn.jsonl" --cases-cat FAIL_DUBINS_FEASIBLE \
   --cases-limit "$PLIM" --shuffle --perturb 'syaw:1.25,2.5,5;sxy:0.01,0.02;gyaw:2.5' --oracles '' --settle 1
if [ "${STAGE_SKIP_STATIC:-0}" != "1" ] && [ -s "$OUTD/static.jsonl" ]; then
  SP static_dfeas_perturb --server static --area-v2 --cases "$OUTD/static.jsonl" --cases-cat FAIL_DUBINS_FEASIBLE \
     --cases-limit "$PLIM" --shuffle --perturb 'syaw:1.25,2.5,5;sxy:0.01,0.02;gyaw:2.5' --oracles '' --settle 1
fi
# shellcheck disable=SC2086
wait $CPIDS   # 하네스(setsid 자식)는 기다리지 않는다
grep -cE "plugin failed to plan|Failed to create plan" "$OUTD/harness.log" | sed 's/^/planner fail log lines: /'
grep -E "lookup table size set" "$OUTD/harness.log" | sed 's/.*\]: //' | sort | uniq -c
