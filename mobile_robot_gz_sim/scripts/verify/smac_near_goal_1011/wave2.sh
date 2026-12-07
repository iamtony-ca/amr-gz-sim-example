#!/usr/bin/env bash
# 10-11 wave 2: 큰 random sweep (grid34 0.03/0.05) + flip 표본 시험. stage_sweep.sh 와 같은 구조, 한 번 호출로 끝냄.
# 사용: ./wave2.sh <map> <mask> <outdir> <starts/area> <random_n> <flip_n>
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/harness_lib.sh"
MAP="$1"; MASK="$2"; OUTD="$3"; NS="$4"; NR="$5"; NF="$6"
case "$MAP" in /*) ;; *) MAP="$HERE/$MAP";; esac
case "$MASK" in /*) ;; *) MASK="$HERE/$MASK";; esac
case "$OUTD" in /*) ;; *) OUTD="$HERE/$OUTD";; esac
mkdir -p "$OUTD"; MN="$(basename "$MAP" .yaml)"
harness_env || exit 2
# shellcheck disable=SC2086
harness_start "$MAP" "$MASK" "$OUTD/harness.log" ${SWEEP_LAUNCH_ARGS:-}
trap harness_stop EXIT
SP() {
  local name="$1"; shift; local t0=$(date +%s)
  nice -n 10 python3 "$HERE/sweep_planner.py" --out "$OUTD/$name" --map-name "$MN" --expect-map "$MAP" \
    --note "launch_args=${SWEEP_LAUNCH_ARGS:-} domain=$DOM stage=$name" "$@" > "$OUTD/$name.out" 2>&1
  echo "$(date +%T) $name rc=$? $(( $(date +%s) - t0 ))s $(grep SUMMARY "$OUTD/$name.out" | sed 's/.*"counts": \({[^}]*}\).*/\1/')" | tee -a "$OUTD/stages.log"
}
A=near_wall,junction,corridor,corner,dead_end
SP dyn --server dynamic --area-v2 --auto-starts "$NS" --areas $A --start-yaws 0 --min-start-sep 1.2 \
   --random-n "$NR" --dists 0.3:3.0:0.1 --oracles '' --settle 3 --seed 1011
SP static --server static --area-v2 --cases "$OUTD/dyn.jsonl" --cases-cat ALL --oracles '' --settle 1
SP dyn_dfeas_perturb --server dynamic --area-v2 --cases "$OUTD/dyn.jsonl" --cases-cat FAIL_DUBINS_FEASIBLE \
   --perturb 'syaw:1.25,2.5,5;sxy:0.01,0.02;gyaw:2.5' --oracles '' --settle 1
SP static_dfeas_perturb --server static --area-v2 --cases "$OUTD/static.jsonl" --cases-cat FAIL_DUBINS_FEASIBLE \
   --perturb 'syaw:1.25,2.5,5;sxy:0.01,0.02;gyaw:2.5' --oracles '' --settle 1
# flip 표본: 보낸 질의 중 무작위 NF 건 (OK 포함) 에 작은 섭동 -> 결과가 뒤집히는 비율
SP dyn_flip --server dynamic --area-v2 --cases "$OUTD/dyn.jsonl" --cases-cat ALL --cases-limit "$NF" --shuffle \
   --perturb 'syaw:1.25,2.5;sxy:0.01' --oracles '' --settle 1
SP dyn_fail_oracle --server dynamic --area-v2 --cases "$OUTD/dyn.jsonl" \
   --cases-cat FAIL_NO_FEASIBLE_FOUND,FAIL_RS_ONLY_FEASIBLE --cases-limit 25 --shuffle --oracles dubin,rs --settle 1
echo "lookup: $(grep -E 'lookup table size set' "$OUTD/harness.log" | sed 's/.*\]: //' | sort | uniq -c | tr '\n' ' ')" | tee -a "$OUTD/stages.log"
