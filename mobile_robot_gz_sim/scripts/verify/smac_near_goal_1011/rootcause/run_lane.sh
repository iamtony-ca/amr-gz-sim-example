#!/usr/bin/env bash
# 한 lane: 같은 ROS_DOMAIN_ID 에서 job 을 차례로 실행. job = <setkey>:<variant>
#   job 마다 하네스(planner_server 1개, static/oracle 없음)를 새로 띄우고 -> case 재질의 -> 하네스 종료.
# 사용: run_lane.sh <domain 92..95> <out root> <job> [<job> ...]
#   RC_LIMIT=N 이면 case 앞 N 개만 (smoke)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
set -u
RC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HERE="$(cd "$RC/.." && pwd)"
source "$HERE/harness_lib.sh"
SWEEP_DOMAIN="$1"; OUTROOT="$2"; shift 2
export SWEEP_DOMAIN
M=${SIM_PKG}/maps
harness_env || exit 2
trap harness_stop EXIT
for job in "$@"; do
  key="${job%%:*}"; var="${job#*:}"
  case "$key" in
    r003)   MAP="$HERE/maps/net_grid34_r003.yaml"; MASK="$HERE/maps/net_grid34_r003_keepout.yaml"; PRES=0.03;;
    r005)   MAP="$M/net_grid34.yaml"; MASK="$M/net_grid34_keepout.yaml"; PRES=0.05;;
    r005mm) MAP="$M/net_grid34.yaml"; MASK="$M/net_grid34_keepout.yaml"; PRES=0.03;;
    *) echo "bad key $key"; continue;;
  esac
  v="${var%_again}"; [ "$var" = "resfix" ] && { v=base; PRES=0.05; }
  PRM="$RC/params/v_${v}_res${PRES}.yaml"
  OD="$OUTROOT/$key"; mkdir -p "$OD"
  t0=$(date +%s)
  harness_start "$MAP" "$MASK" "$OD/$var.harness.log" params:="$PRM" static:=false oracles:=false costmap_res:=param \
    > /dev/null
  LIM=(); [ -n "${RC_LIMIT:-}" ] && LIM=(--cases-limit "$RC_LIMIT")
  nice -n 10 python3 "$HERE/sweep_planner.py" --out "$OD/$var" --map-name "$(basename "$MAP" .yaml)" \
    --expect-map "$MAP" --note "rootcause key=$key variant=$var params=$(basename "$PRM") domain=$DOM" \
    --server dynamic --area-v2 --cases "$RC/cases_${key}.jsonl" --cases-cat ALL "${LIM[@]}" \
    --oracles '' --settle 3 --plan-timeout 30 > "$OD/$var.out" 2>&1
  rc=$?
  harness_stop > /dev/null
  lk=$(grep -o 'lookup table size set [0-9.]*' "$OD/$var.harness.log" | sort | uniq -c | tr -s ' ' | tr '\n' ' ')
  echo "$(date +%T) dom=$DOM $key $var rc=$rc $(( $(date +%s) - t0 ))s lookup=[$lk] $(grep SUMMARY "$OD/$var.out" | sed 's/.*"counts": \({[^}]*}\).*/\1/')" \
    | tee -a "$OUTROOT/lanes.log"
done
