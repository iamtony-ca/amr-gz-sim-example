#!/usr/bin/env bash
# 하네스 기동 -> sweep -> 하네스 종료 (자기 프로세스 그룹만 종료).
#
# 사용:
#   ./run_sweep.sh <map yaml> <keepout yaml|''> <out prefix> [sweep_planner.py 인자...]
# 예:
#   ./run_sweep.sh maps/open20_r005.yaml maps/open20_r005_keepout.yaml runs/open005_dyn \
#       --auto-starts 1 --areas open --start-yaws 0 --bearings 0:345:45 --goal-yaws 0:345:45
#   ./run_sweep.sh <map> <mask> runs/x --server static ...
# 환경변수:
#   SWEEP_DOMAIN : 기본은 91..95 중 프로세스가 없는 첫 domain 자동 선택. 지정 시 91..95 만 허용.
#   SWEEP_LAUNCH_ARGS : launch 에 더 넘길 인자 (예 "oracles:=false static:=false costmap_res:=param")
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/harness_lib.sh"
MAP="${1:?map yaml}"; MASK="${2-}"; OUT="${3:?out prefix}"; shift 3 || true
case "$MAP" in /*) ;; *) MAP="$HERE/$MAP";; esac
if [ -n "$MASK" ]; then case "$MASK" in /*) ;; *) MASK="$HERE/$MASK";; esac; fi
case "$OUT" in /*) ;; *) OUT="$HERE/$OUT";; esac
mkdir -p "$(dirname "$OUT")"

harness_env || exit 2
# shellcheck disable=SC2086
harness_start "$MAP" "$MASK" "$OUT.harness.log" ${SWEEP_LAUNCH_ARGS:-}
trap harness_stop EXIT

nice -n 10 python3 "$HERE/sweep_planner.py" --out "$OUT" --map-name "$(basename "$MAP" .yaml)" \
  --expect-map "$MAP" --note "launch_args=${SWEEP_LAUNCH_ARGS:-} domain=$DOM" "$@"
RC=$?
grep -E "plugin failed to plan|Failed to create plan|FATAL|exception" "$OUT.harness.log" | tail -n 5
exit $RC
