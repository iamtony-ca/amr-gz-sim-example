#!/usr/bin/env bash
# GridBased 파라미터를 하나씩 바꿔 가며 같은 질의 묶음을 다시 보낸다 (원인 범위 좁히기용).
# 하네스 기동 -> 변형별 질의 -> 하네스 종료 를 한 번에 한다. 각 변형 뒤에는 현장 값으로 되돌린다.
#
# 사용: ./exp_params.sh <map yaml> <keepout yaml|''> <out dir> [sweep_planner.py 질의 인자...]
#   질의 인자를 안 주면 grid34 재현 질의 (README 4절).
#   EXP_MODE=repeat : 파라미터를 바꾸지 않고 반복 + 같은 값 재설정(A* 재생성) 만 해서 상태 의존성 확인
# 참고: 파라미터를 바꾸면 smac 의 dynamic parameter callback 이 A* 를 다시 만든다.
#       oracle 서버는 쓰지 않는다 (oracles:=false static:=false 로 기동).
#       SWEEP_LAUNCH_ARGS 로 launch 인자 추가 (예 costmap_res:=param).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/harness_lib.sh"
MAP="${1:?map yaml}"; MASK="${2-}"; OUTD="${3:?out dir}"; shift 3
case "$MAP" in /*) ;; *) MAP="$HERE/$MAP";; esac
if [ -n "$MASK" ]; then case "$MASK" in /*) ;; *) MASK="$HERE/$MASK";; esac; fi
case "$OUTD" in /*) ;; *) OUTD="$HERE/$OUTD";; esac
mkdir -p "$OUTD"
if [ $# -eq 0 ]; then
  set -- "--starts=-7.425,0.225,0;-7.425,0.225,90;-17.475,0.125,90" --dists 1.5,1.8 --bearings 195,30 \
         --goal-yaws 75,300,255
fi

harness_env || exit 2
# shellcheck disable=SC2086
harness_start "$MAP" "$MASK" "$OUTD/harness.log" oracles:=false static:=false ${SWEEP_LAUNCH_ARGS:-}
trap harness_stop EXIT

P=/planner_server; G=GridBased
run() {
  local name="$1"; shift
  nice -n 10 python3 "$HERE/sweep_planner.py" --out "$OUTD/$name" --oracles '' --settle 1 \
    --map-name "$(basename "$MAP" .yaml)" --expect-map "$MAP" "$@" > "$OUTD/$name.out" 2>&1
  echo "$name $(grep SUMMARY "$OUTD/$name.out" | sed 's/.*"counts": \({[^}]*}\).*/\1/')"
}
pset() { ros2 param set --no-daemon "$P" "$G.$1" "$2" > /dev/null; echo "  set $G.$1=$2"; }

if [ "${EXP_MODE:-params}" = "repeat" ]; then
  # 같은 질의를 반복 + 값이 같은 재설정(A* 재생성만 유발)으로 상태 의존성 확인
  run rep1 "$@"; run rep2 "$@"; sleep 20; run rep3_after20s "$@"
  pset max_planning_time 5.0; run reinit_same_values "$@"
  run rep4 "$@"
  exit 0
fi
run base "$@"
pset tolerance 0.25; run tol025 "$@"; pset tolerance 0.01
pset analytic_expansion_max_length 3.0; run ae_len3 "$@"
pset analytic_expansion_max_length 50.0; run ae_len50 "$@"
pset analytic_expansion_ratio 3.5; run ae_len50_ratio35 "$@"; pset analytic_expansion_ratio 1.2
pset analytic_expansion_max_length 1.5
pset angle_quantization_bins 72; run bins72 "$@"; pset angle_quantization_bins 144
pset motion_model_for_search REEDS_SHEPP; run reeds_shepp "$@"; pset motion_model_for_search DUBIN
run base_again "$@"
