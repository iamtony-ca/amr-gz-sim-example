#!/bin/bash
# [정리 11-18] launch 정적 검사 묶음 (컨테이너 isaac-sim, 판을 띄우지 않는다). 옛 IFW measure/layout/s5g/run_static.sh + s5h launch_static_check 의 일반판.
#   bash run_static.sh <이름표> [lua 폴더]
#   검사 대상 = SW 스냅샷의 mobile_robot_gz_sim/launch (STATIC_LAUNCH_DIR 로 바꿈, 예: SR 작업 트리)
#   ① carto_static_check.py 다섯 (+ lua 폴더를 주면 gz 하네스 하나) ② launch_static_check.py --expect h (isaac·gz)
#   출력 ${SIM_MEASURE_OUT:-SW/results/measure}/static/static_<이름표>.txt (이미 있으면 거부). 임시 폴더는 /tmp 에 만들고 끝에 지운다.
set -u
T=${1:?이름표}; LUA=${2:-}
case "$T" in */*|*..*) echo "[run_static] 이름표에 / 를 쓰지 않는다"; exit 2;; esac
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "$HERE" in */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};; */sim_ws/*) _W=${HERE%%/sim_ws/*};; *) _W=;; esac
SW=${SIM_SW:-${SIM_WORK:-$_W}/sim_ws}
[ -f "$SW/env.sh" ] || { echo "[run_static] SW 를 못 찾는다 ($SW)"; exit 2; }
LD=${STATIC_LAUNCH_DIR:-$SW/src/amr-gz-sim-example/mobile_robot_gz_sim/launch}
PB=${STATIC_PB:-$SW/maps/net_grid34_carto.bag.pbstream}
OD=${SIM_MEASURE_OUT:-$SW/results/measure}/static; mkdir -p "$OD" || exit 2
O=$OD/static_$T.txt
[ -e "$O" ] && { echo "[run_static] 이미 있다: $O"; exit 2; }
set +u; source "$SW/env.sh" >/dev/null 2>&1; set -u   # env.sh 는 set -u 를 견디지 않는다
TMPD=$(mktemp -d /tmp/run_static.XXXXXX) || exit 2
trap 'rm -rf "$TMPD"' EXIT
export PYTHONPYCACHEPREFIX=$TMPD/pyc CS_TMP=$TMPD
: > "$O"
echo "# run_static $T  launch=$LD  pb=$PB  $(date '+%F %T')" >> "$O"
run () { echo "=== carto $*" >> "$O"; python3 "$HERE/carto_static_check.py" "$LD" "$@" >> "$O" 2>&1; r=$?; echo "rc=$r" >> "$O"; echo "$r carto $*"; }
run --backend isaac --loc cartographer --pb "$PB" --expect isaac
run --backend isaac --loc cartographer --expect isaac
run --backend isaac --loc amcl --expect amcl
run --backend gz --loc amcl --expect amcl
run --backend gz --loc cartographer --expect gz_standalone
[ -n "$LUA" ] && run --backend gz --loc cartographer --pb "$PB" --lua-dir "$LUA" --expect gz_harness
for b in isaac gz; do
  echo "=== launch --backend $b --expect h" >> "$O"; python3 "$HERE/launch_static_check.py" "$LD" --backend $b --expect h >> "$O" 2>&1; r=$?; echo "rc=$r" >> "$O"; echo "$r launch --backend $b"
done
grep -E '^(RESULT|  -)' "$O" | sort | uniq -c
