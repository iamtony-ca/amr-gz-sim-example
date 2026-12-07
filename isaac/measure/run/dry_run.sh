#!/bin/bash
# [정리 11-18] dry 판 묶음 (컨테이너 isaac-sim). 옛 IFW measure/layout/s5/dry_run.sh 의 일반판.
#   bash dry_run.sh <이름표> <하네스 multi 폴더 (컨테이너 표기)> <계획>...
#   출력 ${SIM_DRY_ROOT:-SW/results/dry}/<이름표>/ — 이미 있으면 거부한다 (옛 판은 rm -rf 했다. 새 이름표를 쓴다).
#   DRY_ENV="K=V ..." 로 env 추가. DRY_GZ=1: gz 판처럼 env.sh 를 source 한 뒤 SIM_BACKEND=gz (R4 기준 판의 명령과 같다).
#   SW = SIM_SW, 없으면 이 파일 위치 (SW/measure/run 또는 SR/isaac/measure/run → W/sim_ws).
#   [S9 T2] rc.txt 줄 = '<계획> rc=<run_plan rc> lm_rc=<판마다 launch_multi rc> dry=OK|FAIL(<이유>)' (옆의 dry_check.py).
#     옛 줄은 '<계획> rc=<n>' 뿐이라 launch_multi 가 멈춰도 rc=0 이었다. FAIL 이 하나라도 있으면 dry_run.sh rc 1 (옛: 늘 0).
set -u
L=${1:?이름표}; H=${2:?하네스 multi 폴더}; shift 2
[ $# -gt 0 ] || { echo "[dry_run] 계획이 없다"; exit 2; }
case "$L" in */*|*..*|'') echo "[dry_run] 이름표에 / 를 쓰지 않는다: $L"; exit 2;; esac
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "$HERE" in
  */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};;
  */sim_ws/*) _W=${HERE%%/sim_ws/*};;
  *) _W=;;
esac
SW=${SIM_SW:-${SIM_WORK:-$_W}/sim_ws}
[ -f "$SW/env.sh" ] || { echo "[dry_run] SW 를 못 찾는다 ($SW). SIM_SW 를 준다"; exit 2; }
ROOT=${SIM_DRY_ROOT:-$SW/results/dry}
OUT=$ROOT/$L
[ -e "$OUT" ] && { echo "[dry_run] 이미 있다: $OUT — 새 이름표를 쓴다"; exit 2; }
mkdir -p "$OUT" || exit 2
cd "$H/experiments" || exit 2
if [ "${DRY_GZ:-0}" = 1 ]; then set +u; source "$SW/env.sh" >/dev/null 2>&1; set -u; export SIM_BACKEND=gz; unset SIM_RUNS; fi
_bad=0
for p in "$@"; do
  # shellcheck disable=SC2086
  env -u ISF_RUN -u SIM_RUN SIM_DRY=1 SIM_DRY_RUNS="$OUT" SIM_RUNS="$OUT" ${DRY_ENV:-} bash run_plan.sh "$p" > "$OUT/$p.out" 2>&1; _rc=$?
  _ck=$(python3 -B -I "$HERE/dry_check.py" "$OUT" "$p" "$_rc" 2>&1 | tr '\n' ' ' | sed 's/ $//')   # [S9 T2] 판정은 글자로 (dry_check 가 죽으면 dry=OK 가 없어 FAIL)
  case "$_ck" in *dry=OK) ;; *) _bad=1;; esac
  echo "$p rc=$_rc $_ck" >> "$OUT/rc.txt"
done
cat "$OUT/rc.txt"
[ "$_bad" = 0 ] || exit 1
