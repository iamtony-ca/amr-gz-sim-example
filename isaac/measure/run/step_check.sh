#!/bin/bash
# [정리 11-18] commit 하나 뒤 확인 (호스트 tony). 옛 IFW measure/layout/s5g/step_g.sh 의 일반판.
#   bash step_check.sh <이름표> <기준 이름표> [추가 gz 계획...]
#   ① sync (SYNC_SKIP_AM=1, STEP_SYNC=0 이면 건너뜀) → ② --verify → ③ dry 셋 (Isaac R1·R5, gz R4) → ④ <기준>{,gz} 와 dry_diff
#   ⑤ launch --show-args (SW 스냅샷의 field_stack·simulation 인자 이름) → <기준> 의 것과 diff (있을 때)
#   dry 출력 ${SIM_DRY_ROOT:-SW/results/dry}/<이름표>{,gz}/ (이미 있으면 멈춤), 기록 ${STEP_LOG:-SIM_MEASURE_OUT/step}/<이름표>_*.txt
#   판 표식이 있으면 sync_src.sh 가 거부한다. 판은 띄우지 않는다.
#   계획 바꾸기: STEP_ISAAC_PLANS="a b", STEP_GZ_PLANS="c" (기본 isf_scale_n1_s5h_cad_a_amcl isf_scale_n1_s5on_cad_a_carto / long10h_r2_smoke_s5)
set -u
T=${1:?이름표}; BASE=${2:?기준 이름표}; shift 2
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); MC=$(cd "$HERE/../compare" && pwd)
case "$HERE" in */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};; */sim_ws/*) _W=${HERE%%/sim_ws/*};; *) _W=;; esac
W=${SIM_WORK:-$_W}; [ -n "$W" ] || { echo "SIM_WORK 를 준다"; exit 2; }
SW=${SIM_SW:-$W/sim_ws}; SR=${SIM_SR:-$W/v2_ws/src/amr-gz-sim-example}
CTR=${SIM_CONTAINER:-isaac-sim-620}
_c () { case "$1" in */volume/*) echo "/isaac-sim/volume/${1#*/volume/}";; *) echo "$1";; esac; }   # 호스트 → 컨테이너 표기
CSW=$(_c "$SW")
DRY=${SIM_DRY_ROOT:-$SW/results/dry}
LOGD=${STEP_LOG:-${SIM_MEASURE_OUT:-$SW/results/measure}/step}; mkdir -p "$LOGD" || exit 2
for x in "$T" "${T}gz"; do [ -e "$DRY/$x" ] && { echo "이미 있다: $DRY/$x — 중단"; exit 2; }; done
SYNC=$SR/isaac/ws/sync_src.sh
if [ "${STEP_SYNC:-1}" = 1 ]; then
  SYNC_SKIP_AM=1 bash "$SYNC" > "$LOGD/${T}_sync.txt" 2>&1 || { echo "sync rc $?"; tail -5 "$LOGD/${T}_sync.txt"; exit 3; }
  grep -E '^  (amr-gz-sim-example|sr:|cad:|priv:|retire)' "$LOGD/${T}_sync.txt" | head -20
fi
bash "$SYNC" --verify > "$LOGD/${T}_verify.txt" 2>&1 && echo "verify OK $(grep -c '^OK' "$LOGD/${T}_verify.txt")" || { echo "verify DIFF"; cat "$LOGD/${T}_verify.txt"; exit 3; }
echo "SYNC_INFO $(grep '^source amr-gz-sim-example' "$SW/src/SYNC_INFO" | cut -c1-80)"
H=$CSW/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/multi
DR=$CSW/measure/run/dry_run.sh   # SW 배포본 (스냅샷과 같은 판본)
IP=${STEP_ISAAC_PLANS:-isf_scale_n1_s5h_cad_a_amcl isf_scale_n1_s5on_cad_a_carto}; GP=${STEP_GZ_PLANS:-long10h_r2_smoke_s5}
# shellcheck disable=SC2086
docker exec -u isaac-sim "$CTR" bash "$DR" "$T" "$H" $IP
# shellcheck disable=SC2086
docker exec -u isaac-sim -e DRY_GZ=1 "$CTR" bash "$DR" "${T}gz" "$H" $GP "$@"
python3 -I "$MC/dry_diff.py" "$DRY/$BASE" "$DRY/$T" --map '"written": "[^"]*"=>"written": <WR>' > "$LOGD/${T}_vs_${BASE}.txt" 2>&1; echo "isaac vs $BASE rc $?"
python3 -I "$MC/dry_diff.py" "$DRY/${BASE}gz" "$DRY/${T}gz" --skip 's5g_gz_*' --map 'gz_partition=sim_\S+=>gz_partition=<P>' --map '"written": "[^"]*"=>"written": <WR>' > "$LOGD/${T}gz_vs_${BASE}gz.txt" 2>&1; echo "gz vs ${BASE}gz rc $?"
grep -E '^(DIFF|ONLY)|^   [-+]' "$LOGD/${T}_vs_${BASE}.txt" "$LOGD/${T}gz_vs_${BASE}gz.txt" | cut -c1-260 | head -40
# shellcheck disable=SC2016
docker exec -u isaac-sim "$CTR" bash -c 'source "$1/env.sh" >/dev/null 2>&1; S=$1/src/amr-gz-sim-example/mobile_robot_gz_sim/launch
  for f in field_stack simulation; do echo "== $f"; ros2 launch "$S/$f.launch.py" --show-args 2>&1 | sed -n "s/^    '"'"'\([a-z_0-9]*\)'"'"':.*/\1/p" | sort; done' _ "$CSW" > "$LOGD/${T}_show_args.txt" 2>&1
echo "show-args $(grep -vc '^==' "$LOGD/${T}_show_args.txt") 인자"
if [ -f "$LOGD/${BASE}_show_args.txt" ]; then diff "$LOGD/${BASE}_show_args.txt" "$LOGD/${T}_show_args.txt" > /dev/null && echo "show-args = $BASE" || { echo "show-args 다름:"; diff "$LOGD/${BASE}_show_args.txt" "$LOGD/${T}_show_args.txt" | head; }; fi
