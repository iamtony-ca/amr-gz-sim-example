#!/bin/bash
# [S6] Isaac 도구 시험 하나 (컨테이너 isaac-sim, 판 아님): run_fleet (빈 월드, 도메인 195+i) → verify_fleet → [drive_test] → 정리 (우리 PID 만).
#   bash isaac_tool_test.sh <태그> <gz|cad|simple> <drive 0|1> <verify 추가 인자> <MID:X:Y:YAW> ...
T=$1; M=$2; DRV=$3; VX=$4; shift 4
P=${S6_TEST_ROOT:-/isaac-sim/volume/work/v2_ws/src/amr_sim_private/history/measure_layout/s6/tests}/$T   # 출력 PRIV (git 밖)
SRT=/isaac-sim/volume/work/v2_ws/src/amr-gz-sim-example/amr_sim_robots/tools
SW=/isaac-sim/volume/work/sim_ws; E=$SW/isaac/worlds/empty.sdf
[ -e "$P" ] && { echo "이미 있다 $P"; exit 2; }
[ $# -ge 1 ] && [ $# -le 5 ] || { echo "로봇 1–5 대 (도메인 195+i 가 도구 구역 190–199 안이어야 한다): $# 대"; exit 2; }   # [11-19 고침]
mkdir -p "$P"
RA=(); VR=(); i=0; for s in "$@"; do RA+=(--robot "$s:$((195+i))"); VR+=(--robot "${s%%:*}:$((195+i))"); i=$((i+1)); done
DUR=$([ "$DRV" = 1 ] && echo 330 || echo 150)
setsid nohup $SW/isaac/run_fleet.sh "${RA[@]}" --robot-model "$M" --world-sdf "$E" --duration $DUR --stats-out "$P/fleet.json" \
  < /dev/null > "$P/fleet.log" 2>&1 &
FP=$!; echo "run_fleet pgid $FP model $M robots $* duration $DUR" > "$P/TOOL_INFO"
for k in $(seq 1 120); do grep -q '^\[fleet\] RTF' "$P/fleet.log" && break; sleep 1; done
grep -q '^\[fleet\] RTF' "$P/fleet.log" || { echo "Isaac 기동 실패"; kill -TERM -- -$FP; exit 3; }
( source $SW/isaac/tools/ros_env.sh >/dev/null 2>&1
  python3 -B $SW/isaac/tools/verify_fleet.py "${VR[@]}" --world-sdf "$E" $VX --out "$P/verify.json" > "$P/verify.log" 2>&1
  echo "verify rc $?"
  if [ "$DRV" = 1 ]; then python3 -B $SRT/drive_test.py --mid "${1%%:*}" --domain 195 --out "$P/drive.json" --csv "$P/drive.csv" > "$P/drive.log" 2>&1; echo "drive rc $?"; fi )
kill -TERM -- -$FP 2>/dev/null; for k in $(seq 1 30); do kill -0 $FP 2>/dev/null || break; sleep 1; done
kill -KILL -- -$FP 2>/dev/null
sleep 1; echo "남은 $(ps -eo pgid= | awk -v g=$FP '$1==g' | wc -l)"
grep '^\[fleet\] RESULT' "$P/fleet.log" | cut -c1-200
