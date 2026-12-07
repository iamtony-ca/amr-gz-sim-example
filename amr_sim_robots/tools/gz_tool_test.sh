#!/bin/bash
# [S6] gz 도구 시험 하나 (컨테이너 isaac-sim): 월드·스폰 → verify_fleet (자기 hit·단면·짧은 구동) → [drive_test] → 정리.
#   bash gz_tool_test.sh <태그> <legacy|simple|cad> <drive 0|1> <verify 추가 인자> <MID:X:Y:YAW> ...
T=$1; M=$2; DRV=$3; VX=$4; shift 4
P=${S6_TEST_ROOT:-/isaac-sim/volume/work/v2_ws/src/amr_sim_private/history/measure_layout/s6/tests}/$T   # 출력 PRIV (git 밖)
SRT=/isaac-sim/volume/work/v2_ws/src/amr-gz-sim-example/amr_sim_robots/tools
SW=/isaac-sim/volume/work/sim_ws
[ -e "$P" ] && { echo "이미 있다 $P"; exit 2; }
bash $SRT/gz_tool_world.sh start "$P" "$M" "$@" || exit 3
VR=(); i=0; for s in "$@"; do VR+=(--robot "${s%%:*}:$((191+i))"); i=$((i+1)); done
( source $SW/isaac/tools/ros_env.sh >/dev/null 2>&1
  python3 -B $SW/isaac/tools/verify_fleet.py "${VR[@]}" --world-sdf "$P/empty_gz.sdf" $VX --out "$P/verify.json" > "$P/verify.log" 2>&1
  echo "verify rc $?"
  if [ "$DRV" = 1 ]; then python3 -B $SRT/drive_test.py --mid "${1%%:*}" --domain 191 --out "$P/drive.json" --csv "$P/drive.csv" > "$P/drive.log" 2>&1; echo "drive rc $?"; fi )
bash $SRT/gz_tool_world.sh stop "$P"
grep -h 'rtf\|RTF' "$P/world.log" | tail -2
