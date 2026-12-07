#!/bin/bash
# [O41 12-07] Isaac PLC 정면 접근 (컨테이너 isaac-sim, 판 아님): run_fleet (상자 월드, 로봇 1 대 도메인 195, --cmd-topic cmd_vel_plc)
#   + safety_plc_emu.py (같은 도메인) → plc_approach.py → 정리 (우리 프로세스 그룹만).
#   bash plc_approach.sh <태그> <cad|simple> <v m/s> [run_fleet 추가 인자 ...]
#   출력 ${PLC_TEST_ROOT:-PRIV/history/o41_plc}/<태그>/ (git 밖)
T=$1; M=$2; V=$3; shift 3
SW=/isaac-sim/volume/work/sim_ws; HERE=$SW/src/amr-gz-sim-example/isaac/measure/plc
P=${PLC_TEST_ROOT:-/isaac-sim/volume/work/v2_ws/src/amr_sim_private/history/o41_plc}/$T
[ -e "$P" ] && { echo "이미 있다 $P"; exit 2; }
mkdir -p "$P"
setsid nohup $SW/isaac/run_fleet.sh --robot 1:0:0:0:195 --robot-model "$M" --world-sdf $HERE/plc_box_world.sdf --cmd-topic cmd_vel_plc \
  --duration 200 --stats-out "$P/fleet.json" "$@" < /dev/null > "$P/fleet.log" 2>&1 &
FP=$!; echo "run_fleet pgid $FP model $M v $V args $*" > "$P/TOOL_INFO"
for k in $(seq 1 150); do grep -q '^\[fleet\] RTF' "$P/fleet.log" && break; sleep 1; done
grep -q '^\[fleet\] RTF' "$P/fleet.log" || { echo "Isaac 기동 실패"; kill -TERM -- -$FP; exit 3; }
( source $SW/env.sh >/dev/null 2>&1; export ROS_DOMAIN_ID=195
  # Isaac ROS 토픽이 RTF 첫 줄보다 늦게 나올 수 있다 (12-07 첫 판: 기동이 느려 30 s 안에 없음) → /model/r1/pose 가 보일 때까지 (최대 120 s)
  for k in $(seq 1 24); do timeout 8 ros2 topic list --no-daemon 2>/dev/null | grep -qx /model/r1/pose && break; sleep 5; done
  echo "pose topic wait $k" >> "$P/TOOL_INFO"
  setsid nohup ros2 run mobile_robot_gz_sim safety_plc_emu.py --ros-args -p use_sim_time:=true < /dev/null > "$P/emu.log" 2>&1 &
  echo $! > "$P/emu.pid"; sleep 8
  python3 -B $HERE/plc_approach.py --mid 1 --v "$V" --sec 25 --wait 60 --out "$P" ${PLC_FRONT:+--front $PLC_FRONT} > "$P/approach.log" 2>&1; echo "approach rc $?" >> "$P/TOOL_INFO"
  EP=$(cat "$P/emu.pid"); kill -TERM -- -$EP 2>/dev/null; kill -TERM $EP 2>/dev/null )
kill -TERM -- -$FP 2>/dev/null; for k in $(seq 1 30); do kill -0 $FP 2>/dev/null || break; sleep 1; done
kill -KILL -- -$FP 2>/dev/null
sleep 1; echo "남은 run_fleet $(ps -eo pgid= | awk -v g=$FP '$1==g' | wc -l)" >> "$P/TOOL_INFO"
cat "$P/TOOL_INFO"; tail -1 "$P/approach.log"
