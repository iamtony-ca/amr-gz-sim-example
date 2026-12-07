#!/bin/bash
# [N12 12-07] Isaac 명령 끊김 시험 (판 아님): run_fleet 1 대 빈 월드 (도메인 195) + [cmd_watchdog] + cmd_cut.py → 정리 (우리 그룹만)
#   bash wd_test.sh <태그> <on|off> [timeout s]     on = --cmd-topic cmd_vel_wd + cmd_watchdog, off = 예전 (cmd_vel 그대로)
T=$1; MODE=$2; TO=${3:-1.0}
SW=/isaac-sim/volume/work/sim_ws; HERE=$SW/src/amr-gz-sim-example/isaac/measure/wd
P=${WD_TEST_ROOT:-/isaac-sim/volume/work/v2_ws/src/amr_sim_private/history/n12_wd}/$T; [ -e "$P" ] && { echo "있다 $P"; exit 2; }; mkdir -p "$P"
CT=cmd_vel; [ "$MODE" = on ] && CT=cmd_vel_wd
setsid nohup $SW/isaac/run_fleet.sh --robot 1:0:0:0:195 --robot-model cad --world-sdf $SW/isaac/worlds/empty.sdf --cmd-topic $CT --duration 150 \
  < /dev/null > "$P/fleet.log" 2>&1 &
FP=$!; echo "mode $MODE timeout $TO cmd_topic $CT" > "$P/INFO"
for k in $(seq 1 150); do grep -q '^\[fleet\] RTF' "$P/fleet.log" && break; sleep 1; done
( source $SW/env.sh >/dev/null 2>&1; export ROS_DOMAIN_ID=195
  for k in $(seq 1 24); do timeout 8 ros2 topic list --no-daemon 2>/dev/null | grep -qx /model/r1/pose && break; sleep 5; done
  if [ "$MODE" = on ]; then setsid nohup ros2 run amr_sim_bridge cmd_watchdog --ros-args -p use_sim_time:=true -p timeout:=$TO < /dev/null > "$P/wd.log" 2>&1 & echo $! > "$P/wd.pid"; sleep 5; fi
  python3 -B $HERE/cmd_cut.py --mid 1 --v 0.3 --on 3 --after 6 --out "$P/cut.json" > "$P/cut.log" 2>&1; echo "cut rc $?" >> "$P/INFO"
  [ -f "$P/wd.pid" ] && { W=$(cat "$P/wd.pid"); kill -TERM -- -$W 2>/dev/null; kill -TERM $W 2>/dev/null; } )
kill -TERM -- -$FP 2>/dev/null; for k in $(seq 1 30); do kill -0 $FP 2>/dev/null || break; sleep 1; done; kill -KILL -- -$FP 2>/dev/null
cat "$P/INFO"; cat "$P/cut.json" 2>/dev/null; echo; grep -h "cmd_watchdog" "$P/wd.log" 2>/dev/null | tail -2 | cut -c1-160
