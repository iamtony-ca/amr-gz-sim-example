#!/bin/bash
# [N12 12-07] gz 명령 끊김 시험 (판 아님): gz_tool_world (simple 로봇 1 대, 도메인 191) + [cmd_watchdog] + cmd_cut.py → stop
#   bash wd_test_gz.sh <태그> <on|off> [timeout s]   on = env SIM_CMD_TIMEOUT (spawn_robot 브리지가 /cmd_vel_wd 를 바퀴로) + cmd_watchdog
T=$1; MODE=$2; TO=${3:-1.0}
SW=/isaac-sim/volume/work/sim_ws; SRT=$SW/src/amr-gz-sim-example; HERE=$SRT/isaac/measure/wd
P=${WD_TEST_ROOT:-/isaac-sim/volume/work/v2_ws/src/amr_sim_private/history/n12_wd}/$T; [ -e "$P" ] && { echo "있다 $P"; exit 2; }; mkdir -p "$P"
source $SW/env.sh >/dev/null 2>&1
[ "$MODE" = on ] && export SIM_CMD_TIMEOUT=$TO || unset SIM_CMD_TIMEOUT
bash $SRT/amr_sim_robots/tools/gz_tool_world.sh start "$P/world" simple 1:0:0:0 > "$P/tool.log" 2>&1
export ROS_DOMAIN_ID=191
if [ "$MODE" = on ]; then setsid nohup ros2 run amr_sim_bridge cmd_watchdog --ros-args -p use_sim_time:=true -p timeout:=$TO < /dev/null > "$P/wd.log" 2>&1 & echo $! > "$P/wd.pid"; sleep 5; fi
python3 -B $HERE/cmd_cut.py --mid 1 --v 0.3 --on 3 --after 6 --out "$P/cut.json" > "$P/cut.log" 2>&1; echo "mode $MODE cut rc $?" > "$P/INFO"
[ -f "$P/wd.pid" ] && { W=$(cat "$P/wd.pid"); kill -TERM -- -$W 2>/dev/null; kill -TERM $W 2>/dev/null; }
bash $SRT/amr_sim_robots/tools/gz_tool_world.sh stop "$P/world" >> "$P/tool.log" 2>&1
cat "$P/INFO"; cat "$P/cut.json" 2>/dev/null; echo; tail -2 "$P/cut.log"; grep -c "cmd_vel_wd" "$P/world/r1.log" 2>/dev/null
