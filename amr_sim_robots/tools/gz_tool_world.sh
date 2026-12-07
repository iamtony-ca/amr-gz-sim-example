#!/bin/bash
# [S6 c7] 시험용 gz 빈 월드 + 로봇 N 대 (컨테이너 isaac-sim, 판 아님 — 판 표식 ISF_RUN 없음). 도구 구역 도메인 190 (월드)·191+i (로봇).
#   bash gz_tool_world.sh start <출력 폴더> <legacy|simple|cad> <MID:X:Y:YAW_DEG> ...   → 월드·스폰을 띄우고 '[tool] ready' 까지 기다림
#   bash gz_tool_world.sh stop <출력 폴더>                                            → 이 스크립트가 띄운 프로세스 그룹만 (pids.txt) TERM → KILL
# 월드 = net_grid34.sdf 에서 벽 모델만 뺀 것 (물리 0.01 s·센서·IMU 시스템 그대로) → <출력>/empty_gz.sdf. GZ_PARTITION = s6tool_<pid>.
# 로봇마다 spawn_robot.launch.py (RSP + ros_gz_bridge + create, robot_model:=<모델>, gz_prefix /r<MID>). 로그 <출력>/{world,rN}.log
set -u
CMD=${1:?start|stop}; O=${2:?출력 폴더}
SW=${SW:-/isaac-sim/volume/work/sim_ws}
if [ "$CMD" = stop ]; then
  [ -f "$O/pids.txt" ] || { echo "[tool] pids.txt 없음"; exit 0; }
  while read -r p; do kill -TERM -- "-$p" 2>/dev/null; done < "$O/pids.txt"
  sleep 5
  while read -r p; do kill -KILL -- "-$p" 2>/dev/null; done < "$O/pids.txt"
  sleep 1
  left=0; while read -r p; do for q in $(ps -eo pid=,pgid= | awk -v g="$p" '$2==g{print $1}'); do left=$((left+1)); done; done < "$O/pids.txt"
  echo "[tool] stop: 남은 프로세스 $left"
  exit 0
fi
MODEL=${3:?legacy|simple|cad}; shift 3
[ -e "$O/pids.txt" ] && { echo "[tool] 이미 있다: $O/pids.txt"; exit 2; }
[ $# -ge 1 ] && [ $# -le 9 ] || { echo "[tool] 로봇 1–9 대 (도메인 191+i 가 도구 구역 190–199 안이어야 한다): $# 대"; exit 2; }   # [11-19 고침]
mkdir -p "$O"
set +u; source "$SW/env.sh" > /dev/null 2>&1; set -u
export GZ_PARTITION=s6tool_$$ RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
python3 - "$SW/src/amr-gz-sim-example/mobile_robot_gz_sim/worlds/net_grid34.sdf" "$O/empty_gz.sdf" <<'PY'
import sys, xml.etree.ElementTree as ET
t = ET.parse(sys.argv[1]); w = t.getroot().find("world")
for m in list(w.findall("model")):
    if m.get("name") != "ground_plane":
        w.remove(m)
w.set("name", "s6_empty")
t.write(sys.argv[2])
PY
echo "gz_partition=$GZ_PARTITION model=$MODEL robots=$*" > "$O/TOOL_INFO"
ROS_DOMAIN_ID=190 setsid nohup ros2 launch mobile_robot_gz_sim gz_world.launch.py headless:=False gui:=False world:="$O/empty_gz.sdf" \
  < /dev/null > "$O/world.log" 2>&1 &
echo $! >> "$O/pids.txt"
sleep 12
i=0
for spec in "$@"; do
  IFS=: read -r mid x y yd <<< "$spec"
  dom=$((191 + i)); i=$((i + 1))
  yaw=$(python3 -c "import math; print(math.radians(float('$yd')))")
  ROS_DOMAIN_ID=$dom setsid nohup ros2 launch mobile_robot_gz_sim spawn_robot.launch.py robot_name:=r$mid gz_prefix:=/r$mid \
    x_pose:=$x y_pose:=$y yaw:=$yaw robot_model:=$MODEL < /dev/null > "$O/r$mid.log" 2>&1 &
  echo $! >> "$O/pids.txt"
  echo "r$mid domain $dom pose $x $y $yd" >> "$O/TOOL_INFO"
  sleep 4
done
sleep 10
echo "[tool] ready ($(wc -l < "$O/pids.txt") 프로세스 그룹)"
