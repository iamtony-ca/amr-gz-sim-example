#!/bin/bash
# [S5h 11-18, 정리 11-18: isaac/measure/run 으로, 옛 IFW measure/layout/s5h/merger_probe.sh] 판 도중 merger·respawn 확인 probe
#   (컨테이너 isaac-sim). 한 번만 돈다. 판 폴더에는 쓰지 않는다. SW = CSW env, 없으면 이 파일 위치.
#   bash merger_probe.sh <판 폴더 (컨테이너 표기, .../n1)> <출력 파일>
# 판의 로봇 도메인 (robots.env 4번째 칸) 에서: ros2 node list / param get min_height / param dump (모두 --no-daemon),
#   tf2_echo base_link front_laser_link·back_laser_link (timeout 10 s, 라이다 z 확인, 설계 5.2 R3).
# 판 표식 (ISF_RUN·SIM_RUN) 을 물려받지 않게 env 에서 뺀다 (stop_multi 대상 아님, 끝나면 남는 프로세스 없음).
D=${1:?판 폴더}; OUT=${2:?출력}
unset ISF_RUN SIM_RUN
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "$HERE" in */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};; */sim_ws/*) _W=${HERE%%/sim_ws/*};; *) _W=;; esac
WS=${CSW:-${SIM_SW:-${SIM_WORK:-$_W}/sim_ws}}
[ -f "$WS/env.sh" ] || { echo "[merger_probe] env.sh 없음: $WS"; exit 2; }
source "$WS/env.sh" >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
mkdir -p "$(dirname "$OUT")"
{
echo "== $(date '+%F %T') merger_probe 판 $D"
while read -r mid name prefix domain rest; do
  export ROS_DOMAIN_ID=$domain
  echo "== 로봇 $name domain $domain RMW $RMW_IMPLEMENTATION CYCLONEDDS_URI $CYCLONEDDS_URI"
  echo "-- ros2 node list --no-daemon (merger·velocity·winros)"
  timeout 30 ros2 node list --no-daemon 2>&1 | grep -E 'merger|velocity|winros|^$' ; echo "(rc ${PIPESTATUS[0]})"
  echo "-- ros2 param get --no-daemon /scan_merger_node min_height"
  timeout 30 ros2 param get --no-daemon /scan_merger_node min_height 2>&1; echo "(rc $?)"
  echo "-- ros2 param get --no-daemon /three_scan_merger_node min_height (기대: 노드 없음)"
  timeout 30 ros2 param get --no-daemon /three_scan_merger_node min_height 2>&1; echo "(rc $?)"
  echo "-- ros2 param dump --no-daemon /scan_merger_node"
  timeout 30 ros2 param dump --no-daemon /scan_merger_node 2>&1; echo "(rc $?)"
  for f in front_laser_link back_laser_link; do
    echo "-- tf2_echo base_link $f (timeout 10 s)"
    timeout -s INT 10 ros2 run tf2_ros tf2_echo base_link $f 2>&1 | grep -E 'Translation|Rotation|RPY \(degree\)|Exception|Could not' | head -6
  done
done < "$D/robots.env"
echo "== $(date '+%F %T') 끝"
} > "$OUT" 2>&1
