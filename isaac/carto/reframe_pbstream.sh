#!/bin/bash
# [isaac_fleet_ws carto] pbstream 의 전역 자세를 T 로 옮긴다 (C=carto 매핑 프레임 → M=지도 프레임).
#   bash reframe_pbstream.sh <in.bag.pbstream> <out.pbstream> <tx> <ty> <yaw_rad> [domain=194]
# 방법: 필드 cartographer_ros 포크의 다중 지도 기능 (lua use_multi_trajectories=true + STATE_FILENAMES/STATE_POSES →
#   MapBuilderBridge::LoadMultiStates → MapBuilder::LoadState(stream, frozen, initial_pose)) 이 서브맵·노드·landmark 의
#   전역 자세에 initial_pose 를 곱한다 (상대 constraint·지역 자세는 그대로). 그 상태를 트래젝토리 없이 (-start_trajectory_with_default_topics=false)
#   올린 뒤 /write_state 로 다시 쓴다. lua 는 하네스와 같은 cartographer_sim_localization.lua 에서 use_multi_trajectories 한 줄과
#   states.lua 만 바꾼 임시 사본 (판 폴더 안). 실행은 isaac-sim-620 안 (env.sh), 도메인 194 ([g2 11-18] 도구 구역, 예전 179) (토픽 없음, 서비스만).
set -e
IN=$(readlink -f "$1"); OUT=$2; TX=$3; TY=$4; YAW=$5; DOM=${6:-194}
[ -f "$IN" ] && [ -n "$YAW" ] || { echo "usage: $0 in.bag.pbstream out.pbstream tx ty yaw_rad [domain]"; exit 2; }
case "$IN" in *.bag.pbstream) ;; *) echo "입력 이름은 *.bag.pbstream 이어야 한다 (LoadMultiStates 가 <stem>.bag.pbstream 을 붙인다)"; exit 2;; esac
OUT=$(readlink -m "$OUT")
WS=${MY_WS_DIR:-$(cd "$(dirname "$0")/.." && pwd)}   # [S4h-c] 예전 isaac_fleet_ws 고정
source "$WS/env.sh" >/dev/null 2>&1
export ROS_DOMAIN_ID=$DOM
CFG=$(mktemp -d "$(dirname "$OUT")/reframe_cfg_XXXX"); chmod 775 "$CFG"   # mktemp 0700 은 ACL mask 를 좁힌다
SRC=$(ros2 pkg prefix mobile_robot_gz_sim)/share/mobile_robot_gz_sim/configs
sed 's/use_multi_trajectories = false/use_multi_trajectories = true/' "$SRC/cartographer_sim_localization.lua" > "$CFG/reframe.lua"
grep -q 'use_multi_trajectories = true' "$CFG/reframe.lua" || { echo "lua 치환 실패"; exit 3; }
STEM=$(basename "$IN" .bag.pbstream)
cat > "$CFG/states.lua" <<EOF
-- [isaac_fleet_ws carto] reframe_pbstream.sh 가 만든 임시 states.lua (state_pose = {x, y, yaw[rad]} = T: C -> M)
STATE_FILENAMES = { state_filename_0 = "$STEM", }
STATE_POSES = { state_pose_0 = { $TX, $TY, $YAW }, }
EOF
LOG="$CFG/cartographer_reframe.log"
setsid ros2 run cartographer_ros cartographer_node -configuration_directory "$CFG" -configuration_basename reframe.lua \
    -load_state_filename "$(dirname "$IN")/" -start_trajectory_with_default_topics=false > "$LOG" 2>&1 < /dev/null &
PID=$!
cleanup () { kill -INT -- -$PID 2>/dev/null || true; for _ in $(seq 1 20); do kill -0 $PID 2>/dev/null || break; sleep 0.5; done; kill -9 -- -$PID 2>/dev/null || true; }
trap cleanup EXIT
for i in $(seq 1 60); do
  ros2 service list 2>/dev/null | grep -qx /write_state && break
  kill -0 $PID 2>/dev/null || { echo "cartographer 가 죽었다:"; tail -20 "$LOG"; exit 4; }
  sleep 1
done
grep -q "Load State" "$LOG" || { echo "LoadMultiStates 가 안 불렸다:"; tail -20 "$LOG"; exit 4; }
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '$OUT', include_unfinished_submaps: true}" | tail -2
test -s "$OUT" || { echo "쓰기 실패"; tail -20 "$LOG"; exit 5; }
sha256sum "$OUT"
echo "reframe ok: T=($TX, $TY, $YAW) cfg+log: $CFG"
