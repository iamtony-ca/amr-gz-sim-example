#!/bin/bash
# depot 월드의 cartographer 지도(.pbstream)와 그에 대응하는 Nav2 지도(pgm/yaml)를 만든다.
#
#   1. simulation.launch.py(localization:=amcl) + cartographer(mapping) 기동
#   2. drive_waypoints.py 로 창고를 한 바퀴 주행 -> submap 축적
#   3. /finish_trajectory + /write_state -> depot_carto.bag.pbstream
#   4. cartographer_pbstream_to_ros_map -> depot_carto.pgm / depot_carto.yaml
#   5. 결과물을 <패키지>/maps/ 로 복사
#
# 결과물 3개는 simulation.launch.py localization:=cartographer 가 그대로 사용한다.
#
# 사용법: ./make_depot_carto_map.sh [출력_stem]        (기본 stem: depot_carto)

set -e
STEM="${1:-depot_carto}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PKG_SRC="$(dirname "$SCRIPT_DIR")"
WORK="$(mktemp -d /tmp/carto_map_XXXX)"

# 워크스페이스 루트는 이 스크립트 위치에서 역산한다. 워크스페이스 이름이나
# src 하위 구조가 바뀌어도 그대로 동작한다.
find_ws_dir() {
    local d="$1"
    while [ "$d" != "/" ] && [ -n "$d" ]; do
        if [ -f "$d/install/setup.bash" ] || [ -d "$d/src" ]; then
            echo "$d"; return 0
        fi
        d="$(dirname "$d")"
    done
    return 1
}
WS_DIR="$(find_ws_dir "$SCRIPT_DIR")"
WS_DIR="${WS_DIR:-$MY_WS_DIR}"
[ -n "$WS_DIR" ] || {
    echo "colcon 워크스페이스 루트를 찾지 못했습니다. $0 를 워크스페이스 안에 두고 실행하거나 MY_WS_DIR 를 지정하세요." >&2
    exit 2
}

source "/opt/ros/${MY_ROS_DIST:-jazzy}/setup.bash"
# 현장 코드가 다른 워크스페이스에 있으면 그쪽을 underlay 로 먼저 source 한다.
if [ -n "$MY_WS_DIR" ] && [ "$MY_WS_DIR" != "$WS_DIR" ] && [ -f "$MY_WS_DIR/install/setup.bash" ]; then
    source "$MY_WS_DIR/install/setup.bash"
fi
[ -f "$WS_DIR/install/setup.bash" ] || {
    echo "워크스페이스 install/setup.bash 를 찾지 못했습니다 (WS_DIR=$WS_DIR). 먼저 colcon build 하세요."
    exit 2
}
source "$WS_DIR/install/setup.bash"

echo "=== 1) sim + cartographer(mapping) 기동 ==="
# 이전 실행이 남긴 스택이 있으면 같은 도메인에서 AMCL/map_server//clock 이 두 벌
# 돌면서 Nav2 activate 가 실패한다. 시작 전에 반드시 정리한다.
bash "$SCRIPT_DIR/kill_sim.sh"

ros2 launch mobile_robot_gz_sim cartographer_mapping.launch.py \
    headless:=False use_rviz:=False > "$WORK/launch.log" 2>&1 &
LAUNCH_PID=$!

shutdown_sim() {
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    for _ in $(seq 1 20); do
        kill -0 "$LAUNCH_PID" 2>/dev/null || break
        sleep 1
    done
    kill -9 "$LAUNCH_PID" 2>/dev/null || true
    bash "$SCRIPT_DIR/kill_sim.sh" > /dev/null
}
trap shutdown_sim EXIT

for i in $(seq 1 90); do
    if ros2 service list 2>/dev/null | grep -q /write_state; then
        echo "cartographer 준비 완료 (${i}x2s)"
        break
    fi
    sleep 2
done
ros2 service list 2>/dev/null | grep -q /write_state || {
    echo "cartographer 기동 실패. 로그: $WORK/launch.log"; exit 2; }

# Nav2 가 실제로 active 될 때까지 기다린다. bt_navigator 만 떠 있고
# controller_server 가 아직 inactive 인 상태로 goal 을 보내면 전부 즉시 실패한다.
echo "Nav2 활성화 대기..."
for i in $(seq 1 60); do
    if [ "$(ros2 lifecycle get /controller_server 2>/dev/null | cut -d' ' -f1)" = "active" ] \
       && ros2 action list 2>/dev/null | grep -q navigate_to_pose; then
        echo "Nav2 active (${i}x2s)"
        break
    fi
    sleep 2
done
[ "$(ros2 lifecycle get /controller_server 2>/dev/null | cut -d' ' -f1)" = "active" ] || {
    echo "Nav2 활성화 실패. 로그: $WORK/launch.log"; exit 2; }
sleep 10

# cartographer trajectory 가 살아있는지(ACTIVE=0) 확인한다. 이전 실행에서 고아가 된
# `ros2 service call /finish_trajectory` 가 남아 있으면, 새로 뜬 cartographer 가
# 시작하자마자 트래젝토리를 닫아버려 submap 이 하나도 쌓이지 않는다.
TRAJ_STATE=$(ros2 service call /get_trajectory_states \
    cartographer_ros_msgs/srv/GetTrajectoryStates "{}" 2>/dev/null \
    | grep -o "trajectory_state=\[[0-9]*\]" | grep -o "[0-9]*")
if [ "$TRAJ_STATE" != "0" ]; then
    echo "cartographer trajectory 가 ACTIVE 가 아니다 (state=$TRAJ_STATE)."
    echo "고아 service call 프로세스가 있는지 확인하고 kill_sim.sh 를 돌린 뒤 다시 실행할 것."
    exit 2
fi
echo "cartographer trajectory ACTIVE 확인"

echo "=== 2) waypoint 주행 ==="
DRIVE_START=$SECONDS
python3 "$SCRIPT_DIR/drive_waypoints.py" || echo "(일부 waypoint 실패 - 계속 진행)"
DRIVE_SEC=$((SECONDS - DRIVE_START))
echo "주행 소요 ${DRIVE_SEC}s"
if [ "$DRIVE_SEC" -lt 60 ]; then
    echo "!! 주행이 ${DRIVE_SEC}s 만에 끝났다. goal 이 즉시 SUCCESS 로 끝났을 가능성이 크고"
    echo "!! (예: nav_to_pose 에 through_poses 트리가 걸려 있으면 {goals} 가 비어 바로 성공한다)"
    echo "!! 이 상태로는 submap 이 거의 안 쌓여 쓸 수 없는 pbstream 이 나온다."
    exit 2
fi

echo "=== 3) trajectory 종료 후 pbstream 저장 ==="
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory \
    "{trajectory_id: 0}" > /dev/null
sleep 5
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    "{filename: '$WORK/$STEM.bag.pbstream', include_unfinished_submaps: false}"
sleep 2
test -s "$WORK/$STEM.bag.pbstream" || { echo "pbstream 생성 실패"; exit 2; }

echo "=== 4) pbstream -> Nav2 지도(pgm/yaml) ==="
shutdown_sim
sleep 2
# 우선 오프라인 변환기를 쓰고, 실패하면 현장 방식(save_map_nav2.sh 와 동일한
# map_saver_cli)으로 폴백한다. pbstream_to_ros_map 은 submap slice 가 빈약하면
# cairo surface 생성에 실패하며 죽는다.
if ! ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
        -pbstream_filename "$WORK/$STEM.bag.pbstream" \
        -map_filestem "$WORK/$STEM" \
        -resolution 0.05 || [ ! -s "$WORK/$STEM.pgm" ]; then
    echo "pbstream_to_ros_map 실패 -> pbstream_map_publisher + map_saver_cli 로 폴백"
    ros2 run cartographer_ros cartographer_pbstream_map_publisher \
        -pbstream_filename "$WORK/$STEM.bag.pbstream" -resolution 0.05 \
        > "$WORK/map_publisher.log" 2>&1 &
    PUB_PID=$!
    sleep 10
    (cd "$WORK" && ros2 run nav2_map_server map_saver_cli -f "$STEM" --ros-args -p use_sim_time:=false)
    kill -9 "$PUB_PID" 2>/dev/null || true
fi

echo "=== 5) 패키지 maps/ 로 복사 ==="
# 변환기가 yaml 의 image 를 임시 디렉터리 절대경로로 써 놓기 때문에 파일명만 남긴다.
sed -i "s|^image: .*/\\([^/]*\\.pgm\\)$|image: \\1|" "$WORK/$STEM.yaml"

cp "$WORK/$STEM.bag.pbstream" "$PKG_SRC/maps/"
cp "$WORK/$STEM.pgm" "$PKG_SRC/maps/"
cp "$WORK/$STEM.yaml" "$PKG_SRC/maps/"
ls -la "$PKG_SRC/maps/$STEM".*
echo
echo "완료. 이제 아래로 현장과 동일한 cartographer localization 으로 돌릴 수 있다:"
echo "  ros2 launch mobile_robot_gz_sim simulation.launch.py headless:=False use_rviz:=False"
