#!/usr/bin/env bash
# 정적 planner 재현 하네스 기동 (ROS_DOMAIN_ID 91 기본). 기동한 PID 는 $OUT/pids 에 남긴다.
#   run_harness.sh <map.yaml> <mask.yaml> [domain]
# 정지: kill $(cat $OUT/pids)   (pkill -f 쓰지 말 것)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
set -e
MAP=$1; MASK=$2; DOM=${3:-91}; CRES=${4:-}
HERE=$(cd "$(dirname "$0")" && pwd)
# 실행 디렉터리는 HARNESS_OUT_ROOT (기본: 스크립트 옆). 같은 작업 폴더를 쓰는 다른 작업의 pkill -f 패턴에 걸리지 않게 바꿀 수 있다.
OUT=${HARNESS_OUT_ROOT:-$HERE}/run_$(basename "$MAP" .yaml)_d$DOM${CRES:+_r$CRES}
mkdir -p "$OUT"
set +u
source /opt/ros/jazzy/setup.bash
source ${WS}/install/setup.bash
export ROS_DOMAIN_ID=$DOM
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml
python3 "$HERE/gen_params.py" "$MAP" "$MASK" "$OUT/params.yaml" $CRES
P=$OUT/params.yaml
: > "$OUT/pids"
# [주의] sim 쪽 verify/harness/stopall.sh 는 cwd 가 ~/volume/work/v2_ws 아래이고 명령줄에
#   install/<pkg>/lib/ 가 든 프로세스를 전부 죽인다 (sim 판마다 호출). 하네스 노드는 cwd 를 OUT 으로 옮겨
#   띄운다 -> HARNESS_OUT_ROOT 를 v2_ws 밖(예: scratchpad)으로 주면 그 정리에 걸리지 않는다.
cd "$OUT"
# ros2 run 래퍼를 거치지 않고 실행 파일을 직접 띄운다 (래퍼만 죽고 노드가 남는 문제 방지)
exe() { local pfx; pfx=$(ros2 pkg prefix "$1"); echo "$pfx/lib/$1/$2"; }
run() { local name=$1; shift; nice -n 10 "$@" > "$OUT/$name.log" 2>&1 & echo $! >> "$OUT/pids"; }
run tf_map_odom $(exe tf2_ros static_transform_publisher) --frame-id map --child-frame-id odom
run tf_odom_base $(exe tf2_ros static_transform_publisher) --x ${BASE_X:--10.5} --y ${BASE_Y:-0.0} --frame-id odom --child-frame-id base_link
start_maps() {
run map_server $(exe nav2_map_server map_server) --ros-args --params-file "$P"
run filter_mask_server $(exe nav2_map_server map_server) --ros-args -r __node:=filter_mask_server --params-file "$P"
run costmap_filter_info_server $(exe nav2_map_server costmap_filter_info_server) --ros-args --params-file "$P"
run lm_maps $(exe nav2_lifecycle_manager lifecycle_manager) --ros-args -r __node:=lifecycle_manager_maps --params-file "$P"
}
# MAP_DELAY=초 : planner 를 먼저 configure 시키고 지도를 늦게 띄운다 (configure 시점 해상도 = param 값 재현)
[ -z "$MAP_DELAY" ] && start_maps
run static_planner $(exe nav2_planner planner_server) --ros-args -r __node:=static_planner_server -r __ns:=/static_nav -r map:=/map --params-file "$P"
run lm_static $(exe nav2_lifecycle_manager lifecycle_manager) --ros-args -r __node:=lifecycle_manager_static -r __ns:=/static_nav --params-file "$P"
run dyn_planner $(exe nav2_planner planner_server) --ros-args -r __ns:=/dyn -r map:=/map --params-file "$P"
run lm_dyn $(exe nav2_lifecycle_manager lifecycle_manager) --ros-args -r __node:=lifecycle_manager_dyn -r __ns:=/dyn --params-file "$P"
[ -n "$MAP_DELAY" ] && { sleep "$MAP_DELAY"; start_maps; }
echo "OUT=$OUT"
cat "$OUT/pids"
