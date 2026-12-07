#!/usr/bin/env bash
# 변형 planner 하네스 (ROS_DOMAIN_ID 93 기본). cwd/출력은 HARNESS_OUT_ROOT (v2_ws 밖에 둘 것: stopall.sh 회피)
#   run_variants.sh <map.yaml> <mask.yaml> <static|dyn> [domain]
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
set -e
MAP=$1; MASK=$2; CM=$3; DOM=${4:-93}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${HARNESS_OUT_ROOT:-$HERE}/var_$(basename "$MAP" .yaml)_${CM}_d$DOM
mkdir -p "$OUT"; cd "$OUT"
set +u
source /opt/ros/jazzy/setup.bash
source ${WS}/install/setup.bash
export ROS_DOMAIN_ID=$DOM RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml
VARS=$(python3 "$HERE/gen_variants.py" "$MAP" "$MASK" "$OUT/params.yaml" "$CM")
P=$OUT/params.yaml
: > "$OUT/pids"
exe() { local pfx; pfx=$(ros2 pkg prefix "$1"); echo "$pfx/lib/$1/$2"; }
run() { local name=$1; shift; nice -n 10 "$@" > "$OUT/$name.log" 2>&1 & echo $! >> "$OUT/pids"; }
run tf_map_odom $(exe tf2_ros static_transform_publisher) --frame-id map --child-frame-id odom
run tf_odom_base $(exe tf2_ros static_transform_publisher) --x -10.5 --y 0.0 --frame-id odom --child-frame-id base_link
run map_server $(exe nav2_map_server map_server) --ros-args --params-file "$P"
run filter_mask_server $(exe nav2_map_server map_server) --ros-args -r __node:=filter_mask_server --params-file "$P"
run costmap_filter_info_server $(exe nav2_map_server costmap_filter_info_server) --ros-args --params-file "$P"
run lm_maps $(exe nav2_lifecycle_manager lifecycle_manager) --ros-args -r __node:=lifecycle_manager_maps --params-file "$P"
for v in $VARS; do
  run ps_$v $(exe nav2_planner planner_server) --ros-args -r __ns:=/$v --params-file "$P"
  run lm_$v $(exe nav2_lifecycle_manager lifecycle_manager) --ros-args -r __node:=lifecycle_manager_v -r __ns:=/$v --params-file "$P"
done
echo "OUT=$OUT VARS=$VARS"
