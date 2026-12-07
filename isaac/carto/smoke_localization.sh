#!/bin/bash
# [isaac_fleet_ws carto] Nav2 없이 cartographer pure localization 만 빠르게 확인: Isaac 1대 + RSP + mobile_robot_gz_sim isaac_cartographer_localization.launch.py ([g2 11-18] 패키지 launch, 예전 WS/harness/launch 사본)
# (init pose = 스폰) + truth_route_driver (경로 short) + loc_logger.
#   bash smoke_localization.sh <태그> [스폰 MID:X:Y:YAWdeg] [도메인 192 ([g2 11-18] 도구 구역, 예전 173)] [경로 short|grid34_all] [pbstream (기본 maps/net_grid34_carto)]
#   스캔 stamp 보정은 ISF_CARTO_SCAN_RESTAMP (기본 1).
TAG=${1:?태그}; SPAWN=${2:-1:-15.5:0.4:180}; DOM=${3:-192}; ROUTE=${4:-short}; PB=${5:-}
WS=${MY_WS_DIR:-$(cd "$(dirname "$0")/.." && pwd)}; D=${SIM_RUNS:?SIM_RUNS 를 준다 ([S4 11-18] 출력은 SIM_RUNS/tools/carto/smoke_<태그>)}/tools/carto/smoke_$TAG; mkdir -p "$D" || exit 2
PIDS=(); stop_all () { for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null; done; for _ in $(seq 1 30); do a=0; for p in "${PIDS[@]}"; do kill -0 $p 2>/dev/null && a=1; done; [ $a = 0 ] && break; sleep 1; done; for p in "${PIDS[@]}"; do kill -9 -- -$p 2>/dev/null; done; PIDS=(); }
trap stop_all EXIT
CYCLONEDDS_URI_FIELD=$WS/src/amhs/assets/dds/cyclonedds_participant.xml setsid "$WS/isaac/run_fleet.sh" --robot "$SPAWN:$DOM" < /dev/null > "$D/world.log" 2>&1 &
PIDS+=($!)
until grep -q '^\[fleet\] RTF' "$D/world.log"; do kill -0 ${PIDS[0]} || exit 6; sleep 2; done
source "$WS/env.sh" >/dev/null 2>&1; export ROS_DOMAIN_ID=$DOM
IFS=: read MID X Y YAW <<< "$SPAWN"
YR=$(python3 -c "import math; print(math.radians($YAW))")
PKG=$(ros2 pkg prefix mobile_robot_gz_sim)/share/mobile_robot_gz_sim
xacro $PKG/urdf/mobile_robot_gz.urdf.xacro gz_prefix:=/r1 lidar_noise:=0.01 lidar_res:=0.01 > "$D/robot.urdf"
python3 -c "import yaml,sys; yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {'use_sim_time': True, 'robot_description': open(sys.argv[1]).read()}}}, open(sys.argv[2], 'w'))" "$D/robot.urdf" "$D/rsp.yaml"
setsid ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$D/rsp.yaml" < /dev/null > "$D/rsp.log" 2>&1 &
PIDS+=($!)
setsid ros2 launch mobile_robot_gz_sim isaac_cartographer_localization.launch.py init_x:=$X init_y:=$Y init_yaw:=$YR \
   map:=$PKG/maps/net_grid34.yaml ${PB:+load_state_filename:=$PB} < /dev/null > "$D/loc.log" 2>&1 &
PIDS+=($!)
sleep 15
setsid python3 "$WS/carto/loc_logger.py" --robot r$MID --out "$D/loc.jsonl" --hz 5 < /dev/null > "$D/loc_logger.log" 2>&1 &
PIDS+=($!)
sleep 10
python3 "$WS/carto/truth_route_driver.py" --robot r$MID --route "$ROUTE" --speed 0.5 > "$D/driver.log" 2>&1
sleep 3
python3 "$WS/carto/loc_logger.py" --summary "$D/loc.jsonl" | tee "$D/summary.json"
