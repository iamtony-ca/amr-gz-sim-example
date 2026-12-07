#!/bin/bash
# [10-10 W1-b] Nav2 lifecycle Pause→Resume 뒤 AgentLayer dynamic parameter callback 이 살아 있는지 시험.
#   bash w1b_lifecycle_test.sh <run_dir> <ROS_DOMAIN_ID> <delay_sec>
#   read-only guard (agent_layer.full_mask_publish 를 다른 값으로 set → 거절) 가 Pause 전·후 모두 거절되면 callback 이 살아 있다.
#   고치기 전 (amhs·pv_w5) 은 Resume 뒤 set 이 '성공' 으로 돌아온다 (callback 없음).
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
RUN_DIR=$1; DOMAIN=$2; DELAY=$3
LOG="$RUN_DIR/w1b_lifecycle.log"
source /opt/ros/jazzy/setup.bash; source ${WS}/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=${CYCLONEDDS_URI:-${AMHS}/assets/dds/cyclonedds_participant.xml} ROS_DOMAIN_ID=$DOMAIN
log() { echo "[$(date +%T.%3N)] $*" | tee -a "$LOG"; }
N=/global_costmap/global_costmap
sleep "$DELAY"
log "get: $(timeout 20 ros2 param get $N agent_layer.full_mask_publish 2>&1 | tail -1)"
log "set 전 (Pause 전): $(timeout 20 ros2 param set $N agent_layer.full_mask_publish true 2>&1 | tail -1)"
log "PAUSE: $(timeout 60 ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 1}' 2>&1 | tail -1)"
sleep 5
log "RESUME: $(timeout 120 ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 2}' 2>&1 | tail -1)"
sleep 10
log "set 후 (Resume 뒤): $(timeout 20 ros2 param set $N agent_layer.full_mask_publish true 2>&1 | tail -1)"
log "roi set (Resume 뒤): $(timeout 20 ros2 param set $N agent_layer.roi_range_m 4.2 2>&1 | tail -1)"
log "get 후: $(timeout 20 ros2 param get $N agent_layer.full_mask_publish 2>&1 | tail -1)"
log "끝"
