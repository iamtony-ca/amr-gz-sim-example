#!/bin/bash
# sim 관련 프로세스를 모두 정리한다.
#
# `ros2 launch` 를 Ctrl-C 없이 죽이면 gz sim / nav2 노드들이 그대로 남는다.
# 남은 스택이 다음 실행과 같은 ROS_DOMAIN_ID 를 쓰면 AMCL·map_server·/clock 이
# 두 벌씩 돌면서 "Failed to change state for node: controller_server" 나
# "Detected jump back in time" 같은 증상으로 이어진다. 새로 띄우기 전에 한 번 돌리면 된다.
#
# 주의: 스크립트 경로 자체에 "mobile_robot_gz_sim" 이 들어있어서, 단순히 pgrep -f 로
# 잡으면 자기 자신과 자신을 부른 스크립트까지 죽인다. 아래에서 조상 PID 를 제외한다.

PATTERNS=(
  "gz sim" "gz_tools_vendor" "cartographer_node"
  "nav2_amcl" "nav2_map_server" "nav2_controller" "nav2_planner" "nav2_bt_navigator"
  "nav2_lifecycle_manager" "nav2_behaviors" "nav2_smoother" "nav2_velocity_smoother"
  "nav2_waypoint_follower" "nav2_collision_monitor"
  "ros_gz_bridge" "parameter_bridge" "three_scan_merger" "robot_state_publisher"
  "ros2 launch mobile_robot_gz_sim" "drive_waypoints.py"
  # field_stack.launch.py 가 띄우는 현장 노드들. respawn=True 라 launch 를 죽여도
  # 남아있는 경우가 있고, 남으면 다음 실행에서 /robot_status 같은 토픽을 이중으로
  # 발행해 테스트가 엉킨다.
  "navigation_manager_node" "robot_status_manager_node" "velocity_modifier_node"
  "nav_safety_manager_node" "roi_range_manager_node" "fleet_decision_node"
  "path_validator_node" "safety_plc_sim.py"
  # 예전 다중 터미널 스크립트는 노드를 `ros2 launch <pkg> ...` 래퍼로 띄운다. 래퍼만 죽이면
  # respawn=True 인 자식이 고아로 남아 계속 살아나므로 래퍼와 자식을 모두 지운다.
  "ros2 launch robot_status_manager" "ros2 launch multi_agent_behavior"
  "ros2 launch replan_monitor" "ros2 launch velocity_modifier"
  "ros2 launch three_scan_merger_ros2"
  "lib/robot_status_manager/robot_status_manager_node"
  "lib/multi_agent_behavior/fleet_decision_node"
  # 현장 tests/ helper 들
  "tests/navigation_manager/" "tests/param_manager/"
  # 고아가 된 service call 은 서비스가 뜰 때까지 기다리다가, 다음 실행에서
  # 새로 뜬 cartographer 에 곧바로 /finish_trajectory 를 날려버린다.
  "ros2 service call"
)

# 자기 자신과 모든 조상 PID 는 건드리지 않는다.
EXCLUDE=" $$ "
_p=$PPID
while [ -n "$_p" ] && [ "$_p" != "0" ] && [ "$_p" != "1" ]; do
    EXCLUDE="$EXCLUDE $_p "
    _p=$(awk '{print $4}' "/proc/$_p/stat" 2>/dev/null)
done

sweep() {
    local sig=$1 count=0
    for pat in "${PATTERNS[@]}"; do
        for pid in $(pgrep -f -- "$pat" 2>/dev/null); do
            case "$EXCLUDE" in *" $pid "*) continue ;; esac
            kill "-$sig" "$pid" 2>/dev/null && count=$((count + 1))
        done
    done
    echo "$count"
}

echo "SIGINT  로 정리: $(sweep INT) 개"
sleep 4
echo "SIGKILL 로 정리: $(sweep KILL) 개"
sleep 2
echo "남은 프로세스: $(sweep 0) 개"
