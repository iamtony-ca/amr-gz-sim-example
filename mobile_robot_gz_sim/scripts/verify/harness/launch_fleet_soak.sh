#!/bin/bash
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
cd ${WS}
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml
export ROS_DOMAIN_ID=43
exec sudo -E ip netns exec fleet python3 \
  ${SIM_V}/fake_fleet_server.py \
  --loops 0 --neighbors --extra-neighbors 6 --neighbor-hz 10 --on-abort retry \
  --control-file "${SIM_SOAK_CTL:-/tmp/soak_ctl.json}"
