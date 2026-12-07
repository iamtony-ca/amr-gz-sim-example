#!/bin/bash
# B-6 / B-7 전용 관제. 배회하는 이웃 없이 **막는 이웃 한 대만** 발행한다.
#   HOLD  = "mid:x:y:status"  (status 는 AgentStatus.phase, 3=MOVING)
#   LOOPS = 주행 바퀴 수 (0=무한)
# 이웃 주기는 현장과 같은 5Hz. 10Hz 로 올리면 소켓이 흘려서 측정이 오염된다.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
cd ${WS}
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml
export ROS_DOMAIN_ID=43
V=${SIM_V}
ARGS="--loops ${LOOPS:-1} --on-abort retry"
if [ -n "$HOLD" ]; then
  ARGS="$ARGS --neighbors --no-default-neighbors --neighbor-hz 5 --hold $HOLD"
fi
exec sudo -E ip netns exec fleet python3 $V/fake_fleet_server.py $ARGS
