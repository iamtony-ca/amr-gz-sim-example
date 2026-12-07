source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
source /opt/ros/jazzy/setup.bash
source ${WS}/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://${AMHS}/assets/dds/cyclonedds_participant.xml
export ROS_DOMAIN_ID=88
