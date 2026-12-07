# source inside isaac-sim-620: system ROS 2 jazzy CLI/rclpy on cyclonedds (extracted debs), field DDS xml.
# Does not source the workspace install (use ../env.sh for the field stack). Set ROS_DOMAIN_ID yourself (150+).
source /opt/ros/jazzy/setup.bash
_W=${MY_WS_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}   # [S4h-c] WS (예전 isaac_fleet_ws 고정)
_CP=$_W/opt/cyclone_prefix/opt/ros/jazzy
export AMENT_PREFIX_PATH=$_CP:$AMENT_PREFIX_PATH
export LD_LIBRARY_PATH=$_CP/lib:$_CP/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH
unset _CP
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${AMHS_DIR:-$_W/src/amhs}/assets/dds/cyclonedds_participant.xml
unset _W
if [ -z "$ROS_DOMAIN_ID" ] || [ "$ROS_DOMAIN_ID" -lt 150 ]; then export ROS_DOMAIN_ID=150; fi  # container default is 0
