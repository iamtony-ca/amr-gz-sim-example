#!/bin/bash
# Start the Isaac fleet simulator (inside isaac-sim-620, as isaac-sim). All args go to run_fleet.py.
#   ./run_fleet.sh --robot 1:-15.5:0.4:180 --domain-base 150 [--duration 60] [--stats-out x.json]
# Isaac uses its bundled jazzy libs (python.sh -> setup_ros_env.sh); drop any sourced system ROS env first so
# the bundled rmw_cyclonedds_cpp/libddsc 0.10.5 is the one loaded (same version as the field stack).
HERE=$(cd "$(dirname "$0")" && pwd)
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
export LD_LIBRARY_PATH=
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${CYCLONEDDS_URI_FIELD:-${AMHS_DIR:-$HERE/../src/amhs}/assets/dds/cyclonedds_participant.xml}   # [S4h-c] 하네스는 늘 CYCLONEDDS_URI_FIELD 를 준다
# every per-robot graph sets its own domain (useDomainIDEnvVar=False); keep any default participant off 0-99
export ROS_DOMAIN_ID=${ISAAC_FLEET_DEFAULT_DOMAIN:-199}
cd "$HERE"
# RTX lidar (--lidar rtx): render products + writers open many files; the probe died with "Too many open files" at the
# default soft limit 1024 (probe/README.md (c)). Raise the soft limit of THIS process only (up to the hard limit, max
# 65536). Not touched for the PhysX lidar (legacy runs unchanged).
case " $* " in
  *" --lidar rtx "*|*" --lidar=rtx "*)
    _h=$(ulimit -Hn); _s=65536
    [ "$_h" != unlimited ] && [ "$_h" -lt "$_s" ] && _s=$_h
    ulimit -Sn "$_s" && echo "[run_fleet.sh] --lidar rtx: ulimit -Sn $_s (hard $_h)";;
esac
exec /isaac-sim/python.sh "$HERE/run_fleet.py" "$@"
