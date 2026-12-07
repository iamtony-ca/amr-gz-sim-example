#!/bin/bash
# Legacy/PhysX regression of run_fleet.py edits (inside isaac-sim-620): dump the stage with an OLD copy of run_fleet.py
# and with the current one, same args (gz default 1 robot; cad default 2 robots), domain 160, then tools/stage_diff.py.
#   BEFORE=_run_fleet_old.py tools/rtx_regress.sh     (copy the old run_fleet.py into isaac/ first: paths are relative
#   to the script dir; delete it afterwards). Outputs $SIM_RUNS/tools/rtx_regress/{gz,cad}_{before,after}.*
cd "$(dirname "$0")/.." || exit 2   # [S4h-c] isaac/ (예전 isaac_fleet_ws/isaac 고정)
: "${SIM_RUNS:?SIM_RUNS 를 준다 (판 결과 폴더, 예: /isaac-sim/volume/work/sim_ws/results/runs). [S4 11-18] 도구 출력은 SIM_RUNS/tools/<도구> 아래}"
R=$SIM_RUNS/tools/rtx_regress; mkdir -p "$R"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=199
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION; export LD_LIBRARY_PATH=
export CYCLONEDDS_URI=${AMHS_DIR:-$PWD/../src/amhs}/assets/dds/cyclonedds_participant.xml
for v in before after; do
  P=run_fleet.py; [ $v = before ] && P=${BEFORE:?BEFORE=<old run_fleet copy in isaac/>}
  /isaac-sim/python.sh $P --robot 1:-15.5:0.4:180 --domain-base 160 --duration 8 --dump-stage $R/gz_$v.usda --stats-out $R/gz_$v.json > $R/gz_$v.log 2>&1
  /isaac-sim/python.sh $P --robot-model cad --robot 1:-15.5:0.4:180 --robot 2:-14.4:4.4:180 --domain-base 160 --duration 8 --dump-stage $R/cad_$v.usda --stats-out $R/cad_$v.json > $R/cad_$v.log 2>&1
done
source tools/pxr_env.sh
echo "== gz";  $PXR_PY tools/stage_diff.py $R/gz_before.usda $R/gz_after.usda | tail -3
echo "== cad"; $PXR_PY tools/stage_diff.py $R/cad_before.usda $R/cad_after.usda | tail -3
