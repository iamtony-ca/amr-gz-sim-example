#!/bin/bash
# CPU ablation of run_fleet.py (no ROS subscribers). inside isaac-sim-620 as isaac-sim:
#   tools/ablate.sh N [DUR]   -> $SIM_RUNS/tools/ablate/ablate_n<N>_<variant>.json + summary line per variant
N=${1:-1}; DUR=${2:-40}
: "${SIM_RUNS:?SIM_RUNS 를 준다 (판 결과 폴더, 예: /isaac-sim/volume/work/sim_ws/results/runs). [S4 11-18] 도구 출력은 SIM_RUNS/tools/<도구> 아래}"
HERE=$(cd "$(dirname "$0")/.." && pwd); L=$SIM_RUNS/tools/ablate; mkdir -p "$L"
POSES=(1:-15.5:0.4:180 2:-14.4:4.4:180 3:-18.4:-3.4:-90 4:-13.4:-1.4:-90 5:-13.4:1.55:-90)
RARGS=(); for ((i=0;i<N;i++)); do RARGS+=(--robot "${POSES[$i]}"); done
declare -A V=( [full]="" [noimu]="--imu-hz 0" [nopose]="--no-model-pose" [nolidar]="--no-lidar" [nojs]="--no-joint-states"
               [min]="--imu-hz 0 --no-model-pose --no-lidar --no-joint-states" )
for v in ${VARIANTS:-full noimu nopose nojs nolidar min}; do
  "$HERE/run_fleet.sh" "${RARGS[@]}" ${V[$v]} --duration "$DUR" --stats-out "$L/ablate_n${N}_$v.json" > "$L/ablate_n${N}_$v.log" 2>&1
  echo "$v: $(grep '\[fleet\] RESULT' "$L/ablate_n${N}_$v.log" | cut -c1-400)"
done
