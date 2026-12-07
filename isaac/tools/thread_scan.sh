#!/bin/bash
# CPU vs SimulationApp limit_cpu_threads and robot count (no subscribers). inside isaac-sim-620 as isaac-sim:
#   NS="1 5 10 20" TS="2 4 8 16" tools/thread_scan.sh [DUR]
DUR=${1:-40}
: "${SIM_RUNS:?SIM_RUNS 를 준다 (판 결과 폴더, 예: /isaac-sim/volume/work/sim_ws/results/runs). [S4 11-18] 도구 출력은 SIM_RUNS/tools/<도구> 아래}"
HERE=$(cd "$(dirname "$0")/.." && pwd); L=$SIM_RUNS/tools/thread_scan; mkdir -p "$L"
for n in ${NS:-1 10 20}; do
  # parked grid in the grid34 corridors: rows y = -4.4, -0.4, 0.4, 4.4; x = -16.5 .. -6.0 step 1.5 (max 32 robots)
  RARGS=($(python3 "$HERE/tools/grid_poses.py" "$n"))
  for t in ${TS:-4 8 16}; do
    "$HERE/run_fleet.sh" "${RARGS[@]}" --threads "$t" --duration "$DUR" --stats-out "$L/tscan_n${n}_t$t.json" > "$L/tscan_n${n}_t$t.log" 2>&1
    echo "n=$n threads=$t: $(grep '\[fleet\] RESULT' "$L/tscan_n${n}_t$t.log" | grep -o '"rtf".*')"
  done
done
