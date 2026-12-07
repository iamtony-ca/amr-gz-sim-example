#!/bin/bash
# --box-dir / --pose-log side channels (inside isaac-sim-620 as isaac-sim): r1 at the baseline spawn facing -x,
# relay-style box_req add at map (-16.6, 0.4) size 0.7, then remove; prints f_scan/b_scan min range each step.
: "${SIM_RUNS:?SIM_RUNS 를 준다 (판 결과 폴더, 예: /isaac-sim/volume/work/sim_ws/results/runs). [S4 11-18] 도구 출력은 SIM_RUNS/tools/<도구> 아래}"
HERE=$(cd "$(dirname "$0")/.." && pwd); D=$SIM_RUNS/tools/box_test; rm -rf "$D"; mkdir -p "$D"
"$HERE/run_fleet.sh" --robot 1:-15.5:0.4:180 --duration 60 --box-dir "$D" --pose-log "$D/poses.log" > "$D/fleet.log" 2>&1 &
FP=$!
until grep -q '\[fleet\] RTF' "$D/fleet.log"; do sleep 1; kill -0 $FP || exit 1; done
set +u; source "$HERE/tools/ros_env.sh"; export ROS_DOMAIN_ID=150
# [정리 11-18] 쓰지 않던 ISF_PROBE_DIR 줄 삭제 ($P 사용 0, 없으면 멈췄다)
scan() { for t in f_scan b_scan; do python3 $HERE/tools/scan_dump.py /$t $D/$1_$t.json; done; }
cmp() { for t in f_scan b_scan; do echo -n "$t $1->$2: "; python3 $HERE/tools/scan_dump.py --diff $D/$1_$t.json $D/$2_$t.json; done; }
scan before
echo '{"op": "add", "name": "B1", "x": -16.6, "y": 0.4, "size": 0.7}' > "$D/box_req_1_add.json"
until [ -f "$D/box_req_1_add.json.done" ]; do sleep 0.2; done; echo "add -> $(cat $D/box_req_1_add.json.done)"; sleep 1
scan box; cmp before box
echo '{"op": "remove", "name": "B1"}' > "$D/box_req_2_rm.json"
until [ -f "$D/box_req_2_rm.json.done" ]; do sleep 0.2; done; echo "remove -> $(cat $D/box_req_2_rm.json.done)"; sleep 1
scan removed; cmp before removed
kill -INT $FP; wait $FP
echo "poses.log lines: $(wc -l < $D/poses.log); head: $(head -2 $D/poses.log | tr '\n' '|')"
