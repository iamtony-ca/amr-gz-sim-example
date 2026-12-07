#!/bin/bash
# [isaac_fleet_ws carto] grid34 cartographer 지도 (pbstream) 만들기 — isaac-sim-620 안에서 isaac-sim 사용자로:
#   bash /isaac-sim/volume/work/sim_ws/carto/make_grid34_pbstream.sh [태그] [경로=grid34_all]   ([정리 11-18] SW 배포본. 예전 isaac_fleet_ws/carto)
# 순서 (gz 하네스 scripts/make_depot_carto_map.sh 를 Isaac·grid34 에 맞게):
#   1. Isaac 1대 (레거시 gz-URDF 로봇, 스캔 A 기본값) 스폰 (-15.5, 0.0, 180°), 도메인 191 ([g2 11-18] 도구 구역 190–199, 예전 172)
#   2. carto/launch/carto_mapping_isaac.launch.py (RSP + cartographer mapping, gz 하네스와 같은 lua)
#   3. truth_route_driver.py 가 grid34 통로를 모두 돈다 (참값 주행, /tracked_pose 대 참값 짝 기록)
#   4. /finish_trajectory → /write_state → raw/grid34_raw.bag.pbstream
#   5. fit_frame.py → T (C→M), reframe_pbstream.sh → net_grid34_carto.bag.pbstream
#   6. pbstream_to_ros_map → render.{pgm,yaml}, compare_map.py → VALIDATION.json (+ overlay.png)
# 결과: $SIM_RUNS/tools/carto/map_<태그>/ ([S4 11-18], 예전 WS/carto/runs) . maps/ 로의 복사는 검증을 보고 손으로 (RECIPE.md).
# 정리: 이 스크립트가 띄운 프로세스 그룹 (setsid) 만 PID 로 종료한다.
set -o pipefail
TAG=${1:-$(date +%m%d_%H%M)}; ROUTE=${2:-grid34_all}
WS=${MY_WS_DIR:-$(cd "$(dirname "$0")/.." && pwd)}   # [S4h-c] 예전 isaac_fleet_ws 고정
: "${SIM_RUNS:?SIM_RUNS 를 준다 (판 결과 폴더, 예: /isaac-sim/volume/work/sim_ws/results/runs). [S4 11-18] 도구 출력은 SIM_RUNS/tools/<도구> 아래}"
D=$SIM_RUNS/tools/carto/map_$TAG
[ -e "$D" ] && { echo "이미 있다: $D"; exit 2; }
mkdir -p "$D/raw"
DOM=${CARTO_MAP_DOMAIN:-191}   # [g2 11-18] 도구 구역 (예전 172 = gz 구역)
SPAWN=${CARTO_MAP_SPAWN:-1:-15.5:0.0:180}
log () { echo "[$(date +%T)] $*" | tee -a "$D/make.log"; }
PIDS=()
stop_all () {
  for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null; done
  for _ in $(seq 1 30); do
    alive=0; for p in "${PIDS[@]}"; do kill -0 $p 2>/dev/null && alive=1; done
    [ $alive = 0 ] && break; sleep 1
  done
  for p in "${PIDS[@]}"; do kill -9 -- -$p 2>/dev/null; done
  PIDS=()
}
trap stop_all EXIT

log "판 $D  도메인 $DOM  스폰 $SPAWN  경로 $ROUTE"
CYCLONEDDS_URI_FIELD=$WS/src/amhs/assets/dds/cyclonedds_participant.xml setsid "$WS/isaac/run_fleet.sh" \
    --robot "$SPAWN:$DOM" --pose-jsonl "$D/poses_isaac.jsonl" --stats-out "$D/isaac_stats.json" < /dev/null > "$D/world.log" 2>&1 &
PIDS+=($!); echo $! > "$D/world.pid"
t0=$(date +%s)
until grep -q '^\[fleet\] RTF' "$D/world.log" 2>/dev/null; do
  kill -0 ${PIDS[0]} 2>/dev/null || { log "Isaac 이 죽었다"; tail -5 "$D/world.log"; exit 6; }
  [ $(( $(date +%s) - t0 )) -gt 300 ] && { log "Isaac 기동 300 s 초과"; exit 6; }
  sleep 2
done
log "Isaac 준비 ($(( $(date +%s) - t0 )) s): $(grep -m1 '^\[fleet\] RTF' "$D/world.log" | cut -c1-120)"

source "$WS/env.sh" >/dev/null 2>&1
export ROS_DOMAIN_ID=$DOM
setsid ros2 launch "$WS/carto/launch/carto_mapping_isaac.launch.py" < /dev/null > "$D/mapping.log" 2>&1 &
PIDS+=($!); echo $! > "$D/mapping.pid"
for i in $(seq 1 60); do ros2 service list 2>/dev/null | grep -qx /write_state && break; sleep 2; done
ros2 service list 2>/dev/null | grep -qx /write_state || { log "cartographer 기동 실패"; tail -20 "$D/mapping.log"; exit 7; }
sleep 5
ST=$(ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates "{}" 2>/dev/null | grep -o "trajectory_state=\[[0-9, ]*\]")
log "cartographer 준비, $ST"

log "주행 시작 ($ROUTE)"
python3 "$WS/carto/truth_route_driver.py" --robot r1 --route "$ROUTE" --pairs "$D/pairs.jsonl" > "$D/driver.log" 2>&1
RC=$?
log "주행 끝 rc=$RC: $(tail -1 "$D/driver.log")"
[ $RC = 0 ] || { log "주행 실패 — 중단"; exit 8; }
sleep 3
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" >> "$D/make.log" 2>&1
sleep 10
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    "{filename: '$D/raw/grid34_raw.bag.pbstream', include_unfinished_submaps: false}" >> "$D/make.log" 2>&1
sleep 2
test -s "$D/raw/grid34_raw.bag.pbstream" || { log "pbstream 생성 실패"; exit 9; }
log "raw pbstream $(sha256sum "$D/raw/grid34_raw.bag.pbstream" | cut -c1-16) $(stat -c %s "$D/raw/grid34_raw.bag.pbstream") B"
grep -E 'RTF' "$D/world.log" | tail -1 >> "$D/make.log"
stop_all
log "Isaac·cartographer 정리 끝"

python3 "$WS/carto/fit_frame.py" "$D/pairs.jsonl" --out "$D/T.json" | tee -a "$D/make.log"
read TX TY YAW < <(python3 -c "import json; t=json.load(open('$D/T.json')); print(t['tx'], t['ty'], t['yaw'])")
bash "$WS/carto/reframe_pbstream.sh" "$D/raw/grid34_raw.bag.pbstream" "$D/net_grid34_carto.bag.pbstream" "$TX" "$TY" "$YAW" 194 >> "$D/make.log" 2>&1 \
  || { log "재기준 실패"; exit 10; }
ros2 run cartographer_ros cartographer_pbstream_to_ros_map -pbstream_filename "$D/net_grid34_carto.bag.pbstream" \
    -map_filestem "$D/render" -resolution 0.05 >> "$D/make.log" 2>&1
ros2 run cartographer_ros cartographer_pbstream_to_ros_map -pbstream_filename "$D/raw/grid34_raw.bag.pbstream" \
    -map_filestem "$D/raw/render_raw" -resolution 0.05 >> "$D/make.log" 2>&1
sed -i "s|^image: .*/\([^/]*\.pgm\)$|image: \1|" "$D/render.yaml" "$D/raw/render_raw.yaml"
python3 "$WS/carto/compare_map.py" --ref "$WS/src/amr-gz-sim-example/mobile_robot_gz_sim/maps/net_grid34.yaml" \
    --test "$D/render.yaml" --out "$D/VALIDATION.json" --png "$D/overlay.png" > "$D/compare.log" 2>&1
python3 -c "import json; v=json.load(open('$D/VALIDATION.json')); print('as_is', {k: round(x, 4) for k, x in v['as_is'].items()}); print('T_corr', v['T_corr'])" | tee -a "$D/make.log"
log "끝: $D"
