#!/bin/bash
# [S5b 11-18] 뒤쪽 점 버림·odom 2D 기록기 붙이기 (컨테이너 isaac-sim). run_scale.sh REAR_PROBE=1 이 붙인다 (validate_helper.sh 틀).
#   bash rear_probe.sh <NAME> <N> <isaac|gz>
#   판 폴더 = SW/results/{runs|gz_runs}/<NAME>/n<N>. robots.json 을 기다려 첫 로봇 (r1) 의 도메인에서 measure/validate/rear_rec.py 를 띄운다
#   ('r1 스택 기동' 뒤). 판이 끝나면 (run_plan.log '전체 완료' 또는 run_plan pid 끝) SIGINT → 마지막 청크 → rear_stats.py.
#   출력은 판 폴더가 아니라 드라이버 폴더: SW/results/scale/<NAME>/rear_r1/ (npz 청크), rear_stats.json, rear_probe.log.
#   판 표식 (ISF_RUN·SIM_RUN) 을 물려받지 않는다 (stop_multi 대상 아님). 띄운 PID 만 끈다.
#   기록기 구독이 CPU 를 바꾸므로 이 probe 를 붙인 판은 지표용이다 (CPU 판정은 붙이지 않은 판으로, S5B_DESIGN.md 4.2절).
NAME=${1:?NAME}; N=${2:?N}; BK=${3:?isaac|gz}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); MV=$(cd "$HERE/../validate" && pwd)
case "$HERE" in */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};; */sim_ws/*) _W=${HERE%%/sim_ws/*};; *) _W=;; esac
WS=${CSW:-${SIM_SW:-${SIM_WORK:-$_W}/sim_ws}}
[ -f "$WS/env.sh" ] || { echo "[rear_probe] SW 를 못 찾는다 ($WS). CSW 를 준다"; exit 2; }
for t in rear_rec.py rear_stats.py; do [ -f "$MV/$t" ] || { echo "[rear_probe] 도구 없음: $MV/$t"; exit 2; }; done
unset ISF_RUN SIM_RUN
source "$WS/env.sh" >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
case "$BK" in isaac) RR=runs;; gz) RR=gz_runs;; *) echo "백엔드 isaac|gz"; exit 2;; esac
D=$WS/results/$RR/$NAME/n$N
SC=$WS/results/scale/$NAME
OUT=$SC/rear_r1
LOG=$SC/rear_probe.log
mkdir -p "$SC"
log() { echo "[$(date +%T)] $*" >> "$LOG"; }
[ -e "$OUT" ] && { log "이미 있다: $OUT → 끝"; exit 2; }
log "start NAME=$NAME N=$N backend=$BK D=$D tools=$MV"
T0=$(date +%s)
until [ -f "$D/robots.json" ]; do
  sleep 3
  [ -f "$SC/PRECHECK_FAILED" ] && { log "PRECHECK_FAILED → 끝"; exit 0; }
  [ $(( $(date +%s) - T0 )) -gt 3000 ] && { log "robots.json 시간 초과"; exit 1; }
done
RPID=$(cat "$SC/run_plan.pid" 2>/dev/null)
read -r RNAME RDOM < <(python3 -c "import json,sys; r=json.load(open(sys.argv[1]))['robots'][0]; print(r['name'], r['domain'])" "$D/robots.json")
log "robots.json 있음, run_plan pid $RPID, 로봇 $RNAME 도메인 $RDOM"
until grep -q "$RNAME 스택 기동" "$D/launch.log" 2>/dev/null || ! kill -0 "$RPID" 2>/dev/null; do sleep 2; done
mkdir -p "$OUT"
ROS_DOMAIN_ID=$RDOM python3 "$MV/rear_rec.py" --robot "$RNAME" --out "$OUT" < /dev/null > "$SC/rear_rec.log" 2>&1 &
PID=$!
echo "$PID" > "$SC/rear_probe.pid"
log "rear_rec pid $PID (도메인 $RDOM)"
while kill -0 "$RPID" 2>/dev/null && ! grep -q '전체 완료' "$SC/run_plan.log" 2>/dev/null; do
  sleep 5
  kill -0 "$PID" 2>/dev/null || { log "rear_rec 가 먼저 끝났다 (rc 모름) — $SC/rear_rec.log"; break; }
done
log "run_plan 끝 → rear_rec 종료"
kill -INT "$PID" 2>/dev/null
for i in $(seq 1 15); do kill -0 "$PID" 2>/dev/null || break; sleep 1; done
kill -0 "$PID" 2>/dev/null && { log "SIGINT 뒤 15 s 살아 있음 → kill -9"; kill -9 "$PID" 2>/dev/null; }
log "청크 $(ls "$OUT"/rear_*.npz 2>/dev/null | wc -l) 개"
python3 -I "$MV/rear_stats.py" "$OUT" --json "$SC/rear_stats.json" > /dev/null 2> "$SC/rear_stats.err"; log "rear_stats rc $?"
log "끝 ($SC/rear_stats.json)"
