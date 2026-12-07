#!/bin/bash
# [S5 d3 11-18, 정리 11-18: isaac/measure/run 으로, 옛 IFW measure/layout/s5g/validate_helper_s5g.sh] 백엔드 판 기록기 (컨테이너 isaac-sim).
#   run_scale.sh VALIDATE=1 이 붙인다. SW = CSW env, 없으면 이 파일 위치 (SW/measure/run → SW).
#   bash validate_helper.sh <NAME> <N> <isaac|gz>
#   판 폴더 = SW/results/{runs|gz_runs}/<NAME>/n<N>. 기록 도구는 SW 배포본 (SW/carto/node_cpu.py, SW/carto/loc_logger.py — d3-4 참값 고르기).
#   붙이는 것: node_cpu.py (ISF_RUN 판 프로세스별 CPU), loc_logger.py (로봇마다 /tracked_pose 대 참값 /model/<r>/pose).
#   릴레이 뒤 ~60 s 에 loc_<r>.jsonl 줄 수를 적는다 (0 이면 LOC_EMPTY — 판은 두고 도구 FAIL 로 적는다, 설계 5.2 R5).
#   끝나면 <판>/validate_extra.json (loc 요약 + node_cpu 요약). 띄운 PID 만 끈다. 판 표식 (ISF_RUN) 을 물려받지 않는다.
NAME=${1:?NAME}; N=${2:?N}; BK=${3:?isaac|gz}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "$HERE" in */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};; */sim_ws/*) _W=${HERE%%/sim_ws/*};; *) _W=;; esac
WS=${CSW:-${SIM_SW:-${SIM_WORK:-$_W}/sim_ws}}
[ -f "$WS/env.sh" ] || { echo "[validate_helper] SW 를 못 찾는다 ($WS). CSW 를 준다"; exit 2; }
export NODE_CPU_SKIP=${NODE_CPU_SKIP:-300}
unset ISF_RUN SIM_RUN
source "$WS/env.sh" >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
case "$BK" in isaac) RR=runs;; gz) RR=gz_runs;; *) echo "백엔드 isaac|gz"; exit 2;; esac
D=$WS/results/$RR/$NAME/n$N
SC=$WS/results/scale/$NAME
LOG=$SC/validate_helper.log
mkdir -p "$SC"
log() { echo "[$(date +%T)] $*" >> "$LOG"; }
log "start NAME=$NAME N=$N backend=$BK D=$D"
T0=$(date +%s)
until [ -f "$D/robots.json" ]; do
  sleep 3
  [ -f "$SC/PRECHECK_FAILED" ] && { log "PRECHECK_FAILED → 끝"; exit 0; }
  [ $(( $(date +%s) - T0 )) -gt 3000 ] && { log "robots.json 시간 초과"; exit 1; }
done
RPID=$(cat "$SC/run_plan.pid" 2>/dev/null)
log "robots.json 있음, run_plan pid $RPID"
python3 "$WS/carto/node_cpu.py" --run "$D" --out "$D/node_cpu.jsonl" --period 10 < /dev/null > /dev/null 2>&1 &
PIDS=($!)
until grep -q 'r1 스택 기동' "$D/launch.log" 2>/dev/null || ! kill -0 "$RPID" 2>/dev/null; do sleep 2; done
NAMES=()
while read -r name dom; do
  ROS_DOMAIN_ID=$dom python3 "$WS/carto/loc_logger.py" --robot "$name" --out "$D/loc_$name.jsonl" --hz 2 < /dev/null > "$D/loc_$name.log" 2>&1 &
  PIDS+=($!); NAMES+=("$name")
done < <(python3 -c "import json; [print(r['name'], r['domain']) for r in json.load(open('$D/robots.json'))['robots']]")
echo "${PIDS[*]}" > "$SC/validate_helper.pids"
log "기록기 ${PIDS[*]} (loc_logger·node_cpu = $WS/carto)"
CHK=0; TR=0
while kill -0 "$RPID" 2>/dev/null && ! grep -q '전체 완료' "$SC/run_plan.log" 2>/dev/null; do
  sleep 5
  [ $TR = 0 ] && [ -f "$D/relay.log" ] && TR=$(date +%s)
  if [ $CHK = 0 ] && [ $TR != 0 ] && [ $(( $(date +%s) - TR )) -ge 60 ]; then
    CHK=1
    for n in "${NAMES[@]}"; do
      c=$(grep -c . "$D/loc_$n.jsonl" 2>/dev/null || echo 0)
      log "릴레이 뒤 60 s: loc_$n.jsonl $c 줄"; [ "$c" = 0 ] && echo "$n" >> "$SC/LOC_EMPTY"
    done
  fi
done
log "run_plan 끝 → 기록기 종료"
kill -INT "${PIDS[@]}" 2>/dev/null; sleep 5; kill -9 "${PIDS[@]}" 2>/dev/null
python3 - "$D" "$WS" <<'PY'
import json, os, subprocess, sys
D, WS = sys.argv[1], sys.argv[2]
out = {'run': D, 'tools': f'{WS}/carto'}
for f in sorted(os.listdir(D)):
    if f.startswith('loc_') and f.endswith('.jsonl'):
        r = subprocess.run(['python3', f'{WS}/carto/loc_logger.py', '--summary', f'{D}/{f}', '--skip-sec', '30'], capture_output=True, text=True)
        out[f[:-6]] = json.loads(r.stdout) if r.stdout.strip() else r.stderr[-300:]
r = subprocess.run(['python3', f'{WS}/carto/node_cpu.py', '--summary', f'{D}/node_cpu.jsonl', '--skip-sec', os.environ.get('NODE_CPU_SKIP', '300')], capture_output=True, text=True)
out['node_cpu'] = json.loads(r.stdout) if r.stdout.strip() else r.stderr[-300:]
json.dump(out, open(f'{D}/validate_extra.json', 'w'), indent=1)
PY
log "끝 ($D/validate_extra.json)"
