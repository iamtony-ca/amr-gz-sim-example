#!/bin/bash
# [정리 11-18] 판 측정 드라이버 (호스트 tony). 옛 IFW measure/layout/s5g/run_scale_s5g.sh 의 일반판. 바뀐 것:
#   ⓔ 경로는 env·자기 위치: SIM_WORK (W), SW (호스트 sim_ws), CSW (컨테이너 sim_ws), SIM_SR (sync_src.sh 를 가진 SR).
#      기본은 이 파일 위치 (SW/measure/run 또는 SR/isaac/measure/run). 도구 (host_sampler·analyze_scale) 는 ../ (SW/measure).
#      validate_helper·merger_probe 는 SW 배포본 ($CSW/measure/run). 옛 작업 공간 경로를 부르지 않는다.
#   ⓕ probe 출력 = SW/results/scale/<판>/probe.txt (옛: IFW s5g/probe). 판 중 검사에 ifw_scan.sh (옛 작업 공간을 여는 프로세스 수, 0 이어야)
#   실행: bash ~/docker/isaac-sim-620/volume/work/sim_ws/measure/run/run_scale.sh <계획> <isaac|gz> [N]   (sync 한 배포본 = 스냅샷과 같은 판본)
#   [S9 T1] N = 셋째 인자 → 이름 _n<N>_ → 계획 첫 실행 줄의 --robot 개수. N 이 양의 정수가 아니거나 계획 개수와 다르면 rc 2.
#     RUN_SCALE_DRY=1: N 만 풀어 한 줄 (N=… src=arg|name|plan name=… plan=…) 찍고 rc 0 (폴더·docker·sync 안 건드림).
#     RUN_SCALE_DRY_OUT=<파일> 이면 timeline.json 쓰기 (같은 함수) 도 그 파일로 시험한다.
#   env: VALIDATE=1 (carto 기록기), MERGER_PROBE=1, REAR_PROBE=1 ([S5b] r1 뒤쪽 점·odom 2D 기록기 rear_probe.sh → <OUT>/rear_stats.json), IDLE_SEC·IDLE_MAX·IDLE_TRIES, FORCE=1 (유휴 미달 강행), SIM_CONTAINER (기본 isaac-sim-620)
# (s5g 머리) L/s5h/run_scale_s5h.sh 의 사본. 바뀐 것:
#   ⓐ check_run = SW 스냅샷의 mobile_robot_gz_sim/scripts/verify/harness/isaac/check_run.py (g2-2, 예전 SW/harness/check_run.py)
#   ⓑ 판 중 SW/harness argv 가 1 개라도 있으면 FAIL_SW_HARNESS 파일 + 끝에 FAIL 줄 (예전은 세기만). restamp 프로세스 경로도 적는다
#   ⓒ VALIDATE=1 → s5g/validate_helper_s5g.sh <계획> <N> <백엔드> (gz 판도: 판 폴더 gz_runs, SW/carto/loc_logger.py)
#   ⓓ 기록은 s5g/ 아래 (probe 는 MERGER_PROBE=1 일 때 s5h/merger_probe.sh → s5g/probe/<계획>.txt)
# (s5h 머리) L/s5/run_scale_s5.sh 의 사본 + MERGER_PROBE=1.
# (원본 머리) 공통 하네스 판 드라이버 (호스트 tony). run_scale_sr.sh 의 S5 판 (설계 S4REST_S5_DESIGN.md 5장 끝).
#   bash run_scale_s5.sh <계획 이름> <isaac|gz> [N]      (계획은 SR 공통 하네스 plans 에 commit·sync 된 것)
# run_scale_sr.sh 와 다른 점:
#   ① 입구 = SW 스냅샷의 공통 하네스 $CSW/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/multi (IFW·SW/harness 하네스 경로는 거부)
#   ② 백엔드: isaac = env 없이 (run_plan 이 env.sh), gz = R4 와 같이 env.sh 뒤 SIM_BACKEND=gz (SIM_RUNS 는 하네스 기본 gz_runs)
#   ③ 판 앞: ISF_RUN 표식 0, 620 실험·gz 프로세스 0, 620 전체 프로세스 목록 저장 → 판 뒤 그 프로세스가 모두 살아 있는지 (정리가 남의 것을 안 잡았나)
#   ④ 판 전후 sync_src.sh --verify, SYNC_INFO 줄, gz 도 host_sampler (cg_isaac-sim-620)
#   ⑤ 판 뒤: isaac = check_run.py (SW/harness) + analyze_scale.py, gz = analyze_run.sh + pf_gate.py (R4 와 같은 판정)
NAME=${1:?계획 이름}; BK=${2:?isaac|gz}; N_ARG=${3:-}   # [S9 T1] 옛: N=${3:-이름 _n<N>_} (gz long10h_* 는 비어 timeline.json 이 깨졌다)
case "$BK" in isaac|gz) ;; *) echo "백엔드 isaac|gz"; exit 2;; esac
IDLE_SEC=${IDLE_SEC:-60}; IDLE_MAX=${IDLE_MAX:-5}; IDLE_TRIES=${IDLE_TRIES:-4}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); M=$(cd "$HERE/.." && pwd)   # SW/measure (배포본) 또는 SR/isaac/measure
case "$HERE" in */v2_ws/src/*) _W=${HERE%%/v2_ws/src/*};; */sim_ws/*) _W=${HERE%%/sim_ws/*};; *) _W=;; esac
W=${SIM_WORK:-$_W}; [ -n "$W" ] || { echo "SIM_WORK 를 준다"; exit 2; }
SWH=${SW:-${SWH:-$W/sim_ws}}
case "$SWH" in */volume/*) _CSW=/isaac-sim/volume/${SWH#*/volume/};; *) _CSW=$SWH;; esac
CSW=${CSW:-$_CSW}
CTR=${SIM_CONTAINER:-isaac-sim-620}
GHR=src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/multi
for t in host_sampler.py analyze_scale.py; do [ -f "$M/$t" ] || { echo "도구 없음: $M/$t"; exit 2; }; done
[ -f "$SWH/measure/run/validate_helper.sh" ] || { echo "SW 배포본 없음: $SWH/measure/run (sync_src.sh 먼저)"; exit 2; }
OUT=$SWH/results/scale/$NAME
if [ "$BK" = isaac ]; then RROOT=runs; else RROOT=gz_runs; fi
PF=$SWH/$GHR/experiments/plans/$NAME.txt
[ -f "$PF" ] || { echo "계획 없음: $PF"; exit 2; }
grep -q "^#env SIM_BACKEND=$BK\b" "$PF" || { echo "계획의 SIM_BACKEND 가 $BK 가 아니다: $PF"; exit 2; }
# [S9 T1] N 풀기 (fail-closed). 이름은 마지막 _n<숫자>_ (옛 sed 와 같은 자리), 계획은 첫 실행 줄의 '--robot' 낱말 수.
N_NAME=$(echo "$NAME" | sed -n 's/.*_n\([1-9][0-9]*\)_.*/\1/p')
N_PLAN=$(awk '!/^#/ && NF {n=0; for (i=1; i<=NF; i++) if ($i == "--robot") n++; print n; exit}' "$PF")
if [ -n "$N_ARG" ]; then N=$N_ARG; NSRC=arg; elif [ -n "$N_NAME" ]; then N=$N_NAME; NSRC=name; else N=$N_PLAN; NSRC=plan; fi
[[ "$N" =~ ^[1-9][0-9]*$ ]] || { echo "N='$N' ($NSRC) 이 양의 정수가 아니다 (이름 ${N_NAME:--}, 계획 --robot ${N_PLAN:-0}) — 셋째 인자로 준다"; exit 2; }
[ -n "$N_NAME" ] && [ "$N_NAME" != "$N_PLAN" ] && { echo "이름 N=$N_NAME 과 계획 --robot 개수 $N_PLAN 이 다르다: $PF — 중단"; exit 2; }
[ "$N" != "$N_PLAN" ] && { echo "N=$N ($NSRC) 과 계획 --robot 개수 ${N_PLAN:-0} 이 다르다: $PF — 중단"; exit 2; }
write_timeline() {   # [S9 T1] <파일> <idle_start> <launch> <idle_host> <modes>: json.dump 뒤 json.load 로 검사. 실패면 rc 2
  python3 -B -I - "$1" "$2" "$3" "$4" "$N" "$BK" "$5" "$CSW" <<'PY'
import json, sys
o, t0, t1, ih, n, bk, modes, ws = sys.argv[1:9]
try: ih = float(ih)
except ValueError: ih = None   # 유휴 표본 없음 (FORCE=1 판): 옛 판은 JSON 이 깨졌다
j = {"idle_start": float(t0), "launch": float(t1), "idle_host": ih, "N": int(n), "backend": bk, "modes": modes, "ws": ws}
with open(o, 'w') as f: json.dump(j, f)
with open(o) as f: assert json.load(f) == j, 'timeline 다시 읽기 다름'
PY
}
if [ "${RUN_SCALE_DRY:-0}" = 1 ]; then
  echo "N=$N src=$NSRC name=${N_NAME:--} plan=$N_PLAN"
  if [ -n "${RUN_SCALE_DRY_OUT:-}" ]; then write_timeline "$RUN_SCALE_DRY_OUT" "$(date +%s.%N)" "$(date +%s.%N)" "${RUN_SCALE_DRY_IH-0.50}" "${RUN_SCALE_DRY_MODES:-dry}" || { echo "timeline 쓰기 실패"; exit 2; }; fi
  exit 0
fi
[ -e "$OUT" ] && { echo "이미 있다: $OUT"; exit 2; }
[ -e "$SWH/results/$RROOT/$NAME" ] && { echo "이미 있다: $SWH/results/$RROOT/$NAME"; exit 2; }
# [odom2d 점검 11-19] 호스트 env 의 모드 값은 판에 안 넘어간다 (아래 docker exec, 계획 #env 만). 기본 켬 뒤 'SIM_ODOM_2D=0 run_scale.sh …'
#   가 말없이 켬 판이 되지 않게 멈춘다. 옛 판 재현은 새 이름 계획에 '#env SIM_ODOM_2D=0' (docs/layout.md 7.2절).
for _v in SIM_ODOM_2D ISF_ODOM_2D SIM_ODOM ISF_ODOM SIM_ROBOT ISF_ROBOT SIM_LIDAR ISF_LIDAR SIM_SCAN ISF_SCAN SIM_CASTER_R ISF_CASTER_R SIM_LOCALIZATION SIM_RSP SIM_GZ_CAD_COLLISION SIM_GZ_CAD_SCANBAND SIM_NAV2_LAUNCH SIM_CARTO_P2L SIM_FIELD_INCLUDE SIM_COMMON_AMMR SIM_CARTO_TF SIM_FOOTPRINT SIM_BODY_HALF SIM_NAV2_COMPOSITION SIM_CMD_TIMEOUT; do   # [O45 12-07] SIM_BODY_HALF, [S7·S8 합침] 새 모드 셋도, [S9 T1] S9 모드 넷, [F29 11-23] SIM_CARTO_TF, [FP 11-26] SIM_FOOTPRINT ([sw68 field 12-01 정리] 모드는 지웠고 막기로 남긴다)
  [ -n "${!_v+x}" ] && { echo "호스트 env $_v=${!_v} 는 판에 안 넘어간다 (계획 #env 만). 새 이름 계획에 '#env $_v=…' 를 적는다 — 중단"; exit 2; }
done
# [F29 11-23] REAR_PROBE (호스트 env, 아래 rear_probe.sh) 의 rear_rec 은 odom->base_footprint 만 기록한다. SIM_CARTO_TF=field 판에는
#   그 edge 가 없어 말없이 빈 기록이 되므로 판 전에 멈춘다 (launch_multi 는 REAR_PROBE 를 못 본다 — 계획 #env 만 컨테이너로 간다)
if [ "${REAR_PROBE:-0}" = 1 ] && grep -qiE '^#env[[:space:]]+SIM_CARTO_TF=[[:space:]]*field' "$PF"; then
  echo "REAR_PROBE=1 은 SIM_CARTO_TF=field 계획과 같이 쓰지 않는다 (rear_rec 은 odom->base_footprint 만 본다): $PF — 중단"; exit 2
fi
SYNC=${SIM_SR:-$W/v2_ws/src/amr-gz-sim-example}/isaac/ws/sync_src.sh
[ -f "$SYNC" ] || { echo "sync_src.sh 없음: $SYNC"; exit 2; }
mkdir -p "$OUT"
log() { echo "[$(date '+%F %T')] $*" | tee -a "$OUT/run_scale.log"; }
gzprocs() { docker exec "$CTR" ps -eo args | grep -cE '[g]z sim|[g]z-transport|[r]uby.*gz|[g]z_bridge|[p]arameter_bridge'; }
leftovers() { docker exec "$CTR" ps -eo args | grep -cE '[r]un_fleet|[r]os2 |__node|[f]leet_relay|[l]aunch_multi|[a]b_queue|[r]un_plan|[r]es_monitor|[l]ongrun_watch|[p]ose_logger|[g]z_rtf'; }
markers() { docker exec -u 0 "$CTR" bash -c 'n=0; for p in /proc/[0-9]*; do tr "\0" "\n" < $p/environ 2>/dev/null | grep -q "^ISF_RUN=" && n=$((n+1)); done; echo $n'; }
MODES=$(docker exec -u isaac-sim "$CTR" env -i PATH=/usr/bin:/bin bash -c 'while IFS= read -r l; do kv=${l#\#env }; kv=${kv%%   #*}; export "${kv%%=*}=${kv#*=}"; done < <(grep "^#env " "$3")
  source "$1/paths.sh" >/dev/null 2>&1; [ "$SIM_BACKEND" = "$4" ] || { echo "backend $SIM_BACKEND"; exit 2; }
  _c=$(sim_carto_tf_norm "${SIM_CARTO_TF:-}") || { echo "SIM_CARTO_TF=${SIM_CARTO_TF} (빈값|0|off|sim|field)"; exit 2; }
  if [ "$_c" = field ] && { [ "$(_isf_norm "${SIM_LOCALIZATION:-}")" != cartographer ] || [ "$(_isf_norm "${SIM_CARTO_LUA_BASE:-amhs}")" != amhs ]; }; then
    echo "SIM_CARTO_TF=field 는 SIM_LOCALIZATION=cartographer + SIM_CARTO_LUA_BASE=amhs 판에서만"; exit 2; fi
  sim_footprint_norm "${SIM_FOOTPRINT:-}" > /dev/null || { echo "SIM_FOOTPRINT=${SIM_FOOTPRINT} removed 12-01 (빈값|0|off 만 — field = sw68, leave SIM_FOOTPRINT empty)"; exit 2; }   # [sw68 field 12-01 정리] 후보 모드·overlay 검사 지움, 막기만
  if [ "$4" = isaac ]; then isf_modes_resolve "$2" && echo "$ISF_M_LINE"; else _o=$(sim_odom2d_norm "${ISF_ODOM_2D:-}") || exit 2; echo "gz (모드 줄 없음) shim=${ISF_WINROS_SHIM:-1}${_o:+ odom_2d=$_o}"; fi' _ "$CSW/$GHR" "$N" "$CSW/$GHR/experiments/plans/$NAME.txt" "$BK") \
  || { echo "모드·백엔드 오류: $MODES"; exit 2; }
echo "$MODES" > "$OUT/modes.txt"
bash "$SYNC" --verify > "$OUT/verify_pre.txt" 2>&1 || { echo "sync_src.sh --verify DIFF (판 전) → 중단"; echo "PRECHECK_FAILED verify" > "$OUT/PRECHECK_FAILED"; exit 3; }
{
  echo "== $(date '+%F %T') 620 프로세스"; docker exec "$CTR" ps -eo pid,user,pcpu,etime,args --sort=-pcpu | cut -c1-220 | head -25
  echo "== docker stats"; docker stats --no-stream --format '{{.Name}} {{.CPUPerc}} {{.MemUsage}}'
  echo "== loadavg $(cat /proc/loadavg)"
  echo "== netns (620) $(docker exec -u 0 "$CTR" ip netns list | paste -sd' ')"
  echo "== 620 gz 프로세스: $(gzprocs), 표식 ISF_RUN: $(markers)"
  echo "== 백엔드 $BK, 하네스 $CSW/$GHR"
  echo "== SYNC_INFO: $(grep -E '^source amr-gz-sim-example' "$SWH/src/SYNC_INFO" | cut -c1-120)"
} > "$OUT/precheck.txt" 2>&1
docker exec "$CTR" ps -eo pid=,lstart=,args= | awk '{print}' > "$OUT/ctr_procs_pre.txt"
LEFT=$(leftovers); GZN=$(gzprocs); MK=$(markers)
log "사전 점검: 620 남은 프로세스 $LEFT, gz 프로세스 $GZN, 표식 $MK, 620 전체 $(wc -l < "$OUT/ctr_procs_pre.txt")"
if [ $((LEFT + GZN + MK)) -gt 0 ]; then log "남은 프로세스가 있어 중단"; echo "PRECHECK_FAILED leftovers=$LEFT gz=$GZN markers=$MK" > "$OUT/PRECHECK_FAILED"; exit 3; fi
cp "$PF" "$OUT/plan.txt"
bash "$HERE/ifw_scan.sh" "$NAME" > "$OUT/ifw_scan_pre.txt" 2>&1; log "판 앞 옛 작업 공간 프로세스 (ifw_scan rc $?): $(tail -1 "$OUT/ifw_scan_pre.txt")"
setsid nohup python3 -I "$M/host_sampler.py" --out "$OUT/sampler" < /dev/null > "$OUT/sampler.log" 2>&1 &
SPID=$!
log "표본기 pid $SPID, 계획 $PF"; log "$MODES"
OK=0
for try in $(seq 1 "$IDLE_TRIES"); do
  T_IDLE=$(date +%s.%N); sleep "$IDLE_SEC"; T_END=$(date +%s.%N)
  read -r IH IOTH IOTHN IFRQ < <(python3 -I - "$OUT/sampler/host.csv" "$T_IDLE" "$T_END" <<'PY'
import sys, statistics as st
f, t0, t1 = sys.argv[1], float(sys.argv[2]) + 15, float(sys.argv[3])
rows = [l.strip().split(',') for l in open(f)]
h = rows[0]; H = {k: i for i, k in enumerate(h)}
r = [[float(x) for x in p] for p in rows[1:] if t0 <= float(p[0]) <= t1]
host = st.mean(x[H['host_cpu']] for x in r)
oth = [(st.mean(x[H[k]] for x in r), k[3:]) for k in h if k.startswith('cg_') and k not in ('cg_nonctr', 'cg_isaac-sim-620')]
mx = max(oth) if oth else (0, '-')
print(f"{host:.2f} {mx[0]:.2f} {mx[1]} {st.mean(x[H['freq_avg']] for x in r):.0f}")
PY
)
  log "유휴 배경 $try/$IDLE_TRIES: host $IH % (기준 < $IDLE_MAX), 다른 컨테이너 최대 $IOTHN $IOTH %, 클럭 평균 $IFRQ MHz"
  if awk "BEGIN{exit !($IH < $IDLE_MAX && $IOTH <= 3)}"; then OK=1; break; fi
done
if [ "$OK" != 1 ] && [ "${FORCE:-0}" != 1 ]; then log "유휴 조건 미달 → 판을 돌리지 않음"; echo "PRECHECK_FAILED idle=$IH" > "$OUT/PRECHECK_FAILED"; touch "$OUT/sampler/STOP"; exit 3; fi
[ "$OK" != 1 ] && { log "유휴 조건 미달, FORCE=1 → 진행"; echo "idle=$IH" > "$OUT/IDLE_NOT_MET"; }
T_LAUNCH=$(date +%s.%N)
write_timeline "$OUT/timeline.json" "$T_IDLE" "$T_LAUNCH" "$IH" "${MODES//\"/}" || { log "timeline.json 쓰기·검사 실패 → 판을 돌리지 않음"; echo "PRECHECK_FAILED timeline" > "$OUT/PRECHECK_FAILED"; touch "$OUT/sampler/STOP"; exit 2; }   # [S9 T1] 옛: echo 로 JSON (N 이 비면 깨짐)
if [ "$BK" = isaac ]; then
  docker exec -u isaac-sim "$CTR" env -u MY_WS_DIR -u AMHS_DIR -u SIM_RUNS -u SIM_BACKEND bash -c "cd $CSW/$GHR/experiments && setsid nohup bash run_plan.sh $NAME < /dev/null > $CSW/results/scale/$NAME/run_plan.log 2>&1 & echo \$! > $CSW/results/scale/$NAME/run_plan.pid"
else
  docker exec -u isaac-sim "$CTR" bash -c "source $CSW/env.sh >/dev/null 2>&1; export SIM_BACKEND=gz GZ_GUI=False; unset SIM_RUNS ISF_RUN SIM_RUN GZ_IP GZ_PARTITION; cd $CSW/$GHR/experiments && setsid nohup bash run_plan.sh $NAME < /dev/null > $CSW/results/scale/$NAME/run_plan.log 2>&1 & echo \$! > $CSW/results/scale/$NAME/run_plan.pid"
fi
log "run_plan pid $(cat "$OUT/run_plan.pid") (컨테이너, 백엔드 $BK, 하네스 $CSW/$GHR)"
if [ "${VALIDATE:-0}" = 1 ]; then
  docker exec -u isaac-sim "$CTR" bash -c "setsid nohup bash $CSW/measure/run/validate_helper.sh $NAME $N $BK < /dev/null > /dev/null 2>&1 &"
  log "validate_helper 붙임 (백엔드 $BK, $CSW/measure/run)"
fi
if [ "${REAR_PROBE:-0}" = 1 ]; then   # [S5b] 지표용 기록기 (CPU 판정 판에는 붙이지 않는다)
  docker exec -u isaac-sim "$CTR" bash -c "setsid nohup bash $CSW/measure/run/rear_probe.sh $NAME $N $BK < /dev/null > /dev/null 2>&1 &"
  log "rear_probe 붙임 (백엔드 $BK, $CSW/measure/run)"
fi
RUN=$(ls -d "$SWH/results/$RROOT/$NAME"/*/ 2>/dev/null | head -1)
T0=$(date +%s); LIMIT=$(( $(awk '!/^#/ && NF {print $2; exit}' "$PF") * 60 + 1800 )); MID=0
until grep -q '전체 완료' "$OUT/run_plan.log" 2>/dev/null; do
  sleep 30
  RUN=$(ls -d "$SWH/results/$RROOT/$NAME"/*/ 2>/dev/null | head -1); RUN=${RUN%/}
  if [ "$MID" = 0 ] && grep -q 'relay at' "$SWH/results/$RROOT/$NAME/queue.log" 2>/dev/null && [ $(( $(date +%s) - T0 )) -gt 240 ]; then
    MID=1
    { echo "== $(date '+%F %T') 판 도중"; echo "ISF_RUN 표식 $(markers)"
      bash "$HERE/ifw_scan.sh" "$NAME" > "$OUT/ifw_scan_mid.txt" 2>&1; echo "옛 작업 공간 프로세스 (ifw_scan rc $?): $(tail -1 "$OUT/ifw_scan_mid.txt")"
      _swh=$(docker exec "$CTR" ps -eo args | grep -c '[s]im_ws/harness'); echo "SW/harness argv: $_swh"
      [ "$_swh" -gt 0 ] && echo "SW/harness argv $_swh" > "$OUT/FAIL_SW_HARNESS"
      echo "restamp 프로세스: $(docker exec "$CTR" ps -eo args | grep '[i]saac_scan_restamp' | cut -c1-200 | sort | uniq -c | tr '\n' ' ')"
      docker exec "$CTR" ps -eo args | grep '[s]im_ws/harness' | cut -c1-200 | sort | uniq -c | head
      echo "gz 프로세스 $(gzprocs)"; docker exec "$CTR" ps -eo args | grep -E '[g]z sim|[r]uby' | cut -c1-160 | head -5
      echo "netns $(docker exec -u 0 "$CTR" ip netns list | paste -sd' ')"; } > "$OUT/mid_check.txt" 2>&1
    if [ "${MERGER_PROBE:-0}" = 1 ]; then
      docker exec -u isaac-sim "$CTR" bash "$CSW/measure/run/merger_probe.sh" "${RUN/$SWH/$CSW}" "$CSW/results/scale/$NAME/probe.txt"
      log "merger_probe rc $? → $OUT/probe.txt"
      docker exec "$CTR" ps -eo pid,args | grep -E '[_]ros2_daemon|[t]f2_echo' >> "$OUT/probe.txt" || echo "== probe 뒤 daemon·tf2_echo 0" >> "$OUT/probe.txt"
    fi
  fi
  [ -f "$OUT/ABORT" ] && { log "ABORT 파일 → stop_multi --all"; break; }
  [ $(( $(date +%s) - T0 )) -gt $LIMIT ] && { log "시간 초과 → stop_multi --all"; break; }
done
log "run_plan 끝 (판 $RUN)"
T_DONE=$(date +%s.%N)
docker exec -u isaac-sim "$CTR" bash -c "SIM_BACKEND=$BK bash $CSW/$GHR/stop_multi.sh --all" > "$OUT/stop_all.log" 2>&1
sleep 5; touch "$OUT/sampler/STOP"
for i in $(seq 1 20); do kill -0 $SPID 2>/dev/null || break; sleep 2; done
python3 -I - "$OUT/timeline.json" "$T_DONE" <<'PY'
import json, sys
j = json.load(open(sys.argv[1])); j['done'] = float(sys.argv[2]); json.dump(j, open(sys.argv[1], 'w'))
PY
[ "${VALIDATE:-0}" = 1 ] && for i in $(seq 1 30); do grep -q '^\[.*\] 끝' "$OUT/validate_helper.log" 2>/dev/null && break; sleep 2; done
[ "${REAR_PROBE:-0}" = 1 ] && for i in $(seq 1 60); do grep -q '^\[.*\] 끝' "$OUT/rear_probe.log" 2>/dev/null && break; sleep 2; done
docker exec "$CTR" ps -eo pid=,lstart=,args= > "$OUT/ctr_procs_post.txt"
GONE=$(awk 'NR==FNR {a[$0]=1; next} !($0 in a)' "$OUT/ctr_procs_post.txt" "$OUT/ctr_procs_pre.txt" | grep -v ' ps -eo ' | wc -l)
log "정리 후 620 남은 실험 프로세스 $(leftovers), gz $(gzprocs), 표식 $(markers); 판 앞에 있던 620 프로세스 중 사라진 것 $GONE"
awk 'NR==FNR {a[$0]=1; next} !($0 in a)' "$OUT/ctr_procs_post.txt" "$OUT/ctr_procs_pre.txt" | grep -v ' ps -eo ' > "$OUT/ctr_procs_gone.txt"
bash "$SYNC" --verify > "$OUT/verify_post.txt" 2>&1 && log "판 뒤 --verify OK" || log "판 뒤 --verify DIFF: $OUT/verify_post.txt"
bash "$HERE/ifw_scan.sh" "$NAME" > "$OUT/ifw_scan_post.txt" 2>&1; log "판 뒤 옛 작업 공간 프로세스 (ifw_scan rc $?): $(tail -1 "$OUT/ifw_scan_post.txt")"
if [ "$BK" = isaac ]; then
  python3 -I "$SWH/src/amr-gz-sim-example/mobile_robot_gz_sim/scripts/verify/harness/isaac/check_run.py" "$RUN" --skip-sec 300 --json "$OUT/check_run.json" > /dev/null 2> "$OUT/check_run.err"; log "check_run rc $? (공통 하네스 옆 isaac/check_run.py)"
  python3 -I "$M/analyze_scale.py" "$OUT" "$RUN" > "$OUT/analysis.txt" 2>&1
else
  docker exec -u isaac-sim "$CTR" bash -c "source $CSW/env.sh >/dev/null 2>&1; export SIM_BACKEND=gz; H=$CSW/$GHR; R=${RUN/$SWH/$CSW}; bash \$H/analyze_run.sh \$R > /dev/null 2>&1; python3 \$H/experiments/pf_gate.py \$R $NAME --no-overlap > \$R/pf_gate.s5.txt 2>&1; echo pf_gate rc \$?" >> "$OUT/run_scale.log" 2>&1
  tail -1 "$OUT/run_scale.log"
fi
[ -f "$OUT/FAIL_SW_HARNESS" ] && log "FAIL: 판 중 SW/harness argv 가 있었다 ($(cat "$OUT/FAIL_SW_HARNESS"))"
log "끝: $OUT"
