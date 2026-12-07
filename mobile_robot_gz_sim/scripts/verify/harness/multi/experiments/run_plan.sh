#!/bin/bash
# [09-24] 저장해 둔 실험 계획(plans/*.txt)을 ab_queue.sh 로 차례로 돌린다. 여러 개를 주면 순서대로 돈다.
#   bash run_plan.sh ring_spread_escape [ring_crowded_hz3_v229 ...]
#   결과: ${SIM_RUNS:-<워크스페이스 옆>/sim_runs}/<계획이름>/<판 폴더>, 큐 로그는 같은 폴더의 queue.log
# 계획 파일 규칙:
#   @RUNS@ = 결과 폴더, @REPO@ = amr-gz-sim-example 저장소 뿌리 (돌리기 직전에 치환한다)
#   [10-30 이식] @WS@ = colcon 워크스페이스, @AMHS@ = amhs 저장소, @MAPS_BIG@ = 큰 지도 폴더 (SIM_MAPS_BIG),
#     @OVERLAYS@ = 옛 PV_OVERLAY 작업공간 위치 (SIM_OVERLAY_ROOT). 값은 ../paths.sh. 계획에 절대경로를 쓰지 말 것.
#   [10-30 이식] 치환은 #env 줄에도 적용된다 (예전에는 #env 를 치환 전 원본에서 읽어 @REPO@ 가 그대로 export 됐다).
#   [10-30 이식] 판을 띄우기 전에 plan_precheck.py 로 참조 파일·패키지를 확인하고, 없으면 그 계획을 건너뛴다
#     (PLAN_PRECHECK=0 이면 끔). 결과는 <결과 폴더>/precheck.txt.
#   "#env KEY=VAL" 줄 = 그 계획을 돌리는 동안 export 할 환경변수 (예: PV_READY_GOAL_HORIZON_M=3.0)
#     [10-10 W1-3][리뷰] 값 뒤의 "   # 설명" (공백 + #) 은 잘라 낸다 (예전에는 설명까지 값으로 export 됐다).
#   "#bg <명령>" 줄 = [10-10 W1-3][리뷰] 판(계획의 실행 줄)마다, 그 판의 릴레이 관제가 뜬 뒤 (queue.log 의 'relay at')
#     setsid 로 띄울 백그라운드 명령. @RUN@ = 그 판 폴더. 출력은 <판 폴더>/bg<번호>.log. 명령 안의 지연은 릴레이 기동부터 센다.
#     예: #bg bash @REPO@/mobile_robot_gz_sim/scripts/verify/bigmap_1009/pv_respawn_test.sh @RUN@ 44 600
#   다른 "#" 줄은 설명이고 ab_queue.sh 도 건너뛴다.
# [규칙] 판이 도는 중에는 ab_queue.sh·이 파일·계획 파일을 편집하지 않는다.
# [규칙] 돌리기 전에 남은 ROS/gz 프로세스를 확인한다 (ab_queue.sh 도 판마다 stop_multi.sh 로 정리한다).
X=$(cd "$(dirname "$0")" && pwd)          # experiments/
H=$(cd "$X/.." && pwd)                    # harness/multi/
# [S5 c1] 백엔드 (gz|isaac): 계획 파일의 '#env SIM_BACKEND=' (P) 를 먼저 읽는다. 여러 계획이면 모두 같아야 한다 (다르면 따로 돌린다).
#   환경 SIM_BACKEND (E) 가 있고 P 와 다르면 멈춘다. 둘 다 없으면 paths.sh 가 Isaac 전용 모드 (M) 로만 정하고, 그것도 없으면 멈춘다.
_PB=""
for NAME in "$@"; do
  _f=$X/plans/${NAME%.txt}.txt
  [ -f "$_f" ] || { echo "계획 없음: $_f"; exit 1; }
  _v=$(sed -n 's/^#env[[:space:]]\+SIM_BACKEND=//p' "$_f" | sed -e 's/[[:space:]]\+#.*$//' -e 's/[[:space:]]*$//' | tail -1)
  if [ -n "$_PB" ] && [ -n "$_v" ] && [ "$_v" != "$_PB" ]; then echo "[backend] 계획끼리 백엔드가 다르다: $_PB / $_v ($NAME) — 따로 돌릴 것"; exit 2; fi
  _PB=${_PB:-$_v}
done
if [ -n "$_PB" ]; then
  if [ -n "$SIM_BACKEND" ] && [ "$SIM_BACKEND" != "$_PB" ]; then echo "[backend] 불일치 E=$SIM_BACKEND P=$_PB — 중단"; exit 2; fi
  if [ -n "$SIM_BACKEND" ]; then export HARNESS_BACKEND_FROM=E,P; else export HARNESS_BACKEND_FROM=P; fi
  export SIM_BACKEND=$_PB
fi
source "$H/paths.sh"                      # [10-30 이식] WS·AMHS·SIM_RUNS·SIM_MAPS_BIG·SIM_OVERLAY_ROOT·CYCLONEDDS_URI, [S5] 백엔드
sim_paths_check || exit 2
# [11-18 점검] 판은 한 번에 하나: 아무 백엔드든 판 표식 (ISF_RUN) 프로세스가 있으면 아무것도 쓰지 않고 거부한다.
#   (예전: ab_queue 첫 줄의 stop_multi.sh --all 이 돌고 있던 다른 판 — 예: Isaac 판 도중 gz 계획 — 을 먼저 죽였다. dry 는 띄우지도 죽이지도 않아 뺀다)
if [ "${SIM_DRY:-0}" != 1 ] && [ -n "$(isf_any_run_pids)" ]; then
  echo "[$(date +%T)] 판 표식 (ISF_RUN) 프로세스 $(isf_any_run_pids | wc -l) 개 — 다른 판이 돈다. 거부 (끝나거나 stop_ab.sh <그 판> 뒤에)"; exit 3
fi
REPO=$SIM_REPO                            # amr-gz-sim-example/

# 환경 (isaac = env.sh 로 ros2-jazzy ~/.bashrc 재현, gz = /opt/ros/jazzy + install) — 그 뒤 paths.sh 를 다시 읽어 SIM_RUNS 등을 확정
sim_env_setup
source "$H/paths.sh"
RUNS_ROOT=$SIM_RUNS
[ "${SIM_DRY:-0}" = 1 ] && { sim_paths_check || exit 2; }   # [S5 s5-0] env.sh 뒤에도 dry 폴더인지 (11-18 사고)
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI
echo "[$(date +%T)] backend=$SIM_BACKEND from=$SIM_BACKEND_FROM runs=$RUNS_ROOT"

probe () {   # $1 = 판 폴더, $2 = 큐 로그, $3 = 몇 번째 판 (기본 1) — 그 판에 cmd_vel·경로 이탈 기록기를 붙인다
  # [S5 a2 ← gz 11-05] 예전에는 계획의 **첫 판에만** 붙였다. 판이 끝날 때마다 ab_queue 가 정리하므로
  #   여러 줄 계획의 두 번째 판부터는 기록기가 없었다. 이제 판마다 ($3 번째 'relay at' 이 찍히면) 붙인다 (bg_runner 와 같은 방식).
  local n=${3:-1} _c
  until _c=$(grep -c 'relay at' "$2" 2>/dev/null); [ "${_c:-0}" -ge "$n" ]; do   # (큐 로그가 아직 없으면 grep 이 아무것도 안 찍는다)
    grep -q '===== queue finished' "$2" 2>/dev/null && return 0   # [10-30 이식] 큐가 판 없이 끝나면 기다리지 않는다
    sleep 10
  done
  [ -f "$1/LAUNCH_FAILED" ] && return 0                            # [10-30 이식] 그 판 기동 실패면 기록기도 안 붙인다
  sleep 5
  mkdir -p "$1"
  # [isaac_fleet_ws] 도메인은 robots.json 값 (예전 42+i, i=1..5 고정). 판 표식 ISF_RUN 을 붙여 stop_multi 가 정리한다.
  local _n=0 mid dom
  while read -r mid dom; do
    ISF_RUN=$(cd "$1" && pwd) ROS_DOMAIN_ID=$dom setsid nohup python3 "$H/cmdvel_probe.py"    --out "$1/r$mid.cmdvel" > /dev/null 2>&1 &
    echo $! > "$1/probe_cmdvel_r$mid.pid"
    ISF_RUN=$(cd "$1" && pwd) ROS_DOMAIN_ID=$dom setsid nohup python3 "$H/deviation_probe.py" --out "$1/r$mid.dev"    > "$1/r$mid.dev.err" 2>&1 &
    echo $! > "$1/probe_dev_r$mid.pid"
    _n=$((_n + 2))
  done < <(python3 -c "import json; [print(r['mid'], r['domain']) for r in json.load(open('$1/robots.json'))['robots']]")
  echo "[$(date +%T)] $1 기록기 $_n 개 부착"
}

probe_dry () {   # [S5 s5-0] SIM_DRY=1: 판 폴더 $1 에 붙일 기록기 명령 줄만 <판>/DRY_CMDS 로 (띄우지 않음)
  local mid dom
  [ -f "$1/robots.json" ] || return 0
  while read -r mid dom; do
    echo "probe cmdvel r$mid ROS_DOMAIN_ID=$dom python3 $H/cmdvel_probe.py --out $1/r$mid.cmdvel"
    echo "probe deviation r$mid ROS_DOMAIN_ID=$dom python3 $H/deviation_probe.py --out $1/r$mid.dev"
  done < <(python3 -c "import json; [print(r['mid'], r['domain']) for r in json.load(open('$1/robots.json'))['robots']]") >> "$1/DRY_CMDS"
}

# [10-10 W1-3][리뷰] '#bg' 실행기. $1 = 치환된 plan.txt, $2 = 큐 로그. 판 i 의 'relay at' (i 번째) 가 찍히면 그 판의 bg 명령을 띄운다.
bg_runner () {
  local BGS=() D c i=0 j
  mapfile -t BGS < <(sed -n 's/^#bg[[:space:]]\+//p' "$1")
  [ ${#BGS[@]} -eq 0 ] && return 0
  for D in $(grep -v '^#' "$1" | awk 'NF{print $1}'); do
    i=$((i+1))
    until [ "$(grep -c 'relay at' "$2" 2>/dev/null)" -ge $i ]; do
      grep -q '===== queue finished' "$2" 2>/dev/null && return 0
      sleep 5
    done
    [ -f "$D/LAUNCH_FAILED" ] && { echo "[$(date +%T)] bg 건너뜀 ($D 기동 실패)"; continue; }   # [10-30 이식]
    j=0
    for c in "${BGS[@]}"; do
      j=$((j+1)); c=${c//@RUN@/$D}
      echo "[$(date +%T)] bg $j ($D): $c"
      setsid nohup bash -c "$c" < /dev/null > "$D/bg$j.log" 2>&1 &
    done
  done
}

for NAME in "$@"; do
  PLAN=$X/plans/${NAME%.txt}.txt
  [ -f "$PLAN" ] || { echo "계획 없음: $PLAN"; exit 1; }
  RUNS=$RUNS_ROOT/$(basename "${PLAN%.txt}")
  mkdir -p "$RUNS"
  sed -e "s#@RUNS@#$RUNS#g" -e "s#@REPO@#$REPO#g" -e "s#@WS@#$WS#g" -e "s#@AMHS@#$AMHS#g" \
      -e "s#@MAPS_BIG@#$SIM_MAPS_BIG#g" -e "s#@OVERLAYS@#$SIM_OVERLAY_ROOT#g" "$PLAN" > "$RUNS/plan.txt"
  if [ "${PLAN_PRECHECK:-1}" != "0" ] && ! python3 "$X/plan_precheck.py" "$RUNS/plan.txt" > "$RUNS/precheck.txt" 2>&1; then
    echo "[$(date +%T)] ===== $NAME 건너뜀 — 참조 파일·패키지 없음 ($RUNS/precheck.txt):"; sed 's/^/    /' "$RUNS/precheck.txt"
    continue
  fi
  grep -E '^PRECHECK (WARN|INFO)' "$RUNS/precheck.txt" 2>/dev/null | sed 's/^/    /'   # [S5 a2 ← gz 11-05] 경고는 멈추지 않고 보여만 준다
  LOG=$RUNS/queue.log
  ( # 계획별 환경변수는 이 서브셸 안에서만 산다
    while read -r kv; do export "$kv"; echo "[$(date +%T)] env $kv"; done < <(sed -n 's/^#env[[:space:]]\+//p' "$RUNS/plan.txt" | sed -e 's/[[:space:]]\+#.*$//' -e 's/[[:space:]]*$//')
    echo "[$(date +%T)] ===== $NAME 시작 → $RUNS"
    bash "$H/ab_queue.sh" "$RUNS/plan.txt" > "$LOG" 2>&1 &
    if [ "${SIM_DRY:-0}" = 1 ]; then   # [S5 s5-0] dry: '#bg'·기록기는 띄우지 않고 명령 줄만
      until grep -q '===== queue finished' "$LOG" 2>/dev/null; do sleep 1; done
      for _D in $(grep -v '^#' "$RUNS/plan.txt" | awk 'NF{print $1}'); do probe_dry "$_D"; done
      sed -n 's/^#bg[[:space:]]\+/bg /p' "$RUNS/plan.txt" >> "$RUNS/DRY_BG"
    else
    bg_runner "$RUNS/plan.txt" "$LOG" &   # [10-10 W1-3][리뷰] '#bg' 줄
    _k=0   # [S5 a2 ← gz 11-05] 판마다 기록기 (예전: 첫 판만 — FIRST)
    for _D in $(grep -v '^#' "$RUNS/plan.txt" | awk 'NF{print $1}'); do
      _k=$((_k + 1)); probe "$_D" "$LOG" "$_k"
    done
    fi
    until grep -q '===== queue finished' "$LOG" 2>/dev/null; do sleep 30; done
    echo "[$(date +%T)] ===== $NAME 완료"
  )
  [ "${SIM_DRY:-0}" = 1 ] || sleep 25
done
echo "[$(date +%T)] ===== 전체 완료"
