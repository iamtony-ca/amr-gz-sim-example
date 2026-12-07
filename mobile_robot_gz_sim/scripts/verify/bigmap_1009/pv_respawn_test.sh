#!/bin/bash
# [10-10 W1-3] path_validator respawn 시험: 판(run) 하나에서 지정한 도메인의 path_validator_node 를 한 번 죽인다.
#
#   bash pv_respawn_test.sh <run_dir> <ROS_DOMAIN_ID> <delay_sec> [SIG]
#     run_dir    : 판 폴더 (launch_multi.sh 의 <폴더>). 기록은 <run_dir>/pv_respawn.log 에 덧붙인다.
#     domain     : 죽일 로봇의 ROS_DOMAIN_ID (같은 PC 에 로봇 여러 대가 뜨므로 /proc/<pid>/environ 으로 고른다)
#     delay_sec  : 지금부터 이만큼 기다린 뒤 죽인다 (계획에서 '#bg' 로 판 시작과 함께 띄우는 용도)
#     SIG        : 기본 KILL (crash 흉내 — rclcpp 정리 없이 사라진다). TERM 이면 정상 종료 흉내.
#
#   현장 path_validator.launch.py 는 respawn=True, respawn_delay=5.0 이다. 죽인 뒤 새 PID 가 뜨는지 60 s 까지 보고
#   새 PID·실행 파일 md5·걸린 시간을 남긴다. 그 뒤 PV 로그에서 볼 것 (W1_STEP3.md §검증):
#     - "[10-10 W1-3] agent mask 를 global geometry 로 0 grid 로 시작" (seed) 이 찍히고 mask get_costmap 이 없다
#     - "구독 직후 받은 update 가 … latched … 버림" (죽어 있던 동안의 마지막 update)
#     - "agent mask not ready" WARN 이 짧게 (이웃이 있으면 첫 update 까지) 만 나온다
#     - AgentLayer 의 "[AgentLayer] agent %u 소식 끊김" 이 늘지 않는다 (W2-N1)
#
#   [주의] pkill/pgrep -f 금지 (내 셸도 죽인다). ps 로 PID 를 찾아 kill PID 한다.
# [주의] set -u 금지 (ROS setup.bash 가 미설정 변수를 참조한다)

RUN_DIR=$1; DOMAIN=$2; DELAY=$3; SIG=${4:-KILL}
if [ -z "$RUN_DIR" ] || [ -z "$DOMAIN" ] || [ -z "$DELAY" ]; then
  echo "사용법: bash pv_respawn_test.sh <run_dir> <ROS_DOMAIN_ID> <delay_sec> [SIG]"; exit 2
fi
[ -d "$RUN_DIR" ] || { echo "run_dir 없음: $RUN_DIR"; exit 2; }
LOG="$RUN_DIR/pv_respawn.log"
log() { echo "[$(date +%T.%3N)] domain=$DOMAIN $*" | tee -a "$LOG"; }

# 그 도메인의 path_validator_node PID 목록 (실행 파일 경로가 .../path_validator_node 인 프로세스만)
pv_pids() {
  for _p in $(ps -eo pid,args | awk '$2 ~ /\/path_validator_node$/ {print $1}'); do
    _d=$(tr '\0' '\n' < /proc/$_p/environ 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p')
    [ "$_d" = "$DOMAIN" ] && echo "$_p"
  done
}

log "대기 ${DELAY}s 뒤 path_validator_node 를 SIG$SIG 로 죽인다"
sleep "$DELAY"

PIDS=$(pv_pids)
N=$(echo "$PIDS" | grep -c .)
if [ "$N" -ne 1 ]; then
  log "ERROR: path_validator_node 가 ${N} 개 (${PIDS//$'\n'/ }) — 하나여야 한다. 죽이지 않음"
  exit 3
fi
OLD=$PIDS
OLD_EXE=$(readlink -f /proc/$OLD/exe 2>/dev/null)
OLD_START=$(ps -o lstart= -p "$OLD" 2>/dev/null)
log "kill -$SIG $OLD (exe=$OLD_EXE md5=$(md5sum /proc/$OLD/exe 2>/dev/null | cut -c1-8), 시작 $OLD_START)"
T0=$(date +%s.%N)
kill -"$SIG" "$OLD" || { log "ERROR: kill 실패"; exit 4; }

NEW=""
for _i in $(seq 1 120); do
  sleep 0.5
  for _p in $(pv_pids); do
    [ "$_p" != "$OLD" ] && NEW=$_p
  done
  [ -n "$NEW" ] && break
done
if [ -z "$NEW" ]; then
  log "ERROR: 60 s 안에 새 path_validator_node 가 없다 (respawn 안 됨?)"
  exit 5
fi
T1=$(date +%s.%N)
log "respawn: 새 pid=$NEW ($(python3 -c "print(f'{$T1-$T0:.1f}')") s 뒤) exe=$(readlink -f /proc/$NEW/exe 2>/dev/null) md5=$(md5sum /proc/$NEW/exe 2>/dev/null | cut -c1-8)"
if kill -0 "$OLD" 2>/dev/null; then
  log "WARN: 옛 pid $OLD 가 아직 살아 있다"
fi
exit 0
