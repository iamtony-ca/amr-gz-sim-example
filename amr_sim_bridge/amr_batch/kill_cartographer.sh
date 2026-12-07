#!/bin/sh
# [isaac_fleet_ws] amr_batch/kill_cartographer.sh — winros_bridge 8002(RELOCALIZATION_ONLY) 경로 전용 (POSIX sh:
#   winros_bridge 가 "sh $MY_AMR_BATCH/kill_cartographer.sh" 로 실행한다. MY_AMR_BATCH 는 winros_bridge 노드에만
#   이 패키지의 share/amr_sim_bridge/amr_batch 로 준다 — launch/winros_shim.py).
# 원본: prev_sim ws/src/sim/amr_sim_bridge/amr_batch/kill_cartographer.sh (sha256 37c2f2cc…).
# 필드 원본(src/amhs/scripts/amr_batch/kill_cartographer.sh)은 "pkill -f /cartographer_node" 라서 컨테이너의
# **모든** 로봇 cartographer 가 죽는다. 여기서는 "이 판, 이 로봇" 의 cartographer_node 만 SIGINT 한다:
#   - 내 uid, argv[0] 이 */cartographer_node
#   - environ 의 ROS_DOMAIN_ID 가 같고 (로봇마다 150+i), ISF_RUN(하네스 판 표식; 없으면 AMR_SIM_RUN_DIR)도 같을 것
# 바꾼 점 (prev_sim 대비):
#   - 판 표식은 ISF_RUN. 표식이 없으면 거부한다 (ISF_KILL_ANY_RUN=1 일 때만 도메인만으로).
#   - ROS_DOMAIN_ID 가 없으면 거부 (필드 기본 0 으로 다른 것을 죽이지 않게).
#   - SIM_LOCALIZATION=cartographer 인데 재기동 launch(ISF_CARTO_RELOC_LAUNCH)가 없으면 죽이지 않는다:
#     gnome-terminal shim 이 재기동을 막으므로, 죽이면 그 로봇은 위치추정 없이 남는다 (ISF_KILL_WITHOUT_RELAUNCH=1 로 해제).
#   - 기록: $ISF_RUN/winros_shim_d<도메인>.log
NODE_NAME="/cartographer_node"
DOM="${ROS_DOMAIN_ID:-}"
RUN="${ISF_RUN:-${AMR_SIM_RUN_DIR:-}}"
MODE=$(printf '%s' "${SIM_LOCALIZATION:-amcl}" | sed 's/#.*//' | tr -d ' \t' | tr 'A-Z' 'a-z')
LOGD="${RUN:-${ISF_SHIM_LOGDIR:-/tmp/isf_winros_shim_$(id -u)}}"
ME=$(id -u)

log() {
  mkdir -p "$LOGD" 2>/dev/null
  echo "$(date '+%Y-%m-%dT%H:%M:%S') [kill_cartographer d${DOM:-?} mode=$MODE] $*" >>"$LOGD/winros_shim_d${DOM:-x}.log" 2>/dev/null
  echo "$*"
}

if [ -z "$DOM" ]; then
  log "ROS_DOMAIN_ID 미설정 — 아무것도 죽이지 않음"
  exit 0
fi
if [ -z "$RUN" ] && [ "${ISF_KILL_ANY_RUN:-0}" != "1" ]; then
  log "ISF_RUN 미설정 — 거부 (ISF_KILL_ANY_RUN=1 이면 도메인만으로)"
  exit 0
fi
if [ "$MODE" = "cartographer" ] && [ -z "${ISF_CARTO_RELOC_LAUNCH:-}" ] && [ "${ISF_KILL_WITHOUT_RELAUNCH:-0}" != "1" ]; then
  log "ISF_CARTO_RELOC_LAUNCH 없음 — 재기동할 수 없으므로 $NODE_NAME 을 죽이지 않음"
  exit 0
fi

PIDS=""
for d in /proc/[0-9]*; do
  p=${d#/proc/}
  [ "$p" = "$$" ] && continue
  [ -r "$d/cmdline" ] || continue
  uid=$(stat -c %u "$d" 2>/dev/null) || continue
  [ "$uid" = "$ME" ] || continue
  arg0=$(tr '\0' '\n' <"$d/cmdline" 2>/dev/null | head -n 1)
  case "$arg0" in
    */cartographer_node) ;;
    *) continue ;;
  esac
  envs=$(tr '\0' '\n' <"$d/environ" 2>/dev/null) || continue
  printf '%s\n' "$envs" | grep -qx "ROS_DOMAIN_ID=$DOM" || continue
  if [ -n "$RUN" ]; then
    printf '%s\n' "$envs" | grep -qx -e "ISF_RUN=$RUN" -e "AMR_SIM_RUN_DIR=$RUN" || continue
  fi
  PIDS="$PIDS $p"
done

if [ -z "$PIDS" ]; then
  log "Node $NODE_NAME is not running."
  exit 0
fi
log "Stopping ROS 2 node: $NODE_NAME (pids:$PIDS, domain $DOM, run ${RUN:-any})"
kill -INT $PIDS 2>/dev/null
i=0
while [ $i -lt 50 ]; do
  alive=""
  for p in $PIDS; do kill -0 "$p" 2>/dev/null && alive="$alive $p"; done
  [ -z "$alive" ] && exit 0
  sleep 0.1
  i=$((i + 1))
done
log "SIGKILL:$alive"
kill -KILL $alive 2>/dev/null
exit 0
