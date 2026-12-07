#!/bin/bash
# [복수대, S5 c1 공통] launch_multi.sh / run_ab.sh 가 띄운 것 정리 (gz·Isaac 같은 규칙. 예전 Isaac 사본의 표식 정리를 공통으로).
#   bash stop_multi.sh <판 폴더>      — 그 판만
#   bash stop_multi.sh --all          — ISF_RUN 표식이 있는 모든 판 (이 하네스가 띄운 것만; 다른 작업은 건드리지 않는다)
# 죽이는 대상은 셋뿐이다 (이름으로 죽이지 않는다 — pkill -f / pgrep -f 금지):
#   1. <폴더>/*.pid 의 프로세스 그룹 (setsid 로 띄워 pgid = pid) — 표식이 맞을 때만
#   2. 환경변수 ISF_RUN=<폴더> 를 가진 프로세스 (ros2 launch 의 자식 노드, gz 서버·gz-transport 보조가 고아로 남아도 잡힌다)
#   3. 그 판의 netns (RUN_INFO 'netns=' 줄, 없으면 이 백엔드의 SIM_NETNS) 안의 프로세스 (릴레이, root) — 우리 netns 이므로 우리 것뿐
# Isaac (kit) 은 SIGINT 로 먼저 닫는다 (run_fleet.py 가 정리하고 isaac_stats.json 을 쓴다).
# [S5 c1] 예전 gz stop_multi.sh 의 이름 기반 전수 정리 (ros2 launch mobile_robot, gz sim, install 경로, 하네스 python 이름) 는
#   같은 PID 공간의 Isaac 판·사용자 노드를 죽였다 (설계 F9). 그 정리는 --legacy-sweep 으로만 남긴다 (c3, 표식이 하나라도 있으면 거부).
#   bash stop_multi.sh --legacy-sweep  — 손으로만
# 이 정리 셸 자신이 표식을 물려받았으면 (launch_multi.sh 가 실패 경로에서 부를 때) 표식 없이 다시 실행한다
[ -n "$ISF_RUN" ] && exec env -u ISF_RUN bash "$0" "$@"
H=$(cd "$(dirname "$0")" && pwd)
source "$H/paths.sh"
# [S5 c3] --legacy-sweep: 예전 gz stop_multi.sh 의 이름 기반 전수 정리 (ros2 launch mobile_robot, launch_multi.sh, gz sim, SIM_PROC_RE 경로,
#   하네스 python 이름, gz-transport 보조). 표식 없는 옛 판·손으로 띄운 고아를 치울 때 **손으로만** 쓴다 (큐·드라이버는 부르지 않는다).
#   같은 PID 공간의 Isaac 판·다른 판을 죽이므로, 표식 (ISF_RUN) 을 가진 프로세스가 하나라도 있으면 거부한다. netns 는 옛 fleet + $SIM_NETNS.
if [ "$1" = "--legacy-sweep" ]; then
  _n=$(isf_any_run_pids | wc -l)
  if [ "$_n" -gt 0 ]; then echo "[legacy-sweep] 표식 (ISF_RUN) 을 가진 프로세스 $_n 개 — 판이 도는 중이다. 거부 (먼저 stop_multi.sh --all)"; exit 3; fi
  for _LNS in fleet $SIM_NETNS; do

  # [09-20] 릴레이는 netns fleet 안에서 root 로 돈다 — 폴더 인자 없이 부를 때도 반드시 정리한다.
  # (이게 빠져 잔여 릴레이가 포트를 쥐고 있어 다음 판이 "Address already in use" 로 죽었다.)
  for p in $(sudo ip netns pids "$_LNS" 2>/dev/null); do sudo kill -KILL "$p" 2>/dev/null; done

  # [09-20] **런처를 먼저** 정리한다. 노드를 먼저 죽이면 아직 살아 있는 ros2 launch 가 다시 띄워 숫자가 안 준다.
  for p in $(ps -eo pid,args | awk '/ros2 launch mobile_robot/ && !/awk/ {print $1}'); do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for p in $(ps -eo pid,args | awk '/ros2 launch mobile_robot|launch_multi\.sh/ && !/awk/ {print $1}'); do kill -KILL "$p" 2>/dev/null; done

  # [09-19] gz 서버(-s) 가 launcher 프로세스 그룹 밖에 남는 경우가 있었다 (S14 v2 뒤). 이름으로 마저 정리한다.
  for p in $(ps -eo pid,args | awk '/^ *[0-9]+ (gz sim|ruby .*gz sim)/ {print $1}'); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(ps -eo pid,args | awk '/^ *[0-9]+ (gz sim|ruby .*gz sim)/ {print $1}'); do kill -KILL "$p" 2>/dev/null; done

  # [09-20 CPU] ros2 launch 를 SIGKILL 하면 **자식 노드들이 고아로 남아 계속 돈다**(실측: 73분 된 노드 160개, CPU 60 % 상시 점유).
  # 런처만 죽이지 말고 이 워크스페이스에서 뜬 노드를 경로로 찾아 정리한다.
  # [10-08 W2 PV-PIP] path_validator overlay (/pv_fix_ws/install/, 계획의 #env PV_OVERLAY) 노드도 같은 방식으로 정리한다 — 빠지면 respawn 고아가 다음 판에 남는다.
  # [10-08 W2-L] 버그 재현 overlay (/pv_bug_ws/install/, op_w2L_*_bug 계획) 도 같은 규칙으로 정리한다.
  for p in $(ps -eo pid,args | awk -v re="$SIM_PROC_RE" '$0 ~ re && !/awk/ {print $1}'); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(ps -eo pid,args | awk -v re="$SIM_PROC_RE" '$0 ~ re && !/awk/ {print $1}'); do kill -KILL "$p" 2>/dev/null; done
  for p in $(ps -eo pid,args | awk '/gz topic -e|gz model -m/ && !/awk/ {print $1}'); do kill -KILL "$p" 2>/dev/null; done

  # [09-20] 하네스 파이썬(소스 경로라 /v2_ws/install/ 에 안 걸린다) 도 정리한다 — 릴레이가 남으면 다음 판이 포트 충돌로 죽는다.
  # [09-23] cmdvel_probe(후퇴 속도 명령 기록기) 추가 — 목록에 없어 판이 끝나도 5개가 계속 돌았다.
  for p in $(ps -eo pid,args | awk '/(fleet_relay_server|pose_logger|longrun_watch|sim_metrics_recorder|cmdvel_probe|costmap_probe|deviation_probe|neighbor_load|box_helper)\.py/ && !/awk/ {print $1}'); do kill -KILL "$p" 2>/dev/null; done
  # [11-05 롱런] run_ab.sh 가 PROC_WATCH=1 로 띄운 proc_watch 기록기 (표식 ": run_ab_proc_watch") — 손으로 중단한 뒤 폴더 없이 불러도
  #   남아서 옛 판 proc_watch.csv 에 다음 판 프로세스까지 써넣던 문제. chain_big.sh 가 직접 띄운 것 (표식 없음) 은 건드리지 않는다.
  for p in $(ps -eo pid,args | awk '/proc_watch\.py .*run_ab_proc_watch/ && !/awk/ {print $1}'); do kill -TERM "$p" 2>/dev/null; done

  # [09-23] gz 본체를 죽여도 **gz-transport 보조 프로세스가 남는다**(실측: 5개가 CPU ~9 % 상시 점유).
  # `gz sim` 이름에 안 걸려서 "잔여 0" 으로 보고됐지만 실제로는 돌고 있었다.
  for p in $(ps -eo pid,args | awk '/gz_transport_vendor|transport13\/gz-transport/ && !/awk/ {print $1}'); do kill -KILL "$p" 2>/dev/null; done

  # [09-23] 감시기(cpu_watch) 는 **여기서 죽이지 않는다.** 큐가 판 시작 전에 이 스크립트를 부르므로,
  # 여기서 죽이면 방금 띄운 감시기가 첫 판부터 사라진다(실측: 로그 0줄). 중복 방지는 **띄우는 쪽**에서 한다
  # (`--kill-watchers` 를 주면 여기서도 정리 — 세션을 끝낼 때만 쓴다).

  echo "잔여 netns $_LNS: $(sudo ip netns pids "$_LNS" 2>/dev/null | wc -l)"
  # [09-23] 이름 목록이 아니라 **실제 개수**로 검증한다. 검사 명령 자신(grep/awk/bash -c)은 빼야 한다 —
  # 안 빼면 늘 1~2 로 나와 "잔여 있음" 으로 오독한다.
  _left=$(ps -eo pid,args | awk -v re="$SIM_PROC_RE" '
    /awk|grep|[ ]bash -c|stop_multi\.sh/ {next}
    $0 ~ re {n++; next}
    /gz sim|gz_transport_vendor|fleet_relay_server\.py|cmdvel_probe\.py|costmap_probe\.py|deviation_probe\.py|pose_logger\.py|longrun_watch\.py|sim_metrics_recorder\.py|cpu_watch\.py|box_helper\.py/ {n++}
    END {print n+0}')
  echo "잔여 실험 프로세스: $_left"
  if [ "$_left" -gt 0 ]; then
    ps -eo pid,etime,args | awk -v re="$SIM_PROC_RE" '
      /awk|grep|[ ]bash -c|stop_multi\.sh/ {next}
      $0 ~ re {print "  " substr($0,1,88); next}
      /gz sim|gz_transport_vendor|cmdvel_probe\.py|costmap_probe\.py|deviation_probe\.py|fleet_relay_server\.py|cpu_watch\.py/ {print "  " substr($0,1,88)}'
  fi

  done
  exit 0
fi
ARG=$1
[ -z "$ARG" ] && { echo "(인자 없음 → --all: 표식 있는 판만 정리. 예전 gz 의 이름 기반 전수 정리는 --legacy-sweep)"; ARG=--all; }
if [ "$ARG" = "--all" ]; then
  RUNS=$(for p in $(isf_any_run_pids); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | sed -n 's/^ISF_RUN=//p'; done | sort -u)
else
  [ -d "$ARG" ] || { echo "폴더 없음: $ARG (모든 판은 --all)"; exit 2; }
  RUNS=$(cd "$ARG" && pwd)
fi

_run_netns () {   # $1 = 판 폴더 → 그 판의 netns 이름 (RUN_INFO), 없으면 이 백엔드 기본
  local n
  n=$(sed -n 's/^netns=\([^ ]*\) .*/\1/p' "$1/RUN_INFO" 2>/dev/null | tail -1)
  echo "${n:-$SIM_NETNS}"
}
_desc_pids () {   # 인자 PID 들의 자손 (표식 없는 것만) — /proc/*/stat 의 ppid 로
  local roots=" $* " p pp changed=1 out=" "
  [ -n "$*" ] || return 0
  local all; all=$(for p in /proc/[0-9]*; do p=${p#/proc/}; [ "$p" = "$$" ] && continue   # (이 정리 셸은 표식 판의 자식일 수 있다 — 빼고, 그 아래로 내려가지 않는다)
    pp=$(sed 's/.*) //' /proc/$p/stat 2>/dev/null | awk '{print $2}') && [ -n "$pp" ] && echo "$p $pp"; done)
  while [ $changed = 1 ]; do changed=0
    while read -r p pp; do
      case "$roots$out" in *" $pp "*) case "$roots$out" in *" $p "*) ;; *) out="$out$p "; changed=1;; esac;; esac
    done <<< "$all"
  done
  for p in $out; do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ISF_RUN=' || echo "$p"; done
}
_kill_run () {   # $1 = 판 폴더
  local D=$1 f p pg kit
  # Isaac 먼저 SIGINT (최대 25 s)
  kit=$(cat "$D/kit.pidnum" 2>/dev/null)
  if [ -n "$kit" ] && tr '\0' '\n' 2>/dev/null < /proc/$kit/environ | grep -qxF "ISF_RUN=$D"; then
    kill -INT "$kit" 2>/dev/null
    for _i in $(seq 1 25); do kill -0 "$kit" 2>/dev/null || break; sleep 1; done
  fi
  # 런처 (ros2 launch) 를 먼저 INT — 노드를 먼저 죽이면 launch 가 respawn 한다
  for p in $(isf_run_pids "$D"); do
    case "$(tr '\0' ' ' 2>/dev/null < /proc/$p/cmdline)" in *"ros2 launch"*) kill -INT "$p" 2>/dev/null;; esac
  done
  sleep 3
  for f in "$D"/*.pid; do
    [ -f "$f" ] || continue
    p=$(cat "$f"); pg=$(ps -o pgid= -p "$p" 2>/dev/null | tr -d ' ')
    # pid 가 재사용됐을 수 있다 — 표식이 맞을 때만
    if [ -n "$pg" ] && tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -qxF "ISF_RUN=$D"; then
      kill -TERM -"$pg" 2>/dev/null; echo "TERM pgid $pg ($(basename "$f"))"
    fi
  done
  # [S5 c3] 표식을 못 물려받은 자손 (gz-transport 보조 등, 설계 R2) 도 잡는다: 표식 프로세스의 ppid 사슬 아래
  local desc; desc=$(_desc_pids $(isf_run_pids "$D"))
  for p in $(isf_run_pids "$D") $desc; do kill -TERM "$p" 2>/dev/null; done
  sleep 5
  for p in $(isf_run_pids "$D") $desc; do kill -KILL "$p" 2>/dev/null; done
  rm -f "$D"/*.pid
}

NSS=""
for D in $RUNS; do
  echo "[$(date +%T)] 정리: $D"
  NSS="$NSS $(_run_netns "$D")"
  _kill_run "$D"
done
[ -n "$SIM_NETNS" ] && NSS="$NSS $SIM_NETNS"
NSS=$(echo $NSS | tr ' ' '\n' | grep . | sort -u)
# 릴레이 (netns, root). netns 는 남겨 둔다 (다음 판이 다시 쓴다; 지우려면 README 의 명령)
for ns in $NSS; do
  for p in $(sudo ip netns pids "$ns" 2>/dev/null); do sudo kill -TERM "$p" 2>/dev/null; done
done
sleep 1
for ns in $NSS; do
  for p in $(sudo ip netns pids "$ns" 2>/dev/null); do sudo kill -KILL "$p" 2>/dev/null; done
done

for ns in $NSS; do echo "잔여 netns $ns: $(sudo ip netns pids "$ns" 2>/dev/null | wc -l)"; done
_left=$(isf_any_run_pids | wc -l)
echo "잔여 판 프로세스 (ISF_RUN 표식): $_left"
if [ "$_left" -gt 0 ]; then
  for p in $(isf_any_run_pids); do ps -o pid=,etime=,args= -p "$p" | cut -c1-120 | sed 's/^/  /'; done
fi
exit 0
