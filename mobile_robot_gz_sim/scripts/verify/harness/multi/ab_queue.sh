#!/bin/bash
# [정책 A/B] 시나리오 여러 개를 차례로 돌린다. 한 줄 = 한 실행:
#   <폴더> <분> <POLICY(v1|v2|v2l: l=agent_layer 도 v2)> <MAP 또는 -> <CORRIDOR 또는 -> <LEADER_LIMIT 또는 -> -- <run_ab.sh 인자...>
#   LEADER_LIMIT=mid:v 이면 그 로봇에 velocity_modifier TYPE_SPEED_LIMIT v 를 스택 기동 105 s 뒤 건다 (S11B 선두).
#   bash ab_queue.sh <목록 파일> > queue.log
# 각 실행: run_ab.sh → 릴레이 기동 대기 → <분> 대기 → stop_ab.sh. 결과는 폴더별 ab_*.txt 대신 ab_compare.py 로 나중에 비교.
# [S5 c1 공통] gz·Isaac 이 같이 쓴다. P = mobile_robot_gz_sim (BT·월드), 정리는 stop_multi.sh <판> (ISF_RUN 표식만, 11-18 부터 이 큐의 판만 —
#   예전 gz 는 이름 기반 전수 정리), LEADER_LIMIT 도메인은 robots.json 값 (예전 gz 는 42+mid — F5).
H=$(cd "$(dirname "$0")" && pwd)
source "$H/paths.sh"
P=$SIM_PKG
[ -n "$SIM_ALIAS_USED" ] && echo "[$(date +%T)] [alias] ISF_*↔SIM_* 별칭:$SIM_ALIAS_USED"   # [S5 c4] 계획 #env 의 옛·새 이름
L=$1
# [11-18 점검] 정리는 이 큐가 띄운 판 폴더만 (_QDONE). 예전 'stop_multi.sh --all' 은 표식만 보지만 **다른 판의 표식도** 잡아,
#   다른 백엔드 판 (예: Isaac 판 도중 띄운 gz 큐) 을 run_ab 의 거부 검사보다 먼저 죽였다 (F9 의 남은 길). 다른 판 표식이 있으면 그 줄은 띄우지 않는다.
_QDONE=""
while read -r line; do
  [ -z "$line" ] && continue; case "$line" in \#*) continue;; esac
  set -- $line
  D=$1; MIN=$2; POL=$3; MAPV=$4; COR=$5; LIM=$6; shift 6; [ "$1" = "--" ] && shift
  echo "[$(date +%T)] ===== $D policy=$POL min=$MIN map=$MAPV corridor=$COR limit=$LIM"
  if [ "${SIM_DRY:-0}" != 1 ]; then   # [09-20] 판 시작 전 정리 (고아 노드가 남으면 CPU·측정이 오염된다). [S5 s5-0] dry 는 띄운 것이 없어 건너뜀
    for _pd in $_QDONE; do bash "$H/stop_multi.sh" "$_pd" >/dev/null 2>&1; done
    if [ -n "$(isf_any_run_pids)" ]; then
      mkdir -p "$D"; echo "다른 판의 표식 (ISF_RUN) 프로세스가 있어 띄우지 않음" > "$D/LAUNCH_FAILED"
      echo "[$(date +%T)] relay at FAILED — launch failed: 다른 판 표식 프로세스 $(isf_any_run_pids | wc -l) 개 → $D 건너뜀"
      echo "[$(date +%T)] done $D (launch failed)"; continue
    fi
    sleep 2
  fi
  _QDONE="$_QDONE $D"
  BTX=""; case "$POL" in
    *:bt3) BTX=$P/behavior_trees/moduler32_v2_exec2.xml; POL=${POL%:bt3};;  # :bt3 → 회복 **동작은 BT(현장 자산), 선택은 노드** (V2.6)
    *:bt2) BTX=$P/behavior_trees/moduler32_v2_exec.xml; POL=${POL%:bt2};;   # :bt2 → 실행 엔진 전용 BT (recovery 정책은 노드가)
    *:btt) BTX=$P/behavior_trees/moduler32_v2_yield_top.xml; POL=${POL%:btt};;   # [09-23] :btt → 후퇴 요청이 정지 분기를 선점(양보 진입 보장)
    *:btd) BTX=$P/behavior_trees/moduler32_v2_yield_top_dev6.xml; POL=${POL%:btd};;  # [09-23] :btd → :btt + max_deviation 1.6→6.0 (이웃을 우회하는 경로를 허용)
    *:btm) BTX=$P/behavior_trees/moduler32_v2_yield_mppi.xml; POL=${POL%:btm};;  # [09-22] :btm → MPPI 후퇴용(절단 2.0 m)
    *:bt) BTX=$P/behavior_trees/moduler32_v2_yield.xml; POL=${POL%:bt};;    # :bt → 양보 후퇴 분기 포함 BT
  esac
  DIL=""; case "$POL" in *%*) DIL=${POL##*%}; POL=${POL%\%*};; esac      # POLICY 칸 끝의 %0.10 → agent_layer dilation_m (v2l@cfg%0.10: % 를 먼저 자른다)
  CFG=""; case "$POL" in *@*) CFG=${POL#*@}; POL=${POL%@*};; esac    # POLICY 칸 v2l@/path/fleet.yaml 이면 그 설정으로
  LAY=""; case "$POL" in *l) LAY=v2; POL=${POL%l};; esac     # POLICY 칸에 v2l 이면 agent_layer 도 v2
  MASKV=""; case "$MAPV" in *+*) MASKV=${MAPV#*+}; MAPV=${MAPV%+*};; esac                     # MAP 칸: map.yaml[+mask.yaml]
  # CORRIDOR 칸: 폭 | net:<spec>(박스) | world:<spec>(전용 월드, map=gz 오프셋 0)
  ( export POLICY=$POL
    [ "$SIM_BACKEND" = gz ] && export GZ_GUI=${GZ_GUI:-False}      # [09-20 CPU] gz 기본은 GUI 없이 (센서는 유지). 보고 싶으면 GZ_GUI=True
    [ -n "$LAY" ] && export LAYER=$LAY
    [ "$MAPV" != "-" ] && export MAP=$MAPV
    [ -n "$MASKV" ] && export MASK=$MASKV
    [ -n "$CFG" ] && export FLEET_CFG=$CFG
    [ -n "$DIL" ] && export DILATION=$DIL
    [ -n "$BTX" ] && export BT_XML=$BTX
    case "$COR" in
      -) ;;
      net:*) export NETWORK=${COR#net:};;
      world:*) export WORLD=$P/worlds/net_${COR#world:}.sdf MAP_OFFSET="0 0";;
      *) export CORRIDOR=$COR;;
    esac
    bash "$H/run_ab.sh" "$D" "$@" | tail -1 )
  if [ "${SIM_DRY:-0}" = 1 ]; then   # [S5 s5-0] dry: run_ab 가 launch_multi 를 끝까지 돌렸다. 기다림·LEADER_LIMIT·정리 없음
    [ "$LIM" != "-" ] && echo "leader_limit $LIM (스택 기동 105 s 뒤 /velocity_modifier/control)" >> "$D/DRY_CMDS"
    echo "[$(date +%T)] dry done $D ($(grep -c . "$D/DRY_CMDS" 2>/dev/null || echo 0) 명령)"; continue
  fi
  if [ "$LIM" != "-" ]; then
    mid=${LIM%%:*}; v=${LIM##*:}
    ( sleep 105; sim_env_setup; source "$H/paths.sh"
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI
      export ROS_DOMAIN_ID=$(python3 -c "import json; print([r['domain'] for r in json.load(open('$D/robots.json'))['robots'] if r['mid'] == $mid][0])")
      for i in 1 2; do timeout 15 ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable /velocity_modifier/control \
          robot_interfaces/msg/ModifierControl "{command_type: 1, linear_value: $v, angular_value: 0.5}" >/dev/null 2>&1; sleep 20; done
      echo "[$(date +%T)] leader limit $LIM published" ) &
  fi
  # [10-30 이식] 기동 감시: 예전에는 '릴레이 관제 기동' 을 timeout 없이 기다려, launch_multi.sh 가 그 전에 끝나면
  #   (overlay·netns·sudo·경로 오류 등 exit 2~4) 큐 전체가 영원히 멈췄다. launcher 가 죽었거나 LAUNCH_WAIT_MAX (기본 1800 s)
  #   가 지나면 그 판을 실패로 남기고 (<판>/LAUNCH_FAILED, 'relay at FAILED' 줄 — run_plan 의 판 순서 세기는 그대로) 다음 줄로 간다.
  _lw0=$(date +%s); _lwhy=""
  until grep -q '릴레이 관제 기동' "$D/launch.log" 2>/dev/null; do
    _lp=$(cat "$D/launcher.pid" 2>/dev/null)
    if [ -n "$_lp" ] && ! kill -0 "$_lp" 2>/dev/null && ! grep -q '릴레이 관제 기동' "$D/launch.log" 2>/dev/null; then
      _lwhy="launcher 종료 ($(tail -1 "$D/launch.log" 2>/dev/null | cut -c1-160))"; break
    fi
    if [ $(( $(date +%s) - _lw0 )) -gt "${LAUNCH_WAIT_MAX:-1800}" ]; then _lwhy="기동 대기 ${LAUNCH_WAIT_MAX:-1800} s 초과"; break; fi
    sleep 10
  done
  if [ -n "$_lwhy" ]; then
    echo "$_lwhy" > "$D/LAUNCH_FAILED"
    echo "[$(date +%T)] relay at FAILED — launch failed: $_lwhy → $D 건너뜀"
    bash "$H/stop_multi.sh" "$D" >/dev/null 2>&1   # [11-18 점검] 이 판만 (예전 --all)
    # [11-05] PROC_WATCH=1 의 기록기 — 표식으로 이미 정리됐어야 하지만 pid 파일이 남았으면 끈다
    [ -f "$D/proc_watch.pid" ] && { kill -TERM "$(cat "$D/proc_watch.pid")" 2>/dev/null; rm -f "$D/proc_watch.pid"; }
    echo "[$(date +%T)] done $D (launch failed)"
    sleep 5; continue
  fi
  T=$(grep -o '\[[0-9:]*\] 릴레이 관제 기동' "$D/launch.log" | head -1 | tr -d '[]' | cut -d' ' -f1)
  echo "[$(date +%T)] relay at $T, running $MIN min"
  # [S5 a2 ← gz 11-05 롱런] 예전: END=$(date -d "$T" +%s)+MIN*60 — date -d 는 HH:MM:SS 를 늘 '오늘' 로 읽어, 릴레이가 자정 직전에 뜨고
  #   (기동은 10 s 마다 확인) 자정 뒤에 읽으면 T 가 '오늘 23:59' = 미래가 되어 판이 24 h 늘었다.
  #   릴레이 기동은 항상 과거이므로, 읽은 시각이 지금보다 60 s 넘게 뒤면 어제로 본다. T 를 못 읽으면 지금 시각.
  #   자정을 안 넘는 판은 END 가 예전과 같다.
  _now=$(date +%s); _t0=""
  [ -n "$T" ] && _t0=$(date -d "$T" +%s 2>/dev/null)          # (빈 T 를 date -d 에 주면 오늘 00:00 이 된다)
  [ -z "$_t0" ] && _t0=$_now
  [ "$_t0" -gt $((_now + 60)) ] && _t0=$((_t0 - 86400))
  END=$(( _t0 + MIN * 60 )); while [ $(date +%s) -lt $END ]; do sleep 20; done
  bash "$H/stop_ab.sh" "$D" | tail -1
  bash "$H/stop_multi.sh" "$D" >/dev/null 2>&1                 # [09-20] 판이 끝나면 전부 종료 (다음 실험에서 새로 켠다). [11-18 점검] 이 판만 (예전 --all)
  echo "[$(date +%T)] done $D"
  sleep 5
done < "$L"
echo "[$(date +%T)] ===== queue finished"
