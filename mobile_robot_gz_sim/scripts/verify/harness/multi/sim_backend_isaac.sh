# [S5 c1 11-18] Isaac 백엔드 — paths.sh 가 SIM_BACKEND=isaac 일 때 source 한다 (따로 부르지 않는다).
#   예전 Isaac 사본 (SR/isaac/harness/multi, SW 배포본 SW/harness/multi) 의 paths.sh·launch_multi.sh 월드 기동부를 옮겼다.
#   월드 = Isaac Sim 프로세스 1개 ($WS/isaac/run_fleet.sh). 로봇 스택 launch = $SIM_PKG/launch/field_stack.launch.py sim_backend:=isaac (S5 d1)
#   환경 = $WS/env.sh (ros2-jazzy ~/.bashrc 재현 + cyclone_prefix). env.sh 가 SIM_RUNS 를 다시 정하므로 그 뒤 paths.sh 를 한 번 더 읽는다.
# 격리 (gz·사용자 작업과 겹치지 않게): 도메인 150+i, winros 포트 6101+10i, netns isfleet (veth isf-amr 10.250.0.15 <-> isf-fleet 10.250.0.14)
SIM_SIMULATOR=isaac
SIM_LAUNCH=${SIM_LAUNCH:-$SIM_PKG/launch}   # [g2 11-18] 패키지 launch (예전 기본 $WS/harness/launch = 은퇴한 사본). sim_paths_print 에만 쓰인다
ISAAC_DIR=$WS/isaac
SIM_RUNS=${SIM_RUNS:-$WS/results/runs}
SIM_MAPS_BIG=${SIM_MAPS_BIG:-$WS/results/maps_big}
SIM_OVERLAY_ROOT=${SIM_OVERLAY_ROOT:-$WS/results/overlays}
export SIM_SCRIPTS_DIR      # preflight_amhs·audit_effective·launch 가 읽는다 (예전 Isaac paths.sh 와 같음)
ISF_BASE_DOMAIN=${ISF_BASE_DOMAIN:-${SIM_BASE_DOMAIN:-150}}
ISF_BASE_PORT=${ISF_BASE_PORT:-${SIM_BASE_PORT:-6101}}
ISF_NETNS=${ISF_NETNS:-isfleet}
ISF_VETH_AMR=${ISF_VETH_AMR:-isf-amr}
ISF_VETH_FLEET=${ISF_VETH_FLEET:-isf-fleet}
ISF_ROBOT_IP=${ISF_ROBOT_IP:-10.250.0.15}
ISF_SERVER_IP=${ISF_SERVER_IP:-10.250.0.14}
SIM_BASE_DOMAIN=$ISF_BASE_DOMAIN SIM_BASE_PORT=$ISF_BASE_PORT SIM_NETNS=$ISF_NETNS SIM_VETH_AMR=$ISF_VETH_AMR
SIM_VETH_FLEET=$ISF_VETH_FLEET SIM_ROBOT_IP=$ISF_ROBOT_IP SIM_SERVER_IP=$ISF_SERVER_IP
SIM_ZONE="150 169 6101 6294 10.250.0."   # [S5 c2] Isaac 구역: 도메인 최소·최대, 포트 최소·최대, 서브넷 (sim_zone_check)
SIM_RUNINFO_TAG="harness=1103b-isaac simulator=isaac"
SIM_BOOT_SEC=30
# [S5 d1] 로봇 스택 = 패키지 field_stack.launch.py sim_backend:=isaac (예전 SW/harness/launch/isaac_field_stack.launch.py 사본을 흡수).
#   스냅샷 src 의 파일을 경로로 부른다 (include 는 share 심링크 → 같은 src). SIM_LAUNCH 는 [g2] 패키지 launch 폴더 (판은 쓰지 않음)
SIM_FIELD_LAUNCH=("$SIM_PKG/launch/field_stack.launch.py" sim_backend:=isaac)

sim_env_setup () {   # ROS 환경. 부른 뒤 paths.sh 를 다시 source 한다 (env.sh 가 SIM_RUNS·MY_WS_DIR 를 정한다)
  source "$WS/env.sh" >/dev/null 2>&1
}
sim_check () {
  local bad=0
  [ -f "$WS/env.sh" ] || { echo "[paths] env.sh 없음: $WS/env.sh"; bad=1; }
  [ -x "$ISAAC_DIR/run_fleet.sh" ] || { echo "[paths] Isaac 실행기 없음: $ISAAC_DIR/run_fleet.sh"; bad=1; }
  case "$SIM_RUNS" in "$WS"/*) ;; *) echo "[paths] SIM_RUNS 가 WS 밖: $SIM_RUNS"; bad=1;; esac
  return $bad
}
sim_code_md5 () {   # RUN_INFO code_md5 줄 (예전 Isaac 키 + 이 파일. [d1] isaac_field_stack.launch.py → field_stack.launch.py·simulation.launch.py)
  echo "code_md5 run_fleet.py=$(_isf_md5 "$ISAAC_DIR/run_fleet.py") launch_multi.sh=$(_isf_md5 "$SIM_H/launch_multi.sh") paths.sh=$(_isf_md5 "$SIM_H/paths.sh") fleet_relay_server.py=$(_isf_md5 "$SIM_V/fleet_relay_server.py") field_stack.launch.py=$(_isf_md5 "$SIM_PKG/launch/field_stack.launch.py") simulation.launch.py=$(_isf_md5 "$SIM_PKG/launch/simulation.launch.py") sim_backend_isaac.sh=$(_isf_md5 "$SIM_H/sim_backend_isaac.sh")"
}
# 월드 = Isaac Sim. 로봇 모델 스폰·센서·DiffDrive·/clock·참값 자세 (poses.log)·상자 요청 (box_req_*.json) 까지 이 한 프로세스가 맡는다.
#   도메인은 robots.json 의 로봇별 값. ISAAC_ARGS 로 run_fleet.py 인자를 더 줄 수 있다 (예: "--threads 2" 또는 "--imu-hz 0").
#   $1 = 판 폴더. rc 6 = 기동 실패 (부른 쪽이 exit 6). dry 면 명령 줄만.
sim_world_start () {
  local D=$1 _t0
  _ISAAC_EXTRA=()
  [ -n "$WORLD" ] && _ISAAC_EXTRA+=(--world-sdf "$WORLD")
  [ -n "$MAP_OFFSET_X" ] && _ISAAC_EXTRA+=(--map-offset "$MAP_OFFSET_X" "${MAP_OFFSET_Y:-0}")
  if [ -n "${SIM_CMD_TIMEOUT:-}" ]; then _ISAAC_EXTRA+=(--cmd-topic cmd_vel_wd)   # [N12 12-07] cmd_watchdog 출력 (launch_multi 가 검사·export, 끔이면 unset)
  else [ "$ISF_M_PLC" = "emu" ] && _ISAAC_EXTRA+=(--cmd-topic cmd_vel_plc); fi   # [reconcile 11-06] ROS 측 (.strip().lower()) 과 같은 판정
  _ISAAC_EXTRA+=("${ISF_M_ARGS[@]}")      # [integ] 모드 인자 (기본값이면 비어 있다)
  [ "${SIM_CARTO_TF:-}" = field ] && _ISAAC_EXTRA+=(--no-odom-tf --odom-child-frame base_link)   # [F29 11-23] launch_multi 가 검사·export (끔이면 unset → 인자 없음). modes 줄에는 안 넣는다 (P2L 과 같음)
  echo "[$(date +%T)] Isaac 월드 기동 (robots.json 도메인, ${_ISAAC_EXTRA[*]} $ISAAC_ARGS)"
  if [ "$_DRY" = 1 ]; then
    _dry "world CYCLONEDDS_URI_FIELD=$CYCLONEDDS_URI $ISAAC_DIR/run_fleet.sh --robots-json $D/robots.json --pose-log $D/poses.log --pose-jsonl $D/poses_isaac.jsonl --box-dir $D --stats-out $D/isaac_stats.json ${_ISAAC_EXTRA[*]} $ISAAC_ARGS"
    _KIT=dry
  else
    CYCLONEDDS_URI_FIELD="$CYCLONEDDS_URI" setsid nohup "$ISAAC_DIR/run_fleet.sh" --robots-json "$D/robots.json" \
        --pose-log "$D/poses.log" --pose-jsonl "$D/poses_isaac.jsonl" --box-dir "$D" --stats-out "$D/isaac_stats.json" \
        "${_ISAAC_EXTRA[@]}" $ISAAC_ARGS < /dev/null > "$D/world.log" 2>&1 &
    echo $! > "$D/world.pid"
    _t0=$(date +%s)
    until grep -q '^\[fleet\] RTF' "$D/world.log" 2>/dev/null; do
      if ! kill -0 "$(cat "$D/world.pid")" 2>/dev/null; then echo "[$(date +%T)] Isaac 이 기동 중 죽었다 — 중단:"; tail -5 "$D/world.log"; return 6; fi
      if [ $(( $(date +%s) - _t0 )) -gt ${ISAAC_BOOT_MAX:-240} ]; then echo "[$(date +%T)] Isaac 기동 ${ISAAC_BOOT_MAX:-240} s 초과 — 중단"; bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; return 6; fi
      sleep 2
    done
    _KIT=$(grep -o 'pid [0-9]*' "$D/world.log" | head -1 | awk '{print $2}')
    echo "$_KIT" > "$D/kit.pidnum"     # (.pid 가 아니다 — stop_multi 가 pgid 로 죽이는 world.pid 와 같은 그룹)
    echo "[$(date +%T)] Isaac 준비 ($(( $(date +%s) - _t0 )) s, kit pid $_KIT): $(grep '^\[fleet\] RTF' "$D/world.log" | head -1 | cut -c1-160)"
  fi
  echo "simulator=isaac kit_pid=$_KIT isaac_args=${_ISAAC_EXTRA[*]} $ISAAC_ARGS" >> "$D/RUN_INFO"
  grep -m1 '^\[fleet\] model' "$D/world.log" 2>/dev/null | cut -d';' -f1 | sed 's/^\[fleet\] /resolved /' >> "$D/RUN_INFO"   # [reconcile 11-06] run_fleet 이 실제로 고른 rockers/visual/scanband
  return 0
}
# run_ab 훅. poses.log 는 Isaac 이 참값으로 쓴다 (pose_logger.py 대체), box_helper.py 대신 run_fleet --box-dir 가 box_req_*.json 을 처리한다
sim_box_start () { :; }
sim_corridor_check () {   # gz service 로 박스를 놓는 CORRIDOR / NETWORK(박스) 는 Isaac 판에 없다 (전용 월드 world:<spec> 만)
  if [ -n "$CORRIDOR" ] || { [ -n "$NETWORK" ] && [ -z "$WORLD" ]; }; then
    echo "CORRIDOR/NETWORK (gz 박스 통로) 는 Isaac 판에서 지원하지 않는다 — world:<spec> 전용 월드를 쓸 것"; return 4
  fi
}
sim_corridor_start () { :; }
sim_pose_logger_start () { :; }
sim_iso_env () { :; }
sim_monitors_start () {   # 호스트 리소스 감시 (res_monitor.py; /proc/stat 는 호스트 전체) → 판 폴더
  local D=$1
  if [ "$_DRY" = 1 ]; then echo "res_monitor python3 $SIM_H/res_monitor.py --out $D/res_monitor.log" >> "$D/DRY_CMDS"; return; fi
  setsid nohup python3 "$SIM_H/res_monitor.py" --out "$D/res_monitor.log" > "$D/res_monitor.err" 2>&1 &
  echo $! > "$D/res_monitor.pid"
}
