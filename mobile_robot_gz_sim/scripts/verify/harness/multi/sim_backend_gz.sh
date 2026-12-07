# [S5 c1 11-18] gz 백엔드 — paths.sh 가 SIM_BACKEND=gz 일 때 source 한다 (따로 부르지 않는다).
#   예전 gz 하네스 (이 폴더의 paths.sh·launch_multi.sh·run_ab.sh) 의 gz 전용 부분을 옮겼다. 동작은 예전과 같다.
#   월드 = ros2 launch mobile_robot_gz_sim gz_world.launch.py (도메인은 첫 로봇 것; gz transport 는 도메인과 무관), 12 s 기다림.
#   로봇 스택 = ros2 launch mobile_robot_gz_sim field_stack.launch.py. 환경 = /opt/ros/jazzy + $WS/install.
# 격리 [S5 c2] gz 구역: 도메인 170+i (170–189), winros 포트 6401+10i (≤ 6594), netns gzfleet (veth gzf-amr 10.251.0.15 <-> gzf-fleet 10.251.0.14),
#   GZ_PARTITION 기본 sim_<판 이름>_<pid> (비었을 때만). 예전 값 (도메인 43+i, 포트 5001+, netns fleet, 10.249.0.x) 은 sim_zone_check 가 거부한다.
#   Isaac 구역 (150–169 / 6101+ / isfleet / 10.250.0.x) 과 겹치지 않는다 → 같은 컨테이너에서 이름·포트가 부딪치지 않는다 (그래도 판은 하나씩).
SIM_SIMULATOR=gz
if [ -f "$WS/src/SYNC_INFO" ]; then SIM_RUNS=${SIM_RUNS:-$WS/results/gz_runs}   # sim_ws 스냅샷: 결과는 WS 안
else SIM_RUNS=${SIM_RUNS:-$SIM_WORK/sim_runs}; fi
SIM_MAPS_BIG=${SIM_MAPS_BIG:-$SIM_WORK/sim_maps_big}
SIM_OVERLAY_ROOT=${SIM_OVERLAY_ROOT:-$SIM_WORK}
SIM_BASE_DOMAIN=${SIM_BASE_DOMAIN:-170}
SIM_BASE_PORT=${SIM_BASE_PORT:-6401}
SIM_NETNS=${SIM_NETNS:-gzfleet}
SIM_VETH_AMR=${SIM_VETH_AMR:-gzf-amr}
SIM_VETH_FLEET=${SIM_VETH_FLEET:-gzf-fleet}
SIM_ROBOT_IP=${SIM_ROBOT_IP:-10.251.0.15}
SIM_SERVER_IP=${SIM_SERVER_IP:-10.251.0.14}
SIM_ZONE="170 189 6401 6594 10.251.0."   # 도메인 최소·최대, 포트 최소·최대, 서브넷 (sim_zone_check)
SIM_RUNINFO_TAG="harness=1103b"
SIM_BOOT_SEC=12
SIM_FIELD_LAUNCH=(mobile_robot_gz_sim field_stack.launch.py)

sim_env_setup () {
  source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
  source "$WS/install/setup.bash" >/dev/null 2>&1
  export DISPLAY=${DISPLAY:-:0}
}
sim_check () {
  local bad=0
  command -v gz >/dev/null 2>&1 || [ -x /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz ] || { echo "[paths] gz 명령이 없다 (gz Harmonic)"; bad=1; }
  return $bad
}
sim_code_md5 () {   # [S5 c1] gz 판도 code_md5 를 남긴다 (처음)
  echo "code_md5 launch_multi.sh=$(_isf_md5 "$SIM_H/launch_multi.sh") paths.sh=$(_isf_md5 "$SIM_H/paths.sh") sim_backend_gz.sh=$(_isf_md5 "$SIM_H/sim_backend_gz.sh") fleet_relay_server.py=$(_isf_md5 "$SIM_V/fleet_relay_server.py") field_stack.launch.py=$(_isf_md5 "$SIM_PKG/launch/field_stack.launch.py") simulation.launch.py=$(_isf_md5 "$SIM_PKG/launch/simulation.launch.py")"
}
sim_world_start () {   # $1 = 판 폴더
  local D=$1
  echo "[$(date +%T)] gz 월드 기동 (도메인 $FIRST_DOMAIN)"
  if [ "$_DRY" = 1 ]; then
    _dry "world ROS_DOMAIN_ID=$FIRST_DOMAIN ros2 launch mobile_robot_gz_sim gz_world.launch.py headless:=False ${GZ_GUI:+gui:=$GZ_GUI} ${WORLD:+world:=$WORLD}"
  else
    ROS_DOMAIN_ID=$FIRST_DOMAIN setsid nohup ros2 launch mobile_robot_gz_sim gz_world.launch.py \
        headless:=False ${GZ_GUI:+gui:=$GZ_GUI} ${WORLD:+world:=$WORLD} < /dev/null > "$D/world.log" 2>&1 &
    echo $! > "$D/world.pid"
    sleep 12
    # [S5 m] RTF 기록기 (gz stats 토픽 → rtf.log, 끝에 sim_stats.json; Isaac isaac_stats.json 과 같은 키). 표식·GZ_PARTITION 을 물려받는다
    setsid nohup python3 "$SIM_H/gz_rtf_logger.py" --dir "$D" --period "${SIM_RTF_PERIOD:-10}" < /dev/null > "$D/gz_rtf.err" 2>&1 &
    echo $! > "$D/gz_rtf.pid"
  fi
  [ "$_DRY" = 1 ] && _dry "gz_rtf python3 $SIM_H/gz_rtf_logger.py --dir $D --period ${SIM_RTF_PERIOD:-10}"
  echo "simulator=gz gui=${GZ_GUI:-default} rtf_log=gz_rtf_logger period=${SIM_RTF_PERIOD:-10}" >> "$D/RUN_INFO"
  return 0
}
sim_box_start () {   # [09-28 OP 검증] SIM_OPS=1 의 상자 도우미 (gz service)
  local D=$1
  if [ "$_DRY" = 1 ]; then echo "box_helper python3 $SIM_H/box_helper.py --dir $D --world ${BOX_WORLD:-corridor_net} --offset ${BOX_OFFSET:-0 0}" >> "$D/DRY_CMDS"; return; fi
  setsid nohup python3 "$SIM_H/box_helper.py" --dir "$D" --world "${BOX_WORLD:-corridor_net}" --offset ${BOX_OFFSET:-0 0} > "$D/box_helper.log" 2>&1 &
  echo $! > "$D/box_helper.pid"
}
sim_corridor_check () { return 0; }
sim_corridor_start () {   # CORRIDOR=<폭> → 월드 기동 20 s 뒤 박스 통로, NETWORK=<spec> (전용 월드 없을 때) → 통로망 박스
  local D=$1
  if [ "$_DRY" = 1 ]; then
    [ -n "$CORRIDOR" ] && echo "corridor python3 $SIM_H/build_corridor.py --width $CORRIDOR (20 s 뒤)" >> "$D/DRY_CMDS"
    [ -n "$NETWORK" ] && [ -z "$WORLD" ] && echo "network python3 $SIM_H/build_network.py --spec $NETWORK --gz (20 s 뒤)" >> "$D/DRY_CMDS"
    return 0
  fi
  if [ -n "$CORRIDOR" ]; then
    (sleep 20; python3 "$SIM_H/build_corridor.py" --width "$CORRIDOR") > "$D/corridor.log" 2>&1 &
  fi
  if [ -n "$NETWORK" ] && [ -z "$WORLD" ]; then   # 통로망을 박스로 (전용 월드 WORLD= 가 있으면 벽이 이미 월드에 있다)
    (sleep 20; python3 "$SIM_H/build_network.py" --spec "$NETWORK" --gz) > "$D/corridor.log" 2>&1 &
  fi
}
sim_pose_logger_start () {   # gz 참값 자세 (gz topic) → poses.log. 로봇 이름은 robots.json (예전: r1..rN 고정)
  local D=$1 RARGS=() n
  for n in $(python3 -c "import json; [print(r['name']) for r in json.load(open('$D/robots.json'))['robots']]"); do RARGS+=(--robot "$n"); done
  if [ "$_DRY" = 1 ]; then echo "pose_logger python3 $SIM_H/pose_logger.py --out $D/poses.log ${MAP_OFFSET:+--map-offset $MAP_OFFSET} ${RARGS[*]}" >> "$D/DRY_CMDS"; return; fi
  setsid nohup python3 "$SIM_H/pose_logger.py" --out "$D/poses.log" ${MAP_OFFSET:+--map-offset $MAP_OFFSET} "${RARGS[@]}" > "$D/pose_logger.err" 2>&1 &
  echo $! > "$D/pose_logger.pid"
}
sim_monitors_start () { :; }
sim_iso_env () {   # [S5 c2] run_ab 이 판 폴더를 정한 뒤 부른다. gz-transport 파티션 (월드·pose_logger·gz topic 이 같은 값을 물려받는다)
  local D=$1
  [ -n "$GZ_PARTITION" ] || export GZ_PARTITION="sim_$(basename "$D")_$$"
  echo "gz_partition=$GZ_PARTITION gz_ip=${GZ_IP:-unset}" >> "$D/RUN_INFO"
}
