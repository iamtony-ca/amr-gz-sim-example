#!/bin/bash
# [정책 A/B] 한 번의 실행 = 로봇 설정 생성 + 월드/스택/릴레이 기동 + 참값 자세 기록 + 잼/충돌 감시 + 로봇별 이벤트 기록기.
#   POLICY=v1|v2 [MAP=...] [CORRIDOR=2.0 | NETWORK=ring8] bash run_ab.sh <출력 폴더> --robot MID:X:Y:YAW ... -- <릴레이 인자 (--wp/--route/...)>
#   CORRIDOR=<폭> 을 주면 월드 기동 20 s 뒤 build_corridor.py 로 박스 통로를 놓는다 (MAP 은 bake_corridor_map.py 결과를 같이 줄 것; gz 만)
# 정리는 stop_ab.sh <폴더>. 비교는 ab_compare.py <v1 폴더> <v2 폴더> --minutes 15.
# [주의] set -u 금지 (ROS setup.bash)
# [S5 c1 공통] gz·Isaac 이 이 파일 하나를 쓴다. 백엔드 (SIM_BACKEND, paths.sh) 마다 다른 것은 sim_backend_<값>.sh 훅:
#   환경 (sim_env_setup), 도메인·포트·IP (SIM_BASE_*), 상자 도우미·통로 (gz 만), 참값 자세 (gz pose_logger / Isaac 은 월드가 직접),
#   res_monitor (Isaac 만). 공통: 모든 프로세스에 ISF_RUN 표식, 기록기 도메인은 robots.json 값 (예전 gz 는 42+i 고정 — F5),
#   기록기 출력 r<mid>.jsonl (RUN_INFO rec_by=mid).
D=$1; shift
H=$(cd "$(dirname "$0")" && pwd)
source "$H/paths.sh"
sim_paths_check || exit 2
V=$SIM_V
ROBOTS=(); while [ $# -gt 0 ] && [ "$1" != "--" ]; do ROBOTS+=("$1"); shift; done
[ "$1" = "--" ] && shift
if [ -n "$(isf_any_run_pids)" ]; then
  echo "이미 실행 중인 판 프로세스가 있다 (ISF_RUN 표식). stop_ab.sh <폴더> 로 먼저 정리할 것"; exit 3
fi
if [ "$SIM_BACKEND" = gz ] && ps -eo args | grep -q -E '^(gz sim|/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch)'; then
  echo "이미 실행 중인 gz/launch 가 있다 (표식 없는 것 포함). stop_ab.sh 로 먼저 정리할 것"; exit 3   # (예전 gz 검사 그대로)
fi
if [ "${SIM_DRY:-0}" = 1 ] && [ -f "$D/RUN_INFO" ]; then   # [S5 s5-0] dry 는 실제 판 폴더에 쓰지 않는다 (11-18 사고)
  echo "dry 인데 판 폴더에 이미 RUN_INFO 가 있다 (실제 판?): $D — 중단"; exit 2
fi
sim_corridor_check || exit $?
mkdir -p "$D"; D=$(cd "$D" && pwd)
export ISF_RUN="$D" SIM_RUN="$D"
_DRY=0; [ "${SIM_DRY:-0}" = 1 ] && _DRY=1
sim_env_setup; source "$H/paths.sh"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI
# [O32 12-07] 예전: '... | tail -1' 이라 gen_robot_cfg 실패 rc 를 버렸다 (S9 남은 문제 8). 성공이면 출력은 같다 (마지막 줄)
_GRC=$(python3 "$H/gen_robot_cfg.py" --out "$D" ${MAP_OFFSET:+--map-offset $MAP_OFFSET} \
    --base-domain $SIM_BASE_DOMAIN --base-port $SIM_BASE_PORT --robot-ip $SIM_ROBOT_IP --server-ip $SIM_SERVER_IP "${ROBOTS[@]}") \
  || { echo "${_GRC}"; echo "[$(date +%T)] gen_robot_cfg.py 실패 — 중단"; exit 2; }
echo "${_GRC##*$'\n'}"
if [ -n "$MAP_OFFSET" ]; then read -r MAP_OFFSET_X MAP_OFFSET_Y <<< "$MAP_OFFSET"; export MAP_OFFSET_X MAP_OFFSET_Y; fi   # (set -- 로 하면 "$@"(릴레이 인자) 가 지워진다 — 09-19 사고)
N=$(python3 -c "import json,sys; print(len(json.load(open('$D/robots.json'))['robots']))")
echo "policy=${POLICY:-v1} layer=${LAYER:-v1} world=${WORLD:-depot} map=${MAP:-default} mask=${MASK:-none} fleet_cfg=${FLEET_CFG:-default} corridor=${CORRIDOR:-${NETWORK:-none}} robots=$N safety_plc=${SIM_SAFETY_PLC:-stub} lidar_noise=${SIM_LIDAR_NOISE:-0.01} lidar_res=${SIM_LIDAR_RES:-0.01} diffdrive=v1.0,w2.0,acc+0.5/-2.1,w+1.90/-7.98(roboteq) $SIM_RUNINFO_TAG field_map_res=${FIELD_MAP_RES:-0.05} localization=${SIM_LOCALIZATION:-amcl}" > "$D/RUN_INFO"; date +%T > "$D/START"
# [11-05 이식] 로그 시각 (날짜 없는 HH:MM:SS) 은 이 셸의 TZ 다. 다른 TZ 에서 분석하면 run_tz.py 가 이 줄을 보고 맞춘다.
echo "run_tz=$(date +%Z) run_utc_offset=$(date +%z) tz_env=${TZ:-unset}" >> "$D/RUN_INFO"
# [S5 c1] 백엔드와 근거 (E 환경 / P 계획 / M Isaac 전용 모드), 기록기 번호 규칙 (분석 도구 pf_gate 등이 읽는다 — b2)
echo "backend=$SIM_BACKEND from=$SIM_BACKEND_FROM" >> "$D/RUN_INFO"
echo "rec_by=mid" >> "$D/RUN_INFO"
# [S9 항목 1] 로봇 등록 출처 (현장 default + delta = compose, 또는 SIM_COMMON_AMMR) 한 줄: gen_robot_cfg.py 가 <판>/common_ammr_composed.yaml 머리에 쓴 것
sed -n 's/^# RUNINFO //p' "$D/common_ammr_composed.yaml" >> "$D/RUN_INFO" 2>/dev/null
sim_iso_env "$D"   # [S5 c2] gz: GZ_PARTITION (비었으면 sim_<판>_<pid>) 와 RUN_INFO gz_partition 줄. Isaac: 없음
# [09-28 OP 검증] SIM_OPS=1 이면 운영 흉내 부속을 켠다 (기본 꺼짐 — 예전 판과 같게 돈다):
#   도킹 흉내 노드(field_stack 이 SIM_DOCK_FLAG_DIR 를 본다), 기록기의 기동 신호 파일 man_<mid>, 상자 도우미 (gz: box_helper.py, Isaac: 월드가 직접)
if [ -n "$SIM_OPS" ]; then
  export SIM_DOCK_FLAG_DIR="$D"
  echo "ops=1 box_world=${BOX_WORLD:-corridor_net} nav_stuck_timeout=${SIM_NAV_STUCK_TIMEOUT:-yaml}" >> "$D/RUN_INFO"
  sim_box_start "$D"
fi
_recorders () {   # $1 = dry 이면 명령 줄만. 기록기 도메인 = robots.json (F5), 출력 r<mid>.jsonl
  python3 -c "import json; [print(r['mid'], r['domain']) for r in json.load(open('$D/robots.json'))['robots']]" | while read -r mid dom; do
    if [ "$1" = dry ]; then echo "recorder r$mid ROS_DOMAIN_ID=$dom python3 $V/sim_metrics_recorder.py --out $D/r$mid.jsonl ${SIM_OPS:+--signal-file $D/man_$mid}"; continue; fi
    ROS_DOMAIN_ID=$dom setsid nohup python3 "$V/sim_metrics_recorder.py" --out "$D/r$mid.jsonl" ${SIM_OPS:+--signal-file "$D/man_$mid"} > "$D/rec_r$mid.log" 2>&1 &
    echo $! > "$D/rec_r$mid.pid"
  done
}
if [ $_DRY = 1 ]; then
  # [S5 s5-0] dry: launch_multi 를 앞에서 끝까지 돌린다 (띄우는 것 없음). 감시·기록기는 명령 줄만 <판>/DRY_CMDS 로
  date "+%F %T" > "$D/DRY_MARK"
  bash "$H/launch_multi.sh" "$D" "$@" > "$D/launch.log" 2>&1; _rc=$?
  sim_corridor_start "$D"; sim_pose_logger_start "$D"
  { echo "watch python3 $H/longrun_watch.py $D"; _recorders dry
    [ "${PROC_WATCH:-0}" = "1" ] && echo "proc_watch python3 $V/bigmap_1009/proc_watch.py --out $D/proc_watch.csv --period ${PROC_WATCH_PERIOD:-60}"
    [ "${GCM_PROBE:-0}" = "1" ] && echo "gcm_probe python3 $H/experiments/global_costmap_probe.py --run-dir $D $GCM_PROBE_ARGS (robots.env 도메인마다)"
  } >> "$D/DRY_CMDS"
  sim_monitors_start "$D"
  [ "${PROC_WATCH:-0}" = "1" ] && echo "proc_watch=1 period=${PROC_WATCH_PERIOD:-60} min_avail_gb=${PROC_WATCH_MIN_GB:-0}" >> "$D/RUN_INFO"
  [ "${SIM_LONGRUN_QUIET:-0}" = "1" ] && echo "longrun_quiet=1 (winros_bridge log-level warn)" >> "$D/RUN_INFO"
  [ "${GCM_PROBE:-0}" = "1" ] && echo "gcm_probe=1 md5=$(md5sum < "$H/experiments/global_costmap_probe.py" | cut -c1-8) args=${GCM_PROBE_ARGS:-none}" >> "$D/RUN_INFO"
  echo "[$(date +%T)] dry 끝 (launch_multi rc $_rc) → $D/DRY_CMDS"; exit $_rc
fi
setsid nohup bash "$H/launch_multi.sh" "$D" "$@" > "$D/launch.log" 2>&1 &
echo $! > "$D/launcher.pid"
sim_corridor_start "$D"
sim_pose_logger_start "$D"
setsid nohup python3 "$H/longrun_watch.py" "$D" > "$D/watch.out" 2>&1 &
echo $! > "$D/watch.pid"
sim_monitors_start "$D"
# [11-05 롱런] PROC_WATCH=1 이면 프로세스별 CPU·RSS 기록기 (verify/bigmap_1009/proc_watch.py) 를 붙인다 → $D/proc_watch.csv.
#   기본 꺼짐 — 예전 계획은 그대로 돈다. 계획 파일에서 "#env PROC_WATCH=1". 표본 주기 PROC_WATCH_PERIOD (기본 60 s, /proc 한 바퀴라 가볍다).
#   메모리 안전장치 (MemAvailable < PROC_WATCH_MIN_GB GB 면 ALERT 줄을 쓰고 기록을 멈춤) 는 기본 0 = 끔 — 판은 멈추지 않는다
#   (멈추게 하려면 직접 --stop-cmd 를 붙일 것). 분석: rss_trend.py <판> (analyze_run.sh 가 60 분 넘는 판에 붙인다). 정리는 stop_ab.sh.
#   [S5 c1] Isaac 판도 쓸 수 있다 (예전 Isaac 사본에는 없었다). 표식 ISF_RUN 을 물려받는다.
if [ "${PROC_WATCH:-0}" = "1" ]; then
  setsid nohup python3 "$V/bigmap_1009/proc_watch.py" --out "$D/proc_watch.csv" --period "${PROC_WATCH_PERIOD:-60}" \
      --min-avail-gb "${PROC_WATCH_MIN_GB:-0}" --stop-cmd ": run_ab_proc_watch" < /dev/null > "$D/proc_watch.out" 2>&1 &
  #   [11-05 fix] --stop-cmd ": run_ab_proc_watch" 는 아무 일도 안 하는 표식 (stop_multi.sh --legacy-sweep 가 이 이름으로 찾는다)
  echo $! > "$D/proc_watch.pid"
  echo "proc_watch=1 period=${PROC_WATCH_PERIOD:-60} min_avail_gb=${PROC_WATCH_MIN_GB:-0}" >> "$D/RUN_INFO"
fi
# [11-05 롱런] SIM_LONGRUN_QUIET=1 이면 field_stack 이 winros_bridge 로그를 WARN 이상만 남긴다 (r<N>.log 의 약 60 %, 분석 도구는 안 읽음).
[ "${SIM_LONGRUN_QUIET:-0}" = "1" ] && echo "longrun_quiet=1 (winros_bridge log-level warn)" >> "$D/RUN_INFO"
cd "$WS"
_recorders
# [10-08 W2] GCM_PROBE=1 이면 로봇마다 global costmap probe (path_validator M-6 self footprint 버그 계측) 를 붙인다.
#   기본 꺼짐 — 예전 계획은 그대로 돈다. 계획 파일에서 "#env GCM_PROBE=1" (추가 인자는 "#env GCM_PROBE_ARGS=--crop 8" 처럼).
#   출력 $D/gcm_probe/<name>.jsonl + $D/gcm_probe/<name>/d*.{npy,pgm,json}. pid 파일은 stop_multi.sh 가 pgid 로 정리한다.
#   costmap 이 오기 전에 떠도 된다 (--start-timeout 900 s 동안 기다리고, costmap 이 60 s 끊기면 스스로 끝난다).
if [ "${GCM_PROBE:-0}" = "1" ]; then
  # [10-08 16:10 수정] robots.env 는 뒤에 뜨는 launch_multi.sh 가 만든다 — 예전엔 이 자리에서 읽어 probe 가 하나도 안 떴다
  #   (op_w2_0[245]_pv[AB]). 백그라운드에서 robots.env 가 생길 때까지 (최대 180 s) 기다린 뒤 띄운다.
  ( for _w in $(seq 1 180); do [ -s "$D/robots.env" ] && break; sleep 1; done
    while read -r mid name prefix domain rest; do
      [ -n "$domain" ] || continue
      ROS_DOMAIN_ID=$domain setsid nohup python3 "$H/experiments/global_costmap_probe.py" --run-dir "$D" --robot "$name" \
          $GCM_PROBE_ARGS < /dev/null > "$D/gcm_probe_$name.err" 2>&1 &
      echo $! > "$D/gcm_probe_$name.pid"
    done < "$D/robots.env" ) > /dev/null 2>&1 &
  echo "gcm_probe=1 md5=$(md5sum < "$H/experiments/global_costmap_probe.py" | cut -c1-8) args=${GCM_PROBE_ARGS:-none}" >> "$D/RUN_INFO"
fi
echo "[$(date +%T)] 기동 중 (policy ${POLICY:-v1}, 로봇 $N 대, $SIM_BACKEND). 릴레이는 약 $(($SIM_BOOT_SEC + 20 * N + 60)) s 뒤. 로그 $D/launch.log"
