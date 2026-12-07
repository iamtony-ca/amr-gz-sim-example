# run_sweep.sh / exp_params.sh 가 source 하는 공통 함수. 단독 실행용 아님.
#   harness_env            : ROS 환경 + 빈 ROS_DOMAIN_ID(91..95) 선택 -> DOM
#   harness_start MAP MASK LOG [launch 인자...] : 하네스 기동 (setsid 자기 프로세스 그룹) -> LPID, PGID
#   harness_stop           : 그 프로세스 그룹만 종료
# 주의: 에이전트 도구 (명령 한 번 끝나면 자식 프로세스를 정리하는 셸)는 호출이 끝날 때 남은 자식 프로세스를 정리하므로
#       하네스 기동·질의·종료를 한 번의 호출(한 스크립트) 안에서 끝내야 한다.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
HL_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

_domain_busy() {
  local d="$1" p
  for p in /proc/[0-9]*; do
    # ros2 CLI daemon 은 노드를 내지 않으므로 무시
    grep -q "ros2cli.daemon" "$p/cmdline" 2>/dev/null && continue
    { tr '\0' '\n' < "$p/environ"; } 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$d" && return 0
  done
  return 1
}

harness_env() {
  if [ -n "${SWEEP_DOMAIN:-}" ]; then
    DOM="$SWEEP_DOMAIN"
    if [ "$DOM" -lt 91 ] || [ "$DOM" -gt 95 ]; then echo "SWEEP_DOMAIN must be 91..95" >&2; return 2; fi
    if _domain_busy "$DOM"; then echo "[warn] ROS_DOMAIN_ID=$DOM already has processes" >&2; fi
  else
    DOM=""
    local d
    for d in 91 92 93 94 95; do if ! _domain_busy "$d"; then DOM="$d"; break; fi; done
    if [ -z "$DOM" ]; then echo "no free ROS_DOMAIN_ID in 91..95" >&2; return 2; fi
  fi
  set +u
  source /opt/ros/jazzy/setup.bash
  source ${WS}/install/setup.bash
  set -u
  export ROS_DOMAIN_ID="$DOM"
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml
  export RCUTILS_COLORIZED_OUTPUT=0
  export PYTHONUNBUFFERED=1
  [ -f "$HL_HERE/params/sweep_params.yaml" ] || python3 "$HL_HERE/make_params.py"
}

harness_start() {
  local map="$1" mask="$2" log="$3"; shift 3
  local bx by
  # map 중심을 base_link 로 (use_start=true 라 계획엔 무관, costmap 갱신용 TF 만 필요)
  read -r bx by < <(python3 - "$map" <<'EOF'
import sys, yaml, os
m = yaml.safe_load(open(sys.argv[1]))
d = open(os.path.join(os.path.dirname(sys.argv[1]), m['image']), 'rb').read().split(maxsplit=3)
w, h = int(d[1]), int(d[2]); r = m['resolution']; o = m['origin']
print(o[0] + w * r / 2, o[1] + h * r / 2)
EOF
)
  setsid nice -n 10 ros2 launch "$HL_HERE/sweep_harness.launch.py" map:="$map" mask:="$mask" \
    base_x:="$bx" base_y:="$by" "$@" > "$log" 2>&1 &
  LPID=$!
  sleep 0.5
  PGID=$(ps -o pgid= -p "$LPID" | tr -d ' ')
  echo "harness launch pid=$LPID pgid=$PGID domain=$DOM log=$log"
}

harness_stop() {
  [ -n "${PGID:-}" ] || return 0
  kill -INT -- "-$PGID" 2>/dev/null
  local i
  for i in $(seq 1 20); do kill -0 "$LPID" 2>/dev/null || break; sleep 0.5; done
  kill -KILL -- "-$PGID" 2>/dev/null
  echo "harness stopped (pgid=$PGID)"
  PGID=""
}
