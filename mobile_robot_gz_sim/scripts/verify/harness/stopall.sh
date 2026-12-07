#!/bin/bash
# v2_ws 스택 + 관제 시뮬레이터 정리.
# 주의: 관제는 netns 안에서 root 로 돌아 cwd 필터에 안 걸린다. 경로로 따로 잡는다.
# [함정] $$ 만 빼면 모자란다. 이 스크립트를 부른 셸의 **명령줄**에도
# 같은 경로 문자열이 들어 있으면 그 셸까지 죽여서 exit 144 가 난다
# (실제로 두 번 당했다). 조상 프로세스를 전부 제외한다.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
ancestors() {
  local p=$$
  while [ "$p" -gt 1 ]; do
    echo "$p"
    p=$(awk '{print $4}' /proc/$p/stat 2>/dev/null) || break
    [ -z "$p" ] && break
  done
}
SAFE="$(ancestors | tr '\n' '|')0"
ME=$$
ws_targets() {
  ps -eo pid,args --no-headers \
    | grep -E 'install/[a-z_0-9]+/lib/|gz sim|field_stack\.launch|sim_metrics_recorder|parameter_bridge|robot_state_publisher' \
    | grep -v ' grep ' | awk -v safe="$SAFE" '$1 !~ "^("safe")$" {print $1}' \
    | while read p; do
        c=$(readlink /proc/$p/cwd 2>/dev/null)
        case "$c" in ${WS}*) echo "$p";; esac
      done
}
fleet_targets() {
  ps -eo pid,args --no-headers \
    | grep -E 'v2_ws/src/amr-gz-sim-example/.*(fake_fleet_server|soak_scenario|wiggle_box)' \
    | grep -v ' grep ' | awk -v safe="$SAFE" '$1 !~ "^("safe")$" {print $1}'
}
for sig in TERM TERM KILL; do
  P="$(ws_targets) $(fleet_targets)"
  [ -z "$(echo $P)" ] && break
  echo "$P" | xargs -r sudo -n kill -$sig 2>/dev/null
  echo "$P" | xargs -r kill -$sig 2>/dev/null
  sleep 5
done
echo "잔여 ws=$(ws_targets | wc -l)  fleet=$(fleet_targets | wc -l)"
