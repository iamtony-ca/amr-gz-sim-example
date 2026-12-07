#!/bin/bash
# 관제 시뮬레이터만 내린다. 스택(gz/nav2)은 그대로 둔다 -
# B-6/B-7 처럼 조건만 바꿔 여러 번 돌릴 때 스택을 다시 띄우면
# 조건이 달라져 비교가 안 된다.
# 주의: pkill -f 를 쓰면 자기 자신도 매칭돼 셸이 죽는다(exit 144).
# [함정] $$ 만 빼면 모자란다. 이 스크립트를 부른 셸의 **명령줄**에도
# 같은 경로 문자열이 들어 있으면 그 셸까지 죽여서 exit 144 가 난다
# (실제로 두 번 당했다). 조상 프로세스를 전부 제외한다.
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
targets() {
  ps -eo pid,args --no-headers \
    | grep -E 'v2_ws/src/amr-gz-sim-example/.*(fake_fleet_server|soak_scenario|wiggle_box)' \
    | grep -v ' grep ' | awk -v safe="$SAFE" '$1 !~ "^("safe")$" {print $1}'
}
for sig in TERM TERM KILL; do
  P="$(targets)"
  [ -z "$(echo $P)" ] && break
  echo "$P" | xargs -r sudo -n kill -$sig 2>/dev/null
  echo "$P" | xargs -r kill -$sig 2>/dev/null
  sleep 3
done
echo "잔여 fleet=$(targets | wc -l)"
