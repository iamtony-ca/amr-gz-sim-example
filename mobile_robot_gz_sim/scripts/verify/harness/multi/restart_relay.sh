#!/usr/bin/env bash
# 스택은 그대로 두고 릴레이 관제만 바꿔 띄운다 (경로·waypoint 만 다른 시나리오로 넘어갈 때).
#   bash restart_relay.sh <dir> [--wp ... --route ... --loops 0]
# 로그는 <dir>/relay.log 에 이어 쓴다 (--since 로 구분). 이전 로봇 상태는 reset 으로 정리한다.
D=$1; shift
[ -f "$D/robots.json" ] || { echo "robots.json 없음: $D"; exit 2; }
source "$(cd "$(dirname "$0")" && pwd)/paths.sh"    # [10-30 이식] 예전: V 고정 경로
V=$SIM_V
# [S5 b2 F7] 이 하네스의 netns (Isaac paths.sh: ISF_NETNS=isfleet, 공통 하네스 뒤: SIM_NETNS). 예전에는 늘 fleet (gz 것) 이라
#   Isaac 판에서 부르면 gz 판의 릴레이를 죽이고 그 안에서 새 릴레이를 띄웠다
NS=${SIM_NETNS:-${ISF_NETNS:-fleet}}
for p in $(sudo ip netns pids $NS 2>/dev/null); do sudo kill -TERM "$p" 2>/dev/null; done
sleep 3
for p in $(sudo ip netns pids $NS 2>/dev/null); do sudo kill -KILL "$p" 2>/dev/null; done
echo "[$(date +%T)] ===== 릴레이 재기동 $* =====" >> "$D/relay.log"
sudo -E ip netns exec $NS setsid nohup python3 -B "$V/fleet_relay_server.py" \
    --robots "$D/robots.json" --reset-first "$@" < /dev/null >> "$D/relay.log" 2>&1 &
sleep 2; echo "[$(date +%T)] 릴레이 재기동 (netns pids: $(sudo ip netns pids $NS 2>/dev/null | wc -l))"
