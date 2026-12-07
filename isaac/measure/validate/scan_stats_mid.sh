#!/bin/bash
# [isaac_fleet_ws validate] 컨테이너 안: 판 <D> 의 릴레이 기동 후 <DELAY> s 에 로봇마다 scan_stats.py 20 s (isaac/tools, 읽기만).
#   bash scan_stats_mid.sh <판 폴더> [DELAY=240]
D=${1:?run}; DELAY=${2:-240}
WS=${MY_WS_DIR:-$(cd "$(dirname "$0")/../.." && pwd)}   # [S4h-c] 예전 isaac_fleet_ws 고정
source "$WS/env.sh" >/dev/null 2>&1
T0=$(date +%s)
until [ -f "$D/relay.log" ]; do sleep 5; [ $(( $(date +%s) - T0 )) -gt 3000 ] && exit 1; done
sleep "$DELAY"
while read -r name dom; do
  ROS_DOMAIN_ID=$dom timeout 60 python3 "$WS/isaac/tools/scan_stats.py" --sec 20 --json "$D/scan_stats_$name.json" > /dev/null 2>&1
done < <(python3 -c "import json; [print(r['name'], r['domain']) for r in json.load(open('$D/robots.json'))['robots']]")
