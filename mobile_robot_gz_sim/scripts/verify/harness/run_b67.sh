#!/bin/bash
# B-6 / B-7 한 조건을 정해진 시간만큼 돌린다. 스택은 건드리지 않는다.
#   $1 라벨   $2 초   $3.. hold 지정 ("mid:x:y:status")
# 예) bash run_b67.sh A 1200 1:-11.95:-1.83:3 11:-1.0:-2.0:3
# [주의] set -u 를 쓰면 안 된다. ROS 의 setup.bash 가 미설정 변수를
# 참조해서 source 하는 순간 스크립트가 조용히 죽는다(로그도 안 남는다).
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
LABEL=$1; DUR=$2; shift 2
V=${SIM_V}
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source ${WS}/install/setup.bash >/dev/null 2>&1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${AMHS}/assets/dds/cyclonedds_participant.xml
export ROS_DOMAIN_ID=43

bash $V/harness/stopfleet.sh
HOLDARGS=""
# 인자에 ':' 가 5개면 roam(ID:X1:Y1:X2:Y2:SPEED), 아니면 hold(ID:X:Y[:STATUS])
for h in "$@"; do
  n=$(echo "$h" | tr -cd ':' | wc -c)
  if [ "$n" -ge 5 ]; then HOLDARGS="$HOLDARGS --roam $h"; else HOLDARGS="$HOLDARGS --hold $h"; fi
done

echo "[$(date +%T)] === $LABEL 시작 ($DUR s) hold:$* ==="
python3 $V/sim_metrics_recorder.py --out /tmp/b67_$LABEL.jsonl \
  > /tmp/b67_rec_$LABEL.log 2>&1 &
REC=$!
sleep 3
sudo -E ip netns exec fleet python3 $V/fake_fleet_server.py \
  --loops 0 --on-abort retry --neighbors --no-default-neighbors \
  --neighbor-hz 5 $HOLDARGS > /tmp/b67_fleet_$LABEL.log 2>&1 &
sleep "$DUR"
bash $V/harness/stopfleet.sh
sleep 2
kill $REC 2>/dev/null
echo "[$(date +%T)] === $LABEL 종료 ==="
