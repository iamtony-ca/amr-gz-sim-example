#!/bin/bash
# [10-09 W1 큰 지도 확장 시험] op_big_s0..s3 — 판마다 proc_watch (노드별 CPU·RSS, 메모리 안전장치) + probe (clear·계획 시간), 관문·간격 요약.
#   bash chain_big.sh [계획 ...] > chain_big.log 2>&1      (기본 op_big_s0 op_big_s1 op_big_s2 op_big_s3)
# [규칙] 판이 도는 중에는 이 파일·계획·도구를 편집하지 않는다.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../../paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
V=${SIM_V}
H=$V/harness/multi; B=$V/bigmap_1009; G=$H/experiments/pf_gate.py; S=${SIM_RUNS}
source /opt/ros/jazzy/setup.bash; source ${WS}/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=${CYCLONEDDS_URI:-${AMHS}/assets/dds/cyclonedds_participant.xml}
export PYTHONDONTWRITEBYTECODE=1
log() { echo "[$(date +%T)] $*"; }
cd $H
PLANS=("$@"); [ ${#PLANS[@]} -eq 0 ] && PLANS=(op_big_s0 op_big_s1 op_big_s2 op_big_s3)
for p in "${PLANS[@]}"; do
  if ps -eo args | grep -v grep | grep -q "gz sim -r\|fleet_relay_server.py"; then log "잔여 sim 프로세스 — 중단"; exit 1; fi
  log "===== $p 시작 (map $(grep -v '^#' experiments/plans/$p.txt | awk 'NF{print $4; exit}' | cut -d+ -f1 | xargs basename))"
  bash experiments/run_plan.sh $p > $S/run_plan_$p.log 2>&1 &
  RP=$!
  D=$S/$p/$p
  for i in $(seq 1 120); do [ -f $D/robots.env ] && break; sleep 1; done
  python3 $B/proc_watch.py --out $D/proc_watch.csv --period 5 --min-avail-gb 6 --stop-cmd "bash $H/stop_multi.sh $D" > $D/proc_watch.out 2>&1 &
  PW=$!
  log "proc_watch pid $PW"
  until grep -q 'relay at' $S/$p/queue.log 2>/dev/null || ! kill -0 $RP 2>/dev/null; do sleep 5; done
  log "relay 시작 확인 → 240 s 뒤 probe"
  sleep 240
  DOM=$(head -1 $D/robots.env | awk '{print $4}')
  PB=""
  case "$p" in *pf*) log "probe 생략 (다중 로봇 회귀 판 — 기준판과 같은 조건)";; *)
  ROS_DOMAIN_ID=$DOM python3 $B/probe_bigmap.py --run-dir $D > $D/probe_bigmap.out 2>&1 &
  PB=$!;; esac
  wait $RP
  [ -n "$PB" ] && kill $PB 2>/dev/null; kill $PW 2>/dev/null
  log "판 끝 (probe·proc_watch 정리)"
  python3 $G "$D" $p > "$D/pf_gate.txt.log" 2>&1
  log "관문 $p: $(grep '== 판정' $D/pf_gate.txt.log | head -1) | 정지 $(grep '장시간 정지' $D/pf_gate.txt.log | sed 's/.*: //' | cut -c1-80)"
  log "간격 $p: $(python3 $V/q62_verify_1009/lap_gap.py $D/poses.log 2>&1 | tail -1)"
  grep -q ALERT $D/proc_watch.csv && log "!! $p 메모리 안전장치 발동"
done
log "===== 전체 완료"
