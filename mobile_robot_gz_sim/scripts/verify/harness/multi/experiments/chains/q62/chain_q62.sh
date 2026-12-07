#!/bin/bash
# [10-09 Q62] 끼임 빈도 — hard fail 이 나도 멈추지 않는다 (빈도를 세야 하므로). 판마다 md5·관문·끼임 요약.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../../paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
H=${SIM_V}/harness/multi
G=$H/experiments/pf_gate.py; S=${SIM_RUNS}
log() { echo "[$(date +%T)] $*"; }
cd $H
for p in op_q62_c_bug_r1 op_q62_c_fix_r1 op_q62_c_bug_r2 op_q62_c_fix_r2 op_q62_c_bug_r3 op_q62_c_fix_r3; do
  if ps -eo args | grep -v grep | grep -q "gz sim -r\|fleet_relay_server.py"; then log "잔여 sim 프로세스 — 중단"; exit 1; fi
  log "===== $p 시작 (pv amhs $(md5sum ${WS}/install/replan_monitor/lib/replan_monitor/path_validator_node | cut -c1-8), bug overlay $(md5sum ${SIM_OVERLAY_ROOT}/pv_bug_ws/install/replan_monitor/lib/replan_monitor/path_validator_node | cut -c1-8))"
  bash experiments/run_plan.sh $p > $S/run_plan_$p.log 2>&1
  d=$(ls -d $S/$p/*/ 2>/dev/null | head -1)
  [ -n "$d" ] || { log "판 폴더 없음 $p"; continue; }
  PYTHONDONTWRITEBYTECODE=1 python3 $G "$d" $p > "$d/pf_gate.txt.log" 2>&1
  log "관문 $p: $(grep '== 판정' $d/pf_gate.txt.log | head -1) | $(grep '장시간 정지' $d/pf_gate.txt.log | sed 's/.*: //' | cut -c1-120) | PV_INFO $(head -1 $d/PV_INFO 2>/dev/null | cut -c1-60)"
done
log "===== 전체 완료"
