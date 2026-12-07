#!/bin/bash
# [10-10 W1 A/B][리뷰] 밤샘 A/B (op_abpf_*) 의 입력 고정 확인 + 판별 리소스 확인. 읽기만 한다 (아무것도 고치거나 띄우지 않음).
#
#   bash ab_watch.sh snap <출력 파일>        큐 전·후에 각각. 두 arm 이 symlink-install 로 실시간 읽는 입력의 md5 + res_monitor 상주 여부.
#                                           전·후 비교: diff <전> <후>  (빈 출력이어야 판 결과를 비교할 수 있다)
#   bash ab_watch.sh res <판 폴더> [...]     판마다 res_monitor.log 의 그 판 시간대 요약 (cpu1m·freq·온도·경고 태그).
#                                           예: bash ab_watch.sh res ~/volume/work/sim_runs/op_abpf_*/op_abpf_*/
#
# 왜: PV_INFO 는 path_validator·params·libmulti_agent_nav2 md5 만 남긴다. nav2_params·BT·navigation_manager·fleet 은
#     src/amhs·build/ 를 symlink 로 실시간 읽으므로, 큐 도중의 amhs 편집·main install 재빌드가 남은 판 (w0 포함) 을 조용히 바꾼다.
#     리소스: 10-05 전 코어 400 MHz 고정 사례. arm 을 번갈아 돌려도 도중에 생긴 계단 변화는 한쪽 arm 에만 걸릴 수 있다.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../harness/multi/paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
set -u
WS=${WS}
A=$WS/src/amhs/software
G=$WS/src/amr-gz-sim-example/mobile_robot_gz_sim
H=$G/scripts/verify/harness/multi
W0=${SIM_OVERLAY_ROOT}/pv_w0_ws
RES_LOG=${RES_LOG:-${SIM_RUNS}/res_monitor.log}

files () {
  local BT=$A/navigation/amr_navigation2/amr_bringup/behavior_trees/moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate
  cat <<EOF
$A/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml
$A/navigation/amr_navigation2/amr_bringup/params/nav2_params_bk261010.yaml
$BT.xml
${BT}_bk261010.xml
$A/navigation/navigation_manager/navigation_manager/navigation_manager_node.py
$A/navigation/navigation_manager/navigation_manager/navigation_manager_cmd_node.py
$A/navigation/navigation_manager/config/navigation_manager.yaml
$A/multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py
$A/multi_agent_behavior/config/fleet_decision.yaml
$A/ammr_common_config/config/common_ammr.yaml
$A/replan_monitor/config/path_validator.params.yaml
$WS/build/replan_monitor/path_validator_node
$WS/install/multi_agent_nav2/lib/libmulti_agent_nav2.so
$W0/install/replan_monitor/lib/replan_monitor/path_validator_node
$W0/install/replan_monitor/share/replan_monitor/config/path_validator.params.yaml
$W0/install/multi_agent_nav2/lib/libmulti_agent_nav2.so
$G/scripts/verify/amhs_tests/fleet_decision_v2off_1010.yaml
$H/experiments/overlays/w1_off.yaml
$G/launch/field_stack.launch.py
$G/scripts/make_sim_params.py
$G/params/sim_overlay.yaml
$G/params/sim_overlay_amcl.yaml
$H/launch_multi.sh
$H/ab_queue.sh
$H/experiments/run_plan.sh
EOF
  ls $H/experiments/plans/op_abpf_*.txt
  ls $WS/install/ammr_costmap_diff_publisher/lib/*.so $WS/install/amr_bt_nodes/lib/*.so
  # navigation_manager·fleet 패키지의 다른 .py (import 되는 모듈) — bk·test·__pycache__ 제외
  find $A/navigation/navigation_manager/navigation_manager $A/multi_agent_behavior/multi_agent_behavior \
       -name '*.py' -not -name '*_bk*' -not -name '* copy*' -not -path '*/__pycache__/*' | sort
}

case "${1:-}" in
snap)
  OUT=${2:?출력 파일}
  {
    echo "# ab_watch snap $(date '+%F %T')"
    files | sort -u | while read -r f; do
      if [ -e "$f" ]; then echo "$(md5sum < "$(readlink -f "$f")" | cut -c1-32)  $f"; else echo "MISSING  $f"; fi
    done
  } > "$OUT"
  echo "$(grep -vc '^#' "$OUT") 파일 → $OUT  (MISSING $(grep -c '^MISSING' "$OUT"))"
  RM=$(ps -C python3 -o pid=,lstart=,args= 2>/dev/null | grep 'res_monitor\.py' | head -1)
  if [ -n "$RM" ]; then
    echo "res_monitor 상주: $RM"
    tail -1 "$RES_LOG"
  else
    echo "res_monitor 없음 — 큐 전에 띄울 것:"
    echo "  setsid nohup python3 $H/res_monitor.py --out $RES_LOG > /dev/null 2>&1 &"
    exit 2
  fi
  ;;
res)
  shift
  [ $# -ge 1 ] || { echo "판 폴더를 줄 것"; exit 1; }
  python3 -I - "$RES_LOG" "$@" <<'PY'
import datetime as dt, glob, os, re, sys
log, runs = sys.argv[1], sys.argv[2:]
rows, day, prev = [], None, None
pat = re.compile(r'^(\d\d:\d\d:\d\d) cpu1m\s+([\d.]+)%.*?temp pkg (\S+).*?freq avg (\d+) min (\d+) MHz(.*)$')
for ln in open(log, encoding='utf-8', errors='replace'):
    m0 = re.match(r'^(\d{4}-\d\d-\d\d) (\d\d:\d\d:\d\d) res_monitor', ln)
    if m0:
        day = dt.date.fromisoformat(m0.group(1)); prev = m0.group(2); continue
    m = pat.match(ln)
    if not m or day is None:
        continue
    if prev is not None and m.group(1) < prev:      # 자정 넘김 (로그에 날짜가 없다)
        day += dt.timedelta(days=1)
    prev = m.group(1)
    t = dt.datetime.combine(day, dt.time.fromisoformat(m.group(1))).timestamp()
    tags = [x for x in m.group(6).split() if x.isupper() or x.startswith('RAPL')]
    tags = [x for x in tags if not x.startswith('{')]
    pkg = float(m.group(3)) if m.group(3) not in ('None', '-') else float('nan')
    rows.append((t, float(m.group(2)), pkg, int(m.group(4)), int(m.group(5)), tags))
print(f'{"판":44s} {"표본":>4s} {"cpu1m max":>9s} {"freq avg min":>12s} {"pkg max":>7s}  경고')
for r in runs:
    r = r.rstrip('/')
    st = os.path.join(r, 'START')
    if not os.path.exists(st):
        print(f'{os.path.basename(r):44s} START 없음'); continue
    t0 = os.path.getmtime(st)
    ends = [os.path.getmtime(f) for f in glob.glob(os.path.join(r, '*.log')) + glob.glob(os.path.join(r, '*.jsonl'))]
    t1 = max(ends) if ends else t0
    sel = [x for x in rows if t0 <= x[0] <= t1]
    if not sel:
        print(f'{os.path.basename(r):44s} 표본 0 — res_monitor 가 안 돌았다 (이 판은 리소스 판정 불가)'); continue
    tagc = {}
    for x in sel:
        for g in x[5]:
            tagc[g] = tagc.get(g, 0) + 1
    print(f'{os.path.basename(r):44s} {len(sel):4d} {max(x[1] for x in sel):8.1f}% {min(x[3] for x in sel):9d} MHz '
          f'{max(x[2] for x in sel):6.1f}C  {" ".join(f"{k}x{v}" for k, v in sorted(tagc.items())) or "-"}')
PY
  ;;
*)
  sed -n 2,12p "$0"; exit 1;;
esac
