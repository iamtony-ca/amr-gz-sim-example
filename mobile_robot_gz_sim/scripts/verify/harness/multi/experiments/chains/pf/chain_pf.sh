#!/bin/bash
# [10-07 PREFIELD 준비 5] 현장 전 sim 회귀 chain (PREFIELD_TEST_PLAN_1007.md §1-5, op_batch5/chain_v.sh·chain_w.sh 본).
#   bash chain_pf.sh <목록 파일> [이름표] > <로그> 2>&1
#   목록 파일: 한 줄에 계획 이름 하나 (experiments/plans/<이름>.txt), '#' 줄·빈 줄은 건너뛴다. 예: op_pf/p1_list.txt
# 계획마다:
#   ① 잔여 sim 프로세스 확인 (gz sim·ros2 launch·relay·기록기·워크스페이스 노드) — 있으면 적고 exit 1 (죽이지 않는다)
#   ② md5 6개 (fleet 노드·fleet yaml·nav2_params·navigation_manager 노드·yaml·relay) 를 적고 run_plan.sh 실행
#   ③ 판 폴더마다 FLEET_MD5 (6개 + 계획 POLICY 칸의 실제 fleet yaml) → analyze_run.sh (analysis.txt) → recovery_stats·attr_stats
#      → op_pfs_* 는 analyze_swap.py (접두 op_pfs_, sim_runs/swap_summary.json 을 덮어쓴다 — 10-07 백업 swap_summary_swap5_1007.json)
#      → pf_gate.py (op_pf_01_corner_r23 은 --first-corner)
#   ④ 관문 한 줄을 적고, hard fail (exit 1) 이면 '===== 중단' 으로 멈춘다
# [규칙] 판이 도는 중에는 이 파일·계획·시나리오·관문을 편집하지 않는다.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../../paths.sh"   # [10-30 이식] WS·AMHS·SIM_V·SIM_RUNS… (예전: 이 PC 절대경로 고정)
V=${SIM_V}
H=$V/harness/multi
S=${SIM_RUNS}
AM=${AMHS}/software
FN=$AM/multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py
FY=$AM/multi_agent_behavior/config/fleet_decision.yaml
N2=$AM/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml
NM=$AM/navigation/navigation_manager/navigation_manager/navigation_manager_cmd_node.py
NY=$AM/navigation/navigation_manager/config/navigation_manager.yaml
RL=$V/fleet_relay_server.py
GATE=$H/experiments/pf_gate.py
MR=$V/mppi_recovery
export PYTHONDONTWRITEBYTECODE=1

LIST=$1; LABEL=${2:-$(basename "${LIST%.txt}")}
log() { echo "[$(date +%T)] $*"; }
m8() { if [ -f "$1" ]; then md5sum "$1" | cut -c1-8; else echo "없음"; fi; }
md5_line() { echo "fleet $(m8 $FN)/$(m8 $FY) nav2 $(m8 $N2) navmgr $(m8 $NM)/$(m8 $NY) relay $(m8 $RL)"; }
# [10-08 통합 점검] sim 이 실제로 읽는 사본 — python 노드는 build/ 의 **복사본** (egg-link, symlink 아님), yaml·BT 는 install share 링크.
#   amhs src 를 고치고 colcon build 를 안 하면 src md5 만 적혀 다른 코드를 시험하게 된다 → 다르면 시작하지 않는다.
WSD=${WS}
BFN=$WSD/build/multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py
BNM=$WSD/build/navigation_manager/navigation_manager/navigation_manager_cmd_node.py
IFY=$WSD/install/multi_agent_behavior/share/multi_agent_behavior/config/fleet_decision.yaml
IN2=$WSD/install/amr_bringup/share/amr_bringup/params/nav2_params.yaml
INY=$WSD/install/navigation_manager/share/navigation_manager/config/navigation_manager.yaml
deployed_check() {   # 출력이 있으면 불일치
  local a b
  for pair in "$FN:$BFN" "$NM:$BNM" "$FY:$IFY" "$N2:$IN2" "$NY:$INY"; do
    a=${pair%%:*}; b=${pair#*:}
    [ "$(m8 "$a")" = "$(m8 "$b")" ] || echo "src $(m8 "$a") $a ≠ 실행 사본 $(m8 "$b") $b"
  done
}
ancestors() {   # [10-08 통합 점검] 이 chain 과 그 부모 셸들 — 띄운 명령줄에 'gz sim' 같은 글자가 있어도 자기 자신을 잔여로 잡지 않게
  local p=$$
  while [ -n "$p" ] && [ "$p" -gt 1 ] 2>/dev/null; do
    echo "$p"
    p=$(sed 's/.*) //' /proc/$p/stat 2>/dev/null | awk '{print $2}')   # comm 에 공백이 있어도 ppid 를 맞게 읽는다
  done
}
leftover() {   # [x] 꼴 정규식 — awk 자신의 명령줄은 걸리지 않는다
  # [10-08 W2 PV-PIP] path_validator overlay (pv_fix_ws/install) 노드도 잔여로 본다
  # [10-08 W2-L] 버그 재현 overlay (pv_bug_ws/install) 노드도 잔여로 본다
  ps -eo pid,args | awk -v skip=" $(ancestors | tr '\n' ' ') " 'index(skip, " " $1 " ") {next} /g[z] sim|ros[2] launch|pose_logge[r]\.py|longrun_watc[h]\.py|sim_metrics_recorde[r]\.py|fleet_relay_serve[r]\.py|(v2_ws|pv_fix_ws|pv_bug_ws)\/instal[l]\/[^ ]*\/lib\//'
}
# [10-08 W2 PV-PIP] path_validator A/B 추적. 계획에 '#env PV_OVERLAY=<overlay install>' 이 있으면 launch_multi.sh 가
#   main install 뒤에 overlay 를 source 해 replan_monitor 를 overlay 에서 띄운다 (없으면 amhs 빌드 그대로).
PVS=$AM/replan_monitor/src/path_validator_node.cpp
PVY=$AM/replan_monitor/config/path_validator.params.yaml
PVB=$WSD/install/replan_monitor/lib/replan_monitor/path_validator_node      # main install (→ build/ symlink, md5sum 은 따라간다)
pv_overlay_of() { sed -n 's/^#env[[:space:]]\+PV_OVERLAY=//p' "$1" | tail -1; }
pv_overlay_check() {   # $1 = overlay install, 출력이 있으면 문제
  local o=$1
  [ -f "$o/setup.bash" ] || { echo "overlay setup.bash 없음: $o"; return; }
  [ -f "$o/replan_monitor/lib/replan_monitor/path_validator_node" ] || { echo "overlay path_validator_node 없음: $o"; return; }
  local pre
  pre=$(bash -c "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; source $WSD/install/setup.bash >/dev/null 2>&1; source $o/setup.bash >/dev/null 2>&1; ros2 pkg prefix replan_monitor" 2>/dev/null)
  [ "$pre" = "$o/replan_monitor" ] || echo "overlay 를 source 해도 replan_monitor 가 '$pre' 로 풀린다 (기대 $o/replan_monitor)"
}

[ -f "$LIST" ] || { log "목록 파일 없음: $LIST"; exit 1; }
[ -f "$GATE" ] || { log "관문 없음: $GATE"; exit 1; }
PLANS=$(grep -v '^[[:space:]]*#' "$LIST" | awk 'NF{print $1}')
log "===== chain_pf $LABEL 시작: $(echo $PLANS | wc -w) 계획 — $(md5_line)"
cd "$H" || exit 1
for p in $PLANS; do   # [10-08 통합 점검] 목록 전체를 먼저 확인 — 몇 시간 뒤 오타로 멈추지 않게
  [ -f "$H/experiments/plans/${p%.txt}.txt" ] || { log "계획 없음: $p → ===== 중단 (아무 판도 시작 안 함)"; exit 1; }
  PVO=$(pv_overlay_of "$H/experiments/plans/${p%.txt}.txt")   # [10-08 W2 PV-PIP] overlay 도 먼저 확인
  if [ -n "$PVO" ]; then
    PC=$(pv_overlay_check "$PVO")
    [ -z "$PC" ] || { log "$p: $PC → ===== 중단 (아무 판도 시작 안 함)"; exit 1; }
  fi
done
for p in $PLANS; do
  PF=$H/experiments/plans/${p%.txt}.txt
  [ -f "$PF" ] || { log "계획 없음: $PF → ===== 중단"; exit 1; }
  L=$(leftover)
  if [ -n "$L" ]; then
    log "잔여 sim 프로세스가 있다 — 죽이지 않고 멈춘다 (ps|grep [x] 로 PID 확인 → kill PID 는 사람이):"
    echo "$L" | cut -c1-200 | sed 's/^/    /'
    log "===== 중단 ($p 시작 전)"
    exit 1
  fi
  DC=$(deployed_check)
  if [ -n "$DC" ]; then
    log "amhs src 와 sim 이 실제로 읽는 사본이 다르다 (colcon build 필요) — 시작하지 않는다:"
    echo "$DC" | sed 's/^/    /'
    log "===== 중단 ($p 시작 전)"
    exit 1
  fi
  PVO=$(pv_overlay_of "$PF")
  log "===== $p 시작 ($(md5_line), pv $(m8 $PVS)/$(m8 $PVY) ${PVO:+overlay $(m8 $PVO/replan_monitor/lib/replan_monitor/path_validator_node)}, 계획 $(m8 $PF))"
  bash experiments/run_plan.sh "$p" > "$S/run_plan_$p.log" 2>&1
  PT=$S/$p/plan.txt                       # run_plan.sh 가 @RUNS@·@REPO@ 를 치환해 둔 사본
  if [ ! -f "$PT" ]; then log "치환된 계획 없음: $PT → ===== 중단"; exit 1; fi
  RUNS=$(grep -v '^[[:space:]]*#' "$PT" | awk 'NF{print $1}')
  [ -n "$RUNS" ] || { log "계획에 판 줄이 없다: $PT → ===== 중단"; exit 1; }
  FC=""; case "$p" in op_pf_01_corner_r23*) FC=--first-corner;; esac
  for d in $RUNS; do
    if [ ! -d "$d" ]; then log "판 폴더 없음: $d → ===== 중단"; exit 1; fi
    # POLICY 칸 (3번째): v1 | v1@<fleet yaml> [:btN] [%dil] — ab_queue.sh 와 같은 순서로 자른다
    POL=$(grep -v '^[[:space:]]*#' "$PT" | awk -v d="$d" '$1==d{print $3; exit}')
    POL=${POL%%:bt*}; POL=${POL%\%*}
    CFG=""; case "$POL" in *@*) CFG=${POL#*@};; esac
    {
      echo "fleet_node $(m8 $FN) $FN"
      echo "fleet_yaml $(m8 $FY) $FY"
      echo "nav2_params $(m8 $N2) $N2"
      echo "navmgr_node $(m8 $NM) $NM"
      echo "navmgr_yaml $(m8 $NY) $NY"
      echo "relay $(m8 $RL) $RL"
      echo "fleet_node_build $(m8 $BFN) $BFN"
      echo "navmgr_node_build $(m8 $BNM) $BNM"
      if [ -n "$CFG" ]; then echo "fleet_yaml_used $(m8 "$CFG") $CFG"; else echo "fleet_yaml_used $(m8 $FY) (amhs 기본, policy ${POL:-?})"; fi
      case "$POL" in v1|v1@*) ;; *) echo "주의: policy=$POL — amhs v1 노드가 아님";; esac
      echo "plan $(m8 $PF) $PF"
      # [10-08 W2 PV-PIP] path_validator: amhs src·params·main 바이너리, overlay 면 overlay 쪽도, 실제 떠 있던 실행 파일 (launch_multi.sh 의 PV_EXE)
      echo "pv_src $(m8 $PVS) $PVS"
      echo "pv_params $(m8 $PVY) $PVY"
      echo "pv_bin_main $(m8 $PVB) $(readlink -f $PVB)"
      PVO=$(pv_overlay_of "$PF")
      if [ -n "$PVO" ]; then
        OB=$PVO/replan_monitor/lib/replan_monitor/path_validator_node
        OS=$(cd "$PVO/.." 2>/dev/null && pwd)/src/replan_monitor/src/path_validator_node.cpp
        OY=$PVO/replan_monitor/share/replan_monitor/config/path_validator.params.yaml
        echo "pv_overlay $PVO"
        echo "pv_overlay_bin $(m8 $OB) $OB"
        echo "pv_overlay_src $(m8 $OS) $OS"
        echo "pv_overlay_params $(m8 $OY) $OY"
        PV_WANT=$(m8 $OB)
      else
        echo "pv_overlay none (amhs 빌드)"
        PV_WANT=$(m8 $PVB)
      fi
      if [ -s "$d/PV_EXE" ]; then
        PV_GOT=$(sed -n 's/.* md5=//p' "$d/PV_EXE" | sort -u | tr '\n' ' ')
        echo "pv_exe_used $(wc -l < "$d/PV_EXE") proc md5 $PV_GOT($(awk '{print $3}' "$d/PV_EXE" | sort -u | sed 's/^exe=//' | tr '\n' ' '))"
        [ "$PV_GOT" = "$PV_WANT " ] || echo "주의: 실제 path_validator md5 '$PV_GOT' ≠ 기대 $PV_WANT"
      else
        echo "pv_exe_used 기록 없음 ($d/PV_EXE — launch_multi.sh 10-08 전 판이거나 기동 실패)"
      fi
    } > "$d/FLEET_MD5"
    bash "$H/analyze_run.sh" "$d" > /dev/null 2>&1
    python3 "$MR/recovery_stats.py" "$d" > "$d/recovery_stats.txt" 2>&1
    python3 "$MR/attr_stats.py" "$d" > "$d/attr_stats.txt" 2>&1
    case "$p" in op_pfs_*) python3 "$H/experiments/analyze_swap.py" "$S" op_pfs_ > "$S/op_pf/analyze_swap_op_pfs.txt" 2>&1;; esac
    python3 "$GATE" "$d" "$p" $FC > "$d/pf_gate.txt" 2>&1
    rc=$?
    log "관문 $p $(basename "$d"): $(grep '^== 판정' "$d/pf_gate.txt" | head -1) (exit $rc, fleet_yaml_used $(awk '$1=="fleet_yaml_used"{print $2}' "$d/FLEET_MD5"))"
    grep -E '^\s+\[X\]' "$d/pf_gate.txt" | sed 's/^/    /'
    if [ "$rc" -ne 0 ]; then
      log "hard fail — $d/pf_gate.txt · pf_gate.json 확인 → ===== 중단"
      exit 1
    fi
  done
  log "===== $p 완료"
  sleep 25
done
log "===== 전체 완료"
