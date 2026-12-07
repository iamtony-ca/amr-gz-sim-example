#!/bin/bash
# [10-30 이식] sim 시험 환경 점검 (SETUP.md 6 장). 기본은 읽기만 한다.
#   bash check_env.sh            # 점검
#   bash check_env.sh --netns    # netns 만들기·지우기까지 시험 (sudo, 이름 sim_check_<pid>)
# FAIL 이 하나라도 있으면 exit 1. WARN 은 시험은 돌지만 조건이 이 PC (기준) 와 다를 수 있다는 뜻.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)   # [11-05] install/ symlink 사본으로 불러도 src 기준
_rc_shell=${RCUTILS_CONSOLE_OUTPUT_FORMAT-__unset__}   # [11-05 이식] paths.sh 가 기본값을 넣기 전의 셸 값
source "$HERE/verify/harness/multi/paths.sh"
# [11-05 이식] 다른 uid 소유 저장소 (bind mount) 에서도 commit 을 읽는다. 읽기만 (optional lock 없음).
_git () { GIT_OPTIONAL_LOCKS=0 git -c safe.directory='*' --no-optional-locks "$@"; }
NFAIL=0; NWARN=0
ok ()   { printf '  [OK]   %s\n' "$*"; }
warn () { printf '  [WARN] %s\n' "$*"; NWARN=$((NWARN+1)); }
fail () { printf '  [FAIL] %s\n' "$*"; NFAIL=$((NFAIL+1)); }

echo "== 경로 (paths.sh)"
sim_paths_print | sed 's/^/  /'
if sim_paths_check > /tmp/.sim_check_$$ 2>&1; then ok "워크스페이스·amhs·DDS 프로필·relay 확인"; else while read -r l; do fail "$l"; done < /tmp/.sim_check_$$; fi
rm -f /tmp/.sim_check_$$
case "$WS" in *' '*) fail "워크스페이스 경로에 공백: $WS";; esac

echo "== ROS / gz"
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash" >/dev/null 2>&1
[ "$ROS_DISTRO" = "jazzy" ] && ok "ROS_DISTRO=jazzy" || fail "ROS 2 Jazzy 가 아니다 (ROS_DISTRO=$ROS_DISTRO)"
_gzv=$(gz sim --versions 2>/dev/null | head -1)
case "$_gzv" in 8.*) ok "gz sim $_gzv (Harmonic)";; '') fail "gz sim 없음 (ros-jazzy-ros-gz)";; *) warn "gz sim $_gzv (기준 8.x Harmonic)";; esac
[ "$RMW_IMPLEMENTATION" = "rmw_cyclonedds_cpp" ] && ok "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" || warn "셸 RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION (하네스는 cyclonedds 로 강제한다)"
for p in mobile_robot_gz_sim amr_bringup amr_bt_nodes multi_agent_behavior replan_monitor navigation_manager winros_bridge \
         multi_agent_nav2 ammr_costmap_diff_publisher ammr_smac_hybrid_planner ammr_static_smac_planner ammr_navfn_escape_planner \
         regulated_mppi_controller yield_mppi_controller yield_bt_nodes nav2_bringup cartographer_ros ros_gz_sim ros_gz_bridge ammr_common_config; do
  _pp=$(ros2 pkg prefix "$p" 2>/dev/null) && ok "패키지 $p → $_pp" || fail "패키지 $p 없음 (colcon build 확인)"
done
_dang=$(find "$WS/install" -xtype l 2>/dev/null | wc -l)
[ "$_dang" = 0 ] && ok "install 끊어진 symlink 0" || warn "install 끊어진 symlink $_dang 개 (지운 파일의 옛 설치물 — 해당 패키지 build/install 을 지우고 다시 빌드)"

echo "== python (relay 는 root 로 돈다 — apt 패키지여야 한다)"
for m in yaml numpy; do python3 -c "import $m" 2>/dev/null && ok "python3 $m" || fail "python3 $m 없음 (apt python3-$m)"; done
for m in scipy matplotlib; do python3 -c "import $m" 2>/dev/null && ok "python3 $m" || warn "python3 $m 없음 (smac 분석에만)"; done

echo "== amhs BT·로봇 등록"
_n2="$AMHS/software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml"
_bt=$(grep -E '^[[:space:]]*default_nav_through_poses_bt_xml:' "$_n2" 2>/dev/null | head -1 | sed -E 's/.*behavior_trees\/([^"]+)".*/\1/')
_btp="$(ros2 pkg prefix amr_bringup 2>/dev/null)/share/amr_bringup/behavior_trees/$_bt"
[ -n "$_bt" ] && [ -f "$_btp" ] && ok "through_poses BT $_bt (md5 $(md5sum "$_btp" | cut -c1-8))" || fail "through_poses BT 를 못 찾음 ($_bt)"
# [S9 항목 1] 로봇 등록 = $SIM_COMMON_AMMR → 현장 common_ammr_default.yaml + amhs_overrides/common_ammr/robots_sim.yaml (compose).
#   site = 이 PC 의 현장 common_ammr.yaml (gitignore) 과 데이터 대조 (기록만). 11-20 기준 out_sha 43ce4e591688269d, site=same, keys=18
#   [sw68 field 12-01] template footprint [[0.34,0.335],…] → out_sha cfaefec4b6ec5e4a, site=same (sync 뒤), keys=26 → [sw68 field 12-01 p03] patch 03 뒤 keys=18 (out_sha 그대로)
_cas="$(ros2 pkg prefix mobile_robot_gz_sim 2>/dev/null)/share/mobile_robot_gz_sim/scripts/common_ammr_sim.py"
if _cml=$(python3 -B "$_cas" 2>&1); then ok "로봇 등록 ${_cml##*$'\n'}"
else fail "로봇 등록 합치기 실패: $(tr '\n' ' ' <<< "$_cml")"; fi
_v2=$(grep -E '^[[:space:]]*v2_enable:' "$AMHS/software/multi_agent_behavior/config/fleet_decision.yaml" 2>/dev/null | head -1 | sed -E 's/^[[:space:]]*//')
ok "amhs fleet_decision.yaml $_v2"

echo "== 저장소 상태 (다른 PC 와 비교할 때 맞출 것)"
for r in "$AMHS" "$SIM_REPO"; do
  if _git -C "$r" rev-parse HEAD >/dev/null 2>&1; then
    ok "$(basename "$r") $(_git -C "$r" rev-parse --short=12 HEAD) 브랜치 $(_git -C "$r" branch --show-current 2>/dev/null) (미커밋 $(_git -C "$r" status --porcelain 2>/dev/null | wc -l) 개)"
  else warn "$(basename "$r") 는 git 저장소가 아니다"; fi
done

echo "== 권한·네트워크"
if sudo -n true 2>/dev/null; then
  ok "sudo 비밀번호 없음"
  sudo -n -E python3 -c 'import yaml' 2>/dev/null && ok "sudo -E (SETENV) + root python3 yaml" || fail "sudo -E 가 안 되거나 root python3 에 yaml 없음 (sudoers 에 SETENV, apt python3-yaml)"
else
  fail "비밀번호 없는 sudo 가 아니다 — relay (netns, root) 가 조용히 안 뜬다 (SETUP.md 1 장)"
fi
command -v ip >/dev/null && ok "iproute2 (ip)" || fail "ip 명령 없음 (apt iproute2)"
if [ "$1" = "--netns" ]; then
  _ns=sim_check_$$
  if sudo -n ip netns add "$_ns" 2>/dev/null && sudo -n ip netns del "$_ns" 2>/dev/null; then ok "netns 만들기·지우기"; else fail "netns 를 못 만든다 (Docker 면 --privileged 또는 NET_ADMIN+SYS_ADMIN)"; fi
fi
_busy=$(ss -Hulnp 2>/dev/null | awk '{print $5}' | grep -E ':50[0-5][0-9]$' | head -5 | tr '\n' ' ')
[ -z "$_busy" ] && ok "UDP 5001–5059 비어 있음" || warn "UDP 포트 사용 중: $_busy (남은 winros_bridge/relay?)"
case "${ROS_DOMAIN_ID:-0}" in 4[3-9]|5[0-2]) warn "셸 ROS_DOMAIN_ID=$ROS_DOMAIN_ID 가 하네스 로봇 도메인 (43~) 과 겹친다";; *) ok "셸 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset}";; esac

echo "== GPU·디스플레이"
if command -v glxinfo >/dev/null; then
  _r=$(DISPLAY=${DISPLAY:-:0} glxinfo -B 2>/dev/null | grep -m1 'OpenGL renderer' | sed 's/.*: //')
  case "$_r" in *llvmpipe*|*softpipe*) fail "소프트웨어 GL ($_r) — gpu_lidar 가 장애물을 못 볼 수 있다";; '') warn "glxinfo 로 renderer 를 못 읽음 (DISPLAY=${DISPLAY:-:0})";; *) ok "OpenGL renderer: $_r";; esac
else warn "glxinfo 없음 (apt mesa-utils) — GL renderer 확인 못 함"; fi

echo "== 자원"
_mem=$(awk '/MemTotal/ {printf "%.0f", $2/1048576}' /proc/meminfo); _cpu=$(nproc)
ok "CPU ${_cpu} threads, RAM ${_mem} GB (기준 20 threads / 62 GB)"
[ "${_mem:-0}" -lt 30 ] && warn "RAM ${_mem} GB — 큰 지도 (S3) 1 대가 약 21 GB 를 쓴다"
_left=$(ps -eo pid,args | awk -v re="$SIM_PROC_RE" '/awk|grep|check_env/ {next} $0 ~ re || /gz sim|fleet_relay_server\.py/ {n++} END {print n+0}')
[ "$_left" = 0 ] && ok "남은 하네스 프로세스 0" || warn "남은 하네스 프로세스 $_left 개 (bash $SIM_H/stop_multi.sh)"

echo "== 큰 지도 ($SIM_MAPS_BIG)"
if [ -d "$SIM_MAPS_BIG" ]; then
  if (cd "$SIM_MAPS_BIG" && md5sum -c --quiet "$SIM_V/bigmap_1009/big_maps.md5" >/dev/null 2>&1); then ok "큰 지도 12 개 md5 일치"; else warn "큰 지도 md5 불일치·누락 — bash $SIM_V/bigmap_1009/make_big_maps.sh --force"; fi
else warn "큰 지도 없음 — 큰 지도 시험 전에 bash $SIM_V/bigmap_1009/make_big_maps.sh"; fi

echo "== 롱런·이식 (SETUP.md 0 장)"   # [정리 11-18] LONGRUN_10H.md 는 지웠다 (D8)
# [11-05 이식] git clone 한 PC 에서 commit 누락·환경 차이를 판 전에 잡는다.
_amhs_ref=0e13a9bba2e6   # 11-05 이 PC 의 amhs HEAD (master, 2026-11-02). 다르면 시험 조건이 다르다.
_ah=$(_git -C "$AMHS" rev-parse --short=12 HEAD 2>/dev/null)
case "$_ah" in "$_amhs_ref") ok "amhs commit $_ah = 기준";; '') warn "amhs commit 을 못 읽음 ($AMHS)";; *) warn "amhs commit $_ah ≠ 기준 $_amhs_ref (SETUP.md 0 장 — 결과를 비교할 때 차이를 적을 것)";; esac
_miss=""
for f in "$SIM_H/preflight_amhs.py" "$SIM_H/audit_effective.py" "$SIM_H/longrun_report.py" "$SIM_H/rss_trend.py" "$SIM_H/run_tz.py" \
         "$SIM_PKG/scripts/fleet_cfg_delta.py" "$SIM_PKG/scripts/truth_localizer.py" "$SIM_PKG/scripts/safety_plc_emu.py" \
         "$SIM_PKG/scripts/safety_plc_emu_core.py"; do
  [ -f "$f" ] || _miss="$_miss ${f#$SIM_REPO/}"
done
for n in 1 2 5; do for s in '' _smoke; do
  f="$SIM_H/experiments/plans/long10h_r$n$s.txt"; [ -f "$f" ] || _miss="$_miss ${f#$SIM_REPO/}"
done; done
[ -z "$_miss" ] && ok "롱런 필수 파일 (preflight·audit·longrun_report·rss_trend·run_tz·fleet_cfg_delta·CMake 설치 스크립트·계획 6 개)" \
  || fail "저장소에 없는 파일 (commit 누락?):$_miss"
case "$_rc_shell" in
  __unset__) ok "RCUTILS_CONSOLE_OUTPUT_FORMAT 셸에 없음 → paths.sh 기본값 (날짜·ms 시각, pf_gate·longrun_report 가 읽는 형식)";;
  *'{date_time_with_ms}'*) ok "RCUTILS_CONSOLE_OUTPUT_FORMAT 에 {date_time_with_ms} 있음";;
  *) warn "셸 RCUTILS_CONSOLE_OUTPUT_FORMAT 에 {date_time_with_ms} 없음 — pf_gate 교차로 시각·longrun_report 노드 사망 시각이 비게 된다 (unset 하면 paths.sh 기본값)";;
esac
_d=$SIM_RUNS; while [ ! -d "$_d" ] && [ "$_d" != / ]; do _d=$(dirname "$_d"); done
_free=$(df -BG --output=avail "$_d" 2>/dev/null | tail -1 | tr -dc 0-9)
if [ -z "$_free" ]; then warn "디스크 여유를 못 읽음 ($_d)"
elif [ "$_free" -lt 8 ]; then warn "SIM_RUNS 디스크 여유 ${_free} GB — 5 대 10 h 판은 5–8 GB + ROS_LOG_DIR (LONGRUN 2 장)"
else ok "SIM_RUNS 디스크 여유 ${_free} GB ($_d)"; fi
[ -d "$SIM_RUNS" ] || warn "SIM_RUNS 폴더 없음 ($SIM_RUNS) — run_plan.sh 가 만든다. res_monitor 를 먼저 띄우면 mkdir -p \"\$SIM_RUNS\" (LONGRUN 3-1)"
ok "ROS_LOG_DIR=${ROS_LOG_DIR:-~/.ros/log (기본)}, TZ=$(date +%Z) — 분석은 같은 TZ 에서"
if command -v systemd-inhibit >/dev/null && systemd-inhibit --list >/dev/null 2>&1; then ok "systemd-inhibit 사용 가능 (LONGRUN 3-2)"
else warn "systemd-inhibit 를 못 쓴다 (컨테이너?) — 호스트에서 절전을 막고 run_plan.sh 는 그것 없이 띄운다 (LONGRUN 3-2)"; fi

echo "== 결과: FAIL $NFAIL, WARN $NWARN"
[ "$NFAIL" = 0 ]
