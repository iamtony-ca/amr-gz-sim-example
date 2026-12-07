#!/bin/bash
# [복수대, S5 c1 공통] 월드 1개 + 로봇 N대 스택 + 릴레이 관제를 띄운다. 월드는 백엔드 (SIM_BACKEND=gz|isaac, paths.sh) 훅:
#   gz = gz_world.launch.py, isaac = isaac/run_fleet.sh (sim_backend_<값>.sh 의 sim_world_start).
#   bash launch_multi.sh <robots.json 이 있는 폴더> [--route 2:P3 --route 1:P2 ...]
# 순서:
#   1. netns $SIM_NETNS 준비 (없으면 만든다 — veth $SIM_VETH_FLEET $SIM_SERVER_IP <-> $SIM_VETH_AMR $SIM_ROBOT_IP; 값은 백엔드 파일)
#   2. 월드 (sim_world_start). Isaac 은 '[fleet] RTF' 첫 줄까지 기다리고 poses.log 를 참값으로 직접 쓴다
#   3. 로봇마다 field stack launch start_gz:=False ... (각자 ROS_DOMAIN_ID; gz = mobile_robot_gz_sim field_stack.launch.py,
#      isaac = $SIM_PKG/launch/field_stack.launch.py sim_backend:=isaac — S5 d1)
#   4. 릴레이 관제 (netns $SIM_NETNS, root)
# 로그: <폴더>/world.log, <폴더>/r<mid>.log, <폴더>/relay.log. 모든 자식 프로세스에 ISF_RUN=<폴더> 표식 (stop_multi.sh 는 이 표식·pid 파일로만 죽인다).
#   MAP=<yaml 절대경로> 를 주면 그 지도로 (예: bake_corridor_map.py 가 만든 depot_carto_corridor.yaml)
#   WORLD=<sdf> 를 주면 그 월드로 (통로망 전용 월드), MAP_OFFSET_X/Y 는 map→gz 오프셋 (전용 월드는 0 0)
#   POLICY=v2 를 주면 실험군(fleet_policy_v2) 로, 없으면 v1(현장 amhs, 대조군). LAYER=v2 면 agent_layer 도 복제본(시간 인지형 튜브)
# [주의] set -u 금지 (ROS setup.bash 가 미설정 변수를 참조한다)
D=$1; shift
[ -f "$D/robots.json" ] || { echo "robots.json 없음: $D"; exit 2; }
# [10-30 이식] 경로는 paths.sh 에서 (예전: ~/volume/work/v2_ws 고정). 이 PC 에서는 같은 값으로 풀린다.
source "$(cd "$(dirname "$0")" && pwd)/paths.sh"
sim_paths_check || exit 2
V=$SIM_V
D=$(cd "$D" && pwd)
export ISF_RUN="$D" SIM_RUN="$D"   # 이 판에서 띄우는 모든 프로세스의 표식 (stop_multi.sh 는 ISF_RUN 을 센다; SIM_RUN 은 새 이름 — c4)
# [S5 s5-0] SIM_DRY=1: robots.json·RUN_INFO·PV_INFO·PREFLIGHT·CARTO_LUA 와 띄울 명령 줄 (<판>/DRY_CMDS) 만 쓰고 끝난다.
#   netns·sudo·월드·노드·릴레이를 띄우지 않고 기다리지 않는다. commit 전·뒤 dry 판을 diff 해서 하네스 변경을 본다.
_DRY=0; [ "${SIM_DRY:-0}" = 1 ] && _DRY=1
[ $_DRY = 1 ] && [ ! -f "$D/DRY_MARK" ] && { echo "[$(date +%T)] dry 인데 $D/DRY_MARK 가 없다 (run_ab.sh 가 만든 dry 폴더가 아님) — 중단"; exit 2; }
_dry () { echo "$*" >> "$D/DRY_CMDS"; }
cd "$WS"
# 환경: isaac = $WS/env.sh (ros2-jazzy ~/.bashrc 재현 + cyclone_prefix), gz = /opt/ros/jazzy + $WS/install (백엔드 파일 sim_env_setup)
sim_env_setup
source "$SIM_H/paths.sh"     # env.sh 가 SIM_RUNS 등을 다시 정하므로 한 번 더
sim_paths_check > /dev/null || { echo "[$(date +%T)] 환경 뒤 경로 검사 실패: $(sim_paths_check | tr '\n' ' ') — 중단"; exit 2; }
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI
[ "$(ros2 pkg prefix rmw_cyclonedds_cpp 2>/dev/null)" ] || { echo "[$(date +%T)] rmw_cyclonedds_cpp 가 안 풀린다 (env.sh / opt/cyclone_prefix) — 중단"; exit 2; }

# [integ 2026-11-05] 모드 플래그 (paths.sh isf_modes_resolve; ISF_ROBOT/ISF_LIDAR/ISF_SCAN/SIM_LOCALIZATION/ISF_WINROS_SHIM/...).
#   잘못된 값·조합이면 아무것도 띄우지 않고 중단한다 (fail-closed). 기본값이면 run_fleet 인자를 붙이지 않는다 (레거시와 같은 isaac_args).
_NR_JSON=$(python3 -c "import json,sys; print(len(json.load(open(sys.argv[1]))['robots']))" "$D/robots.json" 2>/dev/null)
_isf_md5 () { md5sum < "$1" 2>/dev/null | cut -c1-12 || echo -; }
if [ "$SIM_BACKEND" = gz ]; then
  # [S5 c1] gz: Isaac 모드 플래그는 paths.sh 백엔드 판정이 이미 막았다. 위치추정은 SIM_LOCALIZATION (비우면 AMCL, truth 는 field_stack env).
  #   [d3 11-18] cartographer 도 된다 — 아래 carto 블록 (Isaac 과 공통: pbstream·lua 짝 검사·RUN_INFO localization 줄, gz 는 scan_restamp 0)
  _v=$(_isf_norm "${SIM_LOCALIZATION:-}"); case "$_v" in ''|amcl|truth|cartographer) ;; *) echo "[$(date +%T)] SIM_LOCALIZATION=$_v (amcl|truth|cartographer) — 중단"; exit 2;; esac
  # [S5 e] winros shim 기본 켬 (Isaac 과 같은 규칙: 빈값 = 1). winros_bridge 노드에만 sim_bin (8282 sudo reboot 차단·8002 해석)
  _v=$(_isf_norm "${ISF_WINROS_SHIM:-1}"); case "$_v" in 1|true|yes|on) ISF_M_SHIM=1;; 0|false|no|off) ISF_M_SHIM=0;; *) echo "[$(date +%T)] ISF_WINROS_SHIM=$_v (0|1) — 중단"; exit 2;; esac
  export ISF_WINROS_SHIM=$ISF_M_SHIM
  if [ "$ISF_M_SHIM" = 1 ] && [ -z "$(ros2 pkg prefix amr_sim_bridge 2>/dev/null)" ]; then
    echo "[$(date +%T)] winros shim 기본 켬인데 amr_sim_bridge 가 빌드되지 않았다 (colcon build --packages-select amr_sim_bridge, 또는 ISF_WINROS_SHIM=0) — 중단"; exit 2
  fi
  echo "winros_shim=$ISF_M_SHIM" >> "$D/RUN_INFO"
  # [S5b] SIM_ODOM_2D (공통 모드): gz DiffDrive odom 은 이미 2D 라 코드 동작은 같다. 켰을 때만 RUN_INFO 에 기록 (끔이면 줄 없음 = 예전 그대로)
  #   [odom2d 기본 켬 11-19] 빈값 = 켬 (odom 인자 없이 부름 → 1) → 줄이 생긴다. 옛 판 재현은 SIM_ODOM_2D=0 (줄 없음)
  _O2D=$(sim_odom2d_norm "${ISF_ODOM_2D:-}") || { echo "[$(date +%T)] SIM_ODOM_2D=${ISF_ODOM_2D} (빈값|1|0) — 중단"; exit 2; }
  [ "$_O2D" = 1 ] && echo "odom_2d=1 odom_2d_src=gz_diffdrive" >> "$D/RUN_INFO"
  # [S6] SIM_ROBOT (공통 모드): 빈값·gz·legacy = legacy 로봇 (아무것도 안 더함 = 예전 그대로), simple = B (amr_sim_robots, robot_model:=simple,
  #   RUN_INFO robot=simple 한 줄). [S7] cad = A (robot_model:=cad, 아래 블록). CAD 전용 Isaac 모드는 paths.sh 백엔드 판정이 막는다
  _RM=$(_isf_norm "${ISF_ROBOT:-}")
  case "$_RM" in ''|gz|legacy) _RM=;; simple|cad) ;;
    *) echo "[$(date +%T)] SIM_ROBOT=$_RM (gz|legacy|simple|cad) — 중단"; exit 2;; esac
  [ "$_RM" = simple ] && echo "robot=simple" >> "$D/RUN_INFO"
  if [ "$_RM" != cad ] && [ -n "$(_isf_norm "${SIM_GZ_CAD_COLLISION:-}${SIM_GZ_CAD_SCANBAND:-}")" ]; then
    echo "[$(date +%T)] SIM_GZ_CAD_COLLISION/SIM_GZ_CAD_SCANBAND 는 SIM_ROBOT=cad 에서만 — 중단"; exit 2
  fi
  if [ "$_RM" = cad ]; then
    # [S7] gz A: CAD 파생 메시 캐시 (git 밖, amr_sim_robots/gz/cad_gz_assets.py). CAD 는 SIM_CAD_DIR → SW 배포 사본 (Isaac A 와 같은 파일) → PRIV.
    #   판 전에 한 번 만들고 (dry 는 resolve 만 — 쓰지 않음) SIM_CAD_GZ_DIR 로 로봇 launch 에 넘긴다 (launch 는 검사만). CAD 가 없으면 기동 전 중단
    _CC=$(_isf_norm "${SIM_GZ_CAD_COLLISION:-}"); _CC=${_CC:-hull}
    _CB=$(_isf_norm "${SIM_GZ_CAD_SCANBAND:-}"); _CB=${_CB:-skin}
    case "$_CC" in hull|box) ;; *) echo "[$(date +%T)] SIM_GZ_CAD_COLLISION=$_CC (hull|box) — 중단"; exit 2;; esac
    case "$_CB" in skin|band) ;; *) echo "[$(date +%T)] SIM_GZ_CAD_SCANBAND=$_CB (skin|band) — 중단"; exit 2;; esac
    _CG="$(ros2 pkg prefix amr_sim_robots 2>/dev/null)/share/amr_sim_robots/gz/cad_gz_assets.py"
    [ -f "$_CG" ] || { echo "[$(date +%T)] SIM_ROBOT=cad 인데 $_CG 가 없다 (build_ws.sh --packages-select amr_sim_robots, S7) — 중단"; exit 2; }
    _CGR=$(python3 -I "$_CG" resolve 2>&1) || { echo "[$(date +%T)] gz A CAD: $_CGR — 중단"; exit 2; }
    _CGR=${_CGR##*$'\n'}   # 성공이면 마지막 줄만 (stderr 경고 줄이 섞여도 RUN_INFO·경로가 한 줄)
    if [ $_DRY = 1 ]; then
      _CGD=$(sed -n 's/.* cache=\([^ ]*\) .*/\1/p' <<< "$_CGR")
    else
      _CGD=$(python3 -I "$_CG" ensure 2>&1) || { echo "[$(date +%T)] gz A CAD 캐시: $_CGD — 중단"; exit 2; }
      _CGD=${_CGD##*$'\n'}
    fi
    [ -d "$_CGD" ] || [ $_DRY = 1 ] || { echo "[$(date +%T)] gz A CAD 캐시 경로가 폴더가 아니다: $_CGD — 중단"; exit 2; }
    export SIM_CAD_GZ_DIR=$_CGD SIM_GZ_CAD_COLLISION=$_CC SIM_GZ_CAD_SCANBAND=$_CB
    echo "robot=cad cad_gz_collision=$_CC cad_gz_scanband=$_CB $(sed 's/ exists=[A-Za-z]*$//' <<< "$_CGR")" >> "$D/RUN_INFO"
  fi
  # [O45 12-07] SIM_BODY_HALF (공통 모드, 기본 끔): simple·cad 의 접촉 외형만 (spawn_robot.launch.py 가 xacro body_half:= 로). 켰을 때만 RUN_INFO 줄
  _BH=$(sim_body_half_norm "${SIM_BODY_HALF:-}") || { echo "[$(date +%T)] SIM_BODY_HALF=${SIM_BODY_HALF} — 중단"; exit 2; }
  if [ -n "$_BH" ]; then
    [ -n "$_RM" ] || { echo "[$(date +%T)] SIM_BODY_HALF 는 SIM_ROBOT=cad|simple 에서만 — 중단"; exit 2; }
    export SIM_BODY_HALF=$_BH; echo "body_half=$_BH" >> "$D/RUN_INFO"
  else unset SIM_BODY_HALF; fi
  sim_code_md5 >> "$D/RUN_INFO"
else
if ! isf_modes_resolve "${_NR_JSON:-0}"; then echo "[$(date +%T)] 모드 플래그 오류 — 중단"; exit 2; fi
export ISF_WINROS_SHIM=$ISF_M_SHIM      # isaac_field_stack.launch.py 가 winros_bridge 노드에만 shim env 를 준다 (0 이면 예전과 같음)
[ -n "${SIM_SAFETY_PLC:-}" ] && export SIM_SAFETY_PLC=$ISF_M_PLC   # [reconcile 11-06] 정규화 값 (EMU/공백 → emu). 설정 안 했으면 그대로 비워 둔다 (레거시 env 그대로)
if [ "$ISF_M_SHIM" = 1 ] && [ -z "$(ros2 pkg prefix amr_sim_bridge 2>/dev/null)" ]; then
  echo "[$(date +%T)] ISF_WINROS_SHIM=1 인데 amr_sim_bridge 가 빌드되지 않았다 (build_ws.sh --packages-select amr_sim_bridge) — 중단"; exit 2
fi
_RM=; [ "$ISF_M_ROBOT" = simple ] && _RM=simple   # [S6] B: 로봇 launch 에 robot_model:=simple (RSP 도 B xacro). cad·gz 는 예전 그대로 (legacy xacro)
echo "$ISF_M_LINE" >> "$D/RUN_INFO"
if [ -n "$ISF_M_BODY" ]; then echo "body_half=$ISF_M_BODY" >> "$D/RUN_INFO"; else unset SIM_BODY_HALF; fi   # [O45] 분석 도구 (ab_compare.body_w) 가 읽는 줄 — 끔이면 없음
# [reconcile 11-06] 코드 판본 기록 (RUN_INFO 1줄의 harness 태그는 11-05 통합 뒤에도 그대로라 판본을 가리지 못한다). 판 동작은 같다
sim_code_md5 >> "$D/RUN_INFO"
echo "[$(date +%T)] $ISF_M_LINE"
fi
[ -n "$SIM_ALIAS_USED" ] && echo "[$(date +%T)] [alias] ISF_*↔SIM_* 별칭:$SIM_ALIAS_USED"   # [S5 c4] RUN_INFO 는 그대로, 여기에만
if [ "$_RM" = simple ] && [ -z "$(ros2 pkg prefix amr_sim_robots 2>/dev/null)" ]; then   # [S6] (cad 는 위 gz 블록이 검사)
  echo "[$(date +%T)] SIM_ROBOT=simple 인데 amr_sim_robots 가 빌드되지 않았다 (build_ws.sh --packages-select amr_sim_robots) — 중단"; exit 2
fi

# [F29 11-23] SIM_CARTO_TF (공통 모드, 두 백엔드, carto 판만): 빈값·0·off·sim = 끔 (예전 그대로 — env 를 unset 해서 launch 도 아무것도 안 본다,
#   인자·RUN_INFO·lua 에 아무것도 안 더한다 = 옛 판 재현). field = 현장 TF 트리: 시뮬레이터 odom TF 끔 (Isaac run_fleet --no-odom-tf,
#   gz spawn_robot 이 /tf 브리지를 뺌) + /odom child base_link (Isaac --odom-child-frame base_link, gz xacro odom_child_frame:=base_link,
#   현장 roboteq base_frame) + carto lua 현장 그대로 (carto_lua.py --delta none: published_frame base_link, provide_odom_frame true).
#   검사는 여기 (RSP 물리 xacro·월드 전): SIM_LOCALIZATION=cartographer·SIM_CARTO_LUA_BASE=amhs 가 아니면 아무것도 띄우지 않고 중단.
#   켜면 env 를 export (spawn_robot·두 carto launch·field_stack 이 읽는다). REAR_PROBE (호스트 run_scale 쪽) 거부는 run_scale.sh 가 한다.
#   기록 (아래 carto 블록 뒤): RUN_INFO carto_tf= 한 줄, launch.log [F29] 한 줄, AMHS_DEVIATION 로봇마다 DECL 한 줄 (DELTA 2 줄 없어짐)
_CTF=$(sim_carto_tf_norm "${SIM_CARTO_TF:-}") || { echo "[$(date +%T)] SIM_CARTO_TF=${SIM_CARTO_TF} (빈값|0|off|sim|field) — 중단"; exit 2; }
if [ "$_CTF" = field ]; then
  if [ "$(_isf_norm "${SIM_LOCALIZATION:-}")" != cartographer ]; then
    echo "[$(date +%T)] SIM_CARTO_TF=field 는 SIM_LOCALIZATION=cartographer 판에서만 (지금 SIM_LOCALIZATION=${SIM_LOCALIZATION:-빈값} — 시뮬레이터 odom TF 를 끄면 odom->base 를 낼 것이 없다) — 중단"; exit 2
  fi
  if [ "$(_isf_norm "${SIM_CARTO_LUA_BASE:-amhs}")" != amhs ]; then
    echo "[$(date +%T)] SIM_CARTO_TF=field 는 SIM_CARTO_LUA_BASE=amhs 에서만 (지금 ${SIM_CARTO_LUA_BASE} — legacy_copy 에는 sim 2 키가 박혀 있다) — 중단"; exit 2
  fi
  export SIM_CARTO_TF=field
else
  unset SIM_CARTO_TF
fi

# [sw68 field 12-01 정리] SIM_FOOTPRINT 후보 (sw70·sw70d3·sw68 + 코드 overlay) 코드는 지웠다 (마지막 git a109261) — 현장 = sw68 = 기본.
#   남은 것은 막기 하나: 빈값·0·off 만 받고 그 밖 값 (옛 sw70 계획의 '#env SIM_FOOTPRINT=sw70' 포함) 은 기본 판을 옛 이름으로 돌리지 않게 멈춘다
sim_footprint_norm "${SIM_FOOTPRINT:-}" > /dev/null || { echo "[$(date +%T)] SIM_FOOTPRINT=${SIM_FOOTPRINT} removed 12-01 (빈값|0|off 만 — field = sw68, leave SIM_FOOTPRINT empty) — 중단"; exit 2; }   # [sw68 field 12-01 정리]
unset SIM_FOOTPRINT

# [S8] SIM_RSP (공통 모드, 두 백엔드): sim = 예전 그대로 (RSP = 물리 모델과 같은 sim xacro. 인자·RUN_INFO 에 아무것도 안 더한다 = 옛 판 재현).
#   [dflt2 11-20, 사용자 결정 2] 빈값 = v5 (기본 켬 — 명시 v5 와 글자 같음. 센서 자세 대조도 기본 판마다). gz cad 는 캐시가 있어야 한다 (아래, 없으면 rc 2).
#   v5 = 로봇 launch 에 rsp:=v5 — RSP 만 amhs mobile_robot_description/launch/description.launch.py robot_model:=v5 (물리 모델 그대로;
#   gz 스폰은 sim xacro 를 -string 으로, launch/rsp_mode.py). 켜기 전에 센서 자세 대조 (계획서 3.1절 preflight·4.8절 "data 대조 먼저"):
#   v5 URDF 대 물리 모델 (sim xacro, Isaac 이면 run_fleet.py LIDARS·IMU 도) 의 base_link·라이다 둘·imu_link 자세 차 ≤ 1e-6
#   (amr_sim_robots/tools/rsp_tf_check.py). FAIL 이면 아무것도 띄우지 않고 중단. 기록: <판>/RSP_CHECK, <판>/rsp_check/*.urdf, RUN_INFO rsp= 줄.
#   로봇 launch 인자는 SIM_FIELD_LAUNCH 뒤에 rsp:=v5 를 붙여 준다 (Isaac 의 sim_backend:=isaac 과 같은 자리 — 로봇 루프는 그대로)
_RSP=$(_isf_norm "${SIM_RSP:-}")
case "$_RSP" in ''|v5) _RSP=v5;; sim) _RSP=;; *) echo "[$(date +%T)] SIM_RSP=$_RSP (빈값|sim|v5) — 중단"; exit 2;; esac   # [dflt2] 빈값 = v5
if [ "$_RSP" = v5 ]; then
  # [S8 점검] 물리 xacro 를 아는 로봇만 (legacy·simple). 그 밖은 대조 상대가 틀리므로 멈춘다
  #   [S7·S8 합침] gz cad (A) = amr_sim_robots/urdf/cad.urdf.xacro + 위 gz 블록의 캐시·collision·scanband (스폰되는 물리 모델과 같은 인자).
  #   dry 는 캐시를 만들지 않으므로 (위 gz 블록) 캐시가 없으면 대조할 수 없다 — 멈춘다
  case "$_RM" in ''|simple|cad) ;; *) echo "[$(date +%T)] SIM_RSP=v5: robot=$_RM 의 물리 xacro 대조를 모른다 (legacy|simple|cad 만, S8_DESIGN.md 8장 4번) — 중단"; exit 2;; esac
  if [ "$_RM" = cad ] && [ ! -f "${SIM_CAD_GZ_DIR:-}/cad_gz.yaml" ]; then
    echo "[$(date +%T)] SIM_RSP=${SIM_RSP:-빈값 (= v5)} + SIM_ROBOT=cad: 캐시 ${SIM_CAD_GZ_DIR:-(없음)} 에 cad_gz.yaml 이 없다 (dry 는 캐시를 만들지 않는다 — cad_gz_assets.py ensure 를 먼저, 또는 SIM_CAD_GZ_CACHE, 옛 동작은 SIM_RSP=sim) — 중단"; exit 2
  fi
  _RSPD="$D/rsp_check"; mkdir -p "$_RSPD"
  _RSP_MRD=$(ros2 pkg prefix mobile_robot_description 2>/dev/null)/share/mobile_robot_description
  _RSP_PHYS=$(ros2 pkg prefix mobile_robot_gz_sim 2>/dev/null)/share/mobile_robot_gz_sim/urdf/mobile_robot_gz.urdf.xacro
  _RSP_PHYS_ARGS=()
  [ "$_RM" = simple ] && _RSP_PHYS=$(ros2 pkg prefix amr_sim_robots 2>/dev/null)/share/amr_sim_robots/urdf/simple.urdf.xacro
  if [ "$_RM" = cad ]; then
    _RSP_PHYS=$(ros2 pkg prefix amr_sim_robots 2>/dev/null)/share/amr_sim_robots/urdf/cad.urdf.xacro
    _RSP_PHYS_ARGS=(cad_gz_dir:=$SIM_CAD_GZ_DIR cad_collision:=${SIM_GZ_CAD_COLLISION:-hull} cad_scanband:=${SIM_GZ_CAD_SCANBAND:-skin})
    [ -n "${SIM_BODY_HALF:-}" ] && _RSP_PHYS_ARGS+=(body_half:=$SIM_BODY_HALF)   # [O45]
  fi
  [ "$_CTF" = field ] && [ "$SIM_BACKEND" = gz ] && _RSP_PHYS_ARGS+=(odom_child_frame:=base_link)   # [F29] gz 스폰 xacro 와 같은 인자 (Isaac 물리 모델은 run_fleet)
  if [ ! -f "$_RSP_MRD/launch/description.launch.py" ] || ! xacro "$_RSP_MRD/urdf/mobile_robot.urdf.xacro" robot_model:=v5 > "$_RSPD/v5.urdf" 2> "$_RSPD/xacro.err" \
     || ! xacro "$_RSP_PHYS" "${_RSP_PHYS_ARGS[@]}" > "$_RSPD/phys.urdf" 2>> "$_RSPD/xacro.err"; then
    echo "[$(date +%T)] SIM_RSP=v5: amhs description.launch.py·v5 xacro 또는 물리 xacro 를 못 펼쳤다 ($_RSPD/xacro.err) — 중단"; exit 2
  fi
  _RSP_SRC=("$_RSPD/phys.urdf"); [ "$SIM_BACKEND" = isaac ] && _RSP_SRC+=("$ISAAC_DIR/run_fleet.py")
  if ! python3 -I "$SIM_REPO/amr_sim_robots/tools/rsp_tf_check.py" "$_RSPD/v5.urdf" "${_RSP_SRC[@]}" --report "$D/RSP_CHECK" > /dev/null; then
    echo "[$(date +%T)] SIM_RSP=v5: 센서 자세 대조 실패 — 중단:"; grep -E '^(FAIL|RESULT)' "$D/RSP_CHECK" 2>/dev/null | head -5; exit 2
  fi
  echo "rsp=v5 v5_urdf_sha256=$(sha256sum < "$_RSPD/v5.urdf" | cut -c1-16) phys_urdf_sha256=$(sha256sum < "$_RSPD/phys.urdf" | cut -c1-16) description_launch_md5=$(_isf_md5 "$_RSP_MRD/launch/description.launch.py") tf_check=$(sed -n 's/^RESULT //p' "$D/RSP_CHECK" | cut -d' ' -f1)" >> "$D/RUN_INFO"
  echo "[$(date +%T)] [S8] SIM_RSP=v5: RSP = amhs description.launch.py robot_model:=v5, 센서 자세 대조 $(grep -c '^PASS' "$D/RSP_CHECK") PASS"
  SIM_FIELD_LAUNCH+=(rsp:=v5)
fi

# [S9] SIM_CARTO_P2L (공통 모드, 두 백엔드, carto 판만): 0 = 예전 그대로 (인자·RUN_INFO 에 아무것도 안 더한다 = 옛 판 재현).
#   [dflt2 11-20, 사용자 결정 2] 빈값 = carto 판이면 1 (명시 1 과 글자 같음), AMCL·truth 판이면 끔 (FAIL 아님). 명시 1·cm + AMCL 은 그대로 FAIL.
#   1  = 로봇 launch 끝에 carto_p2l:=1 — simulation.launch.py 가 amhs pointcloud_to_laserscan_scan.launch.py 를 그대로 include
#        (현장 mobile_robot_localization.sh:41 과 같은 노드, use_sim_time 만 SetParameter) 하고 Nav2 params 에 sim_overlay_scan.yaml 을 얹지 않는다
#        → 두 costmap obstacle_layer.scan_points2.topic = 현장 /scan_laserscan (launch/carto_p2l.py).
#   cm = 위 + sim_overlay_cm.yaml 도 뺀다 → collision_monitor laser_scan_source = 현장 pointcloud /scan_matched_points2 (source_timeout 0.8 s).
#   검사는 여기 (월드를 띄우기 전): cartographer 가 아니면 (입력 /scan_matched_points2 가 없다)·패키지·launch 가 없으면 아무것도 띄우지 않고 중단.
#   기록 (아래 carto 블록 뒤): RUN_INFO carto_p2l= 한 줄 (Isaac modes 줄에는 넣지 않는다 — 예전 판과 글자 같게), effective_<로봇>/carto_p2l.json
#   (launch 가 씀), AMHS_DEVIATION 은 scan SIM 2 줄 (cm 4 줄) 이 빠지고 로봇마다 DECL 한 줄 (audit_effective.py audit_p2l). 설계 docs/history/exec_s9/S9_DESIGN.md 2장
_P2L=$(sim_carto_p2l_norm "${SIM_CARTO_P2L:-}" "$(_isf_norm "${SIM_LOCALIZATION:-}")") || { echo "[$(date +%T)] SIM_CARTO_P2L=${SIM_CARTO_P2L} (빈값|0|1|cm) — 중단"; exit 2; }
if [ -n "$_P2L" ]; then
  if [ "$(_isf_norm "${SIM_LOCALIZATION:-}")" != cartographer ]; then
    echo "[$(date +%T)] SIM_CARTO_P2L=$_P2L 는 SIM_LOCALIZATION=cartographer 판에서만 (지금 SIM_LOCALIZATION=${SIM_LOCALIZATION:-빈값} — 입력 /scan_matched_points2 가 없다) — 중단"; exit 2
  fi
  _P2L_L="$(ros2 pkg prefix pointcloud_to_laserscan 2>/dev/null)/share/pointcloud_to_laserscan/launch/pointcloud_to_laserscan_scan.launch.py"
  if [ ! -f "$_P2L_L" ] || [ ! -x "$(ros2 pkg prefix pointcloud_to_laserscan 2>/dev/null)/lib/pointcloud_to_laserscan/pointcloud_to_laserscan_node" ]; then
    echo "[$(date +%T)] SIM_CARTO_P2L=$_P2L 인데 pointcloud_to_laserscan 이 빌드되지 않았다 (build_ws.sh --packages-select pointcloud_to_laserscan) — 중단"; exit 2
  fi
  _P2L_KEYS=global_costmap.global_costmap.ros__parameters.obstacle_layer.scan_points2.topic,local_costmap.local_costmap.ros__parameters.obstacle_layer.scan_points2.topic
  [ "$_P2L" = cm ] && _P2L_KEYS=$_P2L_KEYS,collision_monitor.ros__parameters.laser_scan_source.type,collision_monitor.ros__parameters.laser_scan_source.topic
fi

# [S9 항목 3] SIM_FIELD_INCLUDE (공통 모드, 두 백엔드): 빈값 = launch/field_include.py DEFAULT (로봇 launch 에 인자를 안 붙인다).
#   0 = 현장 노드 재선언 (S9 전), ac = 노드 속성이 같은 A 여섯 (scan_merger·navigation_manager·nav_safety·robot_status·roi_range·nav_stuck)
#   + fleet_decision (안쪽 launch, my_id:=<로봇별>) 을 amhs launch 그대로 include, 1 = ac + velocity_modifier·winros_bridge (emulate_tty 없어짐 → 로그 모양).
#   use_sim_time 만 SetParameter (GroupAction scoped). 시험 env (SIM_CMD_SERVICES·SIM_NAV2_OVERLAY navigation_manager_node·SIM_NAV_STUCK_TIMEOUT)·FLEET_CFG
#   가 있으면 그 노드만 재선언 (RUN_INFO redeclare=<노드>:<이유>). 1 + SIM_LONGRUN_QUIET=1 은 여기서 (월드 전) 중단.
#   기록 (carto 블록 뒤): 모드가 0 이 아니거나 env 를 줬으면 RUN_INFO field_include= 한 줄, effective_<로봇>/field_include.json (launch 가 씀),
#   AMHS_DEVIATION 로봇마다 DECL 한 줄 (audit_effective.py audit_field_include). 현장 값으로 바뀌는 키 0. 설계 docs/history/exec_s9/S9_DESIGN.md 3장
_FI=$(sim_field_include_norm "${SIM_FIELD_INCLUDE:-}") || { echo "[$(date +%T)] SIM_FIELD_INCLUDE=${SIM_FIELD_INCLUDE} (빈값|0|ac|1) — 중단"; exit 2; }
_FI_RI=$(SIM_FIELD_INCLUDE=$_FI python3 -B "$SIM_PKG/launch/field_include.py" --runinfo ${FLEET_CFG:+--fleet-config "$FLEET_CFG"} 2>&1) \
  || { echo "[$(date +%T)] SIM_FIELD_INCLUDE=${SIM_FIELD_INCLUDE:-빈값}: $_FI_RI — 중단"; exit 2; }
case "$_FI_RI" in field_include=*) ;; *) echo "[$(date +%T)] field_include.py --runinfo 출력이 이상하다: $_FI_RI — 중단"; exit 2;; esac

# [S9 항목 4] SIM_NAV2_LAUNCH (공통 모드, 두 백엔드): copy = 사본 GZ/launch/navigation_launch_gz.py (controller_server LD_PRELOAD,
#   로봇 launch 에 인자를 안 붙인다 = 옛 판 재현). [dflt2 11-20, 사용자 결정 2] 빈값 = amhs (기본 켬, 명시 amhs 와 글자 같음). amhs = 로봇 launch 끝에 nav2_launch:=amhs — simulation.launch.py 가 amhs amr_bringup/launch/navigation_launch.py 를
#   그대로 include (use_composition False, 노드 13 개·params·remap 은 사본과 같고 controller_server LD_PRELOAD 만 없다 — launch/nav2_launch.py).
#   preload 없이 맞는 전제: libcontroller_server_core.so 가 install/nav2_controller/lib 로 풀린다 (같은 soname 을 amr_controller 도 만든다).
#   여기서 (월드 전) ldd 로 보고 아니면 중단 (fail-closed — 패키지가 늘어 LD_LIBRARY_PATH 순서가 바뀌는 경우). amhs launch 가 없어도 중단.
#   기록 (아래 field_include 기록 뒤): RUN_INFO nav2_launch= 한 줄, effective_<로봇>/nav2_launch.json (launch 가 씀), AMHS_DEVIATION 로봇마다 DECL 한 줄
#   (audit_effective.py audit_nav2). 현장 값으로 바뀌는 params 키 0. 설계 docs/history/exec_s9/S9_DESIGN.md 4장
_N2L=$(sim_nav2_launch_norm "${SIM_NAV2_LAUNCH:-}") || { echo "[$(date +%T)] SIM_NAV2_LAUNCH=${SIM_NAV2_LAUNCH} (빈값|amhs — copy 는 12-07 에 지움) — 중단"; exit 2; }   # [dflt2] 빈값 = amhs
if [ -n "$_N2L" ]; then
  _N2L_L="$(ros2 pkg prefix amr_bringup 2>/dev/null)/share/amr_bringup/launch/navigation_launch.py"
  [ -f "$_N2L_L" ] || { echo "[$(date +%T)] SIM_NAV2_LAUNCH=$_N2L 인데 amhs navigation_launch.py 가 없다 ($_N2L_L) — 중단"; exit 2; }
  _N2L_NC=$(ros2 pkg prefix nav2_controller 2>/dev/null)
  _N2L_CORE=$(ldd "$_N2L_NC/lib/nav2_controller/controller_server" 2>/dev/null | awk '$1 == "libcontroller_server_core.so" {print $3}')
  case "$_N2L_CORE" in
    "$_N2L_NC"/lib/libcontroller_server_core.so) ;;
    *) echo "[$(date +%T)] SIM_NAV2_LAUNCH=$_N2L: preload 없이 controller_server 의 libcontroller_server_core.so 가 ${_N2L_CORE:-(못 찾음)} 로 풀린다 (기대 $_N2L_NC/lib — amr_controller 판이 앞서면 undefined symbol) — 중단"; exit 2;;
  esac
  # [S9 항목 4 판 뒤] preload 의 다른 하나 libposition_goal_checker.so 는 rotation_shim 플러그인이 NEEDED 로 올린다 (판 maps: preload 없이도 같은 파일).
  #   그것도 nav2_controller 판으로 풀리는지 본다 (같은 soname 을 amr_controller 도 만든다). 패키지가 없으면 검사하지 않는다 (플러그인을 안 쓰면 안 올라온다)
  _N2L_RS="$(ros2 pkg prefix nav2_rotation_shim_controller 2>/dev/null)/lib/libnav2_rotation_shim_controller.so"
  if [ -f "$_N2L_RS" ]; then
    _N2L_PG=$(ldd "$_N2L_RS" 2>/dev/null | awk '$1 == "libposition_goal_checker.so" {print $3}')
    [ "$_N2L_PG" = "$_N2L_NC/lib/libposition_goal_checker.so" ] || { echo "[$(date +%T)] SIM_NAV2_LAUNCH=$_N2L: rotation_shim 의 libposition_goal_checker.so 가 ${_N2L_PG:-(못 찾음)} 로 풀린다 (기대 $_N2L_NC/lib) — 중단"; exit 2; }
  fi
fi

# [N18 12-07] SIM_NAV2_COMPOSITION (공통 모드, 기본 끔): 1 이면 현장처럼 Nav2 navigation 노드를 component_container_isolated 'nav2_container'
#   하나에 조합 (launch/nav2_launch.py). SIM_NAV2_LAUNCH 가 amhs (빈값 = amhs) 일 때만. 켰을 때만 RUN_INFO 줄 (끔이면 예전 그대로)
_N2C=$(_isf_norm "${SIM_NAV2_COMPOSITION:-}")
case "$_N2C" in ''|0|off|false|no) _N2C=; unset SIM_NAV2_COMPOSITION;; 1|on|true|yes) _N2C=1;;
  *) echo "[$(date +%T)] SIM_NAV2_COMPOSITION=$_N2C (빈값|0|1) — 중단"; exit 2;; esac
if [ -n "$_N2C" ]; then
  [ "$_N2L" = amhs ] || { echo "[$(date +%T)] SIM_NAV2_COMPOSITION=1 은 SIM_NAV2_LAUNCH=amhs (빈값) 에서만 — 중단"; exit 2; }
  [ -x "$(ros2 pkg prefix rclcpp_components 2>/dev/null)/lib/rclcpp_components/component_container_isolated" ] \
    || { echo "[$(date +%T)] SIM_NAV2_COMPOSITION=1 인데 component_container_isolated 가 없다 — 중단"; exit 2; }
  export SIM_NAV2_COMPOSITION=1; echo "nav2_composition=1 container=nav2_container" >> "$D/RUN_INFO"
fi

# [N12 12-07] SIM_CMD_TIMEOUT (공통 모드, 기본 끔): 0.1–5.0 s 면 바퀴 명령 시한 (현장 Roboteq RWD 1000 ms 흉내, amr_sim_bridge cmd_watchdog).
#   field_stack 이 노드를 더하고, gz 브리지 (spawn_robot)·Isaac (--cmd-topic) 이 /cmd_vel_wd 를 받는다. 켰을 때만 RUN_INFO 줄
_CTO=$(_isf_norm "${SIM_CMD_TIMEOUT:-}")
case "$_CTO" in ''|0|off|false|no) _CTO=; unset SIM_CMD_TIMEOUT;;
  *) awk -v v="$_CTO" 'BEGIN{exit !(v ~ /^[0-9]*\.?[0-9]+$/ && v+0 >= 0.1 && v+0 <= 5.0)}' || { echo "[$(date +%T)] SIM_CMD_TIMEOUT=$_CTO (빈값|0|0.1–5.0 s) — 중단"; exit 2; }
     [ -n "$(ros2 pkg prefix amr_sim_bridge 2>/dev/null)" ] && [ -x "$(ros2 pkg prefix amr_sim_bridge)/lib/amr_sim_bridge/cmd_watchdog" ] \
       || { echo "[$(date +%T)] SIM_CMD_TIMEOUT 켬인데 amr_sim_bridge cmd_watchdog 이 없다 (build_ws.sh --packages-select amr_sim_bridge) — 중단"; exit 2; }
     export SIM_CMD_TIMEOUT=$_CTO; echo "cmd_timeout=$_CTO node=cmd_watchdog out=/cmd_vel_wd" >> "$D/RUN_INFO";;
esac

# [10-08 W2 PV-PIP] PV_OVERLAY=<overlay install 폴더> (계획의 '#env PV_OVERLAY=~/volume/work/pv_fix_ws/install')
#   이면 main install **뒤에** overlay 를 source 해서 ament 가 replan_monitor (path_validator_node 실행 파일·config·launch)
#   를 overlay 에서 찾게 한다. 다른 패키지는 그대로 main install. 비어 있으면 예전과 똑같다 (amhs 빌드 = 대조군).
#   기록: <폴더>/PV_INFO (overlay·prefix·binary md5), 스택 기동 뒤 실제 떠 있는 실행 파일은 <폴더>/PV_EXE.
if [ -n "$PV_OVERLAY" ]; then
  if [ ! -f "$PV_OVERLAY/setup.bash" ]; then echo "[$(date +%T)] PV_OVERLAY setup.bash 없음: $PV_OVERLAY — 중단"; exit 4; fi
  source "$PV_OVERLAY/setup.bash" >/dev/null 2>&1
fi
_PV_PREFIX=$(ros2 pkg prefix replan_monitor 2>/dev/null)
if [ -n "$PV_OVERLAY" ] && [ "${_PV_PREFIX#$PV_OVERLAY}" = "$_PV_PREFIX" ]; then
  echo "[$(date +%T)] PV_OVERLAY=$PV_OVERLAY 인데 replan_monitor 가 $_PV_PREFIX 로 풀린다 — 중단"; exit 4
fi
{ echo "pv_overlay=${PV_OVERLAY:-none}"
  echo "replan_monitor_prefix=$_PV_PREFIX"
  echo "path_validator_bin_md5=$(md5sum "$_PV_PREFIX/lib/replan_monitor/path_validator_node" 2>/dev/null | cut -c1-8) $(readlink -f "$_PV_PREFIX/lib/replan_monitor/path_validator_node")"
  echo "path_validator_params_md5=$(md5sum "$_PV_PREFIX/share/replan_monitor/config/path_validator.params.yaml" 2>/dev/null | cut -c1-8)"
  # [10-10 W1 사이드이펙트 R7] overlay 에 multi_agent_nav2 (AgentLayer) 가 있으면 planner_server 가 그것을 로드한다 — 기록
  _MA_PREFIX=$(ros2 pkg prefix multi_agent_nav2 2>/dev/null)
  echo "multi_agent_nav2_prefix=$_MA_PREFIX lib_md5=$(md5sum "$_MA_PREFIX/lib/libmulti_agent_nav2.so" 2>/dev/null | cut -c1-8)"
  # [10-10 W1-3] 현장 순서 재현 지연과 Nav2 overlay 도 남긴다 (판마다 (topic)/(seed) 경로 해석용)
  echo "pv_start_delay_sec=${PV_START_DELAY_SEC:-0} sim_nav2_overlay=${SIM_NAV2_OVERLAY:-none}"
} > "$D/PV_INFO"
# [10-10 W1 사이드이펙트 R7] global always_send_full_costmap: false overlay 는 갱신분 merge 판 path_validator 와만 쓴다
if echo "${SIM_NAV2_OVERLAY:-}" | grep -q 'global_costmap_updates'; then
  if ! grep -q 'global_costmap_service' "$_PV_PREFIX/share/replan_monitor/config/path_validator.params.yaml" 2>/dev/null || [ "${POLICY:-v1}" = "v2" ]; then
    echo "[$(date +%T)] global_costmap_updates overlay 인데 path_validator 가 갱신분 merge 판이 아니다 (PV_OVERLAY=${PV_OVERLAY:-none}, POLICY=${POLICY:-v1}) — 중단"; exit 4
  fi
fi
# [10-10 W1-3] AgentLayer mask 갱신분 전송 overlay (agent_mask_updates: full_mask_publish false) 는
#   (1) W1-2/3 path_validator (mask mirror + self-contained + global geometry seed — params 의 agent_mask_seed_from_global 이 W1-3 marker),
#   (2) full_mask_publish 를 아는 AgentLayer (.so 안에 그 문자열), (3) POLICY/LAYER v1 과만 쓴다.
#   예전 path_validator 와 쓰면 mask 가 얼어붙고 (S2-OPS-1, 현장 순서면 null), LAYER=v2 복제본은 이 param 이 없어 overlay 가 무시된다.
if echo "${SIM_NAV2_OVERLAY:-}" | grep -q 'agent_mask_updates'; then
  _PV_YAML="$_PV_PREFIX/share/replan_monitor/config/path_validator.params.yaml"
  _MA_LIB="$(ros2 pkg prefix multi_agent_nav2 2>/dev/null)/lib/libmulti_agent_nav2.so"
  if ! grep -q 'agent_mask_self_contained_updates' "$_PV_YAML" 2>/dev/null \
     || ! grep -q 'agent_mask_seed_from_global' "$_PV_YAML" 2>/dev/null \
     || ! grep -aq 'full_mask_publish' "$_MA_LIB" 2>/dev/null \
     || [ "${POLICY:-v1}" = "v2" ] || [ "${LAYER:-v1}" = "v2" ]; then
    echo "[$(date +%T)] agent_mask_updates overlay 인데 path_validator 가 W1-3 판이 아니거나 AgentLayer 가 full_mask_publish 를 모른다 (PV_OVERLAY=${PV_OVERLAY:-none}, POLICY=${POLICY:-v1}, LAYER=${LAYER:-v1}, lib=$_MA_LIB) — 중단"; exit 4
  fi
  # [10-10 W1-3][리뷰] global_costmap_probe.py (GCM_PROBE=1) 는 mask full topic (raw_costmap_raw) 만 구독한다. update 방식이면
  #   그 probe 의 mask 는 첫 full (현장 순서면 비어 있음) 에서 멈춰 agent/static 귀속이 판 내내 틀린다. AgentLayer 의
  #   "full-only 소비자" WARN 은 PV 가 _updates 를 구독하면 나오지 않으므로 여기서 막는다.
  if [ "${GCM_PROBE:-0}" = "1" ]; then
    echo "[$(date +%T)] agent_mask_updates overlay 와 GCM_PROBE=1 은 같이 쓰지 않는다 (probe 가 mask full 만 받아 귀속이 틀린다) — 중단"; exit 4
  fi
fi
# [10-10 W1 amhs 반영][리뷰] 위 guard 는 overlay 이름만 본다. 이제 amhs 현장 nav2_params.yaml 자체가 두 agent_layer 에
#   full_mask_publish: false 를 갖고 있어 (W1 반영), overlay 없이도 모든 sim 판이 update 방식이다. 그래서 이 판이 **실제로 로드할**
#   params (field_stack 과 같은 순서: 현장 파일 → sim_overlay(+amcl) → SIM_NAV2_OVERLAY) 의 global agent_layer.full_mask_publish 를 계산해,
#   mask 가 update 방식인데 full topic 만 받는 소비자가 있으면 막는다:
#     POLICY=v2 (replan_monitor_v2 는 raw_costmap_raw 만 구독), GCM_PROBE=1, W1-3 marker 없는 path_validator (예전 PV_OVERLAY).
#   셋 다 mask 가 첫 full (현장 순서면 빈 mask) 에서 얼어붙어 agent/static 귀속이 판 내내 틀린다 (S2-OPS-1). 경고 없이 A/B 가 무효가 된다.
#   update 방식이 아닌 경우: LAYER=v2 (복제 plugin 은 이 param 이 없고 매 사이클 full), 풀린 AgentLayer 가 full_mask_publish 를 모름.
#   해법: SIM_NAV2_OVERLAY 에 experiments/overlays/agent_mask_full.yaml (full_mask_publish: true) 를 준다. 계산이 안 되면 막는다 (fail-closed).
_FMP=$(python3 - <<'PY' 2>/dev/null
import os, importlib.util, yaml
from ament_index_python.packages import get_package_share_directory
p = os.path.join(get_package_share_directory('mobile_robot_gz_sim'), 'scripts', 'make_sim_params.py')
spec = importlib.util.spec_from_file_location('make_sim_params', p)
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
data = m.build(localization='amcl')          # carto 판도 AMCL params 로 계산한다 (Isaac carto 와 같은 한계, d3 에서 gz carto 도 같다)
for ov in [x.strip() for x in os.environ.get('SIM_NAV2_OVERLAY', '').split(',') if x.strip()]:
    with open(ov) as f:
        m._deep_merge(data, yaml.safe_load(f) or {})
out = []
for cm in ('global_costmap', 'local_costmap'):
    rp = ((data.get(cm) or {}).get(cm) or {}).get('ros__parameters') or {}
    al = rp.get('agent_layer')
    if 'agent_layer' not in (rp.get('plugins') or []) or not isinstance(al, dict):
        out.append(f'{cm}=absent'); continue
    v = al.get('full_mask_publish', True)    # code 기본값 true
    out.append(f"{cm}={'false' if (v is False or str(v).strip().lower() == 'false') else 'true'}")
print(' '.join(out))
PY
)
if [ -z "$_FMP" ]; then
  echo "[$(date +%T)] 이 판이 로드할 nav2 params 의 agent_layer.full_mask_publish 를 계산하지 못했다 (make_sim_params / SIM_NAV2_OVERLAY=${SIM_NAV2_OVERLAY:-none}) — 중단"; exit 4
fi
_MA_LIB2="$(ros2 pkg prefix multi_agent_nav2 2>/dev/null)/lib/libmulti_agent_nav2.so"
_MASK_MODE=full
if echo "$_FMP" | grep -q 'global_costmap=false' && [ "${LAYER:-v1}" != "v2" ] && grep -aq 'full_mask_publish' "$_MA_LIB2" 2>/dev/null; then
  _MASK_MODE=updates
fi
echo "agent_full_mask_publish: $_FMP agent_layer=${LAYER:-v1} mask_mode=$_MASK_MODE" >> "$D/PV_INFO"
if [ "$_MASK_MODE" = "updates" ]; then
  _PV_YAML2="$_PV_PREFIX/share/replan_monitor/config/path_validator.params.yaml"
  _FMP_WHY=""
  [ "${POLICY:-v1}" = "v2" ] && _FMP_WHY="POLICY=v2 (replan_monitor_v2 는 raw_costmap_raw 만 구독)"
  [ "${GCM_PROBE:-0}" = "1" ] && _FMP_WHY="$_FMP_WHY / GCM_PROBE=1 (probe 는 mask full 만 구독)"
  if ! grep -q 'agent_mask_self_contained_updates' "$_PV_YAML2" 2>/dev/null || ! grep -q 'agent_mask_seed_from_global' "$_PV_YAML2" 2>/dev/null; then
    _FMP_WHY="$_FMP_WHY / path_validator 가 W1-3 판이 아니다 (prefix=$_PV_PREFIX)"
  fi
  if [ -n "$_FMP_WHY" ]; then
    echo "[$(date +%T)] AgentLayer mask 가 update 방식 ($_FMP, 현장 nav2_params 기본값 포함) 인데 full topic 만 받는 소비자가 있다: ${_FMP_WHY# / }."
    echo "    SIM_NAV2_OVERLAY 에 $SIM_H/experiments/overlays/agent_mask_full.yaml 을 더해 full 방식으로 띄울 것 — 중단"; exit 4
  fi
fi
# [10-10 W1-4][리뷰] DiffPublisherLayer overlay (global_costmap_diff_publisher.yaml) 는 그 plugin 패키지 (ammr_costmap_diff_publisher) 가
#   풀릴 때만 쓴다 — 지금은 pv_w4_ws/install 에만 있다 (main install·pv_w2·pv_w3 에는 없음). 없으면 planner_server 의 pluginlib 이
#   class 를 못 찾아 global_costmap configure 가 실패하고 Nav2 가 activate 되지 않는데, relay·ab_queue 는 그대로 16/40 분을 돈다.
#   PV_OVERLAY 가 있으면 그 overlay 에서 풀려야 한다 (다른 곳의 옛 빌드를 집지 않게).
if echo "${SIM_NAV2_OVERLAY:-}" | grep -q 'global_costmap_diff_publisher'; then
  _DP_PREFIX=$(ros2 pkg prefix ammr_costmap_diff_publisher 2>/dev/null)
  if [ -z "$_DP_PREFIX" ] || [ ! -f "$_DP_PREFIX/lib/libammr_costmap_diff_publisher.so" ] \
     || { [ -n "$PV_OVERLAY" ] && [ "${_DP_PREFIX#$PV_OVERLAY}" = "$_DP_PREFIX" ]; }; then
    echo "[$(date +%T)] global_costmap_diff_publisher overlay 인데 ammr_costmap_diff_publisher 가 풀리지 않거나 PV_OVERLAY 밖이다 (prefix=${_DP_PREFIX:-없음}, PV_OVERLAY=${PV_OVERLAY:-none}) — 중단"; exit 4
  fi
  echo "diff_publisher_prefix=$_DP_PREFIX lib_md5=$(md5sum "$_DP_PREFIX/lib/libammr_costmap_diff_publisher.so" 2>/dev/null | cut -c1-8)" >> "$D/PV_INFO"
fi
# [10-10 W1-5] FastClearLayer overlay (global_costmap_fast_clear.yaml) 는 넷이 짝이 맞을 때만 쓴다 — 하나라도 어긋나면
#   Nav2 가 안 뜨거나 (class 없음 / plugin 키 없는 diff_publisher), 관리자·BT 중 한쪽만 빠른 clear 를 불러 측정이 섞인다.
#   (1) diff overlay 가 같이 있고 fast overlay 보다 앞 (fast overlay 는 plugins 목록만 다시 쓰고 diff_publisher 설정 블록은 diff overlay 에 있다)
#   (2) libammr_costmap_fast_clear.so 가 PV_OVERLAY 에서 풀린다
#   (3) navigation_manager 가 PV_OVERLAY 에서 풀리고 global_costmap_clear_service param 을 안다 (모르면 overlay 값이 소리 없이 무시된다)
#   (4) SIM_BT_THROUGH_POSES 파일에 fast 서비스 이름이 있다 (*_fastclear.xml)
if echo "${SIM_NAV2_OVERLAY:-}" | grep -q 'global_costmap_fast_clear'; then
  _OVS=$(echo "$SIM_NAV2_OVERLAY" | tr ',' '\n' | sed 's/^[[:space:]]*//; s/[[:space:]]*$//')
  _I_DIFF=$(echo "$_OVS" | grep -n 'global_costmap_diff_publisher' | head -1 | cut -d: -f1)
  _I_FAST=$(echo "$_OVS" | grep -n 'global_costmap_fast_clear' | head -1 | cut -d: -f1)
  _FC_PREFIX=$(ros2 pkg prefix ammr_costmap_diff_publisher 2>/dev/null)
  _NM_PREFIX=$(ros2 pkg prefix navigation_manager 2>/dev/null)
  _NM_PY=$(find "$_NM_PREFIX/lib" -name navigation_manager_cmd_node.py -path '*site-packages/navigation_manager/*' 2>/dev/null | head -1)
  _FC_WHY=""
  if [ -z "$_I_DIFF" ] || [ "$_I_DIFF" -gt "$_I_FAST" ]; then _FC_WHY="diff overlay 가 없거나 fast overlay 뒤에 있다"; fi
  if [ -z "$_FC_PREFIX" ] || [ ! -f "$_FC_PREFIX/lib/libammr_costmap_fast_clear.so" ] \
     || { [ -n "$PV_OVERLAY" ] && [ "${_FC_PREFIX#$PV_OVERLAY}" = "$_FC_PREFIX" ]; }; then
    _FC_WHY="$_FC_WHY / libammr_costmap_fast_clear.so 가 없거나 PV_OVERLAY 밖 (prefix=${_FC_PREFIX:-없음})"
  fi
  if [ -z "$_NM_PY" ] || ! grep -q 'global_costmap_clear_service' "$_NM_PY" 2>/dev/null \
     || { [ -n "$PV_OVERLAY" ] && [ "${_NM_PREFIX#$PV_OVERLAY}" = "$_NM_PREFIX" ]; }; then
    _FC_WHY="$_FC_WHY / navigation_manager 가 global_costmap_clear_service 를 모르거나 PV_OVERLAY 밖 (prefix=${_NM_PREFIX:-없음})"
  fi
  if [ -z "${SIM_BT_THROUGH_POSES:-}" ] || ! grep -q 'fast_clear/clear_entirely' "$SIM_BT_THROUGH_POSES" 2>/dev/null; then
    _FC_WHY="$_FC_WHY / SIM_BT_THROUGH_POSES 가 fast clear BT 가 아니다 (${SIM_BT_THROUGH_POSES:-없음})"
  fi
  if [ -n "$_FC_WHY" ]; then
    echo "[$(date +%T)] global_costmap_fast_clear overlay 짝이 안 맞는다: ${_FC_WHY# / } (PV_OVERLAY=${PV_OVERLAY:-none}) — 중단"; exit 4
  fi
  echo "fast_clear_lib_md5=$(md5sum "$_FC_PREFIX/lib/libammr_costmap_fast_clear.so" | cut -c1-8) navmgr_prefix=$_NM_PREFIX navmgr_cmd_md5=$(md5sum "$_NM_PY" | cut -c1-8) bt=$(basename "$SIM_BT_THROUGH_POSES") bt_md5=$(md5sum "$SIM_BT_THROUGH_POSES" | cut -c1-8)" >> "$D/PV_INFO"
fi
echo "[$(date +%T)] path_validator: $(tr '\n' ' ' < "$D/PV_INFO")"
# [12-07 공개 정리] F54 sim 사본 AgentLayer (multi_agent_nav2_sim) 기록·검사 블록 지움 (사본 패키지 삭제 — OPEN_ITEMS O02 에 되살릴 커밋)

# 1. netns (이름·서브넷은 백엔드마다 다르다 — sim_backend_<값>.sh. 컨테이너가 host network 라 $SIM_VETH_AMR 은 호스트 netns 에
#    생긴다 — 그래서 백엔드끼리 이름과 서브넷이 겹치면 안 된다.)
#    [주의] 다른 이름의 netns·veth 는 절대 지우지 않는다. 이 백엔드 것 ($SIM_NETNS / $SIM_VETH_AMR) 만 다시 만든다.
if [ $_DRY = 1 ]; then
  _dry "netns $SIM_NETNS veth $SIM_VETH_AMR($SIM_ROBOT_IP)<->$SIM_VETH_FLEET($SIM_SERVER_IP)"
elif ! sudo ip netns exec $SIM_NETNS true 2>/dev/null || ! ip -br addr show $SIM_VETH_AMR 2>/dev/null | grep -q "$SIM_ROBOT_IP/"; then
  sudo ip netns del $SIM_NETNS 2>/dev/null; sudo ip link del $SIM_VETH_AMR 2>/dev/null
  sudo ip netns add $SIM_NETNS && sudo ip link add $SIM_VETH_AMR type veth peer name $SIM_VETH_FLEET \
    && sudo ip link set $SIM_VETH_FLEET netns $SIM_NETNS \
    && sudo ip addr add $SIM_ROBOT_IP/24 dev $SIM_VETH_AMR && sudo ip link set $SIM_VETH_AMR up \
    && sudo ip netns exec $SIM_NETNS ip addr add $SIM_SERVER_IP/24 dev $SIM_VETH_FLEET \
    && sudo ip netns exec $SIM_NETNS ip link set $SIM_VETH_FLEET up \
    && sudo ip netns exec $SIM_NETNS ip link set lo up || { echo "netns 실패"; exit 3; }
fi
echo "netns=$SIM_NETNS veth=$SIM_VETH_AMR($SIM_ROBOT_IP)<->$SIM_VETH_FLEET($SIM_SERVER_IP)" >> "$D/RUN_INFO"

python3 - "$D" <<'PY' > "$D/robots.env"
import json, sys
c = json.load(open(sys.argv[1] + '/robots.json'))
for r in c['robots']:
    print(f"{r['mid']} {r['name']} {r['gz_prefix']} {r['domain']} {r['x']} {r['y']} {r['yaw']} {r['common_ammr']} {r['winros_config']}")
PY
FIRST_DOMAIN=$(head -1 "$D/robots.env" | awk '{print $4}')
# [S5 c2] 격리 구역 점검 (paths.sh sim_zone_check). 이 백엔드 구역 밖이면 netns·월드를 띄우지 않는다
if ! _ZC=$(sim_zone_check "$D/robots.json"); then echo "[$(date +%T)] 격리 구역 밖 — 중단:"; echo "$_ZC"; exit 3; fi
echo "[$(date +%T)] 격리 구역 점검 통과 ($SIM_BACKEND: ${SIM_ZONE// /,} netns $SIM_NETNS)"

# [11-03 sim-amhs 감사] 기동 전 점검 — sim 설정이 amhs 값을 바꾸면 (지도 해상도 ≠ amhs costmap 해상도, 빈 mask,
#   fleet 전체 사본, 선언 안 한 해상도·plugin overlay, 숨은 BT_XML/v2 묶음) 시작하지 않는다. 기록: <폴더>/PREFLIGHT
python3 "$SIM_H/preflight_amhs.py" --amhs "$AMHS" --out "$D/PREFLIGHT" > /dev/null
if [ $? -ne 0 ]; then echo "[$(date +%T)] amhs 기준 점검 실패 — 중단:"; grep "^FAIL" "$D/PREFLIGHT"; exit 5; fi
echo "[$(date +%T)] amhs 기준 점검 통과 ($(grep -c "^WARN" "$D/PREFLIGHT") 경고)"

# 2. 월드 (백엔드 훅 sim_world_start: RUN_INFO simulator 줄까지)
sim_world_start "$D" || exit $?

# [10-09 W1 큰 지도] AMCL_MAP=<작은 지도 yaml> 이면 로봇 도메인마다 그 지도를 /amcl_map 으로 내보내는 map_server 를 따로 띄운다.
#   (계획에서 SIM_NAV2_OVERLAY 로 amcl.map_topic: amcl_map 을 같이 줄 것) — Nav2 costmap·fleet·path_validator 는 큰 /map 을 받고,
#   현장에 없는 AMCL (현장은 cartographer) 만 작은 지도로 위치를 잡게 해서 측정을 오염시키지 않는다. 없으면 아무 일도 안 한다.
if [ -n "$AMCL_MAP" ] && [ $_DRY = 1 ]; then
  _dry "amcl_map_server yaml=$AMCL_MAP (robots.env 도메인마다 map_server + lifecycle_manager)"
  echo "amcl_map=$AMCL_MAP" >> "$D/RUN_INFO"
elif [ -n "$AMCL_MAP" ]; then
  while read mid name prefix domain rest; do
    ROS_DOMAIN_ID=$domain setsid nohup ros2 run nav2_map_server map_server --ros-args -r __node:=amcl_map_server \
        -p yaml_filename:=$AMCL_MAP -p topic_name:=amcl_map -p use_sim_time:=true < /dev/null > "$D/amcl_map_$name.log" 2>&1 &
    echo $! > "$D/amcl_map_$name.pid"
    ROS_DOMAIN_ID=$domain setsid nohup ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_amcl_map \
        -p "node_names:=['amcl_map_server']" -p autostart:=true -p use_sim_time:=true < /dev/null > "$D/amcl_map_lm_$name.log" 2>&1 &
    echo $! > "$D/amcl_map_lm_$name.pid"
  done < "$D/robots.env"
  echo "amcl_map=$AMCL_MAP" >> "$D/RUN_INFO"
  echo "[$(date +%T)] AMCL 전용 작은 지도 map_server 기동 ($AMCL_MAP)"
fi

# [isaac_fleet_ws carto, d3 11-18 부터 gz 도] SIM_LOCALIZATION=cartographer → 로봇 스택을 localization:=cartographer 로 (현장 트랙: pbstream pure localization +
#   현장 포크 init pose = 스폰). 그 밖 (비었거나 amcl/truth) 은 예전과 같이 localization:=amcl.
#   gz: 스캔 restamp 는 없다 (gz gpu_lidar 는 모든 광선이 한 시각) → ISF_CARTO_SCAN_RESTAMP=0 고정 (0 아닌 값을 주면 중단).
#       pbstream 기본은 Isaac 과 같은 grid34 (같은 net_grid34.sdf·legacy 로봇으로 만든 지도, 지도 좌표 = 월드). gz AMCL 판은 RUN_INFO 줄 없음 (예전과 같음).
#   pbstream: ISF_CARTO_PBSTREAM (기본 isaac_fleet_ws/maps/net_grid34_carto.bag.pbstream, grid34 지도 좌표로 재기준한 것 — maps/README.md).
#   winros_bridge 의 8002 (kill_cartographer.sh = pkill -f, cartographer 재기동) · 8282 (sudo reboot) 가 다른 로봇·컨테이너를 건드리지 않게
#   carto 판 (ISF_WINROS_SHIM 기본 1) 에서는 winros_bridge 노드에만 amr_sim_bridge 의 sim_bin(gnome-terminal·sudo)/amr_batch(kill_cartographer.sh,
#   이 판·이 도메인만) shim 을 준다 [integ 11-05; 예전 harness/carto_shims 대체]. 기록 → <판>/winros_shim_d<도메인>.log.
_SL=$(echo "${SIM_LOCALIZATION:-}" | sed 's/#.*//; s/[[:space:]]//g' | tr 'A-Z' 'a-z')
_LOC=amcl
if [ "$_SL" = "cartographer" ]; then
  _LOC=cartographer
  export ISF_CARTO_PBSTREAM=${ISF_CARTO_PBSTREAM:-$WS/maps/net_grid34_carto.bag.pbstream}
  [ -s "$ISF_CARTO_PBSTREAM" ] || { echo "[$(date +%T)] SIM_LOCALIZATION=cartographer 인데 pbstream 이 없다: $ISF_CARTO_PBSTREAM — 중단"; bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; exit 4; }
  # [integ] winros shim 은 이제 amr_sim_bridge (src/prev_sim_adopted) 의 sim_bin/amr_batch 를 winros_bridge 노드에만 준다
  #   (ISF_WINROS_SHIM, 기본 cartographer=1). harness/carto_shims (스택 전체 PATH, 기록만) 는 더 쓰지 않는다.
  #   RTX 스캔은 빔 시각 분산이 없어 (CAD_MODE.md 10장) PhysX 용 restamp 를 그대로 쓰면 약 18 ms 과보정 → rtx 기본 0.
  if [ "$SIM_BACKEND" = gz ]; then
    _rs=$(_isf_norm "${ISF_CARTO_SCAN_RESTAMP:-0}")
    [ "$_rs" = 0 ] || { echo "[$(date +%T)] gz 는 scan_restamp 가 없다 (ISF_CARTO_SCAN_RESTAMP=$_rs) — 중단"; bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; exit 4; }
    export ISF_CARTO_SCAN_RESTAMP=0
  else
    [ "$ISF_M_LIDAR" = rtx ] && export ISF_CARTO_SCAN_RESTAMP=${ISF_CARTO_SCAN_RESTAMP:-0}
  fi
  # sim 전용 lua 덧붙임: 기본 win1 (탐색 창 7 m → 1 m; grid34 는 4–5 m 주기라 현장 lua 그대로면 1–5 m 오매칭 — carto/RECIPE.md 6장).
  #   ISF_CARTO_LUA_EXTRA=none 이면 현장 lua 그대로 (gz 하네스 2줄 차이만).
  export ISF_CARTO_LUA_EXTRA=${ISF_CARTO_LUA_EXTRA:-win1}
  # [S3 11-17] lua_base (amhs = 현장 lua + delta, 기본 — D8 / legacy_copy = 얼린 sim lua). 판마다 한 번 만들고 짝 검사
  #   (mobile_robot_gz_sim/scripts/carto_lua.py --check: bin·cfg stationary_hold 짝, effective hold 키 대 bin, C3 링크 순서).
  #   FAIL 이면 판을 멈춘다 (preflight 와 같이 exit 5). 로봇 launch 는 SIM_CARTO_LUA_DIR 를 그대로 쓴다. 기록: <판>/CARTO_LUA
  export SIM_CARTO_LUA_BASE=$(_isf_norm "${SIM_CARTO_LUA_BASE:-amhs}")
  _CLD=(); [ "$_CTF" = field ] && _CLD=(--delta none)   # [F29] SIM_CARTO_TF=field: 현장 lua 그대로 (끔이면 인자 없음 = 예전 명령)
  _CL=$(python3 "$SIM_SCRIPTS_DIR/carto_lua.py" --lua-base "$SIM_CARTO_LUA_BASE" --amhs "$AMHS" --extra "$ISF_CARTO_LUA_EXTRA" \
        --extra-dir "$WS/carto/config" --out "$D/carto_lua" "${_CLD[@]}" --check --report "$D/CARTO_LUA" 2>&1)
  _CLRC=$?
  if [ $_CLRC -ne 0 ]; then
    echo "[$(date +%T)] cartographer lua 생성·짝 검사 실패 (rc $_CLRC) — 중단:"; grep -E '^(FAIL|RESULT)' "$D/CARTO_LUA" 2>/dev/null || echo "$_CL" | tail -5
    bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; exit 5
  fi
  export SIM_CARTO_LUA_DIR="$D/carto_lua"
  echo "[$(date +%T)] cartographer lua: $(grep -E '^RESULT' "$D/CARTO_LUA") $(sed -n 's/^RUNINFO //p' "$D/CARTO_LUA" | cut -d' ' -f1-5)"
  echo "localization=cartographer pbstream=$ISF_CARTO_PBSTREAM sha256=$(sha256sum "$ISF_CARTO_PBSTREAM" | cut -c1-16) lua_extra=$ISF_CARTO_LUA_EXTRA scan_restamp=${ISF_CARTO_SCAN_RESTAMP:-1} winros_shim=$ISF_M_SHIM carto_reloc=${ISF_CARTO_RELOC_LAUNCH:-none} $(sed -n 's/^RUNINFO //p' "$D/CARTO_LUA")" >> "$D/RUN_INFO"
elif [ "$SIM_BACKEND" = gz ]; then
  :   # [S5 c1] gz AMCL·truth 판은 RUN_INFO localization 줄 없음 (예전과 같음)
else
  echo "localization=amcl sim_localization=${_SL:-none}" >> "$D/RUN_INFO"
fi
# [S9] SIM_CARTO_P2L 기록 (검사는 위 [S9] 블록, 월드 전). 끔이면 아무것도 안 쓴다
if [ -n "$_P2L" ]; then
  [ "$_LOC" = cartographer ] || { echo "[$(date +%T)] SIM_CARTO_P2L=$_P2L 인데 localization:=$_LOC — 중단"; bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; exit 2; }
  echo "carto_p2l=$_P2L p2l_launch_sha=$(sha256sum < "$_P2L_L" | cut -c1-12) p2l_launch=$(readlink -f "$_P2L_L") field_keys=$_P2L_KEYS" >> "$D/RUN_INFO"
  echo "[$(date +%T)] [S9] SIM_CARTO_P2L=$_P2L: pointcloud_to_laserscan = amhs launch include (sha $(sha256sum < "$_P2L_L" | cut -c1-12)), 현장 값 키 $(tr ',' '\n' <<< "$_P2L_KEYS" | grep -c .) 개"
fi
# [F29 11-23] SIM_CARTO_TF 기록 (검사는 위 [F29] 블록, 월드 전). 끔이면 아무것도 안 쓴다. field_* = carto_lua.py 가 현장 lua 에서 읽은 값 (따옴표 뺌).
#   gz 는 spawn_robot.launch.py 가 sim_code_md5 밖이라 md5 를 따로 남긴다 (sim_code_md5 꼴은 그대로)
if [ "$_CTF" = field ]; then
  [ "$_LOC" = cartographer ] || { echo "[$(date +%T)] SIM_CARTO_TF=field 인데 localization:=$_LOC — 중단"; bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; exit 2; }
  _CTF_FT=$(sed -n 's/^delta=none (SIM_CARTO_TF=field) //p' "$D/CARTO_LUA")
  [ -n "$_CTF_FT" ] || { echo "[$(date +%T)] SIM_CARTO_TF=field 인데 CARTO_LUA 에 delta=none 줄이 없다 — 중단"; bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; exit 5; }
  _CTF_GZ=; [ "$SIM_BACKEND" = gz ] && _CTF_GZ=" spawn_robot_md5=$(_isf_md5 "$SIM_PKG/launch/spawn_robot.launch.py")"
  echo "carto_tf=field sim_odom_tf=off odom_child=base_link carto_delta=none $_CTF_FT$_CTF_GZ" >> "$D/RUN_INFO"
  echo "[$(date +%T)] [F29] SIM_CARTO_TF=field: 시뮬레이터 odom TF 끔, /odom child base_link, carto lua 현장 그대로 (delta 없음)"
fi
# [S9 항목 3] SIM_FIELD_INCLUDE 기록 (검사는 위 [S9 항목 3] 블록, 월드 전). 모드 0 이고 env 도 없으면 아무것도 안 쓴다 (S9 전 판과 같게)
if [ -n "$_FI" ] || [ "${_FI_RI%% *}" != field_include=0 ]; then
  echo "$_FI_RI" >> "$D/RUN_INFO"
  echo "[$(date +%T)] [S9] SIM_FIELD_INCLUDE=${_FI:-빈값}: $(sed 's/ shas=[^ ]*//' <<< "$_FI_RI")"
fi
# [S9 항목 4] SIM_NAV2_LAUNCH 기록 (검사는 위 [S9 항목 4] 블록, 월드 전). 끔이면 아무것도 안 쓴다
if [ -n "$_N2L" ]; then
  echo "nav2_launch=$_N2L nav2_launch_sha=$(sha256sum < "$_N2L_L" | cut -c1-12) nav2_launch_path=$(readlink -f "$_N2L_L") copy_sha=none preload=none ldd_core=$_N2L_CORE ldd_core_sha=$(sha256sum < "$(readlink -f "$_N2L_CORE")" | cut -c1-16) ldd_pgc=${_N2L_PG:-none} field_keys=0" >> "$D/RUN_INFO"
  echo "[$(date +%T)] [S9] SIM_NAV2_LAUNCH=$_N2L: Nav2 = amhs navigation_launch.py include (sha $(sha256sum < "$_N2L_L" | cut -c1-12)), controller_server LD_PRELOAD 없음, core = $_N2L_CORE"
fi
# [09-27] yaw 는 도(°)로 받아 **라디안**으로 넘긴다 — gz 스폰 -Y 와 AMCL initial_pose 가 라디안이다(전에는 90 이 116.6° 로 스폰됐다).
# 3. 로봇 스택 (로봇 사이 20초 간격 — Nav2 lifecycle 이 동시에 뜨면 CPU 가 몰린다)
while read mid name prefix domain x y yaw common winros; do
  echo "[$(date +%T)] $name 스택 기동 (도메인 $domain, 스폰 $x,$y,$yaw)"
  _RL=(ros2 launch "${SIM_FIELD_LAUNCH[@]}" \
      start_gz:=False robot_name:=$name gz_prefix:=$prefix \
      x_pose:=$x y_pose:=$y yaw:=$(python3 -c "import math; print(math.radians(float('$yaw')))") \
      common_ammr_file:=$common winros_config:=$winros \
      localization:=$_LOC with_winros_bridge:=True use_rviz:=False \
      ${MAP:+map:=$MAP} ${POLICY:+policy:=$POLICY} ${DILATION:+agent_dilation:=$DILATION} ${BT_XML:+bt_xml:=$BT_XML} ${LAYER:+agent_layer:=$LAYER} ${MASK:+filter_mask:=$MASK} \
      ${MAP_OFFSET_X:+map_offset_x:=$MAP_OFFSET_X} ${MAP_OFFSET_Y:+map_offset_y:=$MAP_OFFSET_Y} ${FLEET_CFG:+fleet_config:=$FLEET_CFG} \
      ${_RM:+robot_model:=$_RM} \
      ${_P2L:+carto_p2l:=$_P2L} \
      ${_FI:+field_include:=$_FI} \
      ${_N2L:+nav2_launch:=$_N2L})   # [S6] simple·[S7] gz cad 일 때만, [S9] SIM_CARTO_P2L 켬일 때만, SIM_FIELD_INCLUDE 를 줬을 때만, SIM_NAV2_LAUNCH=amhs 일 때만 ([dflt2] 빈값 = v5·amhs·carto p2l 1 이라 기본 판에도 붙는다. 옛 값 (sim·copy·0) 이면 아무것도 안 붙는다)
  if [ $_DRY = 1 ]; then _dry "robot $name ROS_DOMAIN_ID=$domain ${_CTF:+SIM_CARTO_TF=$_CTF }SIM_EFFECTIVE_DIR=$D/effective_$name ${_RL[*]}"; continue; fi   # [F29] 켬일 때만 env 를 적는다 ([sw68 field 12-01 정리] SIM_FOOTPRINT 토큰 지움 — 늘 비었다)
  ROS_DOMAIN_ID=$domain SIM_EFFECTIVE_DIR="$D/effective_$name" setsid nohup "${_RL[@]}" < /dev/null > "$D/$name.log" 2>&1 &
  echo $! > "$D/$name.pid"
  sleep 20
done < "$D/robots.env"

# 4. 릴레이 관제 (스택이 Nav2 active 까지 가도록 잠시 더 기다린다)
if [ $_DRY = 1 ]; then   # [S5 s5-0] dry: effective 비교·PV_EXE 는 노드가 있어야 하므로 건너뛴다
  _dry "relay sudo -E ip netns exec $SIM_NETNS python3 -B $V/fleet_relay_server.py --robots $D/robots.json $*"
  if [ "$ISF_M_MON" = 1 ]; then
    while read mid name prefix domain rest; do _dry "sim_monitor $name ROS_DOMAIN_ID=$domain ros2 run amr_sim_bridge sim_monitor --check --run $D --robot $name --mode $ISF_M_LOC"; done < "$D/robots.env"
  fi
  echo "[$(date +%T)] 릴레이 관제 기동 (dry, 띄우지 않음) $*"
  echo "[$(date +%T)] dry 끝 — 띄운 것 없음. 명령: $D/DRY_CMDS"
  exit 0
fi
sleep 60
# [11-03 sim-amhs 감사] (field 노드는 t+32 s 에 뜨므로 이 대기 뒤에) 실제로 넘긴 설정 (effective_<robot>/) 을 amhs 원본 (현장 신원 덮어쓰기 적용) 과 키 단위로 비교.
#   허용된 sim 대체 (SIM) · 선언된 A/B (DECL, fleet delta 포함) 밖의 차이가 있으면 중단. 기록: <폴더>/AMHS_DEVIATION.txt
#   PV_START_DELAY_SEC 가 있으면 path_validator 설정 파일이 늦게 생기므로 로봇 수만큼 생길 때까지 (최대 32+지연+30 s) 기다린다
_pvd=$(echo "${PV_START_DELAY_SEC:-0}" | sed 's/#.*//; s/[[:space:]]//g'); _pvd=${_pvd%.*}; _nr=$(grep -c . "$D/robots.env")
for _i in $(seq 1 $(( (32 + ${_pvd:-0} + 30) / 2 ))); do
  [ "$(ls "$D"/effective_*/path_validator_effective.yaml 2>/dev/null | wc -l)" -ge "$_nr" ] && break; sleep 2
done
python3 "$SIM_H/audit_effective.py" --amhs "$AMHS" --run "$D" > /dev/null
if [ $? -ne 0 ]; then echo "[$(date +%T)] amhs 기준 effective 비교 실패 — 중단:"; grep -E "^(OTHER|FAIL)" "$D/AMHS_DEVIATION.txt" | head -20; bash "$SIM_H/stop_multi.sh" "$D" > /dev/null 2>&1; exit 5; fi
echo "[$(date +%T)] amhs 기준 effective 비교 통과 ($(grep -c "^DECL" "$D/AMHS_DEVIATION.txt") 선언된 차이)"

# [10-08 W2 PV-PIP] 실제 떠 있는 path_validator_node 의 실행 파일·도메인 (A/B 추적용, PV_OVERLAY 없을 때도 적는다)
_pv_exe_snapshot () {
  for _p in $(ps -eo pid,args | awk '$2 ~ /\/path_validator_node$/ {print $1}'); do
    tr '\0' '\n' < /proc/$_p/environ 2>/dev/null | grep -qxF "ISF_RUN=$D" || continue   # [11-26 review] 이 판 표식만 (같이 도는 다른 판 노드 빼기 — [sw68 field 12-01 정리] FP 와 따로 남긴다)
    echo "pid=$_p domain=$(tr '\0' '\n' < /proc/$_p/environ 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p') exe=$(readlink -f /proc/$_p/exe) md5=$(md5sum /proc/$_p/exe 2>/dev/null | cut -c1-8)"
  done
}
# [10-10 W1-3][리뷰] PV_START_DELAY_SEC 가 있으면 PV 는 로봇 기동 + 32 + 지연 에 뜬다 — 이 시점 (마지막 로봇 + 80 s) 보다 늦을 수
#   있으므로 백그라운드에서 로봇 수만큼 뜰 때까지 (최대 32 + 지연 + 30 s) 5 s 마다 보고 PV_EXE 를 쓴다. 릴레이 기동은 늦추지 않는다.
_N_ROBOTS=$(grep -c . "$D/robots.env")
_PV_DELAY=$(echo "${PV_START_DELAY_SEC:-0}" | sed 's/#.*//; s/[[:space:]]//g')
if awk -v d="${_PV_DELAY:-0}" 'BEGIN{exit !(d+0 > 0)}'; then
  ( _limit=$(awk -v d="$_PV_DELAY" 'BEGIN{printf "%d", 32 + d + 30}')
    _t0=$(date +%s)
    while :; do
      _pv_exe_snapshot > "$D/PV_EXE.tmp"
      _n=$(grep -c . "$D/PV_EXE.tmp")
      [ "$_n" -ge "$_N_ROBOTS" ] && break
      [ $(( $(date +%s) - _t0 )) -ge "$_limit" ] && break
      sleep 5
    done
    mv "$D/PV_EXE.tmp" "$D/PV_EXE"
    echo "[$(date +%T)] path_validator 프로세스 $_n / $_N_ROBOTS 개 → $D/PV_EXE (PV_START_DELAY_SEC=$_PV_DELAY, $(( $(date +%s) - _t0 )) s 기다림)"
  ) < /dev/null >> "$D/PV_EXE.log" 2>&1 &
  echo "[$(date +%T)] path_validator 지연 기동 (PV_START_DELAY_SEC=$_PV_DELAY) — PV_EXE 는 로봇 $_N_ROBOTS 대가 다 뜬 뒤 백그라운드에서 쓴다 ($D/PV_EXE.log)"
else
  _pv_exe_snapshot > "$D/PV_EXE"
  echo "[$(date +%T)] path_validator 프로세스 $(wc -l < "$D/PV_EXE") 개 → $D/PV_EXE"
fi
echo "[$(date +%T)] 릴레이 관제 기동 $*"
sudo -E ip netns exec $SIM_NETNS setsid nohup python3 -B "$V/fleet_relay_server.py" \
    --robots "$D/robots.json" "$@" < /dev/null > "$D/relay.log" 2>&1 &
# [integ] ISF_SIM_MONITOR=1 → 로봇마다 amr_sim_bridge sim_monitor --check 1회 (릴레이 기동 + ISF_SIM_MONITOR_DELAY 초 뒤,
#   ISF_SIM_MONITOR_SEC 초 동안). 결과 <판>/sim_monitor_<로봇>.json/.log. 판 표식 ISF_RUN 을 물려받아 stop_multi 가 정리한다.
#   측정 판에서는 끈다 (구독자가 Isaac 발행 비용을 바꾼다).
#   ISF_SIM_MONITOR_SKIP (기본 self_hit,collision_stop): 주행 판에서는 두 검사가 뜻이 없다 — grid34 차선은 앞 라이다 모서리를
#   블록 벽에서 0.24–0.28 m 에 두므로 range < 0.30 빔이 정상이고 (벽, 자기 hit 아님: 11-05 integ 확인), collision_monitor 는
#   상태가 바뀔 때만 state 를 내서 30 s 안에 안 보일 수 있다. 자기 hit 검사는 벽에서 먼 정지 스폰 (isaac/tools/run_verify.sh) 에서.
if [ "$ISF_M_MON" = 1 ]; then
  _MSCAN=$ISF_M_SCAN; _MIMU=50
  [ "$_MSCAN" = b120 ] && { _MSCAN=b; _MIMU=60; }
  while read mid name prefix domain rest; do
    ( sleep "${ISF_SIM_MONITOR_DELAY:-20}"
      ROS_DOMAIN_ID=$domain timeout $(( ${ISF_SIM_MONITOR_SEC:-30} + 90 )) ros2 run amr_sim_bridge sim_monitor --check --run "$D" --robot "$name" \
          --mode "$ISF_M_LOC" --scan "$_MSCAN" --imu-hz "$_MIMU" --duration "${ISF_SIM_MONITOR_SEC:-30}" \
          --groups "${ISF_SIM_MONITOR_GROUPS:-core,field}" --skip "${ISF_SIM_MONITOR_SKIP-self_hit,collision_stop}" --json "$D/sim_monitor_$name.json"
      echo "sim_monitor exit $?" ) < /dev/null > "$D/sim_monitor_$name.log" 2>&1 &
  done < "$D/robots.env"
  echo "[$(date +%T)] sim_monitor --check 예약 (로봇마다, ${ISF_SIM_MONITOR_DELAY:-20} s 뒤 ${ISF_SIM_MONITOR_SEC:-30} s) → $D/sim_monitor_*.json"
fi
echo "[$(date +%T)] 기동 완료. 로그: $D/{world,r*,relay}.log"
