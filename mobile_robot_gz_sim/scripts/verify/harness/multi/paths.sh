# [S5 c1 11-18] 공통 하네스 경로·백엔드·격리·모드 — source 해서 쓴다 (bash). gz 판과 Isaac 판이 이 한 폴더를 쓴다.
#   (예전: gz = 이 폴더, Isaac = SR/isaac/harness/multi 사본. 합친 근거: isaac_fleet_ws/docs/layout_1118/exec/S4REST_S5_DESIGN.md 3장)
#   다른 PC: 두 저장소를 <WS>/src/amr-gz-sim-example, <WS>/src/amhs 에 두면 아무것도 안 줘도 된다.
#   다르게 두면 MY_WS_DIR (워크스페이스), AMHS_DIR (amhs 저장소) 를 export 한다. 경로에 공백이 있으면 안 된다.
#
#   SIM_H     = .../scripts/verify/harness/multi   (이 폴더)
#   SIM_V     = .../scripts/verify                 (fleet_relay_server.py, sim_metrics_recorder.py, bigmap_1009/proc_watch.py)
#   SIM_PKG   = .../amr-gz-sim-example/mobile_robot_gz_sim,  SIM_SCRIPTS_DIR = SIM_PKG/scripts
#   SIM_REPO  = .../amr-gz-sim-example
#   WS        = ${MY_WS_DIR:-SIM_REPO/../..}  (install/setup.bash 가 있는 colcon 워크스페이스. sim_ws 면 src/SYNC_INFO 가 있다)
#   AMHS      = ${AMHS_DIR:-WS/src/amhs}
#   SIM_WORK  = WS 의 부모 폴더
#   CYCLONEDDS_URI = ${CYCLONEDDS_URI:-AMHS/assets/dds/cyclonedds_participant.xml}
# 백엔드 (SIM_BACKEND=gz|isaac): sim_backend_resolve 가 근거로 정한다 (아래). 고른 백엔드의 sim_backend_<값>.sh 를 읽어
#   결과 폴더 (SIM_RUNS 등), 격리 값 (SIM_BASE_DOMAIN·SIM_BASE_PORT·SIM_NETNS·veth·IP), 환경 (sim_env_setup), 월드 기동 훅을 정한다.
#   근거가 없으면 SIM_BACKEND 는 비고 (SIM_BACKEND_ERR 에 이유), 판을 띄우는 스크립트 (run_plan·run_ab·launch_multi) 가 멈춘다.
# [10-30·11-05 이식] readlink -f: colcon --symlink-install 의 install/share 사본으로 불러도 src 저장소 기준으로 잡는다
SIM_H=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
SIM_V=$(cd "$SIM_H/../.." && pwd)
SIM_PKG=$(cd "$SIM_V/../.." && pwd)
SIM_REPO=$(cd "$SIM_PKG/.." && pwd)
SIM_SCRIPTS_DIR=$SIM_PKG/scripts
WS=${MY_WS_DIR:-$(cd "$SIM_REPO/../.." && pwd)}
WS=${WS%/}
AMHS=${AMHS_DIR:-$WS/src/amhs}
AMHS=${AMHS%/}
SIM_WORK=$(cd "$WS/.." && pwd)
export CYCLONEDDS_URI=${CYCLONEDDS_URI:-$AMHS/assets/dds/cyclonedds_participant.xml}
# [11-05 이식] 셸에서 물려받은 CYCLONEDDS_URI 가 없는 파일이면 (예: amhs README bashrc 블록의 옛 ${MY_WS_DIR}/src/assets/... 경로 —
#   amhs 를 <WS>/src/amhs 에 두면 한 단계 틀린다) amhs 기본 프로필로 바꾼다. 파일이 있으면 그대로.
case "$CYCLONEDDS_URI" in
  /*|file://*)
    if [ ! -f "${CYCLONEDDS_URI#file://}" ] && [ -f "$AMHS/assets/dds/cyclonedds_participant.xml" ]; then
      echo "[paths] CYCLONEDDS_URI=$CYCLONEDDS_URI 파일 없음 → $AMHS/assets/dds/cyclonedds_participant.xml" >&2
      export CYCLONEDDS_URI=$AMHS/assets/dds/cyclonedds_participant.xml
    fi;;
esac
# [11-05 이식] ROS 로그 줄 형식. pf_gate (LOGTS)·longrun_report (LOGT)·bt_in_pause 가 '[INFO 2026-..-.. HH:MM:SS.mmm ...' 를 읽는다.
#   amhs README bashrc 블록·sim_ws env.sh 와 같은 값. 셸에 이미 있으면 그대로 둔다.
export RCUTILS_CONSOLE_OUTPUT_FORMAT=${RCUTILS_CONSOLE_OUTPUT_FORMAT:-'[{severity} {date_time_with_ms} {file_name} {line_number}] [{name}]: {message}'}

# 하네스가 띄운 프로세스는 모두 환경변수 ISF_RUN=<판 폴더> 를 물려받는다 (launch 의 자식 노드·gz 서버 포함).
# 정리 스크립트는 이 표식으로만 죽인다 — 이름(pkill -f) 으로 죽이지 않는다. (이름 정리는 stop_multi.sh --legacy-sweep 만)
isf_run_pids () {   # $1 = 판 폴더 → 그 판 표식을 가진 PID (호출한 셸 자신은 뺀다)
  local want="ISF_RUN=$1" p
  for p in /proc/[0-9]*; do
    p=${p#/proc/}
    [ "$p" = "$$" ] || [ "$p" = "$BASHPID" ] && continue
    if tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -qxF "$want"; then echo "$p"; fi
  done
}
isf_any_run_pids () {   # 아무 판이든 ISF_RUN 표식을 가진 PID
  local p
  for p in /proc/[0-9]*; do
    p=${p#/proc/}
    [ "$p" = "$$" ] || [ "$p" = "$BASHPID" ] && continue
    tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ISF_RUN=' && echo "$p"
  done
}

# 옛 gz 이름 정리용 정규식 (stop_multi.sh --legacy-sweep 만 쓴다). 이 워크스페이스 install + 옛 overlay (pv_*_ws) install.
#   awk -v 로 넘기는 동적 정규식이라 '/' 는 그대로 두고, 정규식 특수문자는 [c] 로 감싼다 (역슬래시 없이 — mawk·gawk 공통).
_sim_re_escape () {
  local s=$1 out='' c i
  for ((i = 0; i < ${#s}; i++)); do
    c=${s:i:1}
    case "$c" in
      '.'|'+'|'?'|'('|')'|'{'|'}'|'|'|'*'|'$') out+="[$c]";;
      *) out+=$c;;
    esac
  done
  printf '%s' "$out"
}

# ---------------------------------------------------------------------------------------------------------------------
# [S5 c1] 백엔드 정하기. 근거 (하나 이상, 서로 같아야 한다):
#   E  환경 SIM_BACKEND=gz|isaac (run_plan 이 계획 '#env SIM_BACKEND=' 를 export 하면 P 로 적는다: HARNESS_BACKEND_FROM=P)
#   M  Isaac 전용 모드 env 가 기본값이 아님 → isaac (ISF_ROBOT≠gz, ISF_LIDAR, ISF_SCAN, ISF_CAD_*, ISF_SCANBAND, ISF_ODOM,
#      ISF_RTX_FORCE, ISF_CASTER_R, ISAAC_ARGS). ISF_RUN·ISF_BASE_* 는 모드가 아니다
#   능력 (gz: gz 명령, isaac: $WS/isaac/run_fleet.sh) 은 판정 근거가 아니라 확인만 (sim_paths_check)
# 근거가 서로 다르면 rc 2 ('[backend] 불일치 ...'), 하나도 없으면 rc 2 ('SIM_BACKEND 를 정해라'). 결과 SIM_BACKEND·SIM_BACKEND_FROM.
_isf_norm () { printf '%s' "$1" | sed 's/#.*//; s/[[:space:]]//g' | tr 'A-Z' 'a-z'; }
# ---------------------------------------------------------------------------------------------------------------------
# [S5 c4] ISF_* → SIM_* 별칭 (계획서 Q15). 새 이름은 SIM_X, 옛 이름 ISF_X 도 그대로 받는다. 예외: ISF_SIM_MONITOR* ↔ SIM_MONITOR*.
#   판 표식 ISF_RUN 은 이름 그대로 (sync_src·kill_cartographer shim·드라이버가 센다) — launch_multi·run_ab 이 SIM_RUN 을 같이 export.
#   export 된 것만 본다. 둘 다 있고 값이 다르면 SIM_ALIAS_ERR (sim_paths_check FAIL). 하나만 있으면 다른 이름에도 같은 값을 export
#   (launch 파일·run_fleet 쪽은 아직 ISF_* 를 읽는다). 쓴 별칭은 SIM_ALIAS_USED 에 (launch_multi 가 launch.log 에 한 줄). RUN_INFO modes 줄은 그대로.
SIM_ALIAS_NAMES="ROBOT LIDAR SCAN CAD_ROCKERS CAD_VISUAL SCANBAND ODOM ODOM_2D CASTER_R RTX_FORCE WINROS_SHIM CARTO_RELOC_LAUNCH CARTO_RELOC_ARGS CARTO_PBSTREAM CARTO_LUA_EXTRA CARTO_SCAN_RESTAMP BASE_DOMAIN BASE_PORT NETNS VETH_AMR VETH_FLEET ROBOT_IP SERVER_IP SIM_MONITOR SIM_MONITOR_SEC SIM_MONITOR_DELAY SIM_MONITOR_SKIP SIM_MONITOR_GROUPS"
sim_alias_env () {
  local x o n vo vn
  SIM_ALIAS_ERR=""
  for x in $SIM_ALIAS_NAMES; do
    o=ISF_$x; case "$x" in SIM_*) n=$x;; *) n=SIM_$x;; esac
    vo=$(printenv "$o"); vn=$(printenv "$n")
    if [ -n "$vo" ] && [ -n "$vn" ]; then
      [ "$(_isf_norm "$vo")" = "$(_isf_norm "$vn")" ] || SIM_ALIAS_ERR="$SIM_ALIAS_ERR [alias] $o=$vo 와 $n=$vn 가 다르다;"
    elif [ -n "$vo" ]; then export "$n=$vo"; case " $SIM_ALIAS_USED " in *" $o→$n "*) ;; *) SIM_ALIAS_USED="$SIM_ALIAS_USED $o→$n";; esac
    elif [ -n "$vn" ]; then export "$o=$vn"; case " $SIM_ALIAS_USED " in *" $n→$o "*) ;; *) SIM_ALIAS_USED="$SIM_ALIAS_USED $n→$o";; esac
    fi
  done
}
sim_alias_env
SIM_ISAAC_ONLY_VARS="ISF_LIDAR ISF_SCAN ISF_CAD_ROCKERS ISF_CAD_VISUAL ISF_SCANBAND ISF_ODOM ISF_RTX_FORCE ISF_CASTER_R ISAAC_ARGS SIM_LIDAR SIM_SCAN SIM_CAD_ROCKERS SIM_CAD_VISUAL SIM_SCANBAND SIM_ODOM SIM_RTX_FORCE SIM_CASTER_R"
sim_backend_resolve () {
  local e m="" from="" k v
  e=$(_isf_norm "${SIM_BACKEND:-}")
  case "$e" in ''|gz|isaac) ;; *) SIM_BACKEND_ERR="[backend] SIM_BACKEND=$e (gz|isaac)"; return 2;; esac
  # [S6] SIM_ROBOT 은 cad (A, Isaac 만) 일 때만 백엔드 근거다. gz·legacy (= gz)·simple (B, 두 백엔드 공통) 은 추론하지 않는다
  # [S7] cad 는 gz 에도 있다 (gz A): E=gz 이면 근거가 아니다 (불일치 아님). E 가 비었거나 isaac 이면 예전처럼 M=isaac (판정·from 그대로).
  #   CAD 전용 Isaac 모드 (SIM_LIDAR·SIM_SCANBAND·SIM_CAD_ROCKERS·SIM_CAD_VISUAL)·SIM_CASTER_R 는 아래 SIM_ISAAC_ONLY_VARS 로 gz 에서 계속 불일치
  v=$(_isf_norm "${ISF_ROBOT:-}"); case "$v" in ''|gz|legacy|simple) ;; cad) [ "$e" = gz ] || m=isaac;; *) m=isaac;; esac
  for k in $SIM_ISAAC_ONLY_VARS; do [ -n "$(_isf_norm "${!k:-}")" ] && m=isaac; done
  if [ -n "$e" ] && [ -n "$m" ] && [ "$e" != "$m" ]; then
    SIM_BACKEND_ERR="[backend] 불일치 E=$e M=$m (gz 백엔드에 Isaac 전용 모드: ISF_ROBOT/ISF_LIDAR/... 를 비울 것)"; return 2
  fi
  [ -n "$e" ] && from=${HARNESS_BACKEND_FROM:-E}
  [ -n "$m" ] && from=${from:+$from,}M
  SIM_BACKEND=${e:-$m}
  if [ -z "$SIM_BACKEND" ]; then
    SIM_BACKEND_ERR="[backend] SIM_BACKEND 를 정해라 (gz|isaac — 계획 '#env SIM_BACKEND=' 또는 환경변수). 근거가 없다"; return 2
  fi
  SIM_BACKEND_FROM=$from; SIM_BACKEND_ERR=""
  return 0
}
SIM_BACKEND_ERR=""
if sim_backend_resolve; then
  export SIM_BACKEND
  source "$SIM_H/sim_backend_$SIM_BACKEND.sh"
else
  SIM_BACKEND=""
fi
SIM_PROC_RE="$(_sim_re_escape "$WS/install/")|$(_sim_re_escape "${SIM_OVERLAY_ROOT:-$SIM_WORK}/")pv_[a-z0-9_]+_ws/install/|/(v2_ws|pv_[a-z0-9_]+_ws)/install/"
# [S5 s5-0] dry 판 (SIM_DRY=1) 은 SIM_DRY_RUNS 에만 쓴다 (11-18 사고: env.sh 가 SIM_RUNS 를 되돌려 실제 판 폴더를 덮어썼다)
[ "${SIM_DRY:-0}" = 1 ] && [ -n "$SIM_DRY_RUNS" ] && SIM_RUNS=$SIM_DRY_RUNS
[ -n "$SIM_BACKEND" ] && export SIM_RUNS SIM_MAPS_BIG SIM_OVERLAY_ROOT

# 필수 파일 확인 — 없으면 이유를 찍고 1 을 돌려준다 (부르는 쪽이 exit 한다).
sim_paths_check () {
  local bad=0
  [ -n "$SIM_BACKEND" ] || { echo "$SIM_BACKEND_ERR"; bad=1; }
  [ -z "$SIM_ALIAS_ERR" ] || { echo "$SIM_ALIAS_ERR"; bad=1; }
  [ -f "$WS/install/setup.bash" ] || { echo "[paths] 워크스페이스 install/setup.bash 없음: $WS (MY_WS_DIR 확인, colcon build --symlink-install 먼저)"; bad=1; }
  [ -d "$AMHS" ] || { echo "[paths] amhs 저장소 없음: $AMHS (AMHS_DIR 확인)"; bad=1; }
  case "$SIM_REPO" in */install/*) echo "[paths] 설치본 (install/) 의 스크립트를 복사 설치로 부른 것 같다: $SIM_REPO — src/amr-gz-sim-example 의 스크립트를 부르거나 MY_WS_DIR·AMHS_DIR 를 export 할 것"; bad=1;; esac
  [ -f "${CYCLONEDDS_URI#file://}" ] || { echo "[paths] CYCLONEDDS_URI 파일 없음: $CYCLONEDDS_URI"; bad=1; }
  [ -f "$SIM_V/fleet_relay_server.py" ] || { echo "[paths] 릴레이 없음: $SIM_V/fleet_relay_server.py"; bad=1; }
  if [ -n "$SIM_BACKEND" ]; then sim_check || bad=1; fi
  # [S4h] sim_ws (src/SYNC_INFO 가 있는 WS) 면 결과는 WS 안에만
  if [ -f "$WS/src/SYNC_INFO" ]; then case "$SIM_RUNS" in "$WS"/*) ;; *) echo "[paths] SIM_RUNS 가 sim_ws 밖: $SIM_RUNS"; bad=1;; esac; fi
  if [ "${SIM_DRY:-0}" = 1 ]; then   # [S5 s5-0]
    [ -n "$SIM_DRY_RUNS" ] || { echo "[paths] SIM_DRY=1 인데 SIM_DRY_RUNS 가 없다 (dry 는 그 폴더에만 쓴다)"; bad=1; }
    case "$SIM_RUNS" in "$WS"/results/runs|"$WS"/results/runs/*|"$WS"/results/gz_runs|"$WS"/results/gz_runs/*|"$SIM_WORK"/sim_runs|"$SIM_WORK"/sim_runs/*)
      echo "[paths] dry 의 SIM_RUNS 가 실제 판 폴더: $SIM_RUNS"; bad=1;; esac
  fi
  return $bad
}

# [S5 c2] 격리 구역 점검 — robots.json 의 모든 로봇 도메인·winros 포트 (base..base+3) 가 이 백엔드 구역 (SIM_ZONE) 안인지,
#   로봇 20 대 이하인지, netns·veth·IP 가 옛 gz 값 (fleet, veth-*, 10.249.0.x) 이나 다른 백엔드 것이 아닌지. 밖이면 rc 1 (판을 멈춘다).
#   구역: Isaac 150–169 / 6101–6294 / isfleet / 10.250.0.x, gz 170–189 / 6401–6594 / gzfleet / 10.251.0.x, 단독·도구 190–199.
#   거부: 0, 21 (사용자 셸), 42 (610), 43–47 (옛 gz), 포트 5001–5099 — 모두 두 구역 밖이다. SIM_BASE_DOMAIN 등으로 바꿔도 구역 밖이면 FAIL.
sim_zone_check () {   # $1 = robots.json
  local z=($SIM_ZONE) bad=0
  [ ${#z[@]} = 5 ] || { echo "[zone] SIM_ZONE 이 없다 (백엔드 $SIM_BACKEND)"; return 1; }
  python3 - "$1" "${z[@]}" <<'PY' || bad=1
import json, sys
c = json.load(open(sys.argv[1])); d0, d1, p0, p1 = map(int, sys.argv[2:6]); bad = []
rs = c.get('robots', [])
if len(rs) > 20: bad.append(f'로봇 {len(rs)} 대 > 20')
for r in rs:
    if not d0 <= int(r['domain']) <= d1: bad.append(f"{r['name']} 도메인 {r['domain']} 가 {d0}–{d1} 밖")
    if not (p0 <= int(r['base_port']) and int(r['base_port']) + 3 <= p1): bad.append(f"{r['name']} 포트 {r['base_port']}–{int(r['base_port'])+3} 가 {p0}–{p1} 밖")
for k in ('robot_ip', 'server_ip'):
    if not str(c.get(k, '')).startswith(sys.argv[6]): bad.append(f"{k} {c.get(k)} 가 {sys.argv[6]}x 밖")
for b in bad: print('[zone] ' + b)
sys.exit(1 if bad else 0)
PY
  case "$SIM_NETNS" in fleet|veth-*|'') echo "[zone] netns $SIM_NETNS 는 옛 gz 이름 (거부)"; bad=1;; esac
  case "$SIM_VETH_AMR $SIM_VETH_FLEET" in *veth-*) echo "[zone] veth $SIM_VETH_AMR/$SIM_VETH_FLEET 는 옛 gz 이름 (거부)"; bad=1;; esac
  case "$SIM_BACKEND:$SIM_NETNS" in isaac:gzfleet|gz:isfleet) echo "[zone] netns $SIM_NETNS 는 다른 백엔드 것"; bad=1;; esac
  case "$SIM_ROBOT_IP $SIM_SERVER_IP" in *10.249.0.*) echo "[zone] IP $SIM_ROBOT_IP/$SIM_SERVER_IP 는 한 대 수동 시험 서브넷 (거부)"; bad=1;; esac
  return $bad
}

# [10-30 이식] 디버그: bash -c 'source paths.sh; sim_paths_print'
sim_paths_print () {
  local k
  for k in SIM_BACKEND SIM_BACKEND_FROM SIM_H SIM_V SIM_PKG SIM_REPO SIM_SCRIPTS_DIR SIM_LAUNCH WS AMHS SIM_WORK ISAAC_DIR SIM_RUNS SIM_MAPS_BIG \
           SIM_OVERLAY_ROOT CYCLONEDDS_URI SIM_BASE_DOMAIN SIM_BASE_PORT SIM_NETNS SIM_VETH_AMR SIM_VETH_FLEET SIM_ROBOT_IP SIM_SERVER_IP SIM_PROC_RE; do
    printf '%-17s %s\n' "$k" "${!k}"
  done
  [ -n "$SIM_BACKEND" ] || echo "(백엔드 미정: $SIM_BACKEND_ERR)"
}

# ---------------------------------------------------------------------------------------------------------------------
# [integ 2026-11-05, Isaac 사본에서 옮김] Isaac 모드 플래그 (docs/CAD_PLAN.md 2장, docs/CAD_MODE.md 11장). 모든 값의 기본 = 레거시 (gz 로봇,
#   PhysX lidar, 스캔 A, AMCL) 이고, 기본값이면 run_fleet.py 인자를 하나도 붙이지 않는다 (isaac_args 가 예전 판과 글자 그대로 같다).
#   [odom2d 기본 켬 11-19, 사용자 결정 1] 예외 하나: SIM_ODOM_2D 빈값 = 켬 (truth odom 일 때) → --odom-2d 가 붙는다.
#   예전 판 재현은 SIM_ODOM_2D=0 (그러면 isaac_args·modes 줄이 예전과 글자 그대로).
#   [dflt2 11-20, 사용자 결정 2] 공통 모드 셋도 빈값 = 켬: SIM_RSP 빈값 = v5 (launch_multi.sh), SIM_NAV2_LAUNCH 빈값 = amhs,
#   SIM_CARTO_P2L 빈값 = carto 판에서 1 (아래 *_norm). modes 줄·isaac_args 에는 안 들어간다 (RUN_INFO 따로 줄·로봇 launch 인자).
#   옛 판 재현 = SIM_RSP=sim SIM_NAV2_LAUNCH=copy SIM_CARTO_P2L=0 (+ odom2d 전 판은 SIM_ODOM_2D=0). docs/layout.md 7.2절
#   ISF_ROBOT=gz|cad             → --robot-model cad
#   ISF_ROBOT=simple (SIM_ROBOT)  → --robot-model simple  [S6] B 로봇 (amr_sim_robots spec, 두 백엔드 공통, 백엔드 추론 근거 아님).
#                                   legacy = gz 별칭 (modes 줄은 robot=gz 그대로). simple 에 ISF_CASTER_R·CAD 전용 모드·rtx 는 FAIL
#   ISF_LIDAR=physx|rtx           → --lidar rtx            (cad 만, 로봇 3대 이하 — ISF_RTX_FORCE=1 이면 --rtx-max-robots 0)
#   ISF_SCAN=a|b|b120             → --scan b|b120          (b120 = 물리 120 Hz, PhysX 30 Hz 간격 33.3 ms 고정; RTX 는 b 로 충분)
#   ISF_CAD_ROCKERS=fixed|passive → --cad-rockers passive  (cad 만; passive 는 불안정 — CAD_MODE.md)
#   ISF_CAD_VISUAL=<빈값>|none|gz|hires → --cad-visual X   (cad 만; 빈값 = run_fleet 기본: physx none / rtx gz)
#   ISF_SCANBAND=<빈값>|sdf|follower|none → --cad-scanband X (cad 만; 빈값 = run_fleet 기본: physx sdf / rtx none)
#   ISF_ODOM=truth|wheel          → --odom wheel
#   SIM_ODOM_2D=<빈값>|1|0 (ISF_ODOM_2D) → --odom-2d  [S5b] 공통 모드 (Isaac 전용 아님): truth odom 을 x·y·yaw 2D 로.
#                                   [odom2d 기본 켬 11-19] 빈값 = 기본 = 켬 (ISF_ODOM=truth 일 때). ISF_ODOM=wheel 이면 빈값은 끔 (wheel 은 이미 2D).
#                                   0 (off·false·no) = 끔: 인자·modes 줄 예전 그대로 (옛 판 재현). 켜면 modes 줄 odom= 뒤에 odom_2d=1.
#                                   명시 켬 (1·on·true·yes) + ISF_ODOM=wheel 은 FAIL.
#                                   gz 는 launch_multi gz 분기가 검사·RUN_INFO 기록만 (DiffDrive 가 이미 2D; 빈값 = 켬 → odom_2d=1 줄)
#   ISF_CASTER_R=<빈값>|<m>        → --caster-r <m>  [flat 11-17] 캐스터 충돌 구 반지름 (중심 높이 그대로). 빈값 = run_fleet 기본
#                                   (gz 0.047 = 레거시, 0.82° 앞들림 / cad 0.0375). '평평한 레거시' = ISF_ROBOT=gz ISF_CASTER_R=<값>
#                                   (확인: results/block/flat/flat_check.sh, logs/check_c050.*). 0.020–0.060 만 받는다. RUN_INFO modes 줄에 caster_r= 로 남는다
#   SIM_LOCALIZATION=amcl|truth|cartographer   (ROS 측, launch_multi.sh / isaac_field_stack.launch.py)
#   ISF_WINROS_SHIM=<빈값>|0|1    winros_bridge 노드에만 amr_sim_bridge sim_bin/amr_batch shim (빈값 = 1 [S5 e]; 예전 cartographer 일 때만 1)
#   SIM_CARTO_LUA_BASE=amhs|legacy_copy  [S3 11-17] cartographer lua (기본 amhs = 현장 lua + delta, hold 켜짐). launch_multi 가 carto_lua.py 로 만든다.
#                                   modes 줄에는 안 넣는다 (AMCL 판 RUN_INFO 그대로), carto 판은 localization= 줄에 lua_base= 가 남는다
#   SIM_CARTO_TF=<빈값>|field     [F29 11-23] carto 판만, SIM_CARTO_LUA_BASE=amhs 만. 빈값·0·off·sim = 끔 (예전 그대로, 아무것도 안 남긴다).
#                                   field = 시뮬레이터 odom TF 끔 (Isaac --no-odom-tf, gz /tf 브리지 뺌) + /odom child base_link + carto lua 현장 그대로
#                                   (delta 없음: published_frame base_link, provide_odom_frame true). 검사·기록은 launch_multi.sh (sim_carto_tf_norm).
#                                   modes 줄에는 안 넣는다 (P2L 과 같음). isaac_args 는 켰을 때만 바뀐다. docs/layout.md 3.1절 표
#   SIM_FOOTPRINT=<빈값>           [sw68 field 12-01 정리] 후보 모드 (sw70·sw70d3·sw68) 코드 지움 (마지막 git a109261) — 현장 = sw68 = 기본.
#                                   빈값·0·off·false·no 만 받는다. 그 밖 값은 rc 1 + stderr 까닭 (sim_footprint_norm, launch_multi·run_scale 이 멈춘다)
#   ISF_CARTO_RELOC_LAUNCH=<launch 경로>  shim 의 8002 재기동 대상 (기본 없음 = 8002 는 기록만, cartographer 는 죽이지 않음)
#   ISF_SIM_MONITOR=0|1           릴레이 기동 뒤 로봇마다 sim_monitor --check 1회 (<판>/sim_monitor_rN.json). 측정 판에서는 0
#   SIM_SAFETY_PLC=stub|emu       (ROS 측 safety_plc_emu + Isaac --cmd-topic cmd_vel_plc). [reconcile 11-06] 여기서 정규화·검사, launch_multi 가 정규화 값을 export
# isf_modes_resolve: 위 env 를 정규화 (소문자, '#' 설명·공백 제거) 해서 ISF_M_* 에 넣고, 잘못된 값이면 1 을 돌려준다.
#   $1 = 로봇 수 (선택, RTX 대수 검사용). 결과: ISF_M_ARGS (run_fleet 인자 배열), ISF_M_LINE (RUN_INFO 한 줄).
# [S5b] SIM_ODOM_2D 값 정규화: 켬 → '1', 끔 (0·off·false·no) → '' (끔은 modes 줄·인자에 아무것도 안 남긴다). 그 밖은 rc 1
#   [odom2d 기본 켬 11-19] 빈값 = 기본: $2 (odom, 빈값 = truth) 가 wheel 이면 끔 (''), 아니면 켬 ('1'). gz 는 $2 없이 부른다 (= 켬)
sim_odom2d_norm () {
  local v o; v=$(_isf_norm "$1"); o=$(_isf_norm "${2:-}")
  case "$v" in
    '') if [ "$o" = wheel ]; then echo ""; else echo 1; fi;;
    0|false|no|off) echo "";;
    1|true|yes|on) echo 1;;
    *) return 1;;
  esac
}
# [S9 항목 2] SIM_CARTO_P2L 값 정규화 (공통 모드): 0·off·false·no → '' (끔, 인자·RUN_INFO 에 아무것도 안 남긴다 = 옛 판 재현),
#   1·on·true·yes → '1' (amhs pointcloud_to_laserscan include + 오버레이 scan 뺌), cm → 'cm' (+ 오버레이 cm 뺌). 그 밖은 rc 1.
#   [dflt2 11-20, 사용자 결정 2] 빈값 = $2 (정규화한 SIM_LOCALIZATION) 가 cartographer 면 '1' (carto 판 기본 켬), 아니면 '' (AMCL 판은 그냥 끔 — FAIL 아님).
#   명시 켬 (1·cm) + cartographer 아님은 그대로 FAIL — 대조는 launch_multi.sh 가 한다 (월드 전, 그리고 _LOC 를 정한 뒤).
sim_carto_p2l_norm () {
  local v l; v=$(_isf_norm "$1"); l=$(_isf_norm "${2:-}")
  case "$v" in
    '') if [ "$l" = cartographer ]; then echo 1; else echo ""; fi;;
    0|false|no|off) echo "";;
    1|true|yes|on) echo 1;;
    cm) echo cm;;
    *) return 1;;
  esac
}
# [S9 항목 3] SIM_FIELD_INCLUDE 값 정규화 (공통 모드): 빈값 → '' (launch/field_include.py DEFAULT — 인자를 안 붙인다. [dflt2 11-20] DEFAULT = 0),
#   0·off·false·no → 0 (현장 노드 재선언, S9 전), ac → ac (A 여섯 + fleet_decision amhs launch include), 1·on·true·yes → 1 (ac + velocity_modifier·winros_bridge).
#   그 밖은 rc 1. 기동 전 실패 조합 (SIM_LONGRUN_QUIET=1 + 1) 과 RUN_INFO 줄은 launch_multi.sh 가 field_include.py --runinfo 로.
sim_field_include_norm () {
  local v; v=$(_isf_norm "$1")
  case "$v" in
    '') echo "";;
    0|false|no|off) echo 0;;
    ac) echo ac;;
    1|true|yes|on) echo 1;;
    *) return 1;;
  esac
}
# [S9 항목 4] SIM_NAV2_LAUNCH 값 정규화 (공통 모드): copy·0·off·false·no → '' (사본 navigation_launch_gz.py, 인자·RUN_INFO 에
#   아무것도 안 남긴다 = 옛 판 재현), amhs → 'amhs' (amhs amr_bringup/launch/navigation_launch.py 그대로, controller_server LD_PRELOAD 없음). 그 밖은 rc 1.
#   [dflt2 11-20, 사용자 결정 2] 빈값 = amhs (기본 켬 — 로봇 launch 끝에 nav2_launch:=amhs, RUN_INFO nav2_launch= 줄, 명시 amhs 와 글자 같음).
sim_nav2_launch_norm () {
  local v; v=$(_isf_norm "$1")
  case "$v" in
    ''|amhs) echo amhs;;
    *) return 1;;   # [12-07 공개 정리] copy (옛 사본) 지움 — amhs 만
  esac
}
# [F29 11-23] SIM_CARTO_TF 값 정규화 (공통 모드, carto 판만): 빈값·0·off·false·no·sim → '' (끔, 인자·RUN_INFO·lua 에 아무것도 안 남긴다 = 옛 판 재현),
#   field → 'field' (시뮬레이터 odom TF 끔 + /odom child base_link + 현장 lua 그대로). 그 밖은 rc 1.
#   SIM_LOCALIZATION=cartographer·SIM_CARTO_LUA_BASE=amhs 대조는 launch_multi.sh 가 한다 (월드 전). ISF_MODE_VARS·별칭에는 넣지 않는다 (P2L 과 같음)
sim_carto_tf_norm () {
  local v; v=$(_isf_norm "$1")
  case "$v" in
    ''|0|false|no|off|sim) echo "";;
    field) echo field;;
    *) return 1;;
  esac
}
# [sw68 field 12-01 정리] SIM_FOOTPRINT 막기 (후보 모드 코드는 지웠다 — 마지막 git a109261): 빈값·0·off·false·no → '' (rc 0),
#   그 밖 값 (옛 sw70·sw70d3·sw68 포함) → rc 1 + stderr 'removed 12-01'. 옛 sw70 계획 ('#env SIM_FOOTPRINT=sw70') 이 기본 판을 옛 이름으로 돌지 않게 한다.
#   부르는 곳: launch_multi.sh, isaac/measure/run/run_scale.sh (MODES 단계). 시험 test_footprint_removed.py
sim_footprint_norm () {
  local v; v=$(_isf_norm "$1")
  case "$v" in
    ''|0|false|no|off) echo "";;
    *) echo "[FP] SIM_FOOTPRINT=$v removed 12-01 — field = sw68, leave SIM_FOOTPRINT empty" >&2; return 1;;
  esac
}
# [O45 12-07] SIM_BODY_HALF 값 정규화 (공통 모드, 기본 끔): 빈값 → '' (끔, 인자·RUN_INFO 에 아무것도 안 남긴다 = 예전 그대로),
#   0.30–0.34 (m, 실측 0.32) → 그 값. 접촉 외형만 (simple 상자 ±값, cad hull 값/0.315 배; scanband 그대로). robot 검사는 부르는 쪽
sim_body_half_norm () {
  local v; v=$(_isf_norm "${1:-}")
  case "$v" in ''|0|off|false|no) echo ""; return 0;; esac   # [12-07] 0·off = 끔 (gen_plan 새 계획 기본을 끄는 값)
  awk -v v="$v" 'BEGIN{exit !(v ~ /^0?\.[0-9]+$/ && v+0 >= 0.30 && v+0 <= 0.34)}' || { echo "[O45] SIM_BODY_HALF=$v (빈값 또는 0.30–0.34 m)" >&2; return 1; }
  echo "$v"
}
isf_modes_resolve () {
  local n=${1:-0} bad=0 v
  ISF_M_ROBOT=$(_isf_norm "${ISF_ROBOT:-gz}");        ISF_M_ROBOT=${ISF_M_ROBOT:-gz}
  [ "$ISF_M_ROBOT" = legacy ] && ISF_M_ROBOT=gz         # [S6] legacy = gz 별칭 (modes 줄·인자 예전 그대로)
  ISF_M_LIDAR=$(_isf_norm "${ISF_LIDAR:-physx}");     ISF_M_LIDAR=${ISF_M_LIDAR:-physx}
  ISF_M_SCAN=$(_isf_norm "${ISF_SCAN:-a}");           ISF_M_SCAN=${ISF_M_SCAN:-a}
  ISF_M_ROCKERS=$(_isf_norm "${ISF_CAD_ROCKERS:-}")
  ISF_M_VISUAL=$(_isf_norm "${ISF_CAD_VISUAL:-}")
  ISF_M_SCANBAND=$(_isf_norm "${ISF_SCANBAND:-}")
  ISF_M_ODOM=$(_isf_norm "${ISF_ODOM:-truth}");       ISF_M_ODOM=${ISF_M_ODOM:-truth}
  ISF_M_ODOM2D=$(sim_odom2d_norm "${ISF_ODOM_2D:-}" "$ISF_M_ODOM") || { echo "[modes] ISF_ODOM_2D=${ISF_ODOM_2D} (빈값|1|0|on|off|true|false)"; bad=1; }   # [S5b] [11-19 빈값 = 켬, wheel 이면 끔]
  ISF_M_CASTER=$(_isf_norm "${ISF_CASTER_R:-}")        # [flat 11-17] 빈값 = run_fleet 기본 (인자 없음 → 예전 판과 같다)
  ISF_M_BODY=$(sim_body_half_norm "${SIM_BODY_HALF:-}") || bad=1   # [O45 12-07] 빈값 = 끔 (run_fleet 인자 없음 → 예전 판과 같다)
  ISF_M_LOC=$(_isf_norm "${SIM_LOCALIZATION:-}");     ISF_M_LOC=${ISF_M_LOC:-amcl}
  ISF_M_MON=$(_isf_norm "${ISF_SIM_MONITOR:-0}");     ISF_M_MON=${ISF_M_MON:-0}
  ISF_M_PLC=$(_isf_norm "${SIM_SAFETY_PLC:-stub}");   ISF_M_PLC=${ISF_M_PLC:-stub}   # [reconcile 11-06] 예전에는 검사 없이 글자 그대로 썼다 (EMU → Isaac 만 /cmd_vel, fail-open)
  v=$(_isf_norm "${ISF_WINROS_SHIM:-}")
  if [ -z "$v" ]; then ISF_M_SHIM=1   # [S5 e, 계획서 Q9] 기본 켬 (모든 위치추정·백엔드). 예전: cartographer 일 때만 1
  else case "$v" in 1|true|yes|on) ISF_M_SHIM=1;; 0|false|no|off) ISF_M_SHIM=0;; *) echo "[modes] ISF_WINROS_SHIM=$v (0|1)"; bad=1;; esac; fi
  case "$ISF_M_ROBOT" in gz|cad|simple) ;; *) echo "[modes] ISF_ROBOT=$ISF_M_ROBOT (gz|legacy|cad|simple)"; bad=1;; esac
  if [ -n "$(_isf_norm "${SIM_GZ_CAD_COLLISION:-}${SIM_GZ_CAD_SCANBAND:-}")" ]; then echo "[modes] SIM_GZ_CAD_COLLISION/SIM_GZ_CAD_SCANBAND 는 gz 판 (SIM_ROBOT=cad) 에서만"; bad=1; fi   # [S7]
  if [ -n "$ISF_M_BODY" ] && [ "$ISF_M_ROBOT" = gz ]; then echo "[modes] SIM_BODY_HALF 는 SIM_ROBOT=cad|simple 에서만 (legacy 는 몸체 상자가 라이다가 보는 형상)"; bad=1; fi   # [O45]
  if [ "$ISF_M_ROBOT" = simple ] && [ -n "$ISF_M_CASTER" ]; then echo "[modes] ISF_CASTER_R 는 simple 에 쓰지 않는다 (캐스터는 spec/simple.yaml)"; bad=1; fi   # [S6]
  case "$ISF_M_LIDAR" in physx|rtx) ;; *) echo "[modes] ISF_LIDAR=$ISF_M_LIDAR (physx|rtx)"; bad=1;; esac
  case "$ISF_M_SCAN" in a|b|b120) ;; *) echo "[modes] ISF_SCAN=$ISF_M_SCAN (a|b|b120)"; bad=1;; esac
  case "$ISF_M_ROCKERS" in ''|fixed|passive) ;; *) echo "[modes] ISF_CAD_ROCKERS=$ISF_M_ROCKERS (fixed|passive)"; bad=1;; esac
  case "$ISF_M_VISUAL" in ''|none|gz|hires) ;; *) echo "[modes] ISF_CAD_VISUAL=$ISF_M_VISUAL (none|gz|hires)"; bad=1;; esac
  case "$ISF_M_SCANBAND" in ''|sdf|follower|none) ;; *) echo "[modes] ISF_SCANBAND=$ISF_M_SCANBAND (sdf|follower|none)"; bad=1;; esac
  case "$ISF_M_ODOM" in truth|wheel) ;; *) echo "[modes] ISF_ODOM=$ISF_M_ODOM (truth|wheel)"; bad=1;; esac
  if [ "$ISF_M_ODOM2D" = 1 ] && [ "$ISF_M_ODOM" = wheel ]; then echo "[modes] ISF_ODOM_2D=1 은 ISF_ODOM=wheel 과 같이 쓰지 않는다 (wheel 은 이미 2D)"; bad=1; fi
  if [ -n "$ISF_M_CASTER" ] && ! awk -v v="$ISF_M_CASTER" 'BEGIN{exit !(v ~ /^[0-9]*\.?[0-9]+$/ && v+0 >= 0.02 && v+0 <= 0.06)}'; then
    echo "[modes] ISF_CASTER_R=$ISF_M_CASTER (빈값 또는 0.020–0.060 m)"; bad=1
  fi
  case "$ISF_M_LOC" in amcl|truth|cartographer) ;; *) echo "[modes] SIM_LOCALIZATION=$ISF_M_LOC (amcl|truth|cartographer)"; bad=1;; esac
  case "$ISF_M_MON" in 0|1) ;; *) echo "[modes] ISF_SIM_MONITOR=$ISF_M_MON (0|1)"; bad=1;; esac
  case "$ISF_M_PLC" in stub|emu) ;; *) echo "[modes] SIM_SAFETY_PLC=$ISF_M_PLC (stub|emu)"; bad=1;; esac
  if [ "$ISF_M_ROBOT" != cad ] && [ -n "$ISF_M_ROCKERS$ISF_M_VISUAL$ISF_M_SCANBAND" ]; then
    echo "[modes] ISF_CAD_ROCKERS/ISF_CAD_VISUAL/ISF_SCANBAND 는 ISF_ROBOT=cad 에서만 뜻이 있다"; bad=1
  fi
  if [ "$ISF_M_LIDAR" = rtx ]; then
    [ "$ISF_M_ROBOT" = cad ] || { echo "[modes] ISF_LIDAR=rtx 는 ISF_ROBOT=cad 에서만 (gz 로봇의 visual 상자가 자기 라이다를 감싼다)"; bad=1; }
    if [ "$n" -gt 3 ] && [ "${ISF_RTX_FORCE:-0}" != 1 ]; then
      echo "[modes] ISF_LIDAR=rtx 로봇 $n 대 > 3 (3대 RTF 0.93/0.73 — CAD_MODE.md 10장). ISF_RTX_FORCE=1 이면 강행"; bad=1
    fi
  fi
  ISF_M_ARGS=()
  [ "$ISF_M_ROBOT" = cad ] && ISF_M_ARGS+=(--robot-model cad)
  [ "$ISF_M_ROBOT" = simple ] && ISF_M_ARGS+=(--robot-model simple)   # [S6]
  [ "$ISF_M_LIDAR" = rtx ] && ISF_M_ARGS+=(--lidar rtx)
  [ "$ISF_M_LIDAR" = rtx ] && [ "${ISF_RTX_FORCE:-0}" = 1 ] && ISF_M_ARGS+=(--rtx-max-robots 0)
  [ "$ISF_M_SCAN" != a ] && ISF_M_ARGS+=(--scan "$ISF_M_SCAN")
  [ -n "$ISF_M_ROCKERS" ] && [ "$ISF_M_ROCKERS" != fixed ] && ISF_M_ARGS+=(--cad-rockers "$ISF_M_ROCKERS")
  [ -n "$ISF_M_VISUAL" ] && ISF_M_ARGS+=(--cad-visual "$ISF_M_VISUAL")
  [ -n "$ISF_M_SCANBAND" ] && ISF_M_ARGS+=(--cad-scanband "$ISF_M_SCANBAND")
  [ "$ISF_M_ODOM" != truth ] && ISF_M_ARGS+=(--odom "$ISF_M_ODOM")
  [ "$ISF_M_ODOM2D" = 1 ] && ISF_M_ARGS+=(--odom-2d)
  [ -n "$ISF_M_CASTER" ] && ISF_M_ARGS+=(--caster-r "$ISF_M_CASTER")
  [ -n "$ISF_M_BODY" ] && ISF_M_ARGS+=(--body-half "$ISF_M_BODY")   # [O45] modes 줄은 mode_args 에만 (끔이면 예전 줄 그대로)
  ISF_M_LINE="modes robot=$ISF_M_ROBOT lidar=$ISF_M_LIDAR scan=$ISF_M_SCAN rockers=${ISF_M_ROCKERS:-default} cad_visual=${ISF_M_VISUAL:-default} scanband=${ISF_M_SCANBAND:-default} odom=$ISF_M_ODOM${ISF_M_ODOM2D:+ odom_2d=$ISF_M_ODOM2D} caster_r=${ISF_M_CASTER:-default} localization=$ISF_M_LOC winros_shim=$ISF_M_SHIM carto_reloc=${ISF_CARTO_RELOC_LAUNCH:-none} sim_monitor=$ISF_M_MON safety_plc=$ISF_M_PLC mode_args='${ISF_M_ARGS[*]}'"
  return $bad
}
# 모드 env 이름 목록 (measure/run_scale.sh·gen_plan.py 가 계획 #env 줄로 넘긴다)
ISF_MODE_VARS="ISF_ROBOT ISF_LIDAR ISF_SCAN ISF_CAD_ROCKERS ISF_CAD_VISUAL ISF_SCANBAND ISF_ODOM ISF_ODOM_2D ISF_CASTER_R ISF_RTX_FORCE SIM_LOCALIZATION ISF_WINROS_SHIM ISF_CARTO_RELOC_LAUNCH ISF_CARTO_RELOC_ARGS ISF_CARTO_PBSTREAM ISF_CARTO_LUA_EXTRA SIM_CARTO_LUA_BASE ISF_CARTO_SCAN_RESTAMP ISF_SIM_MONITOR ISF_SIM_MONITOR_SEC ISF_SIM_MONITOR_DELAY ISF_SIM_MONITOR_SKIP ISF_SIM_MONITOR_GROUPS SIM_SAFETY_PLC ISAAC_ARGS"
