#!/bin/bash
# [S8] RSP 모드 (rsp:=sim|v5, SIM_RSP) 정적 검사. 컨테이너 안에서 돈다. 노드·gz·Isaac 을 띄우지 않는다 (launch 를 걸기만 한다).
#   bash rsp_static_check.sh <base commit | base 트리 폴더> <out 폴더>      예: rsp_static_check.sh 79c30c6 /tmp/s8_static
#   [주의] 호스트에서 만든 git worktree 는 .git 이 호스트 절대경로라 컨테이너에서 git 이 안 된다. 그때는 호스트에서
#     git archive <commit> mobile_robot_gz_sim amr_sim_robots > base.tar → docker cp → 컨테이너에서 풀어 그 폴더를 준다.
# 하는 일 (결과 줄은 <out>/SUMMARY, 원자료는 <out>/*.txt):
#   1. <base commit> 의 mobile_robot_gz_sim·amr_sim_robots 를 <out>/base_tree 로 git archive (작업 트리·index 는 안 건드림). 폴더면 복사
#   2. 같은 경로의 ament prefix (<out>/p) 를 base 트리 / 이 작업 트리로 번갈아 만들고 (xacro 머리 주석의 경로가 같아야 sha 가 같다)
#      launch_walk.py 로 spawn_robot·simulation·field_stack 조합 (robot_model legacy|simple × gz_prefix ''|/r1 × sim_backend isaac|gz) 을 건다
#   3. 기본값 불변: base 대 새 트리 node 줄 diff 0, 새 트리 rsp:=sim = 인자 없음
#   4. v5: RSP 하나 = amhs description.launch.py (output both, include 안), gz create 는 -string 이고 그 sha = 같은 조합 기본 RSP 의 sha
#   5. rsp_tf_check.py: v5 대 legacy·simple·run_fleet.py 계약 프레임 차 ≤ 1e-6
#   6. launch_multi.sh 의 SIM_RSP 블록을 떼어 stub 환경에서 (v5·sim·빈값·잘못된 값·자세 어긋남). [dflt2 11-20] 빈값 = v5 (기본 켬) 로 기대
# 환경: AMHS_DIR (기본 /isaac-sim/volume/work/v2_ws/src/amhs, 읽기만), SIM_WS (기본 /isaac-sim/volume/work/sim_ws — install 을 밑에 깔고 읽기만)
#   [S7·S8 합침] CAD_GZ_TEST_DIR = 6번 gz cad + v5 행이 쓰는 gz A 캐시 폴더 (읽기만, 기본 SIM_WS/cad_gz/aef09562f3a5bfdb). 없으면 그 행은 SKIP
# out 이 이 저장소 안이면 거부한다. 있으면 거부한다.
BASE=$1; OUT=$2
[ -n "$BASE" ] && [ -n "$OUT" ] || { sed -n '2,13p' "$0"; exit 2; }
SR=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)
case "$(readlink -m "$OUT")/" in "$SR"/*) echo "out 이 저장소 안: $OUT"; exit 2;; esac
[ -e "$OUT" ] && { echo "out 이 이미 있다: $OUT"; exit 2; }
AMHS=${AMHS_DIR:-/isaac-sim/volume/work/v2_ws/src/amhs}
SWS=${SIM_WS:-/isaac-sim/volume/work/sim_ws}
CADC=${CAD_GZ_TEST_DIR:-$SWS/cad_gz/aef09562f3a5bfdb}
TOOLS=$SR/amr_sim_robots/tools
mkdir -p "$OUT/base_tree" || exit 2
OUT=$(cd "$OUT" && pwd)
export PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
if [ -d "$BASE" ]; then
  [ -d "$BASE/mobile_robot_gz_sim" ] && [ -d "$BASE/amr_sim_robots" ] || { echo "base 폴더에 mobile_robot_gz_sim·amr_sim_robots 가 없다: $BASE"; exit 2; }
  cp -r "$BASE/mobile_robot_gz_sim" "$BASE/amr_sim_robots" "$OUT/base_tree/"
else
  git --no-optional-locks -C "$SR" archive --format=tar "$BASE" mobile_robot_gz_sim amr_sim_robots | tar -xf - -C "$OUT/base_tree" || { echo "git archive $BASE 실패"; exit 2; }
fi
source /opt/ros/jazzy/setup.bash
[ -f "$SWS/install/setup.bash" ] && source "$SWS/install/setup.bash" > /dev/null 2>&1
export AMENT_PREFIX_PATH=$OUT/p:$AMENT_PREFIX_PATH
unset SIM_EFFECTIVE_DIR
P=$OUT/p
mkprefix () {   # $1 = 트리 (mobile_robot_gz_sim·amr_sim_robots 를 가진 폴더)
  rm -rf "$P"; mkdir -p "$P/share/ament_index/resource_index/packages"
  local kv n d
  for kv in "mobile_robot_description=$AMHS/mobile_robot/mobile_robot_description" "mobile_robot_gz_sim=$1/mobile_robot_gz_sim" "amr_sim_robots=$1/amr_sim_robots"; do
    n=${kv%%=*}; d=${kv#*=}; touch "$P/share/ament_index/resource_index/packages/$n"; ln -s "$d" "$P/share/$n"
  done
}
walkset () {   # $1 = 트리, $2 = 출력, 나머지 = 모든 조합에 더할 인자
  local T=$1 O=$2 rm gp be; shift 2
  local L=$T/mobile_robot_gz_sim/launch
  : > "$O"
  w () { echo "## $(basename "$1") ${*:2}" >> "$O"; python3 "$TOOLS/launch_walk.py" "$@" 2>&1 | grep -v '^\[' \
         | sed "s#$T#T#g; s#/tmp/gz_bridge_[A-Za-z0-9_]*\.yaml#/tmp/gz_bridge_X.yaml#g" >> "$O"; }
  for rm in legacy simple; do for gp in '' /r1; do
    w "$L/spawn_robot.launch.py" robot_model:=$rm gz_prefix:=$gp robot_name:=r1 "$@"
  done; done
  for be in isaac gz; do for rm in legacy simple; do
    w "$L/simulation.launch.py" sim_backend:=$be robot_model:=$rm start_gz:=False gz_prefix:=/r1 robot_name:=r1 params_file:=/dev/null \
      localization:=amcl use_rviz:=False "$@"
    w "$L/field_stack.launch.py" sim_backend:=$be robot_model:=$rm start_gz:=False gz_prefix:=/r1 robot_name:=r1 localization:=amcl \
      with_winros_bridge:=True use_rviz:=False "$@" --only robot_state_publisher/robot_state_publisher,ros_gz_sim/create
  done; done
}
S=$OUT/SUMMARY; : > "$S"
say () { echo "$*" | tee -a "$S"; }
mkprefix "$OUT/base_tree"; walkset "$OUT/base_tree" "$OUT/walk_base.txt"
mkprefix "$SR";            walkset "$SR" "$OUT/walk_new.txt"; walkset "$SR" "$OUT/walk_new_rspsim.txt" rsp:=sim; walkset "$SR" "$OUT/walk_new_v5.txt" rsp:=v5
nb=$(grep -c '^node' "$OUT/walk_base.txt"); ne=$(grep -c '^include_error \|^Traceback' "$OUT"/walk_*.txt | awk -F: '{s+=$2} END {print s}')
diff <(grep -v '^##' "$OUT/walk_base.txt") <(grep -v '^##' "$OUT/walk_new.txt") > "$OUT/diff_base_new.txt"; d1=$?
diff <(grep -v '^##\|^walk_done' "$OUT/walk_new.txt") <(grep -v '^##\|^walk_done' "$OUT/walk_new_rspsim.txt") > "$OUT/diff_new_rspsim.txt"; d2=$?
say "$([ $d1 = 0 ] && echo PASS || echo FAIL) 1.default_unchanged base $BASE 대 새 트리: node 줄 $nb 개, diff $(grep -c '^[<>]' "$OUT/diff_base_new.txt") 줄"
say "$([ $d2 = 0 ] && echo PASS || echo FAIL) 2.rsp_sim_eq_default rsp:=sim 대 인자 없음: diff $(grep -c '^[<>]' "$OUT/diff_new_rspsim.txt") 줄"
say "$([ "$ne" = 0 ] && echo PASS || echo FAIL) 3.walk_errors include_error·Traceback $ne"
# v5: 조합마다 RSP 줄 하나 (output=both, scope ≥ 2 = include 안), sha 하나, create 는 -string 이고 sha = 같은 조합 기본 RSP
python3 - "$OUT/walk_new.txt" "$OUT/walk_new_v5.txt" > "$OUT/v5_check.txt" <<'EOF'
import re, sys
def blocks(p):
    out, cur = {}, None
    for ln in open(p):
        if ln.startswith('## '):
            cur = re.sub(r' rsp:=v5', '', ln[3:].strip()); out[cur] = []
        elif ln.startswith('node ') and cur:
            out[cur].append(ln.strip())
    return out
base, v5 = blocks(sys.argv[1]), blocks(sys.argv[2])
fail, shas = 0, set()
for k, nodes in v5.items():
    rsp = [n for n in nodes if n.startswith('node robot_state_publisher/')]
    cre = [n for n in nodes if n.startswith('node ros_gz_sim/create')]
    b_rsp = [n for n in base.get(k, []) if n.startswith('node robot_state_publisher/')]
    sha = re.findall(r"'robot_description': '(sha256:[0-9a-f]+/\d+)'", rsp[0]) if len(rsp) == 1 else []
    shas.update(sha)
    ok = len(rsp) == 1 and 'output=both' in rsp[0] and int(re.search(r'scope=(\d+)', rsp[0]).group(1)) >= 2
    note = ''
    if cre:
        b_sha = re.findall(r"'robot_description': '(sha256:[0-9a-f]+/\d+)'", b_rsp[0]) if b_rsp else []
        c = re.search(r"'-string', '(sha256:[0-9a-f]+/\d+)'", cre[0])
        ok = ok and len(cre) == 1 and c is not None and b_sha and c.group(1) == b_sha[0] and "'-topic'" not in cre[0]
        note = f" create -string {c.group(1) if c else None} = 기본 RSP {b_sha[0] if b_sha else None}"
    fail += not ok
    print(f"{'PASS' if ok else 'FAIL'} v5 {k}: rsp {len(rsp)} 개 {sha[0] if sha else None}{note}")
print(f"{'PASS' if fail == 0 and len(shas) == 1 else 'FAIL'} v5_sha_one: 조합 {len(v5)} 개, v5 robot_description sha {sorted(shas)}")
EOF
say "$(grep -q '^FAIL' "$OUT/v5_check.txt" && echo FAIL || echo PASS) 4.v5_launch $(grep -c '^PASS' "$OUT/v5_check.txt") PASS $(grep -c '^FAIL' "$OUT/v5_check.txt") FAIL ($(tail -1 "$OUT/v5_check.txt" | cut -d: -f2-))"
# 센서 자세 (TF 계약 프레임): v5 대 legacy·simple xacro·run_fleet.py
xacro "$P/share/mobile_robot_description/urdf/mobile_robot.urdf.xacro" robot_model:=v5 > "$OUT/v5.urdf"
xacro "$P/share/mobile_robot_gz_sim/urdf/mobile_robot_gz.urdf.xacro" > "$OUT/legacy.urdf"
xacro "$P/share/amr_sim_robots/urdf/simple.urdf.xacro" > "$OUT/simple.urdf"
python3 -I "$TOOLS/rsp_tf_check.py" "$OUT/v5.urdf" "$OUT/legacy.urdf" "$OUT/simple.urdf" "$SR/isaac/run_fleet.py" --json "$OUT/tf_check.json" > "$OUT/tf_check.txt"; r5=$?
say "$([ $r5 = 0 ] && echo PASS || echo FAIL) 5.tf_contract $(grep -c '^PASS' "$OUT/tf_check.txt") PASS $(grep -c '^FAIL' "$OUT/tf_check.txt") FAIL (v5 대 legacy·simple·run_fleet, base_link·front/back_laser_link·imu_link ≤ 1e-6)"
python3 -I "$TOOLS/rsp_tf_check.py" --selftest > "$OUT/tf_selftest.txt"; r5s=$?
say "$([ $r5s = 0 ] && echo PASS || echo FAIL) 5b.tf_selftest $(tail -1 "$OUT/tf_selftest.txt")"
# launch_multi.sh SIM_RSP 블록 (stub: ros2 pkg prefix → <out>/p)
H=$SR/mobile_robot_gz_sim/scripts/verify/harness/multi
awk '/^# \[S8\] SIM_RSP/{f=1} f{print} /^fi$/ && f{exit}' "$H/launch_multi.sh" > "$OUT/rsp_block.sh"
mkdir -p "$OUT/badrf"; sed 's/(0.218, -0.218, 0.190)/(0.218, -0.218, 0.191)/' "$SR/isaac/run_fleet.py" > "$OUT/badrf/run_fleet.py"
(
  _isf_norm () { printf '%s' "$1" | sed 's/#.*//; s/[[:space:]]//g' | tr 'A-Z' 'a-z'; }
  _isf_md5 () { md5sum < "$1" 2>/dev/null | cut -c1-12 || echo -; }
  ros2 () { [ "$1 $2" = "pkg prefix" ] && [ -e "$P/share/$3" ] && echo "$P"; }
  SIM_REPO=$SR
  for c in "isaac|-|v5|0|isaac" "isaac|simple|v5|0|isaac" "gz|-|v5|0|isaac" "gz|simple|v5|0|isaac" "isaac|-|sim|0|isaac" "gz|-||0|isaac" "isaac|-||0|isaac" "isaac|-|V5|0|isaac" "gz|-|bogus|2|isaac" "isaac|-|v5|2|badrf" "gz|cad|v5|0|cache" "gz|cad|v5|2|nocache" "gz|cad||2|nocache" "gz|cad||0|cache" "gz|bogus|v5|2|isaac"; do
    IFS='|' read -r SIM_BACKEND _RM SIM_RSP want rf <<< "$c"; [ "$_RM" = - ] && _RM=
    ISAAC_DIR=$SR/isaac; [ "$rf" = badrf ] && ISAAC_DIR=$OUT/badrf
    unset SIM_CAD_GZ_DIR; [ "$rf" = nocache ] && SIM_CAD_GZ_DIR=$OUT/nocache   # [S7·S8 합침] gz cad: 캐시 있음 → cad.urdf.xacro 와 대조, 없음 → rc 2
    if [ "$rf" = cache ]; then [ -f "$CADC/cad_gz.yaml" ] || { echo "SKIP gz robot=cad SIM_RSP=v5 (캐시 $CADC 없음)"; continue; }; SIM_CAD_GZ_DIR=$CADC; fi
    D=$OUT/blk/${SIM_BACKEND}_${_RM:-legacy}_${SIM_RSP:-empty}_$rf; mkdir -p "$D"; : > "$D/RUN_INFO"
    SIM_FIELD_LAUNCH=(mobile_robot_gz_sim field_stack.launch.py)
    ( source "$OUT/rsp_block.sh"; echo "${SIM_FIELD_LAUNCH[*]}" > "$D/sfl.txt" ) > "$D/out.txt" 2>&1; rc=$?
    ri=$(cat "$D/RUN_INFO"); sfl=$(cat "$D/sfl.txt" 2>/dev/null); exp_ri=0; case "$(echo "$SIM_RSP" | tr A-Z a-z)" in ""|v5) [ "$want" = 0 ] && exp_ri=1;; esac   # [dflt2] 빈값 = v5
    ok=0; [ "$rc" = "$want" ] && { { [ $exp_ri = 1 ] && [[ "$ri" == rsp=v5*tf_check=PASS ]] && [ "$sfl" = "mobile_robot_gz_sim field_stack.launch.py rsp:=v5" ]; } \
      || { [ $exp_ri = 0 ] && [ -z "$ri" ] && [[ "$sfl" != *rsp:=* ]]; }; } && ok=1
    [ "$rf" = cache ] && ! grep -q "$CADC/meshes/" "$D/rsp_check/phys.urdf" 2>/dev/null && ok=0   # 대조 상대 = 이 캐시의 메시를 쓰는 cad xacro
    echo "$([ $ok = 1 ] && echo PASS || echo FAIL) $SIM_BACKEND robot=${_RM:-legacy} SIM_RSP='$SIM_RSP' run_fleet=$rf rc=$rc (기대 $want) launch=[$sfl] RUN_INFO=[$ri] out=[$(sed 's/^\[[0-9:]*\] //' "$D/out.txt" | tr '\n' ' ' | cut -c1-200)]"
  done
) > "$OUT/block_test.txt"
say "$(grep -q '^FAIL' "$OUT/block_test.txt" && echo FAIL || echo PASS) 6.harness_block $(grep -c '^PASS' "$OUT/block_test.txt") PASS $(grep -c '^FAIL' "$OUT/block_test.txt") FAIL"
_head=$(git --no-optional-locks -C "$SR" rev-parse --short HEAD 2>/dev/null || echo "?(git 안 됨)")
_dirty=$(git --no-optional-locks -C "$SR" status --porcelain 2>/dev/null | wc -l)
say "RESULT $(grep -q '^FAIL' "$S" && echo FAIL || echo PASS) base=$BASE head=$_head dirty=$_dirty amhs=$AMHS tree_md5=$(cd "$SR" && cat mobile_robot_gz_sim/launch/*.py mobile_robot_gz_sim/scripts/verify/harness/multi/launch_multi.sh amr_sim_robots/tools/*.py | md5sum | cut -c1-12)"
