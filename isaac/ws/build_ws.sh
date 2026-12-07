#!/usr/bin/env bash
# [SIM_LAYOUT S2] sim_ws 빌드 (isaac-sim-620 안, isaac-sim 사용자). isaac_fleet_ws/build_ws.sh 를 sim_ws 용으로 옮긴 것.
#   docker exec -u isaac-sim isaac-sim-620 bash /isaac-sim/volume/work/sim_ws/src/amr-gz-sim-example/isaac/ws/build_ws.sh
#   (스냅샷 안의 사본으로 돌린다 → 템플릿·대상 목록도 스냅샷 것. 원본 SR 사본으로 돌리면 경고만 하고 그 템플릿을 쓴다)
#
# 하는 일:
#   1. SW/src/SYNC_INFO 가 있는지 (sync_src.sh 가 먼저), 스냅샷이 SYNC_INFO 그대로인지 (sync_src.sh --verify 와 같은 계산)는
#      BUILD_INFO 에 기록만 한다 (빌드는 스냅샷 기준).
#   2. colcon.meta.in → SW/colcon.meta, env.sh.in → SW/env.sh (@SW@, @OPT_DIR@ 치환). opt 파일이 없으면 FAIL.
#   3. colcon build --base-paths src --symlink-install --metas SW/colcon.meta --packages-up-to <build_targets.txt>
#      IFW 와 같은 플래그: BUILD_TESTING=OFF, CMAKE_BUILD_TYPE 없음 (nav2_package() 가 Release), nice 19, flock .locks/colcon.lock.
#      IFW 와 다른 점: cartographer 셋을 ignore 하지 않는다 (C3: 셋을 같이 빌드), --metas 명시 (빠지면 protobuf 힌트·
#      amr_bt_nodes 헤더 경로가 경고 없이 빠진다), PYTHONPYCACHEPREFIX=SW/.pycache.
#   4. SW/install/BUILD_INFO: 시각, colcon 인자, colcon.meta·env.sh 해시, SYNC_INFO 요약, 패키지별 소스 트리 sha,
#      S2 확인 항목 (cartographer_node 의 stationary_hold 문자열 수, ldd protobuf 경로, libcartographer.a 와 cartographer_node 시각).
#
# [S4 11-18] 빌드 전 검사: SW/src 에 같은 이름 패키지가 둘이면 FAIL (B1). 패키지의 CMake 캐시가 옛 소스 경로를 가리키면
#   그 패키지만 --cmake-clean-cache 로 먼저 따로 빌드하고 BUILD_INFO 에 'clean_cache <pkg> old= new=' 로 남긴다 (B2).
# 인자를 주면 --packages-up-to 대신 그 인자를 colcon 에 넘긴다 (예: --packages-select winros_bridge). BUILD_INFO 에 그대로 남는다.
# 환경변수: SW (기본: 이 파일 위치에서 찾음), OPT_DIR (기본 $SW/opt), WORKERS (6), MAKEFLAGS (-j2), BUILD_ALLOW_NO_SYNC=1 (SYNC_INFO 없이)
#   병렬 기본값 6 × -j2 = 컴파일 12 개 이하 = 20 코어의 60 % (작업 규칙: CPU 70 % 이내). IFW 기본 4 × -j5 = 20 은 쓰지 않는다
set -eo pipefail
export LC_ALL=C GIT_OPTIONAL_LOCKS=0
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "$HERE" in
  */sim_ws/src/amr-gz-sim-example/isaac/ws) SW_GUESS=${HERE%/src/amr-gz-sim-example/isaac/ws} ;;
  *) SW_GUESS=$(cd "$HERE/../../../../.." && pwd)/sim_ws
     echo "[build] 경고: 스냅샷 밖 ($HERE) 의 build_ws.sh — 템플릿·대상 목록이 스냅샷과 다를 수 있다";;
esac
SW=${SW:-$SW_GUESS}
OPT_DIR=${OPT_DIR:-$SW/opt}
[ -d /opt/ros/jazzy ] || { echo "[build] /opt/ros/jazzy 없음 — isaac-sim-620 안에서 돌린다"; exit 2; }
[ -d "$SW/src" ] || { echo "[build] $SW/src 없음 — 먼저 sync_src.sh"; exit 2; }
if [ ! -f "$SW/src/SYNC_INFO" ] && [ "${BUILD_ALLOW_NO_SYNC:-0}" != 1 ]; then echo "[build] SYNC_INFO 없음 — 먼저 sync_src.sh"; exit 2; fi
for f in "$OPT_DIR/protobuf_prefix/bin/protoc" "$OPT_DIR/protobuf_prefix/usr/include/google/protobuf" \
         "$OPT_DIR/ref_apt_headers/include" "$OPT_DIR/cyclone_prefix/opt/ros/jazzy"; do
  [ -e "$f" ] || { echo "[build] opt 파일 없음: $f (sync_src.sh 가 SIM_PRIV_DIR/opt 에서 복사한다)"; exit 2; }
done

# 템플릿 → SW
sed -e "s#@OPT_DIR@#$OPT_DIR#g" "$HERE/colcon.meta.in" > "$SW/colcon.meta.tmp" && mv -f "$SW/colcon.meta.tmp" "$SW/colcon.meta"
python3 -I -c 'import json,sys; json.load(open(sys.argv[1]))' "$SW/colcon.meta" || { echo "[build] colcon.meta JSON 오류"; exit 2; }
sed -e "s#@SW@#$SW#g" -e "s#@OPT_DIR@#$OPT_DIR#g" "$HERE/env.sh.in" > "$SW/env.sh.tmp" && mv -f "$SW/env.sh.tmp" "$SW/env.sh"
bash -n "$SW/env.sh"

cd "$SW"
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS="${MAKEFLAGS:--j2}" PYTHONPYCACHEPREFIX="$SW/.pycache"
WORKERS="${WORKERS:-6}"
mkdir -p "$SW/.locks" "$SW/.pycache" "$SW/results/runs"

# 대상 목록 (# 주석, ? = 선택)
ALL_PKGS=$(colcon list --base-paths src --names-only 2>/dev/null)
# [S4 11-18] B1: 같은 이름 패키지가 SW/src 에 둘이면 FAIL (예: 옛 IFW 사본 SW/src/amr_sim_bridge 와 SR 의 amr_sim_bridge).
#   colcon list 는 중복을 rc 0 으로 그대로 보여 주고 colcon build 는 멈춘다. sync_src.sh 가 옛 사본을 SW/attic 으로 옮긴다
DUPS=$(sort <<<"$ALL_PKGS" | uniq -d)
if [ -n "$DUPS" ]; then
  echo "[build] SW/src 에 같은 이름 패키지가 둘 이상 — 중단 (sync_src.sh 가 옛 사본을 SW/attic 으로 옮겼는지 본다):"
  for d in $DUPS; do colcon list --base-paths src 2>/dev/null | awk -v n="$d" '$1 == n {print "  " $0}'; done
  exit 2
fi
TARGETS=(); SKIPPED=()
set -f   # '?이름' 이 glob 으로 풀리지 않게
for t in $(sed 's/#.*//' "$HERE/build_targets.txt"); do
  opt=0; [ "${t#\?}" != "$t" ] && { opt=1; t=${t#\?}; }
  if grep -qxF "$t" <<<"$ALL_PKGS"; then TARGETS+=("$t")
  elif [ $opt = 1 ]; then SKIPPED+=("$t")
  else echo "[build] 대상 패키지가 SW/src 에 없음: $t"; exit 2; fi
done
set +f
if [ $# -eq 0 ]; then SEL=(--packages-up-to "${TARGETS[@]}"); else SEL=("$@"); fi
IGN=(cartographer_rviz nav2_rviz_plugins nav2_constrained_smoother)
ARGS=(build --base-paths src --symlink-install --metas "$SW/colcon.meta" --parallel-workers "$WORKERS"
      "${SEL[@]}" --packages-ignore "${IGN[@]}" --cmake-args -DBUILD_TESTING=OFF --event-handlers console_cohesion+ summary+)

exec 9> "$SW/.locks/colcon.lock"
echo "[build] colcon.lock 대기 …"; flock 9
T0=$(date '+%F %T %z'); S0=$(date +%s)

# [S4 11-18] B2: build/<pkg>/CMakeCache.txt 의 CMAKE_HOME_DIRECTORY 가 지금 소스 경로와 다르면 (패키지가 옮겨 갔다,
#   예: amr_sim_bridge SW/src/amr_sim_bridge → SW/src/amr-gz-sim-example/amr_sim_bridge) 그 패키지만 먼저
#   --packages-select <pkg> --cmake-clean-cache 로 따로 빌드한다 (나머지 패키지의 캐시는 그대로). 대상은 이번에 빌드할 패키지만.
SELECTED=$(colcon list --base-paths src --names-only "${SEL[@]}" --packages-ignore "${IGN[@]}" 2>/dev/null) || SELECTED=$ALL_PKGS
CLEAN=(); CLEAN_INFO=()
while read -r name path _type; do
  [ -n "$name" ] || continue
  grep -qxF "$name" <<<"$SELECTED" || continue
  cc=$SW/build/$name/CMakeCache.txt
  [ -f "$cc" ] || continue
  old=$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$cc")
  new=$(readlink -f "$SW/$path")
  [ -z "$old" ] || [ "$(readlink -m "$old")" = "$new" ] && continue
  CLEAN+=("$name"); CLEAN_INFO+=("$name old=$old new=$new")
done < <(colcon list --base-paths src 2>/dev/null)
CLEAN_RC=0
if [ ${#CLEAN[@]} -gt 0 ]; then
  CARGS=(build --base-paths src --symlink-install --metas "$SW/colcon.meta" --parallel-workers "$WORKERS"
         --packages-select "${CLEAN[@]}" --cmake-clean-cache --cmake-args -DBUILD_TESTING=OFF --event-handlers console_cohesion+ summary+)
  echo "[build] CMake 소스 경로가 바뀐 패키지: ${CLEAN_INFO[*]}"
  echo "[build] $T0 colcon ${CARGS[*]}"
  set +e; nice -n 19 colcon "${CARGS[@]}"; CLEAN_RC=$?; set -e
  [ $CLEAN_RC = 0 ] || echo "[build] clean-cache 빌드 실패 rc=$CLEAN_RC — 본 빌드는 하지 않는다"
fi

echo "[build] $T0 colcon ${ARGS[*]}"
set +e
if [ $CLEAN_RC = 0 ]; then nice -n 19 colcon "${ARGS[@]}"; RC=$?; else RC=$CLEAN_RC; fi
set -e
T1=$(date '+%F %T %z'); S1=$(date +%s)

# BUILD_INFO
_sha () { [ -e "$1" ] && sha256sum < "$1" | cut -c1-64 || echo missing; }
_tree () { (cd "$1" && find . \( -name __pycache__ -o -name '*.pyc' \) -prune -o -type f -print0 | sort -z | xargs -0 -r sha256sum) | sha256sum | cut -c1-16; }
BI=$SW/install/BUILD_INFO
mkdir -p "$SW/install"
{
  echo "# BUILD_INFO — build_ws.sh ($(id -un) uid $(id -u) @ $(hostname))"
  echo "start=$T0 end=$T1 seconds=$((S1 - S0)) rc=$RC"
  echo "colcon_args=${ARGS[*]}"
  echo "dup_packages=none"   # [S4 11-18] B1 검사 통과 (중복이면 위에서 멈춘다)
  for c in "${CLEAN_INFO[@]}"; do echo "clean_cache $c rc=$CLEAN_RC"; done   # [S4 11-18] B2
  echo "parallel workers=$WORKERS makeflags=$MAKEFLAGS nproc=$(nproc)"
  echo "colcon_version=$(python3 -I -c 'import colcon_core; print(colcon_core.__version__)' 2>/dev/null || echo unknown)"
  echo "build_ws.sh sha256=$(_sha "$HERE/build_ws.sh") path=$HERE"
  echo "colcon.meta sha256=$(_sha "$SW/colcon.meta") template=$(_sha "$HERE/colcon.meta.in")"
  echo "env.sh sha256=$(_sha "$SW/env.sh") template=$(_sha "$HERE/env.sh.in")"
  echo "build_targets.txt sha256=$(_sha "$HERE/build_targets.txt") skipped_optional=${SKIPPED[*]:-none}"
  echo "opt_dir=$OPT_DIR"
  if [ -f "$SW/src/SYNC_INFO" ]; then
    echo "sync_info sha256=$(_sha "$SW/src/SYNC_INFO")"
    grep -E '^(source|snapshot|stale_during_sync|ignored)' "$SW/src/SYNC_INFO" | sed 's/^/sync: /'
  else
    echo "sync_info=missing (BUILD_ALLOW_NO_SYNC=1)"
  fi
  # S2 확인 (계획서 6.3 S2 행, 3.1 preflight 표의 carto 짝·protobuf)
  CN=$SW/install/cartographer_ros/lib/cartographer_ros/cartographer_node
  [ -e "$CN" ] || CN=$(find "$SW/install/cartographer_ros" -name cartographer_node -type f 2>/dev/null | head -1)
  if [ -n "$CN" ] && [ -e "$CN" ]; then
    echo "check cartographer_node=$CN stationary_hold_strings=$(strings "$(readlink -f "$CN")" | grep -c stationary_hold || true)"
    echo "check cartographer_node_libprotobuf=$(ldd "$CN" 2>/dev/null | awk '/libprotobuf/ {print $3}' | tr '\n' ' ')"
    LA=$(find "$SW/install/cartographer" "$SW/build/cartographer" -name 'libcartographer.a' 2>/dev/null | head -1)
    echo "check libcartographer.a=${LA:-missing} mtime=$( [ -n "$LA" ] && stat -c %Y "$LA" || echo -) cartographer_node_mtime=$(stat -c %Y "$(readlink -f "$CN")")"
  else
    echo "check cartographer_node=missing"
  fi
  # 패키지별 소스 트리 sha (colcon list 가 본 경로)
  colcon list --base-paths src 2>/dev/null | while read -r name path _type; do
    if [ -d "$SW/install/$name" ]; then
      echo "pkg $name src_sha=$(_tree "$SW/$path") built_mtime=$(stat -c %Y "$SW/install/$name") path=$path"
    fi
  done
} > "$BI.tmp" 2>&1
mv -f "$BI.tmp" "$BI"
echo "[build] rc=$RC, $((S1 - S0)) s → $BI"
grep -E '^(start|check|sync: stale)' "$BI" | sed 's/^/  /'
exit $RC
