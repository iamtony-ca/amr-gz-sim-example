#!/usr/bin/env bash
# [SIM_LAYOUT S2] sim_ws 소스 스냅샷 — AM·SR 작업 트리를 SW/src/ 로 rsync 하고 SW/src/SYNC_INFO 를 쓴다.
#   계획: docs/history/ifw/docs/SIM_LAYOUT_PLAN.md 3.1절, 6.3 S2 행 (지금 상태는 docs/layout.md).
#
#   bash sync_src.sh            스냅샷 갱신 (--delete). 사람은 스냅샷을 고치지 않는다
#   bash sync_src.sh --dry      rsync -n 으로 바뀔 파일만 보여 준다 (SW 는 건드리지 않음)
#   bash sync_src.sh --verify   스냅샷 트리 해시를 다시 재서 SYNC_INFO 와 비교 (다르면 rc 1 = 누가 스냅샷을 고쳤거나 sync 중)
#   bash sync_src.sh --fresh    출처 (AM·SR) 가 SYNC_INFO 이후 바뀌었는지 (바뀌었으면 rc 1, 판은 스냅샷 기준으로 돈다)
#
# 반드시 **원본 SR** 의 이 파일로 돌린다 (SW 스냅샷 안의 사본으로 돌리면 거부). rsync 가 있어야 한다:
#   호스트 (tony):  bash ~/docker/isaac-sim-620/volume/work/v2_ws/src/amr-gz-sim-example/isaac/ws/sync_src.sh
#   (620 이미지에는 2026-11-17 현재 rsync 가 없다 — 컨테이너에서 돌리려면 이미지에 넣는 것이 먼저다)
#
# 환경변수 (모두 기본값 있음; 경로는 이 파일 위치에서 찾는다 → 호스트·컨테이너 어느 쪽 표기든 된다):
#   W        작업 폴더 (기본: 이 파일 = W/v2_ws/src/amr-gz-sim-example/isaac/ws)
#   AM_SRC   amhs 작업 트리          (기본 $W/v2_ws/src/amhs)       — 읽기만 (git 은 GIT_OPTIONAL_LOCKS=0)
#   SR_SRC   sim 저장소 작업 트리     (기본 이 파일의 ../..)          — 읽기만
#   SW       sim_ws                   (기본 $W/sim_ws)               — 여기에만 쓴다
#   SIM_PRIV_DIR  저장소 밖 자산 폴더 (D3, git 아님; 기본 $W/v2_ws/src/amr_sim_private) — 읽기만. CAD 와 opt 의 출처
#   SIM_CAD_DIR  CAD 폴더 (기본 $SIM_PRIV_DIR). 안 구조는 SR 목표 경로와 같다: isaac/assets/robot_cad/, assets/amr_cad/
#   SYNC_REFRESH_OPT=1               [정리 11-18] SW/opt 를 SW/attic/<시각>/opt 로 옮기고 $SIM_PRIV_DIR/opt 에서 다시 복사
#                                    (기본: SW/opt 가 없을 때만 복사. 있으면 출처와 트리 sha 를 비교해 SYNC_INFO 에 same|DIFF)
#   (없앰) SYNC_IFW_PARTS — [정리 11-18] 옛 작업 공간 대체 출처는 없다. 배포 부분은 모두 SR (없으면 멈춤), CAD·opt 는 SIM_PRIV_DIR
#   SYNC_SKIP_AM=1                   amhs 스냅샷을 그대로 둔다 (SYNC_INFO 의 amhs 줄은 예전 값 + amhs_snapshot=kept)
#   SYNC_CONTAINER                   판 검사용 컨테이너 (기본 isaac-sim-620). 호스트에서 돌 때 docker exec -u 0 로 ISF_RUN 표식을 센다
#   SYNC_CHECKSUM=1                  rsync --checksum (기본: 크기+mtime)
#   SYNC_FORCE=1                     판이 도는 중이어도 sync (기본: 거부)
set -euo pipefail
export GIT_OPTIONAL_LOCKS=0 LC_ALL=C
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
MODE=${1:-sync}
case "$MODE" in sync|--dry|--verify|--fresh) ;; -h|--help) sed -n '2,29p' "$0"; exit 0;; *) echo "[sync] 모르는 인자: $MODE"; exit 2;; esac

case "$HERE" in
  */sim_ws/src/*) echo "[sync] 스냅샷 안의 사본으로는 돌리지 않는다 ($HERE). 원본 SR 의 isaac/ws/sync_src.sh 를 쓴다"; exit 2;;
esac
W=${W:-$(cd "$HERE/../../../../.." && pwd)}
AM_SRC=${AM_SRC:-$W/v2_ws/src/amhs}
SR_SRC=${SR_SRC:-$(cd "$HERE/../.." && pwd)}
SW=${SW:-$W/sim_ws}
SIM_PRIV_DIR=${SIM_PRIV_DIR:-$W/v2_ws/src/amr_sim_private}
SIM_PRIV_DIR=${SIM_PRIV_DIR%/}
SIM_CAD_DIR=${SIM_CAD_DIR:-$SIM_PRIV_DIR}
SIM_CAD_DIR=${SIM_CAD_DIR%/}
OPT_SRC=$SIM_PRIV_DIR/opt
for d in "$AM_SRC" "$SR_SRC"; do [ -d "$d/.git" ] || { echo "[sync] git 작업 트리 아님: $d"; exit 2; }; done
case "$SW" in "$AM_SRC"*|"$SR_SRC"*|"$SIM_PRIV_DIR"*|"$SIM_CAD_DIR"*) echo "[sync] SW 가 출처 안: $SW"; exit 2;; esac
[ -z "${SYNC_IFW_PARTS:-}" ] || { echo "[sync] SYNC_IFW_PARTS 는 정리 단계 (11-18) 에서 없앴다 — 옛 작업 공간 대체 출처가 없다. 변수를 빼고 돌린다"; exit 2; }
SYNC_SKIP_AM=${SYNC_SKIP_AM:-0}
SYNC_REFRESH_OPT=${SYNC_REFRESH_OPT:-0}

# 스냅샷 트리 해시에서 빼는 것 (빌드·실행 부산물; 판 도중 생겨도 INVALID 가 아니다)
_tree_sha () {   # $1 = 폴더 → "<sha256> <항목 수>" (파일 내용 sha + 심링크 대상, 상대경로 정렬)
  local d=$1 list
  [ -d "$d" ] || { echo "- 0"; return; }
  list=$(cd "$d" && {
    find . \( -name .git -o -name __pycache__ -o -name logs -o -name '*.pyc' \) -prune -o -type f -print0 | sort -z | xargs -0 -r sha256sum
    find . \( -name .git -o -name __pycache__ -o -name logs \) -prune -o -type l -printf 'link %p -> %l\n' | sort
  })
  echo "$(printf '%s\n' "$list" | sha256sum | cut -c1-64) $(printf '%s\n' "$list" | grep -c . || true)"
}
_git_info () {   # $1 = 저장소 → key=value 줄들
  local r=$1 head br dirty dsha usha
  head=$(git -C "$r" --no-optional-locks rev-parse HEAD)
  br=$(git -C "$r" --no-optional-locks rev-parse --abbrev-ref HEAD)
  dirty=$(git -C "$r" --no-optional-locks status --porcelain --untracked-files=all | wc -l)
  dsha=$(git -C "$r" --no-optional-locks diff HEAD --binary | sha256sum | cut -c1-64)
  usha=$( (cd "$r" && git --no-optional-locks ls-files --others --exclude-standard -z | sort -z | xargs -0 -r sha256sum) | sha256sum | cut -c1-64)
  echo "head=$head branch=$br dirty_files=$dirty diff_head_sha256=$dsha untracked_sha256=$usha"
}
_file_sha () { [ -f "$1" ] && sha256sum < "$1" | cut -c1-64 || echo missing; }

# AM: sim 이 읽는 gitignored 현장 파일 (프로젝트 메모 (비공개): *_default 에서 만든 파일)
AM_IGNORED=(scripts/amr_batch/map.cfg software/ammr_common_config/config/common_ammr.yaml scripts/amr_batch/run_all_auto.sh)

RSYNC_EXCL_COMMON=(--exclude=.git/ --exclude=__pycache__/ --exclude='*.pyc' --exclude=/build/ --exclude=/install/ --exclude=/log/)
AM_EXCL=("${RSYNC_EXCL_COMMON[@]}" --exclude=/software/visp/visp-ws/)
SR_EXCL=("${RSYNC_EXCL_COMMON[@]}" --exclude=/sim_runs/ --exclude=/isaac/logs/ --exclude=logs/)
# [12-07 공개 정리] 현장 파생 파일은 SR (공개) 에 두지 않고 $SIM_PRIV_DIR/sr_overlay/ (SR 과 같은 경로 구조) 에 둔다.
#   SR rsync 는 그 경로를 건드리지 않고 (제외 = --delete 도 안 함), 아래 overlay 단계가 덧씌운다. 목록 = sr_overlay 안의 파일 경로.
OVL_SRC=$SIM_PRIV_DIR/sr_overlay
[ -d "$OVL_SRC" ] && while IFS= read -r _f; do SR_EXCL+=("--exclude=/${_f}"); done < <(cd "$OVL_SRC" && find . -type f | sed 's#^\./##' | sort)
# -a 대신 -rlt: 모드·소유자를 옮기지 않아야 SW 의 기본 ACL 이 남는다 (uid 1000·1234 둘 다 쓰기). 실행 비트는 rsync 가 원본에서 가져온다.
RSYNC=(rsync -rlt --no-perms --no-owner --no-group --delete --itemize-changes)
[ "${SYNC_CHECKSUM:-0}" = 1 ] && RSYNC+=(--checksum)

# [S4h 11-17] 배포 부분: 이름|출처종류|출처|대상|rsync제외...  (출처종류 sr = SR 사본, cad = SIM_CAD_DIR)
#   SR 사본은 sync 때 **SW 스냅샷 안 사본** (SW/src/amr-gz-sim-example/isaac/...) 에서 뜬다 → 배포본이 스냅샷과 늘 같다.
#   --dry 때는 스냅샷이 아직 안 바뀌었으므로 SR 작업 트리에서 본다. SR 에 있는지는 늘 SR 작업 트리로 정한다.
#   제외한 경로는 rsync --delete 에서도 지켜진다. [S4 11-18] SW/isaac/ament_prefix 는 아래 '은퇴' 가 SW/attic 으로 옮긴다.
#   예전 (S2) 동작: SR 에 isaac/run_fleet.py 가 생기면 옛 대체 부분 전체가 꺼져 maps·CAD·bridge·opt 가 소리 없이 빠졌다.
#   [정리 11-18] 옛 작업 공간 대체 분기를 없앴다. SR 에 있어야 할 부분 (isaac·carto·maps·measure·amr_sim_bridge) 이 없으면 멈춘다.
#   harness 부분은 SR 에 isaac/harness 가 있을 때만 (U3: 은퇴한 옛 Isaac 하네스. 지우면 SW/harness 를 아래 '은퇴' 가 attic 으로).
_SRI () { if [ "$MODE" = --dry ]; then echo "$SR_SRC/isaac"; else echo "$SW/src/amr-gz-sim-example/isaac"; fi; }
_has_sr () { [ -e "$SR_SRC/isaac/$1" ]; }
deploy_parts () {
  local S x; S=$(_SRI)
  for x in run_fleet.py carto maps measure; do _has_sr "$x" || { echo "[sync] SR 에 isaac/$x 가 없다 — 대체 출처는 없앴다 (정리 11-18)" >&2; return 2; }; done
  [ -d "$SR_SRC/amr_sim_bridge" ] || { echo "[sync] SR 에 amr_sim_bridge/ 가 없다 — 대체 출처는 없앴다 (정리 11-18)" >&2; return 2; }
  echo "isaac|sr|$S/|$SW/isaac/|--exclude=/ws/ --exclude=/harness/ --exclude=/carto/ --exclude=/maps/ --exclude=/measure/ --exclude=/COLCON_IGNORE --exclude=/logs/ --exclude=/assets/robot_cad/ --exclude=/ament_prefix/ --exclude=__pycache__/"
  # CAD 파생 (D3: git 에 넣지 않는다). amr_cad_fleet_*.usda 가 @../../../assets/amr_cad/...@ 를 payload 로 읽는다 (SW/isaac → SW/assets)
  echo "cad_robot|cad|$SIM_CAD_DIR/isaac/assets/robot_cad/|$SW/isaac/assets/robot_cad/|"
  # [S5 g2-4] SR/isaac/harness 은퇴 (RETIRED.md). 판의 하네스는 SW/src 스냅샷의 공통 하네스 mobile_robot_gz_sim/scripts/verify/harness/multi.
  #   [정리 11-18] SR 에 있을 때만 배포한다 (U3 로 지우면 이 부분 줄이 없어지고 SW/harness 는 attic 으로).
  [ -d "$SR_SRC/isaac/harness" ] && echo "harness|sr|$S/harness/|$SW/harness/|--exclude=__pycache__/ --exclude=.pytest_cache/ --delete-excluded"
  echo "carto|sr|$S/carto/|$SW/carto/|--exclude=/runs/ --exclude=__pycache__/"
  echo "maps|sr|$S/maps/|$SW/maps/|"
  echo "measure|sr|$S/measure/|$SW/measure/|--exclude=/layout/ --exclude=__pycache__/"
  # [S2 11-17] RTX 판 (--cad-visual gz) 의 메시. 없으면 소리 없이 빠진다 (S2_VERIFY.md R6)
  echo "cad_meshes|cad|$SIM_CAD_DIR/assets/amr_cad/|$SW/assets/amr_cad/|"
  return 0
}

if [ "$MODE" = --verify ]; then
  [ -f "$SW/src/SYNC_INFO" ] || { echo "[sync] SYNC_INFO 없음: $SW/src/SYNC_INFO"; exit 2; }
  bad=0
  while read -r name want_sha want_n path; do
    got=$(_tree_sha "$path"); g_sha=${got%% *}; g_n=${got##* }
    if [ "$g_sha" = "$want_sha" ]; then echo "OK   $name ($g_n 파일)"; else echo "DIFF $name: SYNC_INFO $want_sha ($want_n) / 지금 $g_sha ($g_n) — $path"; bad=1; fi
  done < <(sed -n 's/^snapshot \([^ ]*\) tree_sha256=\([^ ]*\) files=\([^ ]*\) path=\(.*\)$/\1 \2 \3 \4/p' "$SW/src/SYNC_INFO")
  # [S4h] 배포 부분 (part 줄) 마다 snapshot 줄이 있어야 한다 (항목이 빠지면 FAIL)
  while read -r pn; do
    grep -q "^snapshot $pn " "$SW/src/SYNC_INFO" || { echo "FAIL part $pn 의 snapshot 줄이 없다"; bad=1; }
  done < <(sed -n 's/^part \([^ ]*\) .*/\1/p' "$SW/src/SYNC_INFO")
  exit $bad
fi
if [ "$MODE" = --fresh ]; then
  [ -f "$SW/src/SYNC_INFO" ] || { echo "[sync] SYNC_INFO 없음"; exit 2; }
  bad=0
  for pair in "amhs|$AM_SRC" "amr-gz-sim-example|$SR_SRC"; do
    n=${pair%%|*}; r=${pair#*|}
    now=$(_git_info "$r"); was=$(sed -n "s/^source $n \(head=.*\) path=.*/\1/p" "$SW/src/SYNC_INFO")
    if [ "$now" = "$was" ]; then echo "같음 $n"; else echo "바뀜 $n"; echo "  SYNC_INFO: $was"; echo "  지금     : $now"; bad=1; fi
  done
  for f in "${AM_IGNORED[@]}"; do
    now=$(_file_sha "$AM_SRC/$f"); was=$(sed -n "s|^ignored amhs/$f sha256=||p" "$SW/src/SYNC_INFO")
    [ "$now" = "$was" ] || { echo "바뀜 amhs/$f (gitignored)"; bad=1; }
  done
  exit $bad
fi

command -v rsync >/dev/null || { echo "[sync] rsync 없음 (620 이미지에는 없다). 호스트에서 돌리거나 이미지에 rsync 를 넣는다"; exit 2; }

# 판이 도는 중이면 거부 (스냅샷이 판 도중 바뀌면 그 판은 섞인다). /proc/*/environ 을 못 읽는 프로세스 (다른 uid) 는 못 본다.
#   [S4h] 호스트에서 돌 때는 컨테이너 안을 root 로 본다 (docker exec -u 0, 읽기만): ISF_RUN=<SW 컨테이너 경로>/ 표식 (Isaac 판) 과
#   argv 에 <SW>/install/·<SW>/src/ 가 있는 프로세스 (gz 판, 빌드). docker 가 있는데 검사가 실패하면 sync 를 거부한다.
_busy_ctr () {
  local c=${SYNC_CONTAINER:-isaac-sim-620} csw running
  case "$SW" in */volume/*) csw="/isaac-sim/volume/${SW#*/volume/}";; *) echo "[sync] 경고: SW 가 volume 밖 — 컨테이너 검사 건너뜀" >&2; return 0;; esac
  running=$(docker inspect -f '{{.State.Running}}' "$c" 2>/dev/null) || { echo "[sync] 경고: 컨테이너 $c 없음 — 컨테이너 검사 건너뜀" >&2; return 0; }
  [ "$running" = true ] || return 0
  # shellcheck disable=SC2016
  docker exec -u 0 "$c" bash -c 'csw=$1; for p in /proc/[0-9]*; do p=${p#/proc/}; [ "$p" = $$ ] && continue
      e=$(tr "\0" "\n" < /proc/$p/environ 2>/dev/null | grep -m1 "^ISF_RUN=$csw/") && echo "ctr pid $p $e"
      a=$(tr "\0" " " < /proc/$p/cmdline 2>/dev/null) || continue
      case "$a" in *"$csw/install/"*|*"$csw/src/"*) echo "ctr pid $p argv ${a:0:160}";; esac
    done; echo CHECK_DONE' _ "$csw" || return 1
}
if [ "$MODE" = sync ] && [ "${SYNC_FORCE:-0}" != 1 ]; then
  busy=$(for p in /proc/[0-9]*; do tr '\0' '\n' 2>/dev/null < "$p/environ" | grep -m1 "^ISF_RUN=$SW/" ; done | sort -u || true)
  if [ ! -e /isaac-sim ] && command -v docker >/dev/null; then
    cb=$(_busy_ctr) || { echo "[sync] 컨테이너 판 검사 실패 (docker exec -u 0) — 거부 (SYNC_FORCE=1 로 무시)"; exit 3; }
    if [ -n "$cb" ] && ! grep -qx CHECK_DONE <<< "$cb"; then echo "[sync] 컨테이너 판 검사 출력 이상 — 거부:"; echo "$cb"; exit 3; fi
    busy=$(printf '%s\n%s' "$busy" "$(printf '%s\n' "$cb" | grep -v '^CHECK_DONE$')" | grep . || true)
  fi
  [ -z "$busy" ] || { echo "[sync] SW 판이 도는 중 — 끝난 뒤 sync (SYNC_FORCE=1 로 무시):"; echo "$busy"; exit 3; }
fi

DRY=()
[ "$MODE" = --dry ] && DRY=(-n)
if [ "$MODE" = sync ]; then
  mkdir -p "$SW/src" "$SW/results/runs" "$SW/.locks" "$SW/.pycache"
  exec 9> "$SW/.locks/colcon.lock"
  flock -n 9 || { echo "[sync] $SW/.locks/colcon.lock 사용 중 (빌드 중) — 끝난 뒤 다시"; exit 3; }
else
  [ -d "$SW/src" ] || { echo "[sync] --dry: $SW/src 가 아직 없다 (첫 sync 는 전부 새로 복사)"; }
fi

LOG=$(mktemp "${TMPDIR:-/tmp}/sync_src.XXXXXX")
trap 'rm -f "$LOG"' EXIT
_rs () {   # 이름 출처/ 대상/ 제외...
  local name=$1 src=$2 dst=$3; shift 3
  [ -d "$src" ] || { echo "[sync] 출처 없음: $src"; exit 2; }
  [ "$MODE" = sync ] && mkdir -p "$dst"
  "${RSYNC[@]}" "${DRY[@]}" "$@" "$src" "$dst" > "$LOG"
  echo "  $name: 바뀜 $(grep -c '^[<>c]f' "$LOG" || true) 파일, 지움 $(grep -c '^\*deleting' "$LOG" || true)"
  # (바뀐 것이 없으면 grep 이 1 → pipefail·set -e 로 스크립트가 멈추던 것을 막는다)
  if [ "$MODE" = --dry ] && [ -d "$dst" ]; then grep -E '^([<>c]f|\*deleting)' "$LOG" | head -40 | sed 's/^/    /' || true; fi
  return 0
}

T0=$(date '+%F %T %z')
echo "[sync] $T0  AM=$AM_SRC  SR=$SR_SRC  PRIV=$SIM_PRIV_DIR  CAD=$SIM_CAD_DIR  →  SW=$SW"
# git 정보는 rsync 전·후 두 번 재서 다르면 (sync 도중 사용자가 고침) 경고한다
GA0=$(_git_info "$AM_SRC"); GS0=$(_git_info "$SR_SRC")
if [ "$SYNC_SKIP_AM" = 1 ]; then
  [ -f "$SW/src/SYNC_INFO" ] && [ -d "$SW/src/amhs" ] || { echo "[sync] SYNC_SKIP_AM=1 인데 예전 amhs 스냅샷·SYNC_INFO 가 없다"; exit 2; }
  echo "  amhs: 그대로 둠 (SYNC_SKIP_AM=1)"
else
  _rs amhs "$AM_SRC/" "$SW/src/amhs/" "${AM_EXCL[@]}"
fi
_rs amr-gz-sim-example "$SR_SRC/" "$SW/src/amr-gz-sim-example/" "${SR_EXCL[@]}"
# [12-07 공개 정리] 현장 파생 파일 overlay (PRIV sr_overlay → SR 스냅샷, --delete 없음). 없으면 멈춘다 (현장 설정 없이 판을 돌리지 않게)
[ -d "$OVL_SRC" ] || { echo "[sync] sr_overlay 없음: $OVL_SRC (현장 파생 파일 — PRIV README)"; exit 2; }
[ "$MODE" = sync ] && mkdir -p "$SW/src/amr-gz-sim-example"
rsync -rlt --no-perms --no-owner --no-group --itemize-changes "${DRY[@]}" "$OVL_SRC/" "$SW/src/amr-gz-sim-example/" > "$LOG"
echo "  priv:sr_overlay: 바뀜 $(grep -c '^[<>c]f' "$LOG" || true) 파일 ($OVL_SRC)"
PARTS=$(deploy_parts) || exit 2
while IFS='|' read -r name from src dst excl; do
  # shellcheck disable=SC2086
  _rs "$from:$name" "$src" "$dst" $excl
done <<< "$PARTS"
# [S4 11-18] 은퇴: SR 로 옮긴 것의 옛 SW 사본을 SW/attic/<시각>/<이름> 으로 mv 한다 (지우지 않는다. 같은 파일시스템 안 rename).
#   ① SW/src/amr_sim_bridge (옛 작업 공간 사본) — SR 에 amr_sim_bridge/ 가 있으면 스냅샷 SW/src/amr-gz-sim-example/amr_sim_bridge 와
#      같은 이름 패키지가 둘이 된다 (colcon 중복, build_ws.sh 가 FAIL).
#   ② SW/isaac/ament_prefix — import_robot.py 가 SW install 을 쓴다 (S4 c4-2). isaac 부분 출처가 sr 일 때만.
#   기록: SYNC_INFO 의 'retired' 줄 (이번 sync 것만), SW/attic/RETIRED.log (누적). --dry 는 보여 주기만 한다.
#   되돌리기: attic 의 옛 사본을 mv 로 되돌린다 (RETIRED.log 의 from·to).
RETIRED=()
ATTIC_TS=$(date +%y%m%d_%H%M%S)
_retire () {   # 이름 경로
  local name=$1 p=$2 dst
  [ -e "$p" ] || [ -L "$p" ] || return 0
  dst=$SW/attic/$ATTIC_TS/$name
  if [ "$MODE" = --dry ]; then echo "  retire (dry): $name $p → $dst"; return 0; fi
  [ -e "$dst" ] && { echo "[sync] attic 에 이미 있다: $dst"; exit 2; }
  mkdir -p "$SW/attic/$ATTIC_TS"
  mv "$p" "$dst"
  echo "  retire: $name $p → $dst"
  RETIRED+=("retired $name from=$p to=$dst")
  echo "$(date '+%F %T %z') retired $name from=$p to=$dst sr_head=$(git -C "$SR_SRC" --no-optional-locks rev-parse --short HEAD)" >> "$SW/attic/RETIRED.log"
}
[ -d "$SR_SRC/amr_sim_bridge" ] && _retire src_amr_sim_bridge "$SW/src/amr_sim_bridge"
_has_sr run_fleet.py && _retire isaac_ament_prefix "$SW/isaac/ament_prefix"
#   ③ [정리 11-18] SW/harness — SR/isaac/harness 를 지운 뒤 (U3). 판은 공통 하네스 (SW/src 스냅샷) 를 쓴다
[ -d "$SR_SRC/isaac/harness" ] || _retire harness "$SW/harness"
# opt (protobuf·cyclone·apt 헤더): 출처 $SIM_PRIV_DIR/opt. 경로는 늘 SW/opt (build_ws.sh OPT_DIR 기본 — 경로가 같아야 다시 빌드가 없다).
#   SW/opt 가 없으면 복사, SYNC_REFRESH_OPT=1 이면 옛 SW/opt 를 attic 으로 옮기고 다시 복사 (--delete 안 함, 모드 안 가져옴).
#   있으면 출처와 트리 sha 를 비교만 한다 (SYNC_INFO opt_src 줄).
[ -d "$OPT_SRC" ] || { echo "[sync] opt 출처 없음: $OPT_SRC"; exit 2; }
[ "$SYNC_REFRESH_OPT" = 1 ] && _retire opt "$SW/opt"
if [ ! -d "$SW/opt" ]; then
  if [ "$MODE" = sync ]; then rsync -rlt --no-perms --no-owner --no-group "$OPT_SRC/" "$SW/opt/"; echo "  priv:opt: 복사 ($OPT_SRC)"
  else echo "  priv:opt: 복사할 것 (dry) ($OPT_SRC)"; fi
fi
GA1=$(_git_info "$AM_SRC"); GS1=$(_git_info "$SR_SRC")
[ "$MODE" = --dry ] && exit 0

STALE=0
[ "$GA0" = "$GA1" ] && [ "$GS0" = "$GS1" ] || { STALE=1; echo "[sync] 경고: sync 도중 출처가 바뀌었다 — 다시 sync 할 것"; }
{
  echo "# SYNC_INFO — sync_src.sh $(date '+%F %T %z'), 시작 $T0, $(id -un) uid $(id -u) @ $(hostname)"
  echo "# 판 전에 'sync_src.sh --verify' (스냅샷 그대로인가), '--fresh' (출처가 그 뒤 바뀌었나)"
  echo "sync_script sha256=$(_file_sha "$0") path=$HERE/sync_src.sh"
  echo "stale_during_sync=$STALE"
  if [ "$SYNC_SKIP_AM" = 1 ]; then
    # amhs 스냅샷은 예전 sync 의 것 → 예전 줄을 그대로 (--fresh 가 그 뒤 amhs 가 바뀌었는지 본다)
    echo "amhs_snapshot=kept (SYNC_SKIP_AM=1) from=$(sed -n '1s/^# SYNC_INFO — sync_src.sh //p' "$SW/src/SYNC_INFO" | cut -d, -f1)"
    grep -E '^(source amhs |ignored amhs/|amhs_dirty_list_sha256=|amhs_dirty )' "$SW/src/SYNC_INFO"
  else
    echo "source amhs $GA1 path=$AM_SRC"
    for f in "${AM_IGNORED[@]}"; do echo "ignored amhs/$f sha256=$(_file_sha "$AM_SRC/$f")"; done
    echo "amhs_dirty_list_sha256=$(git -C "$AM_SRC" --no-optional-locks status --porcelain --untracked-files=all | sha256sum | cut -c1-64)"
    git -C "$AM_SRC" --no-optional-locks status --porcelain --untracked-files=all | sed 's/^/amhs_dirty /'
  fi
  echo "source amr-gz-sim-example $GS1 path=$SR_SRC"
  git -C "$SR_SRC" --no-optional-locks status --porcelain --untracked-files=all | sed 's/^/sim_dirty /'
  _os=$(_tree_sha "$OPT_SRC"); _ow=$(_tree_sha "$SW/opt")
  echo "priv=$SIM_PRIV_DIR sim_cad_dir=$SIM_CAD_DIR refresh_opt=$SYNC_REFRESH_OPT"
  echo "opt_src path=$OPT_SRC tree_sha256=${_os%% *} files=${_os##* } sw_opt=$([ "${_os%% *}" = "${_ow%% *}" ] && echo same || echo DIFF)"
  for r in "${RETIRED[@]}"; do echo "$r"; done
  set -- "amhs|$SW/src/amhs" "amr-gz-sim-example|$SW/src/amr-gz-sim-example"
  while IFS='|' read -r name from src dst _excl; do
    echo "part $name from=$from src=${src%/} dst=${dst%/}"
    set -- "$@" "$name|${dst%/}"
  done <<< "$PARTS"
  _ov=$(_tree_sha "$OVL_SRC"); echo "sr_overlay src=$OVL_SRC tree_sha256=${_ov%% *} files=${_ov##* }"   # [12-07] 스냅샷 amr-gz-sim-example 에 포함됨
  set -- "$@" "opt|$SW/opt"
  for pair in "$@"; do
    n=${pair%%|*}; p=${pair#*|}; r=$(_tree_sha "$p")
    echo "snapshot $n tree_sha256=${r%% *} files=${r##* } path=$p"
  done
} > "$SW/src/SYNC_INFO.tmp"
mv -f "$SW/src/SYNC_INFO.tmp" "$SW/src/SYNC_INFO"
echo "[sync] 끝 → $SW/src/SYNC_INFO"
grep -E '^(source|part|snapshot|stale|amhs_snapshot)' "$SW/src/SYNC_INFO" | sed 's/^/  /'
exit $STALE
