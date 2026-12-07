#!/bin/bash
# [S9 항목 4] controller_server 가 실제로 올린 .so 기록 (/proc/<pid>/maps). 읽기만 — 프로세스를 띄우거나 죽이지 않는다. pgrep -f 안 씀.
#   sim   (컨테이너 isaac-sim, 판 도중): bash maps_probe.sh <판 폴더> <출력 파일>
#         environ 에 ISF_RUN=<판 폴더> 가 있는 PID 만 (다른 판·사용자 프로세스는 안 본다). 출력이 판 폴더 안이면 rc 2.
#   field (현장 PC, 스택이 도는 중, 사용자 손): bash maps_probe.sh --field [출력 파일]   (기본 ~/f38_<host>_<yymmdd_HHMM>.txt)
#         판 표식 없이 comm 으로만 고른다. 이 파일 하나만 현장 PC 에 복사하면 된다 (bash·coreutils·awk 만 쓴다).
# 대상 comm (커널이 15 자에서 자른다): controller_serv (비조합 controller_server — sim), component_conta (조합 component_container_isolated —
#   현장 bringup_launch.py 기본 use_composition True). 바꾸려면 MAPS_COMM="a b". 현장 F38 의 옛 명령 (pgrep -x controller_server) 은
#   comm 이 15 자라 늘 빈손이다 (S9_DESIGN.md 4.3절).
# 출력 (한 파일, SR isaac/measure/compare/maps_diff.py 가 읽는다):
#   # maps_probe <sim|field> <시각> host=<이름> ROS_DISTRO=<값>
#   pkg <nav2_controller|amr_controller> <prefix|none>     (이 셸의 AMENT_PREFIX_PATH 에서; ros2 CLI 안 씀)
#   deb <dpkg -l 의 ros-*-nav2-controller 줄> | deb none
#   == pid <pid> comm <comm> exe <realpath>
#   cmdline <앞 400 자>      node <__node:= 값 | ->
#   penv ROS_DISTRO=<값>      ppkg <nav2_controller|amr_controller> <prefix|none>   (그 프로세스 environ 의 AMENT_PREFIX_PATH 로)
#   env LD_PRELOAD=<값|unset>      env LD_LIBRARY_PATH n=<항목 수> sha=<16>
#   so <maps 경로> <realpath> <sha256 앞 16>      (maps 의 .so 전부, 이름순)
#   end pid <pid> so=<개수>
#   # 끝 pids=<개수>
# rc: 0 = PID 하나 이상, 1 = PID 0 (기록은 남김), 2 = 인자·경로 오류.
set -u
export LC_ALL=C
MODE=sim
if [ "${1:-}" = --field ]; then
  MODE=field; OUT=${2:-$HOME/f38_$(hostname)_$(date +%y%m%d_%H%M).txt}; RUN=
else
  RUN=${1:?판 폴더 (또는 --field)}; OUT=${2:?출력 파일}
  [ -d "$RUN" ] || { echo "판 폴더 없음: $RUN"; exit 2; }
  RUN=$(cd "$RUN" && pwd)
  case "$(realpath -m "$OUT")" in "$RUN"|"$RUN"/*) echo "출력이 판 폴더 안: $OUT"; exit 2;; esac
fi
[ -e "$OUT" ] && { echo "이미 있다: $OUT"; exit 2; }
mkdir -p "$(dirname "$OUT")" || exit 2
COMMS=${MAPS_COMM:-controller_serv component_conta}
_sha () { sha256sum < "$1" 2>/dev/null | cut -c1-16; }
_prefix () {   # _prefix <이름> [AMENT_PREFIX_PATH 값] — 패키지 prefix (ros2 pkg prefix 와 같은 규칙: share/ament_index/resource_index/packages/<이름>)
  local p IFS=:
  for p in ${2-${AMENT_PREFIX_PATH:-}}; do [ -e "$p/share/ament_index/resource_index/packages/$1" ] && { echo "$p"; return; }; done
  echo none
}
n=0
{
  echo "# maps_probe $MODE $(date '+%F %T %z') host=$(hostname) ROS_DISTRO=${ROS_DISTRO:-unset}${RUN:+ run=$RUN}"
  for k in nav2_controller amr_controller; do echo "pkg $k $(_prefix $k)"; done
  if command -v dpkg > /dev/null 2>&1; then
    d=$(dpkg -l 2>/dev/null | awk '$1 ~ /^ii/ && $2 ~ /^ros-[a-z]+-nav2-(controller|core|bringup)$/ {print $2, $3}')
    if [ -n "$d" ]; then sed 's/^/deb /' <<< "$d"; else echo "deb none"; fi
  else
    echo "deb no-dpkg"
  fi
  for pd in /proc/[0-9]*; do
    p=${pd#/proc/}
    c=$(cat "$pd/comm" 2>/dev/null) || continue
    case " $COMMS " in *" $c "*) ;; *) continue;; esac
    if [ "$MODE" = sim ]; then
      tr '\0' '\n' < "$pd/environ" 2>/dev/null | grep -qxF "ISF_RUN=$RUN" || continue
    fi
    maps=$(awk '$6 ~ /\.so([.0-9]*)?$/ {print $6}' "$pd/maps" 2>/dev/null | sort -u) || continue
    n=$((n + 1))
    echo "== pid $p comm $c exe $(readlink -f "$pd/exe" 2>/dev/null || echo '?')"
    cl=$(tr '\0' ' ' < "$pd/cmdline" 2>/dev/null)
    echo "cmdline ${cl:0:400}"
    nd=$(tr '\0' '\n' < "$pd/cmdline" 2>/dev/null | sed -n 's/^__node:=//p' | head -1)
    echo "node ${nd:--}"
    ev=$(tr '\0' '\n' < "$pd/environ" 2>/dev/null)
    lp=$(sed -n 's/^LD_PRELOAD=//p' <<< "$ev")
    if grep -q '^LD_PRELOAD=' <<< "$ev"; then echo "env LD_PRELOAD=$lp"; else echo "env LD_PRELOAD=unset"; fi
    # 그 프로세스의 환경으로 본 패키지 prefix·ROS_DISTRO (머리의 pkg 줄은 이 셸의 환경 — 셸이 ROS env 를 source 하지 않았으면 none)
    echo "penv ROS_DISTRO=$(sed -n 's/^ROS_DISTRO=//p' <<< "$ev")"
    ap=$(sed -n 's/^AMENT_PREFIX_PATH=//p' <<< "$ev")
    for kk in nav2_controller amr_controller; do echo "ppkg $kk $(_prefix $kk "$ap")"; done
    ll=$(sed -n 's/^LD_LIBRARY_PATH=//p' <<< "$ev")
    echo "env LD_LIBRARY_PATH n=$(tr ':' '\n' <<< "$ll" | grep -c .) sha=$(printf '%s' "$ll" | sha256sum | cut -c1-16)"
    k=0
    while read -r f; do
      [ -n "$f" ] || continue
      r=$(readlink -f "$f" 2>/dev/null || echo "$f")
      echo "so $f $r $(_sha "$r")"
      k=$((k + 1))
    done <<< "$maps"
    echo "end pid $p so=$k"
  done
  echo "# 끝 pids=$n"
} > "$OUT"
n=$(sed -n 's/^# 끝 pids=//p' "$OUT")
echo "maps_probe $MODE pids=$n → $OUT"
[ "${n:-0}" -gt 0 ]
