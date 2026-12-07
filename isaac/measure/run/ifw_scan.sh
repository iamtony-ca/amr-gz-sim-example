#!/bin/bash
# [정리 11-18] 옛 작업 공간 (기본 isaac_fleet_ws) 을 쓰는 프로세스 세기 (읽기만, 아무것도 죽이지 않는다).
#   bash ifw_scan.sh [이름표]        (호스트 tony. 컨테이너는 docker exec -u 0 로 본다)
#   /proc/<pid> 의 cmdline·environ·cwd·root·exe·fd/*·maps 에서 SCAN_PAT (기본 'isaac_fleet_ws', 끝에 .parked 가 붙어도 걸린다) 를 센다.
#   출력: 줄마다 "<쪽> pid <pid> <comm> <항목> <값 앞 160 자>", 끝 줄 "RESULT host=<수> ctr=<수> unreadable_host=<수>".
#   rc 0 = 둘 다 0, 1 = 하나라도 있음, 2 = 컨테이너 검사 실패.
#   호스트에서 tony 가 못 읽는 프로세스 (다른 uid) 는 unreadable 로만 센다. 걸린 사용자 프로세스는 PID·이름만 적고 손대지 않는다.
set -u
TAG=${1:-scan}
PAT=${SCAN_PAT:-isaac_fleet_ws}
CTR=${SIM_CONTAINER:-isaac-sim-620}
# shellcheck disable=SC2016
SCAN='pat=$1; side=$2; outer=${3:-0}; self=$$; n=0; u=0
for d in /proc/[0-9]*; do p=${d#/proc/}; [ "$p" = "$self" ] && continue; [ "$p" = "$PPID" ] && continue; [ "$p" = "$outer" ] && continue
  [ -r "$d/environ" ] || { u=$((u+1)); continue; }
  c=$(cat "$d/comm" 2>/dev/null)
  hit () { echo "$side pid $p $c $1 ${2:0:160}"; n=$((n+1)); }
  a=$(tr "\0" " " < "$d/cmdline" 2>/dev/null); case "$a" in *"$pat"*) hit cmdline "$a";; esac
  e=$(tr "\0" "\n" < "$d/environ" 2>/dev/null | grep -m1 -F "$pat") && hit environ "$e"
  for l in cwd root exe; do t=$(readlink "$d/$l" 2>/dev/null) && case "$t" in *"$pat"*) hit "$l" "$t";; esac; done
  for f in "$d"/fd/*; do t=$(readlink "$f" 2>/dev/null) && case "$t" in *"$pat"*) hit "fd/${f##*/}" "$t";; esac; done
  m=$(grep -m1 -F "$pat" "$d/maps" 2>/dev/null) && hit maps "$m"
done
echo "COUNT $side $n $u"'
H=$(bash -c "$SCAN" _ "$PAT" host $$ 2>/dev/null)   # 이 스크립트 자신 (SCAN_PAT env) 은 뺀다
C=$(docker exec -u 0 "$CTR" bash -c "$SCAN" _ "$PAT" ctr 2>/dev/null) || { echo "[ifw_scan] 컨테이너 검사 실패 ($CTR)"; echo "$H"; exit 2; }
grep -q '^COUNT ctr ' <<< "$C" || { echo "[ifw_scan] 컨테이너 출력 이상"; exit 2; }
printf '%s\n%s\n' "$H" "$C" | grep -v '^COUNT '
hn=$(sed -n 's/^COUNT host \([0-9]*\) .*/\1/p' <<< "$H"); hu=$(sed -n 's/^COUNT host [0-9]* \([0-9]*\)/\1/p' <<< "$H")
cn=$(sed -n 's/^COUNT ctr \([0-9]*\) .*/\1/p' <<< "$C")
echo "RESULT tag=$TAG pat=$PAT host=$hn ctr=$cn unreadable_host=$hu $(date '+%F %T')"
[ "$hn" = 0 ] && [ "$cn" = 0 ]
