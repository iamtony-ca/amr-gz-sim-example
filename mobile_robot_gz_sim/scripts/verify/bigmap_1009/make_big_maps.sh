#!/bin/bash
# [10-30 이식] 큰 지도 시험 (BIGMAP_RESULT_1009.md, plans/op_big_s*·op_bt1_s3*·op_ghost_s*·op_aw1_s3) 용 지도를 만든다.
#   지도는 200 MB (s3) 라 git 에 넣지 않는다 — 새 PC 에서 한 번 돌리면 된다. 결과 폴더 = ${SIM_MAPS_BIG:-<워크스페이스 부모>/sim_maps_big}
#   (plans 의 @MAPS_BIG@ 가 이 폴더로 치환된다). 만든 뒤 big_maps.md5 로 이 PC (10-09) 에서 쓴 지도와 같은지 확인한다.
#   bash make_big_maps.sh            # 없는 것만 만든다
#   bash make_big_maps.sh --force    # 다시 만든다
#   s1 = 원본 넓이 (382x243 @0.05 → 0.03), s2 = 300x150 m, s3 = 600x300 m (2 억 셀). 메모리 약 1 GB, 1–2 분.
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/../harness/multi/paths.sh"
MAPS="$SIM_PKG/maps"
OUT=$SIM_MAPS_BIG
mkdir -p "$OUT"
FORCE=0; [ "$1" = "--force" ] && FORCE=1
gen () {   # $1 = 원본 이름 (net_grid34 | net_grid34_keepout), $2 = 접미 (s1|s2|s3), 나머지 = make_big_map.py 인자
  local src=$1 sfx=$2; shift 2
  if [ $FORCE = 0 ] && [ -f "$OUT/${src}_${sfx}.yaml" ] && [ -f "$OUT/${src}_${sfx}.pgm" ]; then echo "있음: ${src}_${sfx}"; return; fi
  echo "만듦: ${src}_${sfx} $*"
  python3 "$HERE/make_big_map.py" "$MAPS/$src.yaml" "$OUT/${src}_${sfx}" --res 0.03 "$@"
}
for src in net_grid34 net_grid34_keepout; do
  gen $src s1
  gen $src s2 --size-m 300 150
  gen $src s3 --size-m 600 300
done
echo "== md5 확인 ($HERE/big_maps.md5)"
( cd "$OUT" && md5sum -c "$HERE/big_maps.md5" )
echo "완료: $OUT"
