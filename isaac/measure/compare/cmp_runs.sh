#!/bin/bash
# [정리 11-18] 판 비교 묶음 (컨테이너 isaac-sim — 판 파일이 0600 일 수 있다): code_md5 허용 (git) + compare_runs.py (구조·동작) + extra_metrics.py (cg620·sim RTF).
#   옛 IFW measure/layout/{s5/cmp_s5,s5h/cmp_s5h,s5g/cmp_s5g,dev30b/cmp_dev30b}.sh 의 일반판 (출력 폴더만 달랐다).
#
#   bash cmp_runs.sh <단계> <이름> <A 판> <B 판> <허용 파일|-> [code_md5 인자...] [-- compare_runs 인자...]
#     예: docker exec -u isaac-sim isaac-sim-620 bash /isaac-sim/volume/work/sim_ws/measure/compare/cmp_runs.sh \
#           cons n1_cons runs/isf_scale_n1_s5g_cad_a_amcl/n1 runs/isf_scale_n1_cons_cad_a_amcl/n1 -
#   A·B   = SW/results 아래 상대경로 (runs/<이름>/n1, gz_runs/...) 또는 절대경로
#   허용  = 파일 경로, allow/ 안 이름 (gz_partition.txt, s5_isaac_vs_pre_s5.txt), 또는 - (단계 허용 없음; code_md5 는 늘 git 에서)
#   출력  = ${SIM_MEASURE_OUT:-SW/results/measure}/<단계>/cmp/<이름>.{txt,json}, _code.txt, _code_allow.txt, _extra.{txt,json}
#   CMP_PATH_PREFIX="P1 P2"  compare_runs --path-prefix 를 더 (기본 SW 하나. 옛 판이 다른 작업 공간 경로를 품으면 그 경로)
#   rc: 셋 중 하나라도 0 이 아니면 1 (각 rc 는 <이름>.txt 끝 줄)
set -u
[ $# -ge 5 ] || { sed -n '2,13p' "$0"; exit 2; }
ST=$1; R=$2; A=$3; B=$4; AL=$5; shift 5
CM=(); while [ $# -gt 0 ] && [ "$1" != "--" ]; do CM+=("$1"); shift; done; [ "${1:-}" = "--" ] && shift
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
W=${SIM_WORK:-$(python3 -I -c 'import sys; sys.path.insert(0, sys.argv[1]); import measure_paths as m; print(m.work())' "$HERE")} || exit 2
SW=${SIM_SW:-$W/sim_ws}
O=${SIM_MEASURE_OUT:-$SW/results/measure}/$ST/cmp
case "$ST$R" in */*|*..*) echo "[cmp_runs] 단계·이름에 / 를 쓰지 않는다: $ST $R"; exit 2;; esac
mkdir -p "$O" || exit 2
case $A in /*) ;; *) A=$SW/results/$A;; esac
case $B in /*) ;; *) B=$SW/results/$B;; esac
for x in "$A" "$B"; do [ -f "$x/RUN_INFO" ] || { echo "[cmp_runs] RUN_INFO 없음: $x"; exit 2; }; done
ALW=()
case $AL in
  -) ;;
  */*) ALW=(--allow-file "$AL");;
  *) [ -f "$HERE/allow/$AL" ] && ALW=(--allow-file "$HERE/allow/$AL") || ALW=(--allow-file "$AL");;
esac
[ ${#ALW[@]} -eq 0 ] || [ -f "${ALW[1]}" ] || { echo "[cmp_runs] 허용 파일 없음: ${ALW[1]}"; exit 2; }
PP=(--path-prefix "$SW"); for p in ${CMP_PATH_PREFIX:-}; do PP+=(--path-prefix "$p"); done
python3 -I "$HERE/code_md5_allow_s5.py" "$A" "$B" --out "$O/${R}_code_allow.txt" "${CM[@]}" > "$O/${R}_code.txt" 2>&1; rc1=$?
python3 -I "$HERE/compare_runs.py" "$A" "$B" "${PP[@]}" --allow-file "$O/${R}_code_allow.txt" "${ALW[@]}" \
  --json "$O/${R}.json" "$@" > "$O/${R}.txt" 2>&1; rc2=$?
python3 -I "$HERE/extra_metrics.py" "$A" "$B" --json "$O/${R}_extra.json" > "$O/${R}_extra.txt" 2>&1; rc3=$?
echo "$R code_md5 rc=$rc1 compare_runs rc=$rc2 extra rc=$rc3" | tee -a "$O/${R}.txt"
[ $rc1 = 0 ] && [ $rc2 = 0 ] && [ $rc3 = 0 ]
