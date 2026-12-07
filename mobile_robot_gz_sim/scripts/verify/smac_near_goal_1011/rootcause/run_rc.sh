#!/usr/bin/env bash
# 원인 고정 시험 전체: 4 lane(domain 92..95) 병렬 + host CPU 1분 평균 기록. run_in_background 로 한 번에 실행.
# 사용: run_rc.sh <out root>
set -u
RC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-$RC/runs}"; mkdir -p "$OUT"
V="base tol0.1 tol0.25 bins72 interp rs approach10k aeratio3.5 aelen3 costpen2.0 nsp1.2 r0.25 r0.2 r0.18 unknownF maxit3e6 dsheurF stock base_again"
VMM="base resfix tol0.25 bins72 interp rs aeratio3.5 aelen3 r0.18 r0.25 maxit3e6"
JOBS=()
for v in $V; do JOBS+=("r003:$v" "r005:$v"); done
for v in $VMM; do JOBS+=("r005mm:$v"); done
L0=(); L1=(); L2=(); L3=()
i=0
for j in "${JOBS[@]}"; do
  case $((i % 4)) in 0) L0+=("$j");; 1) L1+=("$j");; 2) L2+=("$j");; 3) L3+=("$j");; esac
  i=$((i + 1))
done
cpu_loop() {
  local a b ta tb idle k
  while true; do
    a=($(head -1 /proc/stat)); sleep 60; b=($(head -1 /proc/stat))
    ta=0; tb=0; for k in 1 2 3 4 5 6 7 8; do ta=$((ta + a[k])); tb=$((tb + b[k])); done
    idle=$(( (b[4] + b[5]) - (a[4] + a[5]) ))
    echo "$(date +%T) host_cpu_1min=$(( 100 * ( (tb - ta) - idle ) / (tb - ta) ))%" >> "$OUT/cpu.log"
  done
}
cpu_loop & CPU_PID=$!
echo "$(date +%T) start jobs=${#JOBS[@]}" | tee -a "$OUT/lanes.log"
"$RC/run_lane.sh" 92 "$OUT" "${L0[@]}" > "$OUT/lane92.log" 2>&1 & P0=$!
"$RC/run_lane.sh" 93 "$OUT" "${L1[@]}" > "$OUT/lane93.log" 2>&1 & P1=$!
"$RC/run_lane.sh" 94 "$OUT" "${L2[@]}" > "$OUT/lane94.log" 2>&1 & P2=$!
"$RC/run_lane.sh" 95 "$OUT" "${L3[@]}" > "$OUT/lane95.log" 2>&1 & P3=$!
wait $P0 $P1 $P2 $P3
kill $CPU_PID 2>/dev/null
echo "$(date +%T) all lanes done" | tee -a "$OUT/lanes.log"
