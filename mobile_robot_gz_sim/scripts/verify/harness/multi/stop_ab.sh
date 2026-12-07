#!/bin/bash
# run_ab.sh 가 띄운 것 전부 정리 (스택·릴레이·월드는 stop_multi.sh, 감시·기록기는 먼저 SIGTERM).
#   bash stop_ab.sh <판 폴더>
# [S5 c1 공통] Isaac 사본 방식: pid 파일의 프로세스가 이 판 표식 (ISF_RUN=<폴더>) 을 가질 때만 TERM (예전 gz: rec_r1..r4 고정, 표식 검사 없음)
[ -n "$ISF_RUN" ] && exec env -u ISF_RUN bash "$0" "$@"
D=$1
[ -d "$D" ] || { echo "폴더 없음: $D"; exit 2; }
D=$(cd "$D" && pwd)
H=$(cd "$(dirname "$0")" && pwd)
# 감시·기록기는 SIGTERM 으로 끝내야 요약을 남긴다 (longrun_watch 요약, sim_metrics_recorder flush, proc_watch 마무리)
for f in "$D"/watch.pid "$D"/rec_r*.pid "$D"/res_monitor.pid "$D"/pose_logger.pid "$D"/proc_watch.pid "$D"/gz_rtf.pid; do
  [ -f "$f" ] || continue
  p=$(cat "$f")
  tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -qxF "ISF_RUN=$D" && kill -TERM "$p" 2>/dev/null
done
sleep 2
bash "$H/stop_multi.sh" "$D"
