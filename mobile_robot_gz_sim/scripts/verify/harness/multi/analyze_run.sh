#!/bin/bash
# [10-01] 판 하나 표준 분석 묶음 → <판>/analysis.txt
#   bash analyze_run.sh <판 폴더> [이름표]
# [11-05 롱런] 10 h 판을 위해 바꾼 것 (40 분 판의 결과는 그대로):
#   - ab_summary 를 두 번 찍는다: '## ab_summary' = 예전과 같은 첫 40 분 창 (pf_gate 가 이 절을 읽는다),
#     '## ab_summary_all' = 전 구간 (--minutes 0). 40 분 판은 두 줄이 거의 같다.
#   - op_check 의 timeout 600 s 는 판 길이에 맞춰 늘린다: 판이 60 분 이하면 600 s 그대로, 넘으면 시간당 900 s.
#     ANALYZE_TIMEOUT=<초> 로 덮어쓴다 (0 = 제한 없음). 판 길이 = poses.log 첫 줄 ~ 마지막 줄 시각 (자정 넘김 처리).
#     [11-05 fix] 예전 (같은 날 첫 구현) 은 START·poses.log 의 파일 수정 시각을 써서, 수정 시각을 안 지키는 복사 (scp, cp 만, rsync -t 없이)
#     에서는 길이가 0 이 되어 10 h 판이 600 s 로 끊기고 longrun 절이 빠졌다. 시각줄을 못 읽을 때만 수정 시각으로 돌아간다.
#   - 판이 60 분을 넘으면 '## longrun' 절 (longrun_report.py: 시간대별 완주·노드 사망·RSS 추이) 을 붙인다.
R=${1%/}; L=${2:-$(basename "$R")}; H=$(cd "$(dirname "$0")" && pwd)
# [11-05 이식] 판을 돌린 TZ 와 이 셸의 TZ 가 다르면 (RUN_INFO run_utc_offset, 11-05 이후 판) 그 TZ 로 분석한다. 끄려면 RUN_TZ_KEEP=1.
_run_tz=$([ -f "$H/run_tz.py" ] && python3 -B "$H/run_tz.py" "$R"); [ -n "$_run_tz" ] && export TZ="$_run_tz"
_span_min=$(python3 -B - "$H" "$R" 2>/dev/null <<'PYEOF'
import os, re, sys
sys.path.insert(0, sys.argv[1]); import ab_compare as C
d = sys.argv[2]; t0 = None
try:
    with open(os.path.join(d, 'poses.log'), errors='replace') as f:
        for ln in f:
            m = re.match(r'\s*(\d\d:\d\d:\d\d(?:\.\d+)?)\s', ln)
            if m:
                t0 = C.sod(m.group(1)); break
except OSError:
    pass
t1 = C.run_t1(d, t0) if t0 is not None else None
print(int((t1 - t0) // 60) if t1 is not None else '')
PYEOF
)
if ! [[ "$_span_min" =~ ^[0-9]+$ ]]; then
  _span_min=0
  if [ -f "$R/START" ] && [ -f "$R/poses.log" ]; then
    _span_min=$(( ( $(stat -c %Y "$R/poses.log") - $(stat -c %Y "$R/START") ) / 60 ))
  fi
fi
if [ -n "$ANALYZE_TIMEOUT" ]; then _to=$ANALYZE_TIMEOUT
elif [ "$_span_min" -gt 60 ]; then _to=$(( 900 * ( (_span_min + 59) / 60 ) ))
else _to=600; fi
_tocmd=(timeout "$_to"); [ "$_to" = "0" ] && _tocmd=()
{
  echo "# $L  ($(date '+%F %T'))"
  echo "## op_check";      "${_tocmd[@]}" python3 "$H/op_check.py" "$R" 2>&1 | tail -12
  echo "## ab_summary (첫 40 분 창 — 예전과 같은 값)"; python3 "$H/ab_summary.py" --label "$L" "$R" 2>&1 | tail -6
  echo "## ab_summary_all (전 구간 --minutes 0, 판 길이 약 ${_span_min} 분)"; python3 "$H/ab_summary.py" --minutes 0 --label "$L" "$R" 2>&1 | tail -6
  echo "## tangle_rate";   python3 "$H/tangle_rate.py" --label "$L" "$R" 2>&1 | tail -6
  echo "## longest_still"; python3 "$H/longest_still.py" "$R" 2>&1 | tail -12
  echo "## mindist";       python3 "$H/mindist.py" "$R" 2>&1 | tail -6
  echo "## bt_in_pause";   python3 "$H/bt_in_pause.py" "$R" 2>&1 | tail -4
  echo "## d1011_report";  python3 "$H/d1011_report.py" "$R" 2>&1
  echo "## run_integrity (10-02: 제자리 가짜 완주 · 대기 중 새 move 뒤 pause 잃음)"; python3 "$H/run_integrity.py" "$R" 2>&1 | tail -3
  echo "## relay"
  echo "허가 없이 진입: $(grep -c '허가 없이 진입 (현장' "$R/relay.log")"
  echo "대기 중 새 move: $(grep -c '대기 중 새 move' "$R/relay.log")"
  echo "[FAIL: $(grep -c '\[FAIL' "$R/relay.log")"
  if [ "$_span_min" -gt 60 ]; then
    echo "## longrun (11-05: 시간대별 완주·노드 사망·RSS 추이 — 60 분 넘는 판만)"; python3 "$H/longrun_report.py" "$R" 2>&1
  fi
} > "$R/analysis.txt" 2>&1
cat "$R/analysis.txt"
