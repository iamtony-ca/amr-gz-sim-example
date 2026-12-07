#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[11-05 이식] 판을 돌린 셸의 시간대 (TZ) 로 분석을 맞춘다.

하네스 로그 (r<N>.log, poses.log, relay.log, res_monitor.log) 의 시각은 날짜 없는 HH:MM:SS 또는 날짜 있는 지역 시각이고,
r<N>.jsonl 은 epoch 다. 둘을 맞추는 분석 (pf_gate 의 정지·기동 거리, bt_in_pause, longrun_report …) 은
판을 돌린 곳과 다른 TZ 에서 돌리면 오류 없이 빈 값이 나온다 (11-05 확인: KST 에서 UTC 판 → 기동 13/32 → 0/32).

run_ab.sh 가 RUN_INFO 에 'run_tz=<약칭> run_utc_offset=+HHMM' 을 적는다 (11-05 이후 판).
이 셸의 UTC 차이가 그것과 다르면 TZ 를 POSIX 형식 (예: +0900 → 'UTC-09:00') 으로 바꾼다.
예전 판 (기록 없음) 이나 RUN_TZ_KEEP=1 이면 아무것도 하지 않는다.

    python3 run_tz.py <판 폴더>     → 바꿔야 하면 TZ 값을 한 줄 찍는다 (analyze_run.sh 가 export 한다), 아니면 빈 출력
    import run_tz; run_tz.apply(d)  → 이 프로세스 (와 그 자식) 의 TZ 를 바꾸고 stderr 에 한 줄 알린다
"""
import os
import re
import sys
import time

OFF = re.compile(r'\brun_utc_offset=([+-])(\d\d)(\d\d)\b')
NAME = re.compile(r'\brun_tz=(\S+)')


def wanted(run_dir):
    """바꿀 TZ 문자열 (POSIX) 과 설명. 바꿀 필요가 없으면 (None, '')."""
    if os.environ.get('RUN_TZ_KEEP') == '1':
        return None, ''
    try:
        with open(os.path.join(run_dir, 'RUN_INFO'), errors='replace') as f:
            txt = f.read()
    except OSError:
        return None, ''
    m = OFF.search(txt)
    if not m:
        return None, ''
    sign = 1 if m.group(1) == '+' else -1
    rec = sign * (int(m.group(2)) * 60 + int(m.group(3)))
    if time.localtime().tm_gmtoff // 60 == rec:
        return None, ''
    # POSIX TZ 는 부호가 반대: UTC+9 시간대 = 'UTC-09:00'
    posix = 'UTC0' if rec == 0 else f"UTC{'-' if sign > 0 else '+'}{m.group(2)}:{m.group(3)}"
    n = NAME.search(txt)
    return posix, f"판 TZ {n.group(1) if n else '?'} ({m.group(0).split('=')[1]}) ≠ 이 셸 {time.strftime('%Z%z')}"


def apply(run_dir):
    posix, why = wanted(run_dir)
    if posix:
        os.environ['TZ'] = posix
        time.tzset()
        print(f'[run_tz] {why} → TZ={posix} 로 분석 (끄려면 RUN_TZ_KEEP=1)', file=sys.stderr)
    return posix


if __name__ == '__main__':
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    p, w = wanted(sys.argv[1])
    if p:
        print(p)
        print(f'[run_tz] {w} → TZ={p} 로 분석 (끄려면 RUN_TZ_KEEP=1)', file=sys.stderr)
