#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[11-05 롱런] 10 h 판 하나의 '끝까지 버텼나' 요약. analyze_run.sh 가 60 분 넘는 판에 '## longrun' 절로 붙인다.

    python3 longrun_report.py <판 폴더> [--bin-min 60] [--no-rss]

1. 시간대별 완주: relay.log '[rK] [OK]' 를 릴레이 기동부터 --bin-min 분 단위로 (자정 넘김은 ab_compare.unwrap).
   마지막 온전한 구간 / 온전한 구간 중앙값 비율이 0.7 미만이면 '!! 처리량 하락'.
2. 노드 사망: r<N>.log 의 launch '[ERROR] [<node>-<k>]: process has died [pid …, exit code C' 와 Python Traceback.
   파일 끝 300 줄 안의 신호 종료 (-2·-9·-15·130·143) 는 판 정리로 보고 뺀다 (pf_gate 와 같은 기준). respawn 여부도 적는다.
   'missed its desired rate' (제어 루프가 밀림) 수도 로봇별로 센다.
3. watch.log '!!' 경보 종류별 수.
4. proc_watch.csv 가 있으면 rss_trend.py 요약 (프로세스별 RSS 기울기).
판 폴더는 읽기만 한다.
"""
import argparse
import collections
import glob
import os
import re
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402
import rss_trend         # noqa: E402

DIED = re.compile(r'\[ERROR\] \[([A-Za-z0-9_]+)-(\d+)\]: process has died \[pid \d+, exit code (-?\d+)')
ANSI = re.compile(r'\x1b\[[0-9;]*m')
LOGT = re.compile(r'\d{4}-\d\d-\d\d (\d\d:\d\d:\d\d)')
SHUTDOWN_CODES = (-2, -9, -15, 130, 143)
TAIL = 300


def hourly(d, bin_min):
    t0 = C.run_t0(d)
    if t0 is None:
        return '릴레이 기동 시각 없음'
    bins = collections.defaultdict(collections.Counter)
    robots = set()
    for ln in open(os.path.join(d, 'relay.log'), errors='replace'):
        m = re.match(r'\[(\d\d:\d\d:\d\d)\] \[(r\d+)\] \[OK\]', ln)
        if not m:
            continue
        t = C.sod_at(m.group(1), t0)
        if t < t0:
            continue
        b = int((t - t0) // (bin_min * 60))
        bins[b][m.group(2)] += 1
        robots.add(m.group(2))
    if not bins:
        return '완주 없음'
    robots = sorted(robots, key=lambda r: int(r[1:]))
    last = max(bins)
    lines = [f'{"구간(분)":>11s} {"시작":>8s} ' + ' '.join(f'{r:>5s}' for r in robots) + f' {"합":>6s}']
    tot = []
    for b in range(last + 1):
        c = bins.get(b, collections.Counter())
        s = (t0 + b * bin_min * 60) % 86400
        lines.append(f'{b * bin_min:5d}~{(b + 1) * bin_min:<5d} {int(s // 3600):02d}:{int(s % 3600 // 60):02d}:{int(s % 60):02d} '
                     + ' '.join(f'{c[r]:5d}' for r in robots) + f' {sum(c.values()):6d}')
        tot.append(sum(c.values()))
    full = tot[:-1]                       # 마지막 구간은 판 종료로 잘린다
    if len(full) >= 2:
        med = statistics.median(full)
        ratio = full[-1] / med if med else 0.0
        zero = [i for i, v in enumerate(full) if v == 0]
        lines.append(f'온전한 구간 {len(full)}개: 중앙값 {med:.0f}, 마지막 {full[-1]}, 비율 {ratio:.2f}'
                     + ('  !! 처리량 하락 (< 0.7)' if ratio < 0.7 else '') + (f'  !! 완주 0 구간 {zero}' if zero else ''))
        per = {r: [bins.get(b, collections.Counter())[r] for b in range(last)] for r in robots}
        stop = [r for r, v in per.items() if len(v) >= 2 and v[-1] == 0 and sum(v) > 0]
        if stop:
            lines.append(f'!! 마지막 온전한 구간에 완주 0 인 로봇: {stop}')
    return '\n'.join(lines)


def deaths(d):
    """줄 단위로 흘려 읽는다 (10 h 판 r<N>.log 는 로봇당 수백 MB)."""
    out, tb, missed = [], collections.Counter(), collections.Counter()
    for f in sorted(glob.glob(os.path.join(d, 'r*.log'))):
        name = os.path.basename(f)
        if not re.fullmatch(r'r\d+\.log', name):
            continue
        last_t = '-'
        events = []                       # [i, key, code, 로그 시각, respawn]
        i = -1
        with open(f, errors='replace') as fh:
            for i, ln in enumerate(fh):
                if 'missed its desired rate' in ln:
                    missed[name[:-4]] += 1
                if 'Traceback (most recent call last)' in ln:
                    tb[name[:-4]] += 1
                if ']: process ' not in ln:
                    if ' 20' in ln:
                        m = LOGT.search(ln)
                        if m:
                            last_t = m.group(1)
                    continue
                ln = ANSI.sub('', ln)
                mm = re.search(r'\[([A-Za-z0-9_]+-\d+)\]: process started', ln)
                if mm:
                    for e in events:
                        if e[1] == mm.group(1) and not e[4]:   # [11-05 fix] 예전 '400줄 안' (≈10 s = respawn_delay) 제한 제거 — 파일 끝까지 본다 (pf_gate 와 같다)
                            e[4] = True
                    continue
                m = DIED.search(ln)
                if m:
                    events.append([i, f'{m.group(1)}-{m.group(2)}', int(m.group(3)), last_t, False])
        n = i + 1
        for i, key, code, t, respawn in events:
            if code in SHUTDOWN_CODES and i >= n - TAIL:
                continue                  # 판 정리 때의 신호 종료
            out.append(f'{name[:-4]} {t}(로그 시각) {key} exit {code}' + (' respawn 됨' if respawn else ' respawn 없음'))
    return out, tb, missed


def watch_counts(d):
    p = os.path.join(d, 'watch.log')
    if not os.path.exists(p):
        return '-'
    c = collections.Counter()
    for ln in open(p, errors='replace'):
        if '!!' not in ln:
            continue
        for k in ('충돌 의심', '전원', '개별 잼', '완주 없음', '노드 사망'):
            if k in ln:
                c[k] += 1
    return ', '.join(f'{k} {v}' for k, v in c.items()) or '0'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--bin-min', type=int, default=60)
    ap.add_argument('--no-rss', action='store_true')
    a = ap.parse_args()
    d = a.run_dir.rstrip('/')
    try:                                # [11-05 이식] 판을 돌린 TZ 로 맞춘다 (RUN_INFO run_utc_offset)
        import run_tz
        run_tz.apply(d)
    except ImportError:
        print('[run_tz] run_tz.py 없음 — TZ 를 맞추지 않는다', file=sys.stderr)
    print(f'-- 시간대별 완주 ({a.bin_min} 분 단위, 릴레이 기동 기준)')
    print(hourly(d, a.bin_min) if os.path.exists(os.path.join(d, 'relay.log')) else 'relay.log 없음')
    dd, tb, missed = deaths(d)
    print(f'-- 노드 사망 (process has died, 판 정리 제외) {len(dd)}건' + ('  !!' if dd else ''))
    for x in dd[:20]:
        print('   ' + x)
    print(f'-- Traceback 줄 (종료 순간 것 포함, 자세히는 pf_gate): {dict(tb) or 0}')
    print(f"-- 'missed its desired rate' (제어 루프 밀림): {dict(missed) or 0}")
    print(f'-- watch.log 경보: {watch_counts(d)}')
    pw = os.path.join(d, 'proc_watch.csv')
    if not a.no_rss:
        if os.path.exists(pw):
            rss_trend.analyze(pw, top=10)
        else:
            print('-- RSS 추이: proc_watch.csv 없음 (PROC_WATCH=1 로 돌린 판만)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
