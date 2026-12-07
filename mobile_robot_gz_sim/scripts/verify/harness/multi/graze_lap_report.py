#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 op_l2_D] 걸친 상자 반복판의 바퀴별 표 — 최대 replan 재시도, HIT 수, 상자 옆 통과 y, 상자 근처 머문 시간,
OP 불허 기동, Path clear, BT maneuver 완료. 자세한 배경은 verify/OP_L2D_REPLAN_ANALYSIS_0928.md.

    python3 graze_lap_report.py <판 폴더> [--robot r1] [--box -10.5 3.25 0.3]

바퀴 경계는 fleet_decision 의 `[retry reset]`(goal 종료·새 명령) 이다.
"""
import argparse
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

ANSI = re.compile(r'\x1b\[[0-9;]*m')
TS = re.compile(r'(?:INFO|WARN|ERROR) [0-9-]+ ([0-9:.]+)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--robot', default='r1')
    ap.add_argument('--box', nargs=3, type=float, default=[-10.5, 3.25, 0.3], metavar=('X', 'Y', 'SIZE'))
    a = ap.parse_args()
    bx, by, bs = a.box
    half = bs / 2

    ev = []
    for line in open(f'{a.run_dir}/{a.robot}.log', errors='replace'):
        line = ANSI.sub('', line)
        m = TS.search(line)
        if not m:
            continue
        t = m.group(1)
        if 'retry reset' in line:
            ev.append((t, 'RESET', None))
        elif (mm := re.search(r'replan 시도 (\d+)/(\d+)', line)):
            ev.append((t, 'TRY', int(mm.group(1))))
        elif 'StaticCollision] HIT' in line:
            ev.append((t, 'HIT', None))
        elif 'Path clear for 2.0s' in line:
            ev.append((t, 'CLEAR', None))
        elif 'Maneuver completed successfully' in line:
            ev.append((t, 'MAN_OK', None))
        elif '[OP] fleet 기동 불허' in line or '[OP] 기동 조건은 됐지만 불허' in line:
            mm = re.search(r'불허 — (\S+)', line)
            ev.append((t, 'DENY', mm.group(1) if mm else '?'))
        elif '자력 우회 불가' in line:
            ev.append((t, 'REPORT', None))

    laps, cur = [], None
    for t, k, v in ev:
        if cur is None:
            cur = dict(t0=t, t1=None, max=0, hit=0, clear=0, man=0, deny=[], report=0)
        if k == 'RESET':
            cur['t1'] = t
            laps.append(cur)
            cur = None
            continue
        if k == 'TRY':
            cur['max'] = max(cur['max'], v)
        elif k == 'HIT':
            cur['hit'] += 1
        elif k == 'CLEAR':
            cur['clear'] += 1
        elif k == 'MAN_OK':
            cur['man'] += 1
        elif k == 'DENY':
            cur['deny'].append(f'{t} {v}')
        elif k == 'REPORT':
            cur['report'] += 1
    if cur is not None:
        cur['t1'] = '(판 종료)'
        laps.append(cur)

    # 참값 자세: 상자 옆(상자 x 구간)을 지날 때 y, 상자 중심 1.2 m 안에 머문 시간
    poses = []
    for line in open(f'{a.run_dir}/poses.log'):
        p = line.split()
        if len(p) >= 4 and p[1] == a.robot:
            poses.append((p[0], float(p[2]), float(p[3])))
    # [11-05] 예전: HH:MM:SS 문자열 비교 — 자정을 넘긴 판에서 바퀴 구간이 틀렸다. 판 기준에 맞춰 편 초로 비교한다.
    T0 = C.run_t0(a.run_dir)
    k = lambda s: C.unwrap(C.sod(s), T0)
    poses = [(k(t), x, y) for t, x, y in poses]

    def near(t0, t1):
        ys, n = [], 0
        t0 = k(t0); t1 = k(t1) if t1 != '(판 종료)' else None
        for t, x, y in poses:
            if t < t0 or (t1 is not None and t > t1):
                continue
            if math.hypot(x - bx, y - by) < 1.2:
                n += 1
            if bx - half <= x <= bx + half and abs(y - by) < 1.0:
                ys.append(y)
        return ys, n * 0.5

    print('| 바퀴 | 구간 | 최대 재시도 | HIT | 상자 옆 y | 1.2 m 안 머문 s | Path clear | maneuver 완료 | 관제 보고 | 불허 기동 |')
    print('| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |')
    for i, c in enumerate(laps, 1):
        ys, stay = near(c['t0'], c['t1'])
        yrng = f'{min(ys):.3f}~{max(ys):.3f}' if ys else '-'
        print(f"| {i} | {c['t0'][:8]}~{str(c['t1'])[:8]} | {c['max']} | {c['hit']} | {yrng} | {stay:.1f} | "
              f"{c['clear']} | {c['man']} | {c['report']} | {'; '.join(c['deny']) or '-'} |")


if __name__ == '__main__':
    main()
