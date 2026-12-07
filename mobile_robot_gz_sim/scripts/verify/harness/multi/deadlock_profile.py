#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-23] 판 하나의 **교착 프로파일**. 완주 수만으로는 안 보이는 것을 본다.

W1 에서 배운 것: 완주는 88 이었지만 18분부터 22분간 5대 전원이 정지했다. 즉 판정에는
"언제부터 아무도 안 움직였나" 와 "그때 무엇이 주행을 막았나" 가 같이 있어야 한다.

  python3 deadlock_profile.py <판폴더> [<판폴더> ...]
"""
import collections
import glob
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

STOP_EPS = 0.002          # 이보다 작은 이동은 정지로 본다
FLEET_STOP_MIN = 3        # 전원 정지로 볼 연속 분 수


def poses(run):
    prev, per = {}, collections.defaultdict(lambda: collections.Counter())
    total = collections.Counter()
    p = os.path.join(run, 'poses.log')
    if not os.path.exists(p):
        return None, None, None
    for line in open(p):
        f = line.split()
        if len(f) < 5:
            continue
        t, r, x, y = f[0][:5], f[1], float(f[2]), float(f[3])
        if r in prev:
            d = math.dist((x, y), prev[r])
            if d < 2.0:
                total[r] += d
            per[r][t] += 1 if d > STOP_EPS else 0
        prev[r] = (x, y)
    # [11-05] 예전: 'HH:MM' 문자열 정렬 — 자정을 넘긴 판은 자정 뒤 분이 앞으로 왔다. 판 기준에 맞춰 편 분 순서로 정렬한다.
    t0 = C.run_t0(run)
    mins = sorted({m for r in per for m in per[r]}, key=lambda m: C.unwrap(int(m[:2]) * 3600 + int(m[3:5]) * 60, t0))
    return per, total, mins


def count(run, pat):
    n = collections.Counter()
    for f in sorted(glob.glob(os.path.join(run, 'r?.log'))):
        r = os.path.basename(f)[:2]
        try:
            for line in open(f, errors='ignore'):
                if pat in line:
                    n[r] += 1
        except OSError:
            pass
    return n


def main(runs):
    for run in runs:
        per, total, mins = poses(run)
        name = os.path.basename(run.rstrip('/'))
        if per is None:
            print(f'== {name}: poses.log 없음'); continue
        d403 = count(run, 'Validation Failure(Detour)')
        d405 = count(run, 'Max 403 retries exceeded')
        dstat = count(run, 'StaticGridBased plugin failed')
        # [주의] 릴레이 전 기동 시간(아무도 아직 안 움직이는 앞부분) 을 전원정지로 세면 안 된다.
        # 첫 이동이 있은 분부터만 센다.
        first = next((m for m in mins if any(per[r][m] > 0 for r in per)), None)
        live = mins[mins.index(first):] if first is not None else mins   # [11-05] 문자열 비교 대신 정렬 순서
        onset, run_start = None, None
        for m in live:
            if all(per[r][m] == 0 for r in per):
                if run_start is None:
                    run_start = m
                if onset is None and live.index(m) - live.index(run_start) + 1 >= FLEET_STOP_MIN:
                    onset = run_start
            else:
                run_start = None
        dead = sum(1 for m in live if all(per[r][m] == 0 for r in per))
        mins = live
        print(f'== {name}  {mins[0]}~{mins[-1]}  전원정지 {dead}/{len(mins)} 분'
              + (f'  최초 {onset}' if onset else '  (전원정지 구간 없음)'))
        for r in sorted(per):
            last = next((m for m in reversed(mins) if per[r][m] > 0), '-')   # [11-05] 문자열 max 대신 정렬 순서 (자정 넘김)
            print(f'   {r} 이동 {total[r]:6.0f} m  마지막이동 {last}  '
                  f'403 {d403[r]:4d}  405 {d405[r]:4d}  static실패 {dstat[r]:4d}')


if __name__ == '__main__':
    main(sys.argv[1:] or ['.'])
