#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-23] 403(경로 이탈 초과) 을 **이웃 탓인 것과 아닌 것**으로 가른다.

새 기준선(R1) 실측: 403 94건 중 다른 로봇이 1.5 m 안에 있던 것은 24 % 뿐이고,
32 %는 교차로 부근이었다. 즉 지금 남은 403 의 다수는 **복수대 간섭이 아니라 경로 기하**다.
정책 변경의 효과를 기하 잡음에 묻히지 않게 하려면 이 둘을 갈라서 세야 한다.

  python3 near_403.py <판폴더> [...]
"""
import bisect
import collections
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

VX = (-18.0, -13.0, -8.0, -3.0)      # grid34 세로 통로 중심
HY = (4.0, 0.0, -4.0)                # grid34 가로 통로 중심
NEAR_ROBOT_M = 1.5
NEAR_JUNC_M = 1.2


def load(run):
    # [11-05] 예전: 'HH:MM:SS' 문자열을 정렬·bisect — 자정을 넘긴 판에서 순서가 뒤집혔다. 판 기준에 맞춰 편 초를 키로 쓴다.
    t0 = C.run_t0(run)
    k = lambda s: C.unwrap(C.sod(s), t0)
    ev = collections.defaultdict(list)
    for i in range(1, 6):
        p = os.path.join(run, f'r{i}.log')
        if not os.path.exists(p):
            continue
        for line in open(p, errors='ignore'):
            if 'Validation Failure(Detour)' in line:
                m = re.search(r'(\d\d:\d\d:\d\d)\.', line)
                if m:
                    ev[f'r{i}'].append(k(m.group(1)))
    snap = collections.defaultdict(dict)
    p = os.path.join(run, 'poses.log')
    if os.path.exists(p):
        for line in open(p):
            f = line.split()
            if len(f) >= 5:
                snap[k(f[0][:8])].setdefault(f[1], (float(f[2]), float(f[3])))
    return ev, snap


def main(runs):
    print(f'{"판":18s} {"403":>5s} {"이웃탓":>7s} {"교차로":>7s} {"그외":>6s}')
    for run in runs:
        ev, snap = load(run)
        ts = sorted(snap)
        tot = near = junc = 0
        for r, tl in ev.items():
            for t in tl:
                k = bisect.bisect_left(ts, t)
                if k >= len(ts) or r not in snap[ts[k]]:
                    continue
                x, y = snap[ts[k]][r]
                tot += 1
                others = [math.dist((x, y), q) for o, q in snap[ts[k]].items() if o != r]
                if others and min(others) < NEAR_ROBOT_M:
                    near += 1
                elif (min(abs(x - c) for c in VX) < NEAR_JUNC_M
                      and min(abs(y - c) for c in HY) < NEAR_JUNC_M):
                    junc += 1
        name = os.path.basename(run.rstrip('/'))
        pct = (lambda v: f'{v:3d}({100 * v // max(1, tot):2d}%)')
        print(f'{name:18s} {tot:5d} {pct(near):>9s} {pct(junc):>9s} {pct(tot - near - junc):>8s}')


if __name__ == '__main__':
    main(sys.argv[1:] or ['.'])
