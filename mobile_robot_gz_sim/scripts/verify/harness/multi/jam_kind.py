#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-22] 잼을 **종류별로** 가른다. 사용자 지적: "1대만 잼이면 관제 reroute 로 풀릴 것 같고,
여러 대가 동시에 오래 잼이면 각자 reroute 를 받아도 안 풀릴 것 같다" — 이걸 데이터로 확인한다.

  python3 jam_kind.py <실행 폴더>... [--stall-sec 420]
각 로봇의 '무진전 구간'(0.3 m 안)을 뽑아, 겹치는 대수로 **단독 잼 / 동시 잼** 을 나눈다.
구간마다 (a) 그 사이 관제가 우회(DETOUR)를 줬는가 (b) 구간이 끝난 뒤 그 로봇이 다시 완주했는가 를 본다.
"""
import argparse, collections, math, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

_T0 = None   # [11-05] 판 기준 (하루 안의 초, C.run_t0). main 이 판마다 정한다


def sod(s):
    return C.unwrap(int(s[:2]) * 3600 + int(s[3:5]) * 60 + float(s[6:]), _T0)


def stalls(d, stall_sec, dist=0.3):
    by = collections.defaultdict(list)
    for line in open(os.path.join(d, 'poses.log'), errors='replace'):
        p = line.split()
        if len(p) >= 5:
            by[p[1]].append((sod(p[0]), float(p[2]), float(p[3])))
    out = []
    for r, a in by.items():
        a.sort()
        i = 0
        while i < len(a):
            j = i
            while j + 1 < len(a) and math.hypot(a[j + 1][1] - a[i][1], a[j + 1][2] - a[i][2]) <= dist:
                j += 1
            if a[j][0] - a[i][0] >= stall_sec:
                out.append((r, a[i][0], a[j][0], a[i][1], a[i][2]))
                i = j + 1
            else:
                i += 1
    return sorted(out, key=lambda x: x[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--stall-sec', type=float, default=420)
    a = ap.parse_args()
    tot = collections.Counter()
    for d in a.dirs:
        if not os.path.exists(os.path.join(d, 'relay.log')):
            continue
        global _T0
        _T0 = C.run_t0(d)
        txt = open(os.path.join(d, 'relay.log'), errors='replace').read()
        oks = collections.defaultdict(list); det = collections.defaultdict(list)
        for m in re.finditer(r'\[(\d\d:\d\d:\d\d)\] \[(r\d+)\] \[OK\]', txt):
            oks[m.group(2)].append(sod(m.group(1)))
        for m in re.finditer(r'\[(\d\d:\d\d:\d\d)\] \[(r\d+)\] \[DETOUR\]', txt):
            det[m.group(2)].append(sod(m.group(1)))
        st = stalls(d, a.stall_sec)
        print(f'\n== {os.path.basename(d)} : 무진전 {a.stall_sec:.0f}s 이상 구간 {len(st)}개')
        for r, t0, t1, x, y in st:
            overlap = [q for q in st if q[0] != r and q[1] < t1 and q[2] > t0]
            kind = '단독' if not overlap else f'동시({1 + len(overlap)}대)'
            d_in = [t for t in det[r] if t0 <= t <= t1 + 30]
            nxt = [t for t in oks[r] if t > t1]
            rec = f'{nxt[0] - t1:.0f}s 뒤 완주' if nxt else '끝까지 완주 없음'
            print(f'   {r} {t1 - t0:5.0f}s @({x:5.1f},{y:5.1f})  {kind:9s} 우회 {len(d_in)}회 → {rec}')
            tot[kind.split('(')[0]] += 1
            tot[kind.split('(')[0] + '_해소' if nxt else kind.split('(')[0] + '_미해소'] += 1
    print(f'\n합계: {dict(tot)}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
