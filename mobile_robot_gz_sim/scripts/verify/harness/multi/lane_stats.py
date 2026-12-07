#!/usr/bin/env python3
"""통로 안 차선 실주행 통계: poses.log 에서 통로(x0..x1, y 범위) 안 표본을 북/남 차선으로 나눠 y 평균·최소·최대·표준편차.
  python3 lane_stats.py <폴더> [--x0 -9.3 --x1 -5.7 --ylo 0.9 --yhi 3.1 --mid 2.0] [--since HH:MM:SS]
"""
import argparse, os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)
ap = argparse.ArgumentParser(); ap.add_argument('folder'); ap.add_argument('--x0', type=float, default=-9.3); ap.add_argument('--x1', type=float, default=-5.7)
ap.add_argument('--ylo', type=float, default=0.9); ap.add_argument('--yhi', type=float, default=3.1); ap.add_argument('--mid', type=float, default=2.0); ap.add_argument('--since', default='00:00:00')
a = ap.parse_args(); lanes = {'북차선(목표 2.5)': [], '남차선(목표 1.5)': []}; per = {}
# [11-05] 예전: HH:MM:SS 문자열 비교 — 자정 뒤 표본이 빠졌다. --since 에 맞춰 편 초로 비교 (기본 00:00:00 = 거르지 않음)
# [11-05 fix] 기준은 --since 가 아니라 판 기준 (C.since_window)
t_ref, t_since = C.since_window(a.folder, a.since)
for line in open(f'{a.folder}/poses.log'):
    p = line.split()
    if len(p) < 4 or (t_since is not None and C.sod_at(p[0], t_ref) < t_since): continue
    x, y = float(p[2]), float(p[3])
    if a.x0 <= x <= a.x1 and a.ylo <= y <= a.yhi:
        k = '북차선(목표 2.5)' if y > a.mid else '남차선(목표 1.5)'
        lanes[k].append(y); per.setdefault((p[1], k), []).append(y)
for k, L in lanes.items():
    if L: print(f'{k}: 평균 {statistics.mean(L):.2f}  표준편차 {statistics.pstdev(L):.2f}  최소 {min(L):.2f}  최대 {max(L):.2f}  (n={len(L)})')
for (r, k), L in sorted(per.items()):
    print(f'   {r} {k}: 평균 {statistics.mean(L):.2f} (n={len(L)})')
