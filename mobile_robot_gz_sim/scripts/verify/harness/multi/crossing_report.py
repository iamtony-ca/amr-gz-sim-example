#!/usr/bin/env python3
"""교행 통로 시나리오 집계: poses.log(gz 참값) 로 교행 횟수·최소 간격·차선 이탈을 센다.

  python3 crossing_report.py <폴더> [--x0 -9.5 --x1 -5.5 --y 2.0 --lane 0.475] [--since HH:MM:SS]
교행 = 두 로봇이 동시에 통로(x0..x1) 안에 있던 연속 구간. 각 교행마다 중심간 최소거리와
북/남 차선 로봇의 y 최대 이탈(차선 중심 기준, 중앙 쪽이 +)을 낸다.
"""
import argparse, bisect, math, collections, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

def sec(t):
    h, m, s = t.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder'); ap.add_argument('--x0', type=float, default=-9.5); ap.add_argument('--x1', type=float, default=-5.5)
    ap.add_argument('--y', type=float, default=2.0); ap.add_argument('--lane', type=float, default=0.475)
    ap.add_argument('--since', default='00:00:00'); ap.add_argument('--margin', type=float, default=0.3)
    a = ap.parse_args()
    # [11-05] 예전: HH:MM:SS 문자열 비교 — 자정 뒤 표본이 빠졌다. --since (없으면 판 기준) 에 맞춰 편 초로 비교한다.
    #   [11-05 fix] 기준은 --since 가 아니라 판 기준 (C.since_window).
    t_ref, t_since = C.since_window(a.folder, a.since)
    P = collections.defaultdict(list)
    for line in open(f'{a.folder}/poses.log'):
        p = line.split()
        if len(p) < 5: continue
        t = C.unwrap(sec(p[0]), t_ref)
        if t_since is not None and t < t_since: continue
        P[p[1]].append((t, float(p[2]), float(p[3]), p[0]))
    names = sorted(P)
    if len(names) != 2:
        print('로봇 2대 전용', names); return 1
    A, B = (P[n] for n in names)
    lo, hi = min(a.x0, a.x1) - a.margin, max(a.x0, a.x1) + a.margin
    inside = lambda q: lo <= q[1] <= hi
    tsB = [q[0] for q in B]
    # A 의 시각마다 B 를 선형보간 (2 Hz 샘플이 로봇마다 어긋나 있어 최근접 짝은 틀린다)
    both = []
    for q in A:
        i = bisect.bisect_left(tsB, q[0])
        if 0 < i < len(B) and B[i][0] - B[i - 1][0] < 2.0:
            b0, b1 = B[i - 1], B[i]
            w = (q[0] - b0[0]) / (b1[0] - b0[0])
            both.append((q, (q[0], b0[1] + w * (b1[1] - b0[1]), b0[2] + w * (b1[2] - b0[2]), q[3])))
    events, cur = [], []
    for qa, qb in both:
        if inside(qa) and inside(qb):
            cur.append((qa, qb))
        elif cur:
            events.append(cur); cur = []
    if cur: events.append(cur)
    print(f'교행(둘 다 통로 안) {len(events)}회   [{names[0]} / {names[1]}]  통로 x {lo:.1f}..{hi:.1f}')
    for k, ev in enumerate(events, 1):
        d, qa, qb = min((math.hypot(x[1] - y[1], x[2] - y[2]), x, y) for x, y in ev)
        # 각 로봇의 차선: 통로 안 첫 y 로 북/남 판정
        rows = []
        for name, pts in ((names[0], [x for x, _ in ev]), (names[1], [y for _, y in ev])):
            north = pts[0][2] > a.y
            center = a.y + a.lane if north else a.y - a.lane
            dev = max(((center - p[2]) if north else (p[2] - center)) for p in pts)   # 중앙 쪽 +
            rows.append(f'{name} {"북" if north else "남"}차선 중앙쪽 이탈 최대 {dev:+.2f} m')
        print(f'  #{k} {ev[0][0][3]}~{ev[-1][0][3]}  최소 중심거리 {d:.2f} m (몸체 간격 {d - C.body_w(a.folder):.2f} m) @ {qa[3]}  |  ' + ' ; '.join(rows))
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
