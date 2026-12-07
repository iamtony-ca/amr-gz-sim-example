#!/usr/bin/env python3
"""[isaac_fleet_ws validate] 다른 로봇 앞에서 멈춘 사건 (정지 거리) 을 참값 자세로 센다 (호스트, numpy).
  python3 approach_stops.py <판 폴더> [--json out.json]
자세: scanrec_r*_pose.npy (30 Hz) 가 있으면 그것, 없으면 poses_isaac.jsonl (2 Hz).
사건 = 로봇 i 의 속력이 0.15 m/s 넘다가 1.0 s 안에 0.02 m/s 아래로 떨어진 시점 + 그때 다른 로봇 j 가 중심거리 2.5 m 안,
       i 의 진행 방향 ±60° 안에 있음. 기록: 그때 중심거리, CAD 접촉 외곽 (hull_lower/upper 볼록, 모서리 둥긂; cadhull.py) 사이 간격, 감속 시간.
"""
import glob, json, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cadhull  # noqa: E402

run = sys.argv[1]
jout = sys.argv[sys.argv.index('--json') + 1] if '--json' in sys.argv else None
P = {}
for f in glob.glob(os.path.join(run, 'scanrec_*_pose.npy')):
    name = os.path.basename(f)[len('scanrec_'):-len('_pose.npy')]
    a = np.load(f); a = a[np.argsort(a[:, 0])]; _, k = np.unique(a[:, 0], return_index=True); P[name] = a[k]
src = '30Hz scan_rec'
if len(P) < 2:
    src = 'poses_isaac.jsonl 2Hz'; P = {}
    rows = [json.loads(l) for l in open(os.path.join(run, 'poses_isaac.jsonl')) if l.strip()]
    for r in rows:
        for n, (x, y, yd) in r['poses'].items():
            P.setdefault(n, []).append((r['sim'], x, y, math.radians(yd)))
    P = {n: np.array(v) for n, v in P.items()}
names = sorted(P)
t0 = max(P[n][0, 0] for n in names); t1 = min(P[n][-1, 0] for n in names)
dt = 0.1
T = np.arange(t0, t1, dt)
X = {n: (np.interp(T, P[n][:, 0], P[n][:, 1]), np.interp(T, P[n][:, 0], P[n][:, 2]), np.interp(T, P[n][:, 0], np.unwrap(P[n][:, 3]))) for n in names}
V = {}
for n in names:
    x, y, _ = X[n]
    v = np.hypot(np.gradient(x, dt), np.gradient(y, dt))
    V[n] = np.convolve(v, np.ones(3) / 3, 'same')


def sq(x, y, w, h=0.315):
    c, s = math.cos(w), math.sin(w)
    return np.array([(x + c * a - s * b, y + s * a + c * b) for a, b in ((-h, -h), (h, -h), (h, h), (-h, h))])


def gap(A, B):
    def inside(p, C, w):
        c, s = math.cos(-w), math.sin(-w)
        lx = c * (p[0] - C[0]) - s * (p[1] - C[1]); ly = s * (p[0] - C[0]) + c * (p[1] - C[1])
        return abs(lx) < 0.315 and abs(ly) < 0.315
    d = math.inf
    for P_, Q in ((A[0], B[0]), (B[0], A[0])):
        for p in P_:
            for i in range(4):
                a, b = Q[i], Q[(i + 1) % 4]
                e = b - a; u = max(0, min(1, np.dot(p - a, e) / np.dot(e, e)))
                d = min(d, float(np.hypot(*(a + u * e - p))))
    if any(inside(p, B[1], B[2]) for p in A[0]) or any(inside(p, A[1], A[2]) for p in B[0]):
        return 0.0
    return d


ev = []; mind = (math.inf, None, None); ming = (math.inf, None)
for i, a in enumerate(names):
    for b in names[i + 1:]:
        dc = np.hypot(X[a][0] - X[b][0], X[a][1] - X[b][1])
        k = int(np.argmin(dc))
        if dc[k] < mind[0]:
            mind = (float(dc[k]), f'{a}-{b}', float(T[k]))
        for kk in np.where(dc < 1.3)[0]:
            g = cadhull.gap((X[a][0][kk], X[a][1][kk], X[a][2][kk]), (X[b][0][kk], X[b][1][kk], X[b][2][kk]))
            if g < ming[0]:
                ming = (g, float(T[kk]))
for n in names:
    v = V[n]; k = 10
    while k < len(T) - 1:
        if v[k] < 0.02 and v[k - 10:k].max() > 0.15:
            kmax = k - 10 + int(np.argmax(v[k - 10:k]))
            for o in names:
                if o == n:
                    continue
                dx, dy = X[o][0][k] - X[n][0][k], X[o][1][k] - X[n][1][k]
                d = math.hypot(dx, dy)
                # 진행 방향 = 정지 직전 이동 방향
                mx, my = X[n][0][k] - X[n][0][kmax], X[n][1][k] - X[n][1][kmax]
                if d < 2.5 and math.hypot(mx, my) > 1e-3:
                    ang = math.degrees(abs((math.atan2(dy, dx) - math.atan2(my, mx) + math.pi) % (2 * math.pi) - math.pi))
                    if ang < 60:
                        g = cadhull.gap((X[n][0][k], X[n][1][k], X[n][2][k]), (X[o][0][k], X[o][1][k], X[o][2][k]))
                        ev.append({'t': round(float(T[k]), 1), 'robot': n, 'other': o, 'center_m': round(d, 3), 'gap_m': round(g, 3),
                                   'bearing_deg': round(ang, 1), 'v_before': round(float(v[kmax]), 3), 'decel_s': round((k - kmax) * dt, 1),
                                   'other_speed': round(float(V[o][k]), 3)})
            k += 20
        k += 1
g = sorted(e['gap_m'] for e in ev)
out = {'run': run, 'pose_source': src, 'robots': names, 'min_center_dist_m': round(mind[0], 3), 'min_center_pair_t': mind[1:],
       'min_body_gap_cadhull_m': round(ming[0], 3) if math.isfinite(ming[0]) else None, 'min_body_gap_t': ming[1],
       'stops_in_front_of_other': len(ev),
       'stop_gap_m': {'min': g[0], 'median': g[len(g) // 2], 'max': g[-1]} if g else None, 'events': ev}
print(json.dumps({k: v for k, v in out.items() if k != 'events'}, indent=1))
for e in ev[:40]:
    print(e)
if jout:
    json.dump(out, open(jout, 'w'), indent=1)
