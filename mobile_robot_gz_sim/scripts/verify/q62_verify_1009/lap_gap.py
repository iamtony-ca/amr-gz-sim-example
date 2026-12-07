#!/usr/bin/env python3
"""Q62: 상자 옆 우회 바퀴별 차체(0.63 m 정사각)-상자 최소 간격. 사용: lap_gap.py <poses.log> [box_x box_y box_half]
기본 상자 = w2L_iii_c (-12.6, 3.6, 반폭 0.3). 우회 구간 창 x∈(-14.0,-11.2), y∈(3.0,4.9)."""
import math, sys
def rect(cx, cy, yaw, hx, hy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c*x - s*y, cy + s*x + c*y) for x, y in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))]
def segd(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0, min(1, ((p[0]-a[0])*dx + (p[1]-a[1])*dy) / (dx*dx + dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)
def gap(R, B):
    return min(min(segd(p, B[i], B[(i+1) % 4]) for i in range(4) for p in R),
               min(segd(p, R[i], R[(i+1) % 4]) for i in range(4) for p in B))
bx, by, bh = (float(v) for v in sys.argv[2:5]) if len(sys.argv) >= 5 else (-12.6, 3.6, 0.3)
B = rect(bx, by, 0, bh, bh); laps, cur = [], None
for l in open(sys.argv[1]):
    p = l.split()
    if len(p) < 5 or p[1] != 'r1': continue
    try: x, y, yaw = float(p[2]), float(p[3]), math.radians(float(p[4]))
    except ValueError: continue
    if -14.0 < x < -11.2 and 3.0 < y < 4.9:
        g = gap(rect(x, y, yaw, 0.315, 0.315), B); cur = g if cur is None else min(cur, g)
    elif cur is not None: laps.append(cur); cur = None
if cur is not None: laps.append(cur)
print(f"laps {len(laps)} min gaps {' '.join(f'{g:.3f}' for g in laps)}  (<0.03: {sum(g < 0.03 for g in laps)})")
