#!/usr/bin/env python3
"""sweep 결과의 한 건(또는 범주 전체)을 그림으로: costmap + start/goal + 충돌 없는 Dubins/RS 후보.

사용:
  python3 inspect_case.py runs/test_grid34_dyn --category FAIL_DUBINS_FEASIBLE [--limit 20]
  python3 inspect_case.py runs/test_grid34_dyn --idx 147
출력: <prefix>_cases/<category>_<idx>.png  (sweep 이 남긴 <prefix>_costmap.npz 를 쓴다; ROS 불필요)
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import curves  # noqa: E402
from sweep_planner import Grid  # noqa: E402


def draw(rec, grid, out_png, radius, half=2.5):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    sx, sy, sth = rec['sx'], rec['sy'], math.radians(rec['syaw_deg'])
    gx, gy, gth = rec['gx'], rec['gy'], math.radians(rec['gyaw_deg'])
    cx, cy = (sx + gx) / 2, (sy + gy) / 2
    x0, x1, y0, y1 = cx - half, cx + half, cy - half, cy + half
    fig, ax = plt.subplots(figsize=(7, 7))
    ext = [grid.ox, grid.ox + grid.w * grid.res, grid.oy, grid.oy + grid.h * grid.res]
    show = grid.c.astype(float)
    show[grid.c == 255] = np.nan
    ax.imshow(show, origin='lower', extent=ext, cmap='Greys', vmin=0, vmax=254, interpolation='nearest')
    ax.contour(np.arange(grid.w) * grid.res + grid.ox + grid.res / 2,
               np.arange(grid.h) * grid.res + grid.oy + grid.res / 2,
               (grid.c >= 253).astype(float), levels=[0.5], colors='red', linewidths=0.6)
    fp = grid.fp

    def foot(x, y, t, color, lw=0.8, alpha=1.0):
        c, s = math.cos(t), math.sin(t)
        pts = [(x + c * px - s * py, y + s * px + c * py) for px, py in fp]
        ax.add_patch(Polygon(pts, closed=True, fill=False, ec=color, lw=lw, alpha=alpha))

    for kind, col in (('dubins', 'tab:blue'), ('rs', 'tab:green')):
        cands, _ = curves.candidates(sx, sy, sth, gx, gy, gth, radius, kind)
        shown = 0
        for L, word, segs in cands:
            pts = curves.sample_path(segs, sx, sy, sth, radius, grid.res / 2)
            free = not grid.in_collision(pts).any()
            if shown == 0 or free:
                ax.plot(pts[:, 0], pts[:, 1], '-' if free else ':', color=col, lw=1.4 if free else 0.8,
                        label=f'{kind} {word} {L:.2f}m {"free" if free else "blocked"}')
                if free:
                    for k in range(0, len(pts), max(1, len(pts) // 8)):
                        foot(pts[k, 0], pts[k, 1], pts[k, 2], col, lw=0.5, alpha=0.6)
                    break
                shown += 1
    for (x, y, t, col) in ((sx, sy, sth, 'tab:orange'), (gx, gy, gth, 'tab:purple')):
        foot(x, y, t, col, lw=1.5)
        ax.arrow(x, y, 0.3 * math.cos(t), 0.3 * math.sin(t), head_width=0.08, color=col)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal')
    ax.legend(loc='upper right', fontsize=7)
    ax.set_title(f"#{rec['idx']} {rec['category']} {rec.get('error_name', '')} {rec['area']}\n"
                 f"s=({sx:.2f},{sy:.2f},{rec['syaw_deg']:.0f}) g=({gx:.2f},{gy:.2f},{rec['gyaw_deg']:.0f}) "
                 f"d={rec['dist']} b={rec['bearing_deg']} rel_yaw={rec['gyaw_rel_deg']}", fontsize=8)
    fig.savefig(out_png, dpi=110, bbox_inches='tight')
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('prefix')
    ap.add_argument('--idx', type=int, action='append', default=[])
    ap.add_argument('--category', default='')
    ap.add_argument('--limit', type=int, default=20)
    ap.add_argument('--radius', type=float, default=0.3)
    ap.add_argument('--half', type=float, default=2.5, help='그림 반폭 [m]')
    a = ap.parse_args()
    z = np.load(a.prefix + '_costmap.npz')
    c = z['cost']
    grid = Grid(c.ravel(), c.shape[1], c.shape[0], float(z['res']), float(z['origin'][0]),
                float(z['origin'][1]), z['footprint_padded'])
    outdir = a.prefix + '_cases'
    os.makedirs(outdir, exist_ok=True)
    n = 0
    for line in open(a.prefix + '.jsonl'):
        rec = json.loads(line)
        if rec.get('meta'):
            continue
        if a.idx and rec['idx'] not in a.idx:
            continue
        if a.category and rec.get('category') != a.category:
            continue
        if not a.idx and not a.category:
            continue
        png = os.path.join(outdir, f"{rec['category']}_{rec['idx']}.png")
        draw(rec, grid, png, a.radius, a.half)
        print(png)
        n += 1
        if n >= a.limit:
            break


if __name__ == '__main__':
    main()
