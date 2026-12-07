#!/usr/bin/env python3
"""case 그림: static costmap(0.7) 위에 start(파랑)/goal(빨강) footprint 와 heading, 진입/출발 primitive.
usage: draw_case.py <out.png> <title> sx sy yaw_s gx gy yaw_g [inflation]"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import math, os, sys
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geom import Costmap, FP, sample_dubins
M = _SP.PKG + '/maps'
out, title = sys.argv[1], sys.argv[2]
sx, sy, ys, gx, gy, yg = map(float, sys.argv[3:9])
infl = float(sys.argv[9]) if len(sys.argv) > 9 else 0.7
cm = Costmap(M + '/net_grid34.yaml', M + '/net_grid34_keepout.yaml', infl)
cx, cy = (sx + gx) / 2, (sy + gy) / 2
half = max(abs(gx - sx), abs(gy - sy)) / 2 + 1.2
S = 12  # px per cell
x0, y0 = cm.w2m(cx - half, cy - half); x1, y1 = cm.w2m(cx + half, cy + half)
ix0, iy0, ix1, iy1 = max(int(x0), 0), max(int(y0), 0), min(int(x1) + 1, cm.w), min(int(y1) + 1, cm.h)
sub = cm.cost[iy0:iy1, ix0:ix1]
rgb = np.full(sub.shape + (3,), 255, np.uint8)
v = sub.astype(float)
low = (v > 0) & (v < 253)
rgb[low] = np.stack([255 - v[low] * 0.4, 255 - v[low] * 0.4, 255 - v[low] * 0.1], -1).astype(np.uint8)
kp = (cm.base[iy0:iy1, ix0:ix1] == 160) & (v < 253)
rgb[kp] = [255, 225, 160]
rgb[v == 253] = [255, 140, 140]
rgb[v >= 254] = [40, 40, 40]
img = Image.fromarray(np.flipud(rgb)).resize(((ix1 - ix0) * S, (iy1 - iy0) * S), Image.NEAREST)
d = ImageDraw.Draw(img)
H = (iy1 - iy0) * S
def px(x, y):
    mx, my = cm.w2m(x, y)
    return ((mx - ix0) * S, H - (my - iy0) * S)
def robot(x, y, yaw, col):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [px(x + a * c - b * s, y + a * s + b * c) for a, b in FP]
    d.polygon(pts, outline=col)
    d.line([px(x, y), px(x + 0.35 * c, y + 0.35 * s)], fill=col, width=3)
    d.ellipse([px(x, y)[0] - 4, px(x, y)[1] - 4, px(x, y)[0] + 4, px(x, y)[1] + 4], fill=col)
def prim(q, fwd, col):
    for k in (0.0, 1 / 0.3, -1 / 0.3):
        x, y, t = q; pts = [px(x, y)]
        for _ in range(60):
            ds = (0.01 if fwd else -0.01)
            if k == 0: x += ds * math.cos(t); y += ds * math.sin(t)
            else:
                dt = k * ds; x += (math.sin(t + dt) - math.sin(t)) / k; y += (-math.cos(t + dt) + math.cos(t)) / k; t += dt
            pts.append(px(x, y))
        d.line(pts, fill=col, width=1)
qs = (sx, sy, math.radians(ys)); qg = (gx, gy, math.radians(yg))
prim(qs, True, (0, 90, 255)); prim(qg, False, (220, 0, 0))
robot(*qs, (0, 70, 220)); robot(*qg, (210, 0, 0))
d.rectangle([0, 0, img.size[0], 16], fill=(255, 255, 255))
d.text((4, 2), title, fill=(0, 0, 0))
img.save(out)
