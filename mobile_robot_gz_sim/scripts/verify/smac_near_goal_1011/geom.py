#!/usr/bin/env python3
"""static costmap 재구성 + Smac(GridCollisionChecker) 식 충돌 판정 + 전진 Dubins 판정.

costmap = static_layer(occ>0.65 -> 254) + KeepoutFilter(mask 값 -> round(v*254/100), max 갱신)
          + InflationLayer(LETHAL 만 팽창, inscribed 0.335 m, cost_scaling 10)
footprint (padding 0.02 포함) = [[0.34,0.335],[0.34,-0.335],[-0.335,-0.335],[-0.335,0.335]]
Smac inCollision (footprint 모드):
  center = cost(int(mx+0.5), int(my+0.5));  center < circumscribed_cost -> free
  center >= 253 -> 충돌;  아니면 footprint 둘레 선분 최대 cost >= 254 -> 충돌
"""
import math
import os

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

FP = [(0.34, 0.335), (0.34, -0.335), (-0.335, -0.335), (-0.335, 0.335)]
INSCRIBED_R = 0.335
CIRCUM_R = math.hypot(0.34, 0.335)
LETHAL, INSCRIBED = 254, 253


def load_occ(yaml_path, scale_mode=None):
    y = yaml.safe_load(open(yaml_path))
    img = Image.open(os.path.join(os.path.dirname(yaml_path), y['image']))
    a = np.array(img.convert('L'), dtype=float)
    neg = int(y.get('negate', 0))
    p = a / 255.0 if neg else (255.0 - a) / 255.0
    occ_t, free_t = float(y['occupied_thresh']), float(y['free_thresh'])
    mode = scale_mode or y.get('mode', 'trinary')
    out = np.zeros(a.shape, dtype=np.int16)
    if mode == 'scale':
        mid = (p >= free_t) & (p < occ_t)
        out[mid] = np.rint((p[mid] - free_t) / (occ_t - free_t) * 100.0)
        out[p >= occ_t] = 100
    else:
        out[p > occ_t] = 100
        out[(p >= free_t) & (p <= occ_t)] = -1
    # 이미지 위쪽 = y 최대 -> 뒤집어서 [iy, ix]
    return np.flipud(out), float(y['resolution']), tuple(y['origin'][:2])


class Costmap:
    def __init__(self, map_yaml, mask_yaml=None, inflation_radius=0.7, csf=10.0, extra_lethal=None):
        occ, res, org = load_occ(map_yaml)
        self.res, self.ox, self.oy = res, org[0], org[1]
        self.h, self.w = occ.shape
        cost = np.zeros(occ.shape, dtype=np.int16)
        cost[occ == 100] = LETHAL
        cost[occ == -1] = 0  # track_unknown_space false -> FREE
        if mask_yaml and os.path.exists(mask_yaml):
            m, mres, morg = load_occ(mask_yaml)
            if m.shape == occ.shape and abs(mres - res) < 1e-9:
                mc = np.where(m >= 0, np.rint(m * 254.0 / 100.0), 0).astype(np.int16)
                cost = np.maximum(cost, mc)
        if extra_lethal is not None:
            cost[extra_lethal] = LETHAL
        self.base = cost.copy()
        lethal = cost >= LETHAL
        dist = ndimage.distance_transform_edt(~lethal) * res
        infl = np.zeros_like(cost)
        infl[dist <= inflation_radius] = np.clip(
            np.rint(252.0 * np.exp(-csf * (dist[dist <= inflation_radius] - INSCRIBED_R))), 0, 252)
        infl[dist <= INSCRIBED_R] = INSCRIBED
        infl[lethal] = LETHAL
        self.cost = np.maximum(cost, infl).astype(np.int16)
        d = CIRCUM_R
        self.circ_cost = int(round(252.0 * math.exp(-csf * (d - INSCRIBED_R)))) if d <= inflation_radius else 0

    def w2m(self, x, y):
        return (x - self.ox) / self.res, (y - self.oy) / self.res

    def c(self, ix, iy):
        if ix < 0 or iy < 0 or ix >= self.w or iy >= self.h:
            return LETHAL
        return int(self.cost[iy, ix])

    def line_max(self, x0, y0, x1, y1):
        # bresenham 대신 촘촘한 샘플 (cell 단위)
        n = int(max(abs(x1 - x0), abs(y1 - y0)) * 2) + 1
        mx = 0
        for i in range(n + 1):
            t = i / n
            mx = max(mx, self.c(int(x0 + (x1 - x0) * t), int(y0 + (y1 - y0) * t)))
            if mx >= LETHAL:
                return mx
        return mx

    def in_collision(self, x, y, yaw):
        """world (x,y,yaw[rad]) -> (충돌 여부, 이유)."""
        mx, my = self.w2m(x, y)
        cc = self.c(int(mx + 0.5), int(my + 0.5))
        if cc < self.circ_cost and self.circ_cost > 0:
            return False, 'free'
        if cc >= INSCRIBED:
            return True, 'center%d' % cc
        cs, sn = math.cos(yaw), math.sin(yaw)
        # smac: mapToWorld(int-less continuous) + oriented footprint
        wx, wy = self.ox + mx * self.res, self.oy + my * self.res
        pts = [((wx + px * cs - py * sn - self.ox) / self.res, (wy + px * sn + py * cs - self.oy) / self.res) for px, py in FP]
        mxc = 0
        for i in range(4):
            a, b = pts[i], pts[(i + 1) % 4]
            mxc = max(mxc, self.line_max(a[0], a[1], b[0], b[1]))
        if mxc >= LETHAL:
            return True, 'footprint'
        return False, 'ok%d' % cc


# ---------------- forward Dubins ----------------
def _mod2pi(a):
    return a - 2 * math.pi * math.floor(a / (2 * math.pi))


def dubins_words(q0, q1, r):
    """모든 Dubins 단어 [(name, total_len, segs[(type,len)])] (가능한 것만)."""
    dx, dy = q1[0] - q0[0], q1[1] - q0[1]
    D = math.hypot(dx, dy)
    d = D / r
    th = _mod2pi(math.atan2(dy, dx))
    a = _mod2pi(q0[2] - th)
    b = _mod2pi(q1[2] - th)
    sa, sb, ca, cb = math.sin(a), math.sin(b), math.cos(a), math.cos(b)
    cab = math.cos(a - b)
    out = []
    # LSL
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p2 >= 0:
        tmp = math.atan2(cb - ca, d + sa - sb)
        out.append(('LSL', [('L', _mod2pi(tmp - a)), ('S', math.sqrt(p2)), ('L', _mod2pi(b - tmp))]))
    # RSR
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if p2 >= 0:
        tmp = math.atan2(ca - cb, d - sa + sb)
        out.append(('RSR', [('R', _mod2pi(a - tmp)), ('S', math.sqrt(p2)), ('R', _mod2pi(tmp - b))]))
    # LSR
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out.append(('LSR', [('L', _mod2pi(tmp - a)), ('S', p), ('R', _mod2pi(tmp - _mod2pi(b)))]))
    # RSL
    p2 = -2 + d * d + 2 * cab - 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out.append(('RSL', [('R', _mod2pi(a - tmp)), ('S', p), ('L', _mod2pi(b - tmp))]))
    # RLR
    tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8
    if abs(tmp) <= 1:
        p = _mod2pi(2 * math.pi - math.acos(tmp))
        t = _mod2pi(a - math.atan2(ca - cb, d - sa + sb) + p / 2)
        out.append(('RLR', [('R', t), ('L', p), ('R', _mod2pi(a - b - t + p))]))
    # LRL
    tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8
    if abs(tmp) <= 1:
        p = _mod2pi(2 * math.pi - math.acos(tmp))
        t = _mod2pi(-a - math.atan2(ca - cb, d + sa - sb) + p / 2)
        out.append(('LRL', [('L', t), ('R', p), ('L', _mod2pi(_mod2pi(b) - a - t + p))]))
    res = []
    for name, segs in out:
        L = sum(s[1] for s in segs) * r
        res.append((name, L, segs))
    res.sort(key=lambda x: x[1])
    return res


def sample_dubins(q0, segs, r, step=0.02):
    x, y, t = q0
    pts = [(x, y, t)]
    for typ, l in segs:
        L = l * r
        n = max(1, int(math.ceil(L / step)))
        ds = L / n
        for _ in range(n):
            if typ == 'S':
                x += ds * math.cos(t)
                y += ds * math.sin(t)
            else:
                sgn = 1 if typ == 'L' else -1
                dt = sgn * ds / r
                x += r * sgn * (math.sin(t + dt) - math.sin(t))
                y += r * sgn * (-math.cos(t + dt) + math.cos(t))
                t += dt
            pts.append((x, y, t))
    return pts


def dubins_free(cm, q0, q1, r=0.3, skip_start=0.0):
    """충돌 없는 Dubins 단어 중 가장 짧은 것 (name, len) / 없으면 (None, 최단 len, 막힌 이유).

    skip_start: start 근방 이 거리(m) 까지는 충돌 판정 생략 (smac 도 start 는 검사 안 함)."""
    words = dubins_words(q0, q1, r)
    first_block = None
    for name, L, segs in words:
        pts = sample_dubins(q0, segs, r)
        ok = True
        s = 0.0
        prev = pts[0]
        for p in pts[1:]:
            s += math.hypot(p[0] - prev[0], p[1] - prev[1])
            prev = p
            if s < skip_start:
                continue
            col, why = cm.in_collision(*p)
            if col:
                ok = False
                if first_block is None:
                    first_block = (name, round(L, 2), why, round(s, 2))
                break
        if ok:
            return name, round(L, 2), None
    return None, round(words[0][1], 2) if words else None, first_block


# ---------------- 출발/도착 여유 ----------------
def primitive_clear(cm, q, r=0.3, forward=True, maxlen=0.6, step=0.01):
    """q 에서 직진/좌/우 원호로 (forward=True 면 앞으로, False 면 뒤로 = goal 에 '들어오는' 경로 역추적)
    충돌 없이 갈 수 있는 거리 [S, L, R] (m). 시작점 자체는 검사하지 않는다."""
    out = []
    for k in (0.0, 1.0 / r, -1.0 / r):
        x, y, t = q
        s = 0.0
        sg = 1.0 if forward else -1.0
        free = maxlen
        while s < maxlen:
            s += step
            ds = sg * step
            if k == 0.0:
                x += ds * math.cos(t)
                y += ds * math.sin(t)
            else:
                dt = k * ds
                x += (math.sin(t + dt) - math.sin(t)) / k
                y += (-math.cos(t + dt) + math.cos(t)) / k
                t += dt
            if cm.in_collision(x, y, t)[0]:
                free = s - step
                break
        out.append(round(free, 2))
    return out
