#!/usr/bin/env python3
"""Dubins / Reeds-Shepp 후보 경로 생성과 표본화 (순수 python, numpy).

- 반환하는 것은 "가장 짧은 하나" 가 아니라 **모든 후보 word** 이다.
  sweep 에서 "어느 하나라도 costmap 위에서 충돌 없이 갈 수 있는가" 를 보기 위해서.
- Reeds-Shepp 공식은 OMPL ReedsSheppStateSpace (Reeds & Shepp 1990, 48 word) 를 옮긴 것.
- Dubins 는 6 word (LSL RSR LSR RSL RLR LRL).
- 모든 후보는 적분한 끝점이 goal 과 맞는지 검산하고, 안 맞는 것은 버린다(구현 실수 방어).

단위: 입력은 world [m, rad], 내부는 회전 반경으로 정규화.
segment = (type, signed_length) ; type in 'L','R','S' ; length 는 정규화 단위
(L/R 은 회전각 rad, S 는 거리/반경), 음수면 후진.
"""
import math

import numpy as np

PI = math.pi
TWO_PI = 2.0 * math.pi
ZERO = 10 * np.finfo(float).eps
RS_EPS = 1e-6


def mod2pi(x):
    v = math.fmod(x, TWO_PI)
    if v < -PI:
        v += TWO_PI
    elif v > PI:
        v -= TWO_PI
    return v


def mod2pi_pos(x):
    v = math.fmod(x, TWO_PI)
    if v < 0:
        v += TWO_PI
    return v


def polar(x, y):
    return math.hypot(x, y), math.atan2(y, x)


def tau_omega(u, v, xi, eta, phi):
    delta = mod2pi(u - v)
    A = math.sin(u) - math.sin(delta)
    B = math.cos(u) - math.cos(delta) - 1.0
    t1 = math.atan2(eta * A - xi * B, xi * A + eta * B)
    t2 = 2.0 * (math.cos(delta) - math.cos(v) - math.cos(u)) + 3.0
    tau = mod2pi(t1 + PI) if t2 < 0 else mod2pi(t1)
    omega = mod2pi(tau - u + v - phi)
    return tau, omega


# ---------------------------------------------------------------- RS primitives
def LpSpLp(x, y, phi):
    u, t = polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if t >= -ZERO:
        v = mod2pi(phi - t)
        if v >= -ZERO:
            return t, u, v
    return None


def LpSpRp(x, y, phi):
    u1, t1 = polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    u1 = u1 * u1
    if u1 >= 4.0:
        u = math.sqrt(u1 - 4.0)
        theta = math.atan2(2.0, u)
        t = mod2pi(t1 + theta)
        v = mod2pi(t - phi)
        if t >= -ZERO and v >= -ZERO:
            return t, u, v
    return None


def LpRmL(x, y, phi):
    xi = x - math.sin(phi)
    eta = y - 1.0 + math.cos(phi)
    u1, theta = polar(xi, eta)
    if u1 <= 4.0:
        u = -2.0 * math.asin(0.25 * u1)
        t = mod2pi(theta + 0.5 * u + PI)
        v = mod2pi(phi - t + u)
        if t >= -ZERO and u <= ZERO:
            return t, u, v
    return None


def LpRupLumRm(x, y, phi):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho = 0.25 * (2.0 + math.sqrt(xi * xi + eta * eta))
    if rho <= 1.0:
        u = math.acos(rho)
        t, v = tau_omega(u, -u, xi, eta, phi)
        if t >= -ZERO and v <= ZERO:
            return t, u, v
    return None


def LpRumLumRp(x, y, phi):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho = (20.0 - xi * xi - eta * eta) / 16.0
    if 0.0 <= rho <= 1.0:
        u = -math.acos(rho)
        if u >= -0.5 * PI:
            t, v = tau_omega(u, u, xi, eta, phi)
            if t >= -ZERO and v >= -ZERO:
                return t, u, v
    return None


def LpRmSmLm(x, y, phi):
    xi = x - math.sin(phi)
    eta = y - 1.0 + math.cos(phi)
    rho, theta = polar(xi, eta)
    if rho >= 2.0:
        r = math.sqrt(rho * rho - 4.0)
        u = 2.0 - r
        t = mod2pi(theta + math.atan2(r, -2.0))
        v = mod2pi(phi - 0.5 * PI - t)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return t, u, v
    return None


def LpRmSmRm(x, y, phi):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho, theta = polar(-eta, xi)
    if rho >= 2.0:
        t = theta
        u = 2.0 - rho
        v = mod2pi(t + 0.5 * PI - phi)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return t, u, v
    return None


def LpRmSLmRp(x, y, phi):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho, _theta = polar(xi, eta)
    if rho >= 2.0:
        u = 4.0 - math.sqrt(rho * rho - 4.0)
        if u <= ZERO:
            t = mod2pi(math.atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta))
            v = mod2pi(t - phi)
            if t >= -ZERO and v >= -ZERO:
                return t, u, v
    return None


RS_TYPES = [
    'LRL', 'RLR', 'LRLR', 'RLRL', 'LRSL', 'RLSR', 'LSRL', 'RSLR', 'LRSR', 'RLSL',
    'RSRL', 'LSLR', 'LSR', 'RSL', 'LSL', 'RSR', 'LRSLR', 'RLSRL',
]


def _mk(tidx, lens):
    word = RS_TYPES[tidx]
    return [(c, l) for c, l in zip(word, lens)]


def reeds_shepp_all(x, y, phi):
    """정규화 좌표 (start 를 원점·heading 0 에 둔 goal) 에 대한 RS 후보 전부."""
    out = []

    def add(tidx, lens):
        out.append(_mk(tidx, lens))

    # CSC
    r = LpSpLp(x, y, phi)
    if r: add(14, [r[0], r[1], r[2]])
    r = LpSpLp(-x, y, -phi)
    if r: add(14, [-r[0], -r[1], -r[2]])
    r = LpSpLp(x, -y, -phi)
    if r: add(15, [r[0], r[1], r[2]])
    r = LpSpLp(-x, -y, phi)
    if r: add(15, [-r[0], -r[1], -r[2]])
    r = LpSpRp(x, y, phi)
    if r: add(12, [r[0], r[1], r[2]])
    r = LpSpRp(-x, y, -phi)
    if r: add(12, [-r[0], -r[1], -r[2]])
    r = LpSpRp(x, -y, -phi)
    if r: add(13, [r[0], r[1], r[2]])
    r = LpSpRp(-x, -y, phi)
    if r: add(13, [-r[0], -r[1], -r[2]])
    # CCC
    r = LpRmL(x, y, phi)
    if r: add(0, [r[0], r[1], r[2]])
    r = LpRmL(-x, y, -phi)
    if r: add(0, [-r[0], -r[1], -r[2]])
    r = LpRmL(x, -y, -phi)
    if r: add(1, [r[0], r[1], r[2]])
    r = LpRmL(-x, -y, phi)
    if r: add(1, [-r[0], -r[1], -r[2]])
    xb = x * math.cos(phi) + y * math.sin(phi)
    yb = x * math.sin(phi) - y * math.cos(phi)
    r = LpRmL(xb, yb, phi)
    if r: add(0, [r[2], r[1], r[0]])
    r = LpRmL(-xb, yb, -phi)
    if r: add(0, [-r[2], -r[1], -r[0]])
    r = LpRmL(xb, -yb, -phi)
    if r: add(1, [r[2], r[1], r[0]])
    r = LpRmL(-xb, -yb, phi)
    if r: add(1, [-r[2], -r[1], -r[0]])
    # CCCC
    r = LpRupLumRm(x, y, phi)
    if r: add(2, [r[0], r[1], -r[1], r[2]])
    r = LpRupLumRm(-x, y, -phi)
    if r: add(2, [-r[0], -r[1], r[1], -r[2]])
    r = LpRupLumRm(x, -y, -phi)
    if r: add(3, [r[0], r[1], -r[1], r[2]])
    r = LpRupLumRm(-x, -y, phi)
    if r: add(3, [-r[0], -r[1], r[1], -r[2]])
    r = LpRumLumRp(x, y, phi)
    if r: add(2, [r[0], r[1], r[1], r[2]])
    r = LpRumLumRp(-x, y, -phi)
    if r: add(2, [-r[0], -r[1], -r[1], -r[2]])
    r = LpRumLumRp(x, -y, -phi)
    if r: add(3, [r[0], r[1], r[1], r[2]])
    r = LpRumLumRp(-x, -y, phi)
    if r: add(3, [-r[0], -r[1], -r[1], -r[2]])
    # CCSC
    h = 0.5 * PI
    r = LpRmSmLm(x, y, phi)
    if r: add(4, [r[0], -h, r[1], r[2]])
    r = LpRmSmLm(-x, y, -phi)
    if r: add(4, [-r[0], h, -r[1], -r[2]])
    r = LpRmSmLm(x, -y, -phi)
    if r: add(5, [r[0], -h, r[1], r[2]])
    r = LpRmSmLm(-x, -y, phi)
    if r: add(5, [-r[0], h, -r[1], -r[2]])
    r = LpRmSmRm(x, y, phi)
    if r: add(8, [r[0], -h, r[1], r[2]])
    r = LpRmSmRm(-x, y, -phi)
    if r: add(8, [-r[0], h, -r[1], -r[2]])
    r = LpRmSmRm(x, -y, -phi)
    if r: add(9, [r[0], -h, r[1], r[2]])
    r = LpRmSmRm(-x, -y, phi)
    if r: add(9, [-r[0], h, -r[1], -r[2]])
    r = LpRmSmLm(xb, yb, phi)
    if r: add(6, [r[2], r[1], -h, r[0]])
    r = LpRmSmLm(-xb, yb, -phi)
    if r: add(6, [-r[2], -r[1], h, -r[0]])
    r = LpRmSmLm(xb, -yb, -phi)
    if r: add(7, [r[2], r[1], -h, r[0]])
    r = LpRmSmLm(-xb, -yb, phi)
    if r: add(7, [-r[2], -r[1], h, -r[0]])
    r = LpRmSmRm(xb, yb, phi)
    if r: add(10, [r[2], r[1], -h, r[0]])
    r = LpRmSmRm(-xb, yb, -phi)
    if r: add(10, [-r[2], -r[1], h, -r[0]])
    r = LpRmSmRm(xb, -yb, -phi)
    if r: add(11, [r[2], r[1], -h, r[0]])
    r = LpRmSmRm(-xb, -yb, phi)
    if r: add(11, [-r[2], -r[1], h, -r[0]])
    # CCSCC
    r = LpRmSLmRp(x, y, phi)
    if r: add(16, [r[0], -h, r[1], -h, r[2]])
    r = LpRmSLmRp(-x, y, -phi)
    if r: add(16, [-r[0], h, -r[1], h, -r[2]])
    r = LpRmSLmRp(x, -y, -phi)
    if r: add(17, [r[0], -h, r[1], -h, r[2]])
    r = LpRmSLmRp(-x, -y, phi)
    if r: add(17, [-r[0], h, -r[1], h, -r[2]])
    return out


# ---------------------------------------------------------------- Dubins
def dubins_all(x, y, phi):
    """정규화 좌표 goal (start 원점·heading 0) 에 대한 Dubins 6 word (전진만)."""
    d, theta = polar(x, y)
    a = mod2pi_pos(-theta)
    b = mod2pi_pos(phi - theta)
    sa, sb, ca, cb = math.sin(a), math.sin(b), math.cos(a), math.cos(b)
    cab = math.cos(a - b)
    out = []
    # LSL
    p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sa - sb)
    if p2 >= 0:
        tmp = math.atan2(cb - ca, d + sa - sb)
        out.append([('L', mod2pi_pos(-a + tmp)), ('S', math.sqrt(p2)), ('L', mod2pi_pos(b - tmp))])
    # RSR
    p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sb - sa)
    if p2 >= 0:
        tmp = math.atan2(ca - cb, d - sa + sb)
        out.append([('R', mod2pi_pos(a - tmp)), ('S', math.sqrt(p2)), ('R', mod2pi_pos(-b + tmp))])
    # LSR
    p2 = -2.0 + d * d + 2.0 * cab + 2.0 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out.append([('L', mod2pi_pos(-a + tmp)), ('S', p), ('R', mod2pi_pos(-b + tmp))])
    # RSL
    p2 = -2.0 + d * d + 2.0 * cab - 2.0 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out.append([('R', mod2pi_pos(a - tmp)), ('S', p), ('L', mod2pi_pos(b - tmp))])
    # RLR
    tmp = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0
    if abs(tmp) <= 1.0:
        p = mod2pi_pos(TWO_PI - math.acos(tmp))
        t = mod2pi_pos(a - math.atan2(ca - cb, d - sa + sb) + p / 2.0)
        out.append([('R', t), ('L', p), ('R', mod2pi_pos(a - b - t + p))])
    # LRL
    tmp = (6.0 - d * d + 2.0 * cab + 2.0 * d * (-sa + sb)) / 8.0
    if abs(tmp) <= 1.0:
        p = mod2pi_pos(TWO_PI - math.acos(tmp))
        t = mod2pi_pos(-a - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
        out.append([('L', t), ('R', p), ('L', mod2pi_pos(-a + b - t + p))])
    return out


# ---------------------------------------------------------------- 적분·표본화
def seg_end(x, y, th, c, l):
    if c == 'S':
        return x + l * math.cos(th), y + l * math.sin(th), th
    if c == 'L':
        return x + math.sin(th + l) - math.sin(th), y - math.cos(th + l) + math.cos(th), th + l
    return x - math.sin(th - l) + math.sin(th), y + math.cos(th - l) - math.cos(th), th - l


def path_length(segs):
    return sum(abs(l) for _, l in segs)


def sample_path(segs, x0, y0, th0, radius, step):
    """world 단위 표본 (N,3) 배열. step [m]."""
    pts = [(x0, y0, th0)]
    # 정규화 좌표 (start 원점) 에서 적분 후 world 로
    cx, cy, ct = 0.0, 0.0, 0.0
    ds = step / radius
    for c, l in segs:
        if abs(l) < 1e-12:
            continue
        n = max(1, int(math.ceil(abs(l) / ds)))
        for k in range(1, n + 1):
            px, py, pt = seg_end(cx, cy, ct, c, l * k / n)
            pts.append(_to_world(px, py, pt, x0, y0, th0, radius))
        cx, cy, ct = seg_end(cx, cy, ct, c, l)
    return np.array(pts, dtype=float)


def _to_world(px, py, pt, x0, y0, th0, r):
    c, s = math.cos(th0), math.sin(th0)
    return (x0 + r * (c * px - s * py), y0 + r * (s * px + c * py), th0 + pt)


def normalize_goal(sx, sy, sth, gx, gy, gth, radius):
    dx, dy = gx - sx, gy - sy
    c, s = math.cos(sth), math.sin(sth)
    return (c * dx + s * dy) / radius, (-s * dx + c * dy) / radius, mod2pi(gth - sth)


def check_end(segs, x, y, phi, tol=1e-6):
    cx, cy, ct = 0.0, 0.0, 0.0
    for c, l in segs:
        cx, cy, ct = seg_end(cx, cy, ct, c, l)
    return (abs(cx - x) < tol and abs(cy - y) < tol and abs(mod2pi(ct - phi)) < 1e-5)


def candidates(sx, sy, sth, gx, gy, gth, radius, kind):
    """검산을 통과한 후보 [(len_m, word, segs)] 를 길이 오름차순으로."""
    x, y, phi = normalize_goal(sx, sy, sth, gx, gy, gth, radius)
    raw = dubins_all(x, y, phi) if kind == 'dubins' else reeds_shepp_all(x, y, phi)
    out = []
    bad = 0
    for segs in raw:
        if not check_end(segs, x, y, phi, tol=1e-5 * max(1.0, abs(x) + abs(y))):
            bad += 1
            continue
        segs = [(c, l) for c, l in segs if abs(l) > 1e-9]
        word = ''.join(c + ('-' if l < 0 else '') for c, l in segs)
        out.append((path_length(segs) * radius, word, segs))
    out.sort(key=lambda t: t[0])
    return out, bad


if __name__ == '__main__':
    # self-test: 무작위 상대 pose 에서 후보가 끝점에 맞는지, RS 최단 <= Dubins 최단 인지
    rng = np.random.default_rng(1)
    nbad = 0
    nrs_empty = 0
    nd_empty = 0
    viol = 0
    for i in range(20000):
        gx, gy = rng.uniform(-4, 4, 2)
        gth = rng.uniform(-PI, PI)
        rs, b1 = candidates(0, 0, 0, gx, gy, gth, 0.3, 'rs')
        du, b2 = candidates(0, 0, 0, gx, gy, gth, 0.3, 'dubins')
        nbad += b1 + b2
        if not rs:
            nrs_empty += 1
        if not du:
            nd_empty += 1
        if rs and du and rs[0][0] > du[0][0] + 1e-6:
            viol += 1
    print(f'endpoint mismatch={nbad} rs_empty={nrs_empty} dubins_empty={nd_empty} rs>dubins={viol}')
