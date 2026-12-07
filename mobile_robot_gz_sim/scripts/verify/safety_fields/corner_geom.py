#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[11-03 CORNER S1] 코너 재현 판 기하 — 오프라인 (ROS·gz 불필요).

설계: ../corner_stuck_1103/simtest.md §1–2 (P9 단위 시험), README.md.
현장 상황: 코너에서 작은 장애물이 계획 때 1–2 칸 빠져 있었고, 지날 때는 global costmap (0.05) 에서
footprint 와 1–2 칸 겹쳤지만 실측 간격은 약 4 cm, STO 없음 → stuck.

세 가지 일:
  check  (1) 지도 (pgm 0.05) 와 world SDF 벽 상자에서 H1/V4 벽 면·안쪽 코너 C 를 읽어 설계값
             (build_network._grid34: H1 y 3.1–4.9, V4 x -3.9–-2.1, C (-3.9, 3.1)) 과 비교, keepout 마스크도 확인
  occl   (2) 동행 차선 y 3.6 (yaw 0) 을 따라 J 로 다가가는 자세마다 2D ray-cast 로 기둥이 앞·뒤 라이다에
             보이기 시작하는 위치·거리. global lidar 층 obstacle_max_range 3.0 (sensor_frame base_link 기준) 안에
             들어와 실제로 칠해지는 위치와, 계획 시점 (출발 자세) 에 보이는지/칠해지는지
  place  (3) 보정 판 (S1, 기둥 없음) 의 rig/<id>/raw.json 참값 자세 [t, x, y, yaw_deg] 로 코너 근처 몸체
             휩쓸린 영역을 만들고, 명목 간격 g_nom 을 기둥 좌표로 바꾼다 (P-EXIT, P-TIP). corner case 용 yaml 조각.

g_nom 정의 (place):
  g_nom ≥ 0 : 휩쓸린 몸체 (0.63 정사각, 모든 자세) 와 기둥 다각형 사이 **유클리드 최소 거리** = g_nom
  g_nom < 0 : 닿는 위치에서 기둥을 몸체 쪽 방향 e 로 |g_nom| 만큼 더 민다 (방향 침투, 유클리드 거리는 0)
  결과에는 둘 다 (gap_euclid_cm, gap_dir_cm) 와 판별 방향 간격 (per_shot_dir_cm) 을 남긴다.

    python3 corner_geom.py check
    python3 corner_geom.py occl [--traj $SIM_RUNS/corner_1103/S1_truth] [--json out.json]
    python3 corner_geom.py place --calib $SIM_RUNS/corner_1103/S1_truth --out posts_S1.yaml \\
        --gnom -0.04,-0.01,0.02,0.05 --exit-y 2.7 --exit-size 0.10,0.05 --tip-size 0.10,0.07
"""
import argparse
import glob
import hashlib
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import proximity_rig as PR  # noqa: E402  rect / poly_gap / BODY_HALF (같은 기하를 쓴다)

PKG = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
DEF_MAP = os.path.join(PKG, 'maps', 'net_grid34.yaml')
DEF_KEEPOUT = os.path.join(PKG, 'maps', 'net_grid34_keepout.yaml')
DEF_WORLD = os.path.join(PKG, 'worlds', 'net_grid34.sdf')

BODY_HALF = PR.BODY_HALF
BODY_R = math.hypot(BODY_HALF, BODY_HALF)

# 설계값 (VER/harness/multi/build_network.py _grid34: HY 4.0, VX -3.0, HW 0.9, LANE 0.40)
DESIGN = {'H1_y': (3.1, 4.9), 'V4_x': (-3.9, -2.1), 'C': (-3.9, 3.1),
          'lane_E_y': 3.6, 'lane_S_x': -3.4, 'J': (-3.0, 4.0, -90.0), 'start': (-6.5, 3.6, 0.0)}

# 라이다 (urdf/mobile_robot_gz.urdf.xacro:216,248-257,274,304-313). roll π (뒤집힌 장착) 라도 빔 묶음이
# 대칭이라 2D 에서는 yaw 만 의미가 있다. sim FOV ±2.31 rad (264.7°), 현장 nanoScan3 은 275°.
LIDARS = {
    'front': {'xy': (0.218, -0.218), 'yaw': math.radians(-45.0)},
    'rear': {'xy': (-0.218, 0.218), 'yaw': math.radians(135.0)},
}
SIM_HALF_FOV = 2.31
SIM_BEAMS = 541
RANGE_MIN, RANGE_MAX = 0.10, 20.0
# global lidar 층 (amhs nav2_params.yaml global obstacle_layer.scan_points2): sensor_frame base_link,
# obstacle_max_range 3.0 (base_link 원점에서 점까지 < 3.0 일 때만 칠함), raytrace_max_range 5.0 (그 안은 지움)
OBST_MAX = 3.0
RAYTRACE_MAX = 5.0


# ---------------------------------------------------------------- 지도
def read_pgm(path):
    b = open(path, 'rb').read()
    m = re.match(rb'P5\s+(?:#[^\n]*\s+)*(\d+)\s+(?:#[^\n]*\s+)*(\d+)\s+(?:#[^\n]*\s+)*(\d+)\s', b)
    if not m:
        raise ValueError(f'P5 pgm 아님: {path}')
    w, h, mx = map(int, m.groups())
    if mx > 255:
        raise ValueError('16 bit pgm 미지원')
    return np.frombuffer(b[m.end():m.end() + w * h], np.uint8).reshape(h, w)


class GridMap:
    """occ[iy, ix] — iy 는 아래 (origin y) 부터. pgm 은 위 행부터라 뒤집어 둔다."""

    def __init__(self, occ, res, ox, oy, val=None):
        self.occ = np.asarray(occ, bool)
        self.res, self.ox, self.oy = float(res), float(ox), float(oy)
        self.h, self.w = self.occ.shape
        self.val = val                       # keepout 등 원래 값 (0–100, 선택)

    @classmethod
    def load(cls, yaml_path):
        import yaml
        y = yaml.safe_load(open(yaml_path))
        img = read_pgm(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), y['image']))[::-1, :]
        p = img.astype(float) / 255.0 if int(y.get('negate', 0)) else (255.0 - img.astype(float)) / 255.0
        occ_t, free_t = float(y['occupied_thresh']), float(y['free_thresh'])
        occ = p > occ_t
        if y.get('mode', 'trinary') == 'scale':
            # nav2 map_server scale: p ≥ occ → 100, p ≤ free → 0, 사이는 1–99 비례
            val = np.where(p >= occ_t, 100, np.where(p <= free_t, 0,
                           np.round(99.0 * (p - free_t) / (occ_t - free_t)).clip(1, 99))).astype(int)
        else:
            val = np.where(occ, 100, 0)
        return cls(occ, y['resolution'], y['origin'][0], y['origin'][1], val)

    def cell(self, x, y):
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def inb(self, ix, iy):
        return 0 <= ix < self.w and 0 <= iy < self.h

    def occ_at(self, x, y):
        ix, iy = self.cell(x, y)
        return self.inb(ix, iy) and bool(self.occ[iy, ix])

    def val_at(self, x, y):
        ix, iy = self.cell(x, y)
        return int(self.val[iy, ix]) if self.val is not None and self.inb(ix, iy) else None

    def raycast(self, x0, y0, ang, rmax=1e9):
        """(x0, y0) 에서 ang 방향으로 처음 만나는 점유 칸 경계까지 거리. 없으면 None (지도 밖·rmax 초과)."""
        dx, dy = math.cos(ang), math.sin(ang)
        gx, gy = (x0 - self.ox) / self.res, (y0 - self.oy) / self.res
        ix, iy = int(math.floor(gx)), int(math.floor(gy))
        if not self.inb(ix, iy):
            return None
        if self.occ[iy, ix]:
            return 0.0
        sx = 1 if dx > 0 else -1
        sy = 1 if dy > 0 else -1
        inf = float('inf')
        tmx = ((ix + (dx > 0)) - gx) / dx * self.res if abs(dx) > 1e-12 else inf
        tmy = ((iy + (dy > 0)) - gy) / dy * self.res if abs(dy) > 1e-12 else inf
        tdx = self.res / abs(dx) if abs(dx) > 1e-12 else inf
        tdy = self.res / abs(dy) if abs(dy) > 1e-12 else inf
        while True:
            if tmx < tmy:
                t = tmx
                ix += sx
                tmx += tdx
            else:
                t = tmy
                iy += sy
                tmy += tdy
            if t > rmax or not self.inb(ix, iy):
                return None
            if self.occ[iy, ix]:
                return t

    def march(self, x, y, ang, want_occ, step=None, rmax=10.0):
        """칸 중심 간격으로 걸어 occ 상태가 want_occ 로 바뀌는 칸의 경계 좌표 (x, y). 축 방향 전용."""
        step = step or self.res
        dx, dy = round(math.cos(ang)), round(math.sin(ang))
        ix, iy = self.cell(x, y)
        n = int(rmax / self.res)
        for _ in range(n):
            ix += dx
            iy += dy
            if not self.inb(ix, iy):
                return None
            if bool(self.occ[iy, ix]) == want_occ:
                bx = self.ox + (ix + (0 if dx > 0 else 1)) * self.res if dx else x
                by = self.oy + (iy + (0 if dy > 0 else 1)) * self.res if dy else y
                return round(bx, 9), round(by, 9)
        return None


# ---------------------------------------------------------------- world SDF
def sdf_walls(path):
    """static 모델 중 box collision 을 가진 것 → [{name, x, y, yaw, sx, sy, poly}] (ground_plane 제외)."""
    return sdf_walls_from_text(open(path).read())


def sdf_walls_from_text(txt):
    txt = re.sub(r'<xacro:[^>]*?/>', '', txt)
    txt = re.sub(r'<(/?)xacro:', r'<\1x_', txt)          # 네임스페이스 접두어만 무해하게
    txt = re.sub(r'xmlns:xacro="[^"]*"', '', txt)
    root = ET.fromstring(txt)
    out = []
    for m in root.iter('model'):
        box = m.find('.//collision/geometry/box/size')
        if box is None:
            continue
        pose = [float(v) for v in (m.findtext('pose') or '0 0 0 0 0 0').split()]
        lp = m.find('link/pose')
        if lp is not None:
            q = [float(v) for v in lp.text.split()]
            pose = [pose[0] + q[0], pose[1] + q[1], pose[2], 0, 0, pose[5] + q[5]]
        sx, sy = [float(v) for v in box.text.split()[:2]]
        out.append({'name': m.get('name'), 'x': pose[0], 'y': pose[1], 'yaw': pose[5], 'sx': sx, 'sy': sy,
                    'poly': PR.rect(pose[0], pose[1], pose[5], sx, sy)})
    return out


def pt_poly(p, eps=1e-7):
    """점 → 아주 작은 정사각 (poly_gap 이 퇴화 다각형을 '안' 으로 보는 것을 피한다)."""
    return PR.rect(p[0], p[1], 0.0, eps, eps)


def ray_poly(x0, y0, ang, poly):
    """반직선 ↔ 다각형 첫 교차 거리 (없으면 None)."""
    dx, dy = math.cos(ang), math.sin(ang)
    best = None
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-15:
            continue
        wx, wy = ax - x0, ay - y0
        t = (wx * ey - wy * ex) / den
        u = (wx * dy - wy * dx) / den
        if t >= 0 and -1e-12 <= u <= 1 + 1e-12 and (best is None or t < best):
            best = t
    return best


def ray_polys(x0, y0, ang, polys):
    ds = [d for d in (ray_poly(x0, y0, ang, p) for p in polys) if d is not None]
    return min(ds) if ds else None


# ---------------------------------------------------------------- (1) 코너 확인
def corner_faces_map(gm, d=DESIGN):
    """지도 칸에서 H1 남·북 면, V4 서·동 면, 벽 끝 (C 에서 끝나는지) 을 읽는다."""
    yE = d['lane_E_y']
    xS = d['lane_S_x']
    hx = (d['V4_x'][0] - 1.0)                                # H1 구간 (코너 서쪽 1 m)
    vy = (d['C'][1] - 1.0)                                   # V4 구간 (코너 남쪽 1 m)
    r = {}
    p = gm.march(hx, yE, -math.pi / 2, True)
    r['H1_south'] = p and p[1]
    p = gm.march(hx, yE, math.pi / 2, True)
    r['H1_north'] = p and p[1]
    p = gm.march(xS, vy, math.pi, True)
    r['V4_west'] = p and p[0]
    p = gm.march(xS, vy, 0.0, True)
    r['V4_east'] = p and p[0]
    if r['H1_south'] is not None and r['V4_west'] is not None:
        # 남벽 안쪽 칸 줄을 따라 동쪽으로 → 벽이 끝나는 x, 서벽 안쪽 칸 줄을 따라 북쪽으로 → 벽이 끝나는 y
        yin = r['H1_south'] - gm.res / 2
        xin = r['V4_west'] - gm.res / 2
        p = gm.march(hx, yin, 0.0, False)
        r['H1_south_wall_end_x'] = p and p[0]
        p = gm.march(xin, vy, math.pi / 2, False)
        r['V4_west_wall_end_y'] = p and p[1]
        r['C'] = (r['V4_west'], r['H1_south'])
        # 안쪽 코너 바로 남서 칸은 점유, 북동 칸은 빈칸이어야 한다
        cx, cy = r['C']
        r['C_cell_sw_occ'] = gm.occ_at(cx - gm.res / 2, cy - gm.res / 2)
        r['C_cell_ne_free'] = not gm.occ_at(cx + gm.res / 2, cy + gm.res / 2)
        r['C_cell_nw_free'] = not gm.occ_at(cx - gm.res / 2, cy + gm.res / 2)   # 남벽 위 = 통로
        r['C_cell_se_free'] = not gm.occ_at(cx + gm.res / 2, cy - gm.res / 2)   # 서벽 동쪽 = 통로
    return r


def corner_faces_sdf(walls, d=DESIGN):
    polys = [w['poly'] for w in walls]
    yE, xS = d['lane_E_y'], d['lane_S_x']
    hx, vy = d['V4_x'][0] - 1.0, d['C'][1] - 1.0
    r = {}
    t = ray_polys(hx, yE, -math.pi / 2, polys)
    r['H1_south'] = None if t is None else yE - t
    t = ray_polys(hx, yE, math.pi / 2, polys)
    r['H1_north'] = None if t is None else yE + t
    t = ray_polys(xS, vy, math.pi, polys)
    r['V4_west'] = None if t is None else xS - t
    t = ray_polys(xS, vy, 0.0, polys)
    r['V4_east'] = None if t is None else xS + t
    if r['H1_south'] is not None and r['V4_west'] is not None:
        r['C'] = (r['V4_west'], r['H1_south'])
        # 어떤 벽이 코너를 이루는가: C 에 면이 닿는 벽
        r['C_walls'] = sorted(w['name'] for w in walls if cpoly_gap(w['poly'], pt_poly(r['C'])) < 1e-6)
        # 남벽 동쪽 끝 / 서벽 북쪽 끝: 벽 안쪽 반 칸 선에서 동쪽·북쪽으로 벽 밖으로 나가는 지점
        eps = 0.01
        ends_x = [max(px for px, _ in w['poly']) for w in walls
                  if min(py for _, py in w['poly']) <= r['H1_south'] - eps <= max(py for _, py in w['poly'])
                  and min(px for px, _ in w['poly']) <= r['V4_west'] <= max(px for px, _ in w['poly']) + eps]
        r['H1_south_wall_end_x'] = max(ends_x) if ends_x else None
        ends_y = [max(py for _, py in w['poly']) for w in walls
                  if min(px for px, _ in w['poly']) <= r['V4_west'] - eps <= max(px for px, _ in w['poly'])
                  and min(py for _, py in w['poly']) <= r['H1_south'] <= max(py for _, py in w['poly']) + eps]
        r['V4_west_wall_end_y'] = max(ends_y) if ends_y else None
    return r


def corner_check(gm, walls, keep=None, d=DESIGN, tol=1e-6):
    fm = corner_faces_map(gm, d)
    fs = corner_faces_sdf(walls, d) if walls is not None else {}
    want = {'H1_south': d['H1_y'][0], 'H1_north': d['H1_y'][1], 'V4_west': d['V4_x'][0], 'V4_east': d['V4_x'][1],
            'H1_south_wall_end_x': d['C'][0], 'V4_west_wall_end_y': d['C'][1]}
    rows, mism = [], []
    for k, v in want.items():
        a, b = fm.get(k), fs.get(k)
        rows.append({'key': k, 'design': v, 'map': a, 'sdf': b})
        for src, x in (('map', a), ('sdf', b)):
            if src == 'sdf' and walls is None:
                continue
            if x is None or abs(x - v) > tol:
                mism.append(f'{k}: {src} {x} ≠ design {v}')
    for k in ('C_cell_sw_occ', 'C_cell_ne_free', 'C_cell_nw_free', 'C_cell_se_free'):
        if not fm.get(k):
            mism.append(f'map {k} 아님')
    # 벽이 칸 경계에 떨어지는가 (위상)
    is_x = {'H1_south': False, 'H1_north': False, 'V4_west': True, 'V4_east': True,
            'H1_south_wall_end_x': True, 'V4_west_wall_end_y': False}
    phase = {k: round((v - (gm.ox if is_x[k] else gm.oy)) / gm.res, 6) % 1.0 for k, v in want.items()}
    out = {'map_res': gm.res, 'map_origin': [gm.ox, gm.oy], 'rows': rows, 'C_map': fm.get('C'), 'C_sdf': fs.get('C'),
           'C_walls': fs.get('C_walls'), 'cell_phase_of_design_faces': phase, 'mismatch': mism}
    if keep is not None:
        out['keepout'] = keepout_near_corner(keep, d)
    return out


def keepout_near_corner(keep, d=DESIGN):
    """keepout 마스크 값 (0–100) — 코너 주변 주요 점과 통로 중앙선 띠 구간."""
    C, J = d['C'], d['J']
    pts = {'lane_E (-5.0,3.6)': (-5.0, d['lane_E_y']), 'lane_S (-3.4,2.0)': (d['lane_S_x'], 2.0),
           'H1 centre (-5.0,4.0)': (-5.0, 4.0), 'V4 centre (-3.0,2.0)': (-3.0, 2.0), 'J': (J[0], J[1]),
           'C+(0.1,0.1)': (C[0] + 0.1, C[1] + 0.1), 'P-EXIT (-3.80,2.7)': (-3.80, 2.7)}
    vals = {k: keep.val_at(*p) for k, p in pts.items()}

    def spans(xs, ys):
        """칸 중심 목록을 따라 keepout (>0) 구간 → [(시작 경계, 끝 경계, 값)]."""
        out, cur = [], None
        along_x = len(set(ys)) == 1
        for x, y in zip(xs, ys):
            v = keep.val_at(x, y) or 0
            c = x if along_x else y
            if v > 0 and cur is None:
                cur = [round(c - keep.res / 2, 3), v]
            elif v <= 0 and cur is not None:
                out.append((cur[0], round(c - keep.res / 2, 3), cur[1]))
                cur = None
        if cur is not None:
            out.append((cur[0], None, cur[1]))
        return out

    r = keep.res
    xs = np.arange(-7.0, -1.0, r) + r / 2
    ys = np.arange(0.5, 5.5, r) + r / 2
    # H1 중앙 띠 (x 방향 구간, y 4.0) 와 V4 중앙 띠 (y 방향 구간, x -3.0), 띠 폭 (y / x 방향)
    band_h = spans(list(xs), [4.0 + r / 2] * len(xs))
    band_v = spans([-3.0 + r / 2] * len(ys), list(ys))
    wy = [y for y in np.arange(3.1, 4.9, r) + r / 2 if (keep.val_at(-5.0, y) or 0) > 0]
    wx = [x for x in np.arange(-3.9, -2.1, r) + r / 2 if (keep.val_at(x, 2.0) or 0) > 0]
    # P-EXIT 후보 영역 (서벽 면 −3.9 … 남행 몸체 서쪽 면 −3.715, y 2.3–3.1) 의 keepout 칸 수
    n_exit = sum(1 for x in np.arange(-3.9, -3.715, r) + r / 2 for y in np.arange(2.3, 3.1, r) + r / 2
                 if (keep.val_at(x, y) or 0) > 0)
    return {'values': vals, 'H1_band_x_spans@y4.0': band_h, 'V4_band_y_spans@x-3.0': band_v,
            'H1_band_y': [round(min(wy) - r / 2, 3), round(max(wy) + r / 2, 3)] if wy else None,
            'V4_band_x': [round(min(wx) - r / 2, 3), round(max(wx) + r / 2, 3)] if wx else None,
            'P_EXIT_region_keepout_cells': n_exit}


# ---------------------------------------------------------------- (2) 가림 ray-cast
def lidar_origin(pose, name):
    L = LIDARS[name]
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * L['xy'][0] - s * L['xy'][1], y + s * L['xy'][0] + c * L['xy'][1], yaw + L['yaw']


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def post_hits(gm, pose, post_poly, name, n_beams=SIM_BEAMS, half_fov=SIM_HALF_FOV,
              rmin=RANGE_MIN, rmax=RANGE_MAX, walls=None):
    """라이다 name 의 빔 중 기둥에 먼저 맞는 것 → [(range_from_lidar, range_from_base, hx, hy)].
    가리는 것: 지도 점유 칸 (gm) 또는 walls (다각형 목록, 주면 지도 대신). 기둥이 걸친 각도 안의 빔만 쏜다."""
    lx, ly, lyaw = lidar_origin(pose, name)
    ac = math.atan2(sum(p[1] for p in post_poly) / len(post_poly) - ly, sum(p[0] for p in post_poly) / len(post_poly) - lx)
    rel = [_wrap(math.atan2(py - ly, px - lx) - ac) for px, py in post_poly]
    lo, hi = min(rel) - 1e-9, max(rel) + 1e-9
    inc = 2 * half_fov / (n_beams - 1)
    k = np.arange(n_beams)
    beam = lyaw - half_fov + k * inc
    d = (beam - ac + math.pi) % (2 * math.pi) - math.pi
    out = []
    for a in beam[(d >= lo) & (d <= hi)]:
        a = float(a)
        tp = ray_poly(lx, ly, a, post_poly)
        if tp is None or tp < rmin or tp > rmax:
            continue
        tw = ray_polys(lx, ly, a, walls) if walls is not None else gm.raycast(lx, ly, a, tp)
        if tw is not None and tw < tp:
            continue
        hx, hy = lx + tp * math.cos(a), ly + tp * math.sin(a)
        out.append((tp, math.hypot(hx - pose[0], hy - pose[1]), hx, hy))
    return out


def exit_post(y, size, g_lane=0.04, d=DESIGN):
    """P-EXIT 기본 자리: 남행 차선 (x -3.4) 몸체 서쪽 면에서 g_lane 서쪽에 기둥 동쪽 면."""
    face = d['lane_S_x'] - BODY_HALF - g_lane
    return {'kind': 'P-EXIT', 'x': face - size / 2, 'y': y, 'sx': size, 'sy': size, 'yaw_deg': 0.0}


def tip_post(size, d=DESIGN):
    """P-TIP 기본 자리: 45° 돌린 정사각 (꼭짓점이 동서남북). 서 꼭짓점이 V4 서벽 면 (x = C.x),
    남 꼭짓점이 H1 남벽 면 (y = C.y) 에 닿는다 — 안쪽 코너에 끼운 기둥, 남서 면이 코너를 비스듬히 가린다."""
    hd = size / math.sqrt(2)
    c = d['C']
    return {'kind': 'P-TIP', 'x': c[0] + hd, 'y': c[1] + hd, 'sx': size, 'sy': size, 'yaw_deg': 45.0}


def post_poly(p):
    return PR.rect(p['x'], p['y'], math.radians(p.get('yaw_deg', 0.0)), p['sx'], p['sy'])


def lane_poses(x0=-8.0, x1=None, step=0.05, d=DESIGN):
    x1 = d['J'][0] if x1 is None else x1
    n = int(round((x1 - x0) / step))
    return [(x0 + i * step, d['lane_E_y'], 0.0) for i in range(n + 1)]


def visibility_profile(gm, poses, post, n_beams=SIM_BEAMS, half_fov=SIM_HALF_FOV, walls=None, obst_max=OBST_MAX):
    poly = post_poly(post)
    rows = []
    for pose in poses:
        r = {'pose': pose, 'd_centre': math.hypot(post['x'] - pose[0], post['y'] - pose[1])}
        for nm in LIDARS:
            h = post_hits(gm, pose, poly, nm, n_beams, half_fov, walls=walls)
            r[nm] = len(h)
            r[nm + '_rmin'] = min(x[0] for x in h) if h else None
            r[nm + '_basemin'] = min(x[1] for x in h) if h else None
        bm = [r[nm + '_basemin'] for nm in LIDARS if r[nm + '_basemin'] is not None]
        r['visible'] = bool(bm)
        r['base_rmin'] = min(bm) if bm else None
        r['marked'] = bool(bm) and min(bm) < obst_max
        rows.append(r)
    return rows


def first(rows, key, lidar=None):
    for r in rows:
        if (r[lidar] > 0) if lidar else r[key]:
            return r
    return None


def occl_summary(rows):
    def pick(r, rng_key):
        if r is None:
            return None
        return {'robot_x': round(r['pose'][0], 3), 'robot_y': round(r['pose'][1], 3),
                'd_centre': round(r['d_centre'], 3), 'range': None if r[rng_key] is None else round(r[rng_key], 3)}
    fv, fm = first(rows, 'visible'), first(rows, 'marked')
    after = rows[rows.index(fv):] if fv else []
    gaps = sum(1 for r in after if not r['visible'])
    return {'first_visible': pick(fv, 'base_rmin'), 'first_front': pick(first(rows, None, 'front'), 'front_rmin'),
            'first_rear': pick(first(rows, None, 'rear'), 'rear_rmin'), 'first_marked_lt3': pick(fm, 'base_rmin'),
            'drop_after_first_visible': gaps, 'n': len(rows)}


def at_plan(gm, post, start=DESIGN['start'], n_beams=SIM_BEAMS, half_fov=SIM_HALF_FOV, walls=None):
    r = visibility_profile(gm, [start], post, n_beams, half_fov, walls)[0]
    return {'start': start, 'visible': r['visible'], 'front': r['front'], 'rear': r['rear'],
            'base_range': None if r['base_rmin'] is None else round(r['base_rmin'], 3),
            'marked_lt3': r['marked'], 'd_centre': round(r['d_centre'], 3),
            'beyond_3m': r['d_centre'] > OBST_MAX}


# ---------------------------------------------------------------- (3) 보정 판 → 기둥 좌표
def load_calib(run_dir, ids=None, from_goal=True):
    """run_dir/rig/<id>/raw.json (또는 run_dir/<id>/raw.json) → [(id, poses Nx3 [x, y, yaw_rad])]."""
    pats = [os.path.join(run_dir, 'rig', '*', 'raw.json'), os.path.join(run_dir, '*', 'raw.json'),
            os.path.join(run_dir, 'raw.json')]
    files = []
    for p in pats:
        files = sorted(glob.glob(p))
        if files:
            break
    out = []
    for f in files:
        sid = os.path.basename(os.path.dirname(f))
        if ids and not any(re.fullmatch(i.replace('*', '.*'), sid) for i in ids):
            continue
        rec = json.load(open(f))
        ps = rec.get('poses') or []
        t0 = None
        if from_goal:
            ts = [x['t'] for x in rec.get('status', []) if x.get('s') == 'RECEIVED_GOAL']
            t0 = min(ts) if ts else None
        arr = np.array([[p[1], p[2], math.radians(p[3])] for p in ps if t0 is None or p[0] >= t0], float)
        if len(arr):
            out.append((sid, arr))
    return out


def thin(arr, dpos=0.003, dyaw=math.radians(0.3)):
    keep = [0]
    for i in range(1, len(arr)):
        a, b = arr[keep[-1]], arr[i]
        if math.hypot(b[0] - a[0], b[1] - a[1]) >= dpos or abs(_wrap(b[2] - a[2])) >= dyaw:
            keep.append(i)
    if keep[-1] != len(arr) - 1:
        keep.append(len(arr) - 1)
    return arr[keep]


def near(arr, pt, r):
    return arr[np.hypot(arr[:, 0] - pt[0], arr[:, 1] - pt[1]) <= r]


_BODY_LOCAL = np.array([[BODY_HALF, BODY_HALF], [-BODY_HALF, BODY_HALF], [-BODY_HALF, -BODY_HALF], [BODY_HALF, -BODY_HALF]])


def body_vertices(poses):
    """poses (N, 3) → 몸체 네 꼭짓점 (N, 4, 2), 반시계."""
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    lx, ly = _BODY_LOCAL[None, :, 0], _BODY_LOCAL[None, :, 1]
    return np.stack([poses[:, 0:1] + c * lx - s * ly, poses[:, 1:2] + s * lx + c * ly], axis=2)


def _pt_seg(px, py, ax, ay, bx, by):
    ex, ey = bx - ax, by - ay
    L = ex * ex + ey * ey
    t = np.clip(((px - ax) * ex + (py - ay) * ey) / np.where(L == 0, 1, L), 0.0, 1.0)
    return np.hypot(px - ax - t * ex, py - ay - t * ey)


def gaps_vec(poses, poly):
    """자세마다 몸체 ↔ 볼록 다각형 거리 (N,). 겹치거나 닿으면 0 — PR.poly_gap 의 벡터판."""
    if len(poses) == 0:
        return np.zeros(0)
    B = body_vertices(np.asarray(poses, float))                 # (N, 4, 2)
    P = np.asarray(poly, float)                                 # (M, 2)
    M = len(P)
    Pn = np.roll(P, -1, axis=0)
    Bn = np.roll(B, -1, axis=1)
    # 몸체 꼭짓점 → 기둥 변 (N, 4, M), 기둥 꼭짓점 → 몸체 변 (N, M, 4)
    d1 = _pt_seg(B[:, :, None, 0], B[:, :, None, 1], P[None, None, :, 0], P[None, None, :, 1],
                 Pn[None, None, :, 0], Pn[None, None, :, 1]).min(axis=(1, 2))
    d2 = _pt_seg(P[None, :, None, 0], P[None, :, None, 1], B[:, None, :, 0], B[:, None, :, 1],
                 Bn[:, None, :, 0], Bn[:, None, :, 1]).min(axis=(1, 2))
    d = np.minimum(d1, d2)
    # 분리축 (SAT): 몸체 두 축 + 기둥 변 법선. 어느 한 축에서라도 떨어져 있으면 겹치지 않음
    sep = np.zeros(len(B), bool)
    c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
    axes = [np.stack([c, s], 1), np.stack([-s, c], 1)]
    for k in range(M):
        ex, ey = Pn[k] - P[k]
        n = math.hypot(ex, ey)
        if n > 0:
            axes.append(np.tile([-ey / n, ex / n], (len(B), 1)))
    for ax in axes:
        pb = np.einsum('nvk,nk->nv', B, ax)
        pp = P @ ax.T                                           # (M, N)
        sep |= (pb.max(1) < pp.min(0)) | (pp.max(0) < pb.min(1))
    return np.where(sep, d, 0.0)


def _sat_overlap(A, B):
    for P in (A, B):
        for k in range(len(P)):
            ex, ey = P[(k + 1) % len(P)][0] - P[k][0], P[(k + 1) % len(P)][1] - P[k][1]
            pa = [-ey * x + ex * y for x, y in A]
            pb = [-ey * x + ex * y for x, y in B]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def cpoly_gap(A, B):
    """볼록 다각형 거리. PR.poly_gap 은 꼭짓점 포함만 보아 십자로 관통한 겹침 (꼭짓점이 서로 밖) 을
    양수로 돌려준다 — 겹침 판정을 분리축으로 바꾼 판."""
    return 0.0 if _sat_overlap(A, B) else PR.poly_gap(A, B)


def env_gap(poses, poly):
    """휩쓸린 몸체 (poses 각각 0.63 정사각) ↔ 다각형 최소 거리. 겹치면 0. 자세가 없으면 inf."""
    if len(poses) == 0:
        return float('inf')
    return float(gaps_vec(poses, poly).min())


def _post_at(base, e, t):
    q = dict(base)
    q['x'] = base['x'] + e[0] * t
    q['y'] = base['y'] + e[1] * t
    return q


def touch_t(poses, base, e, t_lo=-0.5, t_hi=1.5, tol=5e-5, step=0.01):
    """기둥을 e 방향 (몸체 쪽) 으로 t 만큼 옮길 때 **처음** 닿는 t. gap(t_lo) > 0 이어야 한다.
    step 간격으로 걸어 처음 0 이 되는 칸을 찾고 그 안에서 이분 (몸체를 지나 반대쪽에서 다시 떨어지는 것과 구분)."""
    if env_gap(poses, post_poly(_post_at(base, e, t_lo))) <= 0:
        return None
    t = t_lo
    while True:
        tn = min(t + step, t_hi)
        if env_gap(poses, post_poly(_post_at(base, e, tn))) <= 0:
            t_lo, t_hi = t, tn
            break
        if tn >= t_hi:
            return float('inf')
        t = tn
    while t_hi - t_lo > tol:
        m = (t_lo + t_hi) / 2
        if env_gap(poses, post_poly(_post_at(base, e, m))) > 0:
            t_lo = m
        else:
            t_hi = m
    return t_lo


def place_post(poses, base, e, g_nom, t_lo=-0.5, t_hi=1.5, tol=5e-5, tt=None):
    """base 자리 (P-EXIT: 서벽에 붙임, P-TIP: 꼭짓점이 C) 에서 e 방향으로 옮겨 휩쓸린 몸체까지 g_nom 이 되는 기둥."""
    if tt is None:
        tt = touch_t(poses, base, e, t_lo, t_hi, tol)
    if tt is None or tt == float('inf'):
        return None
    if g_nom < 0:
        t = tt - g_nom
    else:
        lo, hi = t_lo, tt
        if env_gap(poses, post_poly(_post_at(base, e, lo))) < g_nom:
            t = None                                # 범위 안에서 그만큼 떨어질 수 없다
        else:
            while hi - lo > tol:
                m = (lo + hi) / 2
                if env_gap(poses, post_poly(_post_at(base, e, m))) >= g_nom:
                    lo = m
                else:
                    hi = m
            t = lo
    if t is None:
        return None
    p = _post_at(base, e, t)
    p['t'] = t
    p['t_touch'] = tt
    p['gap_euclid'] = env_gap(poses, post_poly(p))
    p['gap_dir'] = tt - t
    return p


def envelope_report(shots, d=DESIGN, walls=None, radius=2.0):
    C = d['C']
    rep = []
    cpt = pt_poly(C)
    for sid, arr in shots:
        a = near(arr, C, radius)
        r = {'id': sid, 'n_near': int(len(a))}
        if len(a):
            r['gap_to_C_cm'] = round(100 * env_gap(a, cpt), 2)
            if walls is not None:
                wb = [w for w in walls if w['name'] in (d.get('_C_walls') or [])]
                if wb:
                    r['gap_to_corner_walls_cm'] = round(100 * min(env_gap(a, w['poly']) for w in wb), 2)
        rep.append(r)
    return rep


def place_all(shots, gnoms, exit_ys, exit_sizes, tip_sizes, h=0.8, d=DESIGN, walls=None, gm=None, radius=2.5):
    C = d['C']
    allp = np.concatenate([near(thin(a), C, radius) for _, a in shots]) if shots else np.zeros((0, 3))
    per = [(sid, near(thin(a), C, radius)) for sid, a in shots]
    posts = []
    specs = []
    for y in exit_ys:
        for s in exit_sizes:
            base = {'kind': 'P-EXIT', 'x': d['V4_x'][0] + s / 2, 'y': y, 'sx': s, 'sy': s, 'yaw_deg': 0.0}
            specs.append((f'PEXIT_{int(round(s * 100))}x{int(round(s * 100))}_y{int(round(y * 100)):03d}', base, (1.0, 0.0)))
    for s in tip_sizes:
        u = (1 / math.sqrt(2), 1 / math.sqrt(2))
        base = tip_post(s, d)
        specs.append((f'PTIP_{int(round(s * 100))}x{int(round(s * 100))}_r45', base, u))
    for name, base, e in specs:
        def band(a):
            """기둥 중심이 base − 0.5 e … base + 1.5 e (touch_t 범위) 를 지날 때 0.3 m 안으로 올 수 있는 자세만."""
            reach = BODY_R + math.hypot(base['sx'], base['sy']) / 2 + 0.3
            rel = a[:, :2] - np.array((base['x'] - 0.5 * e[0], base['y'] - 0.5 * e[1]))
            tp = np.clip(rel @ np.array(e), 0.0, 2.0)
            return a[np.hypot(rel[:, 0] - tp * e[0], rel[:, 1] - tp * e[1]) <= reach]
        allp_s = band(allp)
        g_flush = env_gap(allp, post_poly(base))
        # 판별 닿는 t 는 g 와 무관 → 기둥 종류마다 한 번. 합친 궤적이 먼저 닿으므로 그 직전부터 걷는다
        tt_all = touch_t(allp_s, base, e)
        shot_t = []
        for sid, a in per:
            a = band(a)
            ok = len(a) and tt_all not in (None, float('inf'))
            tt = touch_t(a, base, e, t_lo=tt_all - 1e-3) if ok else None
            shot_t.append(None if tt in (None, float('inf')) else tt)
        for g in gnoms:
            p = place_post(allp_s, base, e, g, tt=tt_all)
            row = {'id': f"{name}_g{'m' if g < 0 else 'p'}{abs(int(round(g * 1000))):03d}", 'kind': base['kind'],
                   'g_nom': g, 'sx': base['sx'], 'sy': base['sy'], 'yaw_deg': base['yaw_deg'], 'h': h,
                   'g_max_without_wall_cm': round(100 * g_flush, 2)}
            if p is None:
                row['error'] = '자리 없음 (벽에 붙여도 g_nom 보다 가깝다, 또는 범위 밖)'
                posts.append(row)
                continue
            row.update({'x': round(p['x'], 4), 'y': round(p['y'], 4),
                        'gap_euclid_cm': round(100 * p['gap_euclid'], 2), 'gap_dir_cm': round(100 * p['gap_dir'], 2),
                        'shift_from_base_m': round(p['t'], 4)})
            # 판별 방향 간격: 그 판 혼자의 닿는 t − 이 기둥의 t (양수 = 떨어짐)
            row['per_shot_dir_cm'] = [None if tt is None else round(100 * (tt - p['t']), 2) for tt in shot_t]
            if walls is not None:
                row['wall_gap_cm'] = round(100 * min(cpoly_gap(post_poly(p), w['poly']) for w in walls), 2)
                # 0 은 '붙음' 일 수도 있다 — 1 mm 줄인 기둥이 그래도 벽에 닿으면 벽 안으로 파고든 것
                shrunk = dict(p, sx=p['sx'] - 0.002, sy=p['sy'] - 0.002)
                row['wall_overlap'] = min(cpoly_gap(post_poly(shrunk), w['poly']) for w in walls) == 0.0
            if gm is not None:
                poly = post_poly(p)
                if base['kind'] == 'P-EXIT':
                    face = p['x'] + p['sx'] / 2                      # 동쪽 면 (몸체 쪽)
                    row['face_x_cell_phase'] = round(((face - gm.ox) / gm.res) % 1.0, 3)
                else:
                    vx = max(q[0] for q in poly)
                    vy = max(q[1] for q in poly)
                    row['ne_vertex_cell_phase'] = [round(((vx - gm.ox) / gm.res) % 1.0, 3),
                                                   round(((vy - gm.oy) / gm.res) % 1.0, 3)]
            posts.append(row)
    meta = {'n_shots': len(shots), 'shot_ids': [s for s, _ in shots], 'n_poses_near_C': int(len(allp)),
            'radius_m': radius}
    return meta, posts


# ---------------------------------------------------------------- CLI
def _md5(p):
    return hashlib.md5(open(p, 'rb').read()).hexdigest()


def _floats(s):
    return [float(x) for x in s.split(',') if x.strip()]


def cmd_check(a):
    gm = GridMap.load(a.map)
    keep = GridMap.load(a.keepout) if a.keepout else None
    walls = sdf_walls(a.world) if a.world else None
    r = corner_check(gm, walls, keep)
    print(f"지도 {a.map} res {gm.res} origin ({gm.ox}, {gm.oy})  world {a.world}")
    print('| 항목 | 설계 | 지도 | SDF |\n|---|---|---|---|')
    for row in r['rows']:
        print(f"| {row['key']} | {row['design']} | {row['map']} | {row['sdf']} |")
    print(f"C 지도 {r['C_map']}  C SDF {r['C_sdf']}  코너 벽 {r['C_walls']}")
    print(f"설계 면의 0.05 칸 위상 (0 = 칸 경계): {r['cell_phase_of_design_faces']}")
    if keep is not None:
        k = r['keepout']
        print(f"keepout 값: {k['values']}")
        print(f"keepout H1 띠 y {k['H1_band_y']}, x 구간 (y 4.0): {k['H1_band_x_spans@y4.0']}")
        print(f"keepout V4 띠 x {k['V4_band_x']}, y 구간 (x -3.0): {k['V4_band_y_spans@x-3.0']}")
        print(f"P-EXIT 영역 keepout 칸 {k['P_EXIT_region_keepout_cells']}")
    print('불일치: ' + ('; '.join(r['mismatch']) if r['mismatch'] else '없음'))
    return r


def cmd_occl(a):
    gm = GridMap.load(a.map)
    walls = sdf_walls(a.world) if (a.walls == 'sdf') else None
    posts = []
    for y in _floats(a.exit_y):
        for s in _floats(a.exit_size):
            p = exit_post(y, s, a.g_lane)
            p['id'] = f"PEXIT_{int(round(s * 100))}_y{y:.2f}"
            posts.append(p)
    for s in _floats(a.tip_size):
        p = tip_post(s)
        p['id'] = f"PTIP_{int(round(s * 100))}_r45"
        posts.append(p)
    trajs = [('lane y3.6', lane_poses(a.x0, None, a.step))]
    if a.traj:
        for sid, arr in load_calib(a.traj, a.ids.split(',') if a.ids else None):
            arr = arr[arr[:, 0] <= DESIGN['J'][0] + 1.0]
            arr = arr[np.hypot(arr[:, 0] - DESIGN['C'][0], arr[:, 1] - DESIGN['C'][1]) <= 4.0]
            trajs.append((sid, [tuple(x) for x in thin(arr, 0.02, math.radians(2))]))
    res = {'beams': [], 'walls': a.walls}
    beam_sets = [('sim541', SIM_BEAMS, SIM_HALF_FOV)]
    if a.fine:
        beam_sets.append(('fine0.05deg', int(round(2 * math.degrees(SIM_HALF_FOV) / 0.05)) + 1, SIM_HALF_FOV))
    if a.field_fov:
        beam_sets.append(('fov275', SIM_BEAMS, math.radians(137.5)))
    print(f"lidar 2D ray-cast, 가림 = {'SDF 벽' if walls else '지도 점유 칸'}; "
          f"marked = base_link 에서 < {OBST_MAX} m (global obstacle_max_range)")
    print('| 기둥 | 중심 | 빔 | 궤적 | 처음 보임 x (거리 중심/점) | 앞 처음 x | 뒤 처음 x | 처음 칠함 x (중심) | 이후 끊김 | 계획 시점 (출발 -6.5) |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for p in posts:
        for bn, nb, hf in beam_sets:
            ap_ = at_plan(gm, p, n_beams=nb, half_fov=hf, walls=walls)
            for tn, poses in trajs:
                rows = visibility_profile(gm, poses, p, nb, hf, walls)
                s = occl_summary(rows)
                res['beams'].append({'post': p, 'beams': bn, 'traj': tn, 'summary': s, 'at_plan': ap_})
                fv, ff, fr, fm = s['first_visible'], s['first_front'], s['first_rear'], s['first_marked_lt3']
                f = (lambda q: '-' if q is None else f"{q['robot_x']}")
                fvs = '-' if fv is None else '%s (%s/%s)' % (fv['robot_x'], fv['d_centre'], fv['range'])
                fms = '-' if fm is None else '%s (%s)' % (fm['robot_x'], fm['d_centre'])
                print(f"| {p['id']} | ({p['x']:.3f}, {p['y']:.3f}) | {bn} | {tn} | {fvs} | "
                      f"{f(ff)} | {f(fr)} | {fms} | {s['drop_after_first_visible']} | "
                      f"{'보임' if ap_['visible'] else '안 보임'} d {ap_['d_centre']} {'>3' if ap_['beyond_3m'] else '<3'}"
                      f"{' 칠함' if ap_['marked_lt3'] else ''} |")
    if a.json:
        json.dump(res, open(a.json, 'w'), ensure_ascii=False, indent=1, default=float)
    return res


def cmd_place(a):
    import yaml
    gm = GridMap.load(a.map)
    walls = sdf_walls(a.world) if a.world else None
    shots = load_calib(a.calib, a.ids.split(',') if a.ids else None, from_goal=not a.all_poses)
    if not shots:
        sys.exit(f'보정 판 raw.json 없음: {a.calib}')
    d = dict(DESIGN)
    if walls is not None:
        d['_C_walls'] = corner_faces_sdf(walls).get('C_walls')
    env = envelope_report(shots, d, walls)
    meta, posts = place_all(shots, _floats(a.gnom), _floats(a.exit_y), _floats(a.exit_size), _floats(a.tip_size),
                            a.h, d, walls, gm, a.radius)
    meta.update({'calib': os.path.abspath(a.calib), 'map': os.path.abspath(a.map),
                 'corner_geom_md5': _md5(os.path.abspath(__file__)),
                 'g_nom_def': 'g>=0 유클리드 최소 거리, g<0 닿는 자리에서 e 방향 |g| 침투',
                 'envelope': env})
    print('| 판 | 코너 근처 자세 | C 까지 몸체 간격 cm | 코너 벽까지 cm |\n|---|---|---|---|')
    for r in env:
        print(f"| {r['id']} | {r['n_near']} | {r.get('gap_to_C_cm')} | {r.get('gap_to_corner_walls_cm')} |")
    print('| id | x | y | g_nom | 유클리드 cm | 방향 cm | 판별 방향 cm | 벽 cm | 위상 |\n|---|---|---|---|---|---|---|---|---|')
    for p in posts:
        if 'error' in p:
            print(f"| {p['id']} | - | - | {p['g_nom']} | {p['error']} (벽에 붙였을 때 {p['g_max_without_wall_cm']}) | | | | |")
            continue
        print(f"| {p['id']} | {p['x']} | {p['y']} | {p['g_nom']} | {p['gap_euclid_cm']} | {p['gap_dir_cm']} | "
              f"{p['per_shot_dir_cm']} | {p.get('wall_gap_cm')}{' 파고듦' if p.get('wall_overlap') else ''} | "
              f"{p.get('face_x_cell_phase', p.get('ne_vertex_cell_phase'))} |")
    if a.out:
        with open(a.out, 'w') as f:
            f.write(f"# corner_geom.py place — {os.path.abspath(a.calib)} ({meta['n_shots']} 판)\n")
            f.write('# 기둥 좌표는 map == gz world (MAP_OFFSET 0 0). yaw_deg, h 는 gz 상자 그대로.\n')
            yaml.safe_dump({'meta': meta, 'posts': posts}, f, allow_unicode=True, sort_keys=False, default_flow_style=None)
        print(f'→ {a.out}')
    return meta, posts


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)

    def common(p):
        p.add_argument('--map', default=DEF_MAP)
        p.add_argument('--world', default=DEF_WORLD)

    p = sub.add_parser('check', help='(1) 코너 좌표 확인')
    common(p)
    p.add_argument('--keepout', default=DEF_KEEPOUT)
    p = sub.add_parser('occl', help='(2) 가림 ray-cast')
    common(p)
    p.add_argument('--walls', choices=('map', 'sdf'), default='map')
    p.add_argument('--exit-y', default='2.4,2.5,2.6,2.7,2.8,2.9,3.0')
    p.add_argument('--exit-size', default='0.10,0.05')
    p.add_argument('--tip-size', default='0.07,0.10')
    p.add_argument('--g-lane', type=float, default=0.04, help='P-EXIT 동쪽 면 = 남행 차선 몸체 서쪽 면 − g_lane')
    p.add_argument('--x0', type=float, default=-8.0)
    p.add_argument('--step', type=float, default=0.05)
    p.add_argument('--traj', default='', help='보정 판 디렉터리 (참값 자세 궤적도 계산)')
    p.add_argument('--ids', default='')
    p.add_argument('--fine', action='store_true', help='0.05° 빔으로도 (기하 가림만 보기)')
    p.add_argument('--field-fov', action='store_true', help='FOV 275° 로도')
    p.add_argument('--json', default='')
    p = sub.add_parser('place', help='(3) g_nom → 기둥 좌표')
    common(p)
    p.add_argument('--calib', required=True)
    p.add_argument('--ids', default='', help='쉼표 구분, * 허용')
    p.add_argument('--gnom', default='-0.04,-0.01,0.02,0.05')
    p.add_argument('--exit-y', default='2.7')
    p.add_argument('--exit-size', default='0.10,0.05')
    p.add_argument('--tip-size', default='0.10,0.07')
    p.add_argument('--h', type=float, default=0.8)
    p.add_argument('--radius', type=float, default=2.5, help='C 에서 이 거리 안 자세만')
    p.add_argument('--all-poses', action='store_true', help='RECEIVED_GOAL 이전 자세도 포함')
    p.add_argument('--out', default='')
    a = ap.parse_args(argv)
    return {'check': cmd_check, 'occl': cmd_occl, 'place': cmd_place}[a.cmd](a)


if __name__ == '__main__':
    main()
