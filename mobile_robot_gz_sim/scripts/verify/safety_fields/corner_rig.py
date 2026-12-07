#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[11-03 corner_stuck] 코너 늦은 장애물 stuck 재현 rig — 로봇 1대, amhs 기준 (지도 0.05 = 현장 global costmap 실제값,
amhs fleet, roboteq DiffDrive, SIM_SAFETY_PLC=emu, SIM_LOCALIZATION=truth).
설계: ../corner_stuck_1103/simtest.md §1–2 (P1·P2·P6·P7·P8), README.md.

현장 상황 (사용자): 코너에서 작은 장애물이 1–2 px 빠진 채 global plan 이 만들어졌다. 지나갈 때는 장애물이 costmap 에
  다 찍혔고 path_validator 는 충돌 없음. **global costmap (0.05)** 에서 footprint 가 장애물과 1–2 칸 겹쳐 보였고
  실측 간격은 약 4 cm, PLC STO 없음 → stuck.

판(shot) 하나 = case 한 줄 (repeat 이면 여러 판). 판 순서는 --seed 로 섞는다 (B1 A2 순서 교란).
  1. CPU 확인 → staging 순간이동 (maneuver_rig.Rig.teleport: gz set_pose + initialpose + costmap clear) → 참값·TF 확인
  2. 앞 판이 stale 표시면 (기둥 치운 뒤 lethal 이 남음) 새 costmap 으로 다시 확인 → 남아 있으면 INVALID_STALE (건너뜀)
  3. set_area (normal → 1, narrow → 0) → PLC case 확인 (proximity_rig 와 같은 기대값)
  4. 기록 시작 (ProxRig 기록 전부 + /truth_pose + 가시성 probe) → appear=start 기둥 생성 → settle
     ※ start 기둥을 순간이동 **뒤에** 놓는 이유: (a) 순간이동이 costmap 을 비우므로 그 전에 놓으면 앞 판 끝 위치
       (흔히 기둥 바로 옆) 에서 가까이 찍힌 표시가 지워졌다 다시 찍히는 과정이 섞인다. 뒤에 놓으면 costmap 에는
       "staging 에서 보이는 만큼" 만 들어간다 = 현장의 "계획할 때 안 보였다" 조건. (b) 앞 판 끝 위치가 기둥 자리면
       로봇과 겹쳐 생성돼 gz 가 로봇을 밀어낸다.
  5. odom↔참값 yaw, map(TF)↔참값 차이 기록 → route 를 NavigateThroughPoses 하나로 (현장 BT, bt='') 발송, cap 까지
     appear 스레드: after_plan:<s> (첫 /plan + s 초), trigger_d:<m> (참값 로봇 중심 ↔ 기둥 중심 ≤ m) — 세계 고정 좌표
  6. 끝: 기둥 제거 → set_area(1) → 두 costmap clear → 기둥 사각형 + 1 칸에 lethal 이 없는지 확인 (없을 때까지 3 번),
     남으면 다음 판을 INVALID_STALE 후보로 표시
  7. 지표 (corner_metrics, raw.json 으로 다시 계산 가능한 순수 함수) → shot.json, raw.json, summary.jsonl

가시성 probe (~5 Hz): 최신 global/local costmap 에서 기둥 사각형 + 1 칸 안 LETHAL(254) 칸 수, 기둥별.
  ※ 253 이 아니라 254 를 세는 이유: inflation 이 inscribed 반경 (global 0.335) 안을 전부 253 으로 칠한다.
    P-EXIT 는 벽에서 3.5–9.5 cm 라 기둥 사각형 전체가 벽 inflation 253 이다 → 253 기준이면 기둥이 없어도 "보임".
    (--vis-thresh 253 으로 바꿀 수 있다.)
  ※ 지도 벽 칸 (정적 지도 occupied 에서 칸 반 + 2.5 cm 안) 은 세지 않는다 — 벽 표시를 기둥으로 잘못 세지 않게.
    global 은 판 시작 (기둥 생성 전) 에 이미 lethal 인 칸도 뺀다 (keepout 등).
  사용자 지표: **padding 포함 global footprint** (NP:1683-1684, x +0.32/−0.315, y ±0.315, padding 0.02 → ±0.335/+0.34)
    를 참값 자세에 놓고, 그 다각형과 면적이 겹치는 global LETHAL 칸 수 (RViz 에서 보이는 "겹친 칸"). 전체 / 기둥 영역 둘 다.

case 형식 (yaml 목록, 좌표는 map = gz world, grid34 MAP_OFFSET 0 0):
  - id: S2_OCC_g002
    staging: [-6.5, 3.6, 0]                         # map x, y, yaw 도
    route: [[-3.0, 4.0, -90], [-3.4, 1.4, -90]]     # NavigateThroughPoses 한 번 (현장 BT)
    cap: 180
    area: normal                                    # normal | narrow
    repeat: 1
    posts:
      - {name: P-EXIT, x: -3.785, y: 2.7, sx: 0.10, sy: 0.10, yaw_deg: 0, h: 0.8, appear: start}
        # appear: start | after_plan:<s> | trigger_d:<m>

    source install/setup.bash; ROS_DOMAIN_ID=43 python3 corner_rig.py --cases corner_cases_s1s2.yaml --out $O/rig --seed 7
    python3 corner_rig.py --cases corner_cases_s1s2.yaml --seed 7 --dry-run      # 판 순서만 (ROS 불필요)
    python3 corner_rig.py --summarize $O/rig
    python3 corner_rig.py --recompute $O/rig                                   # raw.json → 지표 다시 (ROS 불필요)
    python3 corner_rig.py --envelope $O_S1/rig                                 # S1 궤적 → g_nom 기둥 자리 (ROS 불필요)
"""
import argparse
import bisect
import datetime
import json
import math
import os
import random
import re
import subprocess
import sys
import threading
import time
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'mppi_recovery'))
import proximity_rig as P  # noqa: E402  (ROS 없이 import 된다 — 기하·shot_metrics)

DEFAULT_MAP = os.path.join(PKG, 'maps', 'net_grid34.yaml')
LETHAL = 254
FP_NP = [(0.32, 0.315), (0.32, -0.315), (-0.315, -0.315), (-0.315, 0.315)]   # NP:1683 global footprint
G_PAD = 0.02                                                                    # NP:1684 footprint_padding
STUCK_GAP = 0.06          # stuck_beside: 끝 기둥 간격 ≤ 6 cm
STALE_WALL_R = 0.055      # [11-04] stale 확인 벽 제외 반경 — wall_2 면 (y 3.10) 이 0.05 격자선 위라 라이다가 벽 바로 옆 칸 (row 183) 을 칠한다.
                          #   벽 옆에 멈춘 판마다 clear 해도 다시 칠해져 기둥 잔여로 잘못 셌다 (S5 25 판 INVALID_STALE). 기둥 고유 칸 (벽에서 7.5 cm+) 은 그대로 센다.
STALL_PREFIX_MIN_S = 20.0  # [11-04] FULL_PREFIX: stall 앞부분 (STO·protective·PAUSED 전) 최소 길이
STALE_ABORT_N = 3          # [11-03 S5] INVALID_STALE 연속 판 수 → rig 중단
STUCK_STILL_S = 30.0      # stuck_beside: 끝에서 30 s 이상 정지
BLIND_STILL_S = 10.0      # blind_global: 끝 정지 구간이 10 s 이상일 때만 본다
BLIND_FRAC = 0.5          # blind_global: 끝 정지 구간 probe 표본 중 (local > 0, global == 0) 비율
STILL_EPS = 0.01          # 정지 판정 이동량 (m)
ENV_KEYS = ('SIM_LIDAR_NOISE', 'SIM_LIDAR_RES', 'SIM_SAFETY_PLC', 'SIM_LOCALIZATION', 'SIM_NAV2_OVERLAY', 'MAP', 'MASK', 'ROS_DOMAIN_ID')


# ============================================================ 순수 기하 (단위 시험 대상)

def pad(fp, p):
    """Nav2 padFootprint: 각 꼭짓점을 부호 방향으로 p 만큼 (sign(0) = 0)."""
    def sg(v):
        return 1.0 if v > 0 else (-1.0 if v < 0 else 0.0)
    return [(x + sg(x) * p, y + sg(y) * p) for x, y in fp]


FP_G = pad(FP_NP, G_PAD)


def place(fp, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in fp]


def xf(points, T):
    """점 목록을 변환 T = (tx, ty, yaw) 로 (p' = R p + t)."""
    tx, ty, yaw = T
    c, s = math.cos(yaw), math.sin(yaw)
    return [(tx + c * x - s * y, ty + s * x + c * y) for x, y in points]


def xf_inv(p, T):
    tx, ty, yaw = T
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = p[0] - tx, p[1] - ty
    return c * dx + s * dy, -s * dx + c * dy


def norm_post(p):
    """기둥 dict 기본값 채우기."""
    q = dict(p)
    q.setdefault('name', 'post')
    q['x'], q['y'] = float(q.get('x', 0.0)), float(q.get('y', 0.0))   # on_path 는 생성 때 계획 경로에서 정한다
    q['sx'], q['sy'] = float(q.get('sx', 0.10)), float(q.get('sy', 0.10))
    q['yaw_deg'] = float(q.get('yaw_deg', 0.0))
    q['h'] = float(q.get('h', 0.8))
    q['appear'] = str(q.get('appear', 'start'))
    parse_appear(q['appear'])
    return q


def post_rect(p, margin=0.0):
    return P.rect(p['x'], p['y'], math.radians(p['yaw_deg']), p['sx'] + 2 * margin, p['sy'] + 2 * margin)


def body_poly(pose):
    return P.rect(pose[0], pose[1], pose[2], 2 * P.BODY_HALF, 2 * P.BODY_HALF)


def post_gap(pose, post):
    """몸체 (0.63 정사각, 참값) ↔ 기둥 사각형 최소 거리 (m). 겹치면 0."""
    return P.poly_gap(body_poly(pose), post_rect(post))


def _area(poly):
    return 0.5 * sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1]
                     for i in range(len(poly)))


def clip_area(subj, clip):
    """볼록 다각형 clip 으로 subj 를 자른 넓이 (Sutherland–Hodgman). 방향은 상관없다."""
    out = clip_poly(subj, clip)
    return abs(_area(out)) if len(out) >= 3 else 0.0


def clip_poly(subj, clip):
    """볼록 다각형 clip 안에 드는 subj 부분 (꼭짓점 목록)."""
    if _area(clip) < 0:
        clip = clip[::-1]
    out = list(subj)
    for i in range(len(clip)):
        a, b = clip[i], clip[(i + 1) % len(clip)]
        inp, out = out, []
        if not inp:
            break

        def side(p):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])

        def inter(p, q):
            sp, sq = side(p), side(q)
            t = sp / (sp - sq)
            return (p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))
        for j in range(len(inp)):
            p, q = inp[j], inp[(j + 1) % len(inp)]
            if side(q) >= 0:
                if side(p) < 0:
                    out.append(inter(p, q))
                out.append(q)
            elif side(p) >= 0:
                out.append(inter(p, q))
    return out


def grid_from_msg(m):
    """nav2_msgs/Costmap → 순수 dict (data 는 복사하지 않는다)."""
    md = m.metadata
    return {'res': md.resolution, 'ox': md.origin.position.x, 'oy': md.origin.position.y,
            'nx': md.size_x, 'ny': md.size_y, 'data': m.data, 'frame': m.header.frame_id}


def cell_poly(g, i, j):
    x0, y0, r = g['ox'] + i * g['res'], g['oy'] + j * g['res'], g['res']
    return [(x0, y0), (x0 + r, y0), (x0 + r, y0 + r), (x0, y0 + r)]


def cells_overlapping(g, poly, eps=1e-9, keep=None):
    """poly (costmap 좌표계) 와 면적이 겹치는 칸 (i, j) 목록. keep(i, j) 가 False 인 칸은 넓이 계산 전에 건너뛴다."""
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    r = g['res']
    i0, i1 = max(0, int(math.floor((min(xs) - g['ox']) / r))), min(g['nx'] - 1, int(math.floor((max(xs) - g['ox']) / r)))
    j0, j1 = max(0, int(math.floor((min(ys) - g['oy']) / r))), min(g['ny'] - 1, int(math.floor((max(ys) - g['oy']) / r)))
    out = []
    for j in range(j0, j1 + 1):
        for i in range(i0, i1 + 1):
            if (keep is None or keep(i, j)) and clip_area(cell_poly(g, i, j), poly) > eps:
                out.append((i, j))
    return out


def lethal_cells(g, poly, thresh=LETHAL, exclude=None):
    """poly 와 면적이 겹치는 칸 중 비용 ≥ thresh 이고 exclude(i, j) 가 아닌 칸 목록."""
    nx, d = g['nx'], g['data']
    return cells_overlapping(g, poly, keep=lambda i, j: d[j * nx + i] >= thresh and not (exclude and exclude(i, j)))


def fp_overlap(g, pose, regions=None, thresh=LETHAL, exclude=None, fp=None, post_exclude=None):
    """사용자 지표: padding 포함 global footprint (pose 는 costmap 좌표계) 와 면적이 겹치는 LETHAL 칸 수.
    all = 전체 (벽 포함), post = regions (기둥 사각형 + 1 칸, costmap 좌표계 다각형 목록) 와도 겹치는 칸.
    post_exclude(i, j) 가 True 인 칸 (지도 벽 칸) 은 post 에서 뺀다 — 기둥 + 1 칸 영역이 벽 칸에 걸쳐도 벽을 기둥으로 세지 않게."""
    cells = lethal_cells(g, place(fp or FP_G, pose), thresh, exclude)
    n_post = 0
    if regions:
        for i, j in cells:
            if post_exclude is not None and post_exclude(i, j):
                continue
            cp = cell_poly(g, i, j)
            if any(clip_area(cp, rg) > 1e-9 for rg in regions):
                n_post += 1
    return {'all': len(cells), 'post': n_post}


class StaticMap:
    """정적 지도 (yaml + P5 pgm). 벽 칸 제외와 몸체↔벽 간격에 쓴다."""

    def __init__(self, yaml_path):
        import yaml
        y = yaml.safe_load(open(yaml_path))
        self.res = float(y['resolution'])
        self.ox, self.oy = float(y['origin'][0]), float(y['origin'][1])
        img = y['image'] if os.path.isabs(y['image']) else os.path.join(os.path.dirname(yaml_path), y['image'])
        self.nx, self.ny, px = self._pgm(img)
        neg = int(y.get('negate', 0))
        occ_t = float(y.get('occupied_thresh', 0.65))
        self.occ = bytearray(self.nx * self.ny)          # [j * nx + i], j = 0 이 아래 (지도 좌표)
        for row in range(self.ny):
            j = self.ny - 1 - row
            for i in range(self.nx):
                v = px[row * self.nx + i]
                p = v / 255.0 if neg else (255 - v) / 255.0
                self.occ[j * self.nx + i] = 1 if p > occ_t else 0
        self.path = yaml_path

    @staticmethod
    def _pgm(path):
        b = open(path, 'rb').read()
        toks, k = [], 0
        while len(toks) < 4:
            while b[k:k + 1].isspace():
                k += 1
            if b[k:k + 1] == b'#':
                while b[k:k + 1] not in (b'\n', b''):
                    k += 1
                continue
            s = k
            while not b[k:k + 1].isspace():
                k += 1
            toks.append(b[s:k])
        if toks[0] != b'P5' or int(toks[3]) > 255:
            raise ValueError(f'P5 8-bit pgm 만: {path}')
        nx, ny = int(toks[1]), int(toks[2])
        return nx, ny, b[k + 1:k + 1 + nx * ny]

    def occupied(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny and self.occ[j * self.nx + i] == 1

    def near_occupied(self, x, y, r):
        """(x, y) 에서 r 안에 occupied 칸 (정사각형) 이 있는가."""
        i0, i1 = int(math.floor((x - r - self.ox) / self.res)), int(math.floor((x + r - self.ox) / self.res))
        j0, j1 = int(math.floor((y - r - self.oy) / self.res)), int(math.floor((y + r - self.oy) / self.res))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                if self.occupied(i, j):
                    cx0, cy0 = self.ox + i * self.res, self.oy + j * self.res
                    dx = max(cx0 - x, 0.0, x - (cx0 + self.res))
                    dy = max(cy0 - y, 0.0, y - (cy0 + self.res))
                    if math.hypot(dx, dy) <= r:
                        return True
        return False

    def boundary_cells(self, x0, y0, x1, y1):
        """영역 안 occupied 칸 중 free 이웃이 있는 칸 (벽 면) 의 사각형 목록 — 몸체↔벽 간격용."""
        out = []
        i0, i1 = max(0, int((x0 - self.ox) / self.res)), min(self.nx - 1, int((x1 - self.ox) / self.res))
        j0, j1 = max(0, int((y0 - self.oy) / self.res)), min(self.ny - 1, int((y1 - self.oy) / self.res))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                if self.occupied(i, j) and any(not self.occupied(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))):
                    cx0, cy0 = self.ox + i * self.res, self.oy + j * self.res
                    out.append([(cx0, cy0), (cx0 + self.res, cy0), (cx0 + self.res, cy0 + self.res), (cx0, cy0 + self.res)])
        return out


def wall_exclude(static, g, T_map_to_cm, r=None):
    """costmap 칸 (i, j) → 칸 중심이 정적 지도 벽 (occupied 칸) 에서 r 안이면 True. 벽 표시를 기둥으로 세지 않게.
    r 기본: global (map 격자와 같은 0.05 칸) 은 0 = 벽 칸 자체만 — 넓히면 모서리에 걸친 P-TIP 이 global 에서 통째로 빠진다.
    local (0.02, rolling — 칸 경계가 벽 면과 안 맞는다) 은 칸 반 + 0.5 cm = 벽 면에 걸친 칸."""
    if static is None:
        return None
    if r is None:
        r = 0.0 if g.get('frame', '') in ('map', '') else g['res'] / 2 + 0.005

    def ex(i, j):
        cx, cy = g['ox'] + (i + 0.5) * g['res'], g['oy'] + (j + 0.5) * g['res']
        mx, my = xf_inv((cx, cy), T_map_to_cm)
        return static.near_occupied(mx, my, r)
    return ex


def wall_gap(pose, walls):
    """몸체 ↔ 벽 칸 사각형들 최소 거리 (m). walls 는 StaticMap.boundary_cells 결과. 1 m 밖 칸은 건너뛴다."""
    body = body_poly(pose)
    best = None
    for w in walls:
        cx, cy = w[0][0], w[0][1]
        if abs(cx - pose[0]) > 1.0 or abs(cy - pose[1]) > 1.0:
            continue
        d = P.poly_gap(body, w)
        if best is None or d < best:
            best = d
    return best


def grid_phase(post, ox, oy, res):
    """축 정렬 기둥의 네 면이 global 격자 칸 안 어디에 있는지 (칸 서쪽/남쪽 경계에서 0 … 1, 칸 비율). 45° 등 기울면 None.
    LETHAL 칸이 면보다 로봇 쪽으로 나오는 거리: 동쪽(xmax)·북쪽(ymax) 면은 (1 − 값)·res, 서쪽(xmin)·남쪽(ymin) 면은 값·res."""
    if abs(math.remainder(post['yaw_deg'], 90.0)) > 1e-6:
        return None
    q = abs(math.remainder(post['yaw_deg'], 180.0)) > 45.0
    hx, hy = (post['sy'], post['sx']) if q else (post['sx'], post['sy'])

    def fr(v, o):
        return round(((v - o) / res) % 1.0, 3)
    return {'xmin': fr(post['x'] - hx / 2, ox), 'xmax': fr(post['x'] + hx / 2, ox),
            'ymin': fr(post['y'] - hy / 2, oy), 'ymax': fr(post['y'] + hy / 2, oy)}


# ============================================================ 출현 (단위 시험 대상)

def parse_appear(s):
    """'start' → ('start', None), 'after_plan:0.5' → ('after_plan', 0.5), 'trigger_d:1.5' → ('trigger_d', 1.5)."""
    s = str(s).strip()
    if s == 'start':
        return 'start', None
    k, _, v = s.partition(':')
    if k in ('after_plan', 'trigger_d', 'on_path') and v:
        return k, float(v)
    raise ValueError(f'appear 형식: start | after_plan:<s> | trigger_d:<m> | on_path:<s> — {s!r}')


def path_pose_near(pts, near):
    """계획 경로 점 [(x, y, yaw_deg), ...] 중 near (x, y) 에 가장 가까운 자세 (x, y, yaw_rad) 와 index."""
    k = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - near[0], pts[i][1] - near[1]))
    x, y, yd = pts[k]
    return (float(x), float(y), math.radians(float(yd))), k


def predict_overlap(grid, pose, post, fp=None):
    """0.05 global 격자에서 '기둥이 걸친 칸' 이 padding 포함 global footprint (pose) 와 면적이 겹치는 칸 수 (예측).
    라이다는 기둥 면이 든 칸을 칠하므로, 기둥 사각형과 면적이 겹치는 칸을 기둥 칸으로 본다."""
    rect = post_rect(post)
    cells = cells_overlapping(grid, place(fp or FP_G, pose),
                              keep=lambda i, j: clip_area(cell_poly(grid, i, j), rect) > 1e-9)
    return len(cells)


def place_on_path(pts, spec, grid):
    """[11-03 사용자 제안] 첫 global 계획 경로 기준으로, 코너 근처 경로 자세 옆에 기둥을 놓는다:
    실제 간격 g (몸체 ±0.315 → 기둥 면) 를 gap_range 안에서 step 간격으로 바꿔 보며, 0.05 global 격자 위
    padding 포함 footprint 와 겹치는 기둥 칸 수가 target_overlap 범위에 들고 g 가 gap_target 에 가장 가까운 것을 고른다.
    spec: near [x, y] (기본 안쪽 모서리 C), side 'R'|'L' (로봇 기준, 우회전 안쪽 = R), gap_target 0.04, gap_range [0.03, 0.06],
          step 0.0025, target_overlap [1, 2], sx, sy (기둥 크기). 반환 (post 좌표 dict, 정보 dict)."""
    near = spec.get('near', [-3.9, 3.1])
    if spec.get('path_yaw_deg') is not None:
        # [11-03 sweep] near 반경 radius (기본 1.5 m) 안의 경로 자세 중 heading 이 path_yaw_deg 에 가장 가까운 것
        rad = float(spec.get('radius', 1.5))
        want = float(spec['path_yaw_deg'])
        cand_i = [i for i, q in enumerate(pts) if math.hypot(q[0] - near[0], q[1] - near[1]) <= rad] or list(range(len(pts)))
        idx = min(cand_i, key=lambda i: abs(math.remainder(math.radians(pts[i][2] - want), 2 * math.pi)))
        pose = (float(pts[idx][0]), float(pts[idx][1]), math.radians(float(pts[idx][2])))
    else:
        pose, idx = path_pose_near(pts, near)
    sgn = -1.0 if str(spec.get('side', 'R')).upper() == 'R' else 1.0
    sx, sy = float(spec.get('sx', 0.10)), float(spec.get('sy', 0.10))
    g0 = float(spec.get('gap_target', 0.04))
    lo, hi = [float(v) for v in spec.get('gap_range', [0.03, 0.06])]
    step = float(spec.get('step', 0.0025))
    tmin, tmax = [int(v) for v in spec.get('target_overlap', [1, 2])]
    c, s_ = math.cos(pose[2]), math.sin(pose[2])
    cand = []
    n = int(round((hi - lo) / step))
    for k in range(n + 1):
        g = lo + k * step
        off = sgn * (P.BODY_HALF + g + sy / 2)
        al = float(spec.get('along', 0.0))       # [11-03 sweep] 몸체 중심에서 진행 방향으로 기둥 중심을 옮김 (+ 앞쪽 절반 옆, − 뒤쪽)
        post = {'x': pose[0] - s_ * off + c * al, 'y': pose[1] + c * off + s_ * al, 'sx': sx, 'sy': sy,
                'yaw_deg': math.degrees(pose[2])}
        ov = predict_overlap(grid, pose, post)
        cand.append((g, ov, post))
    ok = [x for x in cand if tmin <= x[1] <= tmax]
    pool = ok or cand
    g, ov, post = min(pool, key=lambda x: (0 if ok else min(abs(x[1] - tmin), abs(x[1] - tmax)), abs(x[0] - g0)))
    info = {'path_index': idx, 'path_pose': [round(pose[0], 4), round(pose[1], 4), round(math.degrees(pose[2]), 2)],
            'gap': round(g, 4), 'pred_overlap': ov, 'target_met': bool(ok),
            'scan': [[round(a, 4), b] for a, b, _ in cand]}
    return post, info


def due_posts(posts, spawned, now, t_plan, pose):
    """지금 만들어야 할 기둥 index 목록 (start 는 따로 만든다). posts 는 norm_post 결과, spawned 는 이미 만든 index 집합,
    t_plan = 첫 /plan 수신 시각 (아직 없으면 None), pose = 참값 (x, y, yaw) (없으면 None)."""
    out = []
    for k, p in enumerate(posts):
        if k in spawned:
            continue
        kind, v = parse_appear(p['appear'])
        if kind in ('after_plan', 'on_path') and t_plan is not None and now >= t_plan + v:
            out.append(k)
        elif kind == 'trigger_d' and pose is not None and math.hypot(pose[0] - p['x'], pose[1] - p['y']) <= v:
            out.append(k)
    return out


def expand_cases(cases, seed, only=None, repeat=0):
    """case 목록 → 판 목록 (repeat 펼침, id 뒤 _r<k>) → seed 로 섞는다. 같은 seed 면 같은 순서."""
    shots = []
    for c in cases:
        if only and not _match(c['id'], only):
            continue
        miss = [k for k in ('id', 'staging', 'route') if not c.get(k)]
        if miss:
            raise ValueError(f"case {c.get('id')}: {miss} 없음")
        n = repeat or int(c.get('repeat', 1))
        for k in range(n):
            s = dict(c)
            s['posts'] = [norm_post(p) for p in c.get('posts') or []]
            s['shot_id'] = f"{c['id']}_r{k + 1}" if n > 1 else c['id']
            shots.append(s)
    random.Random(seed).shuffle(shots)
    return shots


def _match(cid, only):
    import fnmatch
    return any(fnmatch.fnmatchcase(cid, pat) for pat in only)


def place_for_gap(trajs, post, origin, direction, g, t_max=1.5, iters=30):
    """[S1 → g_nom] 기둥 템플릿 (sx, sy, yaw_deg) 을 origin + t·direction 에 놓을 때 궤적들 (참값 (x, y, yaw rad) 목록들)
    전체의 최소 몸체 간격이 처음 g 가 되는 (t, x, y). 1 cm 걸음으로 훑어 처음 g 이하가 되는 구간을 찾고 그 안을 이분법.
    (기둥이 궤적을 지나 반대편으로 가면 간격이 다시 커지므로 끝점 기준 이분법은 쓰지 않는다.)
    g < 0 (겹침) 은 간격 0 이 되는 t 에서 |g| 만큼 더 들어간 자리. 시작 자리가 이미 g 안이거나 t_max 안에서 g 까지 안 오면 None."""
    dx, dy = direction
    n = math.hypot(dx, dy)
    dx, dy = dx / n, dy / n
    near = [p for tr in trajs for p in tr
            if math.hypot(p[0] - origin[0] - dx * t_max / 2, p[1] - origin[1] - dy * t_max / 2) <= t_max / 2 + 1.0]
    if not near:
        return None

    def at(t):
        return dict(post, x=origin[0] + dx * t, y=origin[1] + dy * t)

    def mg(t):
        q = at(t)
        return min(post_gap(p, q) for p in near)
    gg = max(g, 0.0)
    if mg(0.0) <= gg:
        return None
    lo, hi = 0.0, None
    for k in range(1, int(round(t_max / 0.01)) + 1):
        if mg(k * 0.01) <= gg:
            lo, hi = (k - 1) * 0.01, k * 0.01
            break
    if hi is None:
        return None
    for _ in range(iters):
        mid = (lo + hi) / 2
        if mg(mid) > gg:
            lo = mid
        else:
            hi = mid
    t = hi + (-g if g < 0 else 0.0)
    q = at(t)
    return round(t, 4), round(q['x'], 4), round(q['y'], 4)


ENVELOPE_POSTS = (      # (이름, 템플릿, origin, direction) — 기둥을 벽 쪽에서 경로 쪽으로 미는 선
    ('P-EXIT', {'name': 'P-EXIT', 'sx': 0.10, 'sy': 0.10, 'yaw_deg': 0.0}, (-3.85, 2.7), (1.0, 0.0)),
    ('P-TIP', {'name': 'P-TIP', 'sx': 0.10, 'sy': 0.10, 'yaw_deg': 45.0}, (-3.9, 3.1), (1.0, 1.0)),
)


def envelope(out_dir, gaps=(-0.04, -0.01, 0.02, 0.04, 0.05)):
    """S1 (기둥 없음) 판들의 참값 궤적 → 기둥 자리 (g_nom: 궤적 전체 최소 간격 기준, simtest §1)."""
    trajs, ids = [], []
    for sid in sorted(os.listdir(out_dir)):
        d = os.path.join(out_dir, sid)
        if not os.path.isfile(os.path.join(d, 'raw.json')):
            continue
        sh = json.load(open(os.path.join(d, 'shot.json')))
        if sh.get('posts'):
            continue
        rec = json.load(open(os.path.join(d, 'raw.json')))
        t0 = sh['keys']['t_run']
        tr, last = [], -1.0
        for x in rec['poses']:
            if x[0] >= t0 and x[0] - last >= 0.1:
                tr.append((x[1], x[2], math.radians(x[3])))
                last = x[0]
        trajs.append(tr)
        ids.append((sid, sh['run'].get('result')))
    print(f'S1 궤적 {len(trajs)} 개: {ids}')
    for name, tpl, org, dr in ENVELOPE_POSTS:
        for g in gaps:
            allr = place_for_gap(trajs, tpl, org, dr, g)
            per = [place_for_gap([t], tpl, org, dr, g) for t in trajs]
            print(f'{name} g_nom {g:+.3f}: 전체 최소 기준 {allr}  판별 x/y {[(r[1], r[2]) if r else None for r in per]}')


# ============================================================ 지표 (raw.json 으로 다시 계산 가능)

def _pose_at(poses, t):
    if not poses:
        return None
    ts = [x[0] for x in poses]
    j = min(max(bisect.bisect_left(ts, t), 0), len(poses) - 1)
    if j > 0 and abs(poses[j - 1][0] - t) < abs(poses[j][0] - t):
        j -= 1
    return poses[j]


def first_stop(poses, t_run, min_travel=0.2, win=1.0, eps=STILL_EPS):
    """출발 후 처음 멈춘 시각: 시작점에서 min_travel 이상 움직인 뒤, win 초 동안 이동 < eps 인 첫 구간의 시작. 없으면 None."""
    ps = [x for x in poses if x[0] >= t_run]
    if not ps:
        return None
    x0, y0 = ps[0][1], ps[0][2]
    started = False
    j = 0
    for i, p in enumerate(ps):
        if not started:
            if math.hypot(p[1] - x0, p[2] - y0) >= min_travel:
                started = True
            else:
                continue
        j = max(j, i)
        while j < len(ps) and ps[j][0] < p[0] + win:
            j += 1
        if j >= len(ps):
            return None
        seg = ps[i:j + 1]
        if max(math.hypot(q[1] - p[1], q[2] - p[2]) for q in seg) < eps:
            return p[0]
    return None


def still_tail(poses, eps=STILL_EPS):
    """끝에서 거꾸로, 끝 자세에서 eps 안에 머문 시간 (s)."""
    if not poses:
        return 0.0
    e = poses[-1]
    t0 = e[0]
    for p in reversed(poses):
        if math.hypot(p[1] - e[1], p[2] - e[2]) > eps:
            break
        t0 = p[0]
    return e[0] - t0


def ctrl_attempts(rosout, poses):
    """controller 시도별 Optimizer fail 수와 참값 이동 (maneuver_rig.classify 와 같은 경계: Received a goal → 끝 로그)."""
    att, cur = [], None
    for e in rosout:
        if 'controller_server' not in e['name']:
            continue
        m = e['msg']
        if m.startswith('Received a goal'):
            cur = {'t0': e['t'], 't1': None, 'opt_fail': 0}
            att.append(cur)
        elif cur is None:
            continue
        elif 'Optimizer fail' in m:
            cur['opt_fail'] += 1
        elif cur['t1'] is None and ('patience exceeded' in m or 'Failed to make progress' in m or 'Reached the goal' in m
                                    or 'Cancellation was successful' in m or (e.get('lvl', 0) >= 40 and m)):
            cur['t1'] = e['t']
    for a in att:
        t1 = a['t1'] if a['t1'] is not None else (poses[-1][0] if poses else a['t0'])
        seg = [p for p in poses if a['t0'] <= p[0] <= t1]
        a['moved'] = round(max((math.hypot(p[1] - seg[0][1], p[2] - seg[0][2]) for p in seg), default=0.0), 4)
    return att


def vis_summary(vis, posts, spawn, poses):
    """가시성 시계열 → 기둥별 처음 보인 시각·거리 (global/local), global 눈먼 시간, 깜빡임 비율.
    vis: [{'t', 'g': [n|None …], 'l': [...]}], spawn: {k: t_spawn}."""
    out = []
    for k, p in enumerate(posts):
        ts = spawn.get(k)
        r = {'name': p['name'], 't_spawn': ts}
        if ts is None:
            out.append(r)
            continue
        smp = [v for v in vis if v['t'] >= ts]
        for key, nm in (('g', 'global'), ('l', 'local')):
            seen = [v for v in smp if v[key][k] is not None and v[key][k] > 0]
            if seen:
                t1 = seen[0]['t']
                q = _pose_at(poses, t1)
                r[f'first_seen_{nm}'] = {'dt': round(t1 - ts, 2),
                                         'dist_center': round(math.hypot(q[1] - p['x'], q[2] - p['y']), 3) if q else None,
                                         'gap': round(post_gap((q[1], q[2], math.radians(q[3])), p), 4) if q else None}
                after = [v for v in smp if v['t'] >= t1 and v[key][k] is not None]
                r[f'flicker_{nm}'] = round(sum(1 for v in after if v[key][k] == 0) / len(after), 3) if after else None
                r[f'max_cells_{nm}'] = max(v[key][k] for v in after) if after else None
            else:
                r[f'first_seen_{nm}'] = None
        blind = 0.0
        for a, b in zip(smp, smp[1:]):
            if a['l'][k] and a['g'][k] == 0:
                blind += b['t'] - a['t']
        r['global_blind_s'] = round(blind, 2)
        out.append(r)
    return out


def classify_corner(m):
    """판 하나 끝 분류. m = corner_metrics 가 만든 run dict (terminal_base 포함). (terminal, flags) 를 돌려준다.
    우선순위: collision > OK > PLC (narrow_plc_deadlock / plc_sto) > blind_global > escape_ctrl_fail > stuck_beside > 기존 분류."""
    flags = []
    gmin = m.get('min_post_gap')
    if gmin is not None and gmin <= 0.0:
        flags.append('collision')
    wmin = m.get('min_wall_gap')           # [리뷰 11-03] 지도 벽에 닿은 것도 충돌 (5 Hz 표본 기준)
    if wmin is not None and wmin <= 0.0:
        flags.append('collision_wall')
    ok = m.get('result') == 'SUCCEEDED'
    if not ok:
        if m.get('tail_still_s', 0) >= BLIND_STILL_S and (m.get('tail_blind_frac') or 0) >= BLIND_FRAC:
            flags.append('blind_global')
        if m.get('escape_fail_attempts', 0) >= 2:
            flags.append('escape_ctrl_fail')
        fg = m.get('final_post_gap')
        if fg is not None and fg <= STUCK_GAP and m.get('tail_still_s', 0) >= STUCK_STILL_S:
            flags.append('stuck_beside')
    base = m.get('terminal_base')
    if 'collision' in flags or 'collision_wall' in flags:
        return 'collision', flags
    if ok:
        return 'OK', flags
    if base in ('narrow_plc_deadlock', 'plc_sto'):
        return base, flags
    for f in ('blind_global', 'escape_ctrl_fail', 'stuck_beside'):
        if f in flags:
            return f, flags
    return base or 'other', flags


def corner_metrics(rec, run, posts, st_pose, t_run, t_obs, t_end, spawn, walls=None):
    """[11-03 corner] 판 하나 지표 (raw rec → run dict 갱신). proximity_rig.shot_metrics 를 먼저 부른다 (side/wall_d=None:
    직선 벽 지표는 빼고 PLC·error code·timeline·zero-motion·기존 분류는 그대로) → 기둥별 간격, 가시성, footprint 겹침, 새 분류."""
    P.shot_metrics(rec, run, st_pose, None, None, float('inf'), 'nav', t_run, t_obs, t_end)
    run['terminal_base'] = run.pop('terminal')
    poses = [x for x in rec['poses'] if x[0] >= t_run]

    def status_at(t):
        sts = [x['s'] for x in rec['status'] if x['t'] <= t]
        return sts[-1] if sts else None
    # 1. 기둥별 최소 간격 (그 기둥이 생긴 뒤 표본만)
    per = []
    for k, p in enumerate(posts):
        ts = spawn.get(k)
        r = {'name': p['name']}
        ps = [x for x in poses if ts is not None and x[0] >= ts]
        if ps:
            gs = [(post_gap((x[1], x[2], math.radians(x[3])), p), x[0]) for x in ps]
            g, tg = min(gs)
            r.update(min_gap=round(g, 4), min_gap_t=round(tg - t_run, 2), min_gap_status=status_at(tg),
                     final_gap=round(gs[-1][0], 4))
        per.append(r)
    run['posts'] = per
    have = [r for r in per if 'min_gap' in r]
    run['min_post_gap'] = min(r['min_gap'] for r in have) if have else None
    run['final_post_gap'] = min(r['final_gap'] for r in have) if have else None
    t_min = (t_run + min(have, key=lambda r: r['min_gap'])['min_gap_t']) if have else None
    # 2. 처음 멈춤 · 끝 정지
    tfs = first_stop(rec['poses'], t_run)
    run['first_stop_t'] = round(tfs - t_run, 2) if tfs is not None else None
    if tfs is not None:
        q = _pose_at(rec['poses'], tfs)
        run['first_stop_pose'] = [q[1], q[2], q[3]]
        run['first_stop_status'] = status_at(tfs)
        gs = [post_gap((q[1], q[2], math.radians(q[3])), p) for k, p in enumerate(posts)
              if spawn.get(k) is not None and spawn[k] <= tfs]
        run['first_stop_post_gap'] = round(min(gs), 4) if gs else None
    run['tail_still_s'] = round(still_tail(poses), 1)
    # 3. 몸체 ↔ 지도 벽 (5 Hz 표본)
    if walls:
        wg, last = [], -1.0
        for x in poses:
            if x[0] - last >= 0.2:
                d = wall_gap((x[1], x[2], math.radians(x[3])), walls)
                if d is not None:
                    wg.append((d, x[0]))
                last = x[0]
        if wg:
            d, t = min(wg)
            run['min_wall_gap'] = round(d, 4)
            run['min_wall_gap_t'] = round(t - t_run, 2)
    # 4. 가시성 · footprint 겹침 (probe 시계열)
    vis = rec.get('vis', [])
    run['vis'] = vis_summary(vis, posts, spawn, rec['poses'])

    def fpo_at(t):
        cand = [v for v in vis if v.get('fpo') is not None]
        if t is None or not cand:
            return None
        v = min(cand, key=lambda v: abs(v['t'] - t))
        return dict(v['fpo'], dt=round(v['t'] - t, 2))
    run['fpo_at_min_gap'] = fpo_at(t_min)
    run['fpo_at_first_stop'] = fpo_at(tfs)
    fp = [v['fpo']['post'] for v in vis if v.get('fpo') is not None and v['t'] >= t_run]
    run['fpo_post_max'] = max(fp) if fp else None
    # 끝 정지 구간에서 가장 가까운 기둥이 local 에는 있고 global 에는 없는 표본 비율 (blind_global)
    tail = [v for v in vis if poses and v['t'] >= poses[-1][0] - run['tail_still_s'] and v['t'] >= t_run]
    if tail and have and poses:
        e = poses[-1]
        kk = min((k for k in range(len(posts)) if spawn.get(k) is not None),
                 key=lambda k: post_gap((e[1], e[2], math.radians(e[3])), posts[k]))
        blind = [v for v in tail if v['l'][kk] is not None and v['g'][kk] is not None]
        run['tail_blind_frac'] = round(sum(1 for v in blind if v['l'][kk] > 0 and v['g'][kk] == 0) / len(blind), 3) if blind else None
    else:
        run['tail_blind_frac'] = None
    # 5. 계획 vs 처음 보인 시각 — 최소 간격 순간에 쓰던 /plan 이 global 에 처음 보이기 전에 만든 것인가
    plans = [x['t'] for x in rec.get('paths', []) if x['topic'] == '/plan' and x['t'] >= t_run]
    if t_min is not None and plans:
        tp = [t for t in plans if t <= t_min]
        run['plan_at_min_t'] = round(tp[-1] - t_run, 2) if tp else None
        k = min(range(len(have)), key=lambda i: have[i]['min_gap'])
        idx = [i for i, r in enumerate(per) if r is have[k]][0]
        fs = run['vis'][idx].get('first_seen_global')
        if tp and fs is not None and spawn.get(idx) is not None:
            run['plan_before_seen_global'] = tp[-1] < spawn[idx] + fs['dt']
    # 6. controller escape 실패 (Optimizer fail + 1 cm 미만 이동, B1 A1)
    att = ctrl_attempts([e for e in rec['rosout'] if e['t'] >= t_run], rec['poses'])
    run['ctrl_attempts'] = len(att)
    run['escape_fail_attempts'] = sum(1 for a in att if a['opt_fail'] > 0 and a['moved'] < 0.01)
    run['opt_fail'] = sum(a['opt_fail'] for a in att)
    # PV static HIT (path_static_collision_info.replan_request) · /request_replan 발행 수 (fleet → BT)
    run['pv_static_hit'] = sum(1 for x in rec.get('pv_static', []) if x[0] >= t_run and x[1])
    run['request_replan'] = sum(1 for x in rec.get('request_replan', []) if x[0] >= t_run)
    run['terminal'], run['flags'] = classify_corner(run)
    sg = stall_signature(rec, run, posts, spawn, t_run, walls)          # [11-03 S5] 판 도중 STO 없는 정지 · 현장 사례 판정
    run.update(stall_episodes=sg['stall_episodes'], signature=sg['signature'], grade=sg['grade'])
    if sg['grade']:
        run['flags'] = list(run['flags']) + [f"sig_{sg['grade']}"]
    return run


def stall_episodes(poses, t0, min_s=20.0, eps_xy=0.03, eps_yaw=3.0):
    """[11-03 S5] t0 이후 '이동 ≤ eps_xy, 회전 ≤ eps_yaw 도' 가 min_s 이상 이어진 구간 [(ts, te), ...] (poses [t, x, y, yaw_deg])."""
    ps = [x for x in poses if x[0] >= t0]
    out, i, n = [], 0, len(ps)
    while i < n:
        j = i
        while j + 1 < n and math.hypot(ps[j + 1][1] - ps[i][1], ps[j + 1][2] - ps[i][2]) <= eps_xy \
                and abs(math.remainder(math.radians(ps[j + 1][3] - ps[i][3]), 2 * math.pi)) <= math.radians(eps_yaw):
            j += 1
        if ps[j][0] - ps[i][0] >= min_s:
            out.append((ps[i][0], ps[j][0]))
            i = j + 1
        else:
            i += 1
    return out


def stall_signature(rec, run, posts, spawn, t_run, walls=None):
    """[11-03 S5] 사용자 현장 사례 판정 (corner_stuck_1103/s4/s5_design.md 4 절).
    S1 계획이 기둥보다 먼저 · S2 PV/fleet 조용 · S3 기둥 때문의 PLC 끊김 → Narrow → UNPAUSED · S4 기둥 옆 2–5 cm 정지 ≥ 20 s (S4 판 R_y00_ap20_g4 는 12 s + 26 s 로 끊겨 30 s 기준이면 안 잡힘)
    (몸체 옆, 벽 ≥ 10 cm, PAUSED < 10 %) · S5 STO 없음 (sto·protF·protR True, case 15 ≥ 95 %) · S6 global 겹침 1–3 칸 ≥ 80 %."""
    rosout = [e for e in rec.get('rosout', []) if e['t'] >= t_run]
    plc = [x for x in rec.get('plc', []) if x[0] >= t_run]
    st = rec.get('status', [])

    def status_at(t):
        sts = [x['s'] for x in st if x['t'] <= t]
        return sts[-1] if sts else None
    ks = [k for k in range(len(posts)) if spawn.get(k) is not None]
    sig = {'S1': False, 'S2': False, 'S3': False, 'S4': False, 'S4core': False, 'S5': False, 'S6': False, 'prefix': False}
    out = {'stall_episodes': [], 'signature': sig, 'grade': None}
    if not ks:
        return out
    # S3: 기둥 때문의 첫 PLC 끊김 → Set Narrow → UNPAUSED
    t_trip = None
    for i in range(1, len(plc)):
        if (plc[i - 1][1] and not plc[i][1]) or (plc[i - 1][2] and not plc[i][2]):
            q = _pose_at(rec['poses'], plc[i][0])
            pose = (q[1], q[2], math.radians(q[3]))
            pg = min(post_gap(pose, posts[k]) for k in ks if spawn[k] <= plc[i][0]) if any(spawn[k] <= plc[i][0] for k in ks) else None
            wg = wall_gap(pose, walls) if walls else None
            if pg is not None and pg <= 0.04 and (wg is None or pg < wg):
                t_trip = plc[i][0]
                break
    t_nar = next((e['t'] for e in rosout if 'nav_safety_manager' in e['name'] and 'Set Narrow' in e['msg']
                  and t_trip is not None and e['t'] >= t_trip), None)
    t_unp = next((e['t'] for e in rosout if '[UNPAUSED]' in e['msg'] and t_nar is not None and e['t'] >= t_nar), None)
    t0 = t_unp or t_run
    eps = stall_episodes(rec['poses'], t0)
    best = None
    best_p = None
    for ts, te in eps:
        seg = [x for x in rec['poses'] if ts <= x[0] <= te]
        q = seg[len(seg) // 2]
        pose = (q[1], q[2], math.radians(q[3]))
        k = min(ks, key=lambda k: post_gap(pose, posts[k]))
        pg = post_gap(pose, posts[k])
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        bx = c * (posts[k]['x'] - pose[0]) + s_ * (posts[k]['y'] - pose[1])
        wg = wall_gap(pose, walls) if walls else None
        core = 0.02 <= pg <= 0.05 and abs(bx) <= 0.365 and (wg is None or wg >= 0.10)   # 2–5 cm (STO 변형 포함; STO 없음은 S5 가 가른다)
        stp = [status_at(x[0]) for x in seg[::10]]
        notp = sum(1 for v in stp if v != 'PAUSED') / max(1, len(stp)) >= 0.9
        pl = [x for x in plc if ts <= x[0] <= te]
        nosto = (sum(1 for x in pl if x[5] and x[1] and x[2] and x[6] == 15) / len(pl) >= 0.95) if pl else False
        vs = [v['fpo']['post'] for v in rec.get('vis', []) if v.get('fpo') is not None and ts <= v['t'] <= te]
        ov = (sum(1 for v in vs if v >= 1) / len(vs) >= 0.8 and max(vs) <= 3) if vs else False
        # [11-04] 앞부분 = stall 시작 → 첫 STO·protective 끊김·PAUSED. S5/S6 에서 현장 형태 (STO 없는 stuck) 는 이 구간 22–88 s 였고,
        #   뒤에 recovery 기동이 Narrow 앞·뒤 필드에 닿아 STO 가 나면 에피소드 전체 기준 (no_sto ≥ 95 %) 으로는 빠졌다.
        t_bad = ts if status_at(ts) == 'PAUSED' else te
        for x in pl:
            if not (x[5] and x[1] and x[2]):
                t_bad = min(t_bad, x[0])
                break
        tp = next((x['t'] for x in st if ts <= x['t'] <= te and x['s'] == 'PAUSED'), None)
        if tp is not None:
            t_bad = min(t_bad, tp)
        clean = max(0.0, t_bad - ts)
        core_p, ov_p, pg_p = False, False, None
        if clean > 0:
            seg_p = [x for x in seg if x[0] <= t_bad] or seg[:1]
            qp = seg_p[len(seg_p) // 2]
            pose_p = (qp[1], qp[2], math.radians(qp[3]))
            pg_p = post_gap(pose_p, posts[k])
            bx_p = math.cos(pose_p[2]) * (posts[k]['x'] - pose_p[0]) + math.sin(pose_p[2]) * (posts[k]['y'] - pose_p[1])
            wg_p = wall_gap(pose_p, walls) if walls else None
            core_p = 0.02 <= pg_p <= 0.05 and abs(bx_p) <= 0.365 and (wg_p is None or wg_p >= 0.10)
            vs_p = [v['fpo']['post'] for v in rec.get('vis', []) if v.get('fpo') is not None and ts <= v['t'] <= t_bad]
            ov_p = (sum(1 for v in vs_p if v >= 1) / len(vs_p) >= 0.8 and max(vs_p) <= 3) if vs_p else False
        ep = {'t0': round(ts - t_run, 2), 't1': round(te - t_run, 2), 'dur': round(te - ts, 1), 'post_gap': round(pg, 4),
              'beside_x': round(bx, 3), 'wall_gap': round(wg, 4) if wg is not None else None, 'core': core,
              'not_paused': notp, 'no_sto': nosto, 'overlap': ov, 'fpo_post_max': max(vs) if vs else None,
              'clean_prefix_s': round(clean, 1), 'prefix_post_gap': round(pg_p, 4) if pg_p is not None else None,
              'prefix_core': core_p, 'prefix_overlap': ov_p}
        out['stall_episodes'].append(ep)
        if core_p and ov_p and clean >= STALL_PREFIX_MIN_S and (best_p is None or clean > best_p['clean_prefix_s']):
            best_p = ep
        rank = (core, notp and nosto, ov, ep['dur'])
        if best is None or rank > best[0]:
            best = (rank, ep)
    plans = [x['t'] for x in rec.get('paths', []) if x['topic'] == '/plan' and x['t'] >= t_run]
    sig['S1'] = bool(plans) and plans[0] < min(spawn[k] for k in ks)
    t_end_chk = (t_run + best[1]['t1']) if best else float('inf')
    quiet = not any(('Goal is occupied' in e['msg'] or 'Halted due to static obstacle' in e['msg']) and e['t'] <= t_end_chk
                    for e in rosout)
    sig['S2'] = run.get('pv_static_hit', 0) == 0 and quiet and not any(x[0] <= t_end_chk for x in rec.get('request_replan', []))
    sig['S3'] = t_unp is not None
    if best:
        ep = best[1]
        sig['S4core'] = ep['core']
        sig['S4'] = ep['core'] and ep['not_paused']
        sig['S5'] = ep['no_sto']
        sig['S6'] = ep['overlap']
    base = sig['S1'] and sig['S2'] and sig['S3']
    sig['prefix'] = best_p is not None          # [11-04] 앞부분 ≥ STALL_PREFIX_MIN_S 가 현장 형태 (2–5 cm, 겹침, STO·PAUSED 없음)
    if best_p is not None:
        quiet_p = not any(('Goal is occupied' in e['msg'] or 'Halted due to static obstacle' in e['msg'])
                          and e['t'] <= t_run + best_p['t0'] + best_p['clean_prefix_s'] for e in rosout)
        sig['prefix'] = quiet_p and not any(x[0] <= t_run + best_p['t0'] + best_p['clean_prefix_s']
                                            for x in rec.get('request_replan', []))
    if base and sig['S4'] and sig['S5'] and sig['S6']:
        g = 'FULL'
        if run.get('result') != 'SUCCEEDED' and run.get('tail_still_s', 0) >= 60:
            g = 'PERSISTENT_FULL'
    elif sig['S1'] and sig['S3'] and run.get('pv_static_hit', 0) == 0 and sig['prefix']:
        g = 'FULL_PREFIX'                        # [11-04] 현장 형태가 앞부분에서 ≥ 20 s — 뒤에 STO 가 와도 (recovery 기동)
    elif base and sig['S4'] and sig['S5']:
        g = 'PARTIAL'
    elif base and sig['S4core'] and not sig['S5']:
        g = 'STO_VARIANT'
    else:
        g = None
    out['grade'] = g
    return out


# ============================================================ 요약

def summarize(out_dir):
    rows = [json.loads(x) for x in open(os.path.join(out_dir, 'summary.jsonl')) if x.strip()]
    hdr = ('id', 'result', 's', 'terminal', 'flags', 'min post gap cm', 'first stop gap cm', 'wall cm',
           'seen G / L (m)', 'blind G s', 'fpo min/stop/max', 'err', 'odom dyaw', 'notes')
    print(' | '.join(hdr))
    print('|'.join(['---'] * len(hdr)))

    def cm(v):
        return '-' if v is None else f'{v * 100:.1f}'
    for r in rows:
        if 'run' not in r:
            print(f"{r['id']} | {','.join(r.get('labels', []))}")
            continue
        u = r['run']
        seen = []
        for v in u.get('vis', []):
            g, lo = v.get('first_seen_global'), v.get('first_seen_local')
            seen.append(f"{g['dist_center'] if g else '-'}/{lo['dist_center'] if lo else '-'}")
        fpo = '/'.join(str(v.get('post') if isinstance(v, dict) else ('-' if v is None else v))
                       for v in (u.get('fpo_at_min_gap'), u.get('fpo_at_first_stop'), u.get('fpo_post_max')))
        notes = []
        if u.get('sto_off_s'):
            notes.append(f"STO off {u['sto_off_s']}s")
        if u.get('plan_fail'):
            notes.append(f"plan_fail {u['plan_fail']}")
        if u.get('escape_fail_attempts'):
            notes.append(f"esc_fail {u['escape_fail_attempts']}")
        if u.get('pv_static_hit') or u.get('request_replan'):
            notes.append(f"PV hit {u.get('pv_static_hit')} replan {u.get('request_replan')}")
        if r.get('stale_prev'):
            notes.append('stale_prev')
        if any(not s.get('ok', True) for s in r.get('spawn_log', [])):
            notes.append('SPAWN_FAIL')
        print(' | '.join(str(x) for x in (
            r['id'], u.get('result'), u.get('sec'), u.get('terminal'), ','.join(u.get('flags', [])),
            cm(u.get('min_post_gap')), cm(u.get('first_stop_post_gap')), cm(u.get('min_wall_gap')),
            ' '.join(seen) or '-', ','.join(str(v.get('global_blind_s')) for v in u.get('vis', [])) or '-', fpo,
            ','.join(str(x) for x in sorted(set(u.get('err') or []))), r.get('odom_truth_dyaw_deg'), '; '.join(notes))))


def recompute(out_dir, map_path):
    """raw.json + shot.json → corner_metrics 다시 (ROS 불필요). 결과는 stdout 한 줄씩."""
    static = StaticMap(map_path) if map_path and os.path.exists(map_path) else None
    for sid in sorted(os.listdir(out_dir)):
        d = os.path.join(out_dir, sid)
        if not os.path.isfile(os.path.join(d, 'raw.json')):
            continue
        sh = json.load(open(os.path.join(d, 'shot.json')))
        rec = json.load(open(os.path.join(d, 'raw.json')))
        k = sh['keys']
        st = sh['staging_true']
        walls = static.boundary_cells(*sh['wall_box']) if static and sh.get('wall_box') else None
        run = {x: sh['run'].get(x) for x in ('result', 'sec', 'err_msg', 'plc_mode')}
        corner_metrics(rec, run, sh['posts'], (st[0], st[1], math.radians(st[2])), k['t_run'], k['t_obs'], k['t_end'],
                       {int(a): b for a, b in sh['spawn'].items()}, walls)
        print(json.dumps({'id': sid, 'terminal': run['terminal'], 'flags': run['flags'], 'min_post_gap': run['min_post_gap'],
                          'grade': run.get('grade'), 'signature': run.get('signature'),
                          'stalls': [(e['t0'], e['dur'], e['post_gap'], e['no_sto'], e['overlap']) for e in run.get('stall_episodes', [])],
                          'result': run.get('result'), 'episodes': run.get('stall_episodes', [])},
                         ensure_ascii=False))


# ============================================================ 실행 (ROS)

def corner_rig_class():
    """ProxRig (PLC·scan·set_area·amcl_pose·cm_snap) + /truth_pose 기록 + costmap 표본 도구."""
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    ProxRig = P.prox_rig_class()

    class CornerRig(ProxRig):
        def attach_truth(self):
            """/truth_pose 가 있으면 형식에 맞춰 구독 (truth_localizer.py: PoseWithCovarianceStamped)."""
            types = dict(self.get_topic_names_and_types()).get('/truth_pose', [])
            mt = {'geometry_msgs/msg/PoseWithCovarianceStamped': PoseWithCovarianceStamped,
                  'geometry_msgs/msg/PoseStamped': PoseStamped, 'nav_msgs/msg/Odometry': Odometry}
            for t in types:
                if t in mt:
                    self.create_subscription(mt[t], '/truth_pose', self._on_truth, 20)
                    return t
            return None

        def _on_truth(self, m):
            ps = m.pose.pose if hasattr(m.pose, 'pose') else m.pose
            q = ps.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            with self.lock:
                if self.rec is not None:
                    self.rec.setdefault('truth_pose', []).append(
                        (time.time(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, round(ps.position.x, 4),
                         round(ps.position.y, 4), round(math.degrees(yaw), 2)))

        def attach_log(self, topic, key, fields=()):
            """[P8] 형식을 모르는 토픽도 이름만으로 구독해 (시각, 필드…) 를 rec[key] 에 쌓는다. 토픽이 없으면 None."""
            types = dict(self.get_topic_names_and_types()).get(topic, [])
            if not types:
                return None
            from rosidl_runtime_py.utilities import get_message
            mt = get_message(types[0])

            def cb(m):
                row = [time.time()] + [getattr(m, f, None) for f in fields]
                with self.lock:
                    if self.rec is not None:
                        self.rec.setdefault(key, []).append(row)
            self.create_subscription(mt, topic, cb, 20)
            return types[0]

        def grid(self, which):
            """(grid dict, T map→costmap 좌표계, 수신 시각) — TF 없으면 None."""
            if which not in self.cm:
                return None
            t_rx, m = self.cm[which]
            g = grid_from_msg(m)
            fr = g['frame'] or ('map' if which == 'global' else 'odom')
            if fr == 'map':
                T = (0.0, 0.0, 0.0)
            else:
                try:
                    tr = self.tfb.lookup_transform(fr, 'map', rclpy.time.Time())
                except Exception:
                    return None
                q = tr.transform.rotation
                T = (tr.transform.translation.x, tr.transform.translation.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            return g, T, t_rx

    return CornerRig


def region_counts(rig, posts, live, static, thresh, base_g=None, wall_r=None):
    """기둥별 (사각형 + 1 칸) LETHAL 칸 수 — global, local. live 에 없는 기둥은 None.
    wall_r: 벽 제외 반경 (None = wall_exclude 기본). stale 확인은 STALE_WALL_R 로 넓힌다 ([11-04] 벽 면 표시)."""
    out = {}
    for which, key in (('global', 'g'), ('local', 'l')):
        G = rig.grid(which)
        if G is None:
            out[key] = [None] * len(posts)
            continue
        g, T, _ = G
        ex_w = wall_exclude(static, g, T, wall_r)
        bset = (base_g or {}) if which == 'global' else {}

        def ex(i, j, k=None):
            return (ex_w is not None and ex_w(i, j)) or (i, j) in bset.get(k, ())
        cnt = []
        for k, p in enumerate(posts):
            if k not in live:
                cnt.append(None)
                continue
            poly = xf(post_rect(p, g['res']), T)
            cnt.append(len(lethal_cells(g, poly, thresh, lambda i, j, k=k: ex(i, j, k))))
        out[key] = cnt
    return out


CORNER_RE = re.compile(r'\bcorner_[0-9a-f]{6}_\d+\b')


def parse_corner_models(text):
    """`gz model --list` 출력에서 이 rig 가 만든 기둥 이름 (corner_<hex6>_<k>) 만 뽑는다."""
    return sorted(set(CORNER_RE.findall(text or '')))


def gz_corner_models():
    """gz 세계에 남은 corner_* 모델. 목록을 못 얻으면 None (확인 불가)."""
    try:
        r = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True, timeout=15)
    except Exception:
        return None
    if r.returncode != 0 or not r.stdout.strip():     # 세계를 못 찾으면 stdout 이 비어 있다 — 0 개로 보지 않는다
        return None
    return parse_corner_models(r.stdout)


def sweep_corner_models(mr, names=(), tries=3, lister=None, pause=0.3):
    """[11-03 S5] names + gz 에 남은 corner_* 를 지우고 목록으로 확인한다.
    S5 에서 cap 판 뒤 기둥이 세계에 남아 (gz_remove 응답을 안 봤다) 뒤 25 판이 INVALID_STALE 이 됐다.
    반환: found (처음 목록, None=확인 불가), remove [[시도, 이름, 응답]], still (남은 것, None=확인 불가)."""
    lister = lister or gz_corner_models
    listed = lister()
    log = {'requested': sorted(names), 'found': listed, 'remove': [], 'still': None}
    targets = set(names) | set(listed or [])
    for t in range(tries):
        if not targets:
            break
        for n in sorted(targets):
            log['remove'].append([t, n, bool(mr.gz_remove(n))])
        time.sleep(pause)
        listed = lister()
        if listed is None:
            return log                                 # 확인 불가 — still None
        targets = set(listed)
    log['still'] = sorted(targets) if listed is not None else None
    return log


def baseline_global(rig, posts, static, thresh):
    """기둥 생성 전 global 에서 이미 lethal 인 칸 (keepout 등) — 기둥별 집합."""
    G = rig.grid('global')
    if G is None:
        return {}
    g, T, _ = G
    ex_w = wall_exclude(static, g, T)
    return {k: set(lethal_cells(g, xf(post_rect(p, g['res']), T), thresh, ex_w)) for k, p in enumerate(posts)}


def run_shot(rig, a, c, summary, mr, Twist, static, state):
    sid = c['shot_id']
    d = os.path.join(a.out, sid)
    os.makedirs(d, exist_ok=True)
    st = c['staging']
    sx, sy, syaw = float(st[0]), float(st[1]), math.radians(float(st[2]))
    area = c.get('area', 'normal')
    posts = c['posts']
    route = [(float(x), float(y), math.radians(float(yw))) for x, y, yw in c['route']]
    cap = float(c.get('cap', a.cap))

    def bad(line):
        line['id'] = sid
        summary.write(json.dumps(line, ensure_ascii=False) + '\n')
        print(f'[{sid}] INVALID {line}', flush=True)

    while True:
        cp = mr.cpu_pct()
        if cp < a.cpu_max:
            break
        print(f'[{sid}] CPU {cp:.0f}% ≥ {a.cpu_max} → 대기', flush=True)
        time.sleep(20)
    cpu0 = round(cp, 1)
    # 0. [11-03 S5] 앞 판이 남긴 기둥을 gz 목록으로 확인·제거 (남아 있으면 판이 오염된다)
    sweep_pre = sweep_corner_models(mr)
    if sweep_pre['found']:
        print(f'[{sid}] 남은 기둥 {sweep_pre["found"]} → 제거, 남음={sweep_pre["still"]}', flush=True)
    if sweep_pre['still']:
        return bad({'labels': ['INVALID_LEFTOVER'], 'sweep_pre': sweep_pre})
    # 1. staging (proximity_rig.run_shot 과 같은 기준)
    rig.cmd_pub.publish(Twist())
    rig.set_area(1)
    rig.snap_n = {}                                   # [P6] cm_snap 개수는 판마다 새로
    for attempt in range(3):
        p = mr.true_pose()
        if p is not None and attempt > 0 and math.hypot(p[0] - sx, p[1] - sy) <= 0.01 \
                and abs(math.remainder(p[2] - syaw, 2 * math.pi)) <= math.radians(1.0):
            break
        rig.teleport(sx, sy, syaw)
    p = mr.true_pose()
    tfp = rig.tf_pose('map')
    if (p is None or tfp is None or math.hypot(p[0] - sx, p[1] - sy) > 0.02
            or abs(math.remainder(p[2] - syaw, 2 * math.pi)) > math.radians(1.5)
            or math.hypot(tfp[0] - p[0], tfp[1] - p[1]) > 0.05):
        return bad({'labels': ['INVALID_STAGING'], 'true': p, 'tf': tfp})
    # 2. 앞 판 stale 다시 확인 (순간이동이 clear 했으므로 새 costmap 으로)
    stale_prev = None
    if state.get('stale'):
        rig.spin_for(1.5)
        sp = state['stale']
        rc = region_counts(rig, sp['posts'], set(range(len(sp['posts']))), static, a.vis_thresh, sp['base_g'], STALE_WALL_R)
        if any(n for n in (rc['g'] + rc['l']) if n):
            state['stale_n'] = state.get('stale_n', 0) + 1
            return bad({'labels': ['INVALID_STALE'], 'prev': sp['id'], 'counts': rc, 'sweep_pre': sweep_pre,
                        'stale_n': state['stale_n']})
        stale_prev = sp['id']
        state['stale_n'] = 0
        state['stale'] = None
    # 3. 영역
    r = rig.set_area(0 if area == 'narrow' else 1)
    rig.spin_for(1.0)
    case0 = P.case_of(rig.plc) if rig.plc is not None else None
    want = (15,) if area == 'narrow' else (1, 2)
    if r is None or case0 not in want:
        return bad({'labels': ['INVALID_AREA'], 'case0': case0, 'want': want})
    base_g = baseline_global(rig, posts, static, a.vis_thresh)
    # 4. 기록 시작
    rec = {'rosout': [], 'bt_error_code': [], 'status': [], 'poses': [], 'paths': [], 'cmd': [], 'amcl': [], 'plc': [],
           'cmd_plc': [], 'vis': []}
    stop = threading.Event()
    live = set()                                       # 생성된 기둥 index
    spawn, spawn_log, names = {}, [], {}
    fpo_last = [None]

    def pose_loop():
        i = 0
        while not stop.is_set():
            q = mr.true_pose()
            if q:
                rec['poses'].append((time.time(), round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)))
            if i % 5 == 0:
                am = rig.tf_pose('map')
                if am:
                    rec['amcl'].append((time.time(), round(am[0], 4), round(am[1], 4), round(math.degrees(am[2]), 2)))
            i += 1
            time.sleep(0.02)

    def probe_loop():
        """[P7] ~probe_hz: 기둥별 global/local LETHAL 칸 수 + padding footprint 겹침 (참값 자세, global)."""
        per = 1.0 / a.probe_hz
        while not stop.is_set():
            t0 = time.time()
            try:
                lv = set(live)
                rc = region_counts(rig, posts, lv, static, a.vis_thresh, base_g)
                q = mr.true_pose()
                ent = {'t': t0, 'g': rc['g'], 'l': rc['l'], 'fpo': None,
                       'age': {w: round(t0 - rig.cm[w][0], 2) for w in ('global', 'local') if w in rig.cm}}
                G = rig.grid('global')
                if q is not None and G is not None:
                    g, T, _ = G
                    pose_cm = xf([(q[0], q[1])], T)[0] + (q[2] + T[2],)
                    regions = [xf(post_rect(posts[k], g['res']), T) for k in sorted(lv)]
                    ent['fpo'] = fp_overlap(g, pose_cm, regions, LETHAL, None, post_exclude=wall_exclude(static, g, T))
                    ent['pose'] = [round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)]
                    # 겹침이 처음 생기거나 바뀔 때 global 조각 (최대 20 장)
                    if ent['fpo']['post'] and ent['fpo']['post'] != fpo_last[0] and len(rec.setdefault('cm_snap', [])) < 20:
                        sn = rig.crop('global', 'map', 0.6)
                        if sn:
                            sn.update(kind='fpo', fpo=ent['fpo'])
                            with rig.lock:
                                rec['cm_snap'].append(sn)
                    fpo_last[0] = ent['fpo']['post']
                with rig.lock:
                    rec['vis'].append(ent)
            except Exception as e:                    # probe 오류로 판이 죽지 않게 — 기록만
                rec.setdefault('probe_err', []).append([time.time(), repr(e)[:200]])
            time.sleep(max(0.0, per - (time.time() - t0)))

    def spawn_post(k, trigger):
        pp = posts[k]
        q0 = mr.true_pose()
        t_req = time.time()
        name = f'corner_{uuid.uuid4().hex[:6]}_{k}'
        ok = False
        for _ in range(3):
            ok = mr.gz_create(name, pp['x'], pp['y'], math.radians(pp['yaw_deg']), pp['sx'], pp['sy'], pp['h'])
            if ok:
                break
            mr.gz_remove(name)
            name = f'corner_{uuid.uuid4().hex[:6]}_{k}'
            time.sleep(0.3)
        t_sp = time.time()
        q1 = mr.true_pose()
        names[k] = name
        if ok:
            spawn[k] = t_sp
            live.add(k)

        def fmt(q):
            return [round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)] if q else None
        spawn_log.append({'k': k, 'name': pp['name'], 'gz_name': name, 'trigger': trigger, 'ok': ok, 't_req': t_req,
                          't_spawn': t_sp, 'pose_req': fmt(q0), 'pose_spawn': fmt(q1),
                          'dist_center_req': round(math.hypot(q0[0] - pp['x'], q0[1] - pp['y']), 3) if q0 else None,
                          'gap_req': round(post_gap(q0, pp), 4) if q0 else None})
        return ok

    with rig.lock:
        rig.rec = rec
    threading.Thread(target=pose_loop, daemon=True).start()
    threading.Thread(target=probe_loop, daemon=True).start()
    t_obs = time.time()
    for k, pp in enumerate(posts):
        if parse_appear(pp['appear'])[0] == 'start' and not spawn_post(k, 'start'):
            stop.set()
            with rig.lock:
                rig.rec = None
            for n in names.values():
                mr.gz_remove(n)
            return bad({'labels': ['INVALID_OBS'], 'spawn_log': spawn_log})
    rig.spin_for(a.settle)
    # 5. 출발 시점 위치추정 상태 · route 발송
    p0 = mr.true_pose()
    od = rig.tf_pose('odom')
    tfp = rig.tf_pose('map')
    odom_dyaw = round(math.degrees(math.remainder(od[2] - p0[2], 2 * math.pi)), 3) if od and p0 else None
    tf_err = ([round(tfp[0] - p0[0], 4), round(tfp[1] - p0[1], 4), round(math.degrees(math.remainder(tfp[2] - p0[2], 2 * math.pi)), 3)]
              if tfp and p0 else None)
    t_run = time.time()

    def appear_loop():
        t_plan, src = None, None
        while not stop.is_set() and len(names) < len(posts):
            if t_plan is None:
                with rig.lock:
                    pl = [x['t'] for x in rec['paths'] if x['topic'] == '/plan' and x['t'] >= t_run]
                    rg = [e['t'] for e in rec['rosout'] if e['t'] >= t_run and 'controller_server' in e['name']
                          and e['msg'].startswith('Received a goal')]
                if pl:
                    t_plan, src = pl[0], '/plan'
                elif rg and time.time() > t_run + 15.0:      # /plan 을 못 받으면 첫 controller goal 수신으로 (기록에 남긴다)
                    t_plan, src = rg[0], 'controller_goal'
                if t_plan is not None:
                    rec['t_plan'] = [t_plan, src]
            for k in due_posts(posts, set(names), time.time(), t_plan, mr.true_pose()):
                if parse_appear(posts[k]['appear'])[0] == 'on_path':
                    with rig.lock:
                        pl = [x for x in rec['paths'] if x['topic'] == '/plan' and x['t'] >= t_run]
                    if not pl:
                        continue
                    g = {'res': static.res, 'ox': static.ox, 'oy': static.oy, 'nx': 10 ** 7, 'ny': 10 ** 7}
                    newp, info = place_on_path(pl[0]['pts'], posts[k].get('on_path', {}) | {'sx': posts[k]['sx'], 'sy': posts[k]['sy']}, g)
                    posts[k].update(x=newp['x'], y=newp['y'], yaw_deg=newp['yaw_deg'])
                    info['plan_t'] = round(pl[0]['t'] - t_run, 3)
                    rec.setdefault('on_path', {})[k] = info
                spawn_post(k, posts[k]['appear'] + (f' t_plan={t_plan - t_run:.2f}' if t_plan else ''))
            time.sleep(0.02)
    if any(parse_appear(pp['appear'])[0] != 'start' for pp in posts):
        threading.Thread(target=appear_loop, daemon=True).start()
    res = rig.navigate(route, '', cap)
    rig.spin_for(1.0)
    stop.set()
    time.sleep(0.3)
    with rig.lock:
        rig.rec = None
    t_end = time.time()
    # 6. 정리: 기둥 제거 (gz 목록으로 확인, [11-03 S5]) → 영역 복원 → costmap clear + 확인 (P6)
    remove_after = sweep_corner_models(mr, names.values())
    if remove_after['still'] or any(not ok for t, _, ok in remove_after['remove'] if t == 0):
        print(f'[{sid}] 기둥 제거 {remove_after}', flush=True)
    rig.cmd_pub.publish(Twist())
    rig.set_area(1)
    rig.spin_for(1.0)
    clean = None
    for attempt in range(3):
        t_cl = time.time()
        rig.clear_costmaps()
        t_wait = time.time() + 5.0
        while time.time() < t_wait and not all(w in rig.cm and rig.cm[w][0] > t_cl + 0.6 for w in ('global', 'local')):
            rig.spin_for(0.2)
        rc = region_counts(rig, posts, set(names), static, a.vis_thresh, base_g, STALE_WALL_R)
        clean = {'attempt': attempt + 1, 'counts': rc}
        if not any(n for n in rc['g'] + rc['l'] if n):
            break
    stale = any(n for n in clean['counts']['g'] + clean['counts']['l'] if n)
    if stale:
        ks = sorted(names)
        state['stale'] = {'id': sid, 'posts': [posts[k] for k in ks], 'base_g': {i: base_g.get(k, set()) for i, k in enumerate(ks)}}
    # 7. 지표
    run = {'result': res.get('status'), 'sec': res.get('sec'), 'err_msg': res.get('error_msg'),
           'plc_mode': os.environ.get('SIM_SAFETY_PLC', 'stub').strip().lower()}
    rec_err = res.get('error_code')
    pr = [pp['x'] for pp in posts] + [x for x, _, _ in route] + [sx]
    py = [pp['y'] for pp in posts] + [y for _, y, _ in route] + [sy]
    wall_box = [min(pr) - 1.5, min(py) - 1.5, max(pr) + 1.5, max(py) + 1.5]
    walls = static.boundary_cells(*wall_box) if static else None
    st_pose = p0 or p
    corner_metrics(rec, run, posts, st_pose, t_run, t_obs, t_end, spawn, walls)
    run['error_code'] = rec_err
    out = {'id': sid, 'case': {k2: v for k2, v in c.items() if k2 != 'posts'}, 'posts': posts,
           'time': datetime.datetime.now().strftime('%F %T'), 'case0': case0, 'cpu_start': cpu0,
           'staging_true': [round(st_pose[0], 4), round(st_pose[1], 4), round(math.degrees(st_pose[2]), 2)],
           'odom_truth_dyaw_deg': odom_dyaw, 'tf_minus_truth': tf_err, 'truth_topic': state.get('truth_topic'),
           'grid_phase': [grid_phase(pp, static.ox, static.oy, static.res) if static else None for pp in posts],
           'spawn': {str(k2): v for k2, v in spawn.items()}, 'spawn_log': spawn_log, 'stale_prev': stale_prev,
           'sweep_pre': sweep_pre, 'remove_after': remove_after,
           'clean_after': clean, 'stale_after': stale, 'wall_box': wall_box, 'base_g': {str(k2): sorted(v) for k2, v in base_g.items()},
           'keys': {'t_obs': t_obs, 't_run': t_run, 't_end': t_end}, 'run': run}
    json.dump(out, open(os.path.join(d, 'shot.json'), 'w'), ensure_ascii=False, indent=1)
    json.dump(rec, open(os.path.join(d, 'raw.json'), 'w'), ensure_ascii=False)
    summary.write(json.dumps(out, ensure_ascii=False) + '\n')
    print(f"[{sid}] {run['result']} {run['sec']}s terminal={run['terminal']} flags={run['flags']} "
          f"min_post_gap={run['min_post_gap']} fpo_min={run['fpo_at_min_gap']} stale={stale}", flush=True)
    rig.spin_for(2.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cases')
    ap.add_argument('--out')
    ap.add_argument('--summarize', default='')
    ap.add_argument('--recompute', default='')
    ap.add_argument('--dry-run', action='store_true', help='판 순서만 출력 (ROS 불필요)')
    ap.add_argument('--seed', type=int, default=None, help='판 순서 섞기 (없으면 시각으로 만들고 기록)')
    ap.add_argument('--map', default=os.environ.get('MAP') or DEFAULT_MAP, help='정적 지도 yaml (벽 칸 제외·벽 간격)')
    ap.add_argument('--cap', type=float, default=180.0)
    ap.add_argument('--settle', type=float, default=3.0, help='start 기둥 생성 뒤 costmap 반영 대기 s')
    ap.add_argument('--cpu-max', type=float, default=55.0)
    ap.add_argument('--probe-hz', type=float, default=5.0)
    ap.add_argument('--vis-thresh', type=int, default=LETHAL, help='가시성 칸 문턱 (254 권장 — 253 은 벽 inflation 이 덮는다)')
    ap.add_argument('--only', default='', help="쉼표로 case id, glob 가능 (예: 'S1_*')")
    ap.add_argument('--envelope', default='', help='S1 rig 폴더 → g_nom 기둥 자리 출력 (ROS 불필요)')
    ap.add_argument('--repeat', type=int, default=0, help='case repeat 덮어쓰기')
    a = ap.parse_args()
    if a.summarize:
        summarize(a.summarize)
        return
    if a.recompute:
        recompute(a.recompute, a.map)
        return
    if a.envelope:
        envelope(a.envelope)
        return
    import yaml
    if a.seed is None:
        a.seed = int(time.time()) % 100000
    cases = yaml.safe_load(open(a.cases))
    shots = expand_cases(cases, a.seed, a.only.split(',') if a.only else None, a.repeat)
    if a.dry_run:
        print(f'seed {a.seed}: {len(shots)} shots')
        for s in shots:
            print(s['shot_id'], s['staging'], [(pp['name'], pp['x'], pp['y'], pp['appear']) for pp in s['posts']])
        return

    import rclpy
    from geometry_msgs.msg import Twist
    import maneuver_rig as mr
    import pose_logger
    static = StaticMap(a.map) if os.path.exists(a.map) else None
    os.makedirs(a.out, exist_ok=True)
    CornerRig = corner_rig_class()
    threading.Thread(target=pose_logger.reader, args=(mr.MODEL,), daemon=True).start()
    rclpy.init()
    rig = CornerRig()
    rig.spin_for(3.0)
    state = {'stale': None, 'truth_topic': rig.attach_truth(),
             'pv_topic': rig.attach_log('/path_static_collision_info', 'pv_static', ('replan_request', 'hit_x', 'hit_y')),
             'replan_topic': rig.attach_log('/request_replan', 'request_replan')}
    json.dump({'args': vars(a), 'order': [s['shot_id'] for s in shots], 'field_cfg': P.FIELD_CFG,
               'truth_topic': state['truth_topic'], 'pv_topic': state['pv_topic'], 'replan_topic': state['replan_topic'],
               'static_map': static.path if static else None,
               'env': {k: os.environ.get(k) for k in ENV_KEYS}},
              open(os.path.join(a.out, 'rig_args.json'), 'w'), indent=1, ensure_ascii=False)
    print(f'[corner_rig] seed {a.seed}, {len(shots)} shots, truth_topic={state["truth_topic"]}, map={a.map}', flush=True)
    import signal

    def _stop(*_):
        if rig.active_gh is not None:
            rig.active_gh.cancel_goal_async()
            rig.spin_for(1.0)
        rig.cmd_pub.publish(Twist())
        rig.set_area(1)
        os._exit(1)
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    summary = open(os.path.join(a.out, 'summary.jsonl'), 'a', buffering=1)
    for s in shots:
        run_shot(rig, a, s, summary, mr, Twist, static, state)
        if state.get('stale_n', 0) >= STALE_ABORT_N:   # [11-03 S5] 남은 lethal 이 안 지워지면 판을 태우지 말고 멈춘다
            print(f"[corner_rig] INVALID_STALE {state['stale_n']} 판 연속 — 중단 (원인: shot.json 의 remove_after·sweep_pre)",
                  flush=True)
            break
    rig.set_area(1)
    rig.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
