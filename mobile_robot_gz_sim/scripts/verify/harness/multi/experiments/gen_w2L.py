#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-08 W2-L] 사용자 원래 상황의 롱런 재현 세트 (시나리오 w2L_*.json + 계획 op_w2L_*.txt + 목록) 를 만들고 검증한다.

사용자 (10-08 보충): "롱런을 돌려놓은 상황에서 장애물을 로봇의 출발 위치에서 5m에 두고 … 로봇을 출발 시키고 … 원래라면 3m 쯤에서
감지해서 한번 pause 걸리고 replanning 해서 출발하는데, 반복적으로 하다보면 가끔씩 로봇이 장애물 앞까지 접근한 후 멈춘 후에 다시
회피 주행하는 경우가 있어서 원인을 파악하고 싶었어."

    python3 gen_w2L.py              # 배치 점검표를 찍고 scenarios/w2L_*.json, plans/op_w2L_*.txt, 목록 파일을 (다시) 쓴다
    python3 gen_w2L.py --check      # 쓰지 않고 배치 점검표만
    python3 gen_w2L.py --validate   # 써 둔 계획을 run_plan.sh·ab_queue.sh 처럼 풀어 relay argparse·field graph·지도·overlay 점검

설계 (W2-L):
  * 1 대, net_grid34 + keepout, world:grid34, amhs 그대로 (v1 POLICY = amhs fleet yaml, v2_enable true).
  * 상자 0.6 m 하나를 판 처음에 놓고 판 끝까지 그대로 둔다 (box_add 한 번, box_remove 없음).
  * 시나리오 loop (횟수 없음 = 판 끝까지) 안에서 작업 두 개를 차례로 보낸다 — 매 바퀴 S 에서 **정지 상태로 새 명령** 을 받는다:
      job1  S → S_PRE (0.5 m 앞, 첫 goal 이 지금 자리가 아니게) → 상자를 지나 → W_NE3 (V3 모서리) → W_SE3 → G (H2)
      job2  G → G_PRE → W_SW → [W_NW →] S   (다른 차선 H2·V1 로 돌아온다, 한 방향 고리 24.8 m)
    route-loop 모드 (--route + split_loop_jobs) 대신 시나리오 loop 를 쓴 까닭: loop 모드에는 상자 단계가 없고, split_loop_jobs 는
    나누는 자리를 노선 가운데 쪽에서 스스로 고르므로 S 를 작업 끝으로 못 박을 수 없다. 시나리오 loop 는 op_l2_D (걸침 상자
    13 바퀴) 에서 쓴 형식이고 field 재전송 (expect any + field_resend true) 도 같이 된다.
  * 매 작업 시작 때 BT moduler33 의 InitSequence (RunNTimes 1, goal 마다) 가 global·local costmap 을 통째로 지운다
    (op_pvB_13 r1.log: 'Initializing...' 42 = 'Begin navigating' 42). 그래서 앞 바퀴나 돌아오는 길 (H2 에서 V3 통로로
    보이는 (i) 상자) 에서 찍힌 상자는 다음 job1 의 경로 계획 전에 사라진다 — 매 바퀴 상자가 '처음 보이는' 상황이 된다.
    S 에서 상자 표면은 4.7 m (센서 marking 3.0 m 밖) 이라 출발 때 계획 경로는 늘 상자를 지난다.
  * 배치 두 가지 (같은 고리, S·상자만 다름):
      (i)  교차로 밖 — 상자 앞면 3.0 m 앞 (중심 3.3 m) 이 fleet `_in_junction` 거짓. 정상·늦은 HIT 자리 모두 교차로 비우기 없음.
      (ii) 사용자 꼴 — 그 자리가 교차로 안 (V2 교차로). 정상 HIT 뒤 교차로 비우기 (0.2 m/s) 가 pause 를 미룬다 (Q45·J1 자리).
  * 판 네 개: op_w2L_{i,ii}_{bug,fix}. *_bug 는 '#env PV_OVERLAY=@OVERLAYS@/pv_bug_ws/install' (amhs 원본
    path_validator_node_bk261008.cpp f0187838 을 따로 빌드한 overlay) — 나머지는 같다. *_fix 는 overlay 없이 main install
    (amhs fb612f3e 빌드 c1edf62b). 모두 '#env SIM_OPS=1', '#env GCM_PROBE=1', relay FF + '--reroute-policy field'.
  * 계획에 --junction 은 넣지 않는다 (W2 R1~R6 과 같게 — relay 흐름제어 pause 가 접근 구간에 섞이지 않게).
    점검표에는 op_l2_D 의 교차로 사각형 (relay --junction, 접근 1.2 m) 기준 위치도 참고로 적는다.
분석: experiments/approach_report.py <판 폴더> (접근 회차별 HIT·pause·정지 거리, stopped_by, 교차로 비우기, M-6, probe).
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
H = os.path.dirname(HERE)                                     # harness/multi
V = os.path.abspath(os.path.join(H, '..', '..'))              # scripts/verify
REPO = os.path.abspath(os.path.join(H, '../../../../..'))     # amr-gz-sim-example
SCEN = os.path.join(HERE, 'scenarios')
PLANS = os.path.join(HERE, 'plans')
RUNS_ROOT = _SP.SIM_RUNS
LIST_DIR = os.path.join(RUNS_ROOT, 'op_w2L')
LIST_FILE = os.path.join(LIST_DIR, 'w2L_list.txt')
MAPY = os.path.join(REPO, 'mobile_robot_gz_sim/maps/net_grid34.yaml')
MASKY = os.path.join(REPO, 'mobile_robot_gz_sim/maps/net_grid34_keepout.yaml')
BUG_OVERLAY = _SP.SIM_OVERLAY_ROOT + '/pv_bug_ws/install'
MINUTES = 45

FIELD_TAIL = '--no-blocked-report --phase-map field --neighbor-info field --resend-delay 1.0 --reroute-policy field'
MAPS = ('@REPO@/mobile_robot_gz_sim/maps/net_grid34.yaml+@REPO@/mobile_robot_gz_sim/maps/net_grid34_keepout.yaml')
MD5 = ('amhs fleet fe840bfb/11621bd6 (v2_enable true), nav2_params 9c5f51fd (obstacle_max_range 3.0), navmgr f61fdd7e, '
       'path_validator fb612f3e (build c1edf62b) / 원본 bk261008 f0187838 (overlay), params 604f8d8e, BT moduler33 b14e209b, relay dd04d27a')

# ---- 판 상수 (fleet_decision.yaml 11621bd6 / nav2_params 9c5f51fd / path_validator.params 604f8d8e) ----
HALF = 0.315            # footprint 반폭
INSCRIBED = 0.335       # global costmap inscribed (footprint 0.32/0.315 + padding 0.02)
VIEW = 3.0              # obstacle_max_range (base_link 기준)
J_PROBE, J_DIRS, J_CLR = 1.2, 3, 0.3          # junction_probe_m, junction_open_dirs, _in_junction 의 _map_free clearance
RELAY_JX = {            # op_l2_D 의 relay --junction 사각형 (참고용, W2-L 계획에는 안 넣음)
    'H1V1': (-18.90, 3.10, -17.10, 4.90), 'H1V2': (-13.90, 3.10, -12.10, 4.90), 'H1V3': (-8.90, 3.10, -7.10, 4.90),
    'H1V4': (-3.90, 3.10, -2.10, 4.90)}
RELAY_APPROACH = 1.2    # relay --junction-approach-m 기본

Y_H1, Y_H2 = 3.60, 0.40
X_V1, X_V3 = -17.6, -8.4
BOX = 0.6
COMMON_WP = {           # 이름: (x, y, yaw) — 고리 V1–V3 (H1 동행 → V3 남행 → H2 서행 → V1 북행)
    'W_NE3': (X_V3, Y_H1, 0), 'W_SE3': (X_V3, Y_H2, -90), 'G': (-10.5, Y_H2, 180), 'G_PRE': (-11.0, Y_H2, 180),
    'W_SW': (X_V1, Y_H2, 180), 'W_NW': (X_V1, Y_H1, 90)}

PLACEMENTS = {
    'i': {'S': (X_V1, Y_H1, 0), 'box': (-12.6, Y_H1),
          'job2': ['G_PRE', 'W_SW', 'S'],
          'title': '(i) 교차로 밖: S = V1 모서리 (-17.6,3.6) 동쪽 향함, 상자 (-12.6,3.6) V2 교차로 입구'},
    'ii': {'S': (-15.0, Y_H1, 0), 'box': (-10.0, Y_H1),
           'job2': ['G_PRE', 'W_SW', 'W_NW', 'S'],
           'title': '(ii) 사용자 꼴: S (-15.0,3.6) 블록 직선, 상자 (-10.0,3.6) (Q45·W2 H1J1 자리), 정상 HIT 가 V2 교차로 안'},
}
JOB1 = ['S_PRE', 'W_NE3', 'W_SE3', 'G']
SLEEP_S, SLEEP_G = 2, 0          # S 에서 다음 명령 전 대기 (정지 상태 확인), G 에서는 바로

# 바퀴 시간 추정 (op_w2_04_lateral_pvC poses: 직선 0.47 m/s, 모서리 1 개 ≈ 5 s, 작업 시작 지연 ≈ 3 s + 도착 감속 ≈ 2 s,
# op_pf_02_q45b: 고정 상자 사건 = 정지 18 s + 감속·가속 ≈ 3 s + 우회 ≈ 0.5 m)
V_STRAIGHT, T_CORNER, T_JOB, T_EVENT, T_JX = 0.47, 5.0, 5.0, 22.0, 3.0


# ------------------------------------------------------------------ 지도
def load_pgm(yaml_path):
    import yaml
    m = yaml.safe_load(open(yaml_path))
    with open(os.path.join(os.path.dirname(yaml_path), m['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        ln = f.readline()
        while ln.startswith(b'#'):
            ln = f.readline()
        w, h = map(int, ln.split())
        f.readline()
        d = f.read()
    return m, w, h, d


class Map:
    def __init__(self):
        self.m, self.w, self.h, self.d = load_pgm(MAPY)
        self.res, self.ox, self.oy = self.m['resolution'], self.m['origin'][0], self.m['origin'][1]
        free_t = self.m['free_thresh']
        # map_server trinary → /map 값 (100 / 0 / -1). fleet _map_free_mask = 0 <= v < 50
        self.free = bytearray(self.w * self.h)
        for gy in range(self.h):
            row = (self.h - 1 - gy) * self.w
            for gx in range(self.w):
                p = (255 - self.d[row + gx]) / 255.0
                self.free[gy * self.w + gx] = 1 if p < free_t else 0
        self.km, kw, kh, self.kd = load_pgm(MASKY)
        assert (kw, kh) == (self.w, self.h)

    def cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def is_free_cell(self, gx, gy):
        return 0 <= gx < self.w and 0 <= gy < self.h and self.free[gy * self.w + gx] == 1

    def map_free(self, x, y, c):
        """fleet_decision_node._map_free 그대로 (원판 반경 c)."""
        n = max(1, int(c / self.res))
        cx, cy = self.cell(x, y)
        for dx in range(-n, n + 1):
            for dy in range(-n, n + 1):
                if dx * dx + dy * dy > n * n:
                    continue
                if not self.is_free_cell(cx + dx, cy + dy):
                    return False
        return True

    def in_junction(self, x, y):
        """fleet_decision_node._in_junction 그대로 (probe 1.2 m, 0.3 m 간격, clearance 0.3, 3 방향)."""
        od = 0
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            steps = max(1, int(J_PROBE / 0.3))
            ok = True
            for i in range(1, steps + 1):
                t = J_PROBE * i / steps
                if not self.map_free(x + dx * t, y + dy * t, J_CLR):
                    ok = False
                    break
            od += ok
        return od >= J_DIRS

    def occ_in_rect(self, x0, y0, x1, y1):
        """사각형 안 점유/unknown 칸 수 (칸 중심 기준)."""
        n = 0
        gx0, gy0 = self.cell(min(x0, x1), min(y0, y1))
        gx1, gy1 = self.cell(max(x0, x1), max(y0, y1))
        for gx in range(gx0, gx1 + 1):
            for gy in range(gy0, gy1 + 1):
                cx, cy = self.ox + (gx + 0.5) * self.res, self.oy + (gy + 0.5) * self.res
                if min(x0, x1) <= cx <= max(x0, x1) and min(y0, y1) <= cy <= max(y0, y1) and not self.is_free_cell(gx, gy):
                    n += 1
        return n

    def wall_gap_y(self, x, y, sign, lim=3.0):
        """(x, y) 에서 sign 방향 (+1 북, -1 남) 으로 첫 점유 칸 가장자리까지 거리."""
        step = self.res / 2
        t = 0.0
        while t < lim:
            gx, gy = self.cell(x, y + sign * t)
            if not self.is_free_cell(gx, gy):
                edge = self.oy + (gy + (0 if sign > 0 else 1)) * self.res
                return abs(edge - y)
            t += step
        return lim

    def keepout_val(self, x, y):
        gx, gy = self.cell(x, y)
        if not (0 <= gx < self.w and 0 <= gy < self.h):
            return None
        v = self.kd[(self.h - 1 - gy) * self.w + gx]
        return (255 - v) / 255.0          # 0 = 자유, 1 = 금지 (scale 모드)

    def visible(self, x0, y0, bx, by, size):
        """로봇 중심에서 상자 가운데·네 모서리 중 하나라도 지도 벽에 안 가리고 보이나."""
        h = size / 2 - 0.02
        for (tx, ty) in ((bx, by), (bx - h, by - h), (bx - h, by + h), (bx + h, by - h), (bx + h, by + h)):
            L = math.hypot(tx - x0, ty - y0)
            n = max(1, int(L / (self.res / 2)))
            ok = True
            for k in range(1, n):
                t = k / n
                gx, gy = self.cell(x0 + (tx - x0) * t, y0 + (ty - y0) * t)
                if not self.is_free_cell(gx, gy):
                    ok = False
                    break
            if ok:
                return True
        return False


def surf(px, py, bx, by, s):
    h = s / 2
    return math.hypot(max(abs(px - bx) - h, 0.0), max(abs(py - by) - h, 0.0))


def relay_zone_at(x, y, approach):
    for n, (x0, y0, x1, y1) in RELAY_JX.items():
        if x0 - approach <= x <= x1 + approach and y0 <= y <= y1:
            return n
    return None


def polyline(start, wps, names):
    pts = [start[:2]] + [wps[n][:2] for n in names]
    L = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    return pts, L


def corners(start, wps, names):
    """노선 안 꺾임 수 (45° 넘게) + 마지막 goal yaw 와 도착 방향 차가 45° 넘으면 1."""
    pts = [start[:2]] + [wps[n][:2] for n in names]
    hs = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(pts, pts[1:]) if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6]
    n = sum(1 for a, b in zip(hs, hs[1:]) if abs((b - a + math.pi) % (2 * math.pi) - math.pi) > math.radians(45))
    fy = math.radians(wps[names[-1]][2])
    if hs and abs((fy - hs[-1] + math.pi) % (2 * math.pi) - math.pi) > math.radians(45):
        n += 1
    return n


def sample(pts, step=0.05):
    out = []
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(L / step))
        for k in range(n):
            t = k / n
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    out.append(pts[-1])
    return out


# ------------------------------------------------------------------ 배치 점검
def wps_for(key):
    p = PLACEMENTS[key]
    w = dict(COMMON_WP)
    sx, sy, syaw = p['S']
    w['S'] = (sx, sy, syaw)
    w['S_PRE'] = (round(sx + 0.5, 2), sy, 0)
    return w


def check_placement(M, key, out):
    """배치 하나를 점검해 표를 찍고 오류 목록을 돌려준다."""
    p = PLACEMENTS[key]
    wps = wps_for(key)
    errs = []
    sx, sy, _ = p['S']
    bx, by = p['box']
    face = bx - BOX / 2
    out.append(f'== {p["title"]}')
    # 1) S·상자 기하
    d_sc = math.hypot(bx - sx, by - sy)
    out.append(f'   S ({sx:.2f},{sy:.2f}) → 상자 중심 {d_sc:.2f} m, 앞면 {d_sc - BOX / 2:.2f} m, 같은 차선 y {sy:.2f} = {by:.2f}: '
               f'{"OK" if abs(sy - by) < 1e-6 else "다름"}')
    if abs(d_sc - 5.0) > 1e-6 or abs(sy - by) > 1e-6:
        errs.append('S 와 상자가 같은 차선 5.0 m 가 아님')
    s_start = surf(sx, sy, bx, by, BOX)
    if s_start <= VIEW + 0.3:
        errs.append(f'S 에서 상자 표면 {s_start:.2f} m — 출발 때 이미 marking 범위 (≤ {VIEW}+0.3)')
    # 직선: S→상자 사이 차선 중심선 위 발자국이 지도 벽과 겹치지 않는가
    occ_lane = M.occ_in_rect(sx, sy - HALF, face, sy + HALF)
    out.append(f'   S→상자 직선 발자국 (y {sy - HALF:.3f}~{sy + HALF:.3f}) 안 지도 점유 칸 {occ_lane}')
    if occ_lane:
        errs.append('S→상자 직선 발자국에 벽')
    # 2) 상자 자유공간
    inside = M.occ_in_rect(bx - BOX / 2, by - BOX / 2, bx + BOX / 2, by + BOX / 2)
    n_g, s_g = M.wall_gap_y(bx, by + BOX / 2, +1), M.wall_gap_y(bx, by - BOX / 2, -1)
    out.append(f'   상자 [{bx - BOX / 2:.2f},{bx + BOX / 2:.2f}]×[{by - BOX / 2:.2f},{by + BOX / 2:.2f}] 안 점유 칸 {inside}, '
               f'위 벽까지 {n_g:.2f} m, 아래 벽까지 {s_g:.2f} m')
    if inside:
        errs.append('상자가 지도 자유공간 밖')
    # 3) 우회 띠 (planner lethal 기준: 중심이 상자·벽에서 inscribed 0.335 밖)
    for side, gap, base in (('북', n_g, by + BOX / 2), ('남', s_g, by - BOX / 2)):
        band = gap - 2 * INSCRIBED
        if band > 0:
            yc = base + (gap / 2) * (1 if side == '북' else -1)
            kv = M.keepout_val(bx, yc)
            out.append(f'   우회 띠 {side}: 중심 허용 폭 {band:.2f} m (y≈{yc:.2f}, 상자·벽 간격 각 {gap / 2 - HALF:.2f} m), '
                       f'keepout 값 {kv:.2f}' + (' (금지 칸 아님 — 비용만)' if kv is not None and kv < 0.99 else ''))
    bands = [g - 2 * INSCRIBED for g in (n_g, s_g)]
    if max(bands) < 0.10:
        errs.append(f'우회 띠 부족 (북 {bands[0]:.2f}, 남 {bands[1]:.2f})')
    # 우회 경로 하나를 실제로 그려 발자국 + 0.05 가 벽·상자에 안 닿는지
    yd = by + BOX / 2 + n_g / 2
    det = [(face - 1.6, by), (face - 0.4, yd), (bx + BOX / 2 + 0.4, yd), (bx + BOX / 2 + 1.6, by)]
    bad = 0
    for (x, y) in sample(det, 0.05):
        if M.occ_in_rect(x - HALF - 0.05, y - HALF - 0.05, x + HALF + 0.05, y + HALF + 0.05):
            bad += 1
        if surf(x, y, bx, by, BOX + 2 * HALF + 0.1) == 0.0 and abs(y - by) < BOX / 2 + HALF + 0.05:
            bad += 1
    out.append(f'   우회 예시 (y {by:.2f} → {yd:.2f} → {by:.2f}, 상자 앞뒤 1.6 m): 발자국+0.05 충돌 표본 {bad}')
    if bad:
        errs.append('우회 예시 경로가 벽·상자와 겹침')
    # 4) 교차로 (fleet _in_junction) — 차선 위 구간
    xs = [round(sx - 0.5 + 0.05 * i, 2) for i in range(int((bx - sx + 1.0) / 0.05) + 1)]
    zones, cur = [], None
    for x in xs:
        j = M.in_junction(x, by)
        if j and cur is None:
            cur = [x, x]
        elif j:
            cur[1] = x
        elif cur is not None:
            zones.append(tuple(cur))
            cur = None
    if cur is not None:
        zones.append(tuple(cur))
    out.append(f'   fleet 교차로 구간 (y {by:.2f}, x {xs[0]:.2f}~{xs[-1]:.2f}, 0.05 m): ' +
               (', '.join(f'[{a:.2f},{b:.2f}]' for a, b in zones) or '없음'))

    def jx(x):
        return M.in_junction(x, by)

    def nearest_edge(x):
        """x 에서 가장 가까운 교차로 경계까지 거리 (밖이면 +, 안이면 −)."""
        best = None
        for a, b in zones:
            d = min(abs(x - a), abs(x - b))
            if a <= x <= b:
                d = -d
            if best is None or abs(d) < abs(best):
                best = d
        return best
    pts = [('S (출발)', sx), ('앞면 3.0 m 점 (중심 3.3 m)', face - VIEW)]
    pts += [('정상 HIT 중심 3.1 m', bx - 3.1), ('정상 정지 중심 2.8 m', bx - 2.8)]
    pts += [('늦은 HIT 표면 2.0 m', face - 2.0), ('늦은 HIT 표면 1.4 m', face - 1.4), ('controller 정지 표면 0.65 m', face - 0.65)]
    for name, x in pts:
        e = nearest_edge(x)
        rz = relay_zone_at(x, by, RELAY_APPROACH)
        out.append(f'     {name:28s} x {x:7.2f}: fleet 교차로 {"안" if jx(x) else "밖"}'
                   + (f' (경계까지 {abs(e):.2f} m)' if e is not None else '')
                   + f' | relay 사각형+1.2 m {rz or "밖"} (계획에 --junction 없음 — 참고)')
    p3 = face - VIEW
    if key == 'i':
        for name, x in pts[1:6]:
            if jx(x):
                errs.append(f'(i) 인데 {name} (x {x:.2f}) 가 교차로 안')
        e = nearest_edge(p3)
        if e is not None and e < 0.3:
            errs.append(f'(i) 3 m 점이 교차로 경계에 너무 가깝다 ({e:.2f} m < 0.3, fleet 캐시 0.25 m)')
    else:
        if not jx(p3) or not jx(bx - 3.1):
            errs.append('(ii) 인데 3 m 점·정상 HIT 자리가 교차로 밖')
    # 5) 가시성: job2 (돌아오는 길) 에서 상자가 3.0 m 안에 보이는가 (찍혀도 job1 시작 때 BT 가 지운다 — 참고)
    g = wps['G']
    pts2, L2 = polyline(g, wps, p['job2'])
    vis2 = [surf(x, y, bx, by, BOX) for (x, y) in sample(pts2, 0.1) if M.visible(x, y, bx, by, BOX)]
    vmin2 = min(vis2) if vis2 else None
    pts1, L1 = polyline(p['S'], wps, JOB1)
    seen_at_s = M.visible(sx, sy, bx, by, BOX)
    out.append(f'   가시: S 에서 {"보임" if seen_at_s else "가림"} 표면 {s_start:.2f} m (> {VIEW} → 출발 때 costmap 에 없음); '
               f'job2 중 보이는 최소 표면 {f"{vmin2:.2f} m" if vmin2 is not None else "안 보임"}'
               + (' → job2 에 찍힘, 다음 job1 InitSequence ClearCostmapsPair 로 지워짐' if vmin2 is not None and vmin2 <= VIEW else ''))
    # 6) 노드 자유공간
    for n, (x, y, _) in wps.items():
        if not M.map_free(x, y, 0.35):
            errs.append(f'waypoint {n} ({x},{y}) 둘레 0.35 m 에 벽')
    # 7) 바퀴 시간
    c1, c2 = corners(p['S'], wps, JOB1), corners(g, wps, p['job2'])
    t = (L1 + L2) / V_STRAIGHT + (c1 + c2) * T_CORNER + 2 * T_JOB + SLEEP_S + SLEEP_G + T_EVENT + (T_JX if key == 'ii' else 0)
    usable = MINUTES * 60 - 10
    out.append(f'   노선: job1 {" > ".join(JOB1)} {L1:.1f} m (꺾임 {c1}), job2 {" > ".join(p["job2"])} {L2:.1f} m (꺾임 {c2}), '
               f'고리 {L1 + L2:.1f} m')
    out.append(f'   바퀴 시간 추정 {t:.0f} s (직선 {V_STRAIGHT} m/s, 꺾임 {T_CORNER:.0f} s, 작업 {T_JOB:.0f} s×2, 대기 {SLEEP_S}+{SLEEP_G} s, '
               f'상자 사건 {T_EVENT:.0f} s{f" + 교차로 비우기 {T_JX:.0f} s" if key == "ii" else ""}) → {MINUTES} 분 판 ≈ {usable / t:.1f} 바퀴 '
               f'(40 분이면 {(40 * 60 - 10) / t:.1f})')
    return errs, {'lap_s': t, 'laps': usable / t, 'L1': L1, 'L2': L2, 'zones': zones}


# ------------------------------------------------------------------ 시나리오·계획
def scenario(key):
    p = PLACEMENTS[key]
    bx, by = p['box']
    common = {'expect': 'any', 'field_resend': True, 'start_timeout': 120, 'goal_timeout': 420}
    loop_steps = [dict({'step': 'route', 'names': list(JOB1)}, **common)]
    if SLEEP_G:
        loop_steps.append({'step': 'sleep', 'sec': SLEEP_G})
    loop_steps.append(dict({'step': 'route', 'names': list(p['job2'])}, **common))
    loop_steps.append({'step': 'sleep', 'sec': SLEEP_S})
    desc = (f'[10-08 W2-L {key}] {p["title"]}. 상자 0.6 m 를 판 처음에 놓고 끝까지 둔다. loop (횟수 없음) = job1 '
            f'{">".join(JOB1)} (S 에서 정지 상태로 새 명령, 5 m 앞 상자를 지나 G) + job2 {">".join(p["job2"])} (다른 차선 H2·V1 로 S 복귀) '
            f'+ S 에서 {SLEEP_S} s. 매 job 시작 때 BT InitSequence 가 global costmap 을 지우므로 매 바퀴 상자는 새로 보인다. '
            f'expect any + field_resend true (현장 ACS 재전송, UNEXPECTED 로 chain 이 멈추지 않게). 분석: experiments/approach_report.py.')
    return {'_설명': desc, 'robots': {'1': [
        {'step': 'mark', 'name': 'r1_up'},
        {'step': 'sleep', 'sec': 3},
        {'step': 'box_add', 'name': f'w2L_{key}_c06_fixed', 'x': bx, 'y': by, 'size': BOX},
        {'step': 'mark', 'name': 'box_fixed'},
        {'step': 'loop', 'steps': loop_steps},
    ]}}


def plan_text(key, variant, info):
    p = PLACEMENTS[key]
    wps = wps_for(key)
    name = f'op_w2L_{key}_{variant}'
    sx, sy, syaw = p['S']
    wp_args = ' '.join(f'--wp {n}:{x:.2f}:{y:.2f}:{yaw}' for n, (x, y, yaw) in wps.items())
    edges = '--lane-edge S>S_PRE --lane-edge G>G_PRE'
    head = [
        f'# [10-08 W2-L {key} {variant}] 사용자 원래 상황 롱런 재현 — {p["title"]}.',
        '#   S 에서 정지 상태로 새 명령 → 5 m 앞 고정 상자 (0.6 m, 판 내내) 감지·pause·replan·우회 → G → 다른 차선으로 S 복귀를 판 끝까지 되풀이.',
        f'#   {"path_validator = amhs 원본 (bk261008 f0187838) 을 따로 빌드한 overlay " + BUG_OVERLAY if variant == "bug" else "path_validator = amhs fb612f3e (main install c1edf62b, overlay 없음)"}.'
        f' 짝: op_w2L_{key}_{"fix" if variant == "bug" else "bug"} (이 줄과 PV_OVERLAY 만 다름).',
        f'#   기준 코드: {MD5}',
        f'#   기대 바퀴 {info["laps"]:.0f} 회 (추정 {info["lap_s"]:.0f} s/바퀴, {MINUTES} 분). 분석: python3 experiments/approach_report.py <판 폴더>',
        '#   생성: experiments/gen_w2L.py (손으로 고치지 말 것)',
        '#env SIM_OPS=1',
        '#env GCM_PROBE=1',
        # [10-08 W2-L 리뷰] 45 분 판 dump 추정: 상자 3.5 m 안 tick ~100-120/바퀴 × 25 + diff ~20/분 × 45 ≈ 3500-4000 → 4000 은 끝 바퀴가 빠질 수 있어 8000 (dump ≈ 40 KB, 판당 ≤ 320 MB)
        '#env GCM_PROBE_ARGS=--max-dumps 8000',
    ]
    if variant == 'bug':
        head.append('#env PV_OVERLAY=@OVERLAYS@/pv_bug_ws/install')   # [10-30 이식] 계획에는 자리표시 (run_plan 이 SIM_OVERLAY_ROOT 로 치환)
    line = (f'@RUNS@/{name} {MINUTES} v1 {MAPS} world:grid34 - -- --robot 1:{sx}:{sy}:{syaw} -- {wp_args} '
            f'--scenario @REPO@/mobile_robot_gz_sim/scripts/verify/harness/multi/experiments/scenarios/w2L_{key}.json '
            f'--map-yaml @REPO@/mobile_robot_gz_sim/maps/net_grid34.yaml {edges} {FIELD_TAIL}')
    return name, '\n'.join(head) + '\n' + line + '\n'


ORDER = [('i', 'bug'), ('i', 'fix'), ('ii', 'bug'), ('ii', 'fix')]


# ------------------------------------------------------------------ 계획 검증 (run_plan.sh·ab_queue.sh 처럼)
def validate(names):
    sys.path.insert(0, V)
    import argparse as ap_mod
    import fleet_relay_server as R
    allok = True
    M = Map()
    for name in names:
        errs = []
        path = os.path.join(PLANS, name + '.txt')
        raw = open(path, encoding='utf-8').read()
        runs = os.path.join(RUNS_ROOT, name)
        txt = raw.replace('@RUNS@', runs).replace('@REPO@', REPO).replace('@OVERLAYS@', _SP.SIM_OVERLAY_ROOT)
        env = dict(l[len('#env'):].strip().split('=', 1) for l in txt.splitlines() if l.startswith('#env'))
        lines = [l for l in txt.splitlines() if l.strip() and not l.startswith('#')]
        print(f'===== {name}')
        if len(lines) != 1:
            errs.append(f'판 줄 {len(lines)} 개')
        f = lines[0].split()
        D, MIN, POL, MAPV, COR, LIM = f[:6]
        rest = f[6:]
        if rest[0] != '--':
            errs.append('6 칸 뒤 -- 없음')
        rest = rest[1:]
        i = rest.index('--')
        robots, relay = rest[:i], rest[i + 1:]
        if env.get('SIM_OPS') != '1' or env.get('GCM_PROBE') != '1':
            errs.append(f'env {env}')
        want_ov = BUG_OVERLAY if name.endswith('_bug') else None
        if env.get('PV_OVERLAY') != want_ov:
            errs.append(f'PV_OVERLAY {env.get("PV_OVERLAY")} ≠ {want_ov}')
        if want_ov:
            for fn in ('setup.bash', 'replan_monitor/lib/replan_monitor/path_validator_node',
                       'replan_monitor/share/replan_monitor/config/path_validator.params.yaml'):
                if not os.path.isfile(os.path.join(want_ov, fn)):
                    errs.append(f'overlay 파일 없음 {fn}')
        if D != os.path.join(runs, name):
            errs.append(f'판 폴더 {D}')
        if os.path.exists(runs):
            errs.append(f'결과 폴더가 이미 있다 {runs}')
        if not MIN.isdigit() or int(MIN) > 45:
            errs.append(f'분 {MIN}')
        if POL != 'v1' or LIM != '-' or COR != 'world:grid34':
            errs.append(f'POL/COR/LIM {POL} {COR} {LIM}')
        for mp in MAPV.split('+'):
            if not os.path.isfile(mp):
                errs.append(f'지도 없음 {mp}')
        if not os.path.isfile(os.path.join(REPO, 'mobile_robot_gz_sim/worlds/net_grid34.sdf')):
            errs.append('world net_grid34.sdf 없음')
        # relay argparse (main 을 parse_args 에서 멈춘다)
        cap = {}
        orig = ap_mod.ArgumentParser.parse_args

        def fake(self, args=None, namespace=None):
            cap['ns'] = orig(self, ['--robots', '/nonexistent/robots.json'] + relay, namespace)
            raise SystemExit(0)
        ap_mod.ArgumentParser.parse_args = fake
        try:
            R.main()
        except SystemExit:
            pass
        finally:
            ap_mod.ArgumentParser.parse_args = orig
        ns = cap.get('ns')
        if ns is None:
            errs.append('relay argparse 실패')
            print('  [X] ' + '\n  [X] '.join(errs))
            allok = False
            continue
        if (ns.reroute_policy, ns.phase_map, ns.neighbor_info, ns.resend_delay, ns.no_blocked_report) != \
                ('field', 'field', 'field', 1.0, True):
            errs.append('relay FF 옵션')
        if ns.junction:
            errs.append(f'--junction 이 있다 {ns.junction}')
        R.WAYPOINTS.clear()
        for spec in ns.wp:
            n, x, y, yaw = spec.split(':')
            R.WAYPOINTS[n] = (float(x), float(y), float(yaw))
        R.REROUTE_POLICY, R.LANE_GRAPH_MODE = ns.reroute_policy, ns.lane_graph
        scen = json.load(open(ns.scenario))['robots']
        try:
            ginfo = R._build_field_graph({}, scen, ns.lane_edge)
        except Exception as e:      # noqa
            errs.append(f'field graph {e}')
            ginfo = None
        key = name.split('_')[2]
        p = PLACEMENTS[key]
        steps = scen['1']
        boxes = [s for s in steps if s['step'] == 'box_add']
        loops = [s for s in steps if s['step'] == 'loop']
        if len(boxes) != 1 or any(s['step'] == 'box_remove' for s in steps) or len(loops) != 1:
            errs.append('상자 한 번 + loop 한 개 구조가 아님')
        lp = loops[0]
        if any(k in lp for k in ('count', 'sec', 'until')):
            errs.append('loop 에 count/sec/until 이 있다 (판 끝까지 돌아야 함)')
        rts = [s for s in lp['steps'] if s['step'] == 'route']
        if [r['names'] for r in rts] != [JOB1, p['job2']] or rts[1]['names'][-1] != 'S':
            errs.append('job1/job2 노선이 설계와 다름 (job2 끝 = S)')
        for r in rts:
            if r.get('expect') != 'any' or r.get('field_resend') is not True:
                errs.append('route expect any + field_resend true 아님')
            if not R._field_resend_wanted(r, r['expect']):
                errs.append('relay 가 field 재전송을 안 함')
            for n in r['names']:
                if n not in R.WAYPOINTS:
                    errs.append(f'waypoint 없음 {n}')
        rb = robots[1].split(':')
        start = (float(rb[1]), float(rb[2]), float(rb[3]))
        if start != tuple(float(v) for v in p['S']) or R.WAYPOINTS['S'] != start:
            errs.append(f'로봇 시작 {start} ≠ S {p["S"]}')
        b = boxes[0]
        if (b['x'], b['y'], b['size']) != (p['box'][0], p['box'][1], BOX):
            errs.append('상자 좌표')
        # 노선 경로 (relay refine_waypoints 그대로) — job1 이 상자를 지나고, 시작 자리 → 첫 goal 이 0.5 m 앞인가
        ref1 = R.refine_waypoints(JOB1)
        ref2 = R.refine_waypoints(p['job2'])
        poly1 = [start[:2]] + [(x, y) for (x, y, _, _) in ref1]
        on_path = min(surf(x, y, b['x'], b['y'], b['size']) for (x, y) in sample(poly1, 0.02))
        lat_over = HALF - (abs(b['y'] - start[1]) - b['size'] / 2)
        print(f'  relay argparse OK (reroute {ns.reroute_policy}, phase {ns.phase_map}, neighbor {ns.neighbor_info}, resend {ns.resend_delay}, '
              f'lane-edge {ns.lane_edge}, junction 없음), wp {len(ns.wp)}')
        if ginfo:
            print(f'  field graph: {ginfo}')
            for a2, b2 in (('S', 'S_PRE'), ('G', 'G_PRE')):
                if b2 not in R.LANE_GRAPH.get(a2, {}):
                    errs.append(f'graph 간선 없음 {a2}>{b2}')
            # 각 job 의 최종 goal 로 graph 경로가 있는가 (S·G 에서)
            for st, goal in (('S', 'G'), ('G', 'S')):
                seen, stack = {st}, [st]
                while stack:
                    u = stack.pop()
                    for v2 in R.LANE_GRAPH.get(u, {}):
                        if v2 not in seen:
                            seen.add(v2)
                            stack.append(v2)
                if goal not in seen:
                    errs.append(f'graph 에서 {st} → {goal} 경로 없음')
        print('  job1 refine: ' + ' > '.join(f'{n or "*"}({x:.1f},{y:.1f},{yaw:.0f})' for (x, y, yaw, n) in ref1))
        print('  job2 refine: ' + ' > '.join(f'{n or "*"}({x:.1f},{y:.1f},{yaw:.0f})' for (x, y, yaw, n) in ref2))
        print(f'  job1 경로 중심선 ↔ 상자 최소 {on_path:.3f} m (0 = 지남), 차체와 가로 겹침 {lat_over:.3f} m, '
              f'첫 goal S_PRE 까지 {math.hypot(R.WAYPOINTS["S_PRE"][0] - start[0], R.WAYPOINTS["S_PRE"][1] - start[1]):.2f} m')
        if on_path > 1e-6:
            errs.append('job1 경로가 상자를 안 지남')
        bad_wp = [n for n, v in R.WAYPOINTS.items() if not M.map_free(v[0], v[1], 0.35)]
        if bad_wp:
            errs.append(f'waypoint 자유공간 실패 {bad_wp}')
        print(f'  env: {env}')
        if errs:
            allok = False
            print('  [X] ' + '\n  [X] '.join(errs))
        else:
            print('  [O] 문제 없음')
    # 목록 파일
    if os.path.isfile(LIST_FILE):
        lst = [l.strip() for l in open(LIST_FILE) if l.strip() and not l.startswith('#')]
        want = [f'op_w2L_{k}_{v}' for k, v in ORDER]
        print(f'목록 {LIST_FILE}: {lst} {"OK" if lst == want else "≠ " + str(want)}')
        allok &= lst == want
        allok &= len(set(lst)) == len(lst)
    else:
        print(f'목록 없음 {LIST_FILE}')
        allok = False
    print('ALL OK' if allok else 'ERRORS')
    return allok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--check', action='store_true', help='쓰지 않고 배치 점검표만')
    ap.add_argument('--validate', action='store_true', help='써 둔 계획을 검증')
    a = ap.parse_args()
    if a.validate:
        sys.exit(0 if validate([f'op_w2L_{k}_{v}' for k, v in ORDER]) else 1)
    M = Map()
    out, infos, errs = [], {}, []
    for key in PLACEMENTS:
        e, info = check_placement(M, key, out)
        infos[key] = info
        errs += [f'({key}) {x}' for x in e]
    print('\n'.join(out))
    if errs:
        print('[X] ' + '\n[X] '.join(errs))
        sys.exit(1)
    if a.check:
        print('[O] 배치 점검 통과 (--check: 쓰지 않음)')
        return
    for key in PLACEMENTS:
        with open(os.path.join(SCEN, f'w2L_{key}.json'), 'w', encoding='utf-8') as f:
            json.dump(scenario(key), f, ensure_ascii=False, indent=1)
            f.write('\n')
        print(f'-> scenarios/w2L_{key}.json')
    names = []
    for key, var in ORDER:
        name, txt = plan_text(key, var, infos[key])
        with open(os.path.join(PLANS, name + '.txt'), 'w', encoding='utf-8') as f:
            f.write(txt)
        names.append(name)
        print(f'-> plans/{name}.txt')
    os.makedirs(LIST_DIR, exist_ok=True)
    with open(LIST_FILE, 'w', encoding='utf-8') as f:
        f.write('# [10-08 W2-L] 사용자 원래 상황 롱런 재현 (gen_w2L.py). 순서: i_bug, i_fix, ii_bug, ii_fix\n')
        f.write('\n'.join(names) + '\n')
    print(f'-> {LIST_FILE}')


if __name__ == '__main__':
    main()
