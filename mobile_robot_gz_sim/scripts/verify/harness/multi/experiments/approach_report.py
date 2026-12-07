#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-08 W2-L] 같은 자리 상자에 **여러 번** 다가가는 판에서 접근 회차마다 감지·pause·정지 거리를 뽑는다.

    python3 approach_report.py <판 폴더 | 계획 폴더> [--json out.json] [--late 2.2] [--near 6.0] [--view 3.0] [--quiet]

obstacle_stop_report.py (상자 수명 하나 = 사건 하나) 와 달리, 상자 수명 안에서 로봇이 상자 쪽으로 다가간 **회차 (episode)** 를
나눠 센다. W2-L (gen_w2L.py: 고정 상자 + S 에서 정지 상태로 새 명령을 되풀이) 용이고, W2 R1~R6 처럼 사건마다 상자를 놓고
치우는 판에도 그대로 돈다 (그때는 수명마다 회차가 보통 하나). 판정은 하지 않는다 (측정 도구, 종료 코드는 폴더 오류 2 말고 0).

회차 나누기 (로봇 × 상자 수명):
  방문  = 로봇 중심 ↔ 상자 중심 ≤ --near (기본 6.0 m) 인 연속 구간 (poses.log 0.5 s 표본).
  접근  = 방문 안에서 로봇이 움직이고 (0.5 s 표본 간 속도 ≥ 0.1 m/s) 진행 방향이 상자 쪽 (상자 방위와 차 ≤ 25°, 상자 중심이
          진행 직선에서 옆으로 ≤ 0.6 m — 같은 차선 위에서 상자 앞으로 가는 중) 인 첫 표본에서 시작한다. 그 직전 1 s 가 정지였고
          relay 가 15 s 안에 새 route 를 보냈으면 '정지 출발' (from_stop, W2-L 의 S 출발) 이다.
  끝    = 접근 시작 뒤 (가) 상자를 지나침 (진행 직선 위로 상자 중심을 넘음), (나) 접근 직선에서 옆으로 0.6 m 넘게 벗어남 (우회 시작),
          (다) 방문이 끝남 중 처음. 한 방문 안에서 끝난 뒤 다시 조건을 만족하면 다음 회차다.
회차마다 (거리는 '중심' = 로봇 중심 ↔ 상자 중심, '표면' = 로봇 중심 ↔ 상자 가장자리, 'gap' = nav2 footprint
[[0.32,±0.315],[-0.315,±0.315]] 다각형 ↔ 상자 사각형 최소 거리):
  lap        relay '[OPS] rN loop <tag> iter=K' 의 K (없으면 route 단계 순번)
  start      접근 시작 시각·중심거리·from_stop
  view       표면 ≤ --view (global costmap obstacle_max_range 3.0) 에 처음 든 때
  HIT        path_validator '[StaticCollision] HIT!' 중 Pos 가 상자 근처 (반대각선 + 0.25 m) 인 회차 안 첫 줄
  pflag      jsonl controller_pause_flag true 첫 시각 (fleet → BT pause), PAUSED = robot_status PAUSED 첫 시각
  ctrl       r<name>.log controller_server 'Collision detected in trajectory' 첫 시각, 'Controller patience exceeded' 수
  stand      접근 시작 뒤 처음으로 0.5 s 표본 간 이동 < 0.01 m 인 때 (정지한 자리)
  min        회차 안 최소 중심·표면·gap
  stopped_by pause (pflag 또는 PAUSED 가 정지 전, controller 충돌 줄보다 먼저) / controller (충돌 줄이 먼저, 또는 pause 없이 정지) /
             op (관제 nav_pause_flag) / none (정지 없이 지나감·우회)
  jx         fleet '[V2 junction] … 빠져나간 뒤 정지' 줄이 HIT ~ 정지 사이에 있었나
  M6         접근 시작 ~ 첫 HIT (없으면 회차 끝) 의 validator '[V2 M-6]' 줄 수 (2 s throttle, 하한) 와 그 최대 셀 수
  probe      <판>/gcm_probe/<name>.jsonl (global_costmap_probe.py) 의 회차 안 tick 중 이 상자가 있는 것:
             n = tick 수, c254 = costmap 에 상자 254 셀이 있던 tick, inBug / inFix = 상자 254 셀이 버그 / 올바른 self 다각형 안에
             든 tick, bugS_fixH = 버그 replay SAFE·수정 replay HIT tick, fixHIT / bugHIT = replay 가 처음 HIT 한 때의 표면 거리
             (수정 validator 였다면 몇 m 에서 잡았을까)
  flags      LATE (첫 HIT 표면 < --late, 기본 2.2), MISS (HIT 없이 표면 < 1.2 까지 와서 섬 = 눈먼 검사),
             BYPASS (HIT 없이 표면 < 1.2 를 서지 않고 옆으로 지나감 — 재계획 경로 등), TOUCH (footprint 가 상자에 닿음),
             CTRL (stopped_by controller), JX, PRE (상자가 놓일 때 이미 표면 ≤ view), NOSTOP (정지 없음)
  회차 끝 (라) — 센서 거리 밖 (표면 > view + 0.2) 에서 1 s 넘게 서면 그 회차는 거기서 끝난다 (W2-L job2 의 S 도착). 그런 회차 중
             센서 거리 안에 한 번도 안 든 것은 접근 회차로 세지 않는다 — S 에서 다시 떠나는 순간이 새 회차 (from_stop) 다.
요약: 회차 수, LATE·MISS·CTRL·JX 수, 첫 HIT·정지 표면 분포 (구간별 개수), from_stop 회차만의 같은 값.
마지막 줄 (grep 용):
    approach: episodes=<n> from_stop=<n> late=<n> miss=<n> bypass=<n> ctrl=<n> jx=<n> m6=<n> median_hit_surf=<m> median_stop_surf=<m>

입력 파일 형식과 시각 맞추기는 obstacle_stop_report.py 와 같다 (그 모듈의 읽기 함수를 그대로 쓴다).
"""
import argparse
import json
import math
import os
import re
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import obstacle_stop_report as osr  # noqa: E402

RE_LOOP = re.compile(r'^\[(\d\d):(\d\d):(\d\d)\] \[OPS\] (\S+) loop (\S+) iter=(\d+)')
RE_ROUTE = re.compile(r'^\[(\d\d):(\d\d):(\d\d)\] \[OPS\] (\S+) step (\S+) route start (.*)$')
RE_CTRL = re.compile(r'\[(WARN|ERROR|INFO) (\d{4}-\d\d-\d\d \d\d:\d\d:\d\d(?:\.\d+)?) [^\]]*\] \[controller_server\]: '
                     r'(Collision detected in trajectory|Controller patience exceeded)')
FOOTPRINT = [(0.32, 0.315), (0.32, -0.315), (-0.315, -0.315), (-0.315, 0.315)]   # nav2_params global_costmap footprint
ANG_MAX = math.radians(25.0)
LAT_MAX = 0.6


def _rec_by_mid(d):
    """[S5 b2] RUN_INFO 에 rec_by=mid 줄이 있으면 기록기 출력이 r<mid>.jsonl (도메인과 무관). 없으면 옛 규칙 (domain-42)."""
    try:
        return any(ln.strip() == 'rec_by=mid' for ln in open(os.path.join(d, 'RUN_INFO'), errors='replace'))
    except OSError:
        return False


def ros_epoch(ts):
    base, frac = (ts.split('.') + ['0'])[:2]
    return time.mktime(time.strptime(base, '%Y-%m-%d %H:%M:%S')) + float('0.' + frac)


def load_ctrl(path):
    out = []
    try:
        with open(path, errors='replace') as f:
            for line in f:
                if 'controller_server' not in line:
                    continue
                m = RE_CTRL.search(line)
                if m:
                    out.append((ros_epoch(m.group(2)), 'COLL' if m.group(3).startswith('Collision') else 'PATIENCE'))
    except OSError:
        pass
    out.sort()
    return out


def load_markers(d, ref):
    """relay.log 의 loop iter 와 route start (로봇별)."""
    clk = osr.Clock(ref)
    loops, routes = {}, {}
    with open(os.path.join(d, 'relay.log'), errors='replace') as f:
        for line in f:
            m = RE_LOOP.match(line)
            if m:
                t = clk.conv(*m.groups()[:3])
                loops.setdefault(m.group(4), []).append((t, int(m.group(6))))
                continue
            m = RE_ROUTE.match(line)
            if m:
                t = clk.conv(*m.groups()[:3])
                try:
                    names = json.loads(m.group(6)).get('names', [])
                except ValueError:
                    names = []
                routes.setdefault(m.group(4), []).append((t, names))
    return loops, routes


def load_probe(d, name):
    p = os.path.join(d, 'gcm_probe', f'{name}.jsonl')
    ticks = []
    try:
        with open(p, errors='replace') as f:
            for line in f:
                try:
                    js = json.loads(line)
                except ValueError:
                    continue
                if js.get('type') == 'tick':
                    ticks.append(js)
    except OSError:
        return None
    ticks.sort(key=lambda x: x['t'])
    return ticks


# ---------------------------------------------------------------- 기하
def fp_poly(x, y, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOTPRINT]


def box_poly(b):
    h = b['size'] / 2
    return [(b['x'] - h, b['y'] - h), (b['x'] + h, b['y'] - h), (b['x'] + h, b['y'] + h), (b['x'] - h, b['y'] + h)]


def _inside(pt, poly):
    """볼록 다각형 안 (경계 포함) — 변 방향 부호가 모두 같으면 안."""
    sgn = 0
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        cr = (bx - ax) * (pt[1] - ay) - (by - ay) * (pt[0] - ax)
        if abs(cr) < 1e-12:
            continue
        s = 1 if cr > 0 else -1
        if sgn == 0:
            sgn = s
        elif s != sgn:
            return False
    return True


def _pseg(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / L2))
    return math.hypot(p[0] - a[0] - t * vx, p[1] - a[1] - t * vy)


def _seg_cross(a, b, c, d):
    def o(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return (o(a, b, c) * o(a, b, d) < 0) and (o(c, d, a) * o(c, d, b) < 0)


def poly_gap(P, Q):
    """두 볼록 다각형 최소 거리 (겹치면 0)."""
    if any(_inside(p, Q) for p in P) or any(_inside(q, P) for q in Q):
        return 0.0
    for i in range(len(P)):
        for j in range(len(Q)):
            if _seg_cross(P[i], P[(i + 1) % len(P)], Q[j], Q[(j + 1) % len(Q)]):
                return 0.0
    best = 1e9
    for p in P:
        for j in range(len(Q)):
            best = min(best, _pseg(p, Q[j], Q[(j + 1) % len(Q)]))
    for q in Q:
        for i in range(len(P)):
            best = min(best, _pseg(q, P[i], P[(i + 1) % len(P)]))
    return best


def gap_at(seq, t, b):
    p = osr.pose_at(seq, t, 1.0)
    if not p:
        return None
    return poly_gap(fp_poly(p[1], p[2], p[3]), box_poly(b))


def first_in(lst, t0, t1, pred=lambda v: True):
    for t, v in lst:
        if t0 <= t <= t1 and pred(v):
            return t
    return None


# ---------------------------------------------------------------- 회차
def episodes_for(b, name, R, a, run_end):
    """상자 b 수명 × 로봇 name 의 접근 회차 목록 (시작·끝 시각, 접근 방향)."""
    t0 = b['t_add']
    t1 = b['t_rm'] if b['t_rm'] is not None else run_end
    seq = [p for p in R['seq'] if t0 - 1.0 <= p[0] <= t1]
    eps = []
    i = 1
    cur = None
    still_since = None
    while i < len(seq):
        pa, pb = seq[i - 1], seq[i]
        d = math.hypot(pb[1] - b['x'], pb[2] - b['y'])
        dt = pb[0] - pa[0]
        if cur is None:
            if d <= a.near and dt > 0.05:
                vx, vy = (pb[1] - pa[1]) / dt, (pb[2] - pa[2]) / dt
                v = math.hypot(vx, vy)
                if v >= 0.1 and pb[0] >= t0:
                    hx, hy = vx / v, vy / v
                    rx, ry = b['x'] - pa[1], b['y'] - pa[2]
                    along = rx * hx + ry * hy
                    lat = abs(-rx * hy + ry * hx)
                    ang = math.atan2(lat, along) if along > 0 else math.pi
                    if along > 0 and ang <= ANG_MAX and lat <= LAT_MAX:
                        cur = {'t_start': pa[0], 'origin': (pa[1], pa[2]), 'dir': (hx, hy), 'i0': i - 1}
        else:
            # [W2-L] 다가오다 센서 거리 밖에서 1 s 넘게 서면 (job2 가 S 에 도착) 그 회차는 끝 — 다음 출발이 새 회차다
            if math.hypot(pb[1] - pa[1], pb[2] - pa[2]) < 0.01:
                still_since = still_since if still_since is not None else pa[0]
            else:
                still_since = None
            if still_since is not None and pb[0] - still_since >= 1.0 and osr.surf_dist(pb[1], pb[2], b) > a.view + 0.2:
                cur['t_end'] = still_since
                cur['why_end'] = 'stop_far'
                eps.append(cur)
                cur = None
                still_since = None
                i += 1
                continue
            ox, oy = cur['origin']
            hx, hy = cur['dir']
            # 접근 직선 기준: 상자 중심까지 남은 거리 (along), 직선에서 옆 거리 (lat)
            rx, ry = pb[1] - ox, pb[2] - oy
            lat = abs(-rx * hy + ry * hx)
            bal = (b['x'] - ox) * hx + (b['y'] - oy) * hy
            pal = rx * hx + ry * hy
            if pal >= bal or lat > LAT_MAX or d > a.near or pb[0] > t1:
                cur['t_end'] = pb[0]
                cur['why_end'] = 'passed' if pal >= bal else ('detour' if lat > LAT_MAX else 'left')
                eps.append(cur)
                cur = None
        i += 1
    if cur is not None:
        cur['t_end'] = seq[-1][0]
        cur['why_end'] = 'box_gone' if b['t_rm'] is not None else 'run_end'
        eps.append(cur)
    return eps


def analyse_run(d, a):
    robots = osr.load_robots(d)
    ref = osr.first_epoch(d, robots)
    boxes = osr.load_boxes(d, ref)
    poses = osr.load_poses(d, ref)
    loops, routes = load_markers(d, ref)
    if not robots:
        robots = [{'name': n, 'domain': None} for n in sorted(poses)]
    run_end = max((v[-1][0] for v in poses.values() if v), default=None) or time.time()
    out, warns = [], []
    for r in robots:
        name = r['name']
        jl = None
        if r.get('domain') is not None and not _rec_by_mid(d) and os.path.exists(os.path.join(d, f"r{r['domain'] - 42}.jsonl")):   # [S5 b2]
            jl = os.path.join(d, f"r{r['domain'] - 42}.jsonl")
        elif os.path.exists(os.path.join(d, f'{name}.jsonl')):
            jl = os.path.join(d, f'{name}.jsonl')
        rows = osr.load_jsonl(jl) if jl else []
        st = []
        for x in rows:
            if x['topic'] == 'robot_status' and isinstance(x['value'], str) and (not st or st[-1][1] != x['value']):
                st.append((x['t'], x['value']))
        R = {
            'seq': poses.get(name, []),
            'st': st,
            'pflag': [(x['t'], bool(x['value'])) for x in rows if x['topic'] == 'controller_pause_flag'],
            'navp': [(x['t'], bool(x['value'])) for x in rows if x['topic'] == 'nav_pause_flag'],
            'rep': [x['t'] for x in rows if x['topic'] == 'static_collision' and isinstance(x['value'], dict)
                    and x['value'].get('replan')],
            'vlog': osr.load_vlog(os.path.join(d, f'{name}.log')),
            'ctrl': load_ctrl(os.path.join(d, f'{name}.log')),
            'probe': load_probe(d, name),
        }
        if not rows:
            warns.append(f'{name}: jsonl 없음')
        if R['probe'] is None:
            warns.append(f'{name}: gcm_probe 없음 (probe 열은 -)')
        lp = loops.get(name, [])
        rt = routes.get(name, [])
        for b in boxes:
            for ep in episodes_for(b, name, R, a, run_end):
                if ep['why_end'] == 'stop_far':
                    w = [p for p in R['seq'] if ep['t_start'] <= p[0] <= ep['t_end']]
                    if not w or min(osr.surf_dist(p[1], p[2], b) for p in w) > a.view:
                        continue          # 센서 거리 밖에서 멈춘 도착 (W2-L job2 의 S 도착) — 접근 회차 아님
                out.append(measure(d, name, b, ep, R, lp, rt, a))
    return out, warns


def measure(d, name, b, ep, R, lp, rt, a):
    seq = R['seq']
    ts, te = ep['t_start'], ep['t_end']
    h = b['size'] / 2

    def dist(t):
        p = osr.pose_at(seq, t, 1.0)
        return (math.hypot(p[1] - b['x'], p[2] - b['y']), osr.surf_dist(p[1], p[2], b)) if p else (None, None)
    e = {'run': os.path.basename(d.rstrip('/')), 'robot': name, 'box': b['name'], 'bx': b['x'], 'by': b['y'],
         'size': b['size'], 't_start': ts, 't_end': te, 'why_end': ep['why_end']}
    # lap: loop iter (없으면 route 단계 순번)
    if lp:
        k = [n for (t, n) in lp if t <= ts + 0.5]
        e['lap'] = k[-1] if k else 0
    else:
        e['lap'] = sum(1 for (t, _) in rt if t <= ts + 0.5)
    e['d_start'], e['s_start'] = dist(ts)
    # 정지 출발: 접근 시작 3 s 안쪽에 0.5 s 표본 간 이동 < 5 mm 인 쌍이 있다 (가속 중 첫 표본이 이미 조금 움직였을 수 있다)
    prev = [p for p in seq if ts - 3.0 <= p[0] <= ts + 0.01]
    still = any(math.hypot(q[1] - p[1], q[2] - p[2]) < 0.005 for p, q in zip(prev, prev[1:]))
    rs = [t for (t, _) in rt if ts - 15.0 <= t <= ts + 0.5]
    e['from_stop'] = bool(still and rs)
    e['route_to_move'] = (ts - rs[-1]) if rs else None
    e['pre'] = (osr.surf_dist(*osr.pose_at(seq, b['t_add'], 1.0)[1:3], b) <= a.view) if osr.pose_at(seq, b['t_add'], 1.0) else False
    # 표본 (회차 안)
    win = [p for p in seq if ts <= p[0] <= te]
    tv = next((p[0] for p in win if osr.surf_dist(p[1], p[2], b) <= a.view), None)
    e['t_view'] = tv
    tol = h * math.sqrt(2) + 0.25
    hit = next(((t, xy) for (t, k, m, xy) in R['vlog'] if k == 'HIT' and ts - 0.2 <= t <= te + 0.5 and xy
                and math.hypot(xy[0] - b['x'], xy[1] - b['y']) <= tol), None)
    e['t_hit'] = hit[0] if hit else None
    e['d_hit'], e['s_hit'] = dist(hit[0]) if hit else (None, None)
    e['v_hit'] = osr.speed_at(seq, hit[0]) if hit else None
    # 정지 자리: 접근 시작 뒤 첫 '0.5 s 동안 < 0.01 m' (회차 끝 + 20 s 까지 — 우회 전 정지가 회차 끝 직전일 수 있다)
    sq = [p for p in seq if ts + 0.5 <= p[0] <= te + 20.0]
    stand = None
    for pa, pb in zip(sq, sq[1:]):
        if math.hypot(pb[1] - pa[1], pb[2] - pa[2]) < 0.01 and math.hypot(pa[1] - b['x'], pa[2] - b['y']) <= a.near:
            stand = pa
            break
    if stand and stand[0] > te + 0.5:
        # 회차 끝 (우회 시작·지나침) 뒤의 정지는 이 접근의 정지가 아니다
        if ep['why_end'] in ('passed', 'detour', 'left'):
            stand = None
    e['t_stand'] = stand[0] if stand else None
    e['d_stand'], e['s_stand'] = dist(stand[0]) if stand else (None, None)
    e['gap_stand'] = gap_at(seq, stand[0], b) if stand else None
    lim = (stand[0] if stand else te) + 1.0
    e['t_pflag'] = first_in(R['pflag'], ts, lim, lambda v: v)
    e['t_paused'] = first_in(R['st'], ts, lim, lambda v: v == 'PAUSED')
    e['t_navp'] = first_in(R['navp'], ts - 1.0, lim, lambda v: v)
    e['n_navp'] = sum(1 for (t, v) in R['navp'] if v and ts - 1.0 <= t <= lim)

    def navp_on(t):
        # 관제 pause (nav_pause_flag) 가 t 에 켜져 있었나 — 0.1 s 짜리 펄스 (옛 relay 흐름제어) 는 정지 사유로 보지 않는다
        last = None
        for (tt, v) in R['navp']:
            if tt > t:
                break
            last = (tt, v)
        return bool(last and last[1] and t - last[0] >= 0.3)
    tp = min([t for t in (e['t_pflag'], e['t_paused']) if t is not None], default=None)
    e['t_pause'] = tp
    e['d_pause'], e['s_pause'] = dist(tp) if tp else (None, None)
    e['d_pflag'], e['s_pflag'] = dist(e['t_pflag']) if e['t_pflag'] else (None, None)
    e['d_paused'], e['s_paused'] = dist(e['t_paused']) if e['t_paused'] else (None, None)
    ctl = [t for (t, k) in R['ctrl'] if k == 'COLL' and ts <= t <= lim + 5.0]
    e['t_ctrl'] = ctl[0] if ctl else None
    e['d_ctrl'], e['s_ctrl'] = dist(ctl[0]) if ctl else (None, None)
    e['n_ctrl'] = len(ctl)
    e['n_patience'] = sum(1 for (t, k) in R['ctrl'] if k == 'PATIENCE' and ts <= t <= lim + 15.0)
    # stopped_by
    if stand is not None and (navp_on(stand[0]) or navp_on(stand[0] - 0.5)):
        sb = 'op'
    elif stand is None:
        sb = 'none'
    elif tp is not None and (e['t_ctrl'] is None or tp <= e['t_ctrl']) and tp <= stand[0] + 0.5:
        sb = 'pause'
    elif e['t_ctrl'] is not None:
        sb = 'controller'
    else:
        sb = 'controller?' if tp is None else 'pause(late)'
    e['stopped_by'] = sb
    # 최소 거리
    t_gone = b['t_rm'] if b['t_rm'] is not None else 1e18     # 상자를 치운 뒤의 이동은 최소 거리에 넣지 않는다
    ms = [p for p in seq if ts <= p[0] <= min((stand[0] if stand else te) + 15.0, t_gone)]
    if ms:
        pm = min(ms, key=lambda p: osr.surf_dist(p[1], p[2], b))
        e['d_min'] = math.hypot(pm[1] - b['x'], pm[2] - b['y'])
        e['s_min'] = osr.surf_dist(pm[1], pm[2], b)
        e['gap_min'] = min(poly_gap(fp_poly(p[1], p[2], p[3]), box_poly(b)) for p in ms)
    else:
        e['d_min'] = e['s_min'] = e['gap_min'] = None
    # 교차로 비우기
    th = e['t_hit'] or ts
    e['jx'] = any(k == 'JX' and th - 0.2 <= t <= (tp or (stand[0] if stand else te)) + 0.5 for (t, k, m, xy) in R['vlog'])
    e['n_jx'] = sum(1 for (t, k, m, xy) in R['vlog'] if k == 'JX' and ts <= t <= lim)
    # M-6
    we = e['t_hit'] if e['t_hit'] else te
    m6 = [m for (t, k, m, xy) in R['vlog'] if k == 'M6' and ts - 0.5 <= t <= we + 0.05]
    e['m6'] = len(m6)
    cells = [int(osr.RE_M6.search(m).group(1)) for m in m6 if osr.RE_M6.search(m)]
    e['m6_cells'] = max(cells) if cells else 0
    # probe
    pr = None
    if R['probe'] is not None:
        tk = [x for x in R['probe'] if ts <= x['t'] <= (stand[0] if stand else te) + 0.5]
        mine = []
        for x in tk:
            bb = next((z for z in x.get('boxes', []) if z.get('name') == b['name']
                       or (abs(z.get('x', 1e9) - b['x']) < 0.05 and abs(z.get('y', 1e9) - b['y']) < 0.05)), None)
            if bb is not None:
                mine.append((x, bb))

        def near_box(xy):
            return xy is not None and math.hypot(xy[0] - b['x'], xy[1] - b['y']) <= tol
        fix_first = next((bb['d_surface'] for (x, bb) in mine if x.get('fix') == 'HIT' and near_box(x.get('fix_hit'))), None)
        bug_first = next((bb['d_surface'] for (x, bb) in mine if x.get('bug') == 'HIT' and near_box(x.get('bug_hit'))), None)
        pr = {'n': len(mine),
              'c254': sum(1 for (x, bb) in mine if bb.get('n254', 0) > 0),
              'in_bug': sum(1 for (x, bb) in mine if bb.get('in_bug_self_254', 0) > 0),
              'in_fix': sum(1 for (x, bb) in mine if bb.get('in_fix_self_254', 0) > 0),
              'bugS_fixH': sum(1 for (x, bb) in mine if x.get('fix') == 'HIT' and x.get('bug') != 'HIT'),
              'bugH_fixS': sum(1 for (x, bb) in mine if x.get('bug') == 'HIT' and x.get('fix') != 'HIT'),
              'fix_first_surf': fix_first, 'bug_first_surf': bug_first}
    e['probe'] = pr
    # flags
    fl = []
    if e['pre']:
        fl.append('PRE')
    if e['s_hit'] is not None and e['s_hit'] < a.late:
        fl.append('LATE')
    if e['t_hit'] is None and e['s_min'] is not None and e['s_min'] < 1.2:
        # MISS = validator HIT 없이 상자 앞 1.2 m 안까지 와서 섰다 (눈먼 검사), BYPASS = 서지 않고 옆으로 지나감 (재계획 경로 등)
        fl.append('MISS' if stand is not None else 'BYPASS')
    if e['gap_min'] is not None and e['gap_min'] <= 0.0:
        fl.append('TOUCH')
    if sb.startswith('controller'):
        fl.append('CTRL')
    if e['jx']:
        fl.append('JX')
    if sb == 'none':
        fl.append('NOSTOP')
    e['flags'] = fl
    return e


# ---------------------------------------------------------------- 출력
def f2(x, nd=2):
    return osr.f2(x, nd)


def bins(vals, edges):
    out = []
    lo = None
    for hi in edges + [None]:
        n = sum(1 for v in vals if (lo is None or v >= lo) and (hi is None or v < hi))
        lab = (f'<{hi}' if lo is None else (f'≥{lo}' if hi is None else f'{lo}-{hi}'))
        out.append(f'{lab}:{n}')
        lo = hi
    return ' '.join(out)


def print_report(all_ev, warns, a):
    for w in warns:
        print(f'  [경고] {w}')
    if not all_ev:
        print('  (접근 회차 없음)')
    print('--- 접근 회차 (거리 m: 표면 = 로봇 중심 ↔ 상자 가장자리, gap = footprint ↔ 상자; c = 중심)')
    print(f"  {'run':24s} {'box':22s} lap st  {'HIT':>5s} {'pflag':>5s} {'PAUSD':>5s} {'stand':>5s} {'gapS':>5s} {'minS':>5s} "
          f"{'gapM':>5s} {'cHIT':>5s} {'v':>4s} {'by':10s} jx M6(c)  probe n/254/inBug/inFix/bS_fH fixH bugH  flags")
    for e in all_ev:
        p = e['probe']
        ps = (f"{p['n']}/{p['c254']}/{p['in_bug']}/{p['in_fix']}/{p['bugS_fixH']} {f2(p['fix_first_surf']):>4s} "
              f"{f2(p['bug_first_surf']):>4s}" if p else '-')
        print(f"  {e['run'][-24:]:24s} {e['box'][-22:]:22s} {e['lap']:3d} {'S' if e['from_stop'] else '-':2s} "
              f"{f2(e['s_hit']):>5s} {f2(e['s_pflag']):>5s} {f2(e['s_paused']):>5s} {f2(e['s_stand']):>5s} {f2(e['gap_stand']):>5s} "
              f"{f2(e['s_min']):>5s} {f2(e['gap_min']):>5s} {f2(e['d_hit']):>5s} {f2(e['v_hit'], 1):>4s} {e['stopped_by'][:10]:10s} "
              f"{'Y' if e['jx'] else '-':2s} {e['m6']:<2d}({e['m6_cells']:<3d}) {ps}  {','.join(e['flags']) or '-'}")
    if not a.quiet:
        for e in all_ev:
            if not ({'LATE', 'MISS', 'CTRL'} & set(e['flags'])):
                continue
            print(f"  · {e['run']} {e['box']} lap {e['lap']}: start {osr.hms(e['t_start'])} c={f2(e['d_start'])} "
                  f"(route→move {f2(e['route_to_move'], 1)} s) view {osr.hms(e['t_view'])} HIT {osr.hms(e['t_hit'])} "
                  f"pflag {osr.hms(e['t_pflag'])} PAUSED {osr.hms(e['t_paused'])} ctrl {osr.hms(e['t_ctrl'])} (줄 {e['n_ctrl']}, "
                  f"patience {e['n_patience']}) stand {osr.hms(e['t_stand'])} end {e['why_end']} jx줄 {e['n_jx']}")


def summary(all_ev, a, label='전체'):
    hs = [e['s_hit'] for e in all_ev if e['s_hit'] is not None]
    ss = [e['s_stand'] for e in all_ev if e['s_stand'] is not None]
    gs = [e['gap_stand'] for e in all_ev if e['gap_stand'] is not None]
    n = len(all_ev)
    c = {k: sum(k in e['flags'] for e in all_ev) for k in ('LATE', 'MISS', 'BYPASS', 'TOUCH', 'CTRL', 'JX', 'NOSTOP', 'PRE')}
    sb = {}
    for e in all_ev:
        sb[e['stopped_by']] = sb.get(e['stopped_by'], 0) + 1
    m6 = sum(1 for e in all_ev if e['m6'] > 0)
    print(f'--- 요약 [{label}] 회차 {n}: LATE {c["LATE"]} (첫 HIT 표면 < {a.late}), MISS {c["MISS"]}, CTRL {c["CTRL"]}, '
          f'BYPASS {c["BYPASS"]}, TOUCH {c["TOUCH"]}, JX {c["JX"]}, NOSTOP {c["NOSTOP"]}, PRE {c["PRE"]}, M-6>0 {m6}; stopped_by {sb}')
    if hs:
        print(f'    첫 HIT 표면: n={len(hs)} min={min(hs):.2f} median={statistics.median(hs):.2f} max={max(hs):.2f}  '
              f'[{bins(hs, [1.5, 2.2, 2.6])}]')
    if ss:
        print(f'    정지 표면  : n={len(ss)} min={min(ss):.2f} median={statistics.median(ss):.2f} max={max(ss):.2f}  '
              f'[{bins(ss, [1.0, 1.5, 2.0, 2.4])}]')
    if gs:
        print(f'    정지 gap   : min={min(gs):.2f} median={statistics.median(gs):.2f}')
    pr = [e['probe'] for e in all_ev if e['probe']]
    if pr:
        print(f"    probe: 회차 {len(pr)}, tick {sum(p['n'] for p in pr)}, 상자 254 {sum(p['c254'] for p in pr)}, "
              f"버그 self 안 {sum(p['in_bug'] for p in pr)} (회차 {sum(1 for p in pr if p['in_bug'])}), "
              f"올바른 self 안 {sum(p['in_fix'] for p in pr)}, 버그 SAFE·수정 HIT {sum(p['bugS_fixH'] for p in pr)} "
              f"(회차 {sum(1 for p in pr if p['bugS_fixH'])}), 버그 HIT·수정 SAFE {sum(p['bugH_fixS'] for p in pr)}")
    return n, c, hs, ss, m6


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--near', type=float, default=6.0, help='방문 = 상자 중심 이 거리 안 (m)')
    ap.add_argument('--late', type=float, default=2.2, help='LATE: 첫 HIT 표면 거리 < late (m)')
    ap.add_argument('--view', type=float, default=osr.VIEW_DEFAULT, help='센서 marking 거리 (표면, m)')
    ap.add_argument('--json', help='회차 목록을 JSON 으로 저장')
    ap.add_argument('--quiet', action='store_true', help='LATE·MISS·CTRL 회차 상세 줄을 찍지 않는다')
    a = ap.parse_args()
    if not os.path.isdir(a.run_dir):
        print(f'폴더 없음: {a.run_dir}', file=sys.stderr)
        sys.exit(2)
    dirs = osr.find_run_dirs(a.run_dir)
    if not dirs:
        print(f'relay.log 있는 판 폴더 없음: {a.run_dir}', file=sys.stderr)
        sys.exit(2)
    all_ev, warns = [], []
    for d in dirs:
        ev, w = analyse_run(d, a)
        print(f'=== {d}')
        all_ev.extend(ev)
        warns.extend(w)
    print_report(all_ev, warns, a)
    n, c, hs, ss, m6 = summary(all_ev, a)
    fs = [e for e in all_ev if e['from_stop']]
    if fs and len(fs) != len(all_ev):
        summary(fs, a, '정지 출발 회차만')
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(all_ev, f, ensure_ascii=False, indent=1)
    print(f"approach: episodes={n} from_stop={len(fs)} late={c['LATE']} miss={c['MISS']} bypass={c['BYPASS']} ctrl={c['CTRL']} jx={c['JX']} m6={m6}"
          f" median_hit_surf={f2(statistics.median(hs)) if hs else '-'} median_stop_surf={f2(statistics.median(ss)) if ss else '-'}")


if __name__ == '__main__':
    main()
