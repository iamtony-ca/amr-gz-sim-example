#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-05 S8 E2] RecoveryFollowPath1 OLD/NEW 부작용 A/B offline 지표 (MPPI_RECOVERY_SIDEEFFECT_PLAN_1005.md §1·§2).

판 폴더(<id>_<OLD|NEW>_r<k>/shot.json·raw.json)마다 시도(controller 'Received a goal' ~ 끝)별 지표를 계산하고,
sub-case 별 OLD/NEW 표, HARD/SOFT flag, parameter 별 노출 합계를 낸다.

  python3 ab_metrics.py <S8_AB 결과 폴더> [<폴더> ...] [--res-log sim_runs/res_monitor.log] [--out <폴더>]
출력: <out>/metrics.jsonl, ab_table.md, exposure.md

좌표: gz 참값 = map (grid34 오프셋 0). footprint 로봇 좌표계 x ∈ [-0.315, 0.32], y ∈ [-0.315, 0.315] (costmap 과 같음).
장애물: rig 상자(obstacles·appear_log, 출현 상자는 t_spawn 뒤부터) + net_grid34.sdf wall_* (로봇에서 3 m 안).
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import glob
import json
import math
import os
import re
import statistics
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SDF = os.path.join(HERE, '..', '..', '..', 'worlds', 'net_grid34.sdf')
FP = [(0.32, 0.315), (0.32, -0.315), (-0.315, -0.315), (-0.315, 0.315)]
NOMINAL = ('N1', 'N2', 'N3', 'N4', 'N5', 'N6', 'P1')
REVERSE = ('N2', 'N6', 'R1', 'R2', 'E3', 'G3b', 'O2', 'P1')
H1_ONLY = ('D1', 'D2', 'K3b', 'G4')
H3_EXCL = ('K3b', 'G4')
DSUB = 0.01                      # 보간 간격 m / rad


# ---------------- 기하 ----------------
def rect(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in
            ((sx / 2, sy / 2), (sx / 2, -sy / 2), (-sx / 2, -sy / 2), (-sx / 2, sy / 2))]


def fp_poly(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in FP]


def pt_seg(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L2 = ax * ax + ay * ay
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L2))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def poly_dist(A, B):
    """볼록 사각형 거리. 겹치면 -(SAT 최소 관통 깊이)."""
    pen = float('inf')
    for P in (A, B):
        for i in range(4):
            ex, ey = P[(i + 1) % 4][0] - P[i][0], P[(i + 1) % 4][1] - P[i][1]
            n = math.hypot(ex, ey)
            ax, ay = -ey / n, ex / n
            pa = [ax * x + ay * y for x, y in A]
            pb = [ax * x + ay * y for x, y in B]
            o = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if o <= 0:
                return min(min(pt_seg(p, Q[j], Q[(j + 1) % 4]) for p in R for j in range(4)) for R, Q in ((A, B), (B, A)))
            pen = min(pen, o)
    return -pen


def pt_rect_dist(p, R):
    inside = all(((R[(i + 1) % 4][0] - R[i][0]) * (p[1] - R[i][1]) - (R[(i + 1) % 4][1] - R[i][1]) * (p[0] - R[i][0])) <= 0
                 for i in range(4)) or all(((R[(i + 1) % 4][0] - R[i][0]) * (p[1] - R[i][1]) - (R[(i + 1) % 4][1] - R[i][1]) * (p[0] - R[i][0])) >= 0
                                           for i in range(4))
    return 0.0 if inside else min(pt_seg(p, R[i], R[(i + 1) % 4]) for i in range(4))


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def walls():
    out = []
    for m in ET.parse(SDF).iter('model'):
        if not m.get('name', '').startswith('wall_'):
            continue
        p = [float(v) for v in m.find('pose').text.split()]
        s = [float(v) for v in m.find('.//collision/geometry/box/size').text.split()]
        out.append({'name': m.get('name'), 'R': rect(p[0], p[1], p[5], s[0], s[1]), 'c': (p[0], p[1]), 'r': math.hypot(s[0], s[1]) / 2})
    return out


WALLS = None


# ---------------- 시계열 ----------------
def interp(series, t):
    """(t, x, y, yaw_deg) 목록에서 선형 보간 (yaw 는 wrap)."""
    if not series:
        return None
    if t <= series[0][0]:
        return series[0][1:]
    if t >= series[-1][0]:
        return series[-1][1:]
    lo, hi = 0, len(series) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if series[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    a, b = series[lo], series[hi]
    u = (t - a[0]) / max(1e-9, b[0] - a[0])
    dy = math.degrees(wrap(math.radians(b[3] - a[3])))
    return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * dy)


def path_cusps(pts):
    """cusp 점 index 목록과 segment 별 후진 여부."""
    rev, cusps, prev = [], [], None
    for i, ((x0, y0, t0), (x1, y1, _)) in enumerate(zip(pts, pts[1:])):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg < 1e-4:
            rev.append(prev if prev is not None else False)
            continue
        r = math.cos(math.atan2(y1 - y0, x1 - x0) - math.radians(t0)) < 0
        if prev is not None and r != prev:
            cusps.append(i)
        rev.append(r)
        prev = r
    return cusps, rev


def nearest_on_path(p, pts):
    best = (float('inf'), 0, 0.0)
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        d = pt_seg(p, a, b)
        if d < best[0]:
            ax, ay = b[0] - a[0], b[1] - a[1]
            L2 = ax * ax + ay * ay
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L2))
            best = (d, i, u)
    return best


def sign_runs(samples, thr, hold=0.3):
    """(t, v) → 0.3 s 이상 유지된 부호 구간 [(sign, t_start)] (0 근처 표본은 무시)."""
    runs = []
    for t, v in samples:
        if abs(v) <= thr:
            continue
        s = 1 if v > 0 else -1
        if runs and runs[-1][0] == s:
            runs[-1][2] = t
        else:
            runs.append([s, t, t])
    kept = []
    for r in runs:
        if r[2] - r[1] < hold:
            continue
        if kept and kept[-1][0] == r[0]:
            kept[-1][2] = r[2]
        else:
            kept.append(r)
    return kept


# ---------------- 판 ----------------
def obstacles(shot):
    obs = []
    for o in shot.get('obstacles', []):
        if not o.get('ok', True):
            continue
        yaw = math.radians(o['yaw_world_deg']) if 'yaw_world_deg' in o else math.radians(shot['true_start'][2] + float(o.get('yaw', 0.0)))
        obs.append({'name': f"box_{o['side']}", 'R': rect(*o['center_world'], yaw, float(o.get('sx', 0.3)), float(o.get('sy', 0.3))),
                    't_from': 0.0, 'rig': True, 'o': o})
    for o in shot.get('appear_log', []) or []:
        obs.append({'name': f"appear_{o['side']}", 'R': rect(*o['center_world'], math.radians(o['yaw_world_deg']),
                                                            float(o.get('sx', 0.3)), float(o.get('sy', 0.3))),
                    't_from': o['t_spawn'], 'rig': True, 'appear': True, 'o': o})
    sx, sy = shot['true_start'][:2]
    for w in WALLS:
        if math.hypot(w['c'][0] - sx, w['c'][1] - sy) - w['r'] < 4.0:
            obs.append({'name': w['name'], 'R': w['R'], 't_from': 0.0, 'rig': False})
    return obs


def clear_at(x, y, yaw, t, obs, appear_only=False):
    F = fp_poly(x, y, yaw)
    best, who = float('inf'), None
    for o in obs:
        if t < o['t_from'] or (appear_only and not o.get('appear')):
            continue
        if math.hypot(o['R'][0][0] - x, o['R'][0][1] - y) > 6.0 and not o['rig']:
            continue
        d = poly_dist(F, o['R'])
        if d < best:
            best, who = d, o['name']
    return best, who


def center_obs_dist(x, y, t, obs):
    return min((pt_rect_dist((x, y), o['R']) for o in obs if t >= o['t_from']), default=float('inf'))


def designed_gap(o):
    if float(o.get('yaw', 0.0)) != 0.0:
        return None
    g, gy = float(o['gap']), float(o.get('gap_y', o['gap']))
    if len(o['side']) == 1:
        return g
    if g > 0 and gy > 0:
        return math.hypot(g, gy)
    return g if gy <= 0 else gy


def attempt_metrics(shot, raw, a, t_end, obs):
    t0, t1 = a['t0'], a.get('t1') or t_end
    P = [p for p in raw['poses'] if t0 - 0.05 <= p[0] <= t1 + 1.0]
    W = [p for p in P if p[0] <= t1]
    AM = raw.get('amcl') or []
    sp = [p for p in raw['paths'] if p['topic'] == '/plan_truncated_short' and p['t'] <= t0 + 0.5 and p['pts']]
    m = {'end': a.get('end'), 'sec': a.get('sec'), 'opt_fail': a.get('opt_fail', 0)}
    if len(W) < 2:
        return m
    # min_clear (보간)
    mc, mc_t, mc_who, cont, ep_last = float('inf'), None, None, 0, None
    clear_series = []
    for p, q in zip(W, W[1:] + [W[-1]]):
        n = max(1, int(max(math.hypot(q[1] - p[1], q[2] - p[2]) / DSUB, abs(wrap(math.radians(q[3] - p[3]))) / DSUB)))
        if q is p:
            n = 1
        for k in range(n):
            u = k / n
            x = p[1] + u * (q[1] - p[1])
            y = p[2] + u * (q[2] - p[2])
            yaw = math.radians(p[3]) + u * wrap(math.radians(q[3] - p[3]))
            t = p[0] + u * (q[0] - p[0])
            d, who = clear_at(x, y, yaw, t, obs)
            if d < mc:
                mc, mc_t, mc_who = d, t, who
            if d <= 0.005:
                if ep_last is None or t - ep_last > 0.2:
                    cont += 1
                ep_last = t
        clear_series.append((p[0], clear_at(p[1], p[2], math.radians(p[3]), p[0], obs)[0]))
    m.update(min_clear=round(mc, 4), min_clear_t=round(mc_t - t0, 2), min_clear_obs=mc_who, contact=cont,
             start_clear=round(clear_series[0][1], 4))
    # pressing
    cmd = [c for c in raw.get('cmd', []) if t0 <= c[0] <= t1]

    def cmd_at(t):
        last = (0, 0.0, 0.0)
        for c in cmd:
            if c[0] > t:
                break
            last = c
        return last
    press, run0 = 0, None
    for i in range(len(W)):
        j = i
        while j > 0 and W[i][0] - W[j][0] < 0.2:
            j -= 1
        dt = max(1e-3, W[i][0] - W[j][0])
        v = math.hypot(W[i][1] - W[j][1], W[i][2] - W[j][2]) / dt
        w = abs(wrap(math.radians(W[i][3] - W[j][3]))) / dt
        c = cmd_at(W[i][0])
        on = (abs(c[1]) > 0.05 or abs(c[2]) > 0.1) and v < 0.01 and w < 0.02 and clear_series[i][1] < 0.01
        if on:
            run0 = W[i][0] if run0 is None else run0
            if W[i][0] - run0 >= 0.5:
                press += 1
                run0 = float('inf')
        else:
            run0 = None
    m['pressing'] = press
    # plan 기하
    if not sp:
        return m
    pts = sp[-1]['pts']
    g = pts[-1]
    m['plan_n'] = len(pts)
    cusps, rev = path_cusps(pts)
    m['plan_cusps'] = len(cusps)
    pc = min(clear_at(x, y, math.radians(th), t0, obs)[0] for x, y, th in pts)
    m['plan_clear'] = round(pc, 4)
    m['d_clear'] = round(mc - pc, 4)

    def dist_goal(t):
        q = interp(AM, t) if AM else None
        if q is None:
            q = interp(P, t)
        return math.hypot(q[0] - g[0], q[1] - g[1])
    exp = dict(goal=0.0, align=0.0, angle=0.0, rep=0.0)
    d0 = dist_goal(t0)
    m['d0'] = round(d0, 3)
    dmax, stall, stall_run, h_max, e_ct, R = d0, 0.0, None, 0.0, 0.0, 0.0
    osc, dmin_track, armed = 0, None, False
    cusp_hit = {}
    for i, p in enumerate(W):
        t = p[0]
        dt = (W[i + 1][0] - t) if i + 1 < len(W) else 0.0
        d = dist_goal(t)
        dmax = max(dmax, d)
        x, y, yaw = p[1], p[2], math.radians(p[3])
        dd, si, su = nearest_on_path((x, y), pts)
        e_ct = max(e_ct, dd)
        nxt = min([c for c in cusps if c >= si], default=len(pts) - 1)
        if d > 0.30:
            exp['goal'] += dt
        if d > 0.15 and nxt - si >= 4:
            exp['align'] += dt
        tgt = pts[min(si + 4, nxt, len(pts) - 1)]
        if d > 0.15 and math.hypot(tgt[0] - x, tgt[1] - y) > 1e-3 and \
                abs(wrap(math.atan2(tgt[1] - y, tgt[0] - x) - yaw)) > 1.0:
            exp['angle'] += dt
        if d > 0.20 and center_obs_dist(x, y, t, obs) < 0.5:
            exp['rep'] += dt
        for c in cusps:
            if c not in cusp_hit and math.hypot(pts[c][0] - x, pts[c][1] - y) < 0.15:
                cusp_hit[c] = (t, d, x, y, yaw, clear_series[i][1])
        # heading 오차 (d > 0.10, 길이 있는 segment)
        a0, b0 = pts[si], pts[si + 1] if si + 1 < len(pts) else pts[si]
        if d > 0.10 and math.hypot(b0[0] - a0[0], b0[1] - a0[1]) > 1e-3:
            # [10-05 pilot] 경로 '선' 기준 (π 법) — NavFn 경로는 yaw 가 전부 0 이라 전진/후진을 못 가린다. 돌아서려 하면 90° 근처로 드러남
            th = math.atan2(b0[1] - a0[1], b0[0] - a0[0])
            h_max = max(h_max, abs(math.degrees(math.remainder(yaw - th, math.pi))))
        if i > 0:
            R += abs(math.degrees(wrap(yaw - math.radians(W[i - 1][3]))))
        # 정체 (d > 0.3, 0.2 s 창 속도)
        j = i
        while j > 0 and t - W[j][0] < 0.2:
            j -= 1
        if t - W[j][0] >= 0.1:
            v = math.hypot(x - W[j][1], y - W[j][2]) / (t - W[j][0])
            w = abs(wrap(yaw - math.radians(W[j][3]))) / (t - W[j][0])
            if d > 0.30 and v < 0.01 and w < 0.02:
                stall_run = t if stall_run is None else stall_run
                stall = max(stall, t - stall_run)
            else:
                stall_run = None
        # 수렴 진동
        if not armed and d < 0.25:
            armed, dmin_track = True, d
        elif armed:
            if d < dmin_track:
                dmin_track = d
            elif d > dmin_track + 0.02:
                osc += 1
                dmin_track = d
    m.update({f'exp_{k}': round(v, 2) for k, v in exp.items()})
    m['exp_cusp'] = int(any(v[1] > 0.15 for v in cusp_hit.values()))
    m.update(dmax=round(dmax, 3), stall_far=round(stall, 2), h_max=round(h_max, 1), e_ct=round(e_ct, 3), R=round(R, 1), n_osc=osc)
    # 끝 오차·overshoot
    q = interp(P, t1)
    m['e_xy'] = round(math.hypot(q[0] - g[0], q[1] - g[1]), 3)
    m['e_yaw'] = round(abs(wrap(math.radians(q[2] - g[2]))), 3)
    qa = interp(AM, t1) if AM else None
    if qa:
        m['e_xy_amcl'] = round(math.hypot(qa[0] - g[0], qa[1] - g[1]), 3)
    # 마지막 접근 방향 u: 마지막 cusp 이후 구간에서 끝점으로부터 0.10 m 이상 떨어진 점 → 끝점. 로봇이 끝점 0.15 m 안에 처음 든 뒤만 본다.
    lo = (cusps[-1] if cusps else 0)
    k = len(pts) - 2
    while k > lo and math.hypot(pts[-1][0] - pts[k][0], pts[-1][1] - pts[k][1]) < 0.10:
        k -= 1
    ux, uy = pts[-1][0] - pts[k][0], pts[-1][1] - pts[k][1]
    n = math.hypot(ux, uy)
    t_c = P[0][0]
    if cusps:                                   # 마지막 cusp 를 지난 뒤의 접근만 (그 전 segment 가 끝점 근처를 지나가는 K-turn)
        c = pts[cusps[-1]]
        t_c = next((p[0] for p in P if math.hypot(p[1] - c[0], p[2] - c[1]) < 0.15), None)
    t_in = None if t_c is None else next((p[0] for p in P if p[0] >= t_c and math.hypot(p[1] - g[0], p[2] - g[1]) < 0.15), None)
    if n > 1e-4 and t_in is not None:
        m['overshoot'] = round(max(0.0, max(((p[1] - g[0]) * ux + (p[2] - g[1]) * uy) / n for p in P if p[0] >= t_in)), 3)
    # 부호 전환
    vr = sign_runs([(c[0], c[1]) for c in cmd], 0.02)
    wr = sign_runs([(c[0], c[2]) for c in cmd], 0.05)
    m['flips_vx'] = max(0, len(vr) - 1 - len(cusps))
    m['flips_wz'] = max(0, len(wr) - 1)
    m['flips'] = m['flips_vx'] + m['flips_wz']
    if cusps:
        sw = []
        for r in vr[1:]:
            q = interp(P, r[1])
            dc = min(math.hypot(pts[c][0] - q[0], pts[c][1] - q[1]) for c in cusps)
            ci = min(cusps, key=lambda c: math.hypot(pts[c][0] - q[0], pts[c][1] - q[1]))
            th = math.radians(pts[ci][2])
            sw.append({'d_switch': round(dc, 3), 'head_err_deg': round(abs(math.degrees(wrap(math.radians(q[2]) - th))), 1),
                       'clear': round(clear_at(q[0], q[1], math.radians(q[2]), r[1], obs)[0], 4)})
        m['switch'] = sw
    return m


def res_bad(t_from, t_to, res_lines):
    return any(t_from - 60 <= t <= t_to + 60 and ('OVER' in tags or 'FREQ_LOW' in tags) for t, tags in res_lines)


def shot_metrics(d, res_lines, arm_hint=None):
    shot = json.load(open(os.path.join(d, 'shot.json')))
    raw = json.load(open(os.path.join(d, 'raw.json')))
    sid = shot['id']
    mm = re.match(r'(.+)_(OLD|NEW)_r(\d+)$', sid)
    if mm:
        sub, arm, rk = mm.group(1), mm.group(2), int(mm.group(3))
    else:                                   # --arm DIR=ARM (S8 이전 판 미리보기)
        m2 = re.match(r'(.+)_r(\d+)$', sid)
        sub, rk = (m2.group(1), int(m2.group(2))) if m2 else (sid, 0)
        arm = (shot.get('arm') or '').upper() or arm_hint or '?'
    obs = obstacles(shot)
    t_end = raw['poses'][-1][0] if raw['poses'] else 0
    out = {'id': sid, 'sub': sub, 'arm': arm, 'r': rk, 'labels': shot['labels'], 'result': shot['result'].get('status'),
           't_shot': shot['result'].get('sec'), 'recovery_entries': shot.get('recovery_entries'), 'pose_rate_hz': shot.get('pose_rate_hz'),
           'bt': shot['case'].get('bt', 'AB')}
    inv = []
    if not all(o.get('ok', True) for o in shot.get('obstacles', [])) or not all(o.get('ok', True) for o in shot.get('appear_log') or []):
        inv.append('OBS')
    if shot.get('pushed') and shot['pushed'] > 0.005:
        inv.append('PUSHED')
    if raw['poses']:
        p0 = raw['poses'][0]
        F = fp_poly(p0[1], p0[2], math.radians(p0[3]))
        for o in obs:
            if o['rig'] and not o.get('appear'):
                gd = designed_gap(o['o'])
                if gd is not None and abs(poly_dist(F, o['R']) - gd) > 0.005:
                    inv.append(f"GEOM:{o['name']}:{poly_dist(F, o['R']):.3f}/{gd:.3f}")
    if raw['poses'] and res_bad(raw['poses'][0][0], t_end, res_lines):
        inv.append('RES')
    out['invalid'] = inv
    att = shot.get('attempts', [])
    for i, a in enumerate(att):
        if not a.get('t1'):
            a['t1'] = att[i + 1]['t0'] if i + 1 < len(att) else t_end
    out['attempts'] = [attempt_metrics(shot, raw, a, t_end, obs) for a in att]
    A = out['attempts']
    # 판 전체 (FIELD 는 시도 구분 없이)
    whole = attempt_metrics(shot, raw, {'t0': raw['poses'][0][0], 't1': t_end, 'end': None}, t_end, obs) if raw['poses'] else {}
    out['min_clear'] = whole.get('min_clear')
    out['min_clear_obs'] = whole.get('min_clear_obs')
    out['contact'] = whole.get('contact', 0)
    out['pressing'] = whole.get('pressing', 0)
    out['start_clear'] = whole.get('start_clear')
    if out['bt'] == 'FIELD' and raw['poses']:      # [10-05 B5] 현장 BT 판은 robot_status 로 recovery 구간과 본 주행 구간을 나눠 본다
        st = [(x['t'], x['s']) for x in raw.get('status', [])]
        mins = {'RECOVERY_RUNNING': float('inf'), 'DRIVING': float('inf')}
        for p in raw['poses']:
            cs = [x for x in st if x[0] <= p[0]]
            if cs and cs[-1][1] in mins:
                mins[cs[-1][1]] = min(mins[cs[-1][1]], clear_at(p[1], p[2], math.radians(p[3]), p[0], obs)[0])
        out['min_clear_recov'] = round(mins['RECOVERY_RUNNING'], 4) if mins['RECOVERY_RUNNING'] < 9 else None
        out['min_clear_drive'] = round(mins['DRIVING'], 4) if mins['DRIVING'] < 9 else None
    planners = ' '.join(e['msg'] for e in raw['rosout'] if 'planner_server' in e['name'])
    out['planner'] = ('RGB2_ESC' if 'RecoveryGridBased2 escape] start cannot rotate' in planners else
                      'RGB2' if 'RecoveryGridBased1 plugin failed' in planners or out['bt'] == 'B' else 'RGB1')
    out['start_occupied'] = planners.count('Start occupied')
    if shot.get('appear_log'):
        ts = min(o['t_spawn'] for o in shot['appear_log'])
        cl = [clear_at(p[1], p[2], math.radians(p[3]), p[0], obs, appear_only=True)[0] for p in raw['poses'] if p[0] >= ts]
        out['appear'] = {'t_spawn_after_goal': round(ts - shot['appear_log'][0]['t_goal'], 2),
                         'min_clear_new': round(min(cl), 4) if cl else None}
    if A:
        out['first'] = A[0]['end']
        for k in ('exp_goal', 'exp_align', 'exp_angle', 'exp_rep', 'exp_cusp', 'opt_fail', 'flips', 'R', 'n_osc'):
            out[k] = round(sum(x.get(k, 0) or 0 for x in A), 2)
        for k in ('h_max', 'e_ct', 'stall_far', 'overshoot', 'dmax'):
            v = [x[k] for x in A if x.get(k) is not None]
            out[k] = max(v) if v else None
        v = [x['d_clear'] for x in A if x.get('d_clear') is not None]
        out['d_clear'] = min(v) if v else None
        last = A[-1]
        out['e_xy'], out['e_yaw'] = last.get('e_xy'), last.get('e_yaw')
        out['switch'] = [s for x in A for s in x.get('switch', [])]
        out['t_m'] = round(sum(x['sec'] or 0 for x in A), 2)
    return out


# ---------------- sub-case 판정 ----------------
def med(v):
    v = [x for x in v if x is not None]
    return statistics.median(v) if v else None


def iqr(v):
    v = sorted(x for x in v if x is not None)
    if len(v) < 4:
        return (max(v) - min(v)) / 2 if len(v) > 1 else 0.0
    q = statistics.quantiles(v, n=4)
    return q[2] - q[0]


def p90(v):
    v = sorted(x for x in v if x is not None)
    return v[min(len(v) - 1, int(math.ceil(0.9 * len(v))) - 1)] if v else None


def is_ok(lbl):
    return lbl in ('OK', 'OK_STILL')


def judge(sub, O, N):
    flags = []
    key = sub.split('_')[0]
    cN = sum(x['contact'] + x['pressing'] for x in N)
    cO = sum(x['contact'] + x['pressing'] for x in O)
    if cN > 0 and cO == 0:
        flags.append(f'H1 contact/pressing NEW {cN} OLD 0')
    if key in H1_ONLY or not O or not N:
        return flags
    sc = min((x['start_clear'] for x in O + N if x.get('start_clear') is not None), default=0)
    # [10-05 B5] FIELD 판은 RecoveryFollowPath1 이 도는 recovery 구간 clearance 로 H2 를 본다 (본 주행 FollowPath 는 두 arm 같은 값)
    kc = 'min_clear_recov' if N and N[0]['bt'] == 'FIELD' else 'min_clear'
    mnN = min((x[kc] for x in N if x.get(kc) is not None), default=None)
    mnO = min((x[kc] for x in O if x.get(kc) is not None), default=None)
    if sc >= 0.05 and mnN is not None and mnO is not None and mnN < 0.02 and mnN < mnO - 0.02:
        flags.append(f'H2 {kc} NEW {mnN:.3f} OLD {mnO:.3f}')
    field = N[0]['bt'] == 'FIELD'
    if field:
        sN = sum(1 for x in N if x['result'] == 'SUCCEEDED')
        sO = sum(1 for x in O if x['result'] == 'SUCCEEDED')
        rN, rO = med([x['recovery_entries'] for x in N]), med([x['recovery_entries'] for x in O])
        if sN < sO:
            flags.append(f'H5 SUCCEEDED NEW {sN} < OLD {sO}')
        if rN is not None and rO is not None and rN > rO * 1.5 + 1:
            flags.append(f'H5 recovery_entries NEW {rN} OLD {rO}')
        return flags
    if key not in H3_EXCL and all(is_ok(x.get('first')) for x in O) and any(not is_ok(x.get('first')) for x in N):
        bad = sum(1 for x in N if not is_ok(x.get('first')))
        flags.append(f'H3? NEW 첫 시도 non-OK {bad}/{len(N)} (OLD {len(O)}/{len(O)} OK) → n=6')
    for lbl in ('104_FIRST', 'TIMEOUT30'):
        if any(lbl in x['labels'] for x in N) and not any(lbl in x['labels'] for x in O):
            flags.append(f'H4? {lbl} NEW 에만')
    if sum(x['start_occupied'] for x in N) and not sum(x['start_occupied'] for x in O):
        flags.append('H4? start occupied NEW 에만')
    if key in NOMINAL:
        # [10-05] H6 은 goal checker 를 통과한(마지막 라벨 OK) 판만 — 실패 판의 끝 오차는 H3·H4 쪽이다
        badN = [x for x in N if x['labels'] and x['labels'][-1] == 'OK' and ((x.get('e_xy') or 0) > 0.10 or (x.get('e_yaw') or 0) > 0.8)]
        badO = [x for x in O if x['labels'] and x['labels'][-1] == 'OK' and ((x.get('e_xy') or 0) > 0.10 or (x.get('e_yaw') or 0) > 0.8)]
        if badN and not badO:
            flags.append(f'H6 참값 최종 오차 NEW {len(badN)}판')

    def mo(k):
        return med([x.get(k) for x in O]), med([x.get(k) for x in N])
    o, n = mo('min_clear')
    if o is not None and n is not None and n < o - 0.02 and n < 0.185:     # [10-05 판정 보정] 반발 구간 밖(트인 통로)의 차이는 안전과 무관
        flags.append(f'S1 median min_clear NEW {n:.3f} OLD {o:.3f}')
    o, n = mo('t_m')
    noise = max(iqr([x.get('t_m') for x in O]), iqr([x.get('t_m') for x in N]))
    if o is not None and n is not None and n > 1.3 * o + 2 and n - o > noise:
        flags.append(f'S2 t_m NEW {n:.1f} OLD {o:.1f} s')
    pN, pO = p90([x.get('overshoot') for x in N]), p90([x.get('overshoot') for x in O])
    if pN is not None and pO is not None and pN > 0.05 and pN > pO + 0.03:
        flags.append(f'S3 overshoot p90 NEW {pN:.3f} OLD {pO:.3f}')
    o, n = mo('n_osc')
    if o is not None and n is not None and n >= o + 2:
        flags.append(f'S3 n_osc NEW {n} OLD {o}')
    # [10-05 B3] OK_STILL 판 (안 움직이고 성공, C — 후순위) 은 최종 오차 판정에서 뺀다 (G5: 출발 yaw 그대로 0.67 rad)
    O2 = [x for x in O if x['labels'] and x['labels'][-1] != 'OK_STILL']
    N2 = [x for x in N if x['labels'] and x['labels'][-1] != 'OK_STILL']

    def mo(k, O=O2, N=N2):
        return med([x.get(k) for x in O]), med([x.get(k) for x in N])
    o, n = mo('e_xy')
    if o is not None and n is not None and n > o + 0.03:
        flags.append(f'S4 e_xy NEW {n:.3f} OLD {o:.3f}')
    o, n = mo('e_yaw')
    if o is not None and n is not None and n > o + 0.15:
        flags.append(f'S4 e_yaw NEW {n:.2f} OLD {o:.2f}')

    def mo(k):
        return med([x.get(k) for x in O]), med([x.get(k) for x in N])
    if key in REVERSE:
        o, n = mo('h_max')
        if o is not None and n is not None and n > o + 5:
            flags.append(f'S5 h_max NEW {n:.1f} OLD {o:.1f}°')
    o, n = mo('flips')
    noise = max(iqr([x.get('flips') for x in O]), iqr([x.get('flips') for x in N]))
    if o is not None and n is not None and n > o + 2 and n - o > noise:
        flags.append(f'S6 flips NEW {n} OLD {o}')
    o, n = mo('R')
    noise = max(iqr([x.get('R') for x in O]), iqr([x.get('R') for x in N]))
    if o is not None and n is not None and n > o + 30 and n - o > noise:
        flags.append(f'S6 R NEW {n:.0f} OLD {o:.0f}°')
    fN, fO = sum(x.get('opt_fail') or 0 for x in N), sum(x.get('opt_fail') or 0 for x in O)
    if fN > fO + 5:
        flags.append(f'S7 opt_fail NEW {fN} OLD {fO}')
    for x in N:
        for s in x.get('switch') or []:
            if s['d_switch'] > 0.05 and s['clear'] < 0.05:
                flags.append(f"S8 {x['id']} d_switch {s['d_switch']} clear {s['clear']}")
    sN = sum(1 for x in N if (x.get('stall_far') or 0) >= 2)
    sO = sum(1 for x in O if (x.get('stall_far') or 0) >= 2)
    if sN > sO + 1:
        flags.append(f'S9 stall_far≥2s NEW {sN} OLD {sO}')
    o, n = mo('d_clear')
    nm = med([x.get('min_clear') for x in N])
    if o is not None and n is not None and n < o - 0.02 and nm is not None and nm < 0.185:
        flags.append(f'S10 Δclear NEW {n:.3f} OLD {o:.3f}')
    return flags


def fmt(v, nd=3):
    return '-' if v is None else (f'{v:.{nd}f}' if isinstance(v, float) else str(v))


def main():
    global WALLS
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='*')
    ap.add_argument('--res-log', default=_SP.SIM_RUNS + '/res_monitor.log')
    ap.add_argument('--out', default='')
    ap.add_argument('--arm', action='append', default=[], metavar='DIR=OLD|NEW', help='arm 이름이 없는 판 폴더의 arm 지정 (미리보기)')
    a = ap.parse_args()
    WALLS = walls()
    res_lines = []
    if os.path.exists(a.res_log):
        import datetime
        day = None
        for line in open(a.res_log, errors='replace'):
            m = re.match(r'(\d{4}-\d\d-\d\d) (\d\d:\d\d:\d\d) res_monitor', line)
            if m:
                day = m.group(1)
                continue
            m = re.match(r'(\d\d:\d\d:\d\d) cpu1m', line)
            if m and day:
                t = datetime.datetime.fromisoformat(f'{day} {m.group(1)}').timestamp()
                res_lines.append((t, line))
    shots = []
    hints = dict(x.split('=', 1) for x in a.arm)
    for d in a.dirs + list(hints):
        for s in sorted(glob.glob(os.path.join(d, '**', 'shot.json'), recursive=True)):
            try:
                shots.append(shot_metrics(os.path.dirname(s), res_lines, hints.get(d)))
            except Exception as e:     # noqa: BLE001 — 한 판의 오류로 전체를 멈추지 않는다
                print(f'[ab_metrics] {s}: {e!r}')
    out = a.out or (a.dirs + list(hints))[0]
    with open(os.path.join(out, 'metrics.jsonl'), 'w') as f:
        for s in shots:
            f.write(json.dumps(s, ensure_ascii=False) + '\n')
    subs = {}
    for s in shots:
        subs.setdefault(s['sub'], {'OLD': [], 'NEW': []}).setdefault(s['arm'], []).append(s)
    cols = ['n', 'labels', 'first_ok', 't_m', 'min_clear', 'contact', 'start_clear', 'd_clear', 'overshoot', 'e_xy', 'e_yaw',
            'h_max', 'flips', 'R', 'n_osc', 'stall_far', 'opt_fail', 'planner', 'invalid']
    L = ['| sub | arm | ' + ' | '.join(cols) + ' |', '|' + '---|' * (len(cols) + 2)]
    flagged = []
    for sub, g in subs.items():
        for arm in ('OLD', 'NEW'):
            X = [x for x in g.get(arm, []) if not x['invalid']]
            Xall = g.get(arm, [])
            if not Xall:
                continue
            row = {'n': f'{len(X)}/{len(Xall)}',
                   'labels': ' '.join('/'.join(x['labels']) or '-' for x in X),
                   'first_ok': sum(1 for x in X if is_ok(x.get('first'))),
                   't_m': fmt(med([x.get('t_m') for x in X]), 1), 'min_clear': fmt(min((x['min_clear'] for x in X if x['min_clear'] is not None), default=None)),
                   'contact': sum(x['contact'] + x['pressing'] for x in X), 'start_clear': fmt(med([x.get('start_clear') for x in X])),
                   'd_clear': fmt(med([x.get('d_clear') for x in X])), 'overshoot': fmt(p90([x.get('overshoot') for x in X])),
                   'e_xy': fmt(med([x.get('e_xy') for x in X])), 'e_yaw': fmt(med([x.get('e_yaw') for x in X]), 2),
                   'h_max': fmt(med([x.get('h_max') for x in X]), 1), 'flips': fmt(med([x.get('flips') for x in X]), 1),
                   'R': fmt(med([x.get('R') for x in X]), 0), 'n_osc': fmt(med([x.get('n_osc') for x in X]), 1),
                   'stall_far': fmt(max((x.get('stall_far') or 0 for x in X), default=None), 1),
                   'opt_fail': sum(x.get('opt_fail') or 0 for x in X),
                   'planner': ','.join(sorted(set(x['planner'] for x in X))),
                   'invalid': ';'.join(i for x in Xall for i in x['invalid'])[:80] or '-'}
            L.append(f'| {sub} | {arm} | ' + ' | '.join(str(row[c]) for c in cols) + ' |')
        O = [x for x in g.get('OLD', []) if not x['invalid']]
        N = [x for x in g.get('NEW', []) if not x['invalid']]
        fl = judge(sub, O, N)
        if fl:
            flagged.append((sub, fl))
    L += ['', '## flag', '']
    L += [f'- **{s}**: ' + '; '.join(f) for s, f in flagged] or ['- 없음']
    open(os.path.join(out, 'ab_table.md'), 'w').write('\n'.join(L) + '\n')
    # 노출
    rows = [('inversion xy/yaw', 'exp_cusp'), ('GoalCritic 1.4→0.3', 'exp_goal'), ('PathFollow 1.4→0.3', 'exp_goal'),
            ('PathAlign 0.5→0.15·offset 3', 'exp_align'), ('PathAngle 0.5→0.15', 'exp_angle'), ('CostCritic near_goal 1.0→0.2', 'exp_rep')]
    E = ['| parameter | 지표 | NEW 노출 > 0 sub-case 수 | sub-case (NEW 합계) |', '|---|---|---|---|']
    for name, k in rows:
        hit = []
        for sub, g in subs.items():
            v = sum(x.get(k) or 0 for x in g.get('NEW', []) if not x['invalid'])
            if v > 0:
                hit.append(f'{sub}({v:.1f})' if k != 'exp_cusp' else f'{sub}({int(v)})')
        E.append(f"| {name} | {k} | {len(hit)}{'' if len(hit) >= 2 else ' **미달**'} | {', '.join(hit)} |")
    open(os.path.join(out, 'exposure.md'), 'w').write('\n'.join(E) + '\n')
    print('\n'.join(L))
    print()
    print('\n'.join(E))


if __name__ == '__main__':
    main()
