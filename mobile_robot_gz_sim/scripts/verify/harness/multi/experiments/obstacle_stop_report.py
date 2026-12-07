#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-08 W2] 정적 장애물(box) 이 나타난 뒤 로봇이 언제·몇 m 에서 반응했는지 판 하나에서 뽑는다.

    python3 obstacle_stop_report.py <판 폴더> [--hits] [--near 3.5] [--late 2.5] [--view 3.0] [--ctx 6]

W2 요청 (10-08): "장애물이 경로에 있음에도 3,4 m 쯤에서 일시정지 안 하고 1,2 m 까지 접근한 뒤 pause 걸리는 경우".
판정은 하지 않는다 (측정 도구, 종료 코드는 폴더 오류 2 말고 항상 0).

입력 (판 폴더 = relay.log 가 있는 폴더. <plan>/<name>/ 의 상위 <plan>/ 을 주면 relay.log 가 있는 하위 폴더를 모두 돈다):
  relay.log   '[HH:MM:SS] [OPS] rN box_add name=X at=(x,y) size=s result=ok'  → box 수명 시작 (map 좌표)
              '[HH:MM:SS] [OPS] rN box_remove name=X ...'                       → 같은 이름 box 수명 끝
              (box 는 월드 물체다. 줄 앞의 rN 은 그 단계를 돌린 ops 로봇일 뿐이라 모든 로봇에 대해 계산한다.)
  poses.log   'HH:MM:SS.mmm rN x y yaw_deg'  (pose_logger: map 좌표 = gz - offset, 0.5 s 표본)
  robots.json 로봇 이름·domain·시작 위치 (map_x/map_y 와 첫 poses 표본이 0.5 m 넘게 다르면 offset 경고)
  r<domain-42>.jsonl  기록기 출력 (run_ab.sh 의 기록기 번호 함정: r<i>.jsonl 은 domain 42+i 로봇) —
              robot_status, static_collision{replan}, nav_pause_flag, plan, log:* 를 쓴다
  r<name>.log path_validator_node 줄: '[StaticCollision] HIT! ... Pos: (x, y)' (1 s throttle, 첫 HIT 는 늘 찍힌다),
              '[V2 M-6] 자기 발자국 안의 lethal 셀 N 개를 무시' (2 s throttle), 'Robot not in driving state',
              'Global path is empty', 'Suppressed by Agent Hold' (모두 throttle 이라 개수는 하한).

사건 = box 하나의 수명 [add, remove 또는 판 끝] × 로봇 하나. 수명 안에 로봇이 box 중심 --near m 안으로 들어온 쌍만 적는다.
  d_add      add 순간 로봇 중심 ↔ box 중심 거리 (m), 그때 robot_status
  view       수명 안에서 로봇이 box 표면 --view m (현장 global_costmap obstacle_layer obstacle_max_range 3.0) 안에
             처음 들어온 시각·중심거리 — 이 시각 전에는 costmap 에 box 가 찍힐 수 없다
  HIT(box)   r.log StaticCollision HIT 중 Pos 가 box 에서 0.25 m 안인 첫 줄 — 시각, 로봇 중심거리, HIT 셀까지 거리, 속도
  replan     jsonl static_collision replan:true 의 첫 시각 (view 1 s 전 이후, 이유 무관) 과 그때 중심거리
  stop       PAUSE 뒤 처음으로 0.5 s 표본 간 이동 < 0.01 m 인 시각·거리 (실제 멈춘 자리). PAUSE 줄의 [V2 junction] 표시는
             HIT~PAUSE 사이 fleet_decision '교차로 한가운데 → 빠져나간 뒤 정지' (0.2 m/s 로 교차로를 비운 뒤 멈춤)
  PAUSED     view 1 s 전 이후 첫 robot_status PAUSED 시각·거리·원인 (static = 1.5 s 안에 replan:true, op = nav_pause_flag true, ? = 기타)
  min        수명 안 최소 중심거리·표면거리, 그 시각 status
  flag       LATE   : HIT(box) 가 표면 < --late − 0.3 m (0.6 m 가운데 상자면 중심 < --late) 에서 처음 났는데, 그 전 수명 안에
                      로봇이 표면 > --view (=box 가 센서 범위 밖) 에서 출발해 다가왔다 — 즉 볼 수 있었던 거리보다 늦게 잡았다
                      ([10-08 W2 세트] 중심 기준이던 것을 표면 기준으로 — 0.3·0.4 상자·가장자리 상자 (가로로 비낀 중심) 도 같은 잣대)
             MISS   : HIT(box) 없이 중심 1.5 m 안까지 갔다
             OPPAUSE: view 진입 순간 로봇이 이미 PAUSED (관제 pause 등) 였다 — 정지 중 검출 경로
             PRE    : add 순간 이미 표면 --view m 안 (갑자기 나타난 장애물 — 접근 거리 판정 대상 아님)
             GOAL   : 첫 HIT(box) 가 GoalOcc: TRUE (goal 점유 흐름 — 경로 위 장애물 접근과 다른 판정)
             ONROBOT: add 순간 로봇 중심 1.0 m 안 (로봇 옆/위에 생성 — 접근 거리 판정 대상 아님)
  replan·PAUSE 는 view 1 s 전부터 찾는다 (box 가 보이기 전의 다른 원인 정지를 빼려고).
  ctx        view 진입 ~ 첫 HIT(box) 사이 validator 줄 수: M6 (자기 발자국 무시), ND (not driving), EMP (path empty),
             AH (agent hold). M6 > 0 이면 broad phase 가 로봇 발밑 셀에서 멈추고 narrow phase 가 1.0 m 뒤 끊겨
             앞쪽 box 를 못 본 정황 (path_validator_node.cpp validatePathOptimized: broad 첫 253 셀 → backtrack 0.55 m →
             연속 0 이면 broad 지점에서 1.0 m 넘어 break).

--hits : box 와 무관하게 판의 StaticCollision HIT 일화 (앞 HIT 와 3 s 넘게 떨어진 첫 HIT) 를 모두 적는다 — 로봇 위치,
         HIT 셀, 로봇 ↔ HIT 셀 거리, status, 속도. box 없는 밀집 판에서 "처음 잡은 거리" 분포를 볼 때 쓴다.

출력 마지막 줄 (grep 용):
    obstacle_stop: events=<n> late=<n> miss=<n> oppause=<n> pre=<n> median_hit_center=<m>
"""
import argparse
import json
import math
import os
import re
import statistics
import sys
import time
from bisect import bisect_left

RE_BOX_ADD = re.compile(r'^\[(\d\d):(\d\d):(\d\d)\] \[OPS\] (\S+) box_add name=(\S+) at=\(([-\d.]+),([-\d.]+)\) size=([\d.]+) result=(\S+)')
RE_BOX_RM = re.compile(r'^\[(\d\d):(\d\d):(\d\d)\] \[OPS\] (\S+) box_remove name=(\S+) .*result=(\S+)')
RE_POSE = re.compile(r'^(\d\d):(\d\d):(\d\d(?:\.\d+)?)\s+(\S+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)')
RE_ROSLOG = re.compile(r'\[(INFO|WARN|ERROR|DEBUG|FATAL) (\d{4}-\d\d-\d\d \d\d:\d\d:\d\d(?:\.\d+)?) [^\]]*\] \[(path_validator_node|fleet_decision_node)\]: (.*)')
RE_HITPOS = re.compile(r'Pos: \(([-\d.]+), ([-\d.]+)\)')
RE_M6 = re.compile(r'lethal 셀 (\d+) 개')
RE_ANSI = re.compile(r'\x1b\[[0-9;]*m|\[[0-9;]*m$')

VIEW_DEFAULT = 3.0   # 현장 nav2_params global_costmap obstacle_layer.scan_points2.obstacle_max_range


class Clock:
    """HH:MM:SS 를 epoch 로. 파일 안에서 시간이 단조라고 보고 자정 넘김을 +24 h 로 이어 붙인다."""

    def __init__(self, ref_epoch):
        lt = time.localtime(ref_epoch)
        self.midnight = time.mktime((lt.tm_year, lt.tm_mon, lt.tm_mday, 0, 0, 0, 0, 0, -1))
        self.prev = ref_epoch - 600.0

    def conv(self, h, m, s):
        sod = int(h) * 3600 + int(m) * 60 + float(s)
        t = self.midnight + sod
        while t < self.prev - 3600.0:
            t += 86400.0
        self.prev = max(self.prev, t)
        return t


def _rec_by_mid(d):
    """[S5 b2] RUN_INFO 에 rec_by=mid 줄이 있으면 기록기 출력이 r<mid>.jsonl (도메인과 무관). 없으면 옛 규칙 (domain-42)."""
    try:
        return any(ln.strip() == 'rec_by=mid' for ln in open(os.path.join(d, 'RUN_INFO'), errors='replace'))
    except OSError:
        return False


def hms(t):
    if t is None:
        return '-'
    lt = time.localtime(t)
    return time.strftime('%H:%M:%S', lt) + f'.{int((t % 1) * 10)}'


def f2(x, nd=2):
    return '-' if x is None else f'{x:.{nd}f}'


def find_run_dirs(path):
    if os.path.isfile(os.path.join(path, 'relay.log')):
        return [path]
    out = []
    for n in sorted(os.listdir(path)):
        p = os.path.join(path, n)
        if os.path.isdir(p) and os.path.isfile(os.path.join(p, 'relay.log')):
            out.append(p)
    return out


def load_robots(d):
    robots = []
    try:
        with open(os.path.join(d, 'robots.json')) as f:
            js = json.load(f)
        for r in js.get('robots', []):
            robots.append({'name': r['name'], 'mid': r.get('mid'), 'domain': r.get('domain'),
                           'map_x': r.get('map_x', r.get('x')), 'map_y': r.get('map_y', r.get('y'))})
    except (OSError, ValueError, KeyError):
        pass
    return robots


def load_jsonl(path):
    rows = []
    try:
        with open(path, errors='replace') as f:
            for line in f:
                try:
                    d = json.loads(line)
                except ValueError:
                    continue
                if 't' in d and 'topic' in d:
                    rows.append(d)
    except OSError:
        pass
    rows.sort(key=lambda d: d['t'])
    return rows


def first_epoch(d, robots):
    for r in robots:
        dom = r.get('domain')
        cands = []
        if dom is not None and not _rec_by_mid(d):   # [S5 b2]
            cands.append(os.path.join(d, f'r{dom - 42}.jsonl'))
        cands.append(os.path.join(d, f"{r['name']}.jsonl"))
        for p in cands:
            try:
                with open(p) as f:
                    return json.loads(f.readline())['t']
            except (OSError, ValueError, KeyError):
                continue
    for n in sorted(os.listdir(d)):
        if n.endswith('.log') and n.startswith('r'):
            try:
                with open(os.path.join(d, n), errors='replace') as f:
                    for i, line in enumerate(f):
                        m = re.search(r'(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d)', line)
                        if m:
                            return time.mktime(time.strptime(m.group(1), '%Y-%m-%d %H:%M:%S'))
                        if i > 3000:
                            break
            except OSError:
                pass
    return os.path.getmtime(os.path.join(d, 'relay.log')) - 3600


def load_boxes(d, ref):
    clk = Clock(ref)
    boxes, open_ = [], {}
    with open(os.path.join(d, 'relay.log'), errors='replace') as f:
        for line in f:
            m = RE_BOX_ADD.match(line)
            if m:
                h, mi, s, rn, name, x, y, size, res = m.groups()
                t = clk.conv(h, mi, s)
                if res != 'ok':
                    continue
                if name in open_:   # 같은 이름 재생성 → 앞 것 닫기
                    open_[name]['t_rm'] = t
                b = {'name': name, 'x': float(x), 'y': float(y), 'size': float(size), 't_add': t, 't_rm': None, 'ops': rn}
                boxes.append(b)
                open_[name] = b
                continue
            m = RE_BOX_RM.match(line)
            if m:
                h, mi, s, rn, name, res = m.groups()
                t = clk.conv(h, mi, s)
                if name in open_:
                    open_[name]['t_rm'] = t
                    del open_[name]
    return boxes


def load_poses(d, ref):
    clk = Clock(ref)
    poses = {}
    try:
        with open(os.path.join(d, 'poses.log'), errors='replace') as f:
            for line in f:
                m = RE_POSE.match(line)
                if not m:
                    continue
                h, mi, s, rn, x, y, yaw = m.groups()
                t = clk.conv(h, mi, s)
                poses.setdefault(rn, []).append((t, float(x), float(y), float(yaw)))
    except OSError:
        pass
    for v in poses.values():
        v.sort()
    return poses


def load_vlog(path):
    """path_validator_node 줄 + fleet_decision '[V2 junction]' 줄 (epoch, kind, text, hit_xy)."""
    out = []
    try:
        with open(path, errors='replace') as f:
            for line in f:
                if 'path_validator_node' not in line and 'junction' not in line:
                    continue
                m = RE_ROSLOG.search(line)
                if not m:
                    continue
                ts, node, msg = m.group(2), m.group(3), RE_ANSI.sub('', m.group(4).rstrip())
                base, frac = (ts.split('.') + ['0'])[:2]
                t = time.mktime(time.strptime(base, '%Y-%m-%d %H:%M:%S')) + float('0.' + frac)
                if node == 'fleet_decision_node':
                    if '[V2 junction]' in msg:
                        out.append((t, 'JX', msg, None))
                    continue
                if '[StaticCollision] HIT!' in msg:
                    hm = RE_HITPOS.search(msg)
                    xy = (float(hm.group(1)), float(hm.group(2))) if hm else None
                    out.append((t, 'HIT', msg, xy))
                elif 'M-6' in msg:
                    out.append((t, 'M6', msg, None))
                elif 'not in driving state' in msg:
                    out.append((t, 'ND', msg, None))
                elif 'Global path is empty' in msg:
                    out.append((t, 'EMP', msg, None))
                elif 'Suppressed by Agent Hold' in msg:
                    out.append((t, 'AH', msg, None))
                elif 'AgentCollision] HIT' in msg:
                    out.append((t, 'AHIT', msg, None))
    except OSError:
        pass
    out.sort(key=lambda r: r[0])
    return out


def pose_at(seq, t, tol=1.0):
    if not seq:
        return None
    ts = [p[0] for p in seq] if not hasattr(pose_at, '_c') or pose_at._c[0] is not seq else pose_at._c[1]
    pose_at._c = (seq, ts)
    i = bisect_left(ts, t)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(seq) and abs(seq[j][0] - t) <= tol:
            if best is None or abs(seq[j][0] - t) < abs(best[0] - t):
                best = seq[j]
    return best


def speed_at(seq, t):
    a, b = pose_at(seq, t - 0.6, 0.6), pose_at(seq, t + 0.6, 0.6)
    if not a or not b or b[0] - a[0] < 0.2:
        return None
    return math.hypot(b[1] - a[1], b[2] - a[2]) / (b[0] - a[0])


def surf_dist(px, py, b):
    h = b['size'] / 2.0
    dx = max(abs(px - b['x']) - h, 0.0)
    dy = max(abs(py - b['y']) - h, 0.0)
    return math.hypot(dx, dy)


def status_at(st, t):
    """st = [(t, status)] 정렬. t 직전 status."""
    if not st:
        return None
    ts = [s[0] for s in st]
    i = bisect_left(ts, t + 1e-6) - 1
    return st[i][1] if i >= 0 else None


def analyse_run(d, a):
    robots = load_robots(d)
    ref = first_epoch(d, robots)
    boxes = load_boxes(d, ref)
    poses = load_poses(d, ref)
    if not robots:
        robots = [{'name': n, 'domain': None, 'map_x': None, 'map_y': None} for n in sorted(poses)]
    run_end = max((v[-1][0] for v in poses.values() if v), default=None)

    rdata = {}
    warns = []
    for r in robots:
        name = r['name']
        jl = None
        if r.get('domain') is not None and not _rec_by_mid(d) and os.path.exists(os.path.join(d, f"r{r['domain'] - 42}.jsonl")):   # [S5 b2]
            jl = os.path.join(d, f"r{r['domain'] - 42}.jsonl")
        elif os.path.exists(os.path.join(d, f'{name}.jsonl')):
            jl = os.path.join(d, f'{name}.jsonl')
        rows = load_jsonl(jl) if jl else []
        st = [(x['t'], x['value']) for x in rows if x['topic'] == 'robot_status' and isinstance(x['value'], str)]
        # 같은 status 반복 제거
        st2 = []
        for t, s in st:
            if not st2 or st2[-1][1] != s:
                st2.append((t, s))
        rep = [x['t'] for x in rows if x['topic'] == 'static_collision' and isinstance(x['value'], dict)
               and x['value'].get('replan')]
        navp = [(x['t'], bool(x['value'])) for x in rows if x['topic'] == 'nav_pause_flag']
        vlog = load_vlog(os.path.join(d, f'{name}.log'))
        seq = poses.get(name, [])
        if seq and r.get('map_x') is not None:
            off = math.hypot(seq[0][1] - r['map_x'], seq[0][2] - r['map_y'])
            if off > 0.5:
                warns.append(f'{name}: 첫 poses 표본이 robots.json 시작점에서 {off:.2f} m — map offset 확인')
        if not rows:
            warns.append(f'{name}: jsonl 없음 ({jl})')
        rdata[name] = {'st': st2, 'rep': rep, 'navp': navp, 'vlog': vlog, 'seq': seq}

    events = []
    for b in boxes:
        t0 = b['t_add']
        t1 = b['t_rm'] if b['t_rm'] is not None else (run_end or t0 + 3600)
        h = b['size'] / 2.0
        for name, R in rdata.items():
            seq = [p for p in R['seq'] if t0 - 0.6 <= p[0] <= t1]
            if not seq:
                continue
            dmin_c, pmin = min(((math.hypot(p[1] - b['x'], p[2] - b['y']), p) for p in seq), key=lambda z: z[0])
            if dmin_c > a.near:
                continue
            e = {'run': os.path.basename(os.path.dirname(d.rstrip('/'))) + '/' + os.path.basename(d.rstrip('/')),
                 'robot': name, 'box': b['name'], 'bx': b['x'], 'by': b['y'], 'size': b['size'],
                 't_add': t0, 't_rm': b['t_rm']}
            p0 = pose_at(R['seq'], t0, 1.0)
            e['d_add'] = math.hypot(p0[1] - b['x'], p0[2] - b['y']) if p0 else None
            e['s_add'] = surf_dist(p0[1], p0[2], b) if p0 else None
            e['st_add'] = status_at(R['st'], t0)
            # view: 표면 거리 ≤ a.view 첫 표본
            tv = None
            for p in seq:
                if p[0] >= t0 and surf_dist(p[1], p[2], b) <= a.view:
                    tv = p
                    break
            e['t_view'] = tv[0] if tv else None
            e['d_view'] = math.hypot(tv[1] - b['x'], tv[2] - b['y']) if tv else None
            e['st_view'] = status_at(R['st'], tv[0]) if tv else None
            # 첫 HIT(box)
            tol = h * math.sqrt(2) + 0.25
            hb = None
            for (t, k, msg, xy) in R['vlog']:
                if k == 'HIT' and t0 - 0.2 <= t <= t1 and xy and math.hypot(xy[0] - b['x'], xy[1] - b['y']) <= tol:
                    hb = (t, xy, msg)
                    break
            e['t_hit'] = hb[0] if hb else None
            e['goal_occ'] = bool(hb and 'GoalOcc: TRUE' in hb[2])
            if hb:
                ph = pose_at(R['seq'], hb[0], 1.0)
                e['d_hit'] = math.hypot(ph[1] - b['x'], ph[2] - b['y']) if ph else None
                e['s_hit'] = surf_dist(ph[1], ph[2], b) if ph else None
                e['d_hitcell'] = math.hypot(ph[1] - hb[1][0], ph[2] - hb[1][1]) if ph else None
                e['v_hit'] = speed_at(R['seq'], hb[0])
                e['st_hit'] = status_at(R['st'], hb[0])
                e['hit_xy'] = hb[1]
            else:
                e.update(d_hit=None, s_hit=None, d_hitcell=None, v_hit=None, st_hit=None, hit_xy=None)
            # 첫 replan:true (이유 무관)
            tw = max(t0 - 0.2, (e['t_view'] - 1.0) if e['t_view'] else t0 - 0.2)   # view 1 s 전부터 (앞선 다른 사건 제외)
            tr = next((t for t in R['rep'] if tw <= t <= t1), None)
            e['t_rep'] = tr
            pr = pose_at(R['seq'], tr, 1.0) if tr else None
            e['d_rep'] = math.hypot(pr[1] - b['x'], pr[2] - b['y']) if pr else None
            # 첫 PAUSED (add 뒤 진입)
            tp = None
            prev = status_at(R['st'], tw)
            for (t, s) in R['st']:
                if tw < t <= t1 and s == 'PAUSED':
                    tp = t
                    break
            if tp is None and prev == 'PAUSED':
                tp = tw
            e['t_pause'] = tp
            if tp:
                pp = pose_at(R['seq'], tp, 1.0)
                e['d_pause'] = math.hypot(pp[1] - b['x'], pp[2] - b['y']) if pp else None
                e['s_pause'] = surf_dist(pp[1], pp[2], b) if pp else None
                cause = '?'
                if any(tp - 1.5 <= t <= tp + 0.3 for t in R['rep']):
                    cause = 'static'
                elif any(v and tp - 2.0 <= t <= tp + 0.5 for t, v in R['navp']):
                    cause = 'op'
                elif prev == 'PAUSED' and tp == tw:
                    cause = 'before'
                e['pause_cause'] = cause
            else:
                e['d_pause'] = None
                e['s_pause'] = None
                e['pause_cause'] = None
            # 실제 정지: PAUSE 뒤 처음으로 0.5 s 표본 간 이동 < 0.01 m
            e['t_stop'] = e['d_stop'] = None
            if tp:
                sq = [p for p in R['seq'] if p[0] >= tp - 0.3]
                for p_a, p_b in zip(sq, sq[1:]):
                    if math.hypot(p_b[1] - p_a[1], p_b[2] - p_a[2]) < 0.01:
                        e['t_stop'] = p_a[0]
                        e['d_stop'] = math.hypot(p_a[1] - b['x'], p_a[2] - b['y'])
                        e['s_stop'] = surf_dist(p_a[1], p_a[2], b)
                        break
            # HIT → PAUSE 사이 교차로 비우기 (fleet_decision '[V2 junction] ... 빠져나간 뒤 정지')
            th = e['t_hit'] or e['t_rep']
            e['jx'] = bool(th and any(k == 'JX' and th - 0.2 <= t <= (e['t_pause'] or th) + 0.5
                                      for (t, k, m, xy) in R['vlog']))
            e['d_min'] = dmin_c
            e['s_min'] = surf_dist(pmin[1], pmin[2], b)
            e['t_min'] = pmin[0]
            e['st_min'] = status_at(R['st'], pmin[0])
            # ctx: view ~ 첫 HIT(box) (없으면 ~ min 시각)
            ws = e['t_view'] if e['t_view'] else t0
            we = e['t_hit'] if e['t_hit'] else e['t_min']
            cnt = {'M6': 0, 'ND': 0, 'EMP': 0, 'AH': 0, 'HIT': 0}
            ctx_lines = []
            for (t, k, msg, xy) in R['vlog']:
                if ws - 0.5 <= t <= we + 0.05:
                    if k in cnt:
                        cnt[k] += 1
                    if k != 'ND':
                        ctx_lines.append((t, k, msg))
            e['ctx'] = cnt
            e['ctx_lines'] = ctx_lines[-a.ctx:]
            m6n = [int(RE_M6.search(m).group(1)) for (_, k, m) in ctx_lines if k == 'M6' and RE_M6.search(m)]
            e['m6_cells'] = max(m6n) if m6n else 0
            # 다른 HIT (box 아님) 이 view~hit 사이에 있었나 (다른 원인 HIT 로 이미 정지 중일 수 있다)
            e['other_hits'] = sum(1 for (t, k, m, xy) in R['vlog'] if k == 'HIT' and ws <= t < we and xy
                                  and math.hypot(xy[0] - b['x'], xy[1] - b['y']) > tol)
            # flags
            flags = []
            far_before = [p for p in seq if p[0] >= t0 and (e['t_hit'] is None or p[0] < e['t_hit'])
                          and surf_dist(p[1], p[2], b) > a.view]
            if e['s_add'] is not None and e['s_add'] <= a.view:
                flags.append('PRE')
            if e['s_hit'] is not None and e['s_hit'] < a.late - 0.3 and far_before:
                flags.append('LATE')
            if e['t_hit'] is None and dmin_c < 1.5:
                flags.append('MISS')
            if e['st_view'] == 'PAUSED':
                flags.append('OPPAUSE')
            if e['goal_occ']:
                flags.append('GOAL')
            if e['d_add'] is not None and e['d_add'] < 1.0:
                flags.append('ONROBOT')
            e['flags'] = flags
            events.append(e)

    hits = []
    if a.hits:
        for name, R in rdata.items():
            last = -1e9
            for (t, k, msg, xy) in R['vlog']:
                if k != 'HIT':
                    continue
                if t - last > 3.0:
                    p = pose_at(R['seq'], t, 1.0)
                    m6b = any(k2 == 'M6' and t - 5.0 <= t2 < t for (t2, k2, _m, _x) in R['vlog'])
                    hits.append({'robot': name, 't': t, 'xy': xy, 'm6b': m6b,
                                 'pose': p, 'd': math.hypot(p[1] - xy[0], p[2] - xy[1]) if (p and xy) else None,
                                 'v': speed_at(R['seq'], t), 'st': status_at(R['st'], t)})
                last = t
    return events, hits, warns


def print_events(d, events, hits, warns, a):
    print(f'=== {d}')
    for w in warns:
        print(f'  [경고] {w}')
    if not events:
        print('  (box 수명 안에 --near 안으로 들어온 로봇 없음)')
    for e in events:
        print(f"  [{e['robot']}] box={e['box']} ({e['bx']:.2f},{e['by']:.2f}) size={e['size']}  flags={','.join(e['flags']) or '-'}")
        print(f"     add   {hms(e['t_add'])}  d={f2(e['d_add'])} (표면 {f2(e['s_add'])})  status={e['st_add']}"
              f"   remove {hms(e['t_rm'])}")
        print(f"     view  {hms(e['t_view'])}  d={f2(e['d_view'])}  status={e['st_view']}   (표면 ≤ {a.view} m)")
        hx = f"({e['hit_xy'][0]:.2f},{e['hit_xy'][1]:.2f})" if e['hit_xy'] else '-'
        print(f"     HIT   {hms(e['t_hit'])}  d={f2(e['d_hit'])} (표면 {f2(e['s_hit'])}, HIT셀까지 {f2(e['d_hitcell'])})"
              f"  v={f2(e['v_hit'])} m/s  status={e['st_hit']}  cell={hx}"
              + (f"  view→HIT {e['t_hit'] - e['t_view']:.1f}s" if e['t_hit'] and e['t_view'] else ''))
        print(f"     replan{hms(e['t_rep'])}  d={f2(e['d_rep'])}")
        print(f"     PAUSE {hms(e['t_pause'])}  d={f2(e['d_pause'])}  원인={e['pause_cause']}"
              + ('  [V2 junction 비우기 뒤 정지]' if e['jx'] else ''))
        print(f"     stop  {hms(e['t_stop'])}  d={f2(e['d_stop'])} (표면 {f2(e.get('s_stop'))})")
        print(f"     min   {hms(e['t_min'])}  d={f2(e['d_min'])} (표면 {f2(e['s_min'])})  status={e['st_min']}")
        c = e['ctx']
        print(f"     ctx   M6={c['M6']} (최대 {e['m6_cells']} 셀) ND={c['ND']} EMP={c['EMP']} AH={c['AH']} 다른HIT={e['other_hits']}")
        for (t, k, msg) in e['ctx_lines']:
            print(f"        {hms(t)} {k:4s} {msg[:150]}")
    if hits:
        ds, mv = [], []
        print(f'  --- StaticCollision HIT 일화 (3 s 간격) {len(hits)} 건')
        print('     robot  time        robot(x,y)        hit(x,y)          d_cell  v     M6<5s status')
        for h in hits:
            p = h['pose']
            pxy = f"({p[1]:.2f},{p[2]:.2f})" if p else '-'
            hxy = f"({h['xy'][0]:.2f},{h['xy'][1]:.2f})" if h['xy'] else '-'
            print(f"     {h['robot']:5s}  {hms(h['t'])}  {pxy:17s} {hxy:17s} {f2(h['d']):6s}  {f2(h['v']):5s} {'Y' if h['m6b'] else '-':5s} {h['st']}")
        ds = [h['d'] for h in hits if h['d'] is not None]
        if ds:
            ds.sort()
            print(f"     d_cell 분포: n={len(ds)} min={ds[0]:.2f} median={statistics.median(ds):.2f} max={ds[-1]:.2f}"
                  f"  <1.0={sum(x < 1.0 for x in ds)} 1.0-2.0={sum(1.0 <= x < 2.0 for x in ds)}"
                  f" 2.0-3.0={sum(2.0 <= x < 3.0 for x in ds)} >=3.0={sum(x >= 3.0 for x in ds)}")
            mv = [h for h in hits if h['d'] is not None and (h['v'] or 0) >= 0.15]
            if mv:
                dm = sorted(h['d'] for h in mv)
                print(f"     주행 중(v≥0.15) 첫 HIT: n={len(dm)} median={statistics.median(dm):.2f} <1.5={sum(x < 1.5 for x in dm)}"
                      f"  그중 직전 5 s 에 M-6 = {sum(1 for h in mv if h['m6b'] and h['d'] < 1.5)}")
        print(f"hits_summary: n={len(ds)} median={f2(statistics.median(ds)) if ds else '-'}"
              f" moving={len(mv) if ds else 0}")


def print_table(all_ev):
    """[10-08 W2 세트] 사건 한 줄 요약 (거리는 모두 표면 = 로봇 중심 ↔ 상자 가장자리, m. 차체 앞면까지는 0.32 m 더 가깝다).
    box 이름 = <판>_L<바퀴>_<자리>_<가로><크기>_<나타남> (gen_w2.py) 이면 그대로 사례 표가 된다."""
    if not all_ev:
        return
    print('--- 사건 요약 (표면 거리 m: add·view 는 생길 때·센서 안에 든 때, HIT·PAUSE·stop·min; jx = 교차로 비우기, M6 = view~HIT 의 M-6 줄 수)')
    print(f"  {'run':28s} {'box':26s} {'add':>5s} {'HIT':>5s} {'PAUSE':>5s} {'stop':>5s} {'min':>5s} {'v':>4s} "
          f"{'v→H':>4s} jx M6  flags")
    for e in all_ev:
        vh = f"{e['t_hit'] - e['t_view']:.1f}" if e['t_hit'] and e['t_view'] else '-'
        print(f"  {e['run'][-28:]:28s} {e['box'][:26]:26s} {f2(e['s_add']):>5s} {f2(e['s_hit']):>5s} {f2(e.get('s_pause')):>5s} "
              f"{f2(e.get('s_stop')):>5s} {f2(e['s_min']):>5s} {f2(e['v_hit'], 1):>4s} {vh:>4s} {'Y' if e['jx'] else '-':2s} "
              f"{e['ctx']['M6']:<3d} {','.join(e['flags']) or '-'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--near', type=float, default=3.5, help='box 중심 이 거리 안에 들어온 로봇만 (m)')
    ap.add_argument('--late', type=float, default=2.5, help='LATE: 첫 HIT(box) 표면거리 < late − 0.3 (0.6 가운데 상자의 중심거리 상한, m)')
    ap.add_argument('--view', type=float, default=VIEW_DEFAULT, help='센서 marking 거리 (표면 기준, m)')
    ap.add_argument('--ctx', type=int, default=6, help='HIT 직전 validator 줄 몇 개')
    ap.add_argument('--hits', action='store_true', help='StaticCollision HIT 일화 전체 표도 찍는다')
    ap.add_argument('--json', help='사건 목록을 JSON 으로 저장')
    a = ap.parse_args()
    if not os.path.isdir(a.run_dir):
        print(f'폴더 없음: {a.run_dir}', file=sys.stderr)
        sys.exit(2)
    dirs = find_run_dirs(a.run_dir)
    if not dirs:
        print(f'relay.log 있는 판 폴더 없음: {a.run_dir}', file=sys.stderr)
        sys.exit(2)
    all_ev = []
    for d in dirs:
        ev, hits, warns = analyse_run(d, a)
        print_events(d, ev, hits, warns, a)
        all_ev.extend(ev)
    if a.json:
        with open(a.json, 'w') as f:
            json.dump([{k: v for k, v in e.items() if k != 'ctx_lines'} for e in all_ev], f, ensure_ascii=False, indent=1)
    print_table(all_ev)
    hc = [e['d_hit'] for e in all_ev if e['d_hit'] is not None]
    print(f"obstacle_stop: events={len(all_ev)} late={sum('LATE' in e['flags'] for e in all_ev)}"
          f" miss={sum('MISS' in e['flags'] for e in all_ev)} oppause={sum('OPPAUSE' in e['flags'] for e in all_ev)}"
          f" pre={sum('PRE' in e['flags'] for e in all_ev)}"
          f" median_hit_center={f2(statistics.median(hc)) if hc else '-'}")


if __name__ == '__main__':
    main()
