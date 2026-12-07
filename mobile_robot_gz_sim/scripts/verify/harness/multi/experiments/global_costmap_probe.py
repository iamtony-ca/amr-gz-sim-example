#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-08 W2] global costmap probe — path_validator 의 M-6 self footprint 가 pointInPolygon 버그로
"앞쪽 무한 띠" 가 되어 상자 lethal 셀을 '내 발자국 안' 으로 보고 버리는지를 셀 단위로 잰다.

입력 (validator 와 같은 것, 같은 domain 에서):
  * /global_costmap/costmap_raw  (nav2_msgs/Costmap, transient_local+reliable — cpp:306-310)
    현장 nav2_params global_costmap always_send_full_costmap: True 라 full 메시지만 온다.
    validator 는 *_raw_updates 를 구독하지 않으므로 이 probe 도 기본은 무시한다 (--apply-updates 로 켬).
  * TF map->base_link (cpp:605-623 getCurrentPoseFromTF, params global_frame/base_frame)
  * /plan_truncated_short (cpp:332-336, validatePathOptimized 의 gpath)
  * 상자 좌표: <run-dir>/box_req_<ms>_<mid>.json (relay 가 쓰고 box_helper 가 소비, map 좌표)
    없으면 <run-dir>/relay.log 의 "[OPS] rN box_add name=.. at=(x,y) size=.. result=ok" 줄.

--period (기본 0.5 s) 마다, 그리고 on demand (SIGUSR1 또는 <run-dir>/gcm_probe/DUMP_NOW[_<robot>] touch) 에:
  (i)   BUGGY self_poly (cpp:786-806 + cpp:1723-1736 그대로, std::max(1e-12, yj-yi)) 안의 lethal 셀 수
  (ii)  CORRECT self_poly (같은 다각형, 올바른 even-odd) 안의 lethal 셀 수
        — 둘 다 로봇 중심 ±--win m 창 안에서만 센다 (버그 다각형은 무한 띠라 창이 필요). 253 이상(255 제외)·254 따로.
  (iii) 경로 중심선 앞 --path-len m (기본 4 m) 위의 셀: 253 이상·254 개수, 처음 나오는 거리
  (iv)  살아 있는 상자마다 정사각형(크기 size, +--box-pad) 안 셀: 253 이상·254 개수, 그 중 BUGGY/CORRECT self_poly
        안에 든 254 개수, 로봇 중심→상자 표면 거리
  + validatePathOptimized (cpp:658-989) 를 BUGGY/CORRECT 두 번 재현한 결과 (HIT/SAFE_NARROW/SAFE_NO_BROAD,
    M-6 로 버린 셀 수, 빈 narrow 다각형 수)
  한 tick = <run-dir>/gcm_probe/<robot>.jsonl 한 줄 (첫 줄은 type=header: 파라미터·md5).

crop dump (<run-dir>/gcm_probe/<robot>/d<seq>_<HHMMSS.mmm>_<reason>.{npy,pgm,json}, 로봇 중심 --crop m 정사각형):
  reason = box   : 상자 중심이 --box-near m (기본 3.5) 이내 (매 tick)
           diff  : (i) 와 (ii) 의 253/254 개수가 다름 (--diff-interval s 간격으로 제한)
           demand: SIGUSR1 / DUMP_NOW
  npy = uint8 crop (row 0 = 가장 낮은 y, nav2 data 순서), pgm = 위가 +y 인 회색조 (254 검정, 253 진회색, 255 중간 회색).
  색 overlay 는 판 뒤에 오프라인으로: python3 global_costmap_probe.py --render <dump.json>  (→ .ppm)

실행 (로봇마다 하나, 그 로봇의 ROS_DOMAIN_ID 에서; run_ab.sh 의 GCM_PROBE=1 hook 이 이렇게 띄운다):
  source /opt/ros/jazzy/setup.bash; source $MY_WS_DIR/install/setup.bash   (+ overlay 가 있으면 그것도)
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=$AMHS_DIR/assets/dds/cyclonedds_participant.xml
  ROS_DOMAIN_ID=43 setsid nohup python3 global_costmap_probe.py --run-dir <판 폴더> > <판 폴더>/gcm_probe_r1.err 2>&1 &
  (pid 파일 <판 폴더>/gcm_probe_r1.pid 를 두면 stop_multi.sh 가 같이 죽인다. 스스로도 costmap 이 --idle-exit s
   끊기면 끝난다. 처음부터 안 오면 --start-timeout s 뒤 끝난다.)

오프라인 점검 (ROS 없이):  python3 global_costmap_probe.py --selftest
"""
import argparse
import glob
import hashlib
import json
import math
import os
import re
import signal
import sys
import time

import numpy as np

# ---- validator 기본값 (path_validator_node.cpp f0187838 / path_validator.params.yaml 604f8d8e) ----
# 실행 시 replan_monitor share 의 params 파일에서 다시 읽는다 (overlay 가 source 돼 있으면 그쪽 것).
DEFAULT_P = {
    'footprint': [(0.315, 0.315), (0.315, -0.315), (-0.315, -0.315), (-0.315, 0.315)],   # params:65 (시계 방향)
    'self_margin': 0.05,         # params:177 self_footprint_margin_m
    'ignore_self': True,         # params:176 ignore_static_hit_in_self_footprint
    'step': 0.15,                # params:15 footprint_step_m
    'consec': 2,                 # params:12 consecutive_threshold
    'min_lookahead': 0.8,        # params:23
    'max_speed': 0.5,            # params:21
    'lookahead_time': 15.0,      # params:22
    'path_check': 8.0,           # params:35
    'ignore_unknown': True,      # params:25
    'agent_thr': 254,            # params agent_cost_threshold (기본 254)
    'global_frame': 'map',       # params:7
    'base_frame': 'base_link',   # params:8
}
PHASE1_THR = 253          # cpp:664
PHASE2_THR = 254          # cpp:670
BACKTRACK_M = 0.55        # cpp:673
HEAVY_AREA_M2 = 1.0       # cpp:676
PAD_M = 0.01              # cpp:680
BREAK_AFTER_M = 1.0       # cpp:978
NO_INFO = 255


def load_validator_params(path=None):
    """replan_monitor share 의 path_validator.params.yaml → DEFAULT_P 덮어쓰기. (값, 출처, md5) 반환."""
    p = dict(DEFAULT_P)
    src = None
    if path is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('replan_monitor'), 'config', 'path_validator.params.yaml')
        except Exception:  # noqa: BLE001
            path = None
    if path and os.path.isfile(path):
        try:
            import yaml
            raw = open(path, 'rb').read()
            y = yaml.safe_load(raw) or {}
            rp = (y.get('path_validator_node') or {}).get('ros__parameters') or {}
            fp = rp.get('footprint')
            if isinstance(fp, str) and fp.strip().startswith('[['):
                p['footprint'] = [tuple(map(float, v)) for v in json.loads(fp)]
            for k, key in (('self_margin', 'self_footprint_margin_m'), ('ignore_self', 'ignore_static_hit_in_self_footprint'),
                           ('step', 'footprint_step_m'), ('consec', 'consecutive_threshold'),
                           ('min_lookahead', 'min_lookahead_m'), ('max_speed', 'max_speed'),
                           ('lookahead_time', 'lookahead_time_sec'), ('path_check', 'path_check_distance_m'),
                           ('ignore_unknown', 'ignore_unknown'), ('agent_thr', 'agent_cost_threshold'),
                           ('global_frame', 'global_frame'), ('base_frame', 'base_frame')):
                if key in rp:
                    p[k] = rp[key]
            src = {'path': path, 'md5': hashlib.md5(raw).hexdigest()}
        except Exception as e:  # noqa: BLE001
            src = {'path': path, 'error': str(e)}
    p['consec'] = int(p['consec'])
    p['agent_thr'] = int(p['agent_thr'])
    p['max_check'] = min(max(float(p['min_lookahead']), float(p['max_speed']) * float(p['lookahead_time'])),
                         float(p['path_check']))                     # cpp:694-695
    return p, src


# ------------------------------------------------------------------ geometry
def grow(fp, m):
    """cpp:744-765 / 786-806 과 같은 방식: 꼭짓점을 중심→꼭짓점 방향으로 m 만큼 민다."""
    cx = sum(q[0] for q in fp) / len(fp)
    cy = sum(q[1] for q in fp) / len(fp)
    out = []
    for x, y in fp:
        vx, vy = x - cx, y - cy
        n = math.hypot(vx, vy)
        if n < 1e-6:
            n = 1.0
        out.append((x + m * vx / n, y + m * vy / n))
    return out


def place(fp, px, py, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(px + c * x - s * y, py + s * x + c * y) for x, y in fp]


def pip(poly, X, Y, buggy):
    """vectorised even-odd. buggy=True 는 cpp:1723-1736 을 그대로 (분모 std::max(1e-12, yj - yi))."""
    X = np.asarray(X, dtype=float)
    Y = np.asarray(Y, dtype=float)
    inside = np.zeros(np.broadcast(X, Y).shape, dtype=bool)
    n = len(poly)
    j = n - 1
    with np.errstate(over='ignore', invalid='ignore'):
        for i in range(n):
            xi, yi = poly[i]
            xj, yj = poly[j]
            straddle = (yi > Y) != (yj > Y)
            if buggy:
                den = max(1e-12, yj - yi)
            else:
                den = (yj - yi) if yj != yi else 1.0     # straddle 이면 yj != yi 라 1.0 은 안 쓰인다
            xin = (xj - xi) * (Y - yi) / den + xi
            inside ^= straddle & (X < xin)
            j = i
    return inside


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# ------------------------------------------------------------------ costmap wrapper (nav2 Costmap2D 의미 그대로)
class Grid:
    def __init__(self, data2d, res, ox, oy):
        self.d = data2d               # [size_y, size_x] uint8, row = my
        self.res = float(res)
        self.ox = float(ox)
        self.oy = float(oy)
        self.sy, self.sx = data2d.shape

    def world_to_map(self, wx, wy):
        if wx < self.ox or wy < self.oy:
            return None
        mx = int((wx - self.ox) / self.res)
        my = int((wy - self.oy) / self.res)
        if mx < self.sx and my < self.sy:
            return mx, my
        return None

    def enforce(self, wx, wy):
        def one(w, o, n):
            if w < o:
                return 0
            if w >= self.res * n + o:
                return n - 1
            return int((w - o) / self.res)
        return one(wx, self.ox, self.sx), one(wy, self.oy, self.sy)

    def centers(self, i0, i1, j0, j1):
        I, J = np.meshgrid(np.arange(i0, i1 + 1), np.arange(j0, j1 + 1))
        return I, J, self.ox + (I + 0.5) * self.res, self.oy + (J + 0.5) * self.res   # mapToWorld

    def window(self, cx, cy, half):
        i0, j0 = self.enforce(cx - half, cy - half)
        i1, j1 = self.enforce(cx + half, cy + half)
        I, J, WX, WY = self.centers(i0, i1, j0, j1)
        return i0, j0, WX, WY, self.d[j0:j1 + 1, i0:i1 + 1]


def lethal_masks(C, ignore_unknown=True):
    """(>=253, 255 제외) 와 (==254) — validator 의 phase1/phase2 기준."""
    ok = (C != NO_INFO) if ignore_unknown else np.ones(C.shape, bool)
    return ok & (C >= PHASE1_THR), ok & (C >= PHASE2_THR)


def agent_blocked_near(agent, master, mx, my, buf, thr):
    if agent is None:
        return False
    wx = master.ox + (mx + 0.5) * master.res
    wy = master.oy + (my + 0.5) * master.res
    a = agent.world_to_map(wx, wy)
    if a is None:
        return False
    ax, ay = a
    for dx in range(-buf, buf + 1):
        for dy in range(-buf, buf + 1):
            if abs(dx) + abs(dy) > buf:
                continue
            x, y = ax + dx, ay + dy
            if 0 <= x < agent.sx and 0 <= y < agent.sy and agent.d[y, x] >= thr:
                return True
    return False


# ------------------------------------------------------------------ validatePathOptimized 재현 (cpp:658-989)
def replay(g, path, cur, buggy, P, agent=None, max_cells=300):
    """path: [(x, y, yaw)] map 좌표, cur: (x, y, yaw). 결과 dict."""
    r = {'result': None, 'broad_idx': -1, 'broad_xy': None, 'broad_along': None, 'narrow_start': None,
         'skipped': 0, 'skipped_cells': [], 'blocked_total': 0, 'hit_xy': None, 'hit_dist': None,
         'narrow_poses': 0, 'blind_poses': 0, 'poly_cells': 0, 'agent_mark': None}
    if len(path) < 2:
        r['result'] = 'NO_PATH'
        return r
    ign = P['ignore_unknown']
    acc = 0.0
    hit = -1
    for i in range(1, len(path)):                                   # cpp:705-735 (buffer 0.001 m → 중심 셀 1개)
        acc += math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        if acc > P['max_check']:
            break
        m = g.world_to_map(path[i][0], path[i][1])
        if m is None:
            continue
        c = int(g.d[m[1], m[0]])
        if (not ign or c != NO_INFO) and c >= PHASE1_THR:
            hit = i
            r['broad_along'] = round(acc, 3)
            break
    if hit < 0:
        r['result'] = 'SAFE_NO_BROAD'
        return r
    r['broad_idx'] = hit
    r['broad_xy'] = [round(path[hit][0], 3), round(path[hit][1], 3)]
    ns = hit
    back = 0.0
    for i in range(hit, 0, -1):                                     # cpp:746-753
        back += math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        ns = i - 1
        if back >= BACKTRACK_M:
            break
    r['narrow_start'] = ns
    heavy = max(1, int(HEAVY_AREA_M2 / (g.res * g.res)))
    padded = grow(P['footprint'], PAD_M)
    selfp = place(grow(P['footprint'], P['self_margin']), cur[0], cur[1], cur[2]) if P['ignore_self'] else None
    consec = 0
    nacc = 0.0
    for i in range(ns, len(path)):                                  # cpp:815-980
        if i > ns:
            nacc += math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
            if nacc < P['step']:
                continue
            nacc = 0.0
        px, py, pyaw = path[i]
        poly = place(padded, px, py, pyaw)
        xs = [q[0] for q in poly]
        ys = [q[1] for q in poly]
        i0, j0 = g.enforce(min(xs), min(ys))
        i1, j1 = g.enforce(max(xs), max(ys))
        I, J, WX, WY = g.centers(i0, i1, j0, j1)
        inp = pip(poly, WX, WY, buggy)
        r['narrow_poses'] += 1
        r['poly_cells'] += int(inp.sum())
        if not inp.any():
            r['blind_poses'] += 1
        C = g.d[j0:j1 + 1, i0:i1 + 1]
        leth = inp & lethal_masks(C, ign)[1]
        blocked = 0
        best = None
        if leth.any():
            ins = (pip(selfp, WX, WY, buggy) & leth) if selfp is not None else np.zeros_like(leth)
            for (jj, ii) in zip(*np.nonzero(leth)):
                mx, my = int(I[jj, ii]), int(J[jj, ii])
                wx, wy = float(WX[jj, ii]), float(WY[jj, ii])
                if ins[jj, ii] and not agent_blocked_near(agent, g, mx, my, 1, P['agent_thr']):
                    r['skipped'] += 1
                    if len(r['skipped_cells']) < max_cells:
                        r['skipped_cells'].append([round(wx, 3), round(wy, 3)])
                    continue
                blocked += 1
                d2 = (wx - cur[0]) ** 2 + (wy - cur[1]) ** 2
                if best is None or d2 < best[0]:
                    best = (d2, wx, wy, mx, my)
        if blocked > 0:
            r['blocked_total'] += blocked
            consec += P['consec'] if blocked >= heavy else 1
            if consec >= P['consec']:
                r['result'] = 'HIT'
                r['hit_xy'] = [round(best[1], 3), round(best[2], 3)]
                r['hit_dist'] = round(math.sqrt(best[0]), 3)
                if agent is not None:
                    r['agent_mark'] = agent_blocked_near(agent, g, best[3], best[4], 5, P['agent_thr'])
                return r
        else:
            consec = 0
        if i > hit:
            if math.hypot(path[i][0] - path[hit][0], path[i][1] - path[hit][1]) > BREAK_AFTER_M and consec == 0:
                break
    r['result'] = 'SAFE_NARROW'
    return r


# ------------------------------------------------------------------ (i)~(iv) 측정
def self_counts(g, cur, P, half):
    """(i)/(ii): 로봇 중심 ±half 창 안에서 BUGGY/CORRECT self_poly 안 셀 수."""
    selfp = place(grow(P['footprint'], P['self_margin']), cur[0], cur[1], cur[2])
    i0, j0, WX, WY, C = g.window(cur[0], cur[1], half)
    l253, l254 = lethal_masks(C, P['ignore_unknown'])
    out = {}
    polys = {}
    for tag, bug in (('bug', True), ('fix', False)):
        ins = pip(selfp, WX, WY, bug)
        polys[tag] = ins
        out[tag] = {'area_cells': int(ins.sum()), 'n253': int((ins & l253).sum()), 'n254': int((ins & l254).sum())}
        # 버그 띠가 어디까지 뻗었는지: 다각형 안 셀 중 로봇 중심에서 가장 먼 거리
        if ins.any():
            d = np.hypot(WX[ins] - cur[0], WY[ins] - cur[1])
            out[tag]['reach_m'] = round(float(d.max()), 3)
        else:
            out[tag]['reach_m'] = 0.0
    only = polys['bug'] & ~polys['fix'] & l254
    out['bug_only_254_cells'] = [[round(float(x), 3), round(float(y), 3)] for x, y in zip(WX[only], WY[only])][:150]
    out['self_poly'] = [[round(x, 4), round(y, 4)] for x, y in selfp]
    return out


def path_centre(g, path, P, length):
    """(iii): 경로 중심선 앞 length m 위의 셀 (res/2 간격 표본, 같은 셀은 한 번)."""
    seen = set()
    n253 = n254 = 0
    first253 = first254 = None
    first254_xy = None
    acc = 0.0
    step = g.res * 0.5
    ign = P['ignore_unknown']
    for k in range(1, len(path)):
        x0, y0 = path[k - 1][0], path[k - 1][1]
        x1, y1 = path[k][0], path[k][1]
        L = math.hypot(x1 - x0, y1 - y0)
        ns = max(1, int(math.ceil(L / step)))
        for s in range(ns + 1):
            t = s / ns
            along = acc + t * L
            if along > length:
                break
            m = g.world_to_map(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
            if m is None or m in seen:
                continue
            seen.add(m)
            c = int(g.d[m[1], m[0]])
            if ign and c == NO_INFO:
                continue
            if c >= PHASE1_THR:
                n253 += 1
                if first253 is None:
                    first253 = round(along, 3)
            if c >= PHASE2_THR:
                n254 += 1
                if first254 is None:
                    first254 = round(along, 3)
                    first254_xy = [round(g.ox + (m[0] + 0.5) * g.res, 3), round(g.oy + (m[1] + 0.5) * g.res, 3)]
        acc += L
        if acc > length:
            break
    return {'cells': len(seen), 'n253': n253, 'n254': n254, 'first253_m': first253, 'first254_m': first254,
            'first254_xy': first254_xy, 'len_m': round(min(acc, length), 3)}


def box_counts(g, cur, P, boxes, pad):
    """(iv): 상자 정사각형(+pad) 안 셀, 그 중 BUGGY/CORRECT self_poly 안 254."""
    selfp = place(grow(P['footprint'], P['self_margin']), cur[0], cur[1], cur[2])
    out = []
    for name, b in sorted(boxes.items()):
        h = b['size'] / 2.0 + pad
        dx = max(abs(cur[0] - b['x']) - b['size'] / 2.0, 0.0)
        dy = max(abs(cur[1] - b['y']) - b['size'] / 2.0, 0.0)
        row = {'name': name, 'x': b['x'], 'y': b['y'], 'size': b['size'],
               'd_centre': round(math.hypot(cur[0] - b['x'], cur[1] - b['y']), 3),
               'd_surface': round(math.hypot(dx, dy), 3), 'age_s': round(time.time() - b['t'], 2) if b.get('t') else None}
        i0, j0 = g.enforce(b['x'] - h, b['y'] - h)
        i1, j1 = g.enforce(b['x'] + h, b['y'] + h)
        I, J, WX, WY = g.centers(i0, i1, j0, j1)
        C = g.d[j0:j1 + 1, i0:i1 + 1]
        sq = (np.abs(WX - b['x']) <= h) & (np.abs(WY - b['y']) <= h)
        l253, l254 = lethal_masks(C, P['ignore_unknown'])
        row['n253'] = int((sq & l253).sum())
        row['n254'] = int((sq & l254).sum())
        row['n255'] = int((sq & (C == NO_INFO)).sum())
        row['in_bug_self_254'] = int((sq & l254 & pip(selfp, WX, WY, True)).sum())
        row['in_fix_self_254'] = int((sq & l254 & pip(selfp, WX, WY, False)).sum())
        out.append(row)
    return out


# ------------------------------------------------------------------ 상자 추적 (relay 요청 파일 / relay.log)
RELAY_ADD = re.compile(r'box_add name=(\S+) at=\(([-\d.eE]+),\s*([-\d.eE]+)\) size=([\d.eE]+) result=ok')
RELAY_RM = re.compile(r'box_remove name=(\S+) .*result=ok')


class BoxTracker:
    def __init__(self, run_dir, manual=()):
        self.dir = run_dir
        self.boxes = {}
        self.manual = {}
        for k, (x, y, s) in enumerate(manual):
            self.manual[f'manual{k}'] = {'x': x, 'y': y, 'size': s, 't': None, 'src': 'cli'}
        self.seen = set()
        self.req_mode = False
        self.log_off = 0
        self.log_buf = ''
        self.events = []          # 최근 add/remove (jsonl 에 실린다)

    def _apply(self, op, name, x, y, size, src):
        if op == 'add' and x is not None and y is not None:
            self.boxes[name] = {'x': float(x), 'y': float(y), 'size': float(size or 0.7), 't': time.time(), 'src': src}
            self.events.append({'op': 'add', 'name': name, 'x': float(x), 'y': float(y), 'size': float(size or 0.7), 'src': src})
        elif op == 'remove':
            if self.boxes.pop(name, None) is not None:
                self.events.append({'op': 'remove', 'name': name, 'src': src})

    def poll(self):
        self.events = []
        files = glob.glob(os.path.join(self.dir, 'box_req_*.json'))
        new = []
        for f in files:
            if f in self.seen:
                continue
            m = re.search(r'box_req_(\d+)_', os.path.basename(f))
            new.append((int(m.group(1)) if m else 0, f))
        for _, f in sorted(new):
            try:
                r = json.load(open(f))
            except (OSError, ValueError):
                continue                       # 쓰는 중일 수 있다 — 다음 poll 에 다시
            self.seen.add(f)
            self.req_mode = True
            self._apply(r.get('op'), r.get('name'), r.get('x'), r.get('y'), r.get('size'), os.path.basename(f))
        if not self.req_mode:                  # box_req 가 한 번도 없으면 relay.log 로 (이중 적용 방지)
            fn = os.path.join(self.dir, 'relay.log')
            try:
                with open(fn, 'r', errors='replace') as fh:
                    fh.seek(self.log_off)
                    chunk = fh.read()
                    self.log_off = fh.tell()
            except OSError:
                chunk = ''
            if chunk:
                buf = self.log_buf + chunk
                lines = buf.split('\n')
                self.log_buf = lines.pop()
                for ln in lines:
                    m = RELAY_ADD.search(ln)
                    if m:
                        self._apply('add', m.group(1), m.group(2), m.group(3), m.group(4), 'relay.log')
                        continue
                    m = RELAY_RM.search(ln)
                    if m:
                        self._apply('remove', m.group(1), None, None, None, 'relay.log')
        out = dict(self.manual)
        out.update(self.boxes)
        return out


# ------------------------------------------------------------------ dump / render
def crop(g, cx, cy, half):
    i0, j0 = g.enforce(cx - half, cy - half)
    i1, j1 = g.enforce(cx + half, cy + half)
    return g.d[j0:j1 + 1, i0:i1 + 1].copy(), i0, j0


def grey(c):
    img = np.full(c.shape, 255, np.uint8)
    nz = (c > 0) & (c < 253)
    img[nz] = (230 - (c[nz].astype(np.int32) * 130) // 252).astype(np.uint8)
    img[c == 253] = 70
    img[c == 254] = 0
    img[c == 255] = 160
    return img[::-1]                         # 그림 row 0 = 위 = 가장 큰 y


def write_pgm(fn, img):
    with open(fn, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.tobytes())


def render(meta_path, scale=3):
    """dump json + npy → 색 overlay .ppm (판 뒤 오프라인).
    빨강 tint = BUGGY self 영역, 초록 테두리 = 실제 발자국, 파랑 = 경로, 자홍 = M-6 로 버린 셀(BUGGY),
    노랑 = BUGGY HIT 셀, 청록 = CORRECT HIT 셀, 주황 테두리 = 상자 정사각형."""
    meta = json.load(open(meta_path))
    c = np.load(meta_path[:-5] + '.npy')
    res = meta['costmap']['res']
    x0, y0 = meta['crop']['origin']
    fp = [tuple(v) for v in meta['params']['footprint']]
    cur = (meta['pose']['x'], meta['pose']['y'], math.radians(meta['pose']['yaw_deg']))
    h, w = c.shape
    base = grey(c)[::-1]
    rgb = np.stack([base] * 3, axis=-1).astype(np.int32)
    I, J = np.meshgrid(np.arange(w), np.arange(h))
    WX = x0 + (I + 0.5) * res
    WY = y0 + (J + 0.5) * res
    selfp = place(grow(fp, meta['params']['self_margin']), *cur)
    bs = pip(selfp, WX, WY, True)
    rgb[bs] = (rgb[bs] * np.array([1.0, 0.55, 0.55])).astype(np.int32)
    tf = pip(place(fp, *cur), WX, WY, False)
    edge = tf & ~(np.roll(tf, 1, 0) & np.roll(tf, -1, 0) & np.roll(tf, 1, 1) & np.roll(tf, -1, 1))
    rgb[edge] = (0, 170, 0)
    for b in meta.get('boxes', []):
        hh = b['size'] / 2.0
        sq = (np.abs(WX - b['x']) <= hh) & (np.abs(WY - b['y']) <= hh)
        e = sq & ~(np.roll(sq, 1, 0) & np.roll(sq, -1, 0) & np.roll(sq, 1, 1) & np.roll(sq, -1, 1))
        rgb[e] = (255, 140, 0)

    def put(x, y, col):
        i = int((x - x0) / res)
        j = int((y - y0) / res)
        if 0 <= i < w and 0 <= j < h:
            rgb[j, i] = col
    for x, y, _ in meta['path']['poses_in_crop_xy_yawdeg']:
        put(x, y, (40, 80, 255))
    for x, y in meta['replay_bug'].get('skipped_cells', []):
        put(x, y, (255, 0, 255))
    if meta['replay_bug'].get('hit_xy'):
        put(*meta['replay_bug']['hit_xy'], (255, 220, 0))
    if meta['replay_fix'].get('hit_xy'):
        put(*meta['replay_fix']['hit_xy'], (0, 220, 220))
    img = np.clip(rgb, 0, 255).astype(np.uint8)[::-1]
    img = np.repeat(np.repeat(img, scale, axis=0), scale, axis=1)
    out = meta_path[:-5] + '.ppm'
    with open(out, 'wb') as f:
        f.write(b'P6\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.tobytes())
    return out


def write_dump(out, seq, now, name, domain, cur, tf_stamp, g, g_stamp, g_rx, path, path_stamp, path_rx,
               sc, pc, bx, bug, fix, reason, boxes, P, agent_present, crop_m):
    """crop dump: <out>/d<seq>_<HHMMSS.mmm>_<reason>.{npy,pgm,json}. stem 을 돌려준다."""
    ts = time.strftime('%H%M%S', time.localtime(now)) + ('%.3f' % (now % 1))[1:]
    stem = f'd{seq:05d}_{ts}_{reason}'
    base = os.path.join(out, stem)
    # 상자가 가까우면 crop 중심을 로봇과 가장 가까운 상자의 중간으로 (6 m crop 에 둘 다 들어오게)
    ccx, ccy = cur[0], cur[1]
    if bx:
        nb = min(bx, key=lambda b: b['d_centre'])
        if 'box' in reason:
            ccx, ccy = (cur[0] + nb['x']) / 2.0, (cur[1] + nb['y']) / 2.0
    c, i0, j0 = crop(g, ccx, ccy, crop_m / 2.0)
    np.save(base + '.npy', c)
    write_pgm(base + '.pgm', grey(c))
    x0, y0 = g.ox + i0 * g.res, g.oy + j0 * g.res
    near_path = [[round(x, 3), round(y, 3), round(math.degrees(yw), 4)] for x, y, yw in path
                 if x0 <= x <= x0 + c.shape[1] * g.res and y0 <= y <= y0 + c.shape[0] * g.res]
    meta = {'t_wall': round(now, 3), 'time': time.strftime('%H:%M:%S', time.localtime(now)) + ('%.3f' % (now % 1))[1:],
            'reason': reason, 'robot': name, 'domain': domain,
            'pose': {'x': cur[0], 'y': cur[1], 'yaw_deg': math.degrees(cur[2])}, 'tf_stamp': tf_stamp,
            'costmap': {'stamp': g_stamp, 'rx_age_s': round(now - g_rx, 3) if g_rx else None, 'res': g.res,
                        'origin': [g.ox, g.oy], 'size': [g.sx, g.sy]},
            'crop': {'origin': [x0, y0], 'centre': [round(ccx, 3), round(ccy, 3)], 'i0': i0, 'j0': j0,
                     'shape_rows_cols': list(c.shape),
                     'note': 'row 0 = lowest y (nav2 order); .pgm is flipped so up = +y'},
            'path': {'n': len(path), 'stamp': path_stamp,
                     'rx_age_s': round(now - path_rx, 3) if path_rx else None,
                     'poses_in_crop_xy_yawdeg': near_path},
            'self': sc, 'path_centre': pc, 'box_counts': bx,
            'boxes': [dict(name=k, **{kk: v[kk] for kk in ('x', 'y', 'size')}) for k, v in boxes.items()],
            'replay_bug': bug, 'replay_fix': fix, 'agent_mask': agent_present,
            'params': {'footprint': P['footprint'], 'self_margin': P['self_margin'], 'pad': PAD_M,
                       'step': P['step'], 'consec': P['consec'], 'max_check': P['max_check']}}
    with open(base + '.json', 'w') as f:
        json.dump(meta, f)
    return stem


def robot_info(run_dir, domain):
    """robots.env: mid name prefix domain x y yaw common winros."""
    try:
        for ln in open(os.path.join(run_dir, 'robots.env')):
            p = ln.split()
            if len(p) >= 4 and p[3] == str(domain):
                return p[1]
    except OSError:
        pass
    return f'dom{domain}'


def evaluate(g, cur, path, P, boxes, agent, a):
    """한 tick 의 측정 전부 (ROS 없이도 부를 수 있게 분리 — selftest 가 쓴다)."""
    sc = self_counts(g, cur, P, a.win)
    pc = path_centre(g, path, P, a.path_len)
    bx = box_counts(g, cur, P, boxes, a.box_pad)
    bug = replay(g, path, cur, True, P, agent)
    fix = replay(g, path, cur, False, P, agent)
    diff = (sc['bug']['n253'] != sc['fix']['n253']) or (sc['bug']['n254'] != sc['fix']['n254'])
    near = [b['name'] for b in bx if b['d_centre'] <= a.box_near]
    return sc, pc, bx, bug, fix, diff, near


# ------------------------------------------------------------------ ROS node
def run_ros(a):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from rclpy.time import Time
    from rclpy.clock import Clock, ClockType
    from nav2_msgs.msg import Costmap
    from nav_msgs.msg import Path
    import tf2_ros

    P, psrc = load_validator_params(a.params)
    if a.footprint:
        P['footprint'] = [tuple(map(float, v)) for v in json.loads(a.footprint)]
    if a.self_margin is not None:
        P['self_margin'] = a.self_margin
    gframe = a.global_frame or P['global_frame']
    bframe = a.base_frame or P['base_frame']

    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    name = a.robot or robot_info(a.run_dir, domain)
    root = os.path.join(a.run_dir, 'gcm_probe')
    out = os.path.join(root, name)
    os.makedirs(out, exist_ok=True)
    manual = [tuple(map(float, s.split(','))) for s in (a.box or [])]
    boxes_t = BoxTracker(a.run_dir, manual)
    demand = {'sig': False}
    signal.signal(signal.SIGUSR1, lambda *_: demand.__setitem__('sig', True))
    trig_files = [os.path.join(root, 'DUMP_NOW'), os.path.join(root, f'DUMP_NOW_{name}')]

    def mtime(f):
        try:
            return os.stat(f).st_mtime
        except OSError:
            return None

    class Probe(Node):
        def __init__(self):
            super().__init__(f'global_costmap_probe_{name}',
                             parameter_overrides=[Parameter('use_sim_time', value=a.use_sim_time)])
            self.g = None
            self.g_stamp = None
            self.g_rx = None
            self.n_cm = 0
            self.agent = None
            self.path = []
            self.path_stamp = None
            self.path_rx = None
            self.seq = 0
            self.last_diff_dump = 0.0
            self.t0 = time.time()
            self.trig_m = {f: mtime(f) for f in trig_files}
            self.idx = open(os.path.join(root, f'{name}.jsonl'), 'a', buffering=1)
            me = os.path.abspath(__file__)
            self.idx.write(json.dumps({
                'type': 'header', 't': round(time.time(), 3), 'robot': name, 'domain': domain,
                'probe_md5': hashlib.md5(open(me, 'rb').read()).hexdigest(),
                'params_src': psrc, 'params': {k: v for k, v in P.items()},
                'frames': [gframe, bframe], 'topics': [a.costmap_topic, a.path_topic, a.agent_topic],
                'args': vars(a)}) + '\n')
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Costmap, a.costmap_topic, self.on_cm, latched)
            if a.apply_updates:
                from nav2_msgs.msg import CostmapUpdate
                self.create_subscription(CostmapUpdate, a.costmap_topic + '_updates', self.on_upd,
                                         QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            if a.agent_topic:
                self.create_subscription(Costmap, a.agent_topic, self.on_agent, latched)
            # best effort 는 reliable/best-effort publisher 둘 다와 맞는다
            self.create_subscription(Path, a.path_topic, self.on_path,
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.tfb = tf2_ros.Buffer()
            self.tfl = tf2_ros.TransformListener(self.tfb, self)
            # [주의] use_sim_time 이면 ROS timer 는 /clock 이 와야 돈다 — /clock 이 늦거나 없으면 start-timeout 도
            # 안 돈다. 측정 주기는 wall(steady) clock 으로 돌린다 (TF 는 latest 조회라 시간 영향 없음).
            self.create_timer(a.period, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().info(f'out={root}/{name}.jsonl costmap={a.costmap_topic} path={a.path_topic} '
                                   f'tf={gframe}->{bframe} domain={domain} footprint={P["footprint"]} margin={P["self_margin"]}')

        @staticmethod
        def _grid(m):
            md = m.metadata
            d = np.frombuffer(bytes(m.data), dtype=np.uint8)
            if d.size != md.size_x * md.size_y:
                return None
            return Grid(d.reshape(md.size_y, md.size_x).copy(), md.resolution,
                        md.origin.position.x, md.origin.position.y)

        def on_cm(self, m):
            g = self._grid(m)
            if g is None:
                return
            self.g = g
            self.n_cm += 1
            self.g_stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.g_rx = time.time()

        def on_upd(self, u):
            g = self.g
            if g is None:
                return
            d = np.frombuffer(bytes(u.data), dtype=np.uint8)
            if d.size != u.size_x * u.size_y:
                return
            g.d[u.y:u.y + u.size_y, u.x:u.x + u.size_x] = d.reshape(u.size_y, u.size_x)
            self.g_stamp = u.header.stamp.sec + u.header.stamp.nanosec * 1e-9
            self.g_rx = time.time()

        def on_agent(self, m):
            self.agent = self._grid(m)

        def on_path(self, m):
            self.path = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in m.poses]
            self.path_stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.path_rx = time.time()

        def _demand(self):
            hit = demand['sig']
            demand['sig'] = False
            for f in trig_files:
                mt = mtime(f)
                if mt is not None and mt != self.trig_m.get(f):
                    hit = True
                self.trig_m[f] = mt
            return hit

        def tick(self):
            now = time.time()
            boxes = boxes_t.poll()
            for ev in boxes_t.events:
                self.idx.write(json.dumps({'type': 'box', 't': round(now, 3), **ev}) + '\n')
            if self.g is None:
                if a.start_timeout > 0 and now - self.t0 > a.start_timeout:
                    self.get_logger().info('no costmap since start (%.0f s), exiting' % (now - self.t0))
                    raise SystemExit(0)
                return
            if a.idle_exit > 0 and now - self.g_rx > a.idle_exit:
                self.get_logger().info('no costmap for %.0f s, exiting' % (now - self.g_rx))
                raise SystemExit(0)
            try:
                tf = self.tfb.lookup_transform(gframe, bframe, Time())
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'TF {gframe}->{bframe}: {e}', throttle_duration_sec=5.0)
                return
            t = tf.transform
            cur = (t.translation.x, t.translation.y, yaw_of(t.rotation))
            tf_stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            g = self.g
            path = list(self.path)
            sc, pc, bx, bug, fix, diff, near = evaluate(g, cur, path, P, boxes, self.agent, a)
            dem = self._demand()
            reasons = []
            if near:
                reasons.append('box')
            if diff and now - self.last_diff_dump >= a.diff_interval:
                reasons.append('diff')
            if dem:
                reasons.append('demand')
            row = {'type': 'tick', 't': round(now, 3), 'tf_stamp': round(tf_stamp, 3),
                   'cm_stamp': round(self.g_stamp or 0, 3), 'cm_age': round(now - self.g_rx, 3), 'n_cm': self.n_cm,
                   'path_age': round(now - self.path_rx, 3) if self.path_rx else None,
                   'x': round(cur[0], 3), 'y': round(cur[1], 3), 'yaw_deg': round(math.degrees(cur[2]), 4),
                   'path_n': len(path),
                   'path_yaw0_deg': round(math.degrees(path[0][2]), 4) if path else None,
                   'self_bug': sc['bug'], 'self_fix': sc['fix'], 'self_diff': diff,
                   'path_centre': pc, 'boxes': bx,
                   'bug': bug['result'], 'bug_skip': bug['skipped'], 'bug_blind': bug['blind_poses'],
                   'bug_hit': bug['hit_xy'], 'bug_hit_dist': bug['hit_dist'],
                   'fix': fix['result'], 'fix_skip': fix['skipped'], 'fix_blind': fix['blind_poses'],
                   'fix_hit': fix['hit_xy'], 'fix_hit_dist': fix['hit_dist'],
                   'broad_xy': bug['broad_xy'], 'broad_along': bug['broad_along'],
                   'dump': None}
            if reasons and self.seq < a.max_dumps:
                row['dump'] = self.dump(now, cur, tf_stamp, g, path, sc, pc, bx, bug, fix, '+'.join(reasons), boxes)
                if 'diff' in reasons:
                    self.last_diff_dump = now
            self.idx.write(json.dumps(row) + '\n')

        def dump(self, now, cur, tf_stamp, g, path, sc, pc, bx, bug, fix, reason, boxes):
            self.seq += 1
            return write_dump(out, self.seq, now, name, domain, cur, tf_stamp, g, self.g_stamp, self.g_rx,
                              path, self.path_stamp, self.path_rx, sc, pc, bx, bug, fix, reason, boxes, P,
                              self.agent is not None, a.crop)

    rclpy.init()
    node = Probe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    return 0


# ------------------------------------------------------------------ 오프라인 자체 시험
def selftest():
    """합성 지도: H1 차선 y=3.6 동쪽 진행, 0.4 m 상자 앞면 x=-12.0, 로봇 -14.88 (op_w2_04 12:21:03.6 재현 꼴).
    yaw ±0.3° / ±0.5°, 해상도 0.03·0.05 에서 BUGGY 는 상자를 놓치거나 self 띠로 버리고 CORRECT 는 HIT 해야 한다."""
    import tempfile
    P, _ = load_validator_params(path='/nonexistent')
    ok = True
    for res in (0.05, 0.03):
        ox, oy = -20.0, 0.0
        d = np.zeros((int(7.5 / res), int(21.0 / res)), np.uint8)
        g = Grid(d, res, ox, oy)
        bx, by, bs = -11.8, 3.6, 0.4
        I, J, WX, WY = g.centers(0, g.sx - 1, 0, g.sy - 1)
        box = (np.abs(WX - bx) <= bs / 2) & (np.abs(WY - by) <= bs / 2)
        d[box] = 254
        # inscribed 반경 0.335 까지 253 (nav2 inflation 의 inscribed 꼴 흉내)
        from math import ceil
        r = int(ceil(0.335 / res))
        lj, li = np.nonzero(box)
        mark = np.zeros_like(box)
        for dj in range(-r, r + 1):
            for di in range(-r, r + 1):
                if math.hypot(di, dj) * res <= 0.335:
                    mark[np.clip(lj + dj, 0, g.sy - 1), np.clip(li + di, 0, g.sx - 1)] = True
        d[mark & (d < 253)] = 253

        class A:
            win = 3.0
            path_len = 4.0
            box_pad = 0.05
            box_near = 3.5
        boxes = {'b': {'x': bx, 'y': by, 'size': bs, 't': time.time()}}
        for pyaw in (0.0, -1e-9):
            path = [(-14.88 + 0.03 * k, 3.6, pyaw) for k in range(150)]
            for ryaw in (0.3, -0.3, 0.5, -0.5):
                cur = (-14.88, 3.62, math.radians(ryaw))
                sc, pc, bxc, bug, fix, diff, near = evaluate(g, cur, path, P, boxes, None, A)
                b0 = bxc[0]
                print(f'res={res:.2f} path_yaw={pyaw:+.0e} robot_yaw={ryaw:+.1f}  '
                      f'self bug/fix 254={sc["bug"]["n254"]}/{sc["fix"]["n254"]} reach={sc["bug"]["reach_m"]}/{sc["fix"]["reach_m"]}  '
                      f'box n254={b0["n254"]} in_bug_self={b0["in_bug_self_254"]} in_fix_self={b0["in_fix_self_254"]} '
                      f'd_surf={b0["d_surface"]}  path254@{pc["first254_m"]}  '
                      f'replay bug={bug["result"]}(skip {bug["skipped"]}, blind {bug["blind_poses"]}/{bug["narrow_poses"]}) '
                      f'fix={fix["result"]} hit={fix["hit_xy"]} diff={diff} near={near}')
                ok &= fix['result'] == 'HIT' and sc['fix']['n254'] == 0 and b0['in_fix_self_254'] == 0
                ok &= sc['fix']['reach_m'] < 0.6
                if ryaw < 0:                       # 음의 yaw: 뒤쪽 모서리 분모가 1e-12 → 앞쪽 무한 띠
                    ok &= sc['bug']['reach_m'] > 2.5 and b0['in_bug_self_254'] > 0 and diff
                    ok &= bug['result'] != 'HIT'
        with tempfile.TemporaryDirectory() as td:     # dump → render 왕복
            cur = (-14.88, 3.62, math.radians(-0.3))
            path = [(-14.88 + 0.03 * k, 3.6, 0.0) for k in range(150)]
            sc, pc, bxc, bug, fix, diff, near = evaluate(g, cur, path, P, boxes, None, A)
            stem = write_dump(td, 1, time.time(), 'st', '0', cur, 0.0, g, 0.0, time.time(), path, 0.0, time.time(),
                              sc, pc, bxc, bug, fix, 'box+diff', boxes, P, False, 6.0)
            c = np.load(os.path.join(td, stem + '.npy'))
            ppm = render(os.path.join(td, stem + '.json'))
            sz = os.path.getsize(ppm)
            print(f'dump {stem}: crop {c.shape} pgm {os.path.getsize(os.path.join(td, stem + ".pgm"))} B, ppm {sz} B')
            ok &= abs(c.shape[0] * res - 6.0) <= 2 * res and sz > 0
    # BoxTracker: box_req 순서·remove·relay.log 대체 경로
    with tempfile.TemporaryDirectory() as td:
        json.dump({'op': 'add', 'name': 'A', 'x': 1.0, 'y': 2.0, 'size': 0.4}, open(os.path.join(td, 'box_req_100_1.json'), 'w'))
        json.dump({'op': 'add', 'name': 'B', 'x': 3.0, 'y': 4.0, 'size': 0.6}, open(os.path.join(td, 'box_req_200_1.json'), 'w'))
        json.dump({'op': 'remove', 'name': 'A', 'x': None, 'y': None, 'size': 0.7}, open(os.path.join(td, 'box_req_300_1.json'), 'w'))
        bt = BoxTracker(td)
        b = bt.poll()
        ok &= sorted(b) == ['B'] and b['B']['size'] == 0.6
        print('box_req tracker:', sorted(b), [e['op'] + ':' + e['name'] for e in bt.events])
    with tempfile.TemporaryDirectory() as td:
        with open(os.path.join(td, 'relay.log'), 'w') as f:
            f.write('[12:21:00] [OPS] r1 box_add name=l_X at=(-11.8,3.6) size=0.4 result=ok\n')
            f.write('[12:21:14] [OPS] r1 box_remove name=l_X at=(None,None) size=0.7 result=ok\n')
            f.write('[12:21:23] [OPS] r1 box_add name=l_Y at=(-6.9,3.27) size=0.3 result=ok\n')
        bt = BoxTracker(td)
        b = bt.poll()
        ok &= sorted(b) == ['l_Y'] and abs(b['l_Y']['y'] - 3.27) < 1e-9
        print('relay.log tracker:', sorted(b))
    print('selftest', 'OK' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run-dir', help='판 폴더; 출력은 <run-dir>/gcm_probe/<robot>.jsonl 와 <run-dir>/gcm_probe/<robot>/')
    ap.add_argument('--robot', help='출력 이름 (기본: robots.env 에서 ROS_DOMAIN_ID 로 찾음)')
    ap.add_argument('--costmap-topic', default='/global_costmap/costmap_raw')
    ap.add_argument('--apply-updates', action='store_true',
                    help='<costmap-topic>_updates 도 적용 (validator 는 안 함 — 기본 꺼짐)')
    ap.add_argument('--agent-topic', default='/global_costmap/agent_layer/raw_costmap_raw',
                    help="validator 의 agent mask (params:45); '' 이면 안 봄")
    ap.add_argument('--path-topic', default='/plan_truncated_short')
    ap.add_argument('--global-frame', default=None, help='기본: params global_frame (map)')
    ap.add_argument('--base-frame', default=None, help='기본: params base_frame (base_link)')
    ap.add_argument('--params', default=None, help='path_validator.params.yaml (기본: replan_monitor share)')
    ap.add_argument('--footprint', default=None, help="덮어쓰기, 예: '[[0.315,0.315],[0.315,-0.315],[-0.315,-0.315],[-0.315,0.315]]'")
    ap.add_argument('--self-margin', type=float, default=None)
    ap.add_argument('--period', type=float, default=0.5, help='측정 주기 s')
    ap.add_argument('--win', type=float, default=3.0, help='(i)/(ii) self_poly 셀을 세는 창 반폭 m')
    ap.add_argument('--path-len', type=float, default=4.0, help='(iii) 경로 중심선 길이 m')
    ap.add_argument('--box', action='append', help='수동 상자 x,y,size (map 좌표, 여러 번)')
    ap.add_argument('--box-pad', type=float, default=0.05, help='(iv) 상자 정사각형 여유 m')
    ap.add_argument('--box-near', type=float, default=3.5, help='상자 중심이 이 거리 안이면 매 tick dump')
    ap.add_argument('--crop', type=float, default=6.0, help='crop 한 변 m')
    ap.add_argument('--diff-interval', type=float, default=2.0, help='diff dump 사이 최소 s')
    ap.add_argument('--max-dumps', type=int, default=1500)
    ap.add_argument('--start-timeout', type=float, default=900.0, help='costmap 이 한 번도 안 오면 N s 뒤 종료 (0 = 안 함)')
    ap.add_argument('--idle-exit', type=float, default=60.0, help='costmap 이 N s 끊기면 종료 (0 = 안 함)')
    ap.add_argument('--use-sim-time', type=lambda s: s.lower() in ('1', 'true', 'yes'), default=True)
    ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--render', metavar='DUMP_JSON', nargs='+', help='dump json → 색 overlay .ppm (오프라인)')
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if a.render:
        for fn in a.render:
            print(render(fn))
        return 0
    if not a.run_dir:
        ap.error('--run-dir is required')
    return run_ros(a)


if __name__ == '__main__':
    sys.exit(main())
