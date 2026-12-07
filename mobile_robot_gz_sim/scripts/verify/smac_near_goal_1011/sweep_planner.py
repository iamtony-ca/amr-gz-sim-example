#!/usr/bin/env python3
"""ComputePathToPose sweep: 가까운 goal (0.3~3 m) 에서 planner 가 실패하는 경우를 찾는다.

sweep_harness.launch.py 가 띄운 planner_server (또는 static_nav/static_planner_server) 에
use_start=true 로 1 goal 씩 보낸다. 각 계획마다 "기하학적으로 가능한가" 를 따로 판정한다:
  - Dubins (전진만, 반경 = minimum_turning_radius) 6 word 각각을 costmap 위에서 footprint 충돌 검사
  - Reeds-Shepp (후진 허용) 48 word 각각을 같은 방법으로 검사
  충돌 검사는 smac GridCollisionChecker::inCollision 을 옮긴 것 (center cost >= 253 이면 충돌,
  아니면 footprint 외곽선 cell 중 254 가 있으면 충돌, 반 cell 오프셋 포함).
  => "Dubins 로 충돌 없이 갈 수 있는데 planner 가 실패" = FAIL_DUBINS_FEASIBLE (찾으려는 경우)

출력: <out>.jsonl (1 계획 1 줄), <out>.csv, <out>_summary.json, 화면 요약.

예)
  python3 sweep_planner.py --out runs/test --auto-starts 2 --areas open,corridor \
      --dists 0.3:3.0:0.3 --bearings 0:345:45 --goal-yaws 0:345:45 --max-plans 60
  python3 sweep_planner.py --out runs/one --starts "-15.5,0.0,0" --dists 1.5 --bearings 90 --goal-yaws 180
  python3 sweep_planner.py --dry-run ...   # planner 없이 판정만
"""
import argparse
import csv
import hashlib
import json
import math
import os
import random
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import curves  # noqa: E402

LETHAL = 254
INSCRIBED = 253
UNKNOWN = 255
ERR_NAMES = {0: 'NONE', 200: 'UNKNOWN', 201: 'INVALID_PLANNER', 202: 'TF_ERROR',
             203: 'START_OUTSIDE_MAP', 204: 'GOAL_OUTSIDE_MAP', 205: 'START_OCCUPIED',
             206: 'GOAL_OCCUPIED', 207: 'TIMEOUT', 208: 'NO_VALID_PATH'}
SERVERS = {
    'dynamic': ('/compute_path_to_pose', 'GridBased', '/global_costmap/costmap_raw'),
    'static': ('/static_nav/compute_path_to_pose', 'StaticGridBased',
               '/static_nav/global_costmap/costmap_raw'),
}


# ======================================================================= costmap
class Grid:
    def __init__(self, data, w, h, res, ox, oy, footprint, allow_unknown=True):
        self.c = np.asarray(data, dtype=np.uint8).reshape(h, w)
        self.w, self.h, self.res, self.ox, self.oy = w, h, res, ox, oy
        self.fp = np.asarray(footprint, dtype=float)       # (K,2) padded polygon
        self.allow_unknown = allow_unknown
        # 외곽선 표본: 각 edge 를 res/3 간격으로 (Bresenham 근사, 꼭짓점 포함)
        pts = []
        K = len(self.fp)
        for i in range(K):
            a, b = self.fp[i], self.fp[(i + 1) % K]
            n = int(math.ceil(np.linalg.norm(b - a) / (res / 3.0))) + 1
            for t in np.linspace(0.0, 1.0, n):
                pts.append(a + (b - a) * t)
        self.outline = np.array(pts)                        # (M,2)
        lethal = self.c == LETHAL
        try:
            from scipy.ndimage import distance_transform_edt, label
            self.clear_m = distance_transform_edt(~lethal) * res
            # inscribed(253) 이상까지의 거리 = footprint 중심이 갈 수 없는 칸까지의 여유
            self.clear_insc_m = distance_transform_edt(~(self.c >= INSCRIBED) | (self.c == UNKNOWN)) * res
            # 2D 연결 영역 (중심 cost < 253). 닫힌 블록 안의 free cell 을 걸러내기 위함
            self.comp, _n = label((self.c < INSCRIBED) | (self.c == UNKNOWN))
            sizes = np.bincount(self.comp.ravel())
            sizes[0] = 0
            self.main_comp = int(sizes.argmax())
        except Exception:  # scipy 없으면 clearance 생략
            self.clear_m = None
            self.clear_insc_m = None
            self.comp = None
            self.main_comp = 0

    def cost_at_world(self, x, y):
        mx = int(math.floor((x - self.ox) / self.res))
        my = int(math.floor((y - self.oy) / self.res))
        if 0 <= mx < self.w and 0 <= my < self.h:
            return int(self.c[my, mx])
        return -1

    def clearance(self, x, y):
        if self.clear_m is None:
            return float('nan')
        mx = int(math.floor((x - self.ox) / self.res))
        my = int(math.floor((y - self.oy) / self.res))
        if 0 <= mx < self.w and 0 <= my < self.h:
            return float(self.clear_m[my, mx])
        return 0.0

    def clearance_insc(self, x, y):
        if self.clear_insc_m is None:
            return float('nan')
        mx = int(math.floor((x - self.ox) / self.res))
        my = int(math.floor((y - self.oy) / self.res))
        if 0 <= mx < self.w and 0 <= my < self.h:
            return float(self.clear_insc_m[my, mx])
        return 0.0

    def comp_at(self, x, y):
        if self.comp is None:
            return -1
        mx = int(math.floor((x - self.ox) / self.res))
        my = int(math.floor((y - self.oy) / self.res))
        if 0 <= mx < self.w and 0 <= my < self.h:
            return int(self.comp[my, mx])
        return 0

    def in_collision(self, poses):
        """poses (N,3) world. smac GridCollisionChecker::inCollision (footprint 모드) 를 옮김.
        반환: (N,) bool"""
        poses = np.atleast_2d(poses)
        mxf = (poses[:, 0] - self.ox) / self.res
        myf = (poses[:, 1] - self.oy) / self.res
        col = np.zeros(len(poses), bool)
        # 지도 밖
        out = (mxf < 0) | (myf < 0) | (mxf >= self.w) | (myf >= self.h)
        col |= out
        # center cost: cell = (unsigned)(x + 0.5)
        cx = np.clip((mxf + 0.5).astype(int), 0, self.w - 1)
        cy = np.clip((myf + 0.5).astype(int), 0, self.h - 1)
        cc = self.c[cy, cx]
        if self.allow_unknown:
            center_bad = (cc == INSCRIBED) | (cc == LETHAL)
        else:
            center_bad = cc >= INSCRIBED
        col |= center_bad
        # footprint 외곽선: smac 은 mapToWorld(mx,my) = origin + (m + 0.5) * res 위치에 둔다
        wx = self.ox + (mxf + 0.5) * self.res
        wy = self.oy + (myf + 0.5) * self.res
        th = poses[:, 2]
        c, s = np.cos(th), np.sin(th)
        ox_, oy_ = self.outline[:, 0], self.outline[:, 1]
        px = wx[:, None] + c[:, None] * ox_[None, :] - s[:, None] * oy_[None, :]
        py = wy[:, None] + s[:, None] * ox_[None, :] + c[:, None] * oy_[None, :]
        gx = np.floor((px - self.ox) / self.res).astype(int)
        gy = np.floor((py - self.oy) / self.res).astype(int)
        outside = (gx < 0) | (gy < 0) | (gx >= self.w) | (gy >= self.h)
        gxc = np.clip(gx, 0, self.w - 1)
        gyc = np.clip(gy, 0, self.h - 1)
        v = self.c[gyc, gxc].astype(int)
        v[outside] = LETHAL
        if self.allow_unknown:
            v[v == UNKNOWN] = 0
        col |= (v >= LETHAL).any(axis=1)
        return col

    def max_cost_along(self, poses):
        poses = np.atleast_2d(poses)
        mx = np.floor((poses[:, 0] - self.ox) / self.res).astype(int)
        my = np.floor((poses[:, 1] - self.oy) / self.res).astype(int)
        ok = (mx >= 0) & (my >= 0) & (mx < self.w) & (my < self.h)
        if not ok.any():
            return -1
        return int(self.c[my[ok], mx[ok]].max())


def padded_footprint(fp, pad):
    out = []
    for x, y in fp:
        out.append((x + math.copysign(pad, x) if x != 0 else x, y + math.copysign(pad, y) if y != 0 else y))
    return out


# ======================================================================= feasibility
def feasibility(grid, s, g, radius, step, kind, max_check=None):
    """kind in dubins|rs. 반환 dict: shortest_len, shortest_word, shortest_free, any_free,
    free_len, free_word, n_cand, n_checked."""
    cands, _bad = curves.candidates(s[0], s[1], s[2], g[0], g[1], g[2], radius, kind)
    r = {'shortest_len': None, 'shortest_word': '', 'shortest_free': False, 'any_free': False,
         'free_len': None, 'free_word': '', 'n_cand': len(cands)}
    if not cands:
        return r
    r['shortest_len'] = round(cands[0][0], 4)
    r['shortest_word'] = cands[0][1]
    for i, (L, word, segs) in enumerate(cands):
        if max_check is not None and i >= max_check:
            break
        pts = curves.sample_path(segs, s[0], s[1], s[2], radius, step)
        if not grid.in_collision(pts).any():
            if i == 0:
                r['shortest_free'] = True
            r['any_free'] = True
            r['free_len'] = round(L, 4)
            r['free_word'] = word
            break
    return r


# ======================================================================= start 분류
RAY_DIRS = [i * math.pi / 4 for i in range(8)]


def ray_free(grid, x, y, ang, L):
    n = int(L / (grid.res * 0.5))
    for k in range(1, n + 1):
        d = k * grid.res * 0.5
        c = grid.cost_at_world(x + d * math.cos(ang), y + d * math.sin(ang))
        if c < 0 or c >= INSCRIBED and c != UNKNOWN:
            return False
    return True


NEAR_WALL_M = 0.8   # 10-11 v2 이전 의미 (분류 순서 맨 끝)
NEAR_WALL2_M = 0.55  # v2: lethal 까지 0.55 m 미만 (footprint 반폭 0.335 + 약 0.2 m) 이면 무엇보다 먼저 near_wall


def classify(grid, x, y, ray_len, v2=False):
    """v1(기본): open > junction > corridor > near_wall(<0.8) > other
    v2(--area-v2): near_wall(<0.55) > open > junction(축 3~4방향) > corridor(마주보는 2방향)
                   > corner(인접 2방향) > dead_end(1방향) > other"""
    fr = [ray_free(grid, x, y, a, ray_len) for a in RAY_DIRS]
    axis = [fr[0], fr[2], fr[4], fr[6]]   # E N W S
    clr = grid.clearance(x, y)
    if v2 and clr == clr and clr < NEAR_WALL2_M:
        return 'near_wall'
    if all(fr):
        return 'open'
    if sum(axis) >= 3:
        return 'junction'
    if sum(axis) == 2 and ((axis[0] and axis[2]) or (axis[1] and axis[3])):
        return 'corridor'
    if v2:
        if sum(axis) == 2:
            return 'corner'
        if sum(axis) == 1:
            return 'dead_end'
        return 'other'
    if clr == clr and clr < NEAR_WALL_M:
        return 'near_wall'
    return 'other'


def auto_starts(grid, areas, per_area, ray_len, rng, yaws_deg, max_tries=200000, v2=False, min_sep=1.0):
    if v2:
        max_tries = min(max_tries, 40000)
    want = {a: per_area for a in areas}
    got = {a: [] for a in areas}
    free = np.argwhere(grid.c < INSCRIBED)   # (row=y, col=x)
    if len(free) == 0:
        return []
    tries = 0
    while any(len(got[a]) < want[a] for a in areas) and tries < max_tries:
        tries += 1
        yx = free[rng.randrange(len(free))]
        x = grid.ox + (yx[1] + 0.5) * grid.res
        y = grid.oy + (yx[0] + 0.5) * grid.res
        if v2 and grid.comp is not None and grid.comp[yx[0], yx[1]] != grid.main_comp:
            continue   # 닫힌 블록 안 등 주 연결 영역 밖
        a = classify(grid, x, y, ray_len, v2)
        if a in got and len(got[a]) < want[a]:
            # 요청한 모든 start yaw 에서 footprint 가 충돌하지 않는 곳만
            if grid.in_collision(np.array([[x, y, math.radians(t)] for t in yaws_deg])).any():
                continue
            # 너무 가까운 start 중복 방지 (1 m)
            if all(math.hypot(x - p[0], y - p[1]) > min_sep for p in got[a]):
                got[a].append((round(x, 3), round(y, 3)))
    out = []
    for a in areas:
        if len(got[a]) < want[a]:
            print(f'[warn] area {a}: {len(got[a])}/{want[a]} starts found', file=sys.stderr)
        out += [(x, y, a) for x, y in got[a]]
    return out


# ======================================================================= helpers
def frange(spec):
    """'a:b:s' -> [a..b] (끝 포함), 'a,b,c' -> list, 'a' -> [a]"""
    if ':' in spec:
        a, b, s = (float(v) for v in spec.split(':'))
        n = int(math.floor((b - a) / s + 1e-9)) + 1
        return [round(a + i * s, 6) for i in range(n)]
    return [float(v) for v in spec.split(',') if v.strip() != '']


def yaw_q(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def q_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def path_stats(poses):
    if len(poses) == 0:
        return {}
    xy = poses[:, :2]
    d = np.diff(xy, axis=0)
    seg = np.hypot(d[:, 0], d[:, 1])
    L = float(seg.sum())
    # 후진 구간: 이동 방향과 pose heading 의 내적 < 0
    rev = 0
    if len(d):
        mv = seg > 1e-6
        dots = d[:, 0] * np.cos(poses[:-1, 2]) + d[:, 1] * np.sin(poses[:-1, 2])
        rev = int(((dots < 0) & mv).sum())
    return {'path_len': round(L, 4), 'n_reverse_steps': rev}


def classify_result(rec):
    if rec.get('skip'):
        return 'SKIP_' + rec['skip']
    if rec.get('dry_run'):
        return 'DRY'
    ok = rec['error_code'] == 0 and rec['n_poses'] > 0
    if ok:
        return 'OK'
    # oracle 경로는 전진만이고 footprint 충돌이 없을 때만 '전진 가능' 증거로 인정
    or_d = bool(rec.get('or_dubin_ok') and not rec.get('or_dubin_path_fp_collide')
                and not rec.get('or_dubin_n_reverse_steps'))
    or_r = bool(rec.get('or_rs_ok') and not rec.get('or_rs_path_fp_collide'))
    if rec['dubins_any_free'] or or_d:
        rec['feasible_by'] = '+'.join(t for t, v in (('curve', rec['dubins_any_free']), ('oracle', or_d)) if v)
        return 'FAIL_DUBINS_FEASIBLE'
    if rec['rs_any_free'] or or_r:
        rec['feasible_by'] = '+'.join(t for t, v in (('curve', rec['rs_any_free']), ('oracle', or_r)) if v)
        return 'FAIL_RS_ONLY_FEASIBLE'
    return 'FAIL_NO_FEASIBLE_FOUND'


CSV_FIELDS = [
    'idx', 'map', 'server', 'planner_id', 'area', 'sx', 'sy', 'syaw_deg', 'dist', 'bearing_deg',
    'gyaw_rel_deg', 'gx', 'gy', 'gyaw_deg', 'start_clear', 'goal_clear', 'goal_cost', 'category',
    'status', 'error_code', 'error_name', 'error_msg', 'plan_time', 'wall_time', 'n_poses', 'path_len',
    'path_len_ratio', 'n_reverse_steps', 'end_err_pos', 'end_err_yaw_deg', 'path_center_max_cost',
    'path_fp_collide',
    'dubins_shortest_len', 'dubins_shortest_word', 'dubins_shortest_free', 'dubins_any_free',
    'dubins_free_len', 'dubins_free_word', 'rs_shortest_len', 'rs_shortest_word', 'rs_shortest_free',
    'rs_any_free', 'rs_free_len', 'rs_free_word', 'ae_len_ok', 'feasible_by',
    'or_dubin_ok', 'or_dubin_error_name', 'or_dubin_wall_time', 'or_dubin_path_len', 'or_dubin_n_reverse_steps',
    'or_dubin_path_fp_collide', 'or_dubin_end_err_pos',
    'or_rs_ok', 'or_rs_error_name', 'or_rs_wall_time', 'or_rs_path_len', 'or_rs_n_reverse_steps',
    'or_rs_path_fp_collide', 'or_rs_end_err_pos', 'skip',
    'res', 'start_clear_insc', 'goal_clear_insc', 'yaw_sampling', 'case_src', 'case_id', 'case_variant',
    'case_variant_name', 'case_src_category',
]


# ======================================================================= main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True, help='출력 prefix (예 runs/grid34_dyn)')
    ap.add_argument('--server', choices=list(SERVERS), default='dynamic')
    ap.add_argument('--planner-id', default=None, help='기본: dynamic=GridBased, static=StaticGridBased')
    ap.add_argument('--map-name', default='', help='기록용 지도 이름')
    ap.add_argument('--starts', default='', help='"x,y,yawdeg;x,y,yawdeg" 명시 start (yaw 생략 시 --start-yaws)')
    ap.add_argument('--auto-starts', type=int, default=0, help='area 별 자동 start 개수')
    ap.add_argument('--areas', default='open,corridor,junction,near_wall')
    ap.add_argument('--ray-len', type=float, default=3.0, help='area 분류 ray 길이 [m]')
    ap.add_argument('--start-yaws', default='0,90,180,270', help='deg list/range')
    ap.add_argument('--dists', default='0.3:3.0:0.3')
    ap.add_argument('--bearings', default='0:345:15', help='start heading 기준 goal 방위 [deg]')
    ap.add_argument('--goal-yaws', default='0:345:15', help='start heading 기준 goal yaw [deg]')
    ap.add_argument('--subsample', type=float, default=1.0, help='조합 중 이 비율만 무작위로 (0~1)')
    ap.add_argument('--max-plans', type=int, default=0, help='보낼 계획 수 상한 (0=무제한)')
    ap.add_argument('--shuffle', action='store_true', help='조합 순서를 섞음 (부분 실행 대표성)')
    ap.add_argument('--seed', type=int, default=11)
    ap.add_argument('--radius', type=float, default=0.3, help='판정용 회전 반경 [m] (GridBased 값)')
    ap.add_argument('--ae-max-len', type=float, default=1.5, help='analytic_expansion_max_length [m]')
    ap.add_argument('--footprint', default='0.32,0.315;0.32,-0.315;-0.315,-0.315;-0.315,0.315')
    ap.add_argument('--padding', type=float, default=0.02)
    ap.add_argument('--step', type=float, default=0.0, help='곡선 표본 간격 [m] (기본 res/2)')
    ap.add_argument('--plan-timeout', type=float, default=20.0)
    ap.add_argument('--settle', type=float, default=3.0, help='costmap 첫 수신 뒤 대기 [s] (filter 반영)')
    ap.add_argument('--startup-timeout', type=float, default=240.0,
                    help='costmap/action server 대기 [s] (plugin configure 가 수십 초 걸림)')
    ap.add_argument('--keep-goal-collide', action='store_true',
                    help='goal footprint 충돌이어도 보냄 (기본: skip)')
    ap.add_argument('--dry-run', action='store_true', help='planner 호출 없이 판정만')
    ap.add_argument('--oracles', default='dubin,rs',
                    help="1차 planner 실패 시 같은 질의를 보낼 판정용 서버 (dubin=/oracle_dubin, rs=/oracle_rs). "
                         "'' 이면 끔")
    ap.add_argument('--oracle-always', action='store_true', help='성공한 질의에도 oracle 을 보냄')
    ap.add_argument('--note', default='', help='meta 에 남길 메모 (run_sweep.sh 가 launch 인자를 넣음)')
    ap.add_argument('--area-v2', action='store_true',
                    help='area 분류 v2 (near_wall 우선, corner/dead_end 추가, 닫힌 영역 start 제외, '
                         'goal 이 start 와 다른 2D 연결 영역이면 skip)')
    ap.add_argument('--min-start-sep', type=float, default=1.0, help='같은 area start 사이 최소 거리 [m]')
    ap.add_argument('--random-n', type=int, default=0,
                    help='격자 대신 start 마다 N 개를 연속 무작위로 뽑음: start 위치 cell 안 jitter, '
                         'start yaw / goal 거리(--dists 의 min~max) / 방위 / goal yaw')
    ap.add_argument('--yaw-mode', default='mixed', choices=['mixed', 'uniform'],
                    help="random 모드 yaw: mixed = 절반은 축 정렬(0/90/180/270)±jitter, 절반은 균일")
    ap.add_argument('--yaw-jitter', type=float, default=5.0, help='mixed 의 축 정렬 yaw jitter ± [deg]')
    ap.add_argument('--cases', default='', help='이전 결과 jsonl: 그 start/goal pose 를 그대로 다시 보냄')
    ap.add_argument('--cases-cat', default='FAIL_DUBINS_FEASIBLE',
                    help="--cases 에서 고를 category (쉼표, 'ALL' 이면 전부, SKIP 제외)")
    ap.add_argument('--cases-limit', type=int, default=0, help='--cases 에서 고를 최대 수 (0=전부)')
    ap.add_argument('--perturb', default='',
                    help="--cases 각 건에 변형 추가: 예 'syaw:1.25,2.5,5;sxy:0.01,0.02;gyaw:2.5' "
                         "(± 둘 다). 변형 0 = 원래 pose (재현성 확인)")
    ap.add_argument('--expect-map', default='', help='map yaml: costmap 해상도·크기가 이 지도와 같은지 확인 '
                    '(같은 domain 에 다른 map_server 가 있으면 다른 지도가 섞인다)')
    a = ap.parse_args()

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
    from nav2_msgs.action import ComputePathToPose
    from nav2_msgs.msg import Costmap
    from geometry_msgs.msg import PoseStamped

    action_name, default_pid, cm_topic = SERVERS[a.server]
    planner_id = a.planner_id or default_pid

    rclpy.init()
    node = rclpy.create_node('smac_near_goal_sweep')
    box = {}

    def cm_cb(msg):
        box['cm'] = msg
        box.setdefault('t_first', time.time())

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    node.create_subscription(Costmap, cm_topic, cm_cb, qos)
    t0 = time.time()
    while rclpy.ok() and ('t_first' not in box or time.time() - box['t_first'] < a.settle):
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - t0 > a.startup_timeout:
            print(f'[error] no costmap on {cm_topic} within {a.startup_timeout} s', file=sys.stderr)
            return 2
    cm = box['cm']
    md = cm.metadata
    npub = node.count_publishers('/map')
    if npub != 1:
        print(f'[error] /map has {npub} publishers on ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID")} '
              f'- another harness/stack shares this domain; use another domain', file=sys.stderr)
        return 3
    if a.expect_map:
        import yaml
        m = yaml.safe_load(open(a.expect_map))
        with open(os.path.join(os.path.dirname(a.expect_map), m['image']), 'rb') as fh:
            hdr = fh.read(64).split()
        ew, eh = int(hdr[1]), int(hdr[2])
        if abs(md.resolution - m['resolution']) > 1e-6 or (md.size_x, md.size_y) != (ew, eh):
            print(f'[error] costmap {md.size_x}x{md.size_y}@{md.resolution:.3f} != expected map '
                  f'{ew}x{eh}@{m["resolution"]} ({a.expect_map})', file=sys.stderr)
            return 3
    fp = [tuple(float(v) for v in p.split(',')) for p in a.footprint.split(';')]
    fpp = padded_footprint(fp, a.padding)
    grid = Grid(cm.data, md.size_x, md.size_y, md.resolution, md.origin.position.x, md.origin.position.y, fpp)
    step = a.step if a.step > 0 else md.resolution / 2.0
    cm_md5 = hashlib.md5(bytes(cm.data)).hexdigest()
    hist = np.bincount(grid.c.ravel(), minlength=256)
    print(f'costmap {cm_topic}: {md.size_x}x{md.size_y} res={md.resolution:.3f} '
          f'origin=({md.origin.position.x:.3f},{md.origin.position.y:.3f}) md5={cm_md5[:8]} '
          f'lethal={hist[254]} inscribed={hist[253]} free0={hist[0]} unknown={hist[255]} '
          f'mid(1..252)={hist[1:253].sum()}')

    rng = random.Random(a.seed)
    starts = []
    syaws = frange(a.start_yaws)
    for tok in [t for t in a.starts.split(';') if t.strip()]:
        v = [float(x) for x in tok.split(',')]
        if len(v) >= 3:
            starts.append((v[0], v[1], 'manual', [v[2]]))
        else:
            starts.append((v[0], v[1], 'manual', syaws))
    if a.auto_starts > 0:
        for x, y, area in auto_starts(grid, [s_ for s_ in a.areas.split(',') if s_], a.auto_starts,
                                      a.ray_len, rng, syaws, v2=a.area_v2, min_sep=a.min_start_sep):
            starts.append((x, y, area, syaws))

    dists = frange(a.dists)
    bears = frange(a.bearings)
    gyaws = frange(a.goal_yaws)
    combos = []   # dict: sx sy area syd + (d b gyr) 또는 (gx gy gyd)
    if a.cases:
        cats = None if a.cases_cat == 'ALL' else set(a.cases_cat.split(','))
        src = []
        for line in open(a.cases):
            r = json.loads(line)
            if r.get('meta') or r.get('category', '').startswith('SKIP'):
                continue
            if r.get('case_variant', 0) not in (0, '0', None):
                continue
            if cats is None or r.get('category') in cats:
                src.append(r)
        if a.shuffle:
            rng.shuffle(src)
        if a.cases_limit:
            src = src[:a.cases_limit]
        pert = [('orig', 0.0, 0.0, 0.0, 0.0)]
        for tok in [t for t in a.perturb.split(';') if t.strip()]:
            k, vals = tok.split(':')
            for v in (float(x) for x in vals.split(',')):
                for sg in (1, -1):
                    if k == 'syaw':
                        pert.append((f'syaw{sg * v:+g}', sg * v, 0.0, 0.0, 0.0))
                    elif k == 'gyaw':
                        pert.append((f'gyaw{sg * v:+g}', 0.0, 0.0, 0.0, sg * v))
                    elif k == 'sxy':
                        pert.append((f'sx{sg * v:+g}', 0.0, sg * v, 0.0, 0.0))
                        pert.append((f'sy{sg * v:+g}', 0.0, 0.0, sg * v, 0.0))
        for ci, r in enumerate(src):
            for vi, (vn, dsy, dsx, dsyy, dgy) in enumerate(pert):
                combos.append({'sx': round(r['sx'] + dsx, 4), 'sy': round(r['sy'] + dsyy, 4),
                               'area': r.get('area', 'case'), 'syd': r['syaw_deg'] + dsy,
                               'gx': r['gx'], 'gy': r['gy'], 'gyd': r['gyaw_deg'] + dgy,
                               'case_src': f"{os.path.basename(a.cases)}#{r['idx']}", 'case_id': ci,
                               'case_variant': vi, 'case_variant_name': vn,
                               'case_src_category': r.get('category')})
        starts = [(c['sx'], c['sy'], c['area'], [c['syd']]) for c in combos]
    elif a.random_n > 0:
        dmin, dmax = min(dists), max(dists)

        def rand_yaw():
            if a.yaw_mode == 'mixed' and rng.random() < 0.5:
                return rng.choice((0.0, 90.0, 180.0, 270.0)) + rng.uniform(-a.yaw_jitter, a.yaw_jitter), 'axis'
            return rng.uniform(0.0, 360.0), 'unif'
        for (sx, sy, area, _yaws) in starts:
            for _ in range(a.random_n):
                syd, sm = rand_yaw()
                # 절대 goal yaw 를 뽑아 상대값으로 (현장 node heading 은 대개 축 정렬)
                gabs, gm = rand_yaw()
                d = rng.uniform(dmin, dmax)
                b = rng.uniform(0.0, 360.0)
                jx = rng.uniform(-0.5, 0.5) * grid.res
                jy = rng.uniform(-0.5, 0.5) * grid.res
                combos.append({'sx': round(sx + jx, 4), 'sy': round(sy + jy, 4), 'area': area,
                               'syd': round(syd, 3), 'd': round(d, 4), 'b': round(b, 3),
                               'gyr': round((gabs - syd) % 360.0, 3), 'yaw_sampling': f'{sm}/{gm}'})
    else:
        for (sx, sy, area, yaws) in starts:
            for syd in yaws:
                for d in dists:
                    for b in bears:
                        for gy in gyaws:
                            combos.append({'sx': sx, 'sy': sy, 'area': area, 'syd': syd, 'd': d, 'b': b, 'gyr': gy})
    if not combos:
        if a.cases:
            print(f'[info] no matching cases in {a.cases} (cat={a.cases_cat})')
            print('SUMMARY', json.dumps({'counts': {}, 'sent': 0, 'combos': 0}))
            return 0
        print('[error] no starts/cases (use --starts, --auto-starts or --cases)', file=sys.stderr)
        return 2
    if a.subsample < 1.0:
        combos = [c for c in combos if rng.random() < a.subsample]
    if a.shuffle and not a.cases:
        rng.shuffle(combos)
    print(f'starts={len(starts)} combos={len(combos)} (dists={len(dists)} bearings={len(bears)} '
          f'goal_yaws={len(gyaws)} start_yaws={len(syaws)} random_n={a.random_n} cases={a.cases or "-"})')

    client = None
    if not a.dry_run:
        client = ActionClient(node, ComputePathToPose, action_name)
        if not client.wait_for_server(timeout_sec=a.startup_timeout):
            print(f'[error] action server {action_name} not available', file=sys.stderr)
            return 2

    oracles = [o for o in a.oracles.split(',') if o] if not a.dry_run else []

    def mkpose(x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        q = yaw_q(yaw)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        return ps

    oracle_clients = {}
    for o in oracles:
        ns, pid = {'dubin': ('/oracle_dubin', 'OracleDubin'), 'rs': ('/oracle_rs', 'OracleRS')}[o]
        c = ActionClient(node, ComputePathToPose, ns + '/compute_path_to_pose')
        if not c.wait_for_server(timeout_sec=a.startup_timeout):
            print(f'[error] oracle server {ns} not available', file=sys.stderr)
            return 2
        oracle_clients[o] = (c, pid)

    def request(pid, s, g, dubins_len, cli=None):
        cli = cli or client
        out = {}
        goal = ComputePathToPose.Goal()
        goal.planner_id = pid
        goal.use_start = True
        goal.start = mkpose(*s)
        goal.goal = mkpose(*g)
        tw = time.time()
        fut = cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=a.plan_timeout)
        gh = fut.result()
        res = None
        status = 'no_response'
        if gh is not None and gh.accepted:
            rf = gh.get_result_async()
            rclpy.spin_until_future_complete(node, rf, timeout_sec=a.plan_timeout)
            if rf.result() is not None:
                res = rf.result().result
                status = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(rf.result().status,
                                                                           str(rf.result().status))
            else:
                status = 'result_timeout'
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
        elif gh is not None:
            status = 'rejected'
        out['wall_time'] = round(time.time() - tw, 4)
        out['status'] = status
        if res is None:
            out.update({'error_code': -1, 'error_name': status, 'n_poses': 0})
            return out
        out['error_code'] = int(res.error_code)
        out['error_name'] = ERR_NAMES.get(int(res.error_code), str(res.error_code))
        out['error_msg'] = getattr(res, 'error_msg', '')
        out['plan_time'] = round(res.planning_time.sec + res.planning_time.nanosec * 1e-9, 4)
        poses = np.array([[p.pose.position.x, p.pose.position.y, q_yaw(p.pose.orientation)]
                          for p in res.path.poses]) if res.path.poses else np.zeros((0, 3))
        out['n_poses'] = int(len(poses))
        if len(poses):
            out.update(path_stats(poses))
            out['end_err_pos'] = round(math.hypot(poses[-1, 0] - g[0], poses[-1, 1] - g[1]), 4)
            out['end_err_yaw_deg'] = round(math.degrees(abs(curves.mod2pi(poses[-1, 2] - g[2]))), 2)
            out['path_center_max_cost'] = grid.max_cost_along(poses)
            out['path_fp_collide'] = int(grid.in_collision(poses).sum())
            if dubins_len:
                out['path_len_ratio'] = round(out['path_len'] / dubins_len, 3)
        return out

    os.makedirs(os.path.dirname(os.path.abspath(a.out)) or '.', exist_ok=True)
    jf = open(a.out + '.jsonl', 'w')
    cf = open(a.out + '.csv', 'w', newline='')
    cw = csv.DictWriter(cf, fieldnames=CSV_FIELDS, extrasaction='ignore')
    cw.writeheader()
    meta = {'meta': True, 'argv': sys.argv, 'cm_topic': cm_topic, 'cm_md5': cm_md5,
            'res': md.resolution, 'size': [md.size_x, md.size_y],
            'origin': [md.origin.position.x, md.origin.position.y], 'footprint_padded': fpp,
            'starts': [(s_[0], s_[1], s_[2]) for s_ in starts][:500], 'time': time.strftime('%F %T'),
            'note': a.note, 'planner_id': planner_id, 'server': a.server}
    jf.write(json.dumps(meta) + '\n')
    np.savez_compressed(a.out + '_costmap.npz', cost=grid.c, res=md.resolution,
                        origin=np.array([md.origin.position.x, md.origin.position.y]),
                        footprint_padded=np.array(fpp))

    counts = {}
    start_cache = {}
    sent = 0
    t_begin = time.time()
    for idx, cb in enumerate(combos):
        if a.max_plans and sent >= a.max_plans:
            break
        sx, sy, area, syd = cb['sx'], cb['sy'], cb['area'], cb['syd']
        syaw = math.radians(syd)
        if 'gx' in cb:
            gx, gy_ = cb['gx'], cb['gy']
            gyaw = curves.mod2pi(math.radians(cb['gyd']))
            d = round(math.hypot(gx - sx, gy_ - sy), 4)
            b = round(math.degrees(curves.mod2pi(math.atan2(gy_ - sy, gx - sx) - syaw)) % 360.0, 3)
            gyr = round(math.degrees(curves.mod2pi(gyaw - syaw)) % 360.0, 3)
        else:
            d, b, gyr = cb['d'], cb['b'], cb['gyr']
            gx = sx + d * math.cos(syaw + math.radians(b))
            gy_ = sy + d * math.sin(syaw + math.radians(b))
            gyaw = curves.mod2pi(syaw + math.radians(gyr))
        rec = {'idx': idx, 'map': a.map_name, 'server': a.server, 'planner_id': planner_id, 'area': area,
               'sx': sx, 'sy': sy, 'syaw_deg': syd, 'dist': d, 'bearing_deg': b, 'gyaw_rel_deg': gyr,
               'gx': round(gx, 4), 'gy': round(gy_, 4), 'gyaw_deg': round(math.degrees(gyaw), 3),
               'res': round(md.resolution, 4), 'skip': ''}
        for k in ('yaw_sampling', 'case_src', 'case_id', 'case_variant', 'case_variant_name', 'case_src_category'):
            if k in cb:
                rec[k] = cb[k]
        key = (sx, sy, syd)
        if key not in start_cache:
            start_cache[key] = bool(grid.in_collision(np.array([[sx, sy, syaw]]))[0])
        rec['start_clear'] = round(grid.clearance(sx, sy), 3)
        rec['goal_clear'] = round(grid.clearance(gx, gy_), 3)
        rec['start_clear_insc'] = round(grid.clearance_insc(sx, sy), 3)
        rec['goal_clear_insc'] = round(grid.clearance_insc(gx, gy_), 3)
        gc = grid.cost_at_world(gx, gy_)
        rec['goal_cost'] = gc
        if start_cache[key]:
            rec['skip'] = 'start_collide'
        elif gc < 0:
            rec['skip'] = 'goal_outside_map'
        elif gc in (INSCRIBED, LETHAL):
            rec['skip'] = 'goal_center_inscribed_or_lethal'
        elif not a.keep_goal_collide and grid.in_collision(np.array([[gx, gy_, gyaw]]))[0]:
            rec['skip'] = 'goal_footprint_collide'
        elif a.area_v2 and grid.comp_at(gx, gy_) != grid.comp_at(sx, sy):
            rec['skip'] = 'goal_other_component'
        if not rec['skip']:
            s = (sx, sy, syaw)
            g = (gx, gy_, gyaw)
            fd = feasibility(grid, s, g, a.radius, step, 'dubins')
            fr = feasibility(grid, s, g, a.radius, step, 'rs')
            for k, v in fd.items():
                rec['dubins_' + k] = v
            for k, v in fr.items():
                rec['rs_' + k] = v
            sl = fd['shortest_len']
            rec['ae_len_ok'] = bool(sl is not None and math.sqrt(2) * md.resolution <= sl <= a.ae_max_len)
            if a.dry_run:
                rec['dry_run'] = True
            else:
                r = request(planner_id, (sx, sy, syaw), (gx, gy_, gyaw), fd['shortest_len'])
                rec.update(r)
                sent += 1
                if oracles and (a.oracle_always or not (r['error_code'] == 0 and r['n_poses'] > 0)):
                    for o in oracles:
                        oc, opid = oracle_clients[o]
                        ro = request(opid, (sx, sy, syaw), (gx, gy_, gyaw), fd['shortest_len'], cli=oc)
                        tag = 'or_' + o
                        rec[tag + '_ok'] = bool(ro['error_code'] == 0 and ro['n_poses'] > 0)
                        for k in ('error_name', 'wall_time', 'path_len', 'n_reverse_steps', 'path_fp_collide',
                                  'end_err_pos'):
                            rec[tag + '_' + k] = ro.get(k)
        rec['category'] = classify_result(rec)
        counts[rec['category']] = counts.get(rec['category'], 0) + 1
        jf.write(json.dumps(rec) + '\n')
        jf.flush()
        cw.writerow(rec)
        cf.flush()
        if rec['category'].startswith('FAIL'):
            print(f"[{rec['category']}] #{idx} {area} s=({sx:.2f},{sy:.2f},{syd:.0f}) d={d} b={b} "
                  f"gyaw_rel={gyr} -> {rec.get('error_name')} '{rec.get('error_msg', '')}' "
                  f"wall={rec.get('wall_time')} dubins={rec['dubins_shortest_len']}"
                  f"({rec['dubins_shortest_word']},free={rec['dubins_shortest_free']},"
                  f"any={rec['dubins_any_free']}) rs_any={rec['rs_any_free']} "
                  f"oracle_dubin={rec.get('or_dubin_ok')} oracle_rs={rec.get('or_rs_ok')}", flush=True)
        if (idx + 1) % 500 == 0:
            el = time.time() - t_begin
            print(f'.. {idx + 1}/{len(combos)} sent={sent} {el:.0f}s {counts}', flush=True)

    summary = {'counts': counts, 'sent': sent, 'combos': len(combos), 'elapsed_s': round(time.time() - t_begin, 1),
               'out': a.out}
    with open(a.out + '_summary.json', 'w') as f:
        json.dump(summary, f, indent=1)
    print('SUMMARY', json.dumps(summary))
    jf.close()
    cf.close()
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
