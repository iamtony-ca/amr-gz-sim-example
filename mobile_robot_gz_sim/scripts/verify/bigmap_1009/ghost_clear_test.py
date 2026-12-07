#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-11 ghost clear] 멀리 남은 잔상(ghost)을 global costmap clear 가 지우는가, 그리고 clear 직후 global planning 이
**이미 지워진 costmap** 위에서 계획하는가 (타이밍이 어긋나 잔상 위에서 계획하는 일이 없는가) 를 sim 판 도중에 잰다.

사용자 요청 (10-11): "clear costmap 되고 global planning 을 하는 시점에 이미 global costmap 이 정상적으로 반영된 상태에서
planning 이 되는거지? 타이밍이 안 맞아서 간혹이라도 clear 되고 반영 전에 planning 이 되는건 아니지? 그리고 멀리서 잔상이
남은 경우도 clear costmap 을 하면 제대로 clear 되는지도 확인해줄래?"   설명·판정 기준: GHOST_CLEAR_TEST.md

[10-11 재설계 — 가짜 센서 주입] 첫 판 (op_ghost_s0) 은 11 시행 모두 invalid_no_ghost 였다. 로봇이 상자 옆을 지나며 표시한 칸이
주차하기 전에 navigation_manager 의 fast_clear (relay 가 구간마다 보내는 새 명령마다) 로 지워졌고, 상자가 센서 범위 밖이라 다시
표시되지 않았다. 그래서 잔상을 로봇과 무관하게 **결정적으로** 만든다:
  - global costmap 의 `zed_front_object` layer (ObstacleLayer, LaserScan `/scan_zed_objects_front`, marking·clearing,
    obstacle_max_range 3.0, raytrace 3.5, observation_persistence 0, expected_update_rate 0) 는 sim 에 실제 publisher 가 없다.
    그 토픽에 이 도구가 가짜 LaserScan 을 낸다. frame = 이 도구가 static TF 로 놓은 `ghost_sensor` (map 의 자식, 잔상 근처).
  - 가짜 scan 하나로 0.3 m 정사각형을 **채운다** (각도 간격을 아주 좁게 하고 거리를 톱니로 바꿔 — build_fill_scan).
  - persistence 0 이면 layer 는 마지막 관측 하나를 매 cycle 다시 칠한다. 그래서 잔상 scan 다음에 **release scan** (block 안쪽의
    sentinel 칸만 칠함) 을 낸다 → 잔상은 char map 에만 남고 (현장의 진짜 잔상과 같은 상태), sentinel 이 보이면 release 가
    들어갔다는 확인이다. clear 뒤 sentinel 이 다시 칠해지는 것은 layer 가 살아 있다는 대조다.
  - 로봇은 시작 자리 S 에 서 있다 (시나리오 = dwell 만). 새 명령이 없으니 navigation_manager clear 도, BT 도 없다.
    그래도 판 쪽 clear 가 끼면 /rosout 으로 잡아 invalid_foreign_clear 로 뺀다.

이 도구는 ROS stack 을 띄우지 않는다. 판(run_plan.sh)이 돌고 있을 때 로봇 r1 의 도메인으로 붙는다:
    ROS_DOMAIN_ID=43 python3 ghost_clear_test.py --run-dir <판 폴더> [--modes fast,fast@20,standard] [--timeout 2340]
    python3 ghost_clear_test.py --dry-run [인자...]          # ROS 없이 인자·기하·scan 점검만
    python3 ghost_clear_test.py --summarize <판>/ghost_clear.jsonl   # 요약만 다시
시행 하나: 주입 (잔상 scan) → [S1] → release → S2 (잔상 남음 + sentinel) → 대조 계획 → 판 쪽 clear 없었나 → clear (모드) →
    즉시 계획 → S3 (+after) → 늦은 계획 → (S3 에 남았으면 S4). 시작 때 baseline 스냅샷 + baseline 계획 (잔상 없음) 한 번.
모드: fast = /global_costmap/fast_clear/clear_entirely 응답을 기다린 뒤 계획 (navigation_manager 방식),
      fast@MS = 요청 뒤 응답 또는 MS ms 중 먼저 오는 때 계획 (BT ClearGlobal_Pair server_timeout 흉내, 20 ms = 기본값),
      standard[@MS] = 표준 /global_costmap/clear_entirely_global_costmap (A/B, --standard = --modes standard).
"""
import argparse
import collections
import json
import math
import os
import re
import signal
import statistics
import sys
import time

LETHAL = 254
INSCRIBED = 253

FAST_SRV = '/global_costmap/fast_clear/clear_entirely'
STD_SRV = '/global_costmap/clear_entirely_global_costmap'
DIFF_GET = '/global_costmap/diff_publisher/get_costmap'
STOCK_GET = '/global_costmap/get_costmap'
# diff_publisher 가 cycle 마다 바뀐 사각형을 내는 토픽 (diff_publisher_layer.cpp:130 = <layer>/costmap_raw_updates, nav2_msgs/CostmapUpdate).
# 주입·release scan 이 global update cycle 에서 처리됐는지 확인하는 데 쓴다 (FULL 은 구독하지 않는다 — S3 에서 200 MB).
DIFF_UPDATES = '/global_costmap/diff_publisher/costmap_raw_updates'
PLAN_TO_POSE = '/compute_path_to_pose'
PLAN_THROUGH = '/compute_path_through_poses'
NODE_NAME = 'ghost_clear_test'

# 실제 sim params (make_sim_params.build('amcl') + amcl_small_map.yaml, 10-11 확인) global_costmap.zed_front_object.scan_obj1:
#   topic /scan_zed_objects_front, LaserScan, marking·clearing true, inf_is_valid true, obstacle_max_range 3.0, raytrace_max_range 3.5,
#   max_obstacle_height 2.0 (min 0.0 기본), sensor_frame 없음 (= scan frame), observation_persistence 0, expected_update_rate 0.
#   layer footprint_clearing_enabled false. 같은 이름 layer 가 local_costmap (odom, 10 x 10 m rolling) 에도 있다.
GHOST_TOPIC = '/scan_zed_objects_front'
GHOST_LAYER = 'zed_front_object'
OBSTACLE_MAX = 3.0
RAYTRACE_MAX = 3.5
# 로봇 실제 센서 (global obstacle_layer.scan_points2 = /scan, raytrace 5.0) 의 raytrace 범위. zed layer char map 은 이 raytrace 가
# 지우지 않지만 (layer 마다 따로) 로봇은 그보다 멀리 둔다.
ROBOT_RAYTRACE_MAX = 5.0
GRID34_S = (-17.6, 4.0)        # 로봇 시작 자리 (op_ghost_* --robot 1:-17.6:4.0:0)

VERDICTS = ('pass', 'stale', 'stale_fail', 'residual', 'late_refresh', 'plan_failed_timeout', 'plan_failed', 'ambiguous',
            'anomaly_ctrl_through_ghost', 'invalid_no_ghost', 'invalid_ghost_not_persistent', 'invalid_release_unconfirmed',
            'invalid_foreign_clear', 'invalid_not_discriminating', 'invalid_late_plan_failed', 'invalid_meta_changed',
            'aborted', 'pass_no_plan')
# nav2_msgs ComputePathToPose TIMEOUT=207, ComputePathThroughPoses TIMEOUT=307 (fork nav2_msgs/action/*.action:19).
TIMEOUT_CODES = (207, 307)
# BT 의 clear 서비스 timeout 문구 (fork bt_service_node.hpp:215) — 판 전체에서 서비스별로 센다
_BT_TIMEOUT_RE = re.compile(r'timed out while executing service call to (\S+?)\.?$')


# ----------------------------------------------------------------------------------------------------------------------
# 순수 도우미 (ROS 없음, test_ghost_clear_test.py 가 시험한다)
# ----------------------------------------------------------------------------------------------------------------------
def parse_mode(s):
    """'fast' | 'standard' | 'fast@20' | 'standard@0' → (kind, wait_ms|None). None = 응답까지 기다린다."""
    s = s.strip()
    if '@' in s:
        kind, ms = s.split('@', 1)
        wait = float(ms)
        if wait < 0 or not math.isfinite(wait):
            raise ValueError(f'mode {s!r}: 대기 ms 는 0 이상')
    else:
        kind, wait = s, None
    if kind not in ('fast', 'standard'):
        raise ValueError(f'mode {s!r}: fast 또는 standard')
    return kind, wait


def mode_label(kind, wait):
    return kind if wait is None else f'{kind}@{wait:g}'


def parse_modes(s):
    out = [parse_mode(x) for x in s.split(',') if x.strip()]
    if not out:
        raise ValueError('modes 가 비었다')
    return out


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def query_endpoints(gx, gy, axis_deg, half):
    """잔상 중심을 지나는 직선 (방향 axis_deg) 의 양 끝 = 계획 시작·목표 (x, y, yaw)."""
    a = math.radians(axis_deg)
    dx, dy = math.cos(a), math.sin(a)
    return (gx - half * dx, gy - half * dy, a), (gx + half * dx, gy + half * dy, a)


def point_seg_dist(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    if L2 <= 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def point_rect_dist(px, py, cx, cy, hx, hy):
    """축 정렬 사각형 (중심 cx,cy, 반폭 hx,hy) 까지 거리. 안이면 0."""
    dx = max(abs(px - cx) - hx, 0.0)
    dy = max(abs(py - cy) - hy, 0.0)
    return math.hypot(dx, dy)


def rect_rect_gap(a, b):
    """축 정렬 정사각형 둘 (cx, cy, half) 사이 거리 (겹치면 0)."""
    dx = max(abs(a[0] - b[0]) - a[2] - b[2], 0.0)
    dy = max(abs(a[1] - b[1]) - a[2] - b[2], 0.0)
    return math.hypot(dx, dy)


# ----- 가짜 센서 기하 (ghost_sensor frame: map 의 자식, 원점 = 센서, x 축 = yaw 방향) -----
def sensor_pose_toward(sx, sy, tx, ty):
    """센서 자리 (sx, sy) 에서 목표 (tx, ty) 를 보는 자세 (x, y, yaw)."""
    return sx, sy, math.atan2(ty - sy, tx - sx)


def world_to_sensor(px, py, pose):
    sx, sy, yaw = pose
    dx, dy = px - sx, py - sy
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def sensor_to_world(lx, ly, pose):
    sx, sy, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return sx + c * lx - s * ly, sy + s * lx + c * ly


def static_tf(pose, z):
    """map → ghost_sensor static TF 값 (translation, quaternion)."""
    return (pose[0], pose[1], z), yaw_to_quat(pose[2])


def ray_square_interval(ox, oy, phi, cx, cy, half):
    """원점 (ox, oy) 에서 방향 phi 로 쏜 반직선이 축 정렬 정사각형 (cx, cy, half) 을 지나는 거리 구간 (t_in, t_out), 없으면 None."""
    d = (math.cos(phi), math.sin(phi))
    o = (ox, oy)
    lo, hi = (cx - half, cy - half), (cx + half, cy + half)
    t0, t1 = 0.0, math.inf
    for k in range(2):
        if abs(d[k]) < 1e-15:
            if o[k] < lo[k] or o[k] > hi[k]:
                return None
            continue
        a, b = (lo[k] - o[k]) / d[k], (hi[k] - o[k]) / d[k]
        if a > b:
            a, b = b, a
        t0, t1 = max(t0, a), min(t1, b)
        if t0 > t1:
            return None
    return t0, t1


def square_corners(cx, cy, half):
    return [(cx - half, cy - half), (cx + half, cy - half), (cx + half, cy + half), (cx - half, cy + half)]


def square_window(pose, cx, cy, half):
    """센서 frame 에서 정사각형이 차지하는 각도 구간 (a_min, a_max) 과 모서리 거리 (r_min_corner, r_max_corner).
    센서가 정사각형 안이거나 구간이 π 이상이면 ValueError."""
    if point_rect_dist(pose[0], pose[1], cx, cy, half, half) <= 0.0:
        raise ValueError('센서가 정사각형 안에 있다')
    angs, rs = [], []
    for x, y in square_corners(cx, cy, half):
        lx, ly = world_to_sensor(x, y, pose)
        angs.append(math.atan2(ly, lx))
        rs.append(math.hypot(lx, ly))
    a0, a1 = min(angs), max(angs)
    if a1 - a0 >= math.pi:
        raise ValueError('정사각형이 센서 뒤쪽 (각도 구간이 ±π 를 넘는다) — 센서 yaw 를 정사각형 쪽으로')
    return a0, a1, min(rs), max(rs)


def _f32(x):
    import numpy as np
    return float(np.float32(x))


def build_fill_scan(pose, mark, step=0.01, margin=0.005, clear=None, clear_range=None):
    """정사각형 mark = (cx, cy, half) 를 점으로 채우는 LaserScan (dict). 메시지 필드는 float32 로 반올림한 값이다.
    각도 간격 δ 를 아주 좁게 하고, 정사각형을 지나는 빔의 거리를 [t_in, t_out] 안에서 톱니 (주기 P 빔) 로 바꾼다:
      깊이 방향 간격 ≤ depth/(P-1) ≤ step, 옆 방향 간격 (한 주기) = P·δ·r_max ≤ step → 정사각형 안 모든 칸에 점이 든다.
    점은 정사각형을 margin 만큼 줄인 안쪽에만 둔다 (옆 칸으로 새지 않게).
    clear = (cx, cy, half): 그 각도 구간도 덮고, mark 를 안 지나는 빔은 clear_range (> obstacle_max_range → 표시 안 함,
      ≤ raytrace_max_range → 그 길이까지 지움) 를 준다. 나머지 빔은 NaN (laser_geometry 가 버린다)."""
    cx, cy, half = mark
    hin = half - margin
    if hin <= 0:
        raise ValueError('margin 이 정사각형보다 크다')
    a0, a1, _, r_max = square_window(pose, cx, cy, half)
    if clear is not None:
        if clear_range is None:
            raise ValueError('clear 에는 clear_range 가 필요하다')
        c0, c1, _, _ = square_window(pose, *clear)
        a0, a1 = min(a0, c0), max(a1, c1)
        if a1 - a0 >= math.pi:
            raise ValueError('mark·clear 각도 구간 합이 π 이상')
    depth = 2.0 * math.sqrt(2.0) * hin
    P = max(2, int(math.ceil(depth / step)) + 1)
    delta = step / (P * r_max)
    a0f, df = _f32(a0), _f32(delta)
    n = int(math.ceil((a1 - a0f) / df)) + 1
    ranges = []
    n_mark = n_clear = 0
    for i in range(n):
        th = a0f + i * df
        phi = pose[2] + th
        iv = ray_square_interval(pose[0], pose[1], phi, cx, cy, hin)
        if iv is not None and iv[1] > iv[0]:
            k = i % P
            r = iv[0] + (iv[1] - iv[0]) * (k / (P - 1))
            r = min(max(r, iv[0]), iv[1])
            ranges.append(_f32(r))
            n_mark += 1
        elif clear is not None:
            ranges.append(_f32(clear_range))
            n_clear += 1
        else:
            ranges.append(float('nan'))
    fin = [r for r in ranges if math.isfinite(r)]
    return {'angle_min': a0f, 'angle_increment': df, 'angle_max': _f32(a0f + (n - 1) * df),
            'range_min': 0.01, 'range_max': _f32((max(fin) if fin else 1.0) + 0.5),
            'ranges': ranges, 'n_beams': n, 'n_mark': n_mark, 'n_clear': n_clear, 'period': P}


def scan_points(scan, pose, which='all'):
    """scan (dict) → map 좌표 점 [(x, y, r)] (laser_geometry 와 같게 range_min ≤ r < range_max 만, NaN 버림).
    각도는 받는 쪽처럼 angle_min + i·angle_increment (float32 값) 로 계산한다."""
    out = []
    for i, r in enumerate(scan['ranges']):
        if not (math.isfinite(r) and scan['range_min'] <= r < scan['range_max']):
            continue
        th = scan['angle_min'] + i * scan['angle_increment']
        x, y = sensor_to_world(r * math.cos(th), r * math.sin(th), pose)
        out.append((x, y, r))
    return out


def cells_of(points, res, ox, oy):
    return {(int(math.floor((p[0] - ox) / res)), int(math.floor((p[1] - oy) / res))) for p in points}


def square_cells(cx, cy, half, res, ox, oy, touch=False):
    """정사각형의 칸: touch=False 면 중심이 안에 있는 칸, True 면 조금이라도 겹치는 칸."""
    i0, i1 = int(math.floor((cx - half - ox) / res)) - 1, int(math.floor((cx + half - ox) / res)) + 1
    j0, j1 = int(math.floor((cy - half - oy) / res)) - 1, int(math.floor((cy + half - oy) / res)) + 1
    out = set()
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            if touch:
                lo_x, lo_y = ox + i * res, oy + j * res
                if lo_x < cx + half and lo_x + res > cx - half and lo_y < cy + half and lo_y + res > cy - half:
                    out.add((i, j))
            else:
                x, y = ox + (i + 0.5) * res, oy + (j + 0.5) * res
                if abs(x - cx) <= half and abs(y - cy) <= half:
                    out.add((i, j))
    return out


def fill_coverage(scan, pose, square, obstacle_max, res, ox=-20.05, oy=-6.05):
    """scan 이 표시할 (r < obstacle_max) 칸이 정사각형 칸을 다 덮는가. → (coverage 0~1, 밖으로 샌 칸 수, 표시 칸 수)."""
    pts = [p for p in scan_points(scan, pose) if p[2] < obstacle_max]
    marked = cells_of(pts, res, ox, oy)
    want = square_cells(square[0], square[1], square[2], res, ox, oy)
    touch = square_cells(square[0], square[1], square[2], res, ox, oy, touch=True)
    cov = len(marked & want) / len(want) if want else 0.0
    return cov, len(marked - touch), len(marked)


def rays_hit_square(scan, pose, square, eps=1e-6):
    """scan 의 점마다 센서→점 선분이 정사각형을 지나는 수 (release scan 이 잔상을 지우지 않는지 보는 데 쓴다)."""
    n = 0
    for x, y, r in scan_points(scan, pose):
        iv = ray_square_interval(pose[0], pose[1], math.atan2(y - pose[1], x - pose[0]), square[0], square[1], square[2] + eps)
        if iv is not None and iv[0] <= min(r, RAYTRACE_MAX):
            n += 1
    return n


def densify(path, step):
    """경로 점 사이를 step 간격으로 채운다 (격자 칸을 건너뛰지 않게)."""
    if not path:
        return []
    out = [tuple(path[0])]
    for (ax, ay), (bx, by) in zip(path[:-1], path[1:]):
        d = math.hypot(bx - ax, by - ay)
        n = max(1, int(math.ceil(d / step))) if step > 0 else 1
        for k in range(1, n + 1):
            t = k / n
            out.append((ax + (bx - ax) * t, ay + (by - ay) * t))
    return out


def downsample(path, max_n):
    if len(path) <= max_n:
        return list(path)
    stride = (len(path) - 1) / (max_n - 1)
    return [path[int(round(k * stride))] for k in range(max_n)]


def world_to_cell(x, y, ox, oy, res):
    return int(math.floor((x - ox) / res)), int(math.floor((y - oy) / res))


def roi_bounds(cx, cy, half, ox, oy, res, sx, sy):
    """중심 ± half (m) 를 덮는 셀 범위 [i0,i1) x [j0,j1), 지도 안으로 자름. 비면 None."""
    i0, j0 = world_to_cell(cx - half, cy - half, ox, oy, res)
    i1, j1 = world_to_cell(cx + half, cy + half, ox, oy, res)
    i0, j0 = max(0, i0), max(0, j0)
    i1, j1 = min(sx, i1 + 1), min(sy, j1 + 1)
    if i1 <= i0 or j1 <= j0:
        return None
    return i0, i1, j0, j1


def meta_key(meta):
    return (int(meta['sx']), int(meta['sy']), round(float(meta['res']), 6),
            round(float(meta['ox']), 4), round(float(meta['oy']), 4))


def extract_roi(data, meta, cx, cy, half):
    """data: 행 우선 1 차원 uint8 (numpy), meta: sx, sy, res, ox, oy. → ROI dict (arr 는 복사본) 또는 None."""
    import numpy as np
    sx, sy = int(meta['sx']), int(meta['sy'])
    b = roi_bounds(cx, cy, half, meta['ox'], meta['oy'], meta['res'], sx, sy)
    if b is None or len(data) < sx * sy:
        return None
    i0, i1, j0, j1 = b
    arr = np.asarray(data, dtype=np.uint8)[:sx * sy].reshape(sy, sx)[j0:j1, i0:i1].copy()
    return {'i0': i0, 'i1': i1, 'j0': j0, 'j1': j1, 'res': float(meta['res']), 'ox': float(meta['ox']),
            'oy': float(meta['oy']), 'key': meta_key(meta), 'arr': arr}


def roi_index(roi, x, y):
    i, j = world_to_cell(x, y, roi['ox'], roi['oy'], roi['res'])
    li, lj = i - roi['i0'], j - roi['j0']
    h, w = roi['arr'].shape
    if 0 <= li < w and 0 <= lj < h:
        return lj, li
    return None


def roi_cost(roi, x, y):
    ij = roi_index(roi, x, y)
    return None if ij is None else int(roi['arr'][ij])


def rect_mask(roi, cx, cy, hx, hy):
    """ROI 셀 중 중심이 사각형 안인 셀 (bool 배열)."""
    import numpy as np
    h, w = roi['arr'].shape
    xs = roi['ox'] + (roi['i0'] + np.arange(w) + 0.5) * roi['res']
    ys = roi['oy'] + (roi['j0'] + np.arange(h) + 0.5) * roi['res']
    return (np.abs(ys - cy)[:, None] <= hy) & (np.abs(xs - cx)[None, :] <= hx)


def same_frame(a, b):
    return a is not None and b is not None and a['key'] == b['key'] and a['i0'] == b['i0'] and \
        a['j0'] == b['j0'] and a['arr'].shape == b['arr'].shape


def ghost_stats(now, base, cx, cy, core_half):
    """baseline 대비 잔상 크기. core = 정사각형 ± 여유 안 셀, roi = 정사각형 + inflation 여유 전체."""
    import numpy as np
    if not same_frame(now, base):
        return {'meta_mismatch': True}
    a = now['arr'].astype(np.int16)
    b = base['arr'].astype(np.int16)
    core = rect_mask(now, cx, cy, core_half, core_half)
    exc_l = (a == LETHAL) & (b != LETHAL)
    exc_i = (a >= INSCRIBED) & (b < INSCRIBED)
    d = a - b
    return {
        'lethal_excess_core': int((exc_l & core).sum()),
        'lethal_excess_roi': int(exc_l.sum()),
        'inscribed_excess_roi': int(exc_i.sum()),
        'raised_cells': int((d > 0).sum()),
        'lowered_cells': int((d < 0).sum()),
        'max_raise': int(d.max()) if d.size else 0,
        'lethal_now_core': int(((a == LETHAL) & core).sum()),
        'lethal_base_core': int(((b == LETHAL) & core).sum()),
        'core_cells': int(core.sum()),
        'roi_cells': int(a.size),
    }


def ghost_mask(now, base, level=LETHAL):
    """잔상 칸: 지금 cost ≥ level 인데 baseline 은 아니었던 칸.
    [10-11 리뷰] 판정 (pass / anomaly) 은 level=LETHAL (주입한 장애물 칸 자체) 로 본다. 잔상 있는 지도의 경로는 그 칸에서
    inscribed 반경 이상 떨어지므로 셀 하나도 걸칠 수 없다. level=INSCRIBED (inflation 고리 포함) 는 고리를 스치는 경로
    (북쪽 좁은 우회로, 들고 나는 모서리) 가 셀 하나를 걸쳐 오판할 수 있어 참고값 (n_in_ghost_ins_cells) 으로만 남긴다."""
    if not same_frame(now, base):
        return None
    return (now['arr'] >= level) & (base['arr'] < level)


def scan_stamp_ns(clock_ns, wall_ns, stamp_age, margin=1.0):
    """scan stamp (ns) = 시각 - stamp_age. → (ns, 출처) 또는 None.
    [10-11 리뷰] 시각이 stamp_age + margin 보다 어리면 None (시행 건너뜀 clock_young). 0 으로 자르면 tf2 가 time 0 을
    'latest' 로 읽어 local costmap 이 scan 을 받는다 — stamp_age 가 막으려던 바로 그것."""
    if clock_ns is not None:
        ns, src = int(clock_ns), 'clock'
    else:
        ns, src = int(wall_ns), 'wall'
    age = int(stamp_age * 1e9)
    if age <= 0:
        return ns, src
    if ns < age + int(margin * 1e9):
        return None
    return ns - age, src


def cell_rect(cx, cy, half, meta):
    """정사각형 (중심 ± half) 이 걸친 셀 [i0,i1) x [j0,j1) (지도 안으로 자름) 또는 None."""
    return roi_bounds(cx, cy, half, meta['ox'], meta['oy'], meta['res'], int(meta['sx']), int(meta['sy']))


def update_lethal_in(ux, uy, usx, usy, data, rect):
    """CostmapUpdate (x, y, size_x, size_y, data 행 우선) 가 rect [i0,i1) x [j0,j1) 안에 LETHAL 을 몇 칸 갖나."""
    import numpy as np
    if rect is None or usx <= 0 or usy <= 0:
        return 0
    i0, i1, j0, j1 = rect
    a0, a1 = max(i0, ux), min(i1, ux + usx)
    b0, b1 = max(j0, uy), min(j1, uy + usy)
    if a1 <= a0 or b1 <= b0:
        return 0
    if isinstance(data, (bytes, bytearray, memoryview)):
        arr = np.frombuffer(data, dtype=np.uint8)
    else:                                   # rclpy uint8[] = array.array('B') 또는 list
        arr = np.asarray(data, dtype=np.uint8)
    if arr.size < usx * usy:
        return 0
    arr = arr[:usx * usy].reshape(usy, usx)[b0 - uy:b1 - uy, a0 - ux:a1 - ux]
    return int((arr == LETHAL).sum())


def path_metrics(path, gx, gy, half, mask_roi=None, mask=None, cost_rois=None, mask_ins=None):
    """경로 (x,y) 목록 → 잔상 중심·사각형 최소 거리, 잔상 칸을 지난 셀 수, 지도별 최대 비용.
    n_in_ghost_cells = mask (판정용, 잔상 lethal 칸) 를 지난 셀 수, n_in_ghost_ins_cells = mask_ins (≥ 253, 참고)."""
    out = {'n': len(path)}
    if not path:
        return out
    step = (mask_roi['res'] / 2.0) if mask_roi is not None else 0.02
    dense = densify(path, step)
    out['min_dist_center'] = round(min(math.hypot(x - gx, y - gy) for x, y in dense), 3)
    out['min_dist_rect'] = round(min(point_rect_dist(x, y, gx, gy, half, half) for x, y in dense), 3)
    for key, mk in (('n_in_ghost_cells', mask), ('n_in_ghost_ins_cells', mask_ins)):
        if mask_roi is None or mk is None:
            continue
        cells = set()
        for x, y in dense:
            ij = roi_index(mask_roi, x, y)
            if ij is not None and bool(mk[ij]):
                cells.add(ij)
        out[key] = len(cells)
    for name, roi in (cost_rois or {}).items():
        if roi is None:
            continue
        cs = [c for c in (roi_cost(roi, x, y) for x, y in dense) if c is not None]
        out[f'max_cost_{name}'] = max(cs) if cs else None
    return out


def hausdorff(p, q, step=0.015):
    """두 경로 (x,y) 목록의 대칭 Hausdorff 거리 (m). 각 경로를 step 간격으로 채운 점 사이에서 잰다. 빈 경로면 None."""
    import numpy as np
    if not p or not q:
        return None
    a = np.asarray(densify([tuple(x[:2]) for x in p], step), dtype=float)
    b = np.asarray(densify([tuple(x[:2]) for x in q], step), dtype=float)

    def directed(u, v):
        best = 0.0
        for k in range(0, len(u), 512):          # 메모리: 512 × len(v) 씩
            d = np.sqrt(((u[k:k + 512, None, :] - v[None, :, :]) ** 2).sum(-1)).min(1)
            best = max(best, float(d.max()))
        return best
    return round(max(directed(a, b), directed(b, a)), 4)


def _residual(g):
    return bool(g) and (g.get('lethal_excess_roi', 0) > 0 or g.get('inscribed_excess_roi', 0) > 0)


def classify_plan(t, disc_free_max=0.30):
    """계획 부분만의 판정 (잔상 확인·residual 판정 뒤). 기준은 GHOST_CLEAR_TEST.md 3 절.
    잔상 없는 기준 경로 = 늦은 계획 (clear 뒤 확실히 지워진 지도) — 실패했으면 시작 때의 baseline 계획 (plan_base).
    stale 의 주 기준: 즉시 경로가 대조 경로 (잔상 있는 지도) 와 Hausdorff ≤ hd_tol_m (셀 2 개) 이고 기준 경로와는 다르다."""
    ctrl, imm, late = t.get('plan_ctrl') or {}, t.get('plan_imm') or {}, t.get('plan_late') or {}
    base = t.get('plan_base') or {}
    if late.get('ok'):
        ref, hl = late, imm.get('hd_late_m')
    elif base.get('ok'):
        ref, hl = base, imm.get('hd_base_m')
    else:
        return 'invalid_late_plan_failed'
    if ref.get('n_in_ghost_cells', 0) <= 0:
        return 'invalid_not_discriminating'      # 잔상 없는 지도에서도 잔상 칸을 안 지난다 → 이 기하로는 판별 못 함
    if not imm.get('ok'):
        code = imm.get('error_code')
        costmap_timeout = ((t.get('timing') or {}).get('planner_costmap_timeout_logs') or 0) > 0
        if code in TIMEOUT_CODES and costmap_timeout:
            return 'plan_failed_timeout'          # waitForCostmap 상한 (planner_server costmap_update_timeout) 에 걸림
        if code is not None and not ctrl.get('ok') and ctrl.get('error_code') == code:
            return 'stale_fail'                   # 잔상 있는 지도의 대조 계획과 같은 이유로 실패 = 반영 전 지도
        if code in TIMEOUT_CODES:
            return 'plan_failed_timeout'
        return 'plan_failed'
    if imm.get('n_in_ghost_cells', 0) > 0:
        return 'pass'                             # 잔상 칸을 지났다 = 지워진 지도에서 계획 (직접 증거)
    tol = t.get('hd_tol_m')
    hc = imm.get('hd_ctrl_m')
    if ctrl.get('ok') and tol is not None and hc is not None and hl is not None and hc <= tol < hl:
        return 'stale'                            # 대조 (잔상 있음) 와 같은 경로, 잔상 없는 경로와 다름 = 반영 전 지도
    return 'ambiguous'


def classify(t, disc_free_max=0.30, min_ghost=3, no_plan=False, min_sentinel=None):
    """시행 기록 t → 판정 문자열. 기준은 GHOST_CLEAR_TEST.md 3 절. min_sentinel None = sentinel 확인 안 함."""
    if t.get('aborted'):
        return 'aborted'
    g1, g2, g3 = t.get('ghost_s1') or {}, t.get('ghost_s2') or {}, t.get('ghost_s3') or {}
    g4 = t.get('ghost_s4')
    if g2.get('meta_mismatch') or g3.get('meta_mismatch') or (g4 or {}).get('meta_mismatch'):
        return 'invalid_meta_changed'
    if g2.get('lethal_excess_core', 0) < min_ghost:
        # S1 (주입 직후) 에는 있었는데 S2 (release 뒤) 에 없으면 지우기 전에 사라진 것
        return 'invalid_ghost_not_persistent' if g1.get('lethal_excess_core', 0) >= min_ghost else 'invalid_no_ghost'
    if min_sentinel is not None:
        sn = t.get('sentinel_s2') or {}
        if sn.get('meta_mismatch') or sn.get('lethal_excess_core', 0) < min_sentinel:
            return 'invalid_release_unconfirmed'  # release 가 layer 의 마지막 관측인지 모름 → 잔상이 다시 칠해질 수 있다
    if (t.get('foreign_clears') or 0) > 0 or (t.get('foreign_clears_after') or 0) > 0:
        return 'invalid_foreign_clear'            # 이 도구 말고 다른 clear 가 끼었다
    # residual 은 +2 s (s4) 에도 남았을 때만. s3 (+0.5 s) 에만 남고 s4 에서 사라졌으면 late_refresh (지워졌지만 늦게 반영)
    if _residual(g3):
        late_clear = 'late_refresh' if (g4 is not None and not _residual(g4)) else 'residual'
    else:
        late_clear = None
    if no_plan:
        return late_clear or 'pass_no_plan'
    ctrl = t.get('plan_ctrl') or {}
    if ctrl.get('ok') and ctrl.get('n_in_ghost_cells', 0) > 0:
        return 'anomaly_ctrl_through_ghost'      # 잔상이 있는데 그 칸을 지나는 경로 = 스냅샷과 planner 지도가 다르다
    if late_clear:
        return late_clear                         # 계획 부분 판정은 plan_verdict 에 따로 남긴다 (Runner._finish)
    return classify_plan(t, disc_free_max)


def is_clear_log(msg):
    """global costmap 의 clear 한 번 = fast_clear 보고 줄 하나 또는 표준 clear 서비스 줄 하나.
    [10-11 리뷰] ClearCostmapExceptRegion (로봇 둘레 밖을 지움 → 먼 잔상도 지운다) 도 센다
    (nav2_costmap_2d clear_costmap_service.cpp:75 'Received request to clear except a region the <name>').
    ClearCostmapAroundRobot 은 로그가 없어 못 센다 — 로봇 둘레 reset_distance 안만 지우므로 로봇에서 far_m 밖의 잔상에는
    reset_distance 가 그보다 크지 않은 한 닿지 않는다."""
    return ('W1-5' in msg and ' clear:' in msg) or 'Received request to clear entirely the global_costmap' in msg or \
        'Received request to clear except a region the global_costmap' in msg


def count_clears(entries, t0, t1):
    """/rosout (stamp, name, level, msg) 중 [t0, t1] 의 global costmap clear 수."""
    return sum(1 for st, name, lvl, msg in entries if t0 <= st <= t1 and is_clear_log(msg))


def _stats(vals):
    v = [x for x in vals if isinstance(x, (int, float)) and math.isfinite(x)]
    if not v:
        return None
    return {'n': len(v), 'min': round(min(v), 1), 'median': round(statistics.median(v), 1), 'max': round(max(v), 1)}


TIMING_KEYS = ('clear_rtt_ms', 'plan_send_minus_clear_send_ms', 'plan_send_minus_clear_resp_ms', 'plan_rtt_ms', 'planning_time_ms',
               'cycle1_minus_clear_resp_ms', 'plan_result_minus_cycle1_ms', 'fast_clear_total_ms',
               'fast_clear_lock_wait_ms', 'ctrl_planning_time_ms', 'late_planning_time_ms')


def summarize(records):
    trials = [r for r in records if r.get('kind') == 'trial']
    by = collections.OrderedDict()
    for r in trials:
        by.setdefault(r.get('mode', '?'), []).append(r)
    out = {'trials': len(trials), 'modes': collections.OrderedDict()}
    for m, rs in by.items():
        cnt = collections.Counter(r.get('verdict', '?') for r in rs)
        tm = {k: _stats([(r.get('timing') or {}).get(k) for r in rs]) for k in TIMING_KEYS}
        out['modes'][m] = {
            'n': len(rs), 'verdicts': dict(cnt),
            'plan_verdicts': dict(collections.Counter(r.get('plan_verdict', '?') for r in rs if r.get('plan_verdict'))),
            'clear_resp_before_plan_result': sum(1 for r in rs if (r.get('timing') or {}).get('clear_resp_before_plan_result')),
            'imm_error_codes': dict(collections.Counter(str((r.get('plan_imm') or {}).get('error_code'))
                                                        for r in rs if r.get('plan_imm'))),
            # [10-11 리뷰] update 로 확인 못 한 settle 수 (invalid_no_ghost 등의 원인 진단)
            'settle_unconfirmed': {w: sum(1 for r in rs if ((r.get('settle') or {}).get(w) or {}).get('seen') is False)
                                   for w in ('ghost', 'release')},
            'timing': {k: v for k, v in tm.items() if v is not None},
        }
    out['overall'] = dict(collections.Counter(r.get('verdict', '?') for r in trials))
    out['skips'] = dict(collections.Counter(r.get('why', '?') for r in records if r.get('kind') == 'skip'))
    ends = [r for r in records if r.get('kind') == 'end']
    if ends:
        if ends[-1].get('bt_clear_timeouts') is not None:
            out['bt_clear_timeouts'] = ends[-1]['bt_clear_timeouts']     # 판 전체 (/rosout), 서비스별
        if ends[-1].get('rosout_counters') is not None:
            out['rosout_counters'] = ends[-1]['rosout_counters']
    return out


def format_summary(s):
    L = [f'ghost clear 시험 요약 — 시행 {s["trials"]} 회, 판정 {json.dumps(s["overall"], ensure_ascii=False)}']
    if s.get('skips'):
        L.append(f'시행 전 건너뜀 (시행 수에 안 듦): {json.dumps(s["skips"], ensure_ascii=False)}')
    for m, d in s['modes'].items():
        L.append(f'[{m}] n={d["n"]} 판정 {json.dumps(d["verdicts"], ensure_ascii=False)} '
                 f'clear 응답이 계획 결과보다 먼저 {d["clear_resp_before_plan_result"]}/{d["n"]} '
                 f'즉시 계획 error_code {json.dumps(d["imm_error_codes"])}')
        if any((d.get('settle_unconfirmed') or {}).values()):
            L.append(f'    settle 확인 못 함 (diff update 에 그 칸 LETHAL 없음) {json.dumps(d["settle_unconfirmed"])}')
        if d.get('plan_verdicts'):
            L.append(f'    late_refresh·residual 시행의 계획 부분 판정 {json.dumps(d["plan_verdicts"], ensure_ascii=False)}')
        for k, v in d['timing'].items():
            L.append(f'    {k:32s} n={v["n"]:3d} min {v["min"]:9.1f}  median {v["median"]:9.1f}  max {v["max"]:9.1f}')
    if s.get('bt_clear_timeouts') is not None:
        L.append(f'판 전체 BT clear 서비스 timeout (/rosout): {json.dumps(s["bt_clear_timeouts"], ensure_ascii=False)}')
    if s.get('rosout_counters') is not None:
        L.append(f'가짜 센서 관련 /rosout 수: {json.dumps(s["rosout_counters"], ensure_ascii=False)}')
    return '\n'.join(L)


def parse_pose_lines(lines, robot='r1'):
    """poses.log 'HH:MM:SS.mmm r1 x y yaw' → [(x, y)] (그 로봇만, 순서 유지)."""
    out = []
    for ln in lines:
        p = ln.split()
        if len(p) >= 4 and p[1] == robot:
            try:
                out.append((float(p[2]), float(p[3])))
            except ValueError:
                pass
    return out


_RE_TOTAL = re.compile(r'합계 ([0-9.]+) ms')
_RE_LOCK = re.compile(r'lock 대기 ([0-9.]+) ms')
_RE_CYCLE = re.compile(r'clear 뒤 cycle (\d+)')


def parse_rosout(entries, t0):
    """trial 창의 /rosout 줄 → fast_clear 보고값과 첫 재계산 cycle 시각. entries: (stamp, name, level, msg)."""
    out = {'fast_clear_total_ms': None, 'fast_clear_lock_wait_ms': None, 'cycle1_stamp': None,
           'planner_costmap_timeout': 0, 'fast_clear_whole_warn': 0}
    for st, name, lvl, msg in entries:
        if st < t0:
            continue
        if 'W1-5' in msg and ' clear:' in msg and out['fast_clear_total_ms'] is None:
            m = _RE_TOTAL.search(msg)
            out['fast_clear_total_ms'] = float(m.group(1)) if m else None
            m = _RE_LOCK.search(msg)
            out['fast_clear_lock_wait_ms'] = float(m.group(1)) if m else None
        m = _RE_CYCLE.search(msg)
        if m and m.group(1) == '1' and out['cycle1_stamp'] is None:
            out['cycle1_stamp'] = st
            if '지도 전체' in msg:
                out['fast_clear_whole_warn'] += 1
        if 'Costmap timed out waiting for update' in msg:
            out['planner_costmap_timeout'] += 1
    return out


class Geometry:
    """인자 → 잔상·센서·sentinel·계획 기하와 두 scan (잔상 scan, release scan). ROS 없음."""

    def __init__(self, a):
        self.a = a
        self.gx, self.gy = a.ghost
        self.half = a.size / 2.0
        self.ghost_sq = (self.gx, self.gy, self.half)
        self.core_half = self.half + a.core_margin
        self.roi_half = self.half + a.roi_margin
        self.pose = sensor_pose_toward(a.sensor[0], a.sensor[1], self.gx, self.gy)
        self.sentinel_sq = None if a.no_sentinel else (a.sentinel[0], a.sentinel[1], a.sentinel_size / 2.0)
        self.sent_core_half = None if a.no_sentinel else a.sentinel_size / 2.0 + a.core_margin
        self.sent_roi_half = None if a.no_sentinel else a.sentinel_size / 2.0 + a.roi_margin
        self.clear_range = a.clear_range if a.clear_range is not None else 0.5 * (a.obstacle_max_range + a.raytrace_max_range)
        self.ghost_scan = build_fill_scan(self.pose, self.ghost_sq, a.point_step, clear=self.sentinel_sq,
                                          clear_range=self.clear_range if self.sentinel_sq else None)
        if self.sentinel_sq:
            self.release_scan = build_fill_scan(self.pose, self.sentinel_sq, a.point_step)
        else:
            # sentinel 없음: 잔상 각도 구간 전체가 NaN 인 scan → 빈 관측. release 가 들어갔는지 확인할 수 없다 (GHOST_CLEAR_TEST.md 6 절)
            g = self.ghost_scan
            self.release_scan = dict(g, ranges=[float('nan')] * g['n_beams'], n_mark=0, n_clear=0)
        s, gq = query_endpoints(self.gx, self.gy, a.axis_deg, a.query_half)
        self.q_start = (a.start[0], a.start[1], math.radians(a.start[2])) if a.start else s
        self.q_goal = (a.goal[0], a.goal[1], math.radians(a.goal[2])) if a.goal else gq
        self.use_start = not a.use_robot_start

    def checks(self, robot_xy=None):
        """(errors, warnings, info). errors 가 있으면 도구는 시행하지 않는다."""
        a = self.a
        err, warn, info = [], [], {}
        _, _, rmin, rmax = square_window(self.pose, *self.ghost_sq)
        info['ghost_range_m'] = [round(rmin, 3), round(rmax, 3)]
        if rmax >= a.obstacle_max_range - 0.02:
            err.append(f'잔상 모서리까지 {rmax:.2f} m ≥ obstacle_max_range {a.obstacle_max_range} — 표시 안 되는 점이 생긴다')
        if not (a.min_height <= a.sensor_z <= a.max_height):
            err.append(f'sensor_z {a.sensor_z} 가 [{a.min_height}, {a.max_height}] 밖 — 점이 높이 필터에 걸린다')
        if self.sentinel_sq:
            _, _, smin, smax = square_window(self.pose, *self.sentinel_sq)
            info['sentinel_range_m'] = [round(smin, 3), round(smax, 3)]
            if smax >= a.obstacle_max_range - 0.02:
                err.append(f'sentinel 모서리까지 {smax:.2f} m ≥ obstacle_max_range')
            hits = rays_hit_square(self.release_scan, self.pose, self.ghost_sq)
            info['release_rays_through_ghost'] = hits
            if hits:
                err.append(f'release scan 빔 {hits} 개가 잔상을 지난다 → release 가 잔상을 지운다')
            if not (a.obstacle_max_range < self.clear_range <= a.raytrace_max_range):
                warn.append(f'clear_range {self.clear_range} 가 (obstacle_max {a.obstacle_max_range}, raytrace {a.raytrace_max_range}] 밖')
            gap = rect_rect_gap(self.ghost_sq, self.sentinel_sq)
            info['ghost_sentinel_gap_m'] = round(gap, 3)
            if gap <= a.roi_margin:
                warn.append(f'sentinel 이 잔상 ROI (여유 {a.roi_margin} m) 안 — 잔상 칸 통계에 섞인다 (간격 {gap:.2f} m)')
            sq = point_seg_dist(self.sentinel_sq[0], self.sentinel_sq[1], self.q_start[0], self.q_start[1],
                                self.q_goal[0], self.q_goal[1]) - self.sentinel_sq[2]
            info['sentinel_to_query_m'] = round(sq, 3)
            if sq < 1.0:
                warn.append(f'sentinel 이 계획 직선에서 {sq:.2f} m — 계획이 sentinel 을 피해 갈 수 있다 (block 안쪽에 둘 것)')
        else:
            warn.append('--no-sentinel: release 가 들어갔는지 확인 못 하고, release 가 빈 관측 (점 0 개) 이다')
        seg = point_seg_dist(self.gx, self.gy, self.q_start[0], self.q_start[1], self.q_goal[0], self.q_goal[1])
        info['straight_line_dist_to_ghost_center'] = round(seg, 3)
        if seg > self.half:
            warn.append(f'직선 시작→목표 가 잔상 정사각형을 지나지 않는다 (중심까지 {seg:.2f} m) — 판별 못 함')
        if a.use_robot_start:
            warn.append('use_start false (로봇 자세에서 계획): 로봇 자리→목표 경로가 잔상을 지난다는 보장이 없다')
        if robot_xy is not None:
            d = math.hypot(robot_xy[0] - self.gx, robot_xy[1] - self.gy)
            info['robot_dist_to_ghost'] = round(d, 2)
            if d < a.far_m:
                warn.append(f'로봇이 잔상에서 {d:.2f} m < far_m {a.far_m}')
        for res in (0.03, 0.05):
            cov, stray, n = fill_coverage(self.ghost_scan, self.pose, self.ghost_sq, a.obstacle_max_range, res)
            info[f'ghost_fill@{res}'] = {'coverage': round(cov, 3), 'stray_cells': stray, 'marked_cells': n}
            if cov < 0.999 or stray:
                warn.append(f'res {res}: 잔상 채움 {cov:.3f}, 밖으로 샌 칸 {stray}')
            if self.sentinel_sq:
                cov, stray, n = fill_coverage(self.release_scan, self.pose, self.sentinel_sq, a.obstacle_max_range, res)
                info[f'sentinel_fill@{res}'] = {'coverage': round(cov, 3), 'stray_cells': stray, 'marked_cells': n}
                if cov < 0.999 or stray:
                    warn.append(f'res {res}: sentinel 채움 {cov:.3f}, 밖으로 샌 칸 {stray}')
        return err, warn, info


def scan_brief(s):
    return {k: s[k] for k in ('n_beams', 'n_mark', 'n_clear', 'period', 'angle_min', 'angle_increment', 'range_max')}


def dry_run_report(a, modes):
    """ROS 없이: 기하·scan·모드 점검 결과 (dict)."""
    G = Geometry(a)
    err, warn, info = G.checks(tuple(a.robot_xy))
    tf_t, tf_q = static_tf(G.pose, a.sensor_z)
    return {
        'ghost': [G.gx, G.gy], 'size': a.size, 'topic': a.topic, 'layer': GHOST_LAYER,
        'sensor_frame': a.sensor_frame, 'parent_frame': a.parent_frame,
        'static_tf': {'xyz': [round(v, 4) for v in tf_t], 'quat_xyzw': [round(v, 6) for v in tf_q],
                      'yaw_deg': round(math.degrees(G.pose[2]), 2)},
        'sentinel': None if not G.sentinel_sq else list(G.sentinel_sq), 'clear_range': G.clear_range,
        'ghost_scan': scan_brief(G.ghost_scan), 'release_scan': scan_brief(G.release_scan),
        'query_start': [round(G.q_start[0], 3), round(G.q_start[1], 3), round(math.degrees(G.q_start[2]), 1)],
        'query_goal': [round(G.q_goal[0], 3), round(G.q_goal[1], 3), round(math.degrees(G.q_goal[2]), 1)],
        'use_start': G.use_start, 'modes': [mode_label(k, w) for k, w in modes], 'planner_id': a.planner_id,
        'action': a.action, 'no_plan': a.no_plan, 'far_m': a.far_m, 'settle_sec': a.settle_sec,
        'inject_count': a.inject_count, 'stamp_age': a.stamp_age, 'after_sec': a.after_sec,
        's4_extra_sec': a.s4_extra_sec, 'snaps': a.snaps, 'snaps_min_cells': a.snaps_min_cells, 'hd_cells': a.hd_cells,
        'robot_xy': list(a.robot_xy), 'checks': info, 'errors': err, 'warnings': warn,
    }


# ----------------------------------------------------------------------------------------------------------------------
# 판 폴더 (relay.log = stack 이 떴다는 표시, poses.log = 로봇 자세)
# ----------------------------------------------------------------------------------------------------------------------
class RunIO:
    def __init__(self, run_dir, robot):
        self.d = run_dir
        self.robot = robot
        self.relay = os.path.join(run_dir, 'relay.log')

    def relay_ready(self):
        return os.path.exists(self.relay)

    def recent_poses(self, n=12):
        p = os.path.join(self.d, 'poses.log')
        try:
            with open(p, 'rb') as f:
                f.seek(0, 2)
                off = max(0, f.tell() - 8000)
                f.seek(off)
                lines = f.read().decode(errors='replace').splitlines()
                if off > 0:
                    lines = lines[1:]          # 중간부터 읽었으면 첫 줄은 잘린 줄
        except OSError:
            return []
        return parse_pose_lines(lines, self.robot)[-n:]

    def robot_pose(self):
        ps = self.recent_poses(1)
        return ps[-1] if ps else None

    def robot_still(self, tol=0.05, n=6):
        ps = self.recent_poses(n)
        if len(ps) < n:
            return False
        x0, y0 = ps[-1]
        return all(math.hypot(x - x0, y - y0) <= tol for x, y in ps)


# ----------------------------------------------------------------------------------------------------------------------
# ROS 쪽
# ----------------------------------------------------------------------------------------------------------------------
class Ros:
    def __init__(self, a, geom):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from nav2_msgs.action import ComputePathToPose, ComputePathThroughPoses
        from nav2_msgs.srv import ClearEntireCostmap, GetCostmap
        from rcl_interfaces.msg import Log
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import StaticTransformBroadcaster
        self.rclpy = rclpy
        self.a = a
        self.geom = geom
        self.LaserScan = LaserScan
        self.ClearEntireCostmap, self.GetCostmap = ClearEntireCostmap, GetCostmap
        self.Action = ComputePathThroughPoses if a.action == 'through_poses' else ComputePathToPose
        rclpy.init()
        self.node = Node(NODE_NAME)
        self.exe = SingleThreadedExecutor()
        self.exe.add_node(self.node)
        self.clear_cli = {'fast': self.node.create_client(ClearEntireCostmap, FAST_SRV),
                          'standard': self.node.create_client(ClearEntireCostmap, STD_SRV)}
        self.get_cli = {'diff': self.node.create_client(GetCostmap, DIFF_GET),
                        'stock': self.node.create_client(GetCostmap, STOCK_GET)}
        self.ac = ActionClient(self.node, self.Action, PLAN_THROUGH if a.action == 'through_poses' else PLAN_TO_POSE)
        self.rosout = collections.deque(maxlen=20000)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.node.create_subscription(Log, '/rosout', self._on_rosout, qos)
        # /clock: gz bridge 쪽 QoS 와 상관없이 받게 best effort
        self.clock_ns = None
        cq = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)
        self.node.create_subscription(Clock, '/clock', self._on_clock, cq)
        # 가짜 센서: publisher 를 만들기 전에 그 토픽의 다른 publisher 를 센다 (sim 에는 없어야 한다)
        self.spin_for(1.0)
        self.real_publishers = self.other_publishers()
        pq = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE)       # 구독자는 sensor_data (best effort) — reliable 과 맞는다
        self.scan_pub = self.node.create_publisher(LaserScan, a.topic, pq)
        self.tfb = StaticTransformBroadcaster(self.node)
        t, q = static_tf(geom.pose, a.sensor_z)
        ts = TransformStamped()
        ts.header.stamp = self.node.get_clock().now().to_msg()
        ts.header.frame_id = a.parent_frame
        ts.child_frame_id = a.sensor_frame
        ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = t
        (ts.transform.rotation.x, ts.transform.rotation.y,
         ts.transform.rotation.z, ts.transform.rotation.w) = q
        self.tfb.sendTransform(ts)
        self.snap_src = None
        # [10-11 리뷰] 판 전체의 BT clear timeout (서비스별) 과 clear·계획 사건을 /rosout 시각으로 남긴다 (launch stdout 시각은 안 쓴다)
        self.bt_clear_timeouts = collections.Counter()
        # 가짜 센서가 local costmap·global costmap 에 남기는 줄 (local 은 오래된 stamp 로 떨어져야 한다 — GHOST_CLEAR_TEST.md 2-2)
        self.rosout_counters = collections.Counter()
        self.on_event = None          # Runner 가 붙인다: (stamp, name, level, msg) → <prefix>_rosout.jsonl
        self.n_scans = 0
        # [10-11 리뷰] 주입·release 가 global update cycle 에서 처리됐는지: diff_publisher update 사각형에 그 칸 LETHAL 이 오나.
        #   watch 는 baseline 뒤 set_watch (지도 meta 가 있어야 셀 범위를 안다). FULL (costmap_raw) 은 구독하지 않는다.
        self.watch = {}               # 이름 → 셀 범위 (i0, i1, j0, j1)
        self.upd_seen = {}            # 이름 → 그 칸에 LETHAL 이 든 update 를 마지막으로 받은 wall 시각
        self.n_updates = 0
        self.upd_sub = None
        self.t_created = time.time()
        try:
            from nav2_msgs.msg import CostmapUpdate
            uq = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)     # 지난 update (transient local 이력) 는 받지 않는다
            self.upd_sub = self.node.create_subscription(CostmapUpdate, DIFF_UPDATES, self._on_update, uq)
        except Exception:
            self.upd_sub = None

    def _on_clock(self, m):
        self.clock_ns = m.clock.sec * 1_000_000_000 + m.clock.nanosec

    def set_watch(self, meta, squares):
        """squares: 이름 → (cx, cy, half). 셀 범위를 정해 둔다 (update 의 LETHAL 을 볼 자리)."""
        self.watch = {k: cell_rect(sq[0], sq[1], sq[2], meta) for k, sq in squares.items() if sq}

    def _on_update(self, m):
        self.n_updates += 1
        if not self.watch:
            return
        now = time.time()
        for k, rect in self.watch.items():
            try:
                if update_lethal_in(int(m.x), int(m.y), int(m.size_x), int(m.size_y), m.data, rect) > 0:
                    self.upd_seen[k] = now
            except Exception:
                pass

    def wait_update(self, which, t_since, timeout):
        """which 칸에 LETHAL 이 든 update 를 t_since 뒤에 받을 때까지 (최대 timeout s). → 기록 dict.
        구독이 없거나 watch 가 없으면 기다리지 않는다 (seen None)."""
        if self.upd_sub is None or which not in self.watch or self.watch[which] is None:
            return {'seen': None}
        if self.n_updates == 0 and time.time() - self.t_created > 30.0:
            return {'seen': None, 'why': 'no_updates'}     # update 가 한 번도 안 옴 (diff_publisher 없음·FULL 만) → 기다리지 않는다
        t_end = time.time() + timeout
        while True:
            t = self.upd_seen.get(which)
            if t is not None and t >= t_since:
                return {'seen': True, 'after_pub_ms': round((t - t_since) * 1000.0, 1)}
            if time.time() >= t_end:
                return {'seen': False, 'waited_ms': round(timeout * 1000.0, 1), 'n_updates': self.n_updates}
            self.exe.spin_once(timeout_sec=0.02)

    def clock_young(self):
        """sim 시각이 아직 stamp_age (+1 s) 보다 어린가 — 그때 scan 을 내면 stamp 가 0 근처가 된다 (scan_stamp_ns)."""
        return self.clock_ns is not None and scan_stamp_ns(self.clock_ns, 0, self.a.stamp_age) is None

    def other_publishers(self):
        try:
            infos = self.node.get_publishers_info_by_topic(self.a.topic)
        except Exception:
            return None
        return sorted({f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in infos if i.node_name != NODE_NAME})

    def _on_rosout(self, m):
        name = m.name
        msg = m.msg[:600]
        if 'local_costmap' in name:
            if 'Sensor origin at' in msg:
                # layer 의 node logger WARN → /rosout 에 온다. 0 이어야 local 이 가짜 scan 을 버린 것이다
                self.rosout_counters['local_origin_out_of_bounds'] += 1
            elif self.a.sensor_frame in msg:
                # [10-11 리뷰] 참고값만: tf2_ros MessageFilter 의 버림 로그 ('Message Filter dropping message', 'Dropped x%') 는
                #   RCUTILS_LOG_*_NAMED("tf2_ros_message_filter") 라 node logger 가 아니어서 /rosout 에 오지 않는다 → 보통 0.
                #   버림은 r1.log stdout 에서만 본다 (grep 'tf2_ros_message_filter\|Dropped').
                self.rosout_counters['local_ghost_sensor_info'] += 1
            return
        costmap_or_planner = 'global_costmap' in name or 'planner_server' in name
        bt = 'bt_navigator' in name
        if not (costmap_or_planner or bt):
            return
        now = time.time()
        st = m.stamp.sec + m.stamp.nanosec * 1e-9
        # rcl 로그 stamp 는 wall 시각이다 (rcutils system time). sim time 으로 찍혀 오면 받은 시각으로 대신한다.
        if not math.isfinite(st) or abs(st - now) > 60.0:
            st = now
        ev = None
        if bt:
            mt = _BT_TIMEOUT_RE.search(msg)
            if mt:
                self.bt_clear_timeouts[mt.group(1)] += 1
                ev = 'bt_service_timeout'
            elif 'planner_id:' in msg or 'Executing Maneuver' in msg or 'Clearing costmaps' in msg:
                ev = 'bt'
        else:
            self.rosout.append((st, name, int(m.level), msg))
            if self.a.sensor_frame in msg:
                # node logger 로 남는 ghost_sensor 줄 (예: TF 예외). 0 이라고 global 이 받았다는 뜻은 아니다
                # (filter 버림은 /rosout 에 안 온다) — 받았다는 증거는 ghost_s2 와 settle.ghost.seen
                self.rosout_counters['global_ghost_sensor_msg'] += 1
                ev = 'ghost_sensor'
            elif 'W1-5' in msg or 'Costmap timed out waiting for update' in msg or is_clear_log(msg):
                ev = 'costmap'
        if ev and self.on_event:
            try:
                self.on_event({'ev': ev, 'stamp': round(st, 4), 'recv': round(now, 4), 'name': name,
                               'level': int(m.level), 'msg': msg})
            except Exception:
                pass

    def rosout_since(self, t0):
        return [e for e in list(self.rosout) if e[0] >= t0]

    def spin_for(self, sec):
        t_end = time.time() + sec
        while True:
            left = t_end - time.time()
            if left <= 0:
                return
            self.exe.spin_once(timeout_sec=min(0.05, left))

    def pump(self, futs, stamps, done_pred, timeout):
        """futs 를 돌리며 처음 done 이 된 시각을 stamps 에 남긴다. done_pred() 가 참이거나 시간이 다하면 끝."""
        t_end = time.time() + timeout
        while True:
            for k, f in list(futs.items()):
                if f is not None and k not in stamps and f.done():
                    stamps[k] = time.time()
            if done_pred() or time.time() >= t_end:
                return done_pred()
            self.exe.spin_once(timeout_sec=0.001)

    def wait_ready(self, timeout, need_clear, need_plan):
        """서비스·action·/clock 이 뜰 때까지. 돌려줌: 빠진 것 목록 ('clock' 은 빠져도 진행한다 — wall 시각으로)."""
        t_end = time.time() + timeout
        missing = []
        while time.time() < t_end:
            missing = []
            if self.snap_src is None:
                want = self.a.costmap_service
                if want in ('auto', 'diff') and self.get_cli['diff'].service_is_ready():
                    self.snap_src = 'diff'
                elif want in ('auto', 'stock') and self.get_cli['stock'].service_is_ready() and \
                        (want == 'stock' or time.time() > t_end - timeout + 20):
                    self.snap_src = 'stock'      # auto: diff publisher 를 20 s 기다려도 없으면 stock
                if self.snap_src is None:
                    missing.append('get_costmap')
            for k in need_clear:
                if not self.clear_cli[k].service_is_ready():
                    missing.append(k)
            if need_plan and not self.ac.server_is_ready():
                missing.append('planner_action')
            if self.clock_ns is None:
                missing.append('clock')
            if not missing or missing == ['clock'] and time.time() > t_end - timeout + 15:
                return missing
            self.spin_for(0.5)
        return missing

    def scan_stamp(self):
        """sim 시각 (/clock 최신값) - stamp_age. /clock 이 없으면 노드 시각 (wall). → (builtin Time, 출처, 초) 또는 None
        (sim 시각이 stamp_age 보다 어림 — 0 으로 자르지 않는다, scan_stamp_ns)."""
        from builtin_interfaces.msg import Time
        r = scan_stamp_ns(self.clock_ns, self.node.get_clock().now().nanoseconds, self.a.stamp_age)
        if r is None:
            return None
        ns, src = r
        return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000), src, ns * 1e-9

    def publish_scan(self, scan, count, interval):
        """scan (dict) 를 count 번 낸다 (best effort 구독자라 한 번은 빠질 수 있다). → 기록 dict.
        sim 시각이 너무 어리면 내지 않고 {'skipped': 'clock_young'}."""
        out = {'t_pub': [], 'stamp_src': None, 'stamp_s': None,
               'clock_s': None if self.clock_ns is None else round(self.clock_ns * 1e-9, 3)}
        for k in range(count):
            m = self.LaserScan()
            st3 = self.scan_stamp()
            if st3 is None:
                out['skipped'] = 'clock_young'
                return out
            m.header.stamp, src, st = st3
            m.header.frame_id = self.a.sensor_frame
            m.angle_min = scan['angle_min']
            m.angle_max = scan['angle_max']
            m.angle_increment = scan['angle_increment']
            m.time_increment = 0.0
            m.scan_time = 0.0
            m.range_min = scan['range_min']
            m.range_max = scan['range_max']
            m.ranges = [float(r) for r in scan['ranges']]
            self.scan_pub.publish(m)
            self.n_scans += 1
            out['t_pub'].append(round(time.time(), 4))
            out['stamp_src'], out['stamp_s'] = src, round(st, 3)
            if k + 1 < count:
                self.spin_for(interval)
        return out

    def snapshot(self, src=None, timeout=60.0):
        """GetCostmap → (numpy 1 차원 uint8, meta, t_req, t_resp) 또는 None."""
        import numpy as np
        cli = self.get_cli[src or self.snap_src]
        t0 = time.time()
        fut = cli.call_async(self.GetCostmap.Request())
        st = {}
        ok = self.pump({'r': fut}, st, lambda: fut.done(), timeout)
        if not ok or fut.result() is None:
            return None
        m = fut.result().map
        md = m.metadata
        if md.size_x == 0 or md.size_y == 0:
            return None
        meta = {'sx': md.size_x, 'sy': md.size_y, 'res': md.resolution,
                'ox': md.origin.position.x, 'oy': md.origin.position.y}
        data = np.frombuffer(m.data, dtype=np.uint8) if not isinstance(m.data, list) else np.array(m.data, dtype=np.uint8)
        return data, meta, t0, st.get('r', time.time())

    def make_goal(self, start, goal, use_start, planner_id):
        g = self.Action.Goal()
        g.planner_id = planner_id
        g.use_start = bool(use_start)

        def ps(p):
            from geometry_msgs.msg import PoseStamped
            m = PoseStamped()
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y = float(p[0]), float(p[1])
            _, _, qz, qw = yaw_to_quat(p[2])
            m.pose.orientation.z, m.pose.orientation.w = qz, qw
            return m
        if use_start:
            g.start = ps(start)
        if hasattr(g, 'goals'):
            g.goals = [ps(goal)]
        else:
            g.goal = ps(goal)
        return g

    @staticmethod
    def plan_result(stamps, gh_fut, res_fut, t_send):
        """action 결과 → dict (ok, status, error_code, planning_time_ms, path …)."""
        out = {'t_send': t_send}
        if not gh_fut.done() or gh_fut.result() is None:
            out.update(ok=False, error='goal response timeout')
            return out
        if not gh_fut.result().accepted:
            out.update(ok=False, error='not accepted')
            return out
        out['t_accept'] = stamps.get('goal')
        if res_fut is None or not res_fut.done() or res_fut.result() is None:
            out.update(ok=False, error='result timeout')
            return out
        rr = res_fut.result()
        r = rr.result
        out['t_result'] = stamps.get('result')
        out['status'] = int(rr.status)
        out['error_code'] = int(getattr(r, 'error_code', 0))
        out['error_msg'] = getattr(r, 'error_msg', '')[:200]
        out['planning_time_ms'] = round((r.planning_time.sec + r.planning_time.nanosec * 1e-9) * 1000.0, 1)
        out['path'] = [(p.pose.position.x, p.pose.position.y) for p in r.path.poses]
        out['ok'] = out['status'] == 4 and len(out['path']) > 1     # GoalStatus.STATUS_SUCCEEDED
        if out['t_result'] is not None:
            out['wall_ms'] = round((out['t_result'] - t_send) * 1000.0, 1)
        return out

    def plan(self, start, goal, use_start, timeout=30.0):
        stamps = {}
        t_send = time.time()
        gf = self.ac.send_goal_async(self.make_goal(start, goal, use_start, self.a.planner_id))
        holder = {'rf': None}

        def done():
            if holder['rf'] is None and gf.done():
                gh = gf.result()
                if gh is None or not gh.accepted:
                    return True
                holder['rf'] = gh.get_result_async()
            return holder['rf'] is not None and holder['rf'].done()
        self.pump({'goal': gf, 'result': None}, stamps, done, timeout)
        if holder['rf'] is not None and holder['rf'].done() and 'result' not in stamps:
            stamps['result'] = time.time()
        return self.plan_result(stamps, gf, holder['rf'], t_send)

    def clear_then_plan(self, kind, wait_ms, start, goal, use_start, no_plan, master_snap, timeout=30.0):
        """clear 요청 → (응답 / wait_ms) → **곧바로** 계획 요청 (+ 원하면 stock get_costmap 동시 요청)."""
        stamps = {}
        futs = {}
        t_cs = time.time()
        cf = self.clear_cli[kind].call_async(self.ClearEntireCostmap.Request())
        futs['clear'] = cf
        if wait_ms is None:
            self.pump(futs, stamps, lambda: cf.done(), timeout)
        elif wait_ms > 0:
            self.pump(futs, stamps, lambda: cf.done() or (time.time() - t_cs) * 1000.0 >= wait_ms, timeout)
        out = {'t_clear_send': t_cs, 'clear_done_before_plan_send': cf.done()}
        gf = None
        holder = {'rf': None}
        if not no_plan:
            t_ps = time.time()
            gf = self.ac.send_goal_async(self.make_goal(start, goal, use_start, self.a.planner_id))
            futs['goal'] = gf
            out['t_plan_send'] = t_ps
        sf = None
        if master_snap:
            sf = self.get_cli['stock'].call_async(self.GetCostmap.Request())
            futs['msnap'] = sf
            out['t_msnap_send'] = time.time()

        def all_done():
            if gf is not None and holder['rf'] is None and gf.done():
                gh = gf.result()
                if gh is not None and gh.accepted:
                    holder['rf'] = gh.get_result_async()
                    futs['result'] = holder['rf']
            plan_done = gf is None or (gf.done() and (gf.result() is None or not gf.result().accepted)) or \
                (holder['rf'] is not None and holder['rf'].done())
            return cf.done() and plan_done and (sf is None or sf.done())
        self.pump(futs, stamps, all_done, timeout)
        out['t_clear_resp'] = stamps.get('clear')
        out['clear_ok'] = cf.done() and cf.exception() is None
        if gf is not None:
            out['plan'] = self.plan_result(stamps, gf, holder['rf'], out['t_plan_send'])
        if sf is not None and sf.done() and sf.result() is not None:
            import numpy as np
            m = sf.result().map
            md = m.metadata
            if md.size_x and md.size_y:
                out['msnap'] = (np.frombuffer(m.data, dtype=np.uint8),
                                {'sx': md.size_x, 'sy': md.size_y, 'res': md.resolution,
                                 'ox': md.origin.position.x, 'oy': md.origin.position.y},
                                stamps.get('msnap'))
        return out

    def shutdown(self):
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


# ----------------------------------------------------------------------------------------------------------------------
# 시험 진행
# ----------------------------------------------------------------------------------------------------------------------
class Runner:
    def __init__(self, a, modes):
        self.a = a
        self.modes = modes
        self.io = RunIO(a.run_dir, a.robot)
        self.stop = False
        self.out = open(os.path.join(a.run_dir, f'{a.out_prefix}.jsonl'), 'a', buffering=1)
        self.records = []
        self.G = Geometry(a)
        self.gx, self.gy, self.half = self.G.gx, self.G.gy, self.G.half
        self.core_half, self.roi_half = self.G.core_half, self.G.roi_half
        self.q_start, self.q_goal, self.use_start = self.G.q_start, self.G.q_goal, self.G.use_start
        self.base = None
        self.base_sent = None
        self.base_plan = None
        self.t_end = time.time() + a.timeout
        self.ros = None
        self.n_trials = 0
        self.master_snap = False
        self.snaps_min = a.snaps == 'min'        # auto 는 baseline 뒤 지도 크기로 정한다
        self.ev_out = None
        self._last_skip = None

    def rec(self, d):
        d.setdefault('t', time.time())
        d.setdefault('hms', time.strftime('%H:%M:%S'))
        self.records.append(d)
        self.out.write(json.dumps(d, ensure_ascii=False, default=str) + '\n')
        brief = {k: v for k, v in d.items() if k not in ('plan_ctrl', 'plan_imm', 'plan_late', 'rosout', 'path')}
        print(json.dumps(brief, ensure_ascii=False, default=str)[:1500], flush=True)

    def left(self):
        return self.t_end - time.time()

    def dist_robot(self):
        p = self.io.robot_pose()
        return (math.hypot(p[0] - self.gx, p[1] - self.gy) if p else None), p

    def idle(self, sec):
        t_end = time.time() + sec
        while time.time() < t_end and not self.stop:
            if self.ros:
                self.ros.spin_for(min(0.5, max(0.0, t_end - time.time())))
            else:
                time.sleep(min(0.5, max(0.0, t_end - time.time())))

    def snap_rois(self, label):
        """스냅샷 하나에서 잔상 ROI 와 sentinel ROI 를 자른다."""
        s = self.ros.snapshot(timeout=self.a.snap_timeout)
        if s is None:
            return None, None, None
        data, meta, t0, t1 = s
        roi = extract_roi(data, meta, self.gx, self.gy, self.roi_half)
        sroi = None
        if self.G.sentinel_sq:
            sroi = extract_roi(data, meta, self.G.sentinel_sq[0], self.G.sentinel_sq[1], self.G.sent_roi_half)
        info = {'label': label, 't_req': t0, 't_resp': t1, 'ms': round((t1 - t0) * 1000.0, 1),
                'size': [int(meta['sx']), int(meta['sy'])], 'res': round(float(meta['res']), 4)}
        return roi, sroi, info

    def sent_stats(self, sroi):
        if not self.G.sentinel_sq or sroi is None or self.base_sent is None:
            return None
        s = ghost_stats(sroi, self.base_sent, self.G.sentinel_sq[0], self.G.sentinel_sq[1], self.G.sent_core_half)
        return {k: s[k] for k in ('lethal_excess_core', 'lethal_now_core', 'core_cells')} if 'meta_mismatch' not in s else s

    def precondition(self):
        """시행을 시작해도 되나. → None (된다) 또는 이유. 이 단계에서 걸리면 시행으로 세지 않는다 (kind=skip)."""
        d, p = self.dist_robot()
        if d is None:
            return 'no_robot_pose'
        if d < self.a.far_m:
            return f'robot_near ({d:.2f} m)'
        if not self.io.robot_still():
            return 'robot_moving'
        if self.left() < self.a.trial_budget:
            return 'no_time'
        cy = getattr(self.ros, 'clock_young', None) if self.ros else None
        if cy is not None and cy():
            return 'clock_young'          # sim 시각 < stamp_age + 1 s: scan stamp 를 0 으로 자를 수밖에 없다 → 기다린다
        return None

    def settle(self, which, pub):
        """주입·release 뒤 기다림. 최소 --settle-sec, 이어 diff_publisher update 로 그 칸 (ghost / sentinel) 이 칠해진 cycle 을
        --settle-confirm-sec 까지 기다린다 ([10-11 리뷰] 고정 1.5 s 만으로는 update loop 이 멈춘 S2/S3 에서 release 가 잔상 scan 을
        먼저 덮을 수 있다). 확인 못 해도 진행한다 (seen false 로 남겨 invalid 시행의 원인을 보게)."""
        t0 = time.time()
        self.idle(self.a.settle_sec)
        out = {'seen': None}
        w = getattr(self.ros, 'wait_update', None)
        if w is not None and self.a.settle_confirm_sec > 0 and pub.get('t_pub'):
            out = w(which, pub['t_pub'][0], self.a.settle_confirm_sec)
        out['wall_s'] = round(time.time() - t0, 3)
        return out

    # ----- baseline -----
    def take_baseline(self):
        why = self.precondition()
        if why:
            return why
        roi, sroi, info = self.snap_rois('baseline')
        if roi is None or (self.G.sentinel_sq and sroi is None):
            return 'snapshot_failed'
        self.base, self.base_sent = roi, sroi
        sw = getattr(self.ros, 'set_watch', None)
        if sw is not None:
            meta = dict(zip(('sx', 'sy', 'res', 'ox', 'oy'), roi['key']))
            sw(meta, {'ghost': self.G.ghost_sq, 'sentinel': self.G.sentinel_sq})
        core = rect_mask(roi, self.gx, self.gy, self.core_half, self.core_half)
        core_lethal = int(((roi['arr'] == LETHAL) & core).sum())
        sent_lethal = None
        if sroi is not None:
            sc = rect_mask(sroi, self.G.sentinel_sq[0], self.G.sentinel_sq[1], self.G.sent_core_half, self.G.sent_core_half)
            sent_lethal = int(((sroi['arr'] == LETHAL) & sc).sum())
        d, _ = self.dist_robot()
        R = {'kind': 'baseline', 'snap': info, 'robot_dist': None if d is None else round(d, 2),
             'roi_shape': list(roi['arr'].shape), 'roi_lethal': int((roi['arr'] == LETHAL).sum()),
             'core_lethal': core_lethal, 'sentinel_core_lethal': sent_lethal,
             'meta_key': list(roi['key']), 'snap_src': self.ros.snap_src}
        if not self.a.no_plan:
            bp = self.ros.plan(self.q_start, self.q_goal, self.use_start, self.a.plan_timeout)
            bp.update(path_metrics(bp.get('path') or [], self.gx, self.gy, self.half))
            self.base_plan = bp
            R['plan_base'] = {k: v for k, v in bp.items() if k != 'path'}
            R['path'] = [(round(x, 3), round(y, 3)) for x, y in downsample(bp.get('path') or [], self.a.max_path_pts)]
        self.rec(R)
        if self.a.dump_roi:
            self._dump('baseline', {'base': roi, 'base_sent': sroi})
        if core_lethal > 0 or (sent_lethal or 0) > 0:
            return 'baseline_not_clean'
        return None

    def _dump(self, tag, rois):
        import numpy as np
        p = os.path.join(self.a.run_dir, f'{self.a.out_prefix}_roi_{tag}.npz')
        kw = {}
        for k, r in rois.items():
            if r is not None:
                kw[k] = r['arr']
                kw[k + '_ij0'] = np.array([r['i0'], r['j0']])
        if kw:
            np.savez_compressed(p, **kw)

    # ----- trial -----
    def run_trial(self):
        a = self.a
        k = self.n_trials
        kind, wait = self.modes[k % len(self.modes)]
        label = mode_label(kind, wait)
        T = {'kind': 'trial', 'trial': k, 'mode': label, 'ghost': [self.gx, self.gy, a.size],
             'query': {'start': self.q_start, 'goal': self.q_goal, 'use_start': self.use_start,
                       'planner_id': a.planner_id, 'action': a.action}}
        t_trial0 = time.time()
        d, p = self.dist_robot()
        T['robot_pose'] = p
        T['robot_dist'] = None if d is None else round(d, 2)
        # 1) 주입: 잔상 scan (sentinel 자리는 지운다) → settle
        T['inject'] = self.ros.publish_scan(self.G.ghost_scan, a.inject_count, a.inject_interval)
        if T['inject'].get('skipped'):
            T['aborted'] = T['inject']['skipped']     # clock_young (precondition 뒤에 올 일은 거의 없다)
            return self._finish(T, t_trial0)
        T['settle'] = {'ghost': self.settle('ghost', T['inject'])}
        s1 = ss1 = None
        if self.snaps_min:
            T['snap_s1'] = 'skipped (snaps=min)'
            T['ghost_s1'] = None
        else:
            s1, ss1, i1 = self.snap_rois('s1')
            T['snap_s1'] = i1
            T['ghost_s1'] = ghost_stats(s1, self.base, self.gx, self.gy, self.core_half) if s1 else None
            T['sentinel_s1'] = self.sent_stats(ss1)
        # 2) release: sentinel 만 칠하는 scan → layer 의 마지막 관측이 잔상을 더는 갖지 않는다 → settle
        T['release'] = self.ros.publish_scan(self.G.release_scan, a.inject_count, a.inject_interval)
        if T['release'].get('skipped'):
            T['aborted'] = T['release']['skipped']
            return self._finish(T, t_trial0)
        ci, cr = T['inject'].get('clock_s'), T['release'].get('clock_s')
        T['ghost_to_release_sim_s'] = None if ci is None or cr is None else round(cr - ci, 3)
        T['settle']['release'] = self.settle('sentinel', T['release']) if self.G.sentinel_sq else {'seen': None}
        s2, ss2, i2 = self.snap_rois('s2')
        T['snap_s2'] = i2
        if s2 is None:
            T['aborted'] = 'snap_s2_failed'
            return self._finish(T, t_trial0)
        t_s2 = i2['t_req']
        T['ghost_s2'] = ghost_stats(s2, self.base, self.gx, self.gy, self.core_half)
        T['sentinel_s2'] = self.sent_stats(ss2)
        T['hd_tol_m'] = round(a.hd_cells * float(s2['res']), 4)
        if classify(T, a.disc_free_max, a.min_ghost_cells, True, self._min_sentinel()) not in ('pass_no_plan',):
            return self._finish(T, t_trial0)     # 잔상 없음·release 미확인 — clear·계획 안 함
        mask = ghost_mask(s2, self.base)                      # 판정용: 잔상 lethal 칸
        mask_ins = ghost_mask(s2, self.base, INSCRIBED)       # 참고: inflation 고리 포함
        cost_rois = {'ghost': s2, 'base': self.base}
        if self.base_plan is not None:
            pb = path_metrics(self.base_plan.get('path') or [], self.gx, self.gy, self.half, s2, mask, None, mask_ins)
            pb['ok'] = bool(self.base_plan.get('ok'))
            T['plan_base'] = pb
        # 3) 대조 계획 (잔상 있음)
        if not a.no_plan:
            c = self.ros.plan(self.q_start, self.q_goal, self.use_start, a.plan_timeout)
            c.update(path_metrics(c.get('path') or [], self.gx, self.gy, self.half, s2, mask, cost_rois, mask_ins))
            T['plan_ctrl'] = c
        # 4) 판 쪽 clear 가 S2 뒤에 있었나 (/rosout, 받는 데 조금 걸리니 잠깐 돌린다) · 로봇 정지
        self.idle(0.2)
        T['foreign_clears'] = count_clears(self.ros.rosout_since(t_s2 - 1.0), t_s2, time.time())
        if T['foreign_clears']:
            return self._finish(T, t_trial0)
        if not self.io.robot_still():
            T['aborted'] = 'robot_moving'
            return self._finish(T, t_trial0)
        # 5) clear → 곧바로 계획
        t_win = time.time() - 0.5
        cp = self.ros.clear_then_plan(kind, wait, self.q_start, self.q_goal, self.use_start, a.no_plan,
                                      self.master_snap, a.plan_timeout)
        imm = cp.pop('plan', None)
        msnap = cp.pop('msnap', None)
        T['clear'] = {k2: v for k2, v in cp.items()}
        T['clear']['service'] = FAST_SRV if kind == 'fast' else STD_SRV
        T['clear']['wait_ms'] = wait
        # 6) S3: clear 응답 + after 초
        t_ref = cp.get('t_clear_resp') or time.time()
        self.idle(max(0.0, t_ref + a.after_sec - time.time()))
        s3, ss3, i3 = self.snap_rois('s3')
        T['snap_s3'] = i3
        T['ghost_s3'] = ghost_stats(s3, self.base, self.gx, self.gy, self.core_half) if s3 else None
        T['sentinel_s3'] = self.sent_stats(ss3)      # clear 뒤 release 관측으로 다시 칠해졌나 (layer 살아 있음)
        cost_rois['after'] = s3
        if imm is not None:
            imm.update(path_metrics(imm.get('path') or [], self.gx, self.gy, self.half, s2, mask, cost_rois, mask_ins))
            T['plan_imm'] = imm
        if msnap is not None:
            mroi = extract_roi(msnap[0], msnap[1], self.gx, self.gy, self.roi_half)
            T['ghost_master_concurrent'] = ghost_stats(mroi, self.base, self.gx, self.gy, self.core_half) if mroi else None
            T['master_snap_t'] = msnap[2]
        # 7) 늦은 계획 (확실히 지워진 지도)
        if not a.no_plan:
            lp = self.ros.plan(self.q_start, self.q_goal, self.use_start, a.plan_timeout)
            lp.update(path_metrics(lp.get('path') or [], self.gx, self.gy, self.half, s2, mask, cost_rois, mask_ins))
            T['plan_late'] = lp
        self._path_compare(T, float(s2['res']))
        # 8) S4: S3 에 남은 칸이 있으면 clear 응답 + after + 2 s 쯤 다시 본다 → 없어졌으면 late_refresh, 남았으면 residual
        if _residual(T['ghost_s3']):
            self.idle(max(0.0, t_ref + a.after_sec + a.s4_extra_sec - time.time()))
            s4, ss4, i4 = self.snap_rois('s4')
            T['snap_s4'] = i4
            T['ghost_s4'] = ghost_stats(s4, self.base, self.gx, self.gy, self.core_half) if s4 else None
            T['sentinel_s4'] = self.sent_stats(ss4)
        # 9) 이 도구 clear 말고 다른 clear 가 그 뒤 (S3/S4 응답까지) 끼었나: 이 창의 clear 는 정확히 하나여야 한다
        #    [10-11 리뷰] 창 끝 = 마지막 스냅샷의 응답 시각 (S3 사본은 S3 지도에서 ~20 s 걸린다 — 그 사이 clear 도 결과를 바꾼다)
        self.idle(0.2)
        t_last = (T.get('snap_s4') or T.get('snap_s3') or {}).get('t_resp') or time.time()
        n_after = count_clears(self.ros.rosout_since(cp['t_clear_send'] - 1.0), cp['t_clear_send'] - 0.05, t_last)
        T['clears_after_send'] = n_after
        T['foreign_clears_after'] = max(0, n_after - 1)
        # 시각
        ro = parse_rosout(self.ros.rosout_since(t_win), t_win)
        T['rosout_parsed'] = ro
        T['rosout'] = [list(e) for e in self.ros.rosout_since(t_win)][:30]
        T['timing'] = self._timing(cp, imm, ro, T.get('plan_ctrl'), T.get('plan_late'))
        if a.dump_roi:
            self._dump(f't{k}', {'s1': s1, 's2': s2, 's3': s3})
        return self._finish(T, t_trial0)

    def _min_sentinel(self):
        return None if self.a.no_sentinel else self.a.min_sentinel_cells

    def _path_compare(self, T, res):
        imm, ctrl, late = T.get('plan_imm'), T.get('plan_ctrl'), T.get('plan_late')
        base = self.base_plan
        step = res / 2.0
        if imm and imm.get('ok'):
            if ctrl and ctrl.get('ok'):
                imm['hd_ctrl_m'] = hausdorff(imm.get('path'), ctrl.get('path'), step)
            if late and late.get('ok'):
                imm['hd_late_m'] = hausdorff(imm.get('path'), late.get('path'), step)
            if base and base.get('ok'):
                imm['hd_base_m'] = hausdorff(imm.get('path'), base.get('path'), step)
            imm['stale_center_hint'] = imm.get('min_dist_center', 0.0) > self.a.disc_free_max   # 보조 지표
        if ctrl and ctrl.get('ok') and late and late.get('ok'):
            T['hd_ctrl_late_m'] = hausdorff(ctrl.get('path'), late.get('path'), step)   # 판별력: 클수록 좋다
        if ctrl and ctrl.get('ok') and base and base.get('ok'):
            T['hd_ctrl_base_m'] = hausdorff(ctrl.get('path'), base.get('path'), step)

    @staticmethod
    def _timing(cp, imm, ro, ctrl, late):
        def ms(a_, b_):
            return None if a_ is None or b_ is None else round((a_ - b_) * 1000.0, 1)
        t = {'clear_rtt_ms': ms(cp.get('t_clear_resp'), cp.get('t_clear_send')),
             'fast_clear_total_ms': ro.get('fast_clear_total_ms'),
             'fast_clear_lock_wait_ms': ro.get('fast_clear_lock_wait_ms'),
             'cycle1_minus_clear_resp_ms': ms(ro.get('cycle1_stamp'), cp.get('t_clear_resp')),
             'planner_costmap_timeout_logs': ro.get('planner_costmap_timeout')}
        if imm:
            t['plan_send_minus_clear_resp_ms'] = ms(imm.get('t_send'), cp.get('t_clear_resp'))
            t['plan_send_minus_clear_send_ms'] = ms(imm.get('t_send'), cp.get('t_clear_send'))   # fast@MS 의 실제 간격
            t['plan_rtt_ms'] = ms(imm.get('t_result'), imm.get('t_send'))
            t['planning_time_ms'] = imm.get('planning_time_ms')
            t['plan_result_minus_cycle1_ms'] = ms(imm.get('t_result'), ro.get('cycle1_stamp'))
            if cp.get('t_clear_resp') is not None and imm.get('t_result') is not None:
                t['clear_resp_before_plan_result'] = cp['t_clear_resp'] <= imm['t_result']
        if ctrl:
            t['ctrl_planning_time_ms'] = ctrl.get('planning_time_ms')
        if late:
            t['late_planning_time_ms'] = late.get('planning_time_ms')
        return t

    def _finish(self, T, t0):
        T['trial_s'] = round(time.time() - t0, 2)
        T['verdict'] = classify(T, self.a.disc_free_max, self.a.min_ghost_cells, self.a.no_plan, self._min_sentinel())
        if T['verdict'] in ('late_refresh', 'residual') and not self.a.no_plan:
            T['plan_verdict'] = classify_plan(T, self.a.disc_free_max)   # 계획 부분만 (late 계획이 잔상 남은 지도일 수 있음)
        for k in ('plan_ctrl', 'plan_imm', 'plan_late'):
            if T.get(k) and T[k].get('path'):
                T[k]['path'] = [(round(x, 3), round(y, 3)) for x, y in downsample(T[k]['path'], self.a.max_path_pts)]
        self.rec(T)
        self.n_trials += 1
        return T

    def skip(self, why):
        if why != self._last_skip:        # 같은 이유가 이어지면 한 번만 남긴다
            d, p = self.dist_robot()
            self.rec({'kind': 'skip', 'why': why.split(' ')[0], 'detail': why, 'robot_pose': p})
            self._last_skip = why

    # ----- 주 흐름 -----
    def run(self):
        a = self.a
        err, warn, info = self.G.checks()
        if err and not a.force_geometry:
            self.rec({'kind': 'error', 'error': f'기하 점검 실패: {err}', 'checks': info, 'warnings': warn})
            return
        while not self.io.relay_ready() and self.left() > 0 and not self.stop:
            time.sleep(2.0)
        self.ros = Ros(a, self.G)
        try:
            self.ev_out = open(os.path.join(a.run_dir, f'{a.out_prefix}_rosout.jsonl'), 'a', buffering=1)
            self.ros.on_event = lambda e: self.ev_out.write(json.dumps(e, ensure_ascii=False) + '\n')
        except (OSError, AttributeError):
            self.ev_out = None
        need_clear = sorted({k for k, _ in self.modes})
        missing = self.ros.wait_ready(min(a.ready_timeout, max(1.0, self.left())), need_clear, not a.no_plan)
        self.rec({'kind': 'start', 'args': vars(a), 'modes': [mode_label(k, w) for k, w in self.modes],
                  'snap_src': self.ros.snap_src, 'missing': missing, 'real_publishers': self.ros.real_publishers,
                  'query_start': self.q_start, 'query_goal': self.q_goal, 'use_start': self.use_start,
                  'sensor_pose': self.G.pose, 'sentinel': self.G.sentinel_sq, 'clear_range': self.G.clear_range,
                  'ghost_scan': scan_brief(self.G.ghost_scan), 'release_scan': scan_brief(self.G.release_scan),
                  'checks': info, 'warnings': warn, 'errors': err})
        if missing and ('get_costmap' in missing or (not a.no_plan and 'planner_action' in missing)
                        or any(k in missing for k in need_clear)):
            self.rec({'kind': 'error', 'error': f'준비 안 됨: {missing}'})
            return
        if self.ros.real_publishers and not a.allow_real_publishers:
            # 진짜 publisher 가 있으면 그 scan 이 잔상을 지우거나 덮어써 release·sentinel 판정이 무너진다
            self.rec({'kind': 'error', 'error': f'{a.topic} 에 다른 publisher 가 있다: {self.ros.real_publishers}'})
            return
        if a.master_snap == 'on' or (a.master_snap == 'auto' and self.ros.get_cli['stock'].service_is_ready()):
            self.master_snap = True
        # baseline: 주입 전 (잔상·sentinel 없음) 스냅샷 + 잔상 없는 기준 계획
        while self.base is None and self.left() > 0 and not self.stop:
            why = self.take_baseline()
            if why is None:
                break
            if why == 'baseline_not_clean':
                self.rec({'kind': 'error', 'error': 'baseline 의 잔상·sentinel 자리에 이미 lethal 이 있다 '
                                                    '(이전 주입이 남은 stack — 새 판에서 돌릴 것)'})
                return
            self.base = None
            self.skip(f'baseline:{why}')
            self.idle(2.0)
        if self.base is None:
            self.rec({'kind': 'error', 'error': 'baseline 을 못 잡음'})
            return
        big = self.base['key'][0] * self.base['key'][1]
        if self.master_snap and a.master_snap == 'auto' and big > a.master_snap_max_cells:
            # 큰 지도에서는 stock get_costmap 이 지도 전체를 한 번 더 복사·전송한다 (lock 없이 — costmap_2d_publisher.cpp:268-298)
            self.master_snap = False
        if a.snaps == 'auto':
            self.snaps_min = big > a.snaps_min_cells     # S3 (2e8 셀) 는 사본이 200 MB → 시행당 스냅샷을 줄인다
        self.rec({'kind': 'snap_plan', 'map_cells': big, 'snaps': 'min' if self.snaps_min else 'full',
                  'master_snap': self.master_snap})
        while self.left() > 0 and not self.stop and (a.trials <= 0 or self.n_trials < a.trials):
            why = self.precondition()
            if why:
                if why == 'no_time':
                    break
                self.skip(why)
                self.idle(2.0)
                continue
            self._last_skip = None
            self.run_trial()
            self.idle(a.trial_gap)
        self.rec({'kind': 'end', 'trials': self.n_trials, 'left_s': round(self.left(), 1),
                  'bt_clear_timeouts': dict(getattr(self.ros, 'bt_clear_timeouts', None) or {}) if self.ros else None,
                  'rosout_counters': dict(getattr(self.ros, 'rosout_counters', None) or {}) if self.ros else None,
                  'scans_published': getattr(self.ros, 'n_scans', None)})

    def close(self):
        s = summarize(self.records)
        with open(os.path.join(self.a.run_dir, f'{self.a.out_prefix}_summary.json'), 'w') as f:
            json.dump(s, f, ensure_ascii=False, indent=1)
        txt = format_summary(s)
        with open(os.path.join(self.a.run_dir, f'{self.a.out_prefix}_summary.txt'), 'w') as f:
            f.write(txt + '\n')
        print(txt, flush=True)
        if self.ros:
            self.ros.shutdown()
        if self.ev_out:
            self.ev_out.close()
        self.out.close()


def build_parser():
    ap = argparse.ArgumentParser(description='global costmap 잔상 clear + 즉시 계획 시험 — 가짜 센서 주입 (GHOST_CLEAR_TEST.md)')
    ap.add_argument('--run-dir', help='판 폴더 (relay.log = stack 기동 표시, poses.log = 로봇 자세)')
    ap.add_argument('--robot', default='r1')
    # 잔상·가짜 센서 기하 (grid34 기본값: GHOST_CLEAR_TEST.md 2-1)
    ap.add_argument('--ghost', nargs=2, type=float, default=(-10.5, 3.6), metavar=('X', 'Y'),
                    help='잔상 정사각형 중심 (map). 기본 = H1 통로 V2·V3 사이, 로봇 S 에서 7.1 m')
    ap.add_argument('--size', type=float, default=0.3, help='잔상 정사각형 한 변 (m)')
    ap.add_argument('--topic', default=GHOST_TOPIC, help=f'가짜 LaserScan 토픽 (global {GHOST_LAYER} layer 가 구독)')
    ap.add_argument('--sensor-frame', default='ghost_sensor')
    ap.add_argument('--parent-frame', default='map', help='static TF 부모 (global costmap global_frame)')
    ap.add_argument('--sensor', nargs=2, type=float, default=(-10.5, 1.5), metavar=('X', 'Y'),
                    help='ghost_sensor 원점 (map). 기본 = 잔상 남쪽 건물 block 안쪽 (잔상까지 2.1 m). yaw 는 잔상 쪽')
    ap.add_argument('--sensor-z', type=float, default=0.3, help='ghost_sensor 높이 (점 높이 = 이 값)')
    ap.add_argument('--sentinel', nargs=2, type=float, default=(-10.5, 2.0), metavar=('X', 'Y'),
                    help='release scan 이 칠하는 sentinel 정사각형 중심 — block 안쪽 빈 칸 (경로가 못 가는 곳)')
    ap.add_argument('--sentinel-size', type=float, default=0.2)
    ap.add_argument('--no-sentinel', action='store_true', help='release = 빈 scan (확인 불가, 권하지 않음)')
    ap.add_argument('--obstacle-max-range', type=float, default=OBSTACLE_MAX, help='그 layer source 의 값 (점검용)')
    ap.add_argument('--raytrace-max-range', type=float, default=RAYTRACE_MAX, help='그 layer source 의 값 (점검용)')
    ap.add_argument('--min-height', type=float, default=0.0)
    ap.add_argument('--max-height', type=float, default=2.0)
    ap.add_argument('--clear-range', type=float, default=None,
                    help='잔상 scan 이 sentinel 쪽에 쏘는 지우기 전용 빔 길이 (기본 = (obstacle_max + raytrace_max) / 2)')
    ap.add_argument('--point-step', type=float, default=0.01, help='채움 점 간격 (m) — 칸 (0.03·0.05) 보다 작게')
    ap.add_argument('--inject-count', type=int, default=3, help='scan 마다 몇 번 낼지')
    ap.add_argument('--inject-interval', type=float, default=0.25)
    ap.add_argument('--settle-sec', type=float, default=1.5, help='주입·release 뒤 update cycle (5 Hz) 을 기다릴 최소 시간')
    ap.add_argument('--settle-confirm-sec', type=float, default=3.0,
                    help='settle 뒤 diff_publisher update 에 그 칸 LETHAL 이 올 때까지 더 기다릴 최대 초 (0 = 확인 안 함). '
                         '못 받아도 진행하고 settle.<ghost|release>.seen false 로 남긴다')
    ap.add_argument('--stamp-age', type=float, default=30.0,
                    help='scan stamp = 최신 /clock − 이 초. local costmap (odom, map→odom 동적 TF 10 s 캐시) 은 못 바꿔 버리고, '
                         'global (map←ghost_sensor static) 은 받는다. 0 = 지금 시각')
    ap.add_argument('--allow-real-publishers', action='store_true', help='토픽에 다른 publisher 가 있어도 진행')
    ap.add_argument('--force-geometry', action='store_true', help='기하 점검 오류가 있어도 진행')
    ap.add_argument('--robot-xy', nargs=2, type=float, default=GRID34_S, metavar=('X', 'Y'),
                    help='(dry-run 점검용) 로봇 자리. 실행 때는 poses.log')
    # 계획
    ap.add_argument('--axis-deg', type=float, default=0.0, help='계획 직선 방향 (잔상 중심을 지난다)')
    ap.add_argument('--query-half', type=float, default=2.5, help='시작·목표 = 잔상 중심 ∓ 이 거리 (m)')
    ap.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'), help='계획 시작 직접 지정')
    ap.add_argument('--goal', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'), help='계획 목표 직접 지정')
    ap.add_argument('--use-robot-start', action='store_true',
                    help='use_start false (로봇 자세에서 계획). 로봇 자리→목표 경로가 잔상을 지나야 판별된다')
    ap.add_argument('--planner-id', default='GridBased')
    ap.add_argument('--action', choices=('to_pose', 'through_poses'), default='to_pose')
    ap.add_argument('--modes', default='fast', help='시행마다 돌아가며: fast | fast@MS | standard | standard@MS (쉼표)')
    ap.add_argument('--standard', action='store_true', help='= --modes standard (표준 clear_entirely_global_costmap)')
    ap.add_argument('--no-plan', action='store_true', help='계획 없이 clear·스냅샷만')
    # 진행
    ap.add_argument('--trials', type=int, default=0, help='0 = timeout 까지')
    ap.add_argument('--timeout', type=float, default=1800.0, help='전체 시간 (s). 판 길이보다 짧게')
    ap.add_argument('--trial-gap', type=float, default=5.0, help='시행 사이 쉬는 초')
    ap.add_argument('--trial-budget', type=float, default=90.0, help='남은 시간이 이보다 적으면 새 시행을 시작하지 않는다')
    ap.add_argument('--ready-timeout', type=float, default=600.0)
    ap.add_argument('--far-m', type=float, default=6.0, help='로봇-잔상 중심 최소 거리 (로봇 /scan raytrace 5.0 m 밖)')
    ap.add_argument('--after-sec', type=float, default=0.5, help='clear 응답 뒤 S3 스냅샷까지')
    ap.add_argument('--s4-extra-sec', type=float, default=2.0,
                    help='S3 에 잔상이 남았으면 clear 응답 + after + 이 초에 S4 → 사라졌으면 late_refresh, 남았으면 residual')
    ap.add_argument('--snaps', choices=('auto', 'full', 'min'), default='auto',
                    help='full = baseline·S1·S2·S3(·S4), min = S1 생략. auto = 지도가 --snaps-min-cells 초과면 min')
    ap.add_argument('--snaps-min-cells', type=float, default=2e7, help='--snaps auto 기준 (S3 2e8 셀은 min, S2 5e7 셀도 min)')
    ap.add_argument('--hd-cells', type=float, default=2.0,
                    help='stale 판정: 즉시↔대조 Hausdorff ≤ 이 셀 수 × res 이고 즉시↔잔상 없는 경로는 그보다 멀다')
    ap.add_argument('--min-ghost-cells', type=int, default=9, help='잔상이 있다고 볼 core lethal 증가 칸 수')
    ap.add_argument('--min-sentinel-cells', type=int, default=4, help='release 확인: sentinel core lethal 증가 칸 수')
    ap.add_argument('--core-margin', type=float, default=0.15, help='core = 정사각형 ± 이 여유')
    ap.add_argument('--roi-margin', type=float, default=0.9, help='ROI = 정사각형 ± 이 여유 (inflation 0.61 + 셀)')
    ap.add_argument('--disc-free-max', type=float, default=0.30,
                    help='보조 지표만: 즉시 경로가 잔상 중심에서 이 거리 밖이면 plan_imm.stale_center_hint (판정에는 안 씀)')
    ap.add_argument('--costmap-service', choices=('auto', 'diff', 'stock'), default='auto')
    ap.add_argument('--master-snap', choices=('auto', 'on', 'off'), default='auto',
                    help='계획과 동시에 stock get_costmap (lock 없이 master 복사 — 참고값만, 판정에 안 씀) — auto 는 작은 지도만')
    ap.add_argument('--master-snap-max-cells', type=float, default=2e6)
    ap.add_argument('--plan-timeout', type=float, default=30.0)
    ap.add_argument('--snap-timeout', type=float, default=60.0)
    ap.add_argument('--max-path-pts', type=int, default=200)
    ap.add_argument('--dump-roi', action='store_true', help='ROI 배열을 npz 로 남김')
    ap.add_argument('--out-prefix', default='ghost_clear')
    ap.add_argument('--dry-run', action='store_true', help='ROS 없이 인자·기하·scan 만 점검')
    ap.add_argument('--summarize', metavar='JSONL', help='기록 파일로 요약만 다시')
    return ap


def main(argv=None):
    ap = build_parser()
    a = ap.parse_args(argv)
    try:
        modes = [('standard', None)] if a.standard else parse_modes(a.modes)
    except ValueError as e:
        ap.error(str(e))
    if a.summarize:
        recs = []
        with open(a.summarize) as f:
            for ln in f:
                ln = ln.strip()
                if ln:
                    try:
                        recs.append(json.loads(ln))
                    except ValueError:
                        pass
        s = summarize(recs)
        print(format_summary(s))
        return 0
    if a.size <= 0 or a.sentinel_size <= 0 or a.point_step <= 0 or a.inject_count < 1:
        ap.error('--size, --sentinel-size, --point-step 는 양수, --inject-count 는 1 이상')
    if a.dry_run:
        try:
            rep = dry_run_report(a, modes)
        except ValueError as e:
            ap.error(f'기하: {e}')
        print(json.dumps(rep, ensure_ascii=False, indent=1))
        return 0
    if not a.run_dir:
        ap.error('--run-dir 가 필요하다 (또는 --dry-run / --summarize)')
    os.makedirs(a.run_dir, exist_ok=True)
    try:
        r = Runner(a, modes)
    except ValueError as e:
        ap.error(f'기하: {e}')

    def _sig(*_):
        r.stop = True
    signal.signal(signal.SIGTERM, _sig)
    signal.signal(signal.SIGINT, _sig)
    try:
        r.run()
    except Exception as e:      # 기록은 남기고 끝낸다
        import traceback
        r.rec({'kind': 'error', 'error': repr(e), 'tb': traceback.format_exc()[-2000:]})
    finally:
        r.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
