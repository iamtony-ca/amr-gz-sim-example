# -*- coding: utf-8 -*-
"""[10-11 ghost clear] ghost_clear_test.py 의 ROS 없는 부분 단위 시험 (가짜 센서 주입 설계).

    cd bigmap_1009 && PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider test_ghost_clear_test.py
"""
import collections
import json
import math
import os
import sys
import time
import types

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ghost_clear_test as g  # noqa: E402


def _args(*extra):
    return g.build_parser().parse_args(['--dry-run', *extra])


# ---------------------------------------------------------------- 모드·인자
def test_parse_mode():
    assert g.parse_mode('fast') == ('fast', None)
    assert g.parse_mode(' standard ') == ('standard', None)
    assert g.parse_mode('fast@20') == ('fast', 20.0)
    assert g.parse_mode('standard@0') == ('standard', 0.0)
    for bad in ('slow', 'fast@-1', 'fast@x', 'fast@nan'):
        with pytest.raises(ValueError):
            g.parse_mode(bad)
    assert g.parse_modes('fast,fast@20,,standard') == [('fast', None), ('fast', 20.0), ('standard', None)]
    with pytest.raises(ValueError):
        g.parse_modes(' , ')
    assert g.mode_label('fast', None) == 'fast' and g.mode_label('fast', 20.0) == 'fast@20'


def test_parser_defaults_and_standard_flag(capsys):
    a = _args('--standard')
    assert a.standard and tuple(a.ghost) == (-10.5, 3.6) and a.size == 0.3 and a.planner_id == 'GridBased'
    assert a.topic == '/scan_zed_objects_front' and a.sensor_frame == 'ghost_sensor' and a.parent_frame == 'map'
    assert g.main(['--dry-run', '--standard']) == 0
    rep = json.loads(capsys.readouterr().out)
    assert rep['modes'] == ['standard'] and rep['errors'] == [] and rep['warnings'] == []
    assert g.main(['--dry-run', '--modes', 'fast,fast@20,fast@0,standard']) == 0
    rep = json.loads(capsys.readouterr().out)
    assert rep['modes'] == ['fast', 'fast@20', 'fast@0', 'standard']
    # 계획 파일의 #bg 인자 그대로
    for extra in (['--modes', 'fast@3,fast@5,fast@20,fast,fast@3,fast@5,fast@0,standard'],
                  ['--modes', 'fast@20,fast,fast@20,fast@0', '--snaps', 'min', '--snap-timeout', '120', '--timeout', '2340'],
                  ['--modes', 'fast@20,fast,fast@20,fast@0', '--snaps', 'min', '--action', 'through_poses',
                   '--planner-id', 'RecoveryGridBased1']):
        assert g.main(['--dry-run', *extra]) == 0
        rep = json.loads(capsys.readouterr().out)
        assert rep['errors'] == [] and rep['warnings'] == []
    for bad in (['--modes', 'bogus'], ['--size', '0'], ['--inject-count', '0'],
                ['--sensor', '-10.5', '3.6']):                   # 센서가 잔상 안 → 기하 오류
        with pytest.raises(SystemExit):
            g.main(['--dry-run', *bad])
    with pytest.raises(SystemExit):
        g.main([])                               # --run-dir 없음


def test_dry_run_geometry_default():
    rep = g.dry_run_report(_args(), g.parse_modes('fast'))
    assert rep['query_start'] == [-13.0, 3.6, 0.0] and rep['query_goal'] == [-8.0, 3.6, 0.0]
    c = rep['checks']
    assert c['straight_line_dist_to_ghost_center'] == 0.0 and c['release_rays_through_ghost'] == 0
    assert c['robot_dist_to_ghost'] > 6.0                       # 로봇 S 는 /scan raytrace 5 m 밖
    assert c['ghost_range_m'][1] < g.OBSTACLE_MAX and c['sentinel_range_m'][1] < c['ghost_range_m'][0]
    assert c['ghost_sentinel_gap_m'] > 0.9 and c['sentinel_to_query_m'] >= 1.0
    for res in (0.03, 0.05):
        for k in ('ghost', 'sentinel'):
            f = c[f'{k}_fill@{res}']
            assert f['coverage'] == 1.0 and f['stray_cells'] == 0
    assert rep['static_tf']['yaw_deg'] == 90.0 and rep['static_tf']['xyz'] == [-10.5, 1.5, 0.3]
    assert rep['use_start'] is True and rep['errors'] == [] and rep['warnings'] == []


def test_dry_run_warnings_and_errors():
    rep = g.dry_run_report(_args('--use-robot-start', '--start', '-15', '4.6', '0', '--goal', '-6', '4.6', '0',
                                 '--robot-xy', '-12', '3.6'), g.parse_modes('fast'))
    w = ' '.join(rep['warnings'])
    assert '지나지 않는다' in w and 'use_start false' in w and 'far_m' in w
    # 센서를 멀리 → 잔상이 obstacle_max_range 밖
    rep = g.dry_run_report(_args('--sensor', '-10.5', '0.0'), g.parse_modes('fast'))
    assert any('obstacle_max_range' in e for e in rep['errors'])
    # sentinel 을 잔상 뒤 (센서→sentinel 빔이 잔상을 지난다)
    rep = g.dry_run_report(_args('--sentinel', '-10.5', '4.3'), g.parse_modes('fast'))
    assert any('release scan' in e for e in rep['errors'])
    # 센서 높이가 높이 필터 밖
    rep = g.dry_run_report(_args('--sensor-z', '2.5'), g.parse_modes('fast'))
    assert any('sensor_z' in e for e in rep['errors'])
    rep = g.dry_run_report(_args('--no-sentinel'), g.parse_modes('fast'))
    assert any('--no-sentinel' in w for w in rep['warnings']) and rep['release_scan']['n_mark'] == 0


# ---------------------------------------------------------------- 기하 (TF·빔)
def test_query_endpoints_and_distances():
    s, e = g.query_endpoints(-12.6, 3.6, 0.0, 2.5)
    assert s == pytest.approx((-15.1, 3.6, 0.0)) and e == pytest.approx((-10.1, 3.6, 0.0))
    s, e = g.query_endpoints(0.0, 0.0, 90.0, 1.0)
    assert s[:2] == pytest.approx((0.0, -1.0)) and e[:2] == pytest.approx((0.0, 1.0)) and s[2] == pytest.approx(math.pi / 2)
    assert g.point_seg_dist(0, 1, -1, 0, 1, 0) == pytest.approx(1.0)
    assert g.point_seg_dist(3, 0, -1, 0, 1, 0) == pytest.approx(2.0)
    assert g.point_rect_dist(0.1, 0.1, 0, 0, 0.3, 0.3) == 0.0
    assert g.point_rect_dist(1.0, 0.0, 0, 0, 0.3, 0.3) == pytest.approx(0.7)
    assert g.rect_rect_gap((0, 0, 0.1), (1, 0, 0.2)) == pytest.approx(0.7)
    assert g.rect_rect_gap((0, 0, 0.5), (0.5, 0.5, 0.2)) == 0.0


def test_tf_math_roundtrip():
    for yaw in (0.0, 0.7, math.pi / 2, -2.5, math.pi):
        q = g.yaw_to_quat(yaw)
        assert sum(v * v for v in q) == pytest.approx(1.0)
        assert g.wrap(g.quat_to_yaw(q) - yaw) == pytest.approx(0.0, abs=1e-12)
    pose = (-10.5, 1.5, math.pi / 2)
    # 센서 frame 의 +x (1 m 앞) = map 의 +y 쪽
    assert g.sensor_to_world(1.0, 0.0, pose) == pytest.approx((-10.5, 2.5))
    assert g.sensor_to_world(0.0, 1.0, pose) == pytest.approx((-11.5, 1.5))         # +y (왼쪽) = map -x
    for p in ((-10.4, 3.7), (3.0, -2.0), (-10.5, 1.5)):
        assert g.sensor_to_world(*g.world_to_sensor(*p, pose), pose) == pytest.approx(p)
    t, q = g.static_tf(pose, 0.3)
    assert t == (-10.5, 1.5, 0.3) and q == pytest.approx((0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
    assert g.sensor_pose_toward(-10.5, 1.5, -10.5, 3.6) == pytest.approx((-10.5, 1.5, math.pi / 2))


def test_ray_square_and_window():
    assert g.ray_square_interval(0, 0, 0.0, 2.0, 0.0, 0.5) == pytest.approx((1.5, 2.5))
    assert g.ray_square_interval(0, 0, math.pi, 2.0, 0.0, 0.5) is None            # 뒤쪽
    assert g.ray_square_interval(0, 0, math.pi / 2, 2.0, 0.0, 0.5) is None        # 옆
    t = g.ray_square_interval(0, 0, math.atan2(0.5, 2.0), 2.0, 0.0, 0.5)         # 모서리 근처
    assert t is not None and t[0] <= t[1]
    assert g.ray_square_interval(2.0, 0.0, 0.3, 2.0, 0.0, 0.5)[0] == 0.0         # 안에서 출발
    a0, a1, rmin, rmax = g.square_window((0.0, 0.0, 0.0), 2.0, 0.0, 0.5)
    assert a0 == pytest.approx(-math.atan2(0.5, 1.5)) and a1 == pytest.approx(math.atan2(0.5, 1.5))
    assert rmin == pytest.approx(math.hypot(1.5, 0.5)) and rmax == pytest.approx(math.hypot(2.5, 0.5))
    with pytest.raises(ValueError):
        g.square_window((2.0, 0.0, 0.0), 2.0, 0.0, 0.5)                          # 센서가 안
    with pytest.raises(ValueError):
        g.square_window((0.0, 0.0, math.pi), 2.0, 0.0, 0.5)                      # 뒤쪽 (±π 넘김)


@pytest.mark.parametrize('res', [0.03, 0.05])
def test_fill_scan_marks_exactly_the_square(res):
    G = g.Geometry(_args())
    sc = G.ghost_scan
    # 메시지 필드는 float32 로 반올림된 값이어야 받는 쪽 각도와 같다
    for k in ('angle_min', 'angle_increment', 'angle_max', 'range_max'):
        assert sc[k] == float(np.float32(sc[k]))
    assert all((not math.isfinite(r)) or r == float(np.float32(r)) for r in sc['ranges'])
    assert sc['angle_max'] == pytest.approx(sc['angle_min'] + (sc['n_beams'] - 1) * sc['angle_increment'], abs=1e-6)
    pts = g.scan_points(sc, G.pose)
    marks = [p for p in pts if p[2] < g.OBSTACLE_MAX]
    clears = [p for p in pts if p[2] >= g.OBSTACLE_MAX]
    assert len(marks) == sc['n_mark'] and len(clears) == sc['n_clear'] > 0
    # 표시 점은 모두 정사각형 안 (margin 안쪽), 지우기 빔은 표시 범위 밖·raytrace 범위 안
    gx, gy, h = G.ghost_sq
    assert all(abs(x - gx) <= h and abs(y - gy) <= h for x, y, _ in marks)
    assert all(g.OBSTACLE_MAX < r <= g.RAYTRACE_MAX for _, _, r in clears)
    cov, stray, n = g.fill_coverage(sc, G.pose, G.ghost_sq, g.OBSTACLE_MAX, res)
    assert cov == 1.0 and stray == 0
    # release scan: sentinel 만, 모든 빔이 잔상 앞에서 끝난다 (잔상을 지우지 않는다)
    rel = g.scan_points(G.release_scan, G.pose)
    sx, sy, sh = G.sentinel_sq
    assert rel and all(abs(x - sx) <= sh and abs(y - sy) <= sh for x, y, _ in rel)
    assert g.rays_hit_square(G.release_scan, G.pose, G.ghost_sq) == 0
    cov, stray, _ = g.fill_coverage(G.release_scan, G.pose, G.sentinel_sq, g.OBSTACLE_MAX, res)
    assert cov == 1.0 and stray == 0


def test_fill_scan_other_orientations():
    # 비스듬한 센서, 다른 크기 — 채움은 기하와 무관하게 돼야 한다
    for sensor, sq in (((0.0, 0.0), (1.2, 0.9, 0.2)), ((5.0, 5.0), (3.4, 6.1, 0.15)), ((0.0, 0.0), (-2.0, 0.1, 0.25))):
        pose = g.sensor_pose_toward(sensor[0], sensor[1], sq[0], sq[1])
        sc = g.build_fill_scan(pose, sq, 0.01)
        for res in (0.03, 0.05):
            cov, stray, _ = g.fill_coverage(sc, pose, sq, 3.0, res)
            assert cov == 1.0 and stray == 0, (sensor, sq, res, cov, stray)
    with pytest.raises(ValueError):
        g.build_fill_scan((0, 0, 0), (1.0, 0.0, 0.1), clear=(1.0, 1.0, 0.1))            # clear_range 없음
    with pytest.raises(ValueError):
        g.build_fill_scan((0, 0, 0), (1.0, 0.0, 0.004), margin=0.005)                    # margin > half


class _LayerModel:
    """nav2 ObstacleLayer 흉내 (obstacle_layer.cpp updateBounds): 마지막 관측 하나 (persistence 0) 를 매 cycle
    raytrace 로 지운 뒤 (끝 칸 포함, raytrace_max 까지) obstacle_max 안 점을 LETHAL 로 칠한다. reset 은 char map 만 비운다."""

    def __init__(self, res, ox=-20.05, oy=-6.05, obstacle_max=g.OBSTACLE_MAX, raytrace_max=g.RAYTRACE_MAX):
        self.res, self.ox, self.oy = res, ox, oy
        self.omax, self.rmax = obstacle_max, raytrace_max
        self.cells = set()
        self.latest = None

    def cell(self, x, y):
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def receive(self, scan, pose):
        self.latest = (scan, pose)

    def cycle(self):
        if self.latest is None:
            return
        scan, pose = self.latest
        pts = g.scan_points(scan, pose)
        for x, y, r in pts:
            L = min(r, self.rmax)
            n = max(1, int(L / (self.res / 4)))
            for k in range(n + 1):
                t = L * k / n
                self.cells.discard(self.cell(pose[0] + (x - pose[0]) * t / r, pose[1] + (y - pose[1]) * t / r))
        for x, y, r in pts:
            if r < self.omax:
                self.cells.add(self.cell(x, y))

    def reset(self):
        self.cells.clear()


@pytest.mark.parametrize('res', [0.03, 0.05])
def test_layer_model_inject_release_clear(res):
    """설계 전체를 layer 흉내로: 주입 → 잔상 칠함 / release → 잔상 그대로 + sentinel / clear → 잔상 사라짐, sentinel 다시."""
    G = g.Geometry(_args())
    L = _LayerModel(res)
    ghost = g.square_cells(*G.ghost_sq, res, L.ox, L.oy)
    sent = g.square_cells(*G.sentinel_sq, res, L.ox, L.oy)
    L.receive(G.ghost_scan, G.pose)
    L.cycle()
    assert ghost <= L.cells and not (sent & L.cells)
    L.receive(G.release_scan, G.pose)
    for _ in range(3):
        L.cycle()
    assert ghost <= L.cells and sent <= L.cells            # 잔상은 char map 에 남고 sentinel 이 보인다
    L.reset()
    L.cycle()
    assert not (ghost & L.cells) and sent <= L.cells       # clear 뒤: 잔상 0, sentinel 은 release 관측으로 다시 (layer 살아 있음)
    # 다음 시행: 잔상 scan 이 sentinel 을 지운다 (S1 에서 sentinel 이 없어야 다음 release 를 확인할 수 있다)
    L.receive(G.ghost_scan, G.pose)
    L.cycle()
    assert ghost <= L.cells and not (sent & L.cells)
    # release 없이 clear 하면 잔상은 다음 cycle 에 다시 칠해진다 → release 가 필요한 이유 (residual 거짓 양성)
    L.reset()
    L.cycle()
    assert ghost <= L.cells


# ---------------------------------------------------------------- ROI·통계
def test_world_to_cell_roi_bounds():
    assert g.world_to_cell(0.0, 0.0, -1.0, -1.0, 0.5) == (2, 2)
    assert g.world_to_cell(-1.01, 0.0, -1.0, -1.0, 0.5) == (-1, 2)
    assert g.roi_bounds(1.0, 1.0, 0.25, 0.0, 0.0, 0.1, 100, 100) == (7, 13, 7, 13)
    assert g.roi_bounds(0.0, 0.0, 0.25, 0.0, 0.0, 0.1, 100, 100) == (0, 3, 0, 3)
    assert g.roi_bounds(-5.0, -5.0, 0.25, 0.0, 0.0, 0.1, 100, 100) is None


def test_densify_downsample():
    d = g.densify([(0, 0), (1, 0)], 0.25)
    assert len(d) == 5 and d[0] == (0, 0) and d[-1] == pytest.approx((1.0, 0.0))
    assert g.densify([], 0.1) == [] and g.densify([(0, 0)], 0.1) == [(0, 0)]
    p = [(i, 0) for i in range(1000)]
    ds = g.downsample(p, 200)
    assert len(ds) == 200 and ds[0] == p[0] and ds[-1] == p[-1]


RES = 0.05
META = {'sx': 200, 'sy': 120, 'res': RES, 'ox': -5.0, 'oy': -3.0}
GX, GY, HALF = 0.0, 0.0, 0.15


def _map(ghost=False, wall=True):
    a = np.zeros((META['sy'], META['sx']), dtype=np.uint8)
    if wall:
        a[int((1.5 - META['oy']) / RES):, :] = 254
    if ghost:
        i0, i1 = int((GX - HALF - META['ox']) / RES), int((GX + HALF - META['ox']) / RES)
        j0, j1 = int((GY - HALF - META['oy']) / RES), int((GY + HALF - META['oy']) / RES)
        a[j0 - 7:j1 + 8, i0 - 7:i1 + 8] = np.maximum(a[j0 - 7:j1 + 8, i0 - 7:i1 + 8], 253)
        a[j0:j1 + 1, i0:i1 + 1] = 254
    return a.reshape(-1)


def _roi(flat):
    return g.extract_roi(flat, META, GX, GY, HALF + 0.9)


def test_ghost_stats_mask_path_metrics():
    base, ghost = _roi(_map()), _roi(_map(ghost=True))
    s = g.ghost_stats(ghost, base, GX, GY, HALF + 0.15)
    assert s['lethal_excess_core'] >= 25 and s['inscribed_excess_roi'] > s['lethal_excess_roi'] and s['lowered_cells'] == 0
    c = g.ghost_stats(_roi(_map()), base, GX, GY, HALF + 0.15)
    assert c['lethal_excess_roi'] == 0 and c['inscribed_excess_roi'] == 0
    m = g.ghost_mask(ghost, base)                         # 판정용 = 잔상 lethal 칸만
    mi = g.ghost_mask(ghost, base, g.INSCRIBED)           # 참고 = inflation 고리 포함
    assert m.sum() == s['lethal_excess_roi'] and mi.sum() == s['inscribed_excess_roi'] and mi.sum() > m.sum()
    other = g.extract_roi(_map(ghost=True), dict(META, ox=-5.05), GX, GY, HALF + 0.9)
    assert g.ghost_stats(other, base, GX, GY, 0.3) == {'meta_mismatch': True} and g.ghost_mask(other, base) is None
    straight = [(-2.0, 0.0), (2.0, 0.0)]
    detour = [(-2.0, 0.0), (-1.2, 0.0), (-0.8, -1.0), (0.8, -1.0), (1.2, 0.0), (2.0, 0.0)]
    ms = g.path_metrics(straight, GX, GY, HALF, ghost, m, {'ghost': ghost, 'after': base}, mi)
    md = g.path_metrics(detour, GX, GY, HALF, ghost, m, {'ghost': ghost}, mi)
    assert ms['n_in_ghost_cells'] > 0 and ms['max_cost_ghost'] == 254 and ms['max_cost_after'] == 0
    assert ms['n_in_ghost_ins_cells'] > ms['n_in_ghost_cells']
    assert md['n_in_ghost_cells'] == 0 and md['n_in_ghost_ins_cells'] == 0 and md['min_dist_center'] >= 0.9
    # [10-11 리뷰] inflation 고리만 스치는 경로 (잔상 있는 지도에서도 가능한 좁은 우회로) 는 잔상 칸을 지난 것이 아니다
    skirt = [(-2.0, HALF + 0.2), (2.0, HALF + 0.2)]
    mk = g.path_metrics(skirt, GX, GY, HALF, ghost, m, None, mi)
    assert mk['n_in_ghost_cells'] == 0 and mk['n_in_ghost_ins_cells'] > 0
    assert 'n_in_ghost_ins_cells' not in g.path_metrics(straight, GX, GY, HALF, ghost, m)
    assert g.path_metrics([], GX, GY, HALF) == {'n': 0}
    assert g.roi_cost(ghost, 50.0, 50.0) is None


def test_hausdorff():
    a = [(0.0, 0.0), (2.0, 0.0)]
    assert g.hausdorff(a, a) == 0.0
    assert abs(g.hausdorff(a, [(0.0, 0.1), (2.0, 0.1)]) - 0.1) < 1e-6
    assert abs(g.hausdorff(a, [(0.0, 0.0), (0.8, 0.0), (1.0, 0.5), (1.2, 0.0), (2.0, 0.0)]) - 0.5) < 0.02
    assert g.hausdorff([], a) is None and g.hausdorff(a, None) is None
    long_p = [(0.01 * k, 0.0) for k in range(3000)]
    assert g.hausdorff(long_p, [(0.0, 0.0), (29.99, 0.0)], 0.01) < 0.011


# ---------------------------------------------------------------- 판정
def _trial(**kw):
    t = {'ghost_s1': {'lethal_excess_core': 30}, 'ghost_s2': {'lethal_excess_core': 30},
         'sentinel_s2': {'lethal_excess_core': 9},
         'ghost_s3': {'lethal_excess_roi': 0, 'inscribed_excess_roi': 0},
         'plan_ctrl': {'ok': True, 'n_in_ghost_cells': 0, 'min_dist_center': 0.8},
         'plan_imm': {'ok': True, 'n_in_ghost_cells': 9, 'min_dist_center': 0.02},
         'plan_late': {'ok': True, 'n_in_ghost_cells': 9, 'min_dist_center': 0.02},
         'foreign_clears': 0, 'foreign_clears_after': 0, 'hd_tol_m': 0.1}
    for k, v in kw.items():
        if v is None:
            t.pop(k, None)
        elif isinstance(v, dict) and isinstance(t.get(k), dict):
            t[k] = dict(t[k], **v)
        else:
            t[k] = v
    return t


def test_classify():
    C = lambda t, **kw: g.classify(t, min_ghost=9, min_sentinel=4, **kw)     # noqa: E731
    assert C(_trial()) == 'pass'
    stale_imm = {'n_in_ghost_cells': 0, 'min_dist_center': 0.8, 'hd_ctrl_m': 0.03, 'hd_late_m': 0.7}
    assert C(_trial(plan_imm=stale_imm)) == 'stale'
    assert C(_trial(plan_imm=dict(stale_imm, min_dist_center=0.1))) == 'stale'
    assert C(_trial(plan_imm=dict(stale_imm, hd_ctrl_m=0.4))) == 'ambiguous'
    assert C(_trial(plan_imm=dict(stale_imm, hd_late_m=0.05))) == 'ambiguous'
    assert C(_trial(plan_imm=stale_imm, plan_ctrl={'ok': False, 'error_code': 208})) == 'ambiguous'
    # 늦은 계획이 실패하면 baseline 계획 (잔상 없음) 이 기준
    base = {'ok': True, 'n_in_ghost_cells': 7}
    assert C(_trial(plan_late={'ok': False}, plan_base=base)) == 'pass'
    assert C(_trial(plan_late={'ok': False}, plan_base=base, plan_imm=dict(stale_imm, hd_base_m=0.6))) == 'stale'
    assert C(_trial(plan_late={'ok': False})) == 'invalid_late_plan_failed'
    assert C(_trial(plan_late={'ok': False}, plan_base={'ok': True, 'n_in_ghost_cells': 0})) == 'invalid_not_discriminating'
    # residual / late_refresh
    assert C(_trial(ghost_s3={'lethal_excess_roi': 3})) == 'residual'
    assert C(_trial(ghost_s3={'lethal_excess_roi': 3}, ghost_s4={'lethal_excess_roi': 0, 'inscribed_excess_roi': 0})) == 'late_refresh'
    assert C(_trial(ghost_s3={'lethal_excess_roi': 3}, ghost_s4={'meta_mismatch': True})) == 'invalid_meta_changed'
    assert g.classify_plan(_trial(ghost_s3={'lethal_excess_roi': 3})) == 'pass'
    # 즉시 계획 실패
    assert C(_trial(plan_imm={'ok': False, 'error_code': 207}, timing={'planner_costmap_timeout_logs': 1})) == 'plan_failed_timeout'
    assert C(_trial(plan_imm={'ok': False, 'error_code': 307})) == 'plan_failed_timeout'
    assert C(_trial(plan_imm={'ok': False, 'error_code': 208}, plan_ctrl={'ok': False, 'error_code': 208})) == 'stale_fail'
    assert C(_trial(plan_imm={'ok': False, 'error_code': 208})) == 'plan_failed'
    # 주입·release·판 쪽 clear
    assert C(_trial(ghost_s1={'lethal_excess_core': 0}, ghost_s2={'lethal_excess_core': 2})) == 'invalid_no_ghost'
    assert C(_trial(ghost_s1=None, ghost_s2={'lethal_excess_core': 0})) == 'invalid_no_ghost'      # snaps=min
    assert C(_trial(ghost_s2={'lethal_excess_core': 1})) == 'invalid_ghost_not_persistent'
    assert C(_trial(sentinel_s2={'lethal_excess_core': 0})) == 'invalid_release_unconfirmed'
    assert C(_trial(sentinel_s2=None)) == 'invalid_release_unconfirmed'
    assert g.classify(_trial(sentinel_s2=None), min_ghost=9, min_sentinel=None) == 'pass'           # --no-sentinel
    assert C(_trial(foreign_clears=1)) == 'invalid_foreign_clear'
    assert C(_trial(foreign_clears_after=1)) == 'invalid_foreign_clear'
    assert C(_trial(plan_late={'n_in_ghost_cells': 0})) == 'invalid_not_discriminating'
    assert C(_trial(plan_ctrl={'n_in_ghost_cells': 4})) == 'anomaly_ctrl_through_ghost'
    # 고리만 스친 대조 계획 (n_in_ghost_ins_cells > 0, lethal 칸 0) 은 anomaly 가 아니다
    assert C(_trial(plan_ctrl={'n_in_ghost_cells': 0, 'n_in_ghost_ins_cells': 3})) == 'pass'
    assert C(_trial(plan_ctrl={'ok': False, 'n_in_ghost_cells': 0})) == 'pass'
    assert C(_trial(aborted='robot_moving')) == 'aborted'
    assert C(_trial(plan_ctrl=None, plan_imm=None, plan_late=None), no_plan=True) == 'pass_no_plan'
    assert C(_trial(ghost_s3={'lethal_excess_roi': 1}), no_plan=True) == 'residual'
    assert set(g.VERDICTS) >= {'pass', 'stale', 'stale_fail', 'residual', 'late_refresh', 'invalid_release_unconfirmed',
                               'invalid_foreign_clear'}


def test_count_clears():
    ents = [(10.0, 'global_costmap.global_costmap', 20, '[10-10 W1-5] fast_clear clear: layer 6 개 ... 합계 1.0 ms'),
            (10.1, 'global_costmap.global_costmap', 20, '[10-10 W1-5] fast_clear clear 뒤 cycle 1: 다시 계산한 창'),
            (11.0, 'global_costmap.global_costmap', 20, 'Received request to clear entirely the global_costmap'),
            (12.0, 'planner_server', 30, 'Costmap timed out waiting for update')]
    assert g.count_clears(ents, 0, 100) == 2 and g.count_clears(ents, 10.05, 100) == 1 and g.count_clears(ents, 11.5, 100) == 0
    assert not g.is_clear_log('Received request to clear entirely the local_costmap')
    # [10-11 리뷰] global ClearCostmapExceptRegion 도 먼 잔상을 지운다 → foreign clear 로 센다
    assert g.is_clear_log('Received request to clear except a region the global_costmap')
    assert not g.is_clear_log('Received request to clear except a region the local_costmap')
    ents.append((13.0, 'global_costmap.global_costmap', 20, 'Received request to clear except a region the global_costmap'))
    assert g.count_clears(ents, 12.5, 100) == 1


def test_scan_stamp_ns():
    S = 1_000_000_000
    assert g.scan_stamp_ns(100 * S, 0, 30.0) == (70 * S, 'clock')
    assert g.scan_stamp_ns(None, 100 * S, 30.0) == (70 * S, 'wall')
    # [10-11 리뷰] /clock 이 stamp_age (+1 s) 보다 어리면 0 으로 자르지 않고 None (tf2 time 0 = latest → local 이 받는다)
    assert g.scan_stamp_ns(20 * S, 0, 30.0) is None and g.scan_stamp_ns(int(30.5 * S), 0, 30.0) is None
    assert g.scan_stamp_ns(31 * S, 0, 30.0) == (1 * S, 'clock')
    assert g.scan_stamp_ns(0, 0, 0.0) == (0, 'clock')                     # stamp_age 0 = 지금 시각 그대로
    young = types.SimpleNamespace(clock_ns=10 * S, a=types.SimpleNamespace(stamp_age=30.0))
    assert g.Ros.clock_young(young) and not g.Ros.clock_young(types.SimpleNamespace(clock_ns=None, a=young.a))
    assert not g.Ros.clock_young(types.SimpleNamespace(clock_ns=100 * S, a=young.a))


def test_update_watch():
    meta = {'sx': 400, 'sy': 260, 'res': 0.05, 'ox': -20.05, 'oy': -6.05}
    rect = g.cell_rect(-10.5, 3.6, 0.15, meta)
    i0, i1, j0, j1 = rect
    assert (i1 - i0, j1 - j0) in ((6, 6), (7, 7), (6, 7), (7, 6))
    data = np.zeros((20, 30), dtype=np.uint8)
    data[5, 5] = g.LETHAL                                  # 칸 (i0 - 5 + 5, j0 - 5 + 5) = (i0, j0)
    assert g.update_lethal_in(i0 - 5, j0 - 5, 30, 20, data.reshape(-1).tobytes(), rect) == 1
    assert g.update_lethal_in(i1, j0, 30, 20, data.reshape(-1).tobytes(), rect) == 0      # 겹치지 않음
    assert g.update_lethal_in(i0, j0, 30, 20, b'', rect) == 0 and g.update_lethal_in(i0, j0, 3, 3, b'\xfe' * 9, None) == 0
    # Ros._on_update / wait_update (ROS 없이 self 흉내)
    fake = types.SimpleNamespace(watch={}, upd_seen={}, n_updates=0, upd_sub=object(), t_created=time.time(),
                                 exe=types.SimpleNamespace(spin_once=lambda timeout_sec=0: time.sleep(0.001)))
    g.Ros.set_watch(fake, meta, {'ghost': (-10.5, 3.6, 0.15), 'sentinel': None})
    assert fake.watch == {'ghost': rect}
    t0 = time.time()
    upd = types.SimpleNamespace(x=i0 - 5, y=j0 - 5, size_x=30, size_y=20, data=data.reshape(-1).tobytes())
    assert g.Ros.wait_update(fake, 'sentinel', t0, 0.01) == {'seen': None}
    r = g.Ros.wait_update(fake, 'ghost', t0, 0.02)
    assert r['seen'] is False
    g.Ros._on_update(fake, upd)
    r = g.Ros.wait_update(fake, 'ghost', t0, 0.02)
    assert r['seen'] is True and r['after_pub_ms'] >= 0 and fake.n_updates == 1
    assert g.Ros.wait_update(fake, 'ghost', time.time() + 1.0, 0.01)['seen'] is False     # 그 뒤에 온 update 만 센다
    fake.n_updates, fake.t_created = 0, time.time() - 60.0
    assert g.Ros.wait_update(fake, 'ghost', time.time(), 5.0) == {'seen': None, 'why': 'no_updates'}


def test_summarize_and_format():
    recs = [{'kind': 'baseline'}, {'kind': 'skip', 'why': 'robot_moving'}, {'kind': 'skip', 'why': 'robot_moving'},
            {'kind': 'trial', 'mode': 'fast', 'verdict': 'pass', 'plan_imm': {'error_code': 0},
             'timing': {'clear_rtt_ms': 1.5, 'planning_time_ms': 180.0, 'clear_resp_before_plan_result': True}},
            {'kind': 'trial', 'mode': 'fast', 'verdict': 'pass', 'plan_imm': {'error_code': 0},
             'timing': {'clear_rtt_ms': 2.5, 'planning_time_ms': 120.0, 'clear_resp_before_plan_result': True}},
            {'kind': 'trial', 'mode': 'fast@20', 'verdict': 'stale', 'plan_imm': {'error_code': 0}, 'timing': {}},
            {'kind': 'trial', 'mode': 'standard', 'verdict': 'invalid_foreign_clear'},
            {'kind': 'end', 'bt_clear_timeouts': {}, 'rosout_counters': {'local_ghost_sensor_info': 3}}]
    s = g.summarize(recs)
    assert s['trials'] == 4 and s['overall'] == {'pass': 2, 'stale': 1, 'invalid_foreign_clear': 1}
    assert s['skips'] == {'robot_moving': 2} and s['rosout_counters'] == {'local_ghost_sensor_info': 3}
    f = s['modes']['fast']
    assert f['timing']['clear_rtt_ms'] == {'n': 2, 'min': 1.5, 'median': 2.0, 'max': 2.5}
    txt = g.format_summary(s)
    assert '[fast] n=2' in txt and '건너뜀' in txt and '가짜 센서' in txt
    assert g.summarize([])['trials'] == 0


# ---------------------------------------------------------------- 로그 파싱
def test_rosout_events_and_counters():
    m = g._BT_TIMEOUT_RE.search('Node timed out while executing service call to /global_costmap/fast_clear/clear_entirely.')
    assert m and m.group(1) == '/global_costmap/fast_clear/clear_entirely'
    evs = []
    fake = types.SimpleNamespace(rosout=collections.deque(), bt_clear_timeouts=collections.Counter(),
                                 rosout_counters=collections.Counter(), on_event=evs.append,
                                 a=types.SimpleNamespace(sensor_frame='ghost_sensor'))

    def msg(name, text, st=None):
        st = time.time() if st is None else st
        return types.SimpleNamespace(name=name, msg=text, level=30,
                                     stamp=types.SimpleNamespace(sec=int(st), nanosec=int((st % 1) * 1e9)))
    bt = 'bt_navigator_navigate_through_poses_rclcpp_node'
    g.Ros._on_rosout(fake, msg(bt, 'Node timed out while executing service call to /local_costmap/clear_entirely_local_costmap.'))
    g.Ros._on_rosout(fake, msg(bt, "####### planner_id: 'RecoveryGridBased1'"))
    g.Ros._on_rosout(fake, msg('global_costmap.global_costmap', '[10-10 W1-5] fast_clear clear: ... 합계 221.4 ms'))
    g.Ros._on_rosout(fake, msg('global_costmap.global_costmap', 'Received request to clear entirely the global_costmap'))
    g.Ros._on_rosout(fake, msg('planner_server', 'Costmap timed out waiting for update', st=1.0))   # sim time → 받은 시각
    g.Ros._on_rosout(fake, msg('local_costmap.local_costmap',
                               "Message Filter dropping message: frame 'ghost_sensor' at time 100.0 for reason 'old'"))
    g.Ros._on_rosout(fake, msg('local_costmap.local_costmap', 'Sensor origin at (-10.50, 1.50) is out of map bounds'))
    g.Ros._on_rosout(fake, msg('global_costmap.global_costmap', "TF Exception ... frame: ghost_sensor"))
    g.Ros._on_rosout(fake, msg('controller_server', 'x'))
    assert dict(fake.bt_clear_timeouts) == {'/local_costmap/clear_entirely_local_costmap': 1}
    assert [e['ev'] for e in evs] == ['bt_service_timeout', 'bt', 'costmap', 'costmap', 'costmap', 'ghost_sensor']
    assert dict(fake.rosout_counters) == {'local_ghost_sensor_info': 1, 'local_origin_out_of_bounds': 1,
                                          'global_ghost_sensor_msg': 1}
    assert len(fake.rosout) == 4 and abs(fake.rosout[2][0] - time.time()) < 5


def test_parse_pose_lines():
    lines = ['18:53:10.672 r1 -17.600 4.000 -0.0', '18:53:10.672 r2 1 2 0', 'garbage', '18:53:11.172 r1 -17.5 3.9 1.0',
             '18:53:11.172 r1 x y 0']
    assert g.parse_pose_lines(lines) == [(-17.6, 4.0), (-17.5, 3.9)]


def test_parse_rosout():
    t0 = 1000.0
    ents = [
        (999.0, 'global_costmap.global_costmap', 20, '[10-10 W1-5] fast_clear clear: 지난 것 합계 9.9 ms'),
        (1000.1, 'global_costmap.global_costmap', 20,
         '[10-10 W1-5] fast_clear clear: layer 6 개 reset ... | scan 0.1 ms, reset 0.2 ms, lock 대기 3.4 ms, 합계 4.0 ms'),
        (1000.2, 'global_costmap.global_costmap', 20, '[10-10 W1-5] fast_clear clear 뒤 cycle 1: 다시 계산한 창 [0,10)x[0,10)'),
        (1000.5, 'planner_server', 30, 'Costmap timed out waiting for update'),
    ]
    r = g.parse_rosout(ents, t0)
    assert r['fast_clear_total_ms'] == 4.0 and r['fast_clear_lock_wait_ms'] == 3.4
    assert r['cycle1_stamp'] == 1000.2 and r['planner_costmap_timeout'] == 1
    assert g.parse_rosout([], t0)['cycle1_stamp'] is None


def test_runio_poses(tmp_path):
    io = g.RunIO(str(tmp_path), 'r1')
    assert io.robot_pose() is None and io.robot_still() is False and not io.relay_ready()
    with open(tmp_path / 'poses.log', 'w') as f:
        f.write('header-partial\n')
        for k in range(10):
            f.write(f'00:00:{k:02d}.000 r1 -17.600 4.0{k % 2} 0.0\n')
    assert io.robot_pose() in ((-17.6, 4.01), (-17.6, 4.0))
    assert io.robot_still(tol=0.05) and not io.robot_still(tol=0.001)


def test_summarize_cli(tmp_path, capsys):
    p = tmp_path / 'ghost_clear.jsonl'
    p.write_text(json.dumps({'kind': 'trial', 'mode': 'fast', 'verdict': 'pass', 'timing': {}}) + '\nnot json\n')
    assert g.main(['--summarize', str(p)]) == 0
    assert '시행 1 회' in capsys.readouterr().out


# ---------------------------------------------------------------- Runner 흐름 (가짜 costmap·planner, 가짜 판 폴더)
class _World:
    """가짜 global costmap: 벽 baseline + zed layer 흉내 (_LayerModel) + inflation 흉내 (inscribed 반경 0.35 m 를 253)."""
    META = {'sx': 400, 'sy': 260, 'res': 0.05, 'ox': -20.05, 'oy': -6.05}

    def __init__(self):
        m = self.META
        self.layer = _LayerModel(m['res'], m['ox'], m['oy'])
        self.base = np.zeros((m['sy'], m['sx']), dtype=np.uint8)
        self.base[int((4.95 - m['oy']) / m['res']):, :] = 254       # H1 북쪽 벽
        self.master = self.base.copy()
        self.drop_release = False
        self.cycles = 0

    def cycle(self):
        self.layer.cycle()
        a = self.base.copy()
        r = int(math.ceil(0.35 / self.META['res']))
        for i, j in self.layer.cells:
            a[max(0, j - r):j + r + 1, max(0, i - r):i + r + 1] = np.maximum(a[max(0, j - r):j + r + 1, max(0, i - r):i + r + 1], 253)
        for i, j in self.layer.cells:
            a[j, i] = 254
        self.master = a
        self.cycles += 1

    def blocked(self):
        """계획 직선 (y=3.6) 이 253 이상 칸을 지나나."""
        m = self.META
        j = int((3.6 - m['oy']) / m['res'])
        i0, i1 = int((-13.0 - m['ox']) / m['res']), int((-8.0 - m['ox']) / m['res'])
        return bool((self.master[j, i0:i1 + 1] >= 253).any())


class _FakeRos:
    W = None
    rosout_extra = []

    def __init__(self, a, geom):
        self.a, self.G = a, geom
        self.snap_src = 'diff'
        self.get_cli = {'stock': type('C', (), {'service_is_ready': lambda s: True})()}
        self.real_publishers = []
        self.bt_clear_timeouts = collections.Counter()
        self.rosout_counters = collections.Counter()
        self.n_scans = 0
        self.clear_log = []

    def wait_ready(self, *args):
        return []

    def spin_for(self, sec):
        self.W.cycle()
        time.sleep(min(sec, 0.01))

    def rosout_since(self, t0):
        ents = [e() if callable(e) else e for e in self.rosout_extra]
        return [e for e in ents if e[0] >= t0]

    def publish_scan(self, scan, count, interval):
        self.n_scans += count
        if not (self.W.drop_release and scan is self.G.release_scan):
            self.W.layer.receive(scan, self.G.pose)
        return {'t_pub': [time.time()] * count, 'stamp_src': 'clock', 'stamp_s': 100.0}

    def snapshot(self, src=None, timeout=60.0):
        self.W.cycle()
        t = time.time()
        return self.W.master.reshape(-1).copy(), dict(self.W.META), t, t + 0.001

    def _plan(self):
        t = time.time()
        if self.W.blocked():      # 잔상이 막는다 → 북쪽으로 돌아감
            path = [(-13.0, 3.6), (-11.8, 3.6), (-11.3, 4.5), (-9.7, 4.5), (-9.2, 3.6), (-8.0, 3.6)]
        else:
            path = [(-13.0 + 0.1 * k, 3.6) for k in range(51)]
        return {'ok': True, 'status': 4, 'error_code': 0, 'planning_time_ms': 5.0, 'path': path,
                't_send': t, 't_accept': t, 't_result': t + 0.005, 'wall_ms': 5.0}

    def plan(self, start, goal, use_start, timeout=30.0):
        self.W.cycle()            # planner_server waitForCostmap + master lock → 최신 cycle 뒤
        return self._plan()

    def clear_then_plan(self, kind, wait_ms, start, goal, use_start, no_plan, master_snap, timeout=30.0):
        t = time.time()
        self.clear_log.append((kind, wait_ms))
        out = {'t_clear_send': t, 't_clear_resp': t + 0.002, 'clear_ok': True}
        if wait_ms == 0 and not no_plan:          # 응답·다음 cycle 전에 계획 → 아직 잔상 (stale 흉내)
            out['plan'] = self._plan()
            self.W.layer.reset()
        else:
            self.W.layer.reset()
            if not no_plan:
                self.W.cycle()
                out['plan'] = self._plan()
        out['clear_done_before_plan_send'] = wait_ms != 0
        return out

    def shutdown(self):
        pass


def _setup_run(tmp_path, robot_xy=(-17.6, 4.0)):
    d = str(tmp_path)
    with open(os.path.join(d, 'poses.log'), 'w') as f:
        for k in range(20):
            f.write(f'00:00:{k:02d}.000 r1 {robot_xy[0]:.3f} {robot_xy[1]:.3f} 0.0\n')
    open(os.path.join(d, 'relay.log'), 'w').write('[t] relay start\n')
    return d


def _run(d, monkeypatch, extra, world=None):
    W = world or _World()
    _FakeRos.W = W
    monkeypatch.setattr(g, 'Ros', _FakeRos)
    a = g.build_parser().parse_args(['--run-dir', d, '--timeout', '60', '--settle-sec', '0.01', '--inject-interval', '0',
                                     '--after-sec', '0.01', '--s4-extra-sec', '0.05', '--trial-gap', '0',
                                     '--trial-budget', '0', '--master-snap', 'off', *extra])
    r = g.Runner(a, [('standard', None)] if a.standard else g.parse_modes(a.modes))
    try:
        r.run()
    finally:
        r.close()
    recs = [json.loads(ln) for ln in open(os.path.join(d, 'ghost_clear.jsonl'))]
    return W, r, recs, [x for x in recs if x['kind'] == 'trial']


def test_runner_offline(tmp_path, monkeypatch):
    d = _setup_run(tmp_path)
    W, r, recs, trials = _run(d, monkeypatch, ['--modes', 'fast,fast@0,standard,fast@20', '--trials', '4'])
    assert [x['mode'] for x in trials] == ['fast', 'fast@0', 'standard', 'fast@20']
    v = {x['mode']: x['verdict'] for x in trials}
    assert v == {'fast': 'pass', 'fast@0': 'stale', 'standard': 'pass', 'fast@20': 'pass'}, v
    t0 = trials[0]
    assert t0['ghost_s1']['lethal_excess_core'] >= 25 and t0['ghost_s2']['lethal_excess_core'] >= 25
    assert t0['sentinel_s1']['lethal_excess_core'] == 0 and t0['sentinel_s2']['lethal_excess_core'] >= 9
    assert t0['ghost_s3']['lethal_excess_roi'] == 0 and t0['sentinel_s3']['lethal_excess_core'] >= 9
    assert t0['plan_ctrl']['n_in_ghost_cells'] == 0 and t0['plan_imm']['n_in_ghost_cells'] > 0
    assert t0['plan_base']['n_in_ghost_cells'] > 0 and t0['foreign_clears'] == 0
    assert t0['inject']['stamp_src'] == 'clock' and len(t0['plan_imm']['path']) <= 200
    st = next(x for x in trials if x['mode'] == 'fast@0')
    assert st['plan_imm']['hd_ctrl_m'] <= st['hd_tol_m'] < st['plan_imm']['hd_late_m'] and st['hd_ctrl_base_m'] > 0.5
    # 다음 시행의 S1 에서 sentinel 이 지워져 있다 (잔상 scan 의 지우기 빔)
    assert all(x['sentinel_s1']['lethal_excess_core'] == 0 for x in trials)
    b = next(x for x in recs if x['kind'] == 'baseline')
    assert b['core_lethal'] == 0 and b['sentinel_core_lethal'] == 0 and b['plan_base']['ok']
    sp = next(x for x in recs if x['kind'] == 'snap_plan')
    assert sp['snaps'] == 'full' and sp['map_cells'] == 400 * 260
    start = next(x for x in recs if x['kind'] == 'start')
    assert start['errors'] == [] and start['real_publishers'] == []
    assert recs[-1]['kind'] == 'end' and recs[-1]['trials'] == 4
    s = json.load(open(os.path.join(d, 'ghost_clear_summary.json')))
    assert s['overall'] == {'pass': 3, 'stale': 1}


def test_runner_release_lost_and_foreign_clear(tmp_path, monkeypatch):
    # release 가 안 들어가면 (마지막 관측 = 잔상) sentinel 이 안 보여 시행을 무효로 한다 — clear 하지 않는다
    os.makedirs(tmp_path / 'a')
    d = _setup_run(tmp_path / 'a')
    W = _World()
    W.drop_release = True
    _, r, recs, trials = _run(d, monkeypatch, ['--trials', '2'], world=W)
    assert [x['verdict'] for x in trials] == ['invalid_release_unconfirmed'] * 2
    assert all('clear' not in x for x in trials) and r.ros.clear_log == []
    # S2 뒤에 판 쪽 clear 가 있으면 invalid_foreign_clear
    os.makedirs(tmp_path / 'b')
    d = _setup_run(tmp_path / 'b')
    _FakeRos.rosout_extra = [lambda: (time.time() - 0.01, 'global_costmap.global_costmap', 20,
                                      '[10-10 W1-5] fast_clear clear: layer 6 개 ... 합계 0.2 ms')]   # 늘 '방금' 있었던 clear
    try:
        _, r, recs, trials = _run(d, monkeypatch, ['--trials', '1'])
    finally:
        _FakeRos.rosout_extra = []
    assert trials[0]['verdict'] == 'invalid_foreign_clear' and trials[0]['foreign_clears'] == 1


def test_runner_skips_when_robot_near(tmp_path, monkeypatch):
    d = _setup_run(tmp_path, robot_xy=(-11.0, 3.6))       # 잔상 0.5 m 옆
    _, r, recs, trials = _run(d, monkeypatch, ['--trials', '1', '--timeout', '3'])
    assert trials == [] and any(x['kind'] == 'skip' and x['why'] == 'baseline:robot_near' for x in recs)
    assert sum(1 for x in recs if x['kind'] == 'skip') == 1          # 같은 이유는 한 번만
    assert any(x['kind'] == 'error' and 'baseline' in x['error'] for x in recs)


def test_runner_refuses_real_publisher_and_dirty_baseline(tmp_path, monkeypatch):
    os.makedirs(tmp_path / 'a')
    d = _setup_run(tmp_path / 'a')

    class _Pub(_FakeRos):
        def __init__(self, a, geom):
            super().__init__(a, geom)
            self.real_publishers = ['/zed_box_to_laser']
    _Pub.W = _World()
    monkeypatch.setattr(g, 'Ros', _Pub)
    a = g.build_parser().parse_args(['--run-dir', d, '--timeout', '5'])
    r = g.Runner(a, g.parse_modes(a.modes))
    try:
        r.run()
    finally:
        r.close()
    assert r.n_trials == 0 and any('다른 publisher' in x.get('error', '') for x in r.records)
    # 잔상 자리에 이미 lethal 이 있는 stack (이전 주입이 남음) → baseline_not_clean
    os.makedirs(tmp_path / 'b')
    d = _setup_run(tmp_path / 'b')
    W = _World()
    W.layer.receive(g.Geometry(a).ghost_scan, g.Geometry(a).pose)
    _, r, recs, trials = _run(d, monkeypatch, ['--trials', '1'], world=W)
    assert trials == [] and any('이미 lethal' in x.get('error', '') for x in recs)


class _ConfirmRos(_FakeRos):
    """diff update 확인 (wait_update) 과 /clock 나이 (clock_young) 를 흉내. 처음 young_calls 번은 sim 시각이 어리다."""
    young_calls = 0
    lose = ()

    def __init__(self, a, geom):
        super().__init__(a, geom)
        self.watch_meta = None
        self.waits = []
        self._young = type(self).young_calls

    def clock_young(self):
        if self._young > 0:
            self._young -= 1
            return True
        return False

    def set_watch(self, meta, squares):
        self.watch_meta = (meta, squares)

    def wait_update(self, which, t_since, timeout):
        self.waits.append(which)
        if which in self.lose:
            return {'seen': False, 'waited_ms': timeout * 1000.0}
        return {'seen': True, 'after_pub_ms': 1.0}


def test_runner_settle_confirm_and_clock_young(tmp_path, monkeypatch):
    os.makedirs(tmp_path / 'a')
    d = _setup_run(tmp_path / 'a')
    _ConfirmRos.W = _World()
    _ConfirmRos.young_calls, _ConfirmRos.lose = 2, ('sentinel',)
    monkeypatch.setattr(g, 'Ros', _ConfirmRos)
    a = g.build_parser().parse_args(['--run-dir', d, '--timeout', '60', '--settle-sec', '0.01', '--inject-interval', '0',
                                     '--after-sec', '0.01', '--s4-extra-sec', '0.05', '--trial-gap', '0',
                                     '--trial-budget', '0', '--master-snap', 'off', '--trials', '2',
                                     '--settle-confirm-sec', '0.01'])
    r = g.Runner(a, g.parse_modes(a.modes))
    try:
        r.run()
    finally:
        r.close()
    recs = r.records
    trials = [x for x in recs if x['kind'] == 'trial']
    # 처음 두 번은 sim 시각이 어려 baseline 을 미룬다 (skip clock_young 한 번만 기록), 그 뒤 시행
    assert [x['why'] for x in recs if x['kind'] == 'skip'] == ['baseline:clock_young']
    assert len(trials) == 2 and all(x['verdict'] == 'pass' for x in trials)
    meta, squares = r.ros.watch_meta
    assert meta['res'] == 0.05 and squares['ghost'] == r.G.ghost_sq and squares['sentinel'] == r.G.sentinel_sq
    assert r.ros.waits == ['ghost', 'sentinel'] * 2
    t0 = trials[0]
    assert t0['settle']['ghost']['seen'] is True and t0['settle']['release']['seen'] is False
    assert t0['ghost_to_release_sim_s'] is None            # 가짜 publish_scan 은 clock_s 를 안 준다
    s = json.load(open(os.path.join(d, 'ghost_clear_summary.json')))
    assert s['modes']['fast']['settle_unconfirmed'] == {'ghost': 0, 'release': 2}
    assert 'settle 확인 못 함' in open(os.path.join(d, 'ghost_clear_summary.txt')).read()
    _ConfirmRos.young_calls, _ConfirmRos.lose = 0, ()


def test_runner_aborts_when_inject_skipped(tmp_path, monkeypatch):
    class _Young(_FakeRos):
        def publish_scan(self, scan, count, interval):
            return {'t_pub': [], 'skipped': 'clock_young'}
    _Young.W = _World()
    d = _setup_run(tmp_path)
    monkeypatch.setattr(g, 'Ros', _Young)
    a = g.build_parser().parse_args(['--run-dir', d, '--timeout', '30', '--settle-sec', '0.01', '--trial-gap', '0',
                                     '--trial-budget', '0', '--master-snap', 'off', '--trials', '1'])
    r = g.Runner(a, g.parse_modes(a.modes))
    try:
        r.run()
    finally:
        r.close()
    t = [x for x in r.records if x['kind'] == 'trial']
    assert len(t) == 1 and t[0]['aborted'] == 'clock_young' and t[0]['verdict'] == 'aborted' and r.ros.clear_log == []
