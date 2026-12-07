"""[11-03 CORNER S1] corner_geom 단위 시험 — 합성 지도·궤적 (gz·ROS 불필요). 실제 지도 시험은 파일이 없으면 건너뛴다."""
import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import corner_geom as G  # noqa: E402

RES = 0.05
OX, OY = -8.05, 0.05


def _fill(occ, x0, x1, y0, y1):
    ix0, ix1 = int(round((x0 - OX) / RES)), int(round((x1 - OX) / RES))
    iy0, iy1 = int(round((y0 - OY) / RES)), int(round((y1 - OY) / RES))
    occ[iy0:iy1, ix0:ix1] = True


# grid34 의 H1→V4 코너만 떼어 낸 합성 지도 (벽 두께 0.15, 설계값과 같은 좌표)
WALLS = {
    'h1_south': (-7.1, -3.9, 2.95, 3.1),
    'v4_west': (-4.05, -3.9, 0.9, 3.1),
    'h1_north': (-8.0, -1.0, 4.9, 5.05),
    'v4_east': (-2.1, -1.95, 0.9, 4.9),
}


def corner_map(shift=(0.0, 0.0)):
    occ = np.zeros((int(round(5.5 / RES)), int(round(7.5 / RES))), bool)
    for x0, x1, y0, y1 in WALLS.values():
        _fill(occ, x0 + shift[0], x1 + shift[0], y0 + shift[1], y1 + shift[1])
    return G.GridMap(occ, RES, OX, OY)


SDF = """<?xml version="1.0"?>
<sdf version="1.6" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="headless" default="true"/>
  <world name="w">
    <model name='ground_plane'><static>1</static><link name='link'>
      <collision name='collision'><geometry><plane><normal>0 0 1</normal></plane></geometry></collision></link></model>
{models}
  </world>
</sdf>"""


def sdf_text():
    ms = []
    for n, (x0, x1, y0, y1) in WALLS.items():
        ms.append(f"<model name='{n}'><static>1</static><pose>{(x0 + x1) / 2} {(y0 + y1) / 2} 0.5 0 0 0</pose>"
                  f"<link name='link'><collision name='c'><geometry><box><size>{x1 - x0} {y1 - y0} 1.0</size></box>"
                  f"</geometry></collision></link></model>")
    return SDF.format(models='\n'.join(ms))


# ---------------------------------------------------------------- 지도 읽기·ray-cast
def test_load_pgm_orientation_and_scale(tmp_path):
    img = np.full((4, 6), 254, np.uint8)
    img[0, 5] = 0                 # pgm 맨 위 행 = 가장 큰 y
    img[3, 0] = 95                # keepout 값 95 → scale 62
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# c\n6 4\n255\n' + img.tobytes())
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\nnegate: 0\n'
                                     'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    gm = G.GridMap.load(str(tmp_path / 'm.yaml'))
    assert gm.occ_at(1.55, 2.35) and not gm.occ_at(1.05, 2.05)
    (tmp_path / 'k.yaml').write_text('image: m.pgm\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\nnegate: 0\nmode: scale\n'
                                     'occupied_thresh: 0.99\nfree_thresh: 0.01\n')
    k = G.GridMap.load(str(tmp_path / 'k.yaml'))
    assert k.val_at(1.05, 2.05) == 62 and k.val_at(1.25, 2.05) == 0 and k.val_at(1.55, 2.35) == 100


def test_raycast_exact_distance():
    gm = corner_map()
    assert abs(gm.raycast(-5.0, 3.6, -math.pi / 2) - 0.5) < 1e-9          # H1 남벽 면 3.1
    assert abs(gm.raycast(-3.4, 2.0, math.pi) - 0.5) < 1e-9               # V4 서벽 면 -3.9
    d = gm.raycast(-5.0, 3.6, -math.pi / 4)
    assert abs(d - 0.5 * math.sqrt(2)) < 1e-9
    assert gm.raycast(-5.0, 3.6, -math.pi / 2, rmax=0.4) is None
    assert G.GridMap(np.zeros((10, 10), bool), RES, 0, 0).raycast(0.2, 0.2, 0.3) is None    # 지도 밖은 None


# ---------------------------------------------------------------- (1) 코너 확인
def test_corner_check_synthetic_matches_design():
    r = G.corner_check(corner_map(), G.sdf_walls_from_text(sdf_text()))
    assert r['mismatch'] == []
    assert r['C_map'] == pytest.approx((-3.9, 3.1)) and r['C_sdf'] == pytest.approx((-3.9, 3.1))
    assert r['C_walls'] == ['h1_south', 'v4_west']
    assert all(v == pytest.approx(0.0) for v in r['cell_phase_of_design_faces'].values())


def test_corner_check_reports_shifted_map():
    r = G.corner_check(corner_map(shift=(0.05, 0.0)), None)
    assert any(m.startswith('V4_west') for m in r['mismatch'])
    assert r['C_map'] == pytest.approx((-3.85, 3.1))


def test_sdf_parse_xacro_namespace(tmp_path):
    p = tmp_path / 'w.sdf'
    p.write_text(sdf_text())
    ws = G.sdf_walls(str(p))
    assert sorted(w['name'] for w in ws) == sorted(WALLS)
    f = G.corner_faces_sdf(ws)
    assert f['H1_south_wall_end_x'] == pytest.approx(-3.9) and f['V4_west_wall_end_y'] == pytest.approx(3.1)


# ---------------------------------------------------------------- (2) 가림
def test_pexit_hidden_from_lane_until_near_corner():
    gm = corner_map()
    post = G.exit_post(2.7, 0.10)
    assert post['x'] + 0.05 == pytest.approx(-3.4 - 0.315 - 0.04)
    ap = G.at_plan(gm, post)
    assert not ap['visible'] and not ap['marked_lt3']
    rows = G.visibility_profile(gm, G.lane_poses(-8.0), post)
    s = G.occl_summary(rows)
    assert -4.5 < s['first_visible']['robot_x'] < -3.9                   # 설계: 앞 라이다가 x ≈ −4.0 을 지날 때, 약 1 m
    assert s['first_front']['robot_x'] == s['first_visible']['robot_x']
    assert s['first_marked_lt3'] is not None and s['first_marked_lt3']['d_centre'] < 1.3
    # 같은 기둥을 SDF 벽으로 가려도 같은 결과
    rows2 = G.visibility_profile(gm, G.lane_poses(-8.0), post, walls=[w['poly'] for w in G.sdf_walls_from_text(sdf_text())])
    assert abs(G.occl_summary(rows2)['first_visible']['robot_x'] - s['first_visible']['robot_x']) <= 0.05 + 1e-9


def test_marking_range_threshold_open_space():
    gm = G.GridMap(np.zeros((200, 200), bool), RES, -5.0, -5.0)
    for d, marked in ((3.5, False), (2.5, True)):
        post = {'x': d, 'y': 0.0, 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0.0}
        r = G.visibility_profile(gm, [(0.0, 0.0, 0.0)], post)[0]
        assert r['visible'] and r['marked'] is marked
        assert abs(r['base_rmin'] - (d - 0.05)) < 0.01


def test_beam_count_face_on_and_fov_and_min_range():
    gm = G.GridMap(np.zeros((200, 200), bool), RES, -5.0, -5.0)
    lx, ly, lyaw = G.lidar_origin((0, 0, 0), 'front')
    # 앞 라이다 정면 (-45°) 2 m 에 10 cm 판: 0.1 / (2 · 0.00856) ≈ 5.8 빔
    a = lyaw
    poly = G.post_poly({'x': lx + 2.05 * math.cos(a), 'y': ly + 2.05 * math.sin(a), 'sx': 0.1, 'sy': 0.1,
                        'yaw_deg': math.degrees(a)})
    n = len(G.post_hits(gm, (0, 0, 0), poly, 'front'))
    assert 5 <= n <= 6
    # 앞 라이다 사각 (장착 yaw + 180° = 왼쪽 뒤 135°) 에 놓으면 앞은 0, 뒤는 본다
    b = lyaw + math.pi
    poly = G.post_poly({'x': lx + 1.5 * math.cos(b), 'y': ly + 1.5 * math.sin(b), 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0})
    assert len(G.post_hits(gm, (0, 0, 0), poly, 'front')) == 0
    assert len(G.post_hits(gm, (0, 0, 0), poly, 'rear')) > 0
    # range_min 0.10 안쪽 면은 안 보인다
    poly = G.post_poly({'x': lx + 0.06 * math.cos(a), 'y': ly + 0.06 * math.sin(a), 'sx': 0.04, 'sy': 0.04, 'yaw_deg': 0})
    assert len(G.post_hits(gm, (0, 0, 0), poly, 'front')) == 0


def test_tip_post_touches_both_wall_faces():
    p = G.tip_post(0.07)
    poly = G.post_poly(p)
    assert min(q[0] for q in poly) == pytest.approx(-3.9)
    assert min(q[1] for q in poly) == pytest.approx(3.1)


# ---------------------------------------------------------------- (3) 휩쓸린 몸체 → 기둥 자리
def test_gaps_vec_matches_poly_gap():
    import proximity_rig as PR
    rng = np.random.default_rng(3)
    poses = np.c_[rng.uniform(-1, 1, 400), rng.uniform(-1, 1, 400), rng.uniform(-math.pi, math.pi, 400)]
    for poly in (PR.rect(0.3, 0.5, 0.0, 0.1, 0.1), PR.rect(-0.2, 0.7, math.radians(45), 0.07, 0.07),
                 PR.rect(0.0, 0.0, 0.3, 2.0, 0.15)):
        v = G.gaps_vec(poses, poly)
        ref = [G.cpoly_gap(PR.rect(x, y, a, 2 * G.BODY_HALF, 2 * G.BODY_HALF), poly) for x, y, a in poses]
        assert np.allclose(v, ref, atol=1e-12)
        assert (v == 0).any() and (v > 0).any()


def test_cross_overlap_is_zero():
    """긴 벽이 몸체를 십자로 관통 (서로 꼭짓점이 밖) — PR.poly_gap 은 양수, cpoly_gap·gaps_vec 는 0."""
    import proximity_rig as PR
    body = PR.rect(0.0, 0.0, 0.0, 2 * G.BODY_HALF, 2 * G.BODY_HALF)
    wall = PR.rect(0.0, 0.0, 0.0, 2.0, 0.15)
    assert PR.poly_gap(body, wall) > 0                 # proximity_rig 의 알려진 한계 (wall 이 몸체를 관통할 때만)
    assert G.cpoly_gap(body, wall) == 0.0
    assert G.gaps_vec(np.array([[0.0, 0.0, 0.0]]), wall)[0] == 0.0


def straight(y=0.0, x0=-2.0, x1=2.0, n=81):
    return np.array([[x0 + (x1 - x0) * i / (n - 1), y, 0.0] for i in range(n)])


def test_place_post_beside_straight_trajectory():
    poses = straight()
    base = {'x': 0.0, 'y': 1.0, 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0.0}
    e = (0.0, -1.0)
    for g in (0.0, 0.02, 0.04, 0.10):
        p = G.place_post(poses, base, e, g)
        assert p['y'] - 0.05 == pytest.approx(G.BODY_HALF + g, abs=1e-4)
        assert p['gap_euclid'] == pytest.approx(g, abs=1e-4)
        assert p['gap_dir'] == pytest.approx(g, abs=1e-4)
    p = G.place_post(poses, base, e, -0.02)
    assert p['y'] - 0.05 == pytest.approx(G.BODY_HALF - 0.02, abs=1e-4)
    assert p['gap_euclid'] == 0.0 and p['gap_dir'] == pytest.approx(-0.02, abs=1e-4)


def test_place_post_unreachable_when_wall_too_close():
    base = {'x': 0.0, 'y': G.BODY_HALF + 0.03 + 0.05, 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0.0}
    assert G.place_post(straight(), base, (0.0, -1.0), 0.05, t_lo=0.0) is None


def test_touch_finds_first_contact_not_far_side():
    """몸체를 지나 반대편에서 다시 떨어지는 경우에도 처음 닿는 자리를 찾는다."""
    poses = straight(n=5)
    base = {'x': 0.0, 'y': 1.0, 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0.0}
    tt = G.touch_t(poses, base, (0.0, -1.0), t_lo=0.0, t_hi=3.0)
    assert 1.0 - tt - 0.05 == pytest.approx(G.BODY_HALF, abs=1e-4)


def test_envelope_uses_corners_of_rotated_body():
    poses = np.array([[0.0, 0.0, math.radians(45)]])
    base = {'x': 0.0, 'y': 1.0, 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0.0}
    p = G.place_post(poses, base, (0.0, -1.0), 0.0)
    assert p['y'] - 0.05 == pytest.approx(G.BODY_R, abs=1e-4)


def _write_calib(root, shots):
    for sid, poses, t_goal in shots:
        d = root / 'rig' / sid
        d.mkdir(parents=True)
        rec = {'status': [{'t': t_goal, 's': 'RECEIVED_GOAL'}],
               'poses': [[t, x, y, math.degrees(yaw)] for t, (x, y, yaw) in poses]}
        (d / 'raw.json').write_text(json.dumps(rec))


def turn_traj(y_lane=3.6, x_lane=-3.4, R=0.6, lat=0.0):
    """동행 y_lane → 반경 R 우회전 → 남행 x_lane (참값 자세 합성). lat 만큼 코너 쪽으로 붙임."""
    out = []
    cx, cy = x_lane - R, y_lane - R              # 회전 중심 (코너 쪽)
    t = 0.0
    for i in range(60):
        x = -6.5 + (cx - (-6.5)) * i / 59
        out.append((t, (x, y_lane - lat, 0.0)))
        t += 0.1
    for i in range(1, 31):
        a = math.pi / 2 - (math.pi / 2) * i / 30
        out.append((t, (cx + R * math.cos(a) - lat * math.cos(a), cy + R * math.sin(a) - lat * math.sin(a),
                        a - math.pi / 2)))
        t += 0.1
    for i in range(1, 40):
        out.append((t, (x_lane - lat, cy - 2.0 * i / 39, -math.pi / 2)))
        t += 0.1
    return out


def test_load_calib_filters_before_goal(tmp_path):
    tr = turn_traj()
    junk = [(-5.0, (0.0, 0.0, 0.0))]
    _write_calib(tmp_path, [('S1_a', junk + tr, 0.0)])
    shots = G.load_calib(str(tmp_path))
    assert len(shots) == 1 and len(shots[0][1]) == len(tr)
    assert len(G.load_calib(str(tmp_path), from_goal=False)[0][1]) == len(tr) + 1
    assert G.load_calib(str(tmp_path), ids=['S2_*']) == []


def test_place_all_corner_turn(tmp_path):
    _write_calib(tmp_path, [('S1_p1', turn_traj(lat=0.0), 0.0), ('S1_p2', turn_traj(lat=0.01), 0.0)])
    shots = G.load_calib(str(tmp_path))
    walls = G.sdf_walls_from_text(sdf_text())
    meta, posts = G.place_all(shots, [-0.01, 0.02], [2.7], [0.10], [0.07], walls=walls, gm=corner_map())
    assert meta['n_shots'] == 2
    by = {p['id']: p for p in posts}
    pe = by['PEXIT_10x10_y270_gp020']
    assert pe['gap_euclid_cm'] == pytest.approx(2.0, abs=0.02)
    assert pe['y'] == pytest.approx(2.7)
    # 두 번째 판이 1 cm 더 붙었으므로 판별 방향 간격 [≈3, ≈2]
    assert pe['per_shot_dir_cm'][0] - pe['per_shot_dir_cm'][1] == pytest.approx(1.0, abs=0.02)
    assert min(pe['per_shot_dir_cm']) == pytest.approx(2.0, abs=0.02)
    # 남행 몸체 서쪽 면 −3.725 (lat 0.01) 에서 2 cm → 기둥 동쪽 면 −3.745
    assert pe['x'] + 0.05 == pytest.approx(-3.4 - 0.01 - G.BODY_HALF - 0.02, abs=2e-4)
    assert pe['wall_gap_cm'] > 0 and 0 <= pe['face_x_cell_phase'] < 1
    pm = by['PEXIT_10x10_y270_gm010']
    assert pm['gap_dir_cm'] == pytest.approx(-1.0, abs=0.01) and pm['gap_euclid_cm'] == 0.0
    pt = by['PTIP_7x7_r45_gp020']
    assert pt['gap_euclid_cm'] == pytest.approx(2.0, abs=0.02)
    assert pe['wall_overlap'] is False
    # P-TIP 은 두 벽 면에 붙은 자리가 기준 — 몸체 쪽으로 옮겼으면 벽에 파고들지 않는다
    assert pt['shift_from_base_m'] > 0 and pt['wall_overlap'] is False
    rep = G.envelope_report(shots, dict(G.DESIGN, _C_walls=['h1_south', 'v4_west']), walls)
    assert rep[1]['gap_to_C_cm'] < rep[0]['gap_to_C_cm']


def test_cli_place_writes_yaml(tmp_path):
    import yaml
    _write_calib(tmp_path, [('S1_p1', turn_traj(), 0.0)])
    w = tmp_path / 'w.sdf'
    w.write_text(sdf_text())
    out = tmp_path / 'posts.yaml'
    if not os.path.exists(G.DEF_MAP):
        pytest.skip('no map')
    G.main(['place', '--calib', str(tmp_path), '--world', str(w), '--gnom', '0.02', '--exit-size', '0.1',
            '--tip-size', '0.07', '--out', str(out)])
    y = yaml.safe_load(out.read_text())
    assert y['meta']['n_shots'] == 1 and len(y['posts']) == 2
    assert {'x', 'y', 'sx', 'sy', 'yaw_deg', 'h', 'g_nom'} <= set(y['posts'][0])


# ---------------------------------------------------------------- 실제 지도 (있으면)
@pytest.mark.skipif(not (os.path.exists(G.DEF_MAP) and os.path.exists(G.DEF_WORLD)), reason='no map/world')
def test_real_grid34_corner_and_occlusion():
    gm = G.GridMap.load(G.DEF_MAP)
    keep = G.GridMap.load(G.DEF_KEEPOUT) if os.path.exists(G.DEF_KEEPOUT) else None
    r = G.corner_check(gm, G.sdf_walls(G.DEF_WORLD), keep)
    assert r['mismatch'] == [], r['mismatch']
    assert r['C_map'] == pytest.approx((-3.9, 3.1))
    if keep is not None:
        assert r['keepout']['P_EXIT_region_keepout_cells'] == 0
    post = G.exit_post(2.7, 0.10)
    assert not G.at_plan(gm, post)['visible']
    s = G.occl_summary(G.visibility_profile(gm, G.lane_poses(-8.0), post))
    assert -4.5 < s['first_visible']['robot_x'] < -3.9
