"""[11-03 corner_stuck] corner_rig 순수 함수 단위 시험 (gz·ROS 불필요).
기하 · 출현 판정 · global footprint 겹침 칸 수 (0.05 격자, 4 cm 실제 간격) · 분류기 (합성 기록)."""
import math
import os
import sys

import pytest
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import corner_rig as R  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CASES = os.path.join(HERE, 'corner_cases_s1s2.yaml')
MAP = R.DEFAULT_MAP
C = (-3.9, 3.1)                         # 안쪽 모서리
LANE_S = (-3.4, 2.7, -math.pi / 2)      # V4 남행 차선, P-EXIT 옆


def _shots(seed=1):
    return R.expand_cases(yaml.safe_load(open(CASES)), seed)


# ------------------------------------------------------------------ 기하 · case 파일

def test_cases_total_and_ids():
    s = _shots()
    assert len(s) == 30
    assert len({x['shot_id'] for x in s}) == 30
    assert sum(1 for x in s if x['shot_id'].startswith('S1_')) == 6
    assert all(x['route'] == [[-3.0, 4.0, -90], [-3.4, 1.4, -90]] for x in s)
    assert {round(x['staging'][1] - 3.6, 4) for x in s} == {0.0, 0.0167, 0.0333}


def test_seed_order_reproducible():
    a = [x['shot_id'] for x in _shots(7)]
    assert a == [x['shot_id'] for x in _shots(7)]
    assert a != [x['shot_id'] for x in _shots(8)]
    assert sorted(a) == sorted(x['shot_id'] for x in _shots(8))


def test_only_glob():
    s = R.expand_cases(yaml.safe_load(open(CASES)), 1, ['S1_*'])
    assert len(s) == 6 and all(x['shot_id'].startswith('S1_cal') for x in s)


def test_pexit_lane_gap_matches_g_lane():
    """차선 위 남행 몸체 ↔ P-EXIT 간격 = 케이스의 g_lane (음수면 겹침 → 0)."""
    seen = set()
    for x in _shots():
        for p in x['posts']:
            if p['name'] != 'P-EXIT':
                continue
            g = p['g_lane']
            seen.add(g)
            d = R.post_gap(LANE_S, p)
            assert abs(d - max(g, 0.0)) < 1e-9, (g, d)
    assert seen == {-0.01, 0.02, 0.05}


def test_post_gap_rotated_tip():
    tip = R.norm_post({'x': C[0], 'y': C[1], 'sx': 0.10, 'sy': 0.10, 'yaw_deg': 45})
    # 45° 돌린 10 cm 정사각형: 꼭짓점이 축 방향으로 0.0707 나온다 → 동쪽 꼭짓점 x = −3.829
    pose = (-3.829 + 0.315 + 0.04, C[1], 0.0)       # 몸체 서쪽 면이 꼭짓점에서 4 cm
    assert abs(R.post_gap(pose, tip) - 0.04) < 1e-3


@pytest.mark.skipif(not os.path.exists(MAP), reason='map 없음')
def test_posts_in_free_space_and_occlusion():
    sm = R.StaticMap(MAP)
    assert abs(sm.res - 0.05) < 1e-12
    # 안쪽 모서리: 남서 칸은 벽, 북동은 비어 있다
    assert sm.near_occupied(C[0] - 0.01, C[1] - 0.01, 0.0)
    assert not sm.near_occupied(C[0] + 0.01, C[1] + 0.01, 0.0)
    for x in _shots():
        for p in x['posts']:
            if p['name'] == 'P-EXIT':           # 기둥 전체가 빈 칸 (벽에서 떨어져 있다)
                for q in R.post_rect(p):
                    assert not sm.near_occupied(q[0], q[1], 0.0)

    def visible(a, b, step=0.005):
        n = int(math.hypot(b[0] - a[0], b[1] - a[1]) / step)
        return not any(sm.near_occupied(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, 0.0) for k in range(1, n))
    pe = R.norm_post({'x': -3.785, 'y': 2.7})
    corners = R.post_rect(pe)
    assert not any(visible((-6.5, 3.6), q) for q in corners)       # staging 에서는 모서리 벽에 가려 안 보인다 (M-OCC)
    assert any(visible((-3.4, 3.6), q) for q in corners)           # 교차로 안에서는 보인다


def test_wall_exclude_radius():
    sm = R.StaticMap(MAP) if os.path.exists(MAP) else None
    if sm is None:
        pytest.skip('map 없음')
    g = {'res': 0.05, 'ox': sm.ox, 'oy': sm.oy, 'nx': sm.nx, 'ny': sm.ny, 'data': None, 'frame': 'map'}
    ex = R.wall_exclude(sm, g, (0.0, 0.0, 0.0))
    i, j = int((C[0] + 0.025 - sm.ox) / 0.05), int((C[1] + 0.025 - sm.oy) / 0.05)    # 모서리 북동 첫 칸 (빈 칸)
    assert not ex(i, j)                       # global 은 벽 칸 자체만 뺀다 → 모서리에 걸친 P-TIP 이 보일 수 있다
    assert ex(i - 1, j - 1)
    gl = dict(g, res=0.02, ox=-5.0, oy=2.0, frame='odom')
    exl = R.wall_exclude(sm, gl, (0.0, 0.0, 0.0))
    ii = int((-3.9 + 0.005 - gl['ox']) / 0.02)       # 벽 면 x −3.9 에 걸친 local 칸
    jj = int((2.7 - gl['oy']) / 0.02)
    assert exl(ii, jj)
    assert not exl(ii + 2, jj)                # 벽 면에서 3 cm 넘게 떨어진 칸은 센다


def test_clip_area_basic():
    sq = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert abs(R.clip_area(sq, [(0.5, -1), (2, -1), (2, 2), (0.5, 2)]) - 0.5) < 1e-12
    assert abs(R.clip_area(sq, [(0.5, 2), (2, 2), (2, -1), (0.5, -1)]) - 0.5) < 1e-12       # 방향 반대
    assert R.clip_area(sq, [(1, 0), (2, 0), (2, 1), (1, 1)]) < 1e-12                         # 변만 닿음 = 겹침 아님


# ------------------------------------------------------------------ 출현

def test_parse_appear():
    assert R.parse_appear('start') == ('start', None)
    assert R.parse_appear('after_plan:0.5') == ('after_plan', 0.5)
    assert R.parse_appear('trigger_d:1.5') == ('trigger_d', 1.5)
    for bad in ('later', 'trigger_d', 'after_plan:', 'x:1'):
        with pytest.raises(ValueError):
            R.parse_appear(bad)


def test_due_posts():
    posts = [R.norm_post({'x': -3.785, 'y': 2.7, 'appear': 'start'}),
             R.norm_post({'x': -3.785, 'y': 2.7, 'appear': 'trigger_d:1.5'}),
             R.norm_post({'x': -3.9, 'y': 3.1, 'appear': 'after_plan:0.5'})]
    far, near = (-6.5, 3.6, 0.0), (-4.9, 3.6, 0.0)          # 중심 거리 2.85 / 1.44
    assert R.due_posts(posts, set(), 100.0, None, far) == []           # start 는 여기서 안 만든다
    assert R.due_posts(posts, set(), 100.0, None, near) == [1]
    assert R.due_posts(posts, {1}, 100.0, None, near) == []            # 이미 만든 것
    assert R.due_posts(posts, set(), 100.4, 100.0, far) == []          # 계획 + 0.4 s
    assert R.due_posts(posts, set(), 100.5, 100.0, far) == [2]
    assert R.due_posts(posts, set(), 100.5, 100.0, None) == [2]        # 자세 없으면 거리 조건은 건너뛴다
    assert sorted(R.due_posts(posts, set(), 101.0, 100.0, near)) == [1, 2]


# ------------------------------------------------------------------ global footprint 겹침 (사용자 지표)

def _grid(res, ox, oy, n=60):
    return {'res': res, 'ox': ox, 'oy': oy, 'nx': n, 'ny': n, 'data': bytearray(n * n), 'frame': 'map'}


def _mark_face(g, x0, x1, y, step=0.002):
    """라이다처럼 기둥 앞면 (y 고정, x0…x1) 의 점이 든 칸을 254 로. 끝점은 1 µm 안쪽 (칸 경계 부동소수 흔들림 방지)."""
    x0, x1 = x0 + 1e-6, x1 - 1e-6
    k = int((x1 - x0) / step)
    for t in range(k + 1):
        x = x0 + (x1 - x0) * t / k
        i, j = int(math.floor((x - g['ox']) / g['res'])), int(math.floor((y - g['oy']) / g['res']))
        g['data'][j * g['nx'] + i] = 254


def _overlap_beside(gap, size, res, phase_y, phase_x=0.0, fp=None):
    """로봇 (0, 0, yaw 0) 왼쪽에 실제 간격 gap 으로 size × size 기둥. 격자 원점 위상을 phase 로 옮긴다."""
    g = _grid(res, -1.5 + phase_x, -1.5 + phase_y, n=int(3.0 / res) + 2)
    face = R.P.BODY_HALF + gap
    _mark_face(g, -size / 2, size / 2, face)
    post = R.norm_post({'x': 0.0, 'y': face + size / 2, 'sx': size, 'sy': size})
    region = R.post_rect(post, res)
    return R.fp_overlap(g, (0.0, 0.0, 0.0), [region], fp=fp), face, g


def test_overlap_4cm_depends_on_grid_phase():
    """실제 간격 4 cm 에서도 0.05 격자 위상에 따라 padding global footprint 와 겹치는 LETHAL 칸이 0, 1, 2 개
    (작은 3 cm 장애물, collision_models.md 모형과 같은 크기). 옆 방향 위상이 겹침 여부를, 길이 방향 위상이 칸 수를 정한다."""
    counts = set()
    for k in range(10):
        for m in range(5):
            o, face, g = _overlap_beside(0.04, 0.03, 0.05, k * 0.005, m * 0.01)
            frac = ((face - g['oy']) / 0.05) % 1.0 * 0.05        # 앞면이 칸 안으로 들어간 거리
            # 칸 아래 경계 (face − frac) 가 padding 면 (0.315 + 0.02) 보다 안쪽이면 겹친다 ⟺ frac > 0.02
            assert (o['all'] > 0) == (frac > 0.02 + 1e-9), (k, m, frac, o)
            assert o['post'] == o['all']
            counts.add(o['all'])
    assert counts == {0, 1, 2}


def test_overlap_counts_by_post_length_and_gap():
    c10 = {_overlap_beside(0.04, 0.10, 0.05, 0.015, px)[0]['all'] for px in (0.0, 0.01, 0.02, 0.03, 0.04)}   # 앞면 칸 안 4 cm
    assert c10 <= {2, 3} and c10                           # 10 cm 기둥, 겹치는 위상: 길이 방향 2–3 칸
    for k in range(10):
        assert _overlap_beside(0.08, 0.10, 0.05, k * 0.005)[0]['all'] == 0     # 8 cm: padding 2 + 칸 5 < 8 → 항상 0
        assert _overlap_beside(0.015, 0.05, 0.05, k * 0.005)[0]['all'] >= 1    # 1.5 cm: 앞면이 padding 면 안 → 위상 무관 항상 겹침


def test_overlap_local_002_no_overlap_at_4cm():
    """같은 4 cm 를 local 0.02 격자 (padding 0.001) 로 보면 위상과 상관없이 겹치지 않는다 (collision_models.md 2b)."""
    fp_l = R.pad(R.FP_NP, 0.001)
    for k in range(10):
        assert _overlap_beside(0.04, 0.05, 0.02, k * 0.002, fp=fp_l)[0]['all'] == 0


def test_fp_overlap_post_vs_all():
    o, face, g = _overlap_beside(0.04, 0.05, 0.05, 0.015)
    assert o['all'] >= 1
    # 다른 곳 (오른쪽 벽 흉내) 에 lethal 을 더하면 all 만 늘고 post 는 그대로
    _mark_face(g, -0.3, 0.3, -(R.P.BODY_HALF + 0.005))
    o2 = R.fp_overlap(g, (0.0, 0.0, 0.0), [R.post_rect(R.norm_post({'x': 0.0, 'y': face + 0.025, 'sx': 0.05, 'sy': 0.05}), 0.05)])
    assert o2['post'] == o['post'] and o2['all'] > o['all']


def test_grid_phase():
    p = R.norm_post({'x': -3.785, 'y': 2.7})
    gp = R.grid_phase(p, -20.05, -6.05, 0.05)
    assert abs(gp['xmax'] - 0.3) < 1e-6 and abs(gp['xmin'] - 0.3) < 1e-6
    assert R.grid_phase(R.norm_post({'x': 0, 'y': 0, 'yaw_deg': 45}), 0, 0, 0.05) is None


def test_place_for_gap_straight_lane():
    traj = [(-3.4, y / 100.0, -math.pi / 2) for y in range(400, 100, -2)]
    tpl = {'name': 'P-EXIT', 'sx': 0.10, 'sy': 0.10, 'yaw_deg': 0.0}
    t, x, y = R.place_for_gap([traj], tpl, (-3.85, 2.7), (1.0, 0.0), 0.04)
    assert abs(x - (-3.4 - 0.315 - 0.04 - 0.05)) < 1e-4 and y == 2.7
    t2, x2, _ = R.place_for_gap([traj], tpl, (-3.85, 2.7), (1.0, 0.0), -0.01)
    assert abs(x2 - (-3.4 - 0.315 + 0.01 - 0.05)) < 1e-4
    assert R.place_for_gap([traj], tpl, (-3.85, 2.7), (1.0, 0.0), 0.5) is None   # 시작 자리가 이미 0.5 안


# ------------------------------------------------------------------ 시계열 · 분류

def _poses(t0, segs, hz=50):
    """segs: [(dur, (x0, y0, yaw_deg), (x1, y1, yaw_deg))] 선형 보간."""
    out, t = [], t0
    for dur, a, b in segs:
        n = int(dur * hz)
        for k in range(n):
            f = k / n
            out.append((round(t + k / hz, 3), a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f))
        t += dur
    return out


def test_first_stop_and_still_tail():
    ps = _poses(0.0, [(2.0, (0, 0, 0), (0, 0, 0)), (4.0, (0, 0, 0), (1.0, 0, 0)), (5.0, (1.0, 0, 0), (1.0, 0, 0)),
                      (2.0, (1.0, 0, 0), (1.5, 0, 0)), (40.0, (1.5, 0, 0), (1.5, 0, 0))])
    fs = R.first_stop(ps, 0.0)
    assert fs is not None and abs(fs - 6.0) < 0.1          # 출발 (2 s) 뒤 첫 정지 (6 s), 처음 2 s 정지는 셈하지 않음
    assert abs(R.still_tail(ps) - 40.0) < 0.1


def _rec(poses, vis=(), rosout=(), status=()):
    return {'rosout': list(rosout), 'bt_error_code': [], 'status': list(status), 'poses': poses, 'paths': [], 'cmd': [],
            'amcl': [], 'plc': [], 'cmd_plc': [], 'vis': list(vis)}


POST = R.norm_post({'name': 'P-EXIT', 'x': -3.785, 'y': 2.7, 'sx': 0.10, 'sy': 0.10})


def _drive_to(x_end, still_s, t0=1000.0):
    """x = x_end 로 곧게 남행해 P-EXIT 옆 (y 2.7) 까지 와서 still_s 동안 멈춤."""
    return _poses(t0, [(6.0, (x_end, 4.0, -90), (x_end, 2.7, -90)), (still_s, (x_end, 2.7, -90), (x_end, 2.7, -90))])


def _vis(t0, t1, g, lo, hz=5):
    return [{'t': t0 + k / hz, 'g': [g], 'l': [lo], 'fpo': {'all': 1, 'post': 1}} for k in range(int((t1 - t0) * hz))]


def _metrics(poses, result, vis=(), rosout=(), spawn_t=None):
    t0 = poses[0][0]
    rec = _rec(poses, vis, rosout)
    run = {'result': result, 'sec': 50.0, 'plc_mode': 'emu'}
    return R.corner_metrics(rec, run, [POST], (poses[0][1], poses[0][2], math.radians(poses[0][3])), t0, t0 - 3,
                            poses[-1][0], {0: spawn_t if spawn_t is not None else t0 - 1})


def test_classify_stuck_beside():
    # 기둥 동쪽 면 x −3.735. 로봇 x −3.41 → 몸체 서쪽 면 −3.725 → 간격 1 cm, 40 s 정지
    ps = _drive_to(-3.41, 40.0)
    run = _metrics(ps, 'cap_cancel', _vis(ps[0][0], ps[-1][0], 1, 1))
    assert abs(run['min_post_gap'] - 0.01) < 1e-6 and abs(run['final_post_gap'] - 0.01) < 1e-6
    assert run['terminal'] == 'stuck_beside', run['flags']
    assert run['terminal_base'] == 'other'
    assert run['tail_still_s'] >= 39.0
    assert run['fpo_at_min_gap']['post'] == 1


def test_classify_blind_global_wins_over_stuck():
    ps = _drive_to(-3.41, 40.0)
    run = _metrics(ps, 'cap_cancel', _vis(ps[0][0], ps[-1][0], 0, 4))
    assert run['terminal'] == 'blind_global' and 'stuck_beside' in run['flags']
    assert run['vis'][0]['first_seen_global'] is None
    assert run['vis'][0]['global_blind_s'] > 40.0


def test_classify_collision_and_ok():
    ps = _drive_to(-3.44, 5.0)     # 몸체 서쪽 면 −3.755: 기둥에 2 cm 들어감
    run = _metrics(ps, 'SUCCEEDED')
    assert run['min_post_gap'] == 0.0 and run['terminal'] == 'collision'
    ps = _drive_to(-3.30, 1.0)
    run = _metrics(ps, 'SUCCEEDED')
    assert run['terminal'] == 'OK' and abs(run['min_post_gap'] - 0.12) < 1e-6


def test_classify_escape_ctrl_fail():
    ps = _drive_to(-3.41, 40.0)
    t = ps[0][0] + 10.0
    ros = []
    for k in range(3):
        ros += [{'t': t + 8 * k, 'name': 'controller_server', 'lvl': 20, 'msg': 'Received a goal, begin computing control effort.'},
                {'t': t + 8 * k + 0.3, 'name': 'controller_server', 'lvl': 30, 'msg': 'Optimizer fail to compute path'},
                {'t': t + 8 * k + 5, 'name': 'controller_server', 'lvl': 40, 'msg': 'Failed to make progress'}]
    run = _metrics(ps, 'ABORTED', _vis(ps[0][0], ps[-1][0], 1, 1), ros)
    assert run['escape_fail_attempts'] == 3
    assert run['terminal'] == 'escape_ctrl_fail' and 'stuck_beside' in run['flags']


def test_vis_summary_first_seen_and_flicker():
    t0 = 0.0
    poses = _poses(t0, [(10.0, (-3.4, 4.0, -90), (-3.4, 2.0, -90))])
    vis = ([{'t': k / 5, 'g': [0], 'l': [0]} for k in range(10)]               # 0–2 s: 안 보임
           + [{'t': 2 + k / 5, 'g': [0], 'l': [3]} for k in range(10)]         # 2–4 s: local 만 (global 눈멂)
           + [{'t': 4 + k / 5, 'g': [2 if k % 2 else 0], 'l': [3]} for k in range(10)])   # 4–6 s: global 깜빡임
    v = R.vis_summary(vis, [POST], {0: 0.0}, poses)[0]
    assert abs(v['first_seen_local']['dt'] - 2.0) < 1e-9
    assert abs(v['first_seen_global']['dt'] - 4.2) < 1e-9
    assert abs(v['global_blind_s'] - 3.0) < 1e-6           # 2–4 s + 4–6 s 중 global 0 인 1 s
    assert v['flicker_global'] == 0.444                    # 4.2 s 이후 9 표본 중 4 개 0
    assert v['first_seen_local']['dist_center'] > v['first_seen_global']['dist_center']


# ------------------------------------------------------------------ 출력 파일 (summarize · recompute · envelope)

def _write_shot(root, sid, poses, posts, result, vis=()):
    import json
    d = os.path.join(root, sid)
    os.makedirs(d)
    t0 = poses[0][0]
    rec = _rec(poses, vis)
    spawn = {0: t0 - 1} if posts else {}
    run = {'result': result, 'sec': 50.0, 'plc_mode': 'emu'}
    st = (poses[0][1], poses[0][2], math.radians(poses[0][3]))
    R.corner_metrics(rec, run, posts, st, t0, t0 - 3, poses[-1][0], spawn)
    out = {'id': sid, 'posts': posts, 'staging_true': [st[0], st[1], poses[0][3]], 'spawn': {str(k): v for k, v in spawn.items()},
           'spawn_log': [], 'keys': {'t_obs': t0 - 3, 't_run': t0, 't_end': poses[-1][0]}, 'wall_box': [-5, 1, -2, 5],
           'odom_truth_dyaw_deg': 0.01, 'run': run}
    json.dump(out, open(os.path.join(d, 'shot.json'), 'w'))
    json.dump(rec, open(os.path.join(d, 'raw.json'), 'w'))
    with open(os.path.join(root, 'summary.jsonl'), 'a') as f:
        f.write(json.dumps(out) + '\n')


def test_output_files_roundtrip(tmp_path, capsys):
    root = str(tmp_path)
    ps = _drive_to(-3.41, 40.0)
    _write_shot(root, 'S2_OCC_x', ps, [POST], 'cap_cancel', _vis(ps[0][0], ps[-1][0], 1, 1))
    _write_shot(root, 'S1_cal_x', _drive_to(-3.40, 1.0), [], 'SUCCEEDED')
    R.summarize(root)
    out = capsys.readouterr().out
    assert 'S2_OCC_x | cap_cancel' in out and 'stuck_beside' in out and 'S1_cal_x | SUCCEEDED' in out
    if os.path.exists(MAP):
        R.recompute(root, MAP)
        out = capsys.readouterr().out
        assert '"terminal": "stuck_beside"' in out and '"terminal": "OK"' in out
    R.envelope(root, gaps=(0.04,))
    out = capsys.readouterr().out
    assert 'S1 궤적 1 개' in out and "P-EXIT g_nom +0.040: 전체 최소 기준 (0.045, -3.805, 2.7)" in out


def test_classify_wall_contact_is_collision():
    """[리뷰 11-03] 기둥과는 떨어져 있어도 지도 벽에 닿으면 collision (flag collision_wall)."""
    m = {'result': 'SUCCEEDED', 'min_post_gap': 0.05, 'min_wall_gap': 0.0, 'terminal_base': 'OK'}
    t, flags = R.classify_corner(m)
    assert t == 'collision' and 'collision_wall' in flags and 'collision' not in flags
    m['min_wall_gap'] = 0.01
    assert R.classify_corner(m)[0] == 'OK'


def test_fp_overlap_post_exclude_wall_cells():
    """[리뷰 11-03] 기둥 + 1 칸 영역에 걸친 벽 칸은 post 겹침에 세지 않는다 (all 에는 남는다)."""
    o, face, g = _overlap_beside(0.04, 0.05, 0.05, 0.015)
    rg = [R.post_rect(R.norm_post({'x': 0.0, 'y': face + 0.025, 'sx': 0.05, 'sy': 0.05}), 0.05)]
    o_all = R.fp_overlap(g, (0.0, 0.0, 0.0), rg, post_exclude=lambda i, j: True)
    assert o_all['post'] == 0 and o_all['all'] == o['all']


# ---- [11-03] on_path: 첫 계획 경로 기준 배치 (사용자 제안: global footprint 와 1–2 칸 겹치게, 실제 간격 약 4 cm) ----
G05 = {'res': 0.05, 'ox': -20.05, 'oy': -6.05, 'nx': 10 ** 7, 'ny': 10 ** 7}


def _turn_path():
    """H1 동행 (y 3.6) → 우회전 → V4 남행 (x -3.4) 합성 경로."""
    pts = [(x / 100.0, 3.6, 0.0) for x in range(-650, -400, 5)]
    for k in range(0, 91, 5):
        a = math.radians(-k)
        pts.append((-4.0 + 0.6 * math.sin(math.radians(k)), 3.6 - 0.6 * (1 - math.cos(math.radians(k))), math.degrees(a)))
    pts += [(-3.4, y / 100.0, -90.0) for y in range(300, 140, -5)]
    return pts


def test_path_pose_near_picks_closest():
    pts = _turn_path()
    pose, k = R.path_pose_near(pts, (-3.9, 3.1))
    d = math.hypot(pose[0] + 3.9, pose[1] - 3.1)
    assert all(math.hypot(x + 3.9, y - 3.1) >= d - 1e-9 for x, y, _ in pts)


def test_place_on_path_hits_target_overlap_and_gap():
    pts = _turn_path()
    post, info = R.place_on_path(pts, {'near': [-3.9, 3.1], 'side': 'R', 'gap_target': 0.04,
                                      'gap_range': [0.03, 0.06], 'sx': 0.10, 'sy': 0.10}, G05)
    assert info['target_met'] and 1 <= info['pred_overlap'] <= 2
    pose = tuple(info['path_pose'][:2]) + (math.radians(info['path_pose'][2]),)
    p = R.norm_post(dict(post, name='t', h=0.8, appear='start'))
    assert abs(R.post_gap(pose, p) - info['gap']) < 1e-3          # 실제 간격 = 고른 g (기록 자세 반올림 0.1 mm 이내)
    assert 0.03 - 1e-9 <= info['gap'] <= 0.06 + 1e-9
    # 기둥은 우회전 안쪽 (몸체 오른쪽) 에 있다
    c, s = math.cos(pose[2]), math.sin(pose[2])
    lat = -s * (p['x'] - pose[0]) + c * (p['y'] - pose[1])
    assert lat < 0


def test_predict_overlap_grows_as_gap_shrinks():
    pose = (-5.0, 3.6, 0.0)
    ov = []
    for g in (0.10, 0.06, 0.04, 0.02, 0.0):
        p = {'x': -5.0, 'y': 3.6 - (0.315 + g + 0.05), 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0.0}
        ov.append(R.predict_overlap(G05, pose, p))
    assert ov[0] == 0 and ov == sorted(ov) and ov[-1] >= 2


def test_on_path_appear_parses_and_is_due_after_plan():
    p = R.norm_post({'name': 'P', 'appear': 'on_path:0.5', 'on_path': {'gap_target': 0.04}})
    assert R.parse_appear(p['appear']) == ('on_path', 0.5)
    assert R.due_posts([p], set(), 10.6, 10.0, None) == [0]
    assert R.due_posts([p], set(), 10.4, 10.0, None) == []


def test_place_on_path_yaw_and_along():
    pts = _turn_path()
    spec = {'near': [-3.9, 3.1], 'side': 'R', 'gap_range': [0.04, 0.04], 'target_overlap': [0, 99], 'path_yaw_deg': -45, 'along': 0.2}
    post, info = R.place_on_path(pts, spec, G05)
    assert abs(info['path_pose'][2] + 45) < 3
    pose = (info['path_pose'][0], info['path_pose'][1], math.radians(info['path_pose'][2]))
    c, s = math.cos(pose[2]), math.sin(pose[2])
    lon = c * (post['x'] - pose[0]) + s * (post['y'] - pose[1])
    assert abs(lon - 0.2) < 1e-3                                   # 앞쪽으로 0.2 m
    p = R.norm_post(dict(post, name='t', h=0.8, appear='start'))
    assert abs(R.post_gap(pose, p) - 0.04) < 2e-3                  # 옆 간격 4 cm 유지 (몸체 변 안쪽 범위)


def test_stall_episodes_synthetic():
    poses = [(t * 0.02, 0.0 + (0.5 if t * 0.02 > 25 else 0.0), 0.0, 0.0) for t in range(0, 3000)]   # 0–25 s 정지, 25 s 에 0.5 m 이동, 그 뒤 정지
    eps = R.stall_episodes(poses, 0.0, min_s=20.0)
    assert len(eps) == 2 and eps[0][0] == 0.0 and abs(eps[0][1] - 25.0) < 0.05 and eps[1][1] - eps[1][0] >= 20


def test_signature_grades_on_s4_data():
    import json as _j
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # [11-05 이식] verify/simpaths.py (예전: 이 PC 절대경로 기본값)
    import simpaths as _SP
    base = os.path.join(_SP.SIM_RUNS, 'prox_1102', 'corner_s4', 'rig')   # $SIM_RUNS 또는 <WS 의 부모>/sim_runs
    want = {'S4_R_y00_ap20_g4': 'PARTIAL', 'S4_L_y00_am20_g4': 'STO_VARIANT', 'S4_R_y30_am20_g4': None}
    if not os.path.isdir(base):
        pytest.skip('no S4 data')
    static = R.StaticMap(R.DEFAULT_MAP)
    for sid, g in want.items():
        d = os.path.join(base, sid)
        sh, rec = _j.load(open(os.path.join(d, 'shot.json'))), _j.load(open(os.path.join(d, 'raw.json')))
        k, st = sh['keys'], sh['staging_true']
        walls = static.boundary_cells(*sh['wall_box']) if sh.get('wall_box') else None
        run = {x: sh['run'].get(x) for x in ('result', 'sec', 'err_msg', 'plc_mode')}
        R.corner_metrics(rec, run, sh['posts'], (st[0], st[1], math.radians(st[2])), k['t_run'], k['t_obs'], k['t_end'],
                         {int(a): b for a, b in sh['spawn'].items()}, walls)
        assert run['grade'] == g, (sid, run['grade'], run['signature'])


# [11-03 S5] 남은 기둥 sweep — cap 판 뒤 기둥이 세계에 남아 뒤 판이 모두 INVALID_STALE 이 된 일
GZ_LIST = """Requesting state for world [net_grid34]...

Available models:
    - ground_plane
    - net_grid34_walls
    - r1
    - corner_828067_0
    - corner_ab12cd_1
    - corner_box_9
"""


def test_parse_corner_models():
    assert R.parse_corner_models(GZ_LIST) == ['corner_828067_0', 'corner_ab12cd_1']
    assert R.parse_corner_models('') == []
    assert R.parse_corner_models(None) == []


class FakeGz:
    """remove 가 처음 fail_n 번은 실패하는 gz."""
    def __init__(self, models, fail_n=0, listable=True):
        self.models, self.fail_n, self.listable, self.calls = set(models), fail_n, listable, []

    def gz_remove(self, n):
        self.calls.append(n)
        if self.fail_n > 0:
            self.fail_n -= 1
            return False
        ok = n in self.models
        self.models.discard(n)
        return ok

    def lister(self):
        return sorted(m for m in self.models if m.startswith('corner_')) if self.listable else None


def test_sweep_removes_leftover_and_retries():
    g = FakeGz({'corner_828067_0', 'r1'}, fail_n=1)
    log = R.sweep_corner_models(g, (), lister=g.lister, pause=0)
    assert log['found'] == ['corner_828067_0'] and log['still'] == []
    assert [r[2] for r in log['remove']] == [False, True]          # 첫 시도 실패 → 다시
    assert 'r1' in g.models


def test_sweep_nothing_left():
    g = FakeGz({'r1'})
    log = R.sweep_corner_models(g, (), lister=g.lister, pause=0)
    assert log['found'] == [] and log['still'] == [] and log['remove'] == []


def test_sweep_requested_names_and_persistent_failure():
    g = FakeGz({'corner_aaaaaa_0'}, fail_n=99)
    log = R.sweep_corner_models(g, ['corner_aaaaaa_0'], lister=g.lister, pause=0, tries=3)
    assert log['still'] == ['corner_aaaaaa_0'] and len(log['remove']) == 3


def test_sweep_unlistable_is_unverified_not_clean():
    g = FakeGz({'corner_aaaaaa_0'}, listable=False)
    log = R.sweep_corner_models(g, ['corner_aaaaaa_0'], lister=g.lister, pause=0)
    assert log['found'] is None and log['still'] is None             # 확인 불가 — 깨끗하다고 하지 않는다
    assert g.calls == ['corner_aaaaaa_0']


# [11-04] stale 확인: wall_2 면 (y 3.10, 0.05 격자선) 옆 row 183 라이다 표시는 기둥 잔여가 아니다
def _grid34_stale_case(rows):
    st = R.StaticMap(R.DEFAULT_MAP)
    g = {'res': 0.05, 'ox': -20.05, 'oy': -6.05, 'nx': 382, 'ny': 243, 'frame': 'map'}
    d = bytearray(g['nx'] * g['ny'])
    for j in rows:
        for i in range(305, 310):
            d[j * g['nx'] + i] = 254
    g['data'] = d

    class FakeRig:
        def grid(self, which):
            return (g, (0.0, 0.0, 0.0), 0.0) if which == 'global' else None
    post = R.norm_post({'name': 'P', 'x': -4.655, 'y': 3.16, 'sx': 0.1, 'sy': 0.1, 'yaw_deg': 0.0, 'appear': 'start'})
    return FakeRig(), [post], st


def test_stale_ignores_wall_face_row():
    rig, posts, st = _grid34_stale_case([182, 183])           # 벽 칸 + 벽 면 표시 (S5 diag 실측과 같은 칸)
    assert st.occupied(307, 182) and not st.occupied(307, 183)
    assert R.region_counts(rig, posts, {0}, st, R.LETHAL)['g'] == [5]                    # 예전 기준: 거짓 stale
    assert R.region_counts(rig, posts, {0}, st, R.LETHAL, None, R.STALE_WALL_R)['g'] == [0]


def test_stale_still_sees_real_leftover():
    rig, posts, st = _grid34_stale_case([182, 183, 184])      # row 184 = 기둥 고유 칸 (벽에서 7.5 cm)
    assert R.region_counts(rig, posts, {0}, st, R.LETHAL, None, R.STALE_WALL_R)['g'] == [5]
