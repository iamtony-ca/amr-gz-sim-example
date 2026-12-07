"""[11-02 SAFE2] proximity_rig 기하 함수 단위 시험 (gz 불필요)."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import proximity_rig as P  # noqa: E402

ST = (-10.5, 0.0, math.pi)          # staging, yaw 180


def wall(side, gap, along=1.4, sx=4.0, sy=0.15, st=ST):
    """rig 와 같은 방식으로 벽 중심 (로봇 좌표 → world)."""
    cy = (P.BODY_HALF + gap + sy / 2) * (1 if side == 'L' else -1)
    c, s = math.cos(st[2]), math.sin(st[2])
    return {'center_world': [st[0] + c * along - s * cy, st[1] + s * along + c * cy],
            'yaw_deg': math.degrees(st[2]), 'sx': sx, 'sy': sy}


def fwd(d, lat=0.0, dyaw=0.0, st=ST):
    c, s = math.cos(st[2]), math.sin(st[2])
    return (st[0] + c * d - s * lat, st[1] + s * d + c * lat, st[2] + dyaw)


def test_box_gap_beside_wall_equals_gap():
    for side in 'LR':
        for g in (0.005, 0.03, 0.08):
            assert abs(P.box_gap(ST, wall(side, g)) - g) < 1e-9


def test_box_gap_matches_body_gap_inside_wall_span():
    w = wall('L', 0.04)
    for d in (0.0, 1.0, 2.5):
        for dyaw in (0.0, math.radians(1.0), math.radians(-2.0)):
            pose = fwd(d, 0.0, dyaw)
            assert abs(P.box_gap(pose, w) - P.body_gap(pose, ST, 'L', 0.04)) < 1e-9


def test_box_gap_past_wall_end_is_corner_distance():
    w = wall('L', 0.04)                       # 벽 f -0.6 … 3.4
    pose = fwd(3.4 + P.BODY_HALF + 0.10, 0.20)  # 벽 끝을 0.10 지나고, 벽 쪽으로 0.20 (몸체 면은 벽 면 안쪽)
    assert abs(P.box_gap(pose, w) - 0.10) < 1e-9
    pose = fwd(3.4 + P.BODY_HALF + 0.30, 0.0)
    d = P.box_gap(pose, w)
    assert abs(d - math.hypot(0.30, 0.04)) < 1e-9
    assert P.body_gap(fwd(4.2, 0.5), ST, 'L', 0.04) < 0   # 무한선 기준이면 가짜 겹침


def test_box_gap_overlap_is_zero():
    assert P.box_gap(fwd(1.0, 0.10), wall('L', 0.04)) == 0.0


def test_poly_gap_symmetry():
    A = P.rect(0, 0, 0.3, 1, 1)
    B = P.rect(2, 0.5, -0.2, 0.5, 2)
    assert abs(P.poly_gap(A, B) - P.poly_gap(B, A)) < 1e-12
