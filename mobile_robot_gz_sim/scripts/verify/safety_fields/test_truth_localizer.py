"""[11-03 corner_stuck P3] truth_localizer 순수 계산 단위 시험 (rclpy·gz 불필요)."""
import math
import os
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')))
import truth_localizer as T  # noqa: E402

EPS = 1e-9


def close(a, b, eps=EPS):
    return (abs(a[0] - b[0]) < eps and abs(a[1] - b[1]) < eps
            and abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))) < eps)


def test_identity_odom_gives_truth():
    tr = (-3.4, 2.7, math.radians(-90))
    assert close(T.compose_map_odom(tr, (0.0, 0.0, 0.0)), tr)


def test_odom_equals_truth_gives_identity():
    for p in ((1.0, 2.0, 0.3), (-6.5, 3.6, 0.0), (-3.0, 4.0, -math.pi / 2), (0.2, -0.1, 3.1)):
        assert close(T.compose_map_odom(p, p), (0.0, 0.0, 0.0))


def test_pure_translation():
    assert close(T.compose_map_odom((5.0, 1.0, 0.0), (2.0, -1.0, 0.0)), (3.0, 2.0, 0.0))


def test_nonzero_yaw_known_value():
    # odom 이 map 에서 90° 돌아 (1, 0) 에 있고, odom 에서 base 가 (1, 0, 0) 이면 map 에서 base = (1, 1, 90°)
    mo = (1.0, 0.0, math.pi / 2)
    ob = (1.0, 0.0, 0.0)
    mb = T.compose(mo, ob)
    assert close(mb, (1.0, 1.0, math.pi / 2))
    assert close(T.compose_map_odom(mb, ob), mo)


@pytest.mark.parametrize('mo', [(0.0, 0.0, 0.0), (1.2, -0.7, 0.4), (-20.0, 6.0, -2.9), (0.05, 0.03, math.pi)])
@pytest.mark.parametrize('ob', [(0.0, 0.0, 0.0), (3.3, 1.1, 1.0), (-0.4, 2.5, -1.7), (10.0, -4.0, 3.0)])
def test_round_trip(mo, ob):
    """map->odom 을 정하고 truth = mo * ob 를 만든 뒤 되찾는다 (회전·큰 yaw 포함)."""
    mb = T.compose(mo, ob)
    got = T.compose_map_odom(mb, ob)
    assert close(got, mo, 1e-9)
    # 되찾은 map->odom 으로 다시 합성하면 참값
    assert close(T.compose(got, ob), mb, 1e-9)


def test_inverse():
    for a in ((1.0, 2.0, 0.7), (-3.0, 0.5, -2.5), (0.0, 0.0, math.pi)):
        assert close(T.compose(a, T.inverse(a)), (0.0, 0.0, 0.0))
        assert close(T.compose(T.inverse(a), a), (0.0, 0.0, 0.0))


def test_quat_round_trip():
    for y in (-3.1, -1.57, 0.0, 0.4, 2.0, 3.1):
        assert abs(T.wrap(T.yaw_from_quat(*T.quat_from_yaw(y)) - y)) < 1e-12


def test_world_to_map_offset():
    assert close(T.world_to_map((5.86, 0.17, 0.3), 5.8628, 0.1704), (5.86 - 5.8628, 0.17 - 0.1704, 0.3))
    assert close(T.world_to_map((-3.0, 4.0, -1.0)), (-3.0, 4.0, -1.0))


def test_offset_shifts_map_odom_translation_only():
    ob = (2.0, 1.0, 0.8)
    w = (4.0, -1.0, 1.1)
    a = T.compose_map_odom(T.world_to_map(w, 0.0, 0.0), ob)
    b = T.compose_map_odom(T.world_to_map(w, 1.5, -2.0), ob)
    assert close((b[0] + 1.5, b[1] - 2.0, b[2]), a)


def _tfs(*names):
    return [SimpleNamespace(child_frame_id=n) for n in names]


def test_pick_exact_name():
    i, why = T.pick_transform(_tfs('net_grid34', 'r1', 'r1/base_link'), 'r1')
    assert i == 1 and 'r1' in why


def test_pick_scoped_name():
    assert T.pick_transform(_tfs('r2', 'world/r1'), 'r1')[0] == 1
    assert T.pick_transform(_tfs('a::r1'), 'r1')[0] == 0


def test_pick_does_not_confuse_prefix():
    # 'r10' 은 'r1' 이 아니다 — 여러 개면 못 고른다
    i, _ = T.pick_transform(_tfs('r10', 'r11'), 'r1')
    assert i is None


def test_pick_single_fallback():
    assert T.pick_transform(_tfs(''), 'r1')[0] == 0
    assert T.pick_transform(_tfs('mobile_robot'), 'r1')[0] == 0


def test_pick_empty():
    assert T.pick_transform([], 'r1')[0] is None


def test_select_truth_pairs_newest_with_available_odom():
    """[리뷰 11-03] 최신 참값의 odom 이 아직 안 왔으면 한 칸 이전 참값과 짝짓는다 (묵은 odom 과 섞지 않는다)."""
    odom = {1: (0.0, 0.0, 0.0), 2: (0.1, 0.0, 0.0)}           # stamp 3 의 odom 은 아직 없음
    samples = [(1, (5.0, 0.0, 0.0)), (2, (5.1, 0.0, 0.0)), (3, (5.2, 0.0, 0.0))]
    st, mb, ob, k = T.select_truth(samples, odom.get)
    assert (st, k) == (2, 1) and mb == (5.1, 0.0, 0.0) and ob == (0.1, 0.0, 0.0)
    assert close(T.compose_map_odom(mb, ob), (5.0, 0.0, 0.0))
    # 최신이 짝이 있으면 최신
    odom[3] = (0.2, 0.0, 0.0)
    assert T.select_truth(samples, odom.get)[3] == 0
    # 짝이 하나도 없으면 None
    assert T.select_truth(samples, {}.get) is None
    assert T.select_truth([], odom.get) is None
