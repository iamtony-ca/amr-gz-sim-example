# [10-10 W1-7] fleet_decision_node _on_map numpy mask / _on_local_costmap zero-copy 동등성 시험.
# 실행 (ROS 노드를 띄우지 않는다 — 모듈 import 와 메서드를 가짜 self 로 부른다):
#   source /opt/ros/jazzy/setup.bash && source ~/volume/work/v2_ws/install/setup.bash
#   python3 -m pytest -q ~/volume/work/pv_w7_ws/tests/test_w7_map_mask.py
# 원본 (amhs, md5 fe840bfb) 과 수정본 (pv_w7_ws/src) 둘 다 import 해서 결과를 바이트 단위로 비교한다.
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import array
import importlib.util
import math
import random
import types

import pytest

from nav_msgs.msg import OccupancyGrid

ORIG = _SP.AMHS + '/software/multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py'
NEW = _SP.SIM_OVERLAY_ROOT + '/pv_w7_ws/src/multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


orig = _load('fdn_orig', ORIG)
new = _load('fdn_new', NEW)


def orig_mask(data):
    # amhs 원본 _on_map 의 식 그대로
    return bytearray(1 if (0 <= v < 50) else 0 for v in data)


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, s):
        self.lines.append(s)


def _fake(mod):
    f = types.SimpleNamespace()
    f._map_msg = None
    f._map_free_mask = None
    f._junc_cache = ('x',)
    f.yield_clearance_m = 0.3
    f._log = _Log()
    f.get_logger = lambda: f._log
    return f


def _grid(w, h, data, res=0.05, ox=-3.0, oy=-2.0):
    m = OccupancyGrid()
    m.info.width = w
    m.info.height = h
    m.info.resolution = res
    m.info.origin.position.x = ox
    m.info.origin.position.y = oy
    m.data = data           # setter 가 array.array('b') 로 바꾼다 (rclpy 수신 msg 와 같은 형)
    return m


SPECIAL = [-128, -127, -2, -1, 0, 1, 48, 49, 50, 51, 99, 100, 101, 126, 127]


def _rand_data(n, rng):
    d = [rng.choice(SPECIAL) if rng.random() < 0.3 else rng.randint(-128, 127) for _ in range(n)]
    d[:len(SPECIAL)] = SPECIAL
    return d


def test_all_256_values():
    data = list(range(-128, 128))
    m = _grid(256, 1, data)
    mask, how = new._build_map_free_mask(m.data)
    assert how == 'numpy'
    assert type(mask) is bytearray
    assert mask == orig_mask(m.data)
    assert [i - 128 for i, b in enumerate(mask) if b] == list(range(0, 50))


@pytest.mark.parametrize('seed', range(5))
def test_random_bytes_equal(seed):
    rng = random.Random(seed)
    w, h = rng.randint(1, 400), rng.randint(1, 300)
    m = _grid(w, h, _rand_data(w * h, rng))
    mask, how = new._build_map_free_mask(m.data)
    assert how == 'numpy'
    assert mask == orig_mask(m.data)
    assert len(mask) == len(m.data)
    # 원본 data 는 건드리지 않았다
    assert isinstance(m.data, array.array) and m.data.typecode == 'b'


def test_edge_inputs():
    assert new._build_map_free_mask(array.array('b')) == (bytearray(), 'numpy')
    # list (buffer 아님) → 원본 경로, 결과 같음
    lst = [-1, 0, 49, 50, 100]
    assert new._build_map_free_mask(lst) == (orig_mask(lst), 'python')
    # bytes ('B', 0..255) 도 같은 의미
    b = bytes(range(256))
    assert new._build_map_free_mask(b)[0] == orig_mask(b)
    # 다른 itemsize buffer 는 numpy 로 해석하지 않는다
    a16 = array.array('h', [-1, 0, 49, 50, 300])
    assert new._build_map_free_mask(a16) == (orig_mask(a16), 'python')


def test_on_map_method_and_map_free_equal():
    rng = random.Random(7)
    w, h = 300, 200
    data = _rand_data(w * h, rng)
    # 자유 공간 덩어리를 만들어 True 도 충분히 나오게
    for j in range(40, 160):
        for i in range(30, 270):
            if rng.random() < 0.97:
                data[j * w + i] = 0
    m = _grid(w, h, data)

    fo, fn = _fake(orig), _fake(new)
    orig.FleetDecisionNode._on_map(fo, m)
    new.FleetDecisionNode._on_map(fn, m)
    assert type(fn._map_free_mask) is bytearray
    assert fn._map_free_mask == fo._map_free_mask
    assert fn._map_msg is m and fn._junc_cache is None and fo._junc_cache is None
    assert '지도 수신 300x200' in fn._log.lines[0] and '[10-10 W1-7] mask' in fn._log.lines[0]
    assert fn._log.lines[0].startswith(fo._log.lines[0])

    # mask 없는 원본 fallback (m.data 직접) 도 같이 비교
    fnull = _fake(orig)
    fnull._map_msg = m
    fnull._map_free_mask = None

    res = m.info.resolution
    n_true = 0
    for k in range(4000):
        x = -3.0 + rng.uniform(-0.5, w * res + 0.5)
        y = -2.0 + rng.uniform(-0.5, h * res + 0.5)
        c = rng.choice([None, 0.0, 0.05, 0.1, 0.3, 0.6])
        a = orig.FleetDecisionNode._map_free(fo, x, y, c)
        b = new.FleetDecisionNode._map_free(fn, x, y, c)
        z = orig.FleetDecisionNode._map_free(fnull, x, y, c)
        assert a == b == z, (x, y, c)
        n_true += a
    assert 200 < n_true < 3800      # 양쪽 결과가 다 나왔다


def _lc_fake(mod, data_holder):
    f = types.SimpleNamespace()
    f._lc_grid = None
    f._lc_data = None
    f.get_clock = lambda: types.SimpleNamespace(now=lambda: 0)
    f._poly_contains = mod.FleetDecisionNode._poly_contains
    return f


def test_local_costmap_footprint_cost_equal():
    rng = random.Random(11)
    W = H = 120
    data = [rng.choice([0, 0, 0, 0, 10, 49, 50, 99, 100, -1, 253 - 256]) for _ in range(W * H)]
    m = _grid(W, H, data, res=0.02, ox=-1.2, oy=-1.2)
    fo, fn = _lc_fake(orig, None), _lc_fake(new, None)
    orig.FleetDecisionNode._on_local_costmap(fo, m)
    new.FleetDecisionNode._on_local_costmap(fn, m)
    assert type(fo._lc_data) is list and isinstance(fn._lc_data, array.array)
    assert len(fo._lc_data) == len(fn._lc_data) and list(fn._lc_data) == fo._lc_data
    for _ in range(600):
        cx, cy = rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5)
        L, Wd, yaw = rng.uniform(0.05, 0.9), rng.uniform(0.05, 0.6), rng.uniform(-math.pi, math.pi)
        poly = []
        for sx, sy in ((L, Wd), (-L, Wd), (-L, -Wd), (L, -Wd)):
            poly.append((cx + sx * math.cos(yaw) - sy * math.sin(yaw), cy + sx * math.sin(yaw) + sy * math.cos(yaw)))
        a = orig.FleetDecisionNode._footprint_max_cost(fo, poly)
        b = new.FleetDecisionNode._footprint_max_cost(fn, poly)
        assert a == b and type(a) is type(b), poly
