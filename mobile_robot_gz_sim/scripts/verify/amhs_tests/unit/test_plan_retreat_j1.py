#!/usr/bin/env python3
# [10-05 D20 J1] fleet_decision_node._plan_retreat 멀어짐 조건 단위 시험 — 새 코드(amhs) 와 bk261005(이전) 를 같은 입력으로 비교
#   python3 test_plan_retreat_j1.py   (ROS 환경 source 필요: rclpy import)
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import importlib.util, math, sys, types
A = _SP.AMHS + '/software/multi_agent_behavior/multi_agent_behavior/'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


NEW = load(A + 'fleet_decision_node.py', 'fd_new')
OLD = load(A + 'fleet_decision_node_bk261005.py', 'fd_old')


def node_cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_plan_retreat')][0]


def fake(cls, me, hist):
    f = types.SimpleNamespace(retreat_away_ratio=0.5, _plan_retreat_why='', _own_hist=hist)
    f._own_pose = lambda: me
    f._ang_wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
    f._retreat_target = lambda d: cls._retreat_target(f, d)
    return f


def run(mod, me, hist, dist, away):
    cls = node_cls(mod)
    f = fake(cls, me, hist)
    r = cls._plan_retreat(f, dist, away)
    return r, f._plan_retreat_why


# 내 이력: +x 로 1 m 달려 (0,0) 에 왔다 (heading 0)
H = [(t, -1.0 + 0.1 * t, 0.0) for t in range(11)]
D1 = math.radians(84.6)
CASES = [
    # (이름, me, hist, dist, away, 기대: 새 코드 후보 kind 또는 None)
    ('standoff 0.3 정면 (상대 0.7 m 앞)', (0, 0, 0.0), H, 0.3, (0.7, 0.0), 'backup'),
    ('standoff 0.3 상대 뒤 (0.7 m 뒤)', (0, 0, 0.0), H, 0.3, (-0.7, 0.0), 'drive'),
    ('standoff 0.3 D1 r2 자세 (상대 좌상 38°)', (-2.620, 2.762, D1), [], 0.3, (-3.085, 3.487), 'backup'),
    ('standoff 0.3 상대 바로 옆 (90°)', (0, 0, 0.0), H, 0.3, (0.0, 0.7), None),
    ('push 0.5 정면', (0, 0, 0.0), H, 0.5, (0.7, 0.0), 'backup'),
    ('push 0.5 비스듬 45°', (0, 0, 0.0), H, 0.5, (0.5, 0.5), 'backup'),
    ('1.0 m 후퇴 정면 (예전 기준 0.5 그대로)', (0, 0, 0.0), H, 1.0, (0.7, 0.0), 'backup'),
    ('1.0 m 후퇴 상대 옆 2 m (gain 0.24<0.5 → 예전처럼 거부)', (0, 0, 0.0), H, 1.0, (0.0, 2.0), None),
    ('away 없음 (junction-escape)', (0, 0, 0.0), H, 1.2, None, 'backup'),
    ('자세 모름', None, H, 0.3, (0.7, 0.0), None),
]
fail = 0
for name, me, hist, dist, away, exp in CASES:
    rn, why = run(NEW, me, hist, dist, away)
    ro, _ = run(OLD, me, hist, dist, away)
    kind = None if rn is None else rn['steps'][-1][0] if rn['steps'][0][0] != 'spin' else 'spin+' + rn['steps'][-1][0]
    ok = (kind == exp) or (exp and kind and kind.endswith(exp))
    fail += not ok
    print(f"{'PASS' if ok else 'FAIL'} {name}: 새 {kind} {('' if rn is None else rn['cand'] + ' ' + str(tuple(round(v, 2) for v in rn['target'])))}"
          f"{'' if rn else ' why=' + why} | 이전 {'None' if ro is None else ro['steps']}")
print('실패', fail)
sys.exit(1 if fail else 0)
