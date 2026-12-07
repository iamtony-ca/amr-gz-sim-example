#!/usr/bin/env python3
# [10-06 D12 버그 A] 자기 속도 명령 echo 를 '외부 속도 명령' 으로 오인하는지 — NEW = amhs, OLD = _bk261006h (D 반영, 수정 전).
#   같은 틱에 상한 0.10 → 복원 1.0 을 내보낸 뒤 0.10 echo 가 늦게 오는 순서 (sim D12 r1 14:59:39.506~.508) 를 그대로 재현.
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import collections, importlib.util, sys, types
from rclpy.time import Time

A = _SP.AMHS + '/software/multi_agent_behavior/multi_agent_behavior/'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


NEW, OLD = load(A + 'fleet_decision_node.py', 'fdn'), load(A + 'fleet_decision_node_bk261006h.py', 'fdo')
RES = []


def check(c, w):
    RES.append(bool(c)); print(('PASS ' if c else 'FAIL ') + w)


class Pub:
    def __init__(self): self.sent = []
    def publish(self, m): self.sent.append(m)


class Log:
    def __init__(self): self.msgs = []
    def __getattr__(self, n): return lambda m, *a, **k: self.msgs.append((n, m))


def fake(mod):
    cls = [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, '_on_speed_ctrl')][0]
    f = types.SimpleNamespace(t=1000 * 10**9, pub_speed_ctrl=Pub(), log=Log(), _last_speed_cmd=None, _external_speed_ctrl=None,
                              _speed_limited=False, _pre_slow_active=False, _v2_mode='slow',
                              _own_speed_hist=collections.deque(maxlen=8))
    f.get_clock = lambda: types.SimpleNamespace(now=lambda: Time(nanoseconds=f.t))
    f.get_logger = lambda: f.log
    for n in ('_v2_set_speed_limit', '_v2_restore_speed', '_on_speed_ctrl'):
        setattr(f, n, types.MethodType(getattr(cls, n), f))
    return f


def echo(f, k):
    f.t += int(0.002 * 1e9)
    f._on_speed_ctrl(f.pub_speed_ctrl.sent[k])


for name, mod in (('NEW', NEW), ('OLD', OLD)):
    f = fake(mod)
    f._v2_set_speed_limit(0.10, 0.3)          # 감속 대기 속도 재적용
    f._v2_restore_speed('pause')              # 같은 틱 정지 격상 복원
    echo(f, 0); echo(f, 1)                    # echo 가 늦게 도착
    ext = f._external_speed_ctrl
    f._v2_restore_speed('next')
    last = f.pub_speed_ctrl.sent[-1]
    if name == 'NEW':
        check(ext is None and int(last.command_type) == 2 and abs(last.linear_value - 1.0) < 1e-6,
              'NEW: 자기 0.10 echo 를 외부로 기억하지 않음 → 다음 복원은 SCALE 1.0')
    else:
        check(ext is not None and abs(ext.linear_value - 0.10) < 1e-6 and abs(last.linear_value - 0.10) < 1e-6,
              'OLD: 버그 재현 — 0.10 echo 를 외부로 기억 → 다음 복원도 0.10')
f = fake(NEW)
f._v2_set_speed_limit(0.10, 0.3)
m = NEW.ModifierControl(); m.command_type = 1; m.linear_value = 0.3; m.angular_value = 0.5
f.t += int(0.01 * 1e9); f._on_speed_ctrl(m)
check(f._external_speed_ctrl is m, 'NEW: 진짜 외부 명령 (0.3) 은 기억')
f = fake(NEW)
f._v2_set_speed_limit(0.10, 0.3)
f.t += int(3.0 * 1e9)
f._on_speed_ctrl(f.pub_speed_ctrl.sent[0])
check(f._external_speed_ctrl is not None, 'NEW: 2 s 넘게 지난 같은 값은 외부로 본다 (창 2 s)')
print(f'PASS {sum(RES)}  FAIL {len(RES) - sum(RES)}')
sys.exit(0 if all(RES) else 1)
