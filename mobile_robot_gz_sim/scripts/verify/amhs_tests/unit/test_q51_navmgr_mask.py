#!/usr/bin/env python3
# [10-07 Q51 (다)] navigation_manager_cmd_node._timer_callback: 관제 pause (/nav_pause_flag 래치) 중에는 Windows 로 올리는
#   ros_nav_pause·ros_nav_obstacle_detected 를 0 으로. 래치가 풀리면 실제 값. 파라미터 false 면 예전 (백업 bk261007) 과 같다.
#   PYTHONDONTWRITEBYTECODE=1 python3 test_q51_navmgr_mask.py   (ROS 환경 source 필요)
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import importlib.util, sys, threading, types
sys.dont_write_bytecode = True
D = _SP.AMHS + '/software/navigation/navigation_manager/navigation_manager/'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


NEW = load(D + 'navigation_manager_cmd_node.py', 'nm_new')
OLD = load(D + 'navigation_manager_cmd_node_bk261007.py', 'nm_old')
RES = []


def check(c, w):
    RES.append(bool(c)); print(('PASS ' if c else 'FAIL ') + w)


def cls(mod):
    return [v for v in vars(mod).values() if isinstance(v, type) and '_timer_callback' in vars(v)][0]


class Log:
    def __init__(self): self.msgs = []
    def info(self, m, **k): self.msgs.append(m)
    warn = warning = error = debug = info


class Pub:
    def __init__(self): self.sent = []
    def publish(self, m): self.sent.append(m)


def mk(mod, mask=True, latched=False, cp=False, ac=False, sc=False):
    C = cls(mod)
    f = C.__new__(C)
    d = f.__dict__
    d.update(_state_lock=threading.Lock(), _goal_status=None, _controller_pause_flag=cp, _path_agent_collision=ac,
             _path_static_collision=sc, _nav_pause_latched=latched, _mask_bits_in_op_pause=mask,
             _nav2_monitoring_data=types.SimpleNamespace(ros_nav_pause=None, ros_nav_obstacle_detected=None),
             _monitoring_publisher=Pub(), _log=Log())
    f._update_nav2_status = lambda s: None
    f.get_logger = lambda: d['_log']
    return f


def bits(f):
    f._timer_callback()
    m = f._monitoring_publisher.sent[-1]
    return (bool(m.ros_nav_pause), bool(m.ros_nav_obstacle_detected))


combos = [(cp, ac, sc) for cp in (0, 1) for ac in (0, 1) for sc in (0, 1)]
ok = all(bits(mk(NEW, latched=True, cp=a, ac=b, sc=c)) == (False, False) for a, b, c in combos)
check(ok, 'Q51 관제 pause 중 (래치 true): 8가지 조합 모두 Windows 로 0/0')
ok = all(bits(mk(NEW, latched=False, cp=a, ac=b, sc=c)) == bits(mk(OLD, latched=False, cp=a, ac=b, sc=c))
         == (bool(a or b), bool(c)) for a, b, c in combos)
check(ok, 'Q51 관제 pause 아님: 실제 값 (pause = fleet pause OR agent 충돌, obstacle = 정적 충돌), 백업과 같다')
ok = all(bits(mk(NEW, mask=False, latched=True, cp=a, ac=b, sc=c)) == bits(mk(OLD, latched=True, cp=a, ac=b, sc=c))
         == (bool(a or b), bool(c)) for a, b, c in combos)
check(ok, 'Q51 파라미터 false: 관제 pause 중에도 실제 값 = 백업 (원복용)')
f = mk(NEW, latched=True, cp=1, sc=1)
check(bits(f) == (False, False) and any('Q51' in m for m in f._log.msgs), 'Q51 가린 값이 있으면 로그에 표시 (실제 값 1/0/1 은 그대로 찍음)')
f._nav_pause_latched = False
check(bits(f) == (True, True), 'Q51 관제 resume (래치 false) 다음 주기부터 실제 값 다시 올림 (재감지)')
src = open(D + 'navigation_manager_cmd_node.py', encoding='utf-8').read()
check("declare_parameter('mask_bits_during_operator_pause', True)" in src, 'Q51 파라미터 기본 true')
import yaml
y = yaml.safe_load(open(D + '../config/navigation_manager.yaml'))
check(y['navigation_manager_node']['ros__parameters'].get('mask_bits_during_operator_pause') is True, 'Q51 yaml true')
print(f'PASS {sum(RES)}  FAIL {len(RES) - sum(RES)}')
sys.exit(0 if all(RES) else 1)
