#!/usr/bin/env python3
"""[09-28 미결 4] nav_stuck_manager 관제 pause 로그 수준 — 현행과 초안 비교 (노드를 같은 프로세스에서 만들고 콜백을 직접 부른다).

현행: 관제 pause 시작·해제마다 INFO 두 줄. 교차로 흐름제어 pause(0.1 s)마다 남는다.
초안: 시작은 DEBUG, 해제는 PAUSE_LOG_MIN_SEC(5 s) 이상일 때만 INFO. 시계 동작(reference_time 이동)은 같다.
    source install/setup.bash && ROS_DOMAIN_ID=97 python3 test_nav_stuck_pause_log_units.py
    NS_MODULE=<초안 경로> ROS_DOMAIN_ID=97 python3 test_nav_stuck_pause_log_units.py
"""
import importlib.util
import os
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import Bool

if os.environ.get('NS_MODULE'):
    _spec = importlib.util.spec_from_file_location('ns_under_test', os.environ['NS_MODULE'])
    _mod = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_mod)
    LABEL = f"NS_MODULE={os.environ['NS_MODULE']}"
else:
    from navigation_manager import nav_stuck_manager_node as _mod
    LABEL = '현행 install (amhs)'

FAIL = 0


def check(name, cond, detail=''):
    global FAIL
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}", flush=True)
    if not cond:
        FAIL += 1


class LogRec:
    def __init__(self):
        self.lines = []

    def _mk(self, lvl):
        def f(m, *a, **k):
            self.lines.append((lvl, str(m)))
        return f

    def __getattr__(self, name):
        if name in ('debug', 'info', 'warn', 'warning', 'error', 'fatal'):
            return self._mk(name)
        raise AttributeError(name)


class FakeClock:
    def __init__(self, clock_type, ns):
        self.clock_type, self.ns = clock_type, ns

    def now(self):
        return Time(nanoseconds=self.ns, clock_type=self.clock_type)


def main():
    rclpy.init()
    n = _mod.StuckManagerNode()
    print(f'대상: {LABEL}')
    rec = LogRec()
    n.get_logger = lambda: rec
    real = n.get_clock()
    clk = FakeClock(real.clock_type, real.now().nanoseconds)
    n.get_clock = lambda: clk
    t0 = clk.now()
    n.reference_time = t0

    def pause_for(sec):
        rec.lines.clear()
        n.nav_pause_callback(Bool(data=True))
        clk.ns += int(sec * 1e9)
        n.nav_pause_callback(Bool(data=False))
        return [(lvl, m) for lvl, m in rec.lines if '관제 pause' in m]

    print('[L] 짧은 흐름제어 pause 0.1 s')
    before = n.reference_time
    lines = pause_for(0.1)
    shift = (n.reference_time - before).nanoseconds / 1e9
    print(f'  [현상] {lines}')
    check('L1 시계는 0.1 s 밀린다 (동작 불변)', abs(shift - 0.1) < 1e-6, shift)
    check('L2 INFO 줄 없음 (DEBUG 만)', not [m for lvl, m in lines if lvl != 'debug'], lines)

    print('[M] 긴 관제 pause 30 s')
    before = n.reference_time
    lines = pause_for(30.0)
    shift = (n.reference_time - before).nanoseconds / 1e9
    print(f'  [현상] {lines}')
    check('M1 시계는 30 s 밀린다', abs(shift - 30.0) < 1e-6, shift)
    check('M2 해제 INFO 1줄 (30.0초)', [m for lvl, m in lines if lvl == 'info' and '30.0초' in m], lines)

    print(f"\n결과: {'모두 통과' if FAIL == 0 else f'{FAIL}건 NG'}  ({LABEL})")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if FAIL else 0)


if __name__ == '__main__':
    main()
