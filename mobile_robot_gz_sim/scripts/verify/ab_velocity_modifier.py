#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""velocity_modifier 변경 전/후 동작 A/B 비교.

같은 자극을 (a) 현재 amhs HEAD 빌드와 (b) 변경 전(git 01617ff) 빌드에 각각 넣어
출력이 어떻게 달라지는지 나란히 찍는다. "무엇이 바뀌었는지" 를 눈으로 확인하고,
성능 차이(유실/역전)가 변경 때문인지 가리는 용도.

변경 전 빌드는 amhs 를 건드리지 않고 git show 로 꺼내 별도 워크스페이스에
velocity_modifier_old 라는 이름으로 빌드한 것이다.

사용법:
  source /opt/ros/jazzy/setup.bash
  source "$MY_WS_DIR"/install/setup.bash
  source <scratch>/old_ws/install/setup.bash
  python3 ab_velocity_modifier.py
"""

import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy,
                       QoSHistoryPolicy)

from geometry_msgs.msg import Twist
from std_msgs.msg import String
from robot_interfaces.msg import ModifierControl

WHEEL_SEP = 0.526


def max_wheel(v, w):
    hb = WHEEL_SEP / 2.0
    return max(abs(v - w * hb), abs(v + w * hb))


class Probe(Node):
    def __init__(self):
        super().__init__('vm_ab_probe')
        self.rx = []
        self.lock = threading.Lock()
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_adjusted', 2000)
        tl = QoSProfile(depth=10, history=QoSHistoryPolicy.KEEP_LAST,
                        reliability=QoSReliabilityPolicy.RELIABLE,
                        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_ctrl = self.create_publisher(ModifierControl, '/velocity_modifier/control', tl)
        self.pub_status = self.create_publisher(String, '/robot_status', 10)
        self.create_subscription(Twist, '/cmd_vel', self._on, 2000)

    def _on(self, m):
        with self.lock:
            self.rx.append((m.linear.x, m.angular.z))

    def clear(self):
        with self.lock:
            self.rx.clear()

    def got(self):
        with self.lock:
            return list(self.rx)

    def wait_peers(self, timeout=15.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if (self.pub_cmd.get_subscription_count() > 0
                    and self.pub_ctrl.get_subscription_count() > 0
                    and self.pub_status.get_subscription_count() > 0
                    and self.count_publishers('/cmd_vel') > 0):
                time.sleep(0.6)
                return True
            time.sleep(0.1)
        return False

    def mode(self, ct, a, b):
        m = ModifierControl()
        m.command_type = ct
        m.linear_value = float(a)
        m.angular_value = float(b)
        self.pub_ctrl.publish(m)
        time.sleep(0.3)

    def status(self, s, n=3):
        for _ in range(n):
            msg = String()
            msg.data = s
            self.pub_status.publish(msg)
            time.sleep(0.05)
        time.sleep(0.25)

    def one(self, v, w, timeout=3.0):
        self.clear()
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_cmd.publish(t)
        t0 = time.time()
        while time.time() - t0 < timeout:
            g = self.got()
            if g:
                return g[0]
            time.sleep(0.01)
        return None

    def burst(self, hz, n):
        period = 1.0 / hz
        self.clear()
        t0 = time.perf_counter()
        for i in range(n):
            t = Twist()
            t.linear.x = 0.0001 * (i + 1)
            self.pub_cmd.publish(t)
            nxt = t0 + (i + 1) * period
            while time.perf_counter() < nxt:
                pass
        t1 = time.time()
        while time.time() - t1 < 10.0:
            if len(self.got()) >= n:
                break
            time.sleep(0.02)
        g = self.got()
        inv = sum(1 for i in range(len(g) - 1) if g[i][0] >= g[i + 1][0] + 1e-12)
        return n - len(g), inv


PROBES = [
    ('STANDARD_LIMIT(0.2,0.3)  in(0.500, 0.300)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 0.2, 0.3), None, (0.5, 0.3)),
    ('STANDARD_LIMIT(0.6,0.1)  in(0.500, 0.300)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 0.6, 0.1), None, (0.5, 0.3)),
    ('STANDARD_SCALE(0.5)      in(0.500, 0.300)',
     ('mode', ModifierControl.TYPE_SPEED_SCALE, 0.5, 0.0), None, (0.5, 0.3)),
    ('RATIO_LIMIT(0.2,0.3)     in(0.100, 0.500)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT_SCALE, 0.2, 0.3), None, (0.1, 0.5)),
    ('RECOVERY 제자리선회       in(-0.013,-0.274)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9), 'RECOVERY_RUNNING',
     (-0.0132, -0.2736)),
    ('RECOVERY 미소직진         in(0.0116, 0.00015)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9), 'RECOVERY_RUNNING',
     (0.0116, 0.00015)),
    ('RECOVERY 순수직진         in(0.005, 0.000)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9), 'RECOVERY_RUNNING',
     (0.005, 0.0)),
    ('RECOVERY 미소곡선         in(0.004, 0.010)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9), 'RECOVERY_RUNNING',
     (0.004, 0.01)),
    ('RECOVERY 충분히빠름       in(0.300, 0.100)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9), 'RECOVERY_RUNNING',
     (0.3, 0.1)),
    ('RECOVERY 정지             in(0.000, 0.000)',
     ('mode', ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9), 'RECOVERY_RUNNING',
     (0.0, 0.0)),
]


def run_variant(pkg, exe, log_path, extra_args=None):
    logf = open(log_path, 'w')
    cmd = ['ros2', 'run', pkg, exe]
    if extra_args:
        cmd += extra_args
    proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid)
    rclpy.init()
    p = Probe()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(p)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    out = {}
    try:
        if not p.wait_peers():
            raise RuntimeError(f'{pkg} 연결 실패')
        for label, mode, status, cmdvel in PROBES:
            p.mode(mode[1], mode[2], mode[3])
            p.status(status if status else 'IDLE')
            out[label] = p.one(*cmdvel)
        # stress
        p.mode(ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9)
        p.status('IDLE')
        for hz in (400.0, 2000.0):
            out[f'STRESS {int(hz)}Hz x1000 (유실, 역전)'] = p.burst(hz, 1000)
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        logf.close()
        ex.shutdown()
        th.join(timeout=3.0)
        p.destroy_node()
        rclpy.shutdown()
    return out


def fmt(val):
    if val is None:
        return '   (응답없음)      '
    if isinstance(val, tuple) and len(val) == 2 and isinstance(val[0], int):
        return f' 유실{val[0]:4d} 역전{val[1]:3d} '
    return f'({val[0]:+9.5f},{val[1]:+9.5f})'


def main():
    print('변경 전(01617ff) 실행 중...')
    old = run_variant('velocity_modifier_old', 'velocity_modifier_node',
                      '/tmp/vm_ab_old.log',
                      ['--ros-args', '--log-level', 'warn'])
    time.sleep(2.0)
    print('변경 후(HEAD) 실행 중...')
    new = run_variant('velocity_modifier', 'velocity_modifier_node',
                      '/tmp/vm_ab_new.log',
                      ['--ros-args', '--log-level', 'warn'])

    keys = list(old.keys())
    w = max(len(k) for k in keys)
    print('\n' + '=' * (w + 50))
    print(f'{"자극".ljust(w)} | {"변경 전".center(21)} | {"변경 후".center(21)} | 차이')
    print('-' * (w + 50))
    for k in keys:
        a, b = old.get(k), new.get(k)
        same = (a == b) or (
            isinstance(a, tuple) and isinstance(b, tuple) and len(a) == 2
            and all(isinstance(x, float) for x in a + b)
            and abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9)
        print(f'{k.ljust(w)} | {fmt(a)} | {fmt(b)} | {"동일" if same else "*** 다름"}')
    print('=' * (w + 50))
    return 0


if __name__ == '__main__':
    sys.exit(main())
