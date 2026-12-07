#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""velocity_modifier 의 서비스 인터페이스 검증.

토픽 `/velocity_modifier/control` (robot_interfaces/ModifierControl) 과 같은 기능을
서비스 `/velocity_modifier/set_control` (robot_interfaces/srv/SetVelocityModifier) 로도
쓸 수 있어야 한다. 기존 토픽 경로는 그대로 동작해야 한다.

  V1. 서비스로 세 모드를 설정하면 실제 cmd_vel 출력이 그에 맞게 바뀐다
  V2. 응답의 applied 가 실제 적용된 값과 일치한다 (제한이 걸린 경우 포함)
  V3. 알 수 없는 command_type 은 거부되고 모드가 바뀌지 않는다
  V4. 토픽 경로가 여전히 동작하고, 두 경로가 같은 상태를 만진다
"""
import math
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
from robot_interfaces.srv import SetVelocityModifier

res = []


def check(name, ok, detail=''):
    res.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))


def close(a, b, tol=1e-4):
    return abs(a - b) <= tol


class H(Node):
    def __init__(self):
        super().__init__('vm_service_verify')
        self.lock = threading.Lock()
        self.rx = []
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_adjusted', 100)
        tl = QoSProfile(depth=10, history=QoSHistoryPolicy.KEEP_LAST,
                        reliability=QoSReliabilityPolicy.RELIABLE,
                        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_ctrl = self.create_publisher(ModifierControl,
                                              '/velocity_modifier/control', tl)
        self.pub_status = self.create_publisher(String, '/robot_status', 10)
        self.create_subscription(Twist, '/cmd_vel', self._on, 200)
        self.cli = self.create_client(SetVelocityModifier,
                                      '/velocity_modifier/set_control')

    def _on(self, m):
        with self.lock:
            self.rx.append((m.linear.x, m.angular.z))

    def wait_peers(self, timeout=20.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if (self.pub_cmd.get_subscription_count() > 0
                    and self.count_publishers('/cmd_vel') > 0
                    and self.cli.service_is_ready()):
                time.sleep(0.5)
                return True
            self.cli.wait_for_service(timeout_sec=0.2)
            time.sleep(0.1)
        return False

    def call(self, ctype, lin, ang, timeout=5.0):
        req = SetVelocityModifier.Request()
        req.control.command_type = ctype
        req.control.linear_value = float(lin)
        req.control.angular_value = float(ang)
        fut = self.cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def topic_set(self, ctype, lin, ang):
        m = ModifierControl()
        m.command_type = ctype
        m.linear_value = float(lin)
        m.angular_value = float(ang)
        self.pub_ctrl.publish(m)
        time.sleep(0.4)

    def roundtrip(self, v, w, timeout=3.0):
        with self.lock:
            self.rx.clear()
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_cmd.publish(t)
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if self.rx:
                    return self.rx[0]
            time.sleep(0.01)
        raise AssertionError(f'no /cmd_vel for ({v}, {w})')


def main():
    log = open('/tmp/vm_service_verify.log', 'w')
    proc = subprocess.Popen(
        ['ros2', 'run', 'velocity_modifier', 'velocity_modifier_node'],
        stdout=log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    rclpy.init()
    h = H()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(h)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if not h.wait_peers():
            print('FATAL: 노드/서비스에 연결되지 않음')
            return 2
        print('  서비스 /velocity_modifier/set_control 연결됨')

        print('\n=== V1/V2. 서비스로 모드 설정 ===')
        r = h.call(ModifierControl.TYPE_SPEED_LIMIT, 0.2, 0.3)
        o = h.roundtrip(0.5, 0.3)
        check('STANDARD_LIMIT: 서비스 성공 응답', r is not None and r.success,
              f'msg="{r.message if r else None}"')
        check('STANDARD_LIMIT: 출력 (0.5,0.3)->(0.2,0.12)',
              close(o[0], 0.2) and close(o[1], 0.12), f'out={o}')
        check('STANDARD_LIMIT: applied 가 요청과 일치',
              r is not None and close(r.applied.linear_value, 0.2)
              and close(r.applied.angular_value, 0.3),
              f'applied=({r.applied.linear_value}, {r.applied.angular_value})' if r else '')

        r = h.call(ModifierControl.TYPE_SPEED_SCALE, 0.5, 0.0)
        o = h.roundtrip(0.5, 0.3)
        check('STANDARD_SCALE 0.5: 출력 (0.25,0.15)',
              close(o[0], 0.25) and close(o[1], 0.15), f'out={o}')

        r = h.call(ModifierControl.TYPE_SPEED_LIMIT_SCALE, 0.2, 0.3)
        o = h.roundtrip(0.1, 0.5)
        check('RATIO_LIMIT_SCALE: 출력 (0.06,0.3)',
              close(o[0], 0.06) and close(o[1], 0.3), f'out={o}')

        print('\n=== V2. 제한이 걸리면 applied 에 드러난다 ===')
        r = h.call(ModifierControl.TYPE_SPEED_SCALE, 5.0, 0.0)
        o = h.roundtrip(0.3, 0.1)
        check('scale=5.0 요청이 1.0 으로 제한됨',
              r is not None and r.success and close(r.applied.linear_value, 1.0),
              f'applied={r.applied.linear_value if r else None}, msg="{r.message if r else None}"')
        check('제한된 값이 실제 출력과 일치 (증폭 없음)',
              close(o[0], 0.3) and close(o[1], 0.1), f'out={o}')

        r = h.call(ModifierControl.TYPE_SPEED_SCALE, -1.0, 0.0)
        o = h.roundtrip(0.3, 0.1)
        check('scale=-1.0 요청이 0.0 으로 제한됨',
              r is not None and close(r.applied.linear_value, 0.0),
              f'applied={r.applied.linear_value if r else None}')
        check('부호 반전 없이 정지', close(o[0], 0.0) and close(o[1], 0.0), f'out={o}')

        print('\n=== V3. 알 수 없는 command_type ===')
        h.call(ModifierControl.TYPE_SPEED_LIMIT, 0.2, 0.3)      # 기준 모드
        r = h.call(99, 1.0, 1.0)
        o = h.roundtrip(0.5, 0.3)
        check('알 수 없는 타입은 success=false',
              r is not None and not r.success, f'msg="{r.message if r else None}"')
        check('거부 시 모드가 바뀌지 않는다 (직전 LIMIT 유지)',
              close(o[0], 0.2) and close(o[1], 0.12), f'out={o}')
        check('거부 시 applied 가 현재 유지 중인 값',
              r is not None and r.applied.command_type == ModifierControl.TYPE_SPEED_LIMIT
              and close(r.applied.linear_value, 0.2),
              f'applied=(type {r.applied.command_type}, {r.applied.linear_value})' if r else '')

        print('\n=== V4. 토픽 경로도 그대로 동작 ===')
        h.topic_set(ModifierControl.TYPE_SPEED_SCALE, 0.5, 0.0)
        o = h.roundtrip(0.5, 0.3)
        check('토픽으로 SCALE 0.5 설정',
              close(o[0], 0.25) and close(o[1], 0.15), f'out={o}')

        h.topic_set(ModifierControl.TYPE_SPEED_SCALE, 5.0, 0.0)
        o = h.roundtrip(0.3, 0.1)
        check('토픽 경로도 같은 clamp 를 받는다 (같은 코드 경로)',
              close(o[0], 0.3) and close(o[1], 0.1), f'out={o}')

        # 서비스 -> 토픽 -> 서비스 로 번갈아 설정해도 한 상태를 공유하는가
        h.call(ModifierControl.TYPE_SPEED_LIMIT, 0.6, 0.1)
        o1 = h.roundtrip(0.5, 0.3)
        h.topic_set(ModifierControl.TYPE_SPEED_LIMIT, 0.2, 0.3)
        o2 = h.roundtrip(0.5, 0.3)
        r = h.call(ModifierControl.TYPE_SPEED_LIMIT, 0.6, 0.1)
        o3 = h.roundtrip(0.5, 0.3)
        check('서비스<->토픽 교차 설정이 같은 상태를 만진다',
              close(o1[0], 0.5 / 3.0) and close(o2[0], 0.2) and close(o3[0], 0.5 / 3.0),
              f'{o1} -> {o2} -> {o3}')

    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        log.close()
        ex.shutdown()
        th.join(timeout=3.0)
        h.destroy_node()
        rclpy.shutdown()

    nf = sum(1 for _, ok, _ in res if not ok)
    print('\n' + '=' * 62)
    print(f'서비스 인터페이스: {len(res)-nf}/{len(res)} 통과')
    for n_, ok, d in res:
        if not ok:
            print(f'  - {n_}  {d}')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
