#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""주행 중인 실제 스택에 회복 모드를 주입해 velocity_modifier 를 통합 검증한다.

단위 시험(verify_velocity_modifier.py)은 합성 지령으로 데드밴드 보정을 확인한다.
여기서는 **실제 컨트롤러(FollowPath)가 내는 cmd_vel 스트림**에 대해 같은 규칙이
지켜지는지 본다. sim 에서 회복 서브트리를 자연스럽게 유발하기 어려우므로
`/robot_status` 에 RECOVERY_RUNNING 을 주입해 recovery_mode_ 만 켠다.

확인 항목
  R1. 입력(cmd_vel_adjusted) -> 출력(cmd_vel) 이 매 샘플마다 규칙과 일치하는가
      - 빠른 쪽 바퀴 >= 데드밴드 : 그대로 통과
      - 빠른 쪽 바퀴 <  데드밴드 : 공통 배율로 올리고 곡률 보존
  R2. 보정이 감속을 유발하지 않는가
  R3. 회복 모드 주입 중에도 로봇이 목표에 도착하는가
"""
import argparse
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from navigation_monitoring_msgs.msg import NavigationMonitoring

WHEEL_SEP = 0.526
MIN_WHEEL = 0.02
RATIO_MAX_LIN = 0.30      # declare 기본값 (헤더 주석 0.35 는 죽은 값)
RATIO_MAX_ANG = 0.20


def max_wheel(v, w):
    hb = WHEEL_SEP / 2.0
    return max(abs(v - w * hb), abs(v + w * hb))


def expected(v, w):
    """변경 후 코드가 회복 모드에서 내야 하는 값."""
    mw = max_wheel(v, w)
    if not (mw > 1e-9 and mw < MIN_WHEEL):
        return v, w
    s = MIN_WHEEL / mw
    nv, nw = v * s, w * s
    clip = 1.0
    if RATIO_MAX_LIN > 0 and abs(nv) > RATIO_MAX_LIN:
        clip = min(clip, RATIO_MAX_LIN / abs(nv))
    if RATIO_MAX_ANG > 0 and abs(nw) > RATIO_MAX_ANG:
        clip = min(clip, RATIO_MAX_ANG / abs(nw))
    if s * clip <= 1.0:
        return v, w
    return nv * clip, nw * clip


class R(Node):
    def __init__(self):
        super().__init__('verify_recovery_inline')
        self.lock = threading.Lock()
        self.inp = []
        self.out = []
        self.reached = False
        self.pub = self.create_publisher(String, '/robot_status', 10)
        self.create_subscription(Twist, '/cmd_vel_adjusted', self._i, 100)
        self.create_subscription(Twist, '/cmd_vel', self._o, 100)
        self.create_subscription(NavigationMonitoring, '/ros2_nav2_monitoring_data',
                                 self._m, 10)

    def _i(self, m):
        with self.lock:
            self.inp.append((time.time(), m.linear.x, m.angular.z))

    def _o(self, m):
        with self.lock:
            self.out.append((time.time(), m.linear.x, m.angular.z))

    def _m(self, m):
        if m.ros_nav_is_destination_reached:
            self.reached = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=60.0)
    args = ap.parse_args()

    rclpy.init()
    n = R()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(2.0)

    with n.lock:
        n.inp.clear()
        n.out.clear()
    t0 = time.time()
    msg = String()
    msg.data = 'RECOVERY_RUNNING'
    while time.time() - t0 < args.seconds:
        n.pub.publish(msg)
        time.sleep(0.1)
    # 원상복구: robot_status_manager 가 다시 발행하도록 두면 되지만,
    # 즉시 해제 신호를 한 번 준다.
    msg.data = 'RECOVERY_SUCCESS'
    for _ in range(5):
        n.pub.publish(msg)
        time.sleep(0.1)
    time.sleep(1.0)

    with n.lock:
        inp = list(n.inp)
        out = list(n.out)

    # 입력/출력 짝짓기: 순서가 보장되므로 같은 인덱스끼리 비교.
    k = min(len(inp), len(out))
    off = len(out) - k
    bad = []
    boosted = 0
    slowed = 0
    for i in range(k):
        _, v, w = inp[i]
        _, ov, ow = out[i + off]
        ev, ew = expected(v, w)
        if abs(ov - ev) > 2e-3 or abs(ow - ew) > 2e-3:
            bad.append((i, (v, w), (ov, ow), (ev, ew)))
        if abs(ov) > abs(v) + 1e-6 or abs(ow) > abs(w) + 1e-6:
            boosted += 1
        if max_wheel(ov, ow) + 1e-9 < max_wheel(v, w):
            slowed += 1

    print(f'  샘플 {k}개 (입력 {len(inp)}, 출력 {len(out)})')
    print(f'  보정이 개입한 샘플: {boosted}')
    ok1 = len(bad) == 0 and k > 100
    print(f'  [{"PASS" if ok1 else "FAIL"}] R1: 모든 샘플이 규칙과 일치 '
          f'(불일치 {len(bad)})')
    for b in bad[:5]:
        print(f'      idx={b[0]} in={b[1]} out={b[2]} expected={b[3]}')
    ok2 = slowed == 0
    print(f'  [{"PASS" if ok2 else "FAIL"}] R2: 보정이 감속을 유발하지 않음 '
          f'(감속 샘플 {slowed})')
    ok3 = n.reached
    print(f'  [{"PASS" if ok3 else "FAIL"}] R3: 주입 중에도 목표 도착 발생')

    ex.shutdown()
    n.destroy_node()
    rclpy.shutdown()
    return 0 if (ok1 and ok2 and ok3) else 1


if __name__ == '__main__':
    sys.exit(main())
