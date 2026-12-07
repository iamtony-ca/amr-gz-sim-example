#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""주행 초기 각속도 제한이 "실제로 걸리는" 상황을 만들어 확인한다.

일반 롱런 경로(P1..P6)는 초기 2.5초 안에 각속도가 0.45 rad/s 를 넘지 않아서
새 상한(0.5)이 구속력을 갖지 않는다. 회귀가 없다는 뜻이지만, 상한이 동작하는
것을 본 것은 아니다. 여기서는 로봇 **바로 뒤** 목표를 줘서 출발 즉시 큰 선회를
요구하고, 그 구간의 입력/출력 각속도를 비교한다.

[주의] 이 스크립트는 메커니즘 확인용이라 `/move_command` 를 직접 발행한다
(winros_bridge 경유 아님). 종단 검증은 fake_fleet_server.py 쪽에서 한다.
"""
import argparse
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import String, UInt8
from geometry_msgs.msg import Pose, Twist
from navigation_command_msgs.msg import NavigationCommand
from navigation_monitoring_msgs.msg import NavigationMonitoring

ANG_LIMIT = 0.5
PHASE1_LIN, PHASE2_LIN = 0.1, 0.3
PHASE1_END, PHASE2_END = 1.0, 2.5
EDGE_GUARD = 0.15


def common_scale(v, w, lin_max, ang_max):
    s = 1.0
    if lin_max > 0 and abs(v) > lin_max:
        s = min(s, lin_max / abs(v))
    if ang_max > 0 and abs(w) > ang_max:
        s = min(s, ang_max / abs(w))
    return s


def pose(x, y, yaw_deg):
    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    h = math.radians(yaw_deg) * 0.5
    p.orientation.z = math.sin(h)
    p.orientation.w = math.cos(h)
    return p


class T(Node):
    def __init__(self):
        super().__init__('verify_startup_limit_tight')
        self.lock = threading.Lock()
        self.status = ''
        self.t0 = None
        self.inp, self.out = [], []
        self.mon = None
        self.pub_move = self.create_publisher(NavigationCommand, '/move_command', 10)
        self.pub_stop = self.create_publisher(UInt8, '/stop_command', 10)
        self.create_subscription(String, '/robot_status', self._st, 20)
        self.create_subscription(Twist, '/cmd_vel_adjusted', self._i, 500)
        self.create_subscription(Twist, '/cmd_vel', self._o, 500)
        self.create_subscription(NavigationMonitoring, '/ros2_nav2_monitoring_data',
                                 self._m, 10)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _st(self, m):
        with self.lock:
            if m.data == 'DRIVING' and self.status != 'DRIVING':
                self.t0 = self.now()
            elif m.data != 'DRIVING':
                self.t0 = None
            self.status = m.data

    def _i(self, m):
        with self.lock:
            self.inp.append((self.now(), m.linear.x, m.angular.z, self.t0))

    def _o(self, m):
        with self.lock:
            self.out.append((self.now(), m.linear.x, m.angular.z))

    def _m(self, m):
        with self.lock:
            self.mon = m

    def take(self):
        with self.lock:
            i, o = list(self.inp), list(self.out)
            self.inp.clear(); self.out.clear()
            return i, o

    def snap(self):
        with self.lock:
            return self.mon

    def move(self, seq, pts):
        c = NavigationCommand()
        c.goal_cnt = len(pts)
        c.cmd_seq_num = seq
        c.goal_poses = [pose(*p) for p in pts]
        c.from_node_id = [i + 1 for i in range(len(pts))]
        c.to_node_id = [i + 2 for i in range(len(pts))]
        self.pub_move.publish(c)

    def stop(self, v=250):
        m = UInt8(); m.data = v
        self.pub_stop.publish(m)

    def wait_for(self, pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            m = self.snap()
            if m is not None and pred(m):
                return True
            time.sleep(0.05)
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--turns', type=int, default=6)
    args = ap.parse_args()

    rclpy.init()
    n = T()
    n.set_parameters([rclpy.parameter.Parameter(
        'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(3.0)

    for _ in range(3):
        n.stop(); time.sleep(0.6)
    time.sleep(4.0)

    # 로봇 바로 뒤/옆의 짧은 목표를 번갈아 준다 -> 출발 즉시 큰 선회가 필요하다.
    legs = [(-1.2, 0.0, 180.0), (0.0, 0.0, 0.0),
            (-1.0, 1.0, 90.0), (0.0, 0.0, 0.0),
            (-1.0, -1.0, -90.0), (0.0, 0.0, 0.0)]
    n.take()
    seq = 130
    for i in range(args.turns):
        x, y, yaw = legs[i % len(legs)]
        seq += 1
        n.move(seq, [(x, y, yaw)])
        n.wait_for(lambda m: m.ros_nav_driving, 30.0)
        time.sleep(6.0)
        n.wait_for(lambda m: m.ros_nav_is_destination_reached, 60.0)
        time.sleep(1.5)
    n.stop()
    inp, out = n.take()

    k = min(len(inp), len(out)); off = len(out) - k
    max_in = max_out = 0.0
    over = []; curv_bad = []; ang_capped = 0; win = 0
    for j in range(k):
        ts, v, w, t0 = inp[j]
        _, ov, ow = out[j + off]
        if t0 is None:
            continue
        e = ts - t0
        if not (0.0 <= e < PHASE2_END):
            continue
        if abs(e - PHASE1_END) < EDGE_GUARD or e > PHASE2_END - EDGE_GUARD:
            continue
        win += 1
        lin_max = PHASE1_LIN if e < PHASE1_END else PHASE2_LIN
        max_in = max(max_in, abs(w)); max_out = max(max_out, abs(ow))
        if abs(ow) > ANG_LIMIT + 2e-3:
            over.append((round(e, 2), v, w, ov, ow))
        s = common_scale(v, w, lin_max, ANG_LIMIT)
        if s < 1.0:
            if abs(w) > 1e-6 and abs(ANG_LIMIT / abs(w) - s) < 1e-9:
                ang_capped += 1
            if abs(v * ow - w * ov) > 2e-3 * max(1.0, abs(v), abs(w)):
                curv_bad.append((round(e, 2), v, w, ov, ow))

    print(f'\n  초기 구간 샘플 {win}개')
    print(f'  각속도 최대: 입력 {max_in:.3f} -> 출력 {max_out:.3f} rad/s')
    print(f'  각속도 상한이 구속한 샘플: {ang_capped}')
    ok = []
    def chk(name, c, d=''):
        ok.append(c); print(f'  [{"PASS" if c else "FAIL"}] {name}' + (f'   {d}' if d else ''))
    chk(f'초기 구간 각속도가 {ANG_LIMIT} 이하', len(over) == 0 and win > 30,
        f'초과 {len(over)}건' + (f' 예: {over[0]}' if over else ''))
    chk('제한 적용 시 곡률 보존', len(curv_bad) == 0, f'{len(curv_bad)}건')
    chk('각속도 상한이 실제로 걸렸다', ang_capped > 0, f'{ang_capped}건')

    ex.shutdown(); n.destroy_node(); rclpy.shutdown()
    nf = sum(1 for c in ok if not c)
    print('\n' + '=' * 60)
    print(f'급선회 출발 시 초기 제한: {len(ok)-nf}/{len(ok)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
