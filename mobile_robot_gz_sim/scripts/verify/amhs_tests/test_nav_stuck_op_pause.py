#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[H0 09-28] amhs nav_stuck_manager — 관제 pause(/nav_pause_flag) 동안 무진전 시계 정지 단위 시험.

시나리오마다 nav_stuck_manager_node 를 새로 띄운다 (timeout_sec 6 s, 격리 도메인).
가짜 /robot_status · /tracked_pose(10 Hz, 제자리) · /nav_pause_flag(TRANSIENT_LOCAL) 를 넣고,
stop_command 가 나오는 시각을 잰다.

  S1 pause 없음, DRIVING                    → t≈6 s 에 STOP
  S2 DRIVING, t=2 s 부터 10 s 관제 pause    → pause 동안 STOP 없음, 해제 뒤 남은 4 s 뒤 (t≈16 s) STOP
  S3 pause 가 켜진 채 추적 시작, 10 s 뒤 해제 → 해제 뒤 6 s (t≈16 s) STOP  (래치를 늦게 받아도 동작)
  S4 fleet 자체 pause (PAUSED, 관제 플래그 없음) → t≈6 s 에 STOP (지금처럼 센다)
  S5 timeout 보다 긴 관제 pause (20 s)       → pause 동안 STOP 없음

사용: python3 test_nav_stuck_op_pause.py   (워크스페이스 setup 을 source 한 셸)
"""
import os
import subprocess
import sys
import time

DOMAIN = '97'
os.environ['ROS_DOMAIN_ID'] = DOMAIN

import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import Bool, String, UInt8  # noqa: E402

TIMEOUT = 6.0
TOL = 1.5


def start_node(logf):
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    # H0_NODE_FILE=<파일> 이면 그 파일을 직접 실행한다 (수정 전 백업본으로 시험이 차이를 잡는지 보는 용도)
    cmd = (['python3', os.environ['H0_NODE_FILE']] if os.environ.get('H0_NODE_FILE')
           else ['ros2', 'run', 'navigation_manager', 'nav_stuck_manager_node'])
    return subprocess.Popen(
        cmd + ['--ros-args',
         '-p', f'timeout_sec:={TIMEOUT}', '-p', 'min_distance_m:=0.2'],
        env=env, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)


def stop_node(p):
    try:
        os.killpg(p.pid, 2)
        p.wait(timeout=5)
    except Exception:
        try:
            os.killpg(p.pid, 9)
        except Exception:
            pass


class Harness:
    def __init__(self, node):
        self.n = node
        self.pub_status = node.create_publisher(String, '/robot_status', 10)
        self.pub_pose = node.create_publisher(PoseStamped, '/tracked_pose', 10)
        q = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_pause = node.create_publisher(Bool, '/nav_pause_flag', q)
        self.stops = []
        node.create_subscription(UInt8, '/stop_command', lambda m: self.stops.append(time.time()), 10)

    def spin_for(self, sec, status=None):
        end = time.time() + sec
        k = 0
        while time.time() < end:
            if status is not None and k % 5 == 0:
                self.pub_status.publish(String(data=status))
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.orientation.w = 1.0
            self.pub_pose.publish(ps)
            rclpy.spin_once(self.n, timeout_sec=0.1)
            k += 1


def wait_ready(h, p, logpath):
    """노드가 구독을 잡을 때까지 기다린다 (최대 15 s)."""
    t0 = time.time()
    while time.time() - t0 < 15:
        if h.n.count_subscribers('/tracked_pose') > 0:
            # 수정 전 노드는 /nav_pause_flag 를 구독하지 않는다 — 있으면 기다리고, 없어도 1 s 뒤 진행
            t1 = time.time()
            while time.time() - t1 < 1.0 and h.n.count_subscribers('/nav_pause_flag') == 0:
                rclpy.spin_once(h.n, timeout_sec=0.1)
            return True
        rclpy.spin_once(h.n, timeout_sec=0.2)
    return False


def scenario(name, steps, expect, logdir):
    """steps: [(action, arg)] — ('pause', bool) | ('run', (sec, status))."""
    logpath = os.path.join(logdir, f'{name}.log')
    rclpy.init()
    node = rclpy.create_node(f'h0_{name.lower()}')
    h = Harness(node)
    # S3 처럼 추적 전에 래치를 올려야 하는 경우를 위해, 첫 단계가 pause 면 노드 기동 전에 발행해 둔다
    pre = []
    while steps and steps[0][0] == 'pause':
        pre.append(steps.pop(0))
    for _, v in pre:
        h.pub_pause.publish(Bool(data=v))
    with open(logpath, 'w') as lf:
        p = start_node(lf)
        try:
            if not wait_ready(h, p, logpath):
                return name, False, 'node not ready'
            h.spin_for(1.0, 'IDLE')              # 기준: 추적 없음
            t0 = time.time()
            for act, arg in steps:
                if act == 'pause':
                    h.pub_pause.publish(Bool(data=arg))
                    h.spin_for(0.05)
                else:
                    sec, status = arg
                    h.spin_for(sec, status)
            stops = [round(s - t0, 1) for s in h.stops if s >= t0]
        finally:
            stop_node(p)
            node.destroy_node()
            rclpy.shutdown()
    ok, why = expect(stops)
    return name, ok, f'STOP at {stops} — {why}'


def first_in(stops, lo, hi):
    return bool(stops) and lo <= stops[0] <= hi


def main():
    logdir = os.environ.get('H0_LOGDIR', '/tmp/h0_nav_stuck')
    os.makedirs(logdir, exist_ok=True)
    cases = [
        ('S1_no_pause', [('run', (10.0, 'DRIVING'))],
         lambda s: (first_in(s, TIMEOUT - 0.5, TIMEOUT + TOL), f'기대 ≈{TIMEOUT:.0f}s')),
        ('S2_pause_mid', [('run', (2.0, 'DRIVING')), ('pause', True), ('run', (10.0, 'PAUSED')),
                          ('pause', False), ('run', (7.0, 'DRIVING'))],
         lambda s: (first_in(s, 16.0 - 0.5, 16.0 + TOL), '기대 ≈16s (2+10+4), pause 중 STOP 없음')),
        ('S3_pause_before_track', [('pause', True), ('run', (10.0, 'PAUSED')), ('pause', False),
                                   ('run', (9.0, 'DRIVING'))],
         lambda s: (first_in(s, 16.0 - 0.5, 16.0 + TOL), '기대 ≈16s (해제 뒤 6s)')),
        ('S4_fleet_pause', [('run', (10.0, 'PAUSED'))],
         lambda s: (first_in(s, TIMEOUT - 0.5, TIMEOUT + TOL), '기대 ≈6s (fleet pause 는 센다)')),
        ('S5_long_pause', [('run', (1.0, 'DRIVING')), ('pause', True), ('run', (20.0, 'PAUSED'))],
         lambda s: (not s, '기대: STOP 없음')),
    ]
    results = [scenario(n, list(st), ex, logdir) for n, st, ex in cases]
    npass = 0
    for name, ok, msg in results:
        npass += ok
        print(f'{"PASS" if ok else "FAIL"}  {name}: {msg}')
    print(f'== {npass}/{len(results)} 통과 (로그 {logdir})')
    return 0 if npass == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
