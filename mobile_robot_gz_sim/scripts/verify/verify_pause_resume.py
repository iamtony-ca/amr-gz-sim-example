#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""moduler30 전환 후의 pause / resume / stop 검증 (ROS 토픽 경로).

관제 서버 경로로 같은 것을 보려면 `verify_pause_resume_udp.py` 를 쓴다.
이 스크립트는 winros_bridge 없이 `/pause_command` 등을 직접 발행한다.

  P1. 주행 중 /pause_command -> 전진이 멈춘다
  P2. /resume_command       -> 전진이 재개되고 목표에 도착한다
  P3. 주행 중 /stop_command  -> 전진이 멈추고 driving 이 내려간다

[판정 근거] 정지 여부는 monitoring 의 `ros_nav_distance_remaining` 이 더 이상 줄지
않는 것으로 본다. `/cmd_vel` 로 판정하면 안 된다 - 로봇이 서면 0 을 계속 발행하는 게
아니라 **발행 자체가 끊겨서** 샘플이 0개가 되고, 그걸 "측정 실패" 로 오판하게 된다.
(이 스크립트의 예전 버전이 실제로 그렇게 틀린 결론을 냈다.)

[주의 1] 앞선 goal 이 살아 있으면 navigation_manager 가 새 move 를
"Overlapping move_command" 로 버린다. 시작 전에 /stop_command 로 비운다.

[주의 2] 목표 수락 직후 distance_remaining 은 0.00 으로 시작했다가 경로가 나오면
전체 길이로 "점프" 한다. 그 구간을 기준 측정에 넣으면 거리가 늘어난 것으로 보인다.

[참고] pause 중에 monitoring 의 pause 플래그가 0 이어도 결함이 아니다.
`ros_nav_pause` 는 `/controller_pause_flag` 에서 오고 그건 fleet_decision_node
(다중로봇 조정) 만 발행한다. 명령에 의한 정지 자체는
`nav_pause_flag` -> controller_server 경로로 이뤄진다.
"""
import argparse
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node

from geometry_msgs.msg import Pose
from std_msgs.msg import UInt8
from navigation_command_msgs.msg import NavigationCommand
from navigation_monitoring_msgs.msg import NavigationMonitoring


def pose(x, y, yaw_deg=0.0):
    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    h = math.radians(yaw_deg) * 0.5
    p.orientation.z = math.sin(h)
    p.orientation.w = math.cos(h)
    return p


class T(Node):
    def __init__(self):
        super().__init__('verify_pause_resume')
        self.lock = threading.Lock()
        self.mon = None
        self.seq_mon = 0
        self.pub_move = self.create_publisher(NavigationCommand, '/move_command', 10)
        self.pub_pause = self.create_publisher(UInt8, '/pause_command', 10)
        self.pub_resume = self.create_publisher(UInt8, '/resume_command', 10)
        self.pub_stop = self.create_publisher(UInt8, '/stop_command', 10)
        self.create_subscription(NavigationMonitoring, '/ros2_nav2_monitoring_data',
                                 self._m, 10)

    def _m(self, m):
        with self.lock:
            self.mon = m
            self.seq_mon += 1

    def snap(self):
        with self.lock:
            return self.mon, self.seq_mon

    def wait_for(self, pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            m, _ = self.snap()
            if m is not None and pred(m):
                return True
            time.sleep(0.05)
        return False

    def move(self, seq, pts):
        c = NavigationCommand()
        c.goal_cnt = len(pts)
        c.cmd_seq_num = seq
        c.goal_poses = [pose(*p) for p in pts]
        c.from_node_id = [i + 1 for i in range(len(pts))]
        c.to_node_id = [i + 2 for i in range(len(pts))]
        self.pub_move.publish(c)

    def send(self, pub, v):
        m = UInt8()
        m.data = v
        pub.publish(m)


res = []


def check(name, ok, detail=''):
    res.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))


def travel(t, seconds):
    """seconds 동안 distance_remaining 감소량 + 상태 플래그 통계."""
    d0 = d1 = None
    f = {'driving': 0, 'pause': 0, 'n': 0}
    last = -1
    t0 = time.time()
    while time.time() - t0 < seconds:
        m, sq = t.snap()
        if m is not None and sq != last:
            last = sq
            if d0 is None:
                d0 = m.ros_nav_distance_remaining
            d1 = m.ros_nav_distance_remaining
            f['n'] += 1
            f['driving'] += int(m.ros_nav_driving)
            f['pause'] += int(m.ros_nav_pause)
        time.sleep(0.02)
    moved = (d0 - d1) if (d0 is not None and d1 is not None) else 0.0
    return moved, f


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    args = ap.parse_args()

    rclpy.init()
    t = T()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        if not t.wait_for(lambda m: True, 20.0):
            print('FATAL: /ros2_nav2_monitoring_data 수신 안 됨')
            return 2

        for _ in range(3):
            t.send(t.pub_stop, 250)
            time.sleep(0.6)
        time.sleep(4.0)
        print('  기존 goal 정리 완료')

        print('\n=== P1/P2. pause -> resume ===')
        t.move(21, [(*args.goal, 180.0)])
        started = t.wait_for(lambda m: m.ros_nav_driving, 60.0)
        check('주행 시작', started)
        if started:
            t.wait_for(lambda m: m.ros_nav_distance_remaining > 0.5, 30.0)
            time.sleep(2.0)
            base, _ = travel(t, 5.0)
            check('pause 전에 실제로 전진 중', base > 0.3, f'{base:.2f} m')

            t.send(t.pub_pause, 1)
            time.sleep(3.0)
            moved_p, fp = travel(t, 6.0)
            check('P1: pause 후 전진이 멈춤', abs(moved_p) < 0.10,
                  f'{moved_p:.3f} m (driving {fp["driving"]}/{fp["n"]})')
            print(f'    [참고] pause 중 monitoring.pause = {fp["pause"]}/{fp["n"]} '
                  f'(0 이어도 결함 아님 - 상단 주석 참고)')

            t.send(t.pub_resume, 1)
            time.sleep(3.0)
            moved_r, fr = travel(t, 8.0)
            check('P2: resume 후 전진 재개', moved_r > 0.3,
                  f'{moved_r:.3f} m (driving {fr["driving"]}/{fr["n"]})')
            check('P2: resume 후 목표 도착',
                  t.wait_for(lambda m: m.ros_nav_is_destination_reached, 180.0))

        t.send(t.pub_stop, 21)
        time.sleep(3.0)

        print('\n=== P3. 주행 중 stop ===')
        t.move(22, [(*args.home, 0.0)])
        started = t.wait_for(lambda m: m.ros_nav_driving, 60.0)
        check('P3: 복귀 주행 시작', started)
        if started:
            t.wait_for(lambda m: m.ros_nav_distance_remaining > 0.5, 30.0)
            travel(t, 5.0)
            t.send(t.pub_stop, 22)
            time.sleep(3.0)
            moved_s, fs = travel(t, 6.0)
            check('P3: stop 후 전진이 멈춤', abs(moved_s) < 0.10, f'{moved_s:.3f} m')
            check('P3: stop 후 driving=False', fs['driving'] < fs['n'] * 0.1,
                  f'driving {fs["driving"]}/{fs["n"]}')

        t.move(23, [(*args.home, 0.0)])
        t.wait_for(lambda m: m.ros_nav_is_destination_reached, 180.0)

    finally:
        ex.shutdown()
        t.destroy_node()
        rclpy.shutdown()

    nf = sum(1 for _, ok, _ in res if not ok)
    print('\n' + '=' * 60)
    print(f'pause/resume/stop (ROS 토픽 경로): {len(res)-nf}/{len(res)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
