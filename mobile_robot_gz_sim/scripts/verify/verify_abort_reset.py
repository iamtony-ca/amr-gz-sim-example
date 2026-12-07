#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""navigation_manager 의 /reset_command 수정 검증.

수정 내용(amhs, _reset_callback):
    self._nav2_monitoring_data.ros_nav_driving_abort = False
  + self._goal_status = GoalStatus.STATUS_CANCELED

배경: _timer_callback 이 10Hz 로 _update_nav2_status(self._goal_status) 를 호출하는데,
      _goal_status 가 STATUS_ABORTED 로 남아 있으면 매 tick 마다 driving_abort 가 다시
      True 가 되어, reset 으로 지운 값이 publish 되기 전에 덮어써진다.

검증 항목
  A. abort 유발 -> /reset_command -> driving_abort 가 계속 False 로 남는가.
  B. (부작용) 주행 중에 /reset_command 가 오면 어떻게 되는가.
     _goal_status 를 CANCELED 로 만들기 때문에 _move_feedback_callback 이 조기 return
     하고 _update_nav2_status(CANCELED) 가 driving=False 로 만든다. 로봇은 계속 가는데
     상태만 멈춘 것처럼 보일 수 있다 -> 실제로 그런지 측정한다.

full sim 스택(field_stack.launch.py)이 떠 있는 상태에서 실행한다.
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
from geometry_msgs.msg import Twist


def pose(x, y, yaw_deg=0.0):
    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    h = math.radians(yaw_deg) * 0.5
    p.orientation.z = math.sin(h)
    p.orientation.w = math.cos(h)
    return p


class Tester(Node):
    def __init__(self):
        super().__init__('verify_abort_reset')
        self.lock = threading.Lock()
        self.mon = None
        self.mon_hist = []
        self.cmd_vel = []
        self.pub_move = self.create_publisher(NavigationCommand, '/move_command', 10)
        self.pub_reset = self.create_publisher(UInt8, '/reset_command', 10)
        self.pub_stop = self.create_publisher(UInt8, '/stop_command', 10)
        self.create_subscription(NavigationMonitoring, '/ros2_nav2_monitoring_data',
                                 self._on_mon, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 50)

    def _on_mon(self, m):
        with self.lock:
            self.mon = m
            self.mon_hist.append((time.time(), m.ros_nav_driving_abort, m.ros_nav_driving,
                                  m.ros_nav_acvtivation, m.ros_nav_cmd_seq_num,
                                  m.ros_nav_distance_remaining))

    def _on_cmd(self, m):
        with self.lock:
            self.cmd_vel.append((time.time(), m.linear.x, m.angular.z))

    def snap(self):
        with self.lock:
            return self.mon

    def clear_hist(self):
        with self.lock:
            self.mon_hist.clear()
            self.cmd_vel.clear()

    def hist(self):
        with self.lock:
            return list(self.mon_hist)

    def cmds(self):
        with self.lock:
            return list(self.cmd_vel)

    def move(self, seq, pts):
        c = NavigationCommand()
        c.goal_cnt = len(pts)
        c.cmd_seq_num = seq
        c.goal_poses = [pose(*p) for p in pts]
        c.from_node_id = [i + 1 for i in range(len(pts))]
        c.to_node_id = [i + 2 for i in range(len(pts))]
        self.pub_move.publish(c)

    def reset(self, seq=1):
        m = UInt8()
        m.data = seq
        self.pub_reset.publish(m)

    def stop(self, seq=1):
        m = UInt8()
        m.data = seq
        self.pub_stop.publish(m)

    def wait_for(self, pred, timeout, poll=0.05):
        t0 = time.time()
        while time.time() - t0 < timeout:
            m = self.snap()
            if m is not None and pred(m):
                return True
            time.sleep(poll)
        return False


results = []


def check(name, ok, detail=''):
    results.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))
    return bool(ok)


def moving(cmds, since):
    """since 이후 cmd_vel 중 실제 움직임 지령 비율."""
    sel = [c for c in cmds if c[0] >= since]
    if not sel:
        return 0.0, 0
    nz = sum(1 for c in sel if abs(c[1]) > 1e-4 or abs(c[2]) > 1e-4)
    return nz / len(sel), len(sel)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--goal2', nargs=2, type=float, default=[-4.0, 2.0])
    # 지도 밖/점유 영역. planner 가 실패해 BT 회복이 모두 소진되면
    # NavigateThroughPoses 가 ABORTED 로 끝난다 -> _goal_status = STATUS_ABORTED.
    ap.add_argument('--bad-goal', nargs=2, type=float, default=[8.0, 4.0])
    ap.add_argument('--abort-timeout', type=float, default=180.0)
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--only', choices=['A', 'A2', 'B'], default=None,
                    help='A 또는 B 만 실행 (기본: 둘 다)')
    args = ap.parse_args()

    rclpy.init()
    t = Tester()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(t)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        if not t.wait_for(lambda m: True, 20.0):
            print('FATAL: /ros2_nav2_monitoring_data 수신 안 됨. 스택이 떠 있는지 확인.')
            return 2

        # ============================================================ #
        if args.only in (None, 'A'):
            print('\n=== A. abort -> reset -> abort 플래그가 유지되는가 ===')
            # 겹침(overlap) 으로 abort 를 유발한다: 주행 중 새 move_command.
            # navigation_manager 가 _goal_status = STATUS_ABORTED 로 만드는 실제 경로다.
            t.move(11, [(*args.goal, 180.0)])
            started = t.wait_for(lambda m: m.ros_nav_driving or m.ros_nav_acvtivation, 30.0)
            check('1차 move 수락(주행 시작)', started,
                  f'seq={t.snap().ros_nav_cmd_seq_num}')
            time.sleep(4.0)

            t.move(12, [(*args.goal2, 0.0)])   # 겹침 -> abort
            aborted = t.wait_for(lambda m: m.ros_nav_driving_abort, 20.0)
            check('겹침 move 로 driving_abort=True 유발', aborted)

            if aborted:
                time.sleep(1.0)
                t.clear_hist()
                t.reset(1)
                time.sleep(6.0)          # 10Hz timer 기준 60 tick 관찰
                h = t.hist()
                n_true = sum(1 for e in h if e[1])
                check(f'reset 후 6초간 driving_abort 가 계속 False (tick {len(h)})',
                      len(h) > 30 and n_true == 0,
                      f'True 인 tick 수 = {n_true}')

            # 정리
            t.stop(1)
            time.sleep(3.0)

        # ============================================================ #
        if args.only in (None, 'A2'):
            print('\n=== A2. 실제 Nav2 ABORTED -> reset (원래 버그 재현 경로) ===')
            # A 의 겹침 경로는 cancel 로 이어져 _goal_status 가 CANCELED 가 되므로
            # 이 수정이 겨냥한 상황이 아니다. 도달 불가 목표를 줘서 Nav2 가 실제로
            # ABORTED 를 돌려주게 만들어야 _goal_status 가 STATUS_ABORTED 로 남는다.
            t.clear_hist()
            t.move(41, [(*args.bad_goal, 0.0)])
            aborted = t.wait_for(lambda m: m.ros_nav_driving_abort, args.abort_timeout)
            check('도달 불가 목표로 driving_abort=True (Nav2 ABORTED)', aborted)
            if aborted:
                time.sleep(1.0)
                t.clear_hist()
                t.reset(3)
                time.sleep(6.0)
                h = t.hist()
                n_true = sum(1 for e in h if e[1])
                check(f'reset 후 6초간 driving_abort 가 계속 False (tick {len(h)})',
                      len(h) > 30 and n_true == 0,
                      f'True 인 tick 수 = {n_true} / {len(h)}')
            t.stop(3)
            time.sleep(3.0)

        if args.only in (None, 'B'):
            print('\n=== B. 주행 중 reset 의 부작용 측정 ===')
            t.move(21, [(*args.goal, 180.0)])
            started = t.wait_for(lambda m: m.ros_nav_driving, 30.0)
            check('B: 주행 시작', started)
            if started:
                time.sleep(4.0)
                t.clear_hist()
                t_reset = time.time()
                t.reset(2)
                time.sleep(6.0)
                h = t.hist()
                after = [e for e in h if e[0] >= t_reset + 0.5]
                drv = sum(1 for e in after if e[2])
                ratio, n = moving(t.cmds(), t_reset + 0.5)
                print(f'    reset 후: driving=True tick {drv}/{len(after)}, '
                      f'cmd_vel 움직임 비율 {ratio*100:.0f}% ({n}개)')
                still_moving = ratio > 0.3
                status_says_driving = len(after) > 0 and drv > len(after) * 0.5
                check('주행 중 reset 후에도 상태와 실제 거동이 일치',
                      (still_moving and status_says_driving) or
                      (not still_moving and not status_says_driving),
                      f'실제이동={still_moving}, 상태driving={status_says_driving}')
            t.stop(2)
            time.sleep(3.0)

        # 원위치 복귀
        t.move(31, [(*args.home, 0.0)])
        t.wait_for(lambda m: m.ros_nav_is_destination_reached, 90.0)

    finally:
        ex.shutdown()
        th.join(timeout=3.0)
        t.destroy_node()
        rclpy.shutdown()

    nf = sum(1 for _, ok, _ in results if not ok)
    print('\n' + '=' * 60)
    print(f'abort/reset: {len(results)-nf}/{len(results)} 통과')
    for name, ok, d in results:
        if not ok:
            print(f'  - {name}  {d}')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
