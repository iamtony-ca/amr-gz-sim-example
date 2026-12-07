#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""moduler30 이 추가한 <Timeout> 데코레이터의 배선 검증.

moduler30 은 moduler29 대비 딱 한 곳만 다르다 (diff 21줄):
  FollowShort(FollowPath) 를 <Timeout msec="30000"> 로 감쌌다.

주석이 주장하는 동작:
  "Timeout 은 자식을 halt 하므로 FollowPath 액션에 cancel 이 전달되어
   controller_server 가 로봇을 정지시킨다."

30초를 그대로 기다리면서 '수렴하지 않는 운동'을 만들어내기는 어려우므로,
구조가 같고 msec 만 3000 으로 줄인 검증용 트리
(behavior_trees/verify/timeout_wiring_test.xml)를 NavigateThroughPoses 의
behavior_tree 필드로 지정해 보낸다. 3초 안에 도착할 수 없는 먼 목표를 주면
Timeout 이 반드시 만료된다.

확인 항목
  W1. Timeout 만료 시각에 액션이 ABORTED 로 끝나는가 (RUNNING 으로 눌러앉지 않는가)
  W2. 만료 직후 로봇이 실제로 멈추는가 (cmd_vel -> 0)
"""
import argparse
import os
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.action import ActionClient
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses


class W(Node):
    def __init__(self):
        super().__init__('verify_bt_timeout_wiring')
        self.cli = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.cmds = []
        self.lock = threading.Lock()
        self.create_subscription(Twist, '/cmd_vel', self._on, 100)

    def _on(self, m):
        with self.lock:
            self.cmds.append((time.time(), m.linear.x, m.angular.z))

    def snap(self):
        with self.lock:
            return list(self.cmds)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    # [경로] scripts/verify/ 에서 두 단계 올라가면 패키지 루트다.
    # 워크스페이스를 옮기거나 이름을 바꿔도 따라간다.
    _pkg = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap.add_argument('--bt', default=os.path.join(
        _pkg, 'behavior_trees', 'verify', 'timeout_wiring_test.xml'))
    ap.add_argument('--msec', type=float, default=3000.0)
    args = ap.parse_args()

    rclpy.init()
    n = W()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    ok = []
    try:
        if not n.cli.wait_for_server(timeout_sec=20.0):
            print('FATAL: navigate_through_poses 액션 서버 없음')
            return 2

        # 앞선 goal 이 남아 있으면 bt_navigator 가 '다른 BT 로의 선점' 을 거부한다.
        # ("Preemption request was rejected since the requested BT XML file is not
        #   the same") 그래서 먼저 확실히 비운다.
        from std_msgs.msg import UInt8
        stop_pub = n.create_publisher(UInt8, '/stop_command', 10)
        for i in range(3):
            m = UInt8()
            m.data = 250
            stop_pub.publish(m)
            time.sleep(0.5)
        time.sleep(3.0)

        g = NavigateThroughPoses.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = n.get_clock().now().to_msg()
        ps.pose.position.x = float(args.goal[0])
        ps.pose.position.y = float(args.goal[1])
        ps.pose.orientation.w = 1.0
        g.poses = [ps]
        # [주의] bt_navigator 는 "직전에 로드한 파일명" 과 같으면 트리를 다시 읽지 않는다.
        # 검증 트리를 고쳐도 반영되지 않으므로 매번 고유 경로로 복사해서 넘긴다.
        import shutil
        import tempfile
        uniq = tempfile.NamedTemporaryFile(
            prefix='timeout_wiring_', suffix='.xml', delete=False)
        uniq.close()
        shutil.copyfile(args.bt, uniq.name)
        g.behavior_tree = uniq.name
        print(f'  검증 트리: {uniq.name}')

        with n.lock:
            n.cmds.clear()
        t0 = time.time()
        fut = n.cli.send_goal_async(g)
        while not fut.done() and time.time() - t0 < 15.0:
            time.sleep(0.05)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print('FATAL: goal 거부됨 (검증 트리 로드 실패 가능)')
            return 2
        t_accept = time.time()
        print(f'  goal 수락 (+{t_accept-t0:.2f}s), Timeout={args.msec:.0f}ms')

        # 선점 거부(이전 goal 이 살아있는 경우)를 즉시 잡아낸다.
        rf = gh.get_result_async()
        while not rf.done() and time.time() - t_accept < 60.0:
            time.sleep(0.05)
        if not rf.done():
            print('  [FAIL] W1: 60초가 지나도 액션이 끝나지 않음 (Timeout 미동작)')
            ok.append(False)
            gh.cancel_goal_async()
            time.sleep(2.0)
            return 1
        t_end = time.time()
        status = rf.result().status
        elapsed = t_end - t_accept
        name = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                GoalStatus.STATUS_ABORTED: 'ABORTED',
                GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(status, str(status))
        print(f'  액션 종료: {name}, 소요 {elapsed:.2f}s')

        # 허용오차를 좁게 잡는다. 트리 로드 실패/선점 거부처럼 '즉시 ABORTED' 로
        # 끝나는 경우를 통과시키면 안 된다.
        expect = args.msec / 1000.0
        w1 = (status == GoalStatus.STATUS_ABORTED
              and expect * 0.7 <= elapsed <= expect + 2.0)
        print(f'  [{"PASS" if w1 else "FAIL"}] W1: Timeout 만료 시각에 ABORTED 로 종료')
        ok.append(w1)

        # 종료 후 로봇이 멈추는가
        time.sleep(2.0)
        c = n.snap()
        after = [x for x in c if x[0] >= t_end]
        moving = sum(1 for x in after if abs(x[1]) > 1e-4 or abs(x[2]) > 1e-4)
        last = after[-1] if after else None
        w2 = (len(after) == 0) or (moving == 0) or (
            last is not None and abs(last[1]) < 1e-4 and abs(last[2]) < 1e-4)
        print(f'  [{"PASS" if w2 else "FAIL"}] W2: 만료 후 로봇 정지 '
              f'(종료 후 cmd_vel {len(after)}개 중 움직임 {moving}, 마지막={last})')
        ok.append(w2)

    finally:
        ex.shutdown()
        th.join(timeout=3.0)
        n.destroy_node()
        rclpy.shutdown()
    return 0 if all(ok) else 1


if __name__ == '__main__':
    sys.exit(main())
