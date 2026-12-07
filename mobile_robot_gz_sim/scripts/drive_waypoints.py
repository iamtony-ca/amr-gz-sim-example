#!/usr/bin/env python3
"""Nav2 로 waypoint 들을 순서대로 주행시킨다 (cartographer 지도 생성용).

cartographer_mapping.launch.py 로 sim + AMCL + cartographer(mapping) 를 띄운 뒤
이 스크립트를 돌리면, 로봇이 창고를 돌아다니면서 cartographer 가 submap 을 쌓는다.

사용법:
  python3 drive_waypoints.py            # 기본 경로
  python3 drive_waypoints.py --loop 2   # 같은 경로 2바퀴 (loop closure 에 도움)
"""
import argparse
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose

# depot 지도에서 0.5 m 이상 여유가 확보된 지점들 (maps/depot_edit.pgm 기준).
# 스폰 위치 (5.86, 0.17) 주변부터 좌/하단을 크게 한 바퀴 돈다.
DEFAULT_WAYPOINTS = [
    (3.01, 2.02),
    (0.01, 2.02),
    (-2.99, 2.02),
    (-2.99, -0.98),
    (-2.99, -3.98),
    (0.01, -3.98),
    (3.01, -3.98),
    (6.01, -3.98),
    (9.01, -0.98),
    (9.01, 2.02),
    (6.01, 2.17),
    (6.01, -0.98),
    (3.01, -0.98),
    (0.01, -0.98),
]


class Driver(Node):
    def __init__(self):
        super().__init__('carto_map_driver')
        # navigate_to_pose 를 쓴다. through_poses 쪽 moduler 트리는 현장 전용
        # 노드들(nav_safety_manager, replan_monitor, fleet_decision 등)이 발행하는
        # 플래그 토픽을 전제로 하기 때문에, 그것들이 없는 맵 생성용 주행에서는
        # 로봇을 움직이지 않고 바로 SUCCESS 로 끝나버린다.
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def goto(self, x, y, timeout=180.0):
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.w = 1.0
        goal.pose = p

        send = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send, timeout_sec=20.0)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn(f'goal ({x}, {y}) 거부됨')
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        if not result_future.done():
            self.get_logger().warn(f'goal ({x}, {y}) 타임아웃 - 취소')
            handle.cancel_goal_async()
            rclpy.spin_once(self, timeout_sec=2.0)
            return False

        # 결과가 왔다고 성공은 아니다. ABORTED/CANCELED 를 성공으로 세면
        # Nav2 가 아직 activate 되지 않았을 때도 "전부 성공"으로 보인다.
        status = result_future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'goal ({x}, {y}) 실패 (status={status})')
            return False
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--loop', type=int, default=1, help='경로 반복 횟수')
    args = ap.parse_args()

    rclpy.init()
    node = Driver()
    print('navigate_to_pose 액션 서버 대기...')
    if not node.client.wait_for_server(timeout_sec=120.0):
        print('액션 서버 없음', file=sys.stderr)
        return 2

    time.sleep(3.0)
    total = ok = 0
    for lap in range(args.loop):
        print(f'--- lap {lap + 1}/{args.loop} ---')
        for i, (x, y) in enumerate(DEFAULT_WAYPOINTS, 1):
            total += 1
            print(f'[{i}/{len(DEFAULT_WAYPOINTS)}] -> ({x}, {y})', flush=True)
            if node.goto(x, y):
                ok += 1

    print(f'주행 완료: {ok}/{total} 성공')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok > total // 2 else 1


if __name__ == '__main__':
    sys.exit(main())
