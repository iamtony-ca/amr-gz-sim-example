#!/usr/bin/env python3
"""하네스 planner 에 ComputePathThroughPoses(use_start=True) 를 보낸다 (현장 BT 의 static 요청 재현).

usage: query_tp.py <server static|dyn> <planner_id> "<sx,sy,yaw_s>" "<x,y,yaw;x,y,yaw;...>" [--dump path.tsv]
출력: err, 경로 점 수, 길이, 시간. --dump 면 경로 점(x y yaw) 저장.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node


def mkpose(node, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    th = math.radians(float(yaw_deg))
    p.pose.orientation.z = math.sin(th / 2)
    p.pose.orientation.w = math.cos(th / 2)
    return p


def run(node, ac, pid, start, goals, dump=None):
    g = ComputePathThroughPoses.Goal()
    g.use_start = True
    g.start = mkpose(node, *start)
    g.goals = [mkpose(node, *q) for q in goals]
    g.planner_id = pid
    t0 = time.time()
    fut = ac.send_goal_async(g)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
    gh = fut.result()
    rf = gh.get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=60.0)
    r = rf.result().result
    path = r.path.poses
    L = sum(math.hypot(path[i + 1].pose.position.x - path[i].pose.position.x,
                       path[i + 1].pose.position.y - path[i].pose.position.y) for i in range(len(path) - 1))
    if dump:
        with open(dump, 'w') as o:
            for p in path:
                yw = math.degrees(2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w))
                o.write('%.4f\t%.4f\t%.2f\n' % (p.pose.position.x, p.pose.position.y, yw))
    return r.error_code, len(path), L, time.time() - t0


def main():
    server, pid, s, gs = sys.argv[1:5]
    dump = sys.argv[sys.argv.index('--dump') + 1] if '--dump' in sys.argv else None
    rclpy.init()
    node = Node('smac_near_goal_query_tp')
    ac = ActionClient(node, ComputePathThroughPoses,
                      '/%s/compute_path_through_poses' % ('static_nav' if server == 'static' else 'dyn'))
    ac.wait_for_server(timeout_sec=60.0)
    start = [float(v) for v in s.split(',')]
    goals = [[float(v) for v in q.split(',')] for q in gs.split(';') if q.strip()]
    err, n, L, dt = run(node, ac, pid, start, goals, dump)
    print('err=%d n=%d len=%.2f t=%.2f' % (err, n, L, dt))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
