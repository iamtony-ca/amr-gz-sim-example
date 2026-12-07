#!/usr/bin/env python3
"""하네스 planner 에 ComputePathToPose(use_start=True) 를 보낸다.

usage: query.py <cases.tsv> <out.tsv> [server=static|dyn|v_*] [planner_id ...]
cases.tsv 열: id sx sy yaw_s gx gy yaw_g   (yaw 는 deg)
결과 열   : id server planner err_code ok n_poses len_m time_s end_err_m end_yaw_err_deg
"""
import csv
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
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


def main():
    cases_f, out_f = sys.argv[1], sys.argv[2]
    server = sys.argv[3] if len(sys.argv) > 3 else 'static'
    pids = sys.argv[4:] or (['StaticGridBased', 'GridBased'] if server == 'static' else ['GridBased'])
    rclpy.init()
    node = Node('smac_near_goal_query')
    ns = 'static_nav' if server == 'static' else server  # static | dyn | v_* (gen_variants.py)
    ac = ActionClient(node, ComputePathToPose, '/%s/compute_path_to_pose' % ns)
    if not ac.wait_for_server(timeout_sec=60.0):
        print('server not ready', file=sys.stderr)
        sys.exit(2)
    cases = list(csv.DictReader(open(cases_f), delimiter='\t'))
    with open(out_f, 'w') as o:
        o.write('id\tserver\tplanner\terr\tok\tn\tlen\ttime_s\tend_err\tend_yaw_err\n')
        for c in cases:
            for pid in pids:
                g = ComputePathToPose.Goal()
                g.use_start = True
                g.start = mkpose(node, c['sx'], c['sy'], c['yaw_s'])
                g.goal = mkpose(node, c['gx'], c['gy'], c['yaw_g'])
                g.planner_id = pid
                t0 = time.time()
                fut = ac.send_goal_async(g)
                rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
                gh = fut.result()
                if gh is None or not gh.accepted:
                    o.write('%s\t%s\t%s\tREJECT\t0\t\t\t\t\t\n' % (c['id'], server, pid))
                    continue
                rf = gh.get_result_async()
                rclpy.spin_until_future_complete(node, rf, timeout_sec=30.0)
                dt = time.time() - t0
                res = rf.result()
                if res is None:
                    o.write('%s\t%s\t%s\tTIMEOUT\t0\t\t\t%.2f\t\t\n' % (c['id'], server, pid, dt))
                    continue
                r = res.result
                path = r.path.poses
                ok = int(len(path) > 0 and r.error_code == 0)
                L = sum(math.hypot(path[i + 1].pose.position.x - path[i].pose.position.x,
                                   path[i + 1].pose.position.y - path[i].pose.position.y) for i in range(len(path) - 1))
                ee = eye = ''
                if path:
                    e = path[-1].pose
                    ee = '%.3f' % math.hypot(e.position.x - float(c['gx']), e.position.y - float(c['gy']))
                    yw = math.degrees(2 * math.atan2(e.orientation.z, e.orientation.w))
                    eye = '%.1f' % (((yw - float(c['yaw_g'])) + 180) % 360 - 180)
                o.write('%s\t%s\t%s\t%d\t%d\t%d\t%.2f\t%.2f\t%s\t%s\n' % (
                    c['id'], server, pid, r.error_code, ok, len(path), L, dt, ee, eye))
                o.flush()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
