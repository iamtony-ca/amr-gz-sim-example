#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-23] 경로 검증이 요구하는 **실제 이탈량**을 잰다.

사용자 상한: `max_deviation` 은 1.6 → **1.8 까지만** 늘릴 의향이 있다. 그러니 "얼마면 되는가" 를
추측하지 말고 재야 한다. `ComputeValidatedPathSyncAction` 은 판정에 쓰는 두 경로를 디버그로 낸다:
  /validation/trunc_ref     — 로봇 앞 horizon_distance(10 m) 로 자른 **정적** 경로
  /validation/trunc_actual  — 같은 끝점까지 자른 **동적** 경로
판정식과 똑같이 동적 경로를 step_distance(0.3 m) 마다 훑어 **정적 경로까지의 최근접 거리**를 구하고,
그 표본의 최대값을 한 줄로 남긴다. 이 값이 그 시점에 필요한 max_deviation 이다.

  ROS_DOMAIN_ID=43 python3 deviation_probe.py --out r1.dev
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from nav_msgs.msg import Path

STEP = 0.3


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


class Probe(Node):
    def __init__(self, out):
        super().__init__('deviation_probe')
        self.f = open(out, 'a', buffering=1)
        self.ref = None
        self.create_subscription(Path, '/validation/trunc_ref', self.on_ref, QoSProfile(depth=5))
        self.create_subscription(Path, '/validation/trunc_actual', self.on_act, QoSProfile(depth=5))

    def on_ref(self, m):
        self.ref = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def on_act(self, m):
        ref = self.ref
        if not ref or len(ref) < 2 or not m.poses:
            return
        act = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        worst = 0.0
        acc = 0.0
        prev = act[0]
        pts = [act[0]]
        for cur in act[1:]:
            acc += math.hypot(cur[0] - prev[0], cur[1] - prev[1])
            if acc >= STEP:
                pts.append(cur); acc = 0.0
            prev = cur
        if pts[-1] != act[-1]:
            pts.append(act[-1])
        for px, py in pts:
            d = min(seg_dist(px, py, ref[i][0], ref[i][1], ref[i + 1][0], ref[i + 1][1])
                    for i in range(len(ref) - 1))
            worst = max(worst, d)
        self.f.write(f'{time.strftime("%H:%M:%S")} {worst:.3f} '
                     f'ref{len(ref)} act{len(act)} n{len(pts)}\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    rclpy.init()
    n = Probe(a.out)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
