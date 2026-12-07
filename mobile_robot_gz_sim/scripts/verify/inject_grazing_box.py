#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""주행 중인 로봇의 경로에 '아슬아슬하게 걸치는' 정적 상자를 투입한다.

현장 증상 재현용. 로봇이 지정한 구간(P6->P7, x=-1 직선)을 주행하는 동안
경로 중심선에서 offset 만큼 떨어진 곳에 상자를 놓는다. 이미 상자가 있는
상태로 경로를 계획하면 planner 가 알아서 우회해버려 증상이 안 나온다.
반드시 **주행 중** 투입해야 한다.

  python3 inject_grazing_box.py --offset 0.55 --ahead 3.0
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import math
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import PoseStamped

PLACE = (_SP.REPO + "/"
         "mobile_robot_gz_sim/scripts/verify/place_box.py")


class Injector(Node):
    def __init__(self, a):
        super().__init__("box_injector")
        self.a = a
        self.done = False
        self.pose = None
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         durability=QoSDurabilityPolicy.VOLATILE)
        # cartographer 순수 localization 이 내는 map 기준 pose
        self.create_subscription(PoseStamped, "/tracked_pose", self.on_pose, qos)
        self.create_subscription(PoseStamped, "/tracked_pose", self.on_pose, 10)
        self.create_timer(0.2, self.tick)

    def on_pose(self, m):
        self.pose = (m.pose.position.x, m.pose.position.y)

    def tick(self):
        if self.done or self.pose is None:
            return
        x, y = self.pose
        a = self.a
        # P6(-1,-5) -> P7(-1,1.5) 북행 구간: x 가 -1 근처이고 y 가 구간 안
        if abs(x - a.leg_x) < 0.8 and a.y_lo <= y <= a.y_hi:
            by = y + a.ahead                    # 진행 방향 앞쪽
            bx = a.leg_x + a.offset             # 경로 중심선에서 옆으로
            self.get_logger().warn(
                f"로봇 ({x:.2f},{y:.2f}) 주행 중 -> 상자 투입 ({bx:.2f},{by:.2f}) "
                f"offset={a.offset}m size={a.size}m")
            subprocess.run([sys.executable, PLACE, "--at", str(bx), str(by),
                            "--name", a.name, "--size", str(a.size)])
            self.done = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--offset", type=float, default=0.55,
                    help="경로 중심선으로부터의 옆 거리 (footprint 0.315 + inflation 0.5)")
    ap.add_argument("--ahead", type=float, default=3.0, help="로봇 앞쪽 거리")
    ap.add_argument("--size", type=float, default=0.3)
    ap.add_argument("--name", default="grazebox")
    ap.add_argument("--leg-x", type=float, default=-1.0)
    ap.add_argument("--y-lo", type=float, default=-4.5)
    ap.add_argument("--y-hi", type=float, default=-2.0)
    ap.add_argument("--timeout", type=float, default=300.0)
    a = ap.parse_args()

    rclpy.init()
    n = Injector(a)
    end = time.time() + a.timeout
    while rclpy.ok() and not n.done and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.2)
    ok = n.done
    n.destroy_node(); rclpy.shutdown()
    print("투입 완료" if ok else "구간 진입을 못 봄 (타임아웃)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
