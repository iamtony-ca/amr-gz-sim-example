#!/usr/bin/env python3
"""[09-27] 충돌 시험용 r2 운전 도우미 — r2 도메인에서 ROS /cmd_vel 을 20 Hz 로 직접 내고, 몸체 간격을 보며 정확히 멈춘다.

gz 명령 CLI(`gz topic -p`)는 한 번에 0.3~0.5 s 걸려 두 로봇이 초당 0.5 m 로 가까워지면 제때 못 세웠다(C3·S5 에서 r2 가 r1 을 밀었다).

    ROS_DOMAIN_ID=44 python3 r2_driver.py --trigger <파일> --speed 0.2 --stop-gap 0.35 [--timeout 20]

<파일> 이 생기면 출발, r1-r2 몸체 간격(분리축, gz 참값)이 stop-gap 이하가 되면 0 을 내고 멈춘 채 유지, timeout 뒤 종료.
"""
import argparse
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_logger                                        # noqa: E402

HALF = 0.315


def body_gap(p, q):
    def corners(r):
        x, y, th = r
        c, s = math.cos(th), math.sin(th)
        return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((HALF, HALF), (HALF, -HALF), (-HALF, -HALF), (-HALF, HALF))]
    A, B = corners(p), corners(q)
    best = -1e9
    for P, Q in ((A, B), (B, A)):
        for i in range(4):
            x1, y1 = P[i]
            x2, y2 = P[(i + 1) % 4]
            nx, ny = y2 - y1, -(x2 - x1)
            L = math.hypot(nx, ny)
            nx, ny = nx / L, ny / L
            pa = [px * nx + py * ny for px, py in P]
            qb = [qx * nx + qy * ny for qx, qy in Q]
            best = max(best, max(min(qb) - max(pa), min(pa) - max(qb)))
    return best


def pose(r):
    with pose_logger.LOCK:
        p = pose_logger.LAST.get(r)
    return None if p is None else (p[0], p[1], math.radians(p[2]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trigger", required=True)
    ap.add_argument("--speed", type=float, default=0.2)
    ap.add_argument("--stop-gap", type=float, default=0.35)
    ap.add_argument("--timeout", type=float, default=20.0)
    ap.add_argument("--log", default="")
    a = ap.parse_args()
    for r in ("r1", "r2"):
        threading.Thread(target=pose_logger.reader, args=(r,), daemon=True).start()
    rclpy.init()
    n = Node("r2_test_driver")
    pub = n.create_publisher(Twist, "/cmd_vel", 10)
    zero = Twist()
    while not os.path.exists(a.trigger):
        pub.publish(zero)
        time.sleep(0.1)
    t0 = time.time()
    stopped_at = None
    lines = []
    while time.time() - t0 < a.timeout:
        p1, p2 = pose("r1"), pose("r2")
        g = body_gap(p1, p2) if (p1 and p2) else 9.0
        cmd = Twist()
        if stopped_at is None and g > a.stop_gap:
            cmd.linear.x = a.speed
        elif stopped_at is None:
            stopped_at = (time.time() - t0, g)
        pub.publish(cmd)
        lines.append(f"{time.time() - t0:.2f} gap {g:.3f} cmd {cmd.linear.x:.2f}")
        time.sleep(0.05)
    for _ in range(10):
        pub.publish(zero)
        time.sleep(0.05)
    if a.log:
        with open(a.log, "w") as f:
            f.write(f"stopped_at {stopped_at}\n" + "\n".join(lines) + "\n")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
