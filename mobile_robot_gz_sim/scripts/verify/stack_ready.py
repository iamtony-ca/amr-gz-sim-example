#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sim 스택이 주행 명령을 받을 수 있는 상태인지 확인한다.

기동 경합으로 cartographer 가 map->odom 을 못 내면 path_validator 가
is_status_ready 를 못 채우고, navigation_manager 는 "goals are occupied" 로
150초를 흘려보낸다. 시험을 돌리기 전에 이걸 먼저 걸러낸다.
"""
import collections
import sys
import time

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from robot_interfaces.msg import PathStaticCollisionInfo, PathAgentCollisionInfo


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
    rclpy.init()
    n = Node("stack_ready")
    c = collections.Counter()
    n.create_subscription(
        TFMessage, "/tf",
        lambda m: c.update([f"tf:{t.header.frame_id}->{t.child_frame_id}"
                            for t in m.transforms]), 50)
    n.create_subscription(String, "/robot_status",
                          lambda m: c.update([f"status:{m.data}"]), 10)
    n.create_subscription(
        PathStaticCollisionInfo, "/path_static_collision_info",
        lambda m: c.update([f"static_ready:{m.is_status_ready}"]), 10)
    n.create_subscription(
        PathAgentCollisionInfo, "/path_agent_collision_info",
        lambda m: c.update([f"agent_ready:{m.is_status_ready}"]), 10)

    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.2)
    n.destroy_node()
    rclpy.shutdown()

    checks = [
        ("map->odom TF", c.get("tf:map->odom", 0) > 0),
        ("odom->base_footprint TF", c.get("tf:odom->base_footprint", 0) > 0),
        ("robot_status 수신", any(k.startswith("status:") for k in c)),
        ("static is_status_ready=True", c.get("static_ready:True", 0) > 0),
        ("agent is_status_ready=True", c.get("agent_ready:True", 0) > 0),
    ]
    for name, ok in checks:
        print(f"  [{'OK' if ok else 'NG'}] {name}")
    if not all(ok for _, ok in checks):
        print("\n관측된 것:")
        for k, v in sorted(c.items()):
            print(f"  {v:5d}  {k}")
    return 0 if all(ok for _, ok in checks) else 1


if __name__ == "__main__":
    sys.exit(main())
