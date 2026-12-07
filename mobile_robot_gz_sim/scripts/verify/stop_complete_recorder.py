#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""정지 관련 토픽을 호스트 쪽(netns 밖)에서 기록한다.

verify_stop_complete_udp.py 가 netns "fleet" 안에서 돌기 때문에 ROS 관측은
여기서 따로 한다. JSONL 로 흘려 쓰므로 시험 쪽에서 언제든 읽을 수 있다.

    python3 stop_complete_recorder.py --out /tmp/stopcomp.jsonl
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8


class Rec(Node):
    def __init__(self, out):
        super().__init__("stop_complete_recorder")
        self.f = open(out, "w", buffering=1, encoding="utf-8")
        self.create_subscription(Bool, "/nav_stop_complete",
                                 lambda m: self._w("nav_stop_complete", m.data), 10)
        self.create_subscription(UInt8, "/stop_command",
                                 lambda m: self._w("stop_command", m.data), 10)
        self.create_subscription(UInt8, "/main_stop_command",
                                 lambda m: self._w("main_stop_command", m.data), 10)
        self.create_subscription(String, "/decision_state",
                                 lambda m: self._w("decision_state", m.data), 10)
        self.create_subscription(String, "/robot_status",
                                 lambda m: self._w("robot_status", m.data), 10)
        self.get_logger().info(f"recording -> {out}")

    def _w(self, topic, value):
        self.f.write(json.dumps(
            {"t": time.time(), "topic": topic, "value": value},
            ensure_ascii=False) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/tmp/stopcomp.jsonl")
    a = ap.parse_args()
    rclpy.init()
    n = Rec(a.out)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.f.close()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
