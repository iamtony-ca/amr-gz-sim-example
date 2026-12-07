#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""winros_bridge 의 multi_agent_infos 1초 로그 게이트를 /rosout 으로 기록한다.

[중요] launch 의 stdout 로그(stack.log)를 파싱하면 안 된다. 한 줄이 길면 파일에서
여러 물리 줄로 쪼개지고, 이어지는 줄이 다른 로그의 타임스탬프를 물어 가짜 간격이
만들어진다(실제로 위반 12건이 그렇게 잡혔다). /rosout 은 메시지 단위라 안전하고,
stamp 가 노드 시계(use_sim_time=True 면 sim 시간)라 게이트와 같은 시간축이다.
"""
import re, sys, time, collections
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Log

OUT = sys.argv[1] if len(sys.argv) > 1 else '/tmp/multi_agent_gate.log'
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 100000.0
MID = re.compile(r'map/(\d+)/')


class Rec(Node):
    def __init__(self, f):
        super().__init__('multi_agent_log_recorder')
        self.f = f
        self.create_subscription(Log, '/rosout', self.cb, 100)

    def cb(self, m):
        if 'truncated_path size=' not in m.msg:
            return
        g = MID.search(m.msg)
        if not g:
            return
        sim = m.stamp.sec + m.stamp.nanosec * 1e-9
        self.f.write(f'{sim:.3f} {time.time():.3f} {g.group(1)}\n')
        self.f.flush()


def main():
    rclpy.init()
    with open(OUT, 'w') as f:
        n = Rec(f)
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < DUR:
            rclpy.spin_once(n, timeout_sec=0.2)


if __name__ == '__main__':
    main()
