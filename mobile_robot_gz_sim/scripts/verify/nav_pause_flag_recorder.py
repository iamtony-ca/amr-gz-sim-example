#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""/nav_pause_flag 의 전이를 호스트 쪽에서 기록한다.

`verify_pause_latch_udp.py` 는 관제 대역(netns fleet)에서 도는데, 그 안에는
domain 88 의 DDS 가 보이지 않아 토픽을 직접 볼 수 없다. 래치 관측은 이쪽에서 한다.

두 가지를 같이 본다.

  (1) VOLATILE 구독으로 전이를 전부 기록 -> 임의 시각 T 의 래치 값은
      "T 이전 마지막 발행값" 이므로 이 기록으로 완전히 재구성된다.
  (2) 주기적으로 TRANSIENT_LOCAL 구독을 새로 만들었다 버린다. 이것이 곧
      "지금 막 재기동한 controller_server 가 받게 될 값" 이다.
      QoS 실측(domain 77): TL 늦은 구독자는 마지막 값을 받고, VOLATILE 은 못 받는다.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from std_msgs.msg import Bool

TL = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE)
VOL = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                 durability=DurabilityPolicy.VOLATILE,
                 reliability=ReliabilityPolicy.RELIABLE)


class Recorder(Node):
    def __init__(self):
        super().__init__('nav_pause_flag_recorder')
        self.last = None
        self.create_subscription(Bool, '/nav_pause_flag', self._on, VOL)

    def _on(self, msg):
        if msg.data != self.last:
            print(f'{time.strftime("%H:%M:%S")}  전이 -> {msg.data}', flush=True)
            self.last = msg.data
        else:
            print(f'{time.strftime("%H:%M:%S")}  재발행  {msg.data}', flush=True)


def probe_latch(node):
    """지금 재기동한 구독자가 받게 될 값 (없으면 None)."""
    got = []
    sub = node.create_subscription(Bool, '/nav_pause_flag',
                                   lambda m: got.append(m.data), TL)
    t0 = time.time()
    while time.time() - t0 < 2.0 and not got:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    return got[0] if got else None


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 900.0
    rclpy.init()
    n = Recorder()
    print(f'{time.strftime("%H:%M:%S")}  기록 시작 ({dur:.0f}s)', flush=True)
    t0 = time.time()
    nxt = 0.0
    while rclpy.ok() and time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() - t0 > nxt:
            nxt += 5.0
            print(f'{time.strftime("%H:%M:%S")}  래치={probe_latch(n)}', flush=True)
    print(f'{time.strftime("%H:%M:%S")}  기록 종료', flush=True)


if __name__ == '__main__':
    main()
