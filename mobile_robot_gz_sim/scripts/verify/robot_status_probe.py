#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""/robot_status 를 호스트 쪽에서 타임스탬프와 함께 기록한다.

`verify_status_pause_udp.py` 는 관제 대역(netns fleet)에서 도는데 그 안에는
domain 88 의 DDS 가 안 보인다. 상태 관측은 이쪽에서 한다.

각 줄: `<epoch> <HH:MM:SS> <status>`  (값이 바뀔 때만 + 5초마다 하트비트)
"""
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Probe(Node):
    def __init__(self):
        super().__init__('robot_status_probe')
        self.last = None
        self.last_beat = 0.0
        self.create_subscription(String, '/robot_status', self._on, 10)

    def _on(self, msg):
        now = time.time()
        if msg.data != self.last:
            print(f'{now:.3f} {time.strftime("%H:%M:%S")} {msg.data}', flush=True)
            self.last = msg.data
            self.last_beat = now
        elif now - self.last_beat > 5.0:
            print(f'{now:.3f} {time.strftime("%H:%M:%S")} {msg.data} (유지)', flush=True)
            self.last_beat = now


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 900.0
    rclpy.init()
    n = Probe()
    print(f'{time.time():.3f} {time.strftime("%H:%M:%S")} __START__', flush=True)
    t0 = time.time()
    while rclpy.ok() and time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.2)
    print(f'{time.time():.3f} {time.strftime("%H:%M:%S")} __END__', flush=True)


if __name__ == '__main__':
    main()
