#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-23] 후퇴 중 컨트롤러가 **실제로 어떤 속도 명령을 내는지** 기록한다.

MPPI 후퇴가 "성공" 으로 기록되는데 로봇은 89 %가 0.2 m 도 못 움직였다. 두 가지를 갈라야 한다:
  (가) 후진 명령이 **안 나간다** (컨트롤러가 정지를 최선으로 고름)
  (나) 후진 명령은 나가는데 **로봇이 못 간다** (안전 정지·충돌 검사·모터 제약)
`/cmd_vel` 을 그대로 떠서 시각·vx·wz 를 남기고, 나중에 후퇴 구간과 겹쳐 본다.

  ROS_DOMAIN_ID=43 python3 cmdvel_probe.py --out r1.cmdvel --robot r1
"""
import argparse, time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist


class Probe(Node):
    def __init__(self, out, topic):
        super().__init__('cmdvel_probe')
        self.f = open(out, 'a', buffering=1)
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Twist, topic, self.cb, qos)
        self.create_subscription(Twist, topic, self.cb,
                                 QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                                            history=HistoryPolicy.KEEP_LAST))
        self.n = 0

    def cb(self, m):
        self.n += 1
        self.f.write(f'{time.strftime("%H:%M:%S")}.{int(time.time()*1000)%1000:03d} '
                     f'{m.linear.x:+.3f} {m.angular.z:+.3f}\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--topic', default='/cmd_vel')
    a = ap.parse_args()
    rclpy.init()
    n = Probe(a.out, a.topic)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
