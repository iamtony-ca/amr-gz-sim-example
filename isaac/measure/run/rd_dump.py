#!/usr/bin/env python3
"""[S8 판 단계] /robot_description (std_msgs/String, transient_local) 한 메시지를 바이트 그대로 파일에 쓴다 (컨테이너, SW env.sh 뒤).
  ROS_DOMAIN_ID=<도메인> python3 -I -B rd_dump.py <출력 파일> [대기 초 (기본 15)]
  rc 0 = 받음, 1 = 시간 안에 못 받음. 받은 publisher 수도 적는다 (<출력>.info)."""
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

out = sys.argv[1]
wait = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
rclpy.init()
node = rclpy.create_node('s8_rd_dump')
got = []
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(String, '/robot_description', lambda m: got.append(m.data), qos)
t0 = time.monotonic()
while not got and time.monotonic() - t0 < wait:
    rclpy.spin_once(node, timeout_sec=0.2)
pubs = node.count_publishers('/robot_description')
if got:
    with open(out, 'w') as f:
        f.write(got[0])
with open(out + '.info', 'w') as f:
    f.write(f'received={len(got)} publishers={pubs} wait_s={time.monotonic() - t0:.1f}\n')
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if got else 1)
