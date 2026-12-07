#!/usr/bin/env python3
# [isaac_fleet_ws carto] /f_scan 헤더 시각 대 /clock, time_increment, scan_time 을 몇 개 찍는다 (cartographer 의 스캔 시간 해석 점검).
import rclpy, time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
rclpy.init(); n = Node('isf_scan_hdr'); got = []; clk = [None]
def cb(m):
    got.append((m.header.stamp.sec + m.header.stamp.nanosec*1e-9, clk[0], m.time_increment, m.scan_time, m.angle_min, m.angle_max, m.angle_increment, len(m.ranges)))
n.create_subscription(LaserScan, '/f_scan', cb, qos_profile_sensor_data)
n.create_subscription(Clock, '/clock', lambda m: clk.__setitem__(0, m.clock.sec + m.clock.nanosec*1e-9), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 6 and len(got) < 8: rclpy.spin_once(n, timeout_sec=0.1)
for g in got: print(g)
