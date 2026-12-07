#!/usr/bin/env python3
"""[N12 12-07] 명령 끊김 시험: /cmd_vel 을 v 로 on_s 초 (20 Hz) 낸 뒤 아무것도 안 낸다 (노드 사망 흉내). 참값으로 끊긴 뒤 간 거리·정지 시각.
    ROS_DOMAIN_ID=195 python3 -B cmd_cut.py --mid 1 --v 0.3 --on 3 --after 6 --out <json>"""
import argparse, json, math, time, sys, os
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage
ap = argparse.ArgumentParser(); ap.add_argument('--mid', type=int, default=1); ap.add_argument('--v', type=float, default=0.3)
ap.add_argument('--on', type=float, default=3.0); ap.add_argument('--after', type=float, default=6.0); ap.add_argument('--out', required=True)
a = ap.parse_args()
rclpy.init(); n = rclpy.create_node('cmd_cut'); P = {}
pub = n.create_publisher(Twist, '/cmd_vel', 10)
n.create_subscription(TFMessage, f'/model/r{a.mid}/pose', lambda m: P.__setitem__('p', (m.transforms[0].transform.translation.x, m.transforms[0].transform.translation.y)), qos_profile_sensor_data)
t0 = time.monotonic()
while 'p' not in P and time.monotonic() - t0 < 60:
    rclpy.spin_once(n, timeout_sec=0.1)
if 'p' not in P: sys.exit('no pose')
tw = Twist(); tw.linear.x = a.v; rows = []
t0 = time.monotonic()
while time.monotonic() - t0 < a.on + a.after:
    t = time.monotonic() - t0
    if t < a.on: pub.publish(tw)
    end = time.monotonic() + 0.05
    while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.01)
    rows.append((round(t, 3), P['p'][0], P['p'][1]))
cut = [r for r in rows if r[0] >= a.on]
x_cut = cut[0][1]; x_end = rows[-1][1]
stop_t = None
for i in range(len(cut) - 5):
    if abs(cut[i + 5][1] - cut[i][1]) < 0.002:   # 0.25 s 동안 2 mm 미만
        stop_t = round(cut[i][0] - a.on, 2); break
res = dict(v=a.v, on_s=a.on, dist_after_cut=round(x_end - x_cut, 3), stop_after_cut_s=stop_t,
           speed_last_1s=round((rows[-1][1] - rows[-21][1]) / (rows[-1][0] - rows[-21][0]), 3))
json.dump(res, open(a.out, 'w')); print(json.dumps(res))
