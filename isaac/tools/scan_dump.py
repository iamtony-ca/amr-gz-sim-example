#!/usr/bin/env python3
"""save one LaserScan's ranges as JSON (system ROS): scan_dump.py /f_scan out.json; or compare: scan_dump.py --diff a.json b.json"""
import json, math, sys
if sys.argv[1] == "--diff":
    a, b = json.load(open(sys.argv[2])), json.load(open(sys.argv[3]))
    d = [(i, ra, rb) for i, (ra, rb) in enumerate(zip(a["r"], b["r"])) if abs((ra if math.isfinite(ra) else 99) - (rb if math.isfinite(rb) else 99)) > 0.05]
    print(f"beams changed >5cm: {len(d)}" + (f"; e.g. beam {d[len(d)//2][0]} ({math.degrees(a['amin'] + d[len(d)//2][0] * a['inc']):.1f} deg) "
          f"{d[len(d)//2][1]:.3f} -> {d[len(d)//2][2]:.3f} m" if d else ""))
    sys.exit(0)
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node("scan_dump"); got = []
n.create_subscription(LaserScan, sys.argv[1], lambda m: got.append(m), qos_profile_sensor_data)
while len(got) < 3:
    rclpy.spin_once(n, timeout_sec=0.2)
m = got[-1]
json.dump({"amin": m.angle_min, "inc": m.angle_increment, "r": [x if math.isfinite(x) else 99.0 for x in m.ranges]}, open(sys.argv[2], "w"))
