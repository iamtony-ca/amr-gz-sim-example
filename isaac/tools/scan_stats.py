#!/usr/bin/env python3
"""LaserScan content statistics on one domain (system ROS: source tools/ros_env.sh). For the RTX lidar bring-up:
how many beams are valid / inf / nan / 0 / out of [range_min, range_max], header geometry, stamp spacing.
usage: ROS_DOMAIN_ID=160 python3 tools/scan_stats.py [--topics f_scan,b_scan] [--sec 5] [--json out.json] [--dump-last]
"""
import argparse
import json
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

ap = argparse.ArgumentParser()
ap.add_argument("--topics", default="f_scan,b_scan")
ap.add_argument("--sec", type=float, default=5.0)
ap.add_argument("--json", default=None)
ap.add_argument("--dump-last", action="store_true", help="also store the last message's ranges")
a = ap.parse_args()

rclpy.init()
n = rclpy.create_node("scan_stats")
got = {t: [] for t in a.topics.split(",")}
for t in got:
    n.create_subscription(LaserScan, "/" + t, lambda m, t=t: got[t].append((time.time(), m)), qos_profile_sensor_data)
t_end = time.time() + a.sec
while time.time() < t_end:
    rclpy.spin_once(n, timeout_sec=0.05)
out = {}
for t, L in got.items():
    if not L:
        out[t] = {"msgs": 0}
        continue
    m = L[-1][1]
    st = [x[1].header.stamp.sec + x[1].header.stamp.nanosec * 1e-9 for x in L]
    dts = [round(b - c, 4) for c, b in zip(st, st[1:])]
    per = []
    for _, mm in L:
        r = list(mm.ranges)
        per.append({"valid": sum(1 for x in r if math.isfinite(x) and mm.range_min <= x <= mm.range_max),
                    "inf": sum(1 for x in r if math.isinf(x)), "nan": sum(1 for x in r if math.isnan(x)),
                    "zero": sum(1 for x in r if x == 0.0),
                    "out": sum(1 for x in r if math.isfinite(x) and x != 0.0 and not (mm.range_min <= x <= mm.range_max))})
    r = list(m.ranges)
    valid_idx = [i for i, x in enumerate(r) if math.isfinite(x) and m.range_min <= x <= m.range_max]
    o = {"msgs": len(L), "hz_wall": round((len(L) - 1) / (L[-1][0] - L[0][0]), 2) if len(L) > 1 else None,
         "hz_stamp": round((len(st) - 1) / (st[-1] - st[0]), 2) if len(st) > 1 and st[-1] > st[0] else None,
         "stamp_dt_hist": {str(v): dts.count(v) for v in sorted(set(dts))[:8]},
         "frame": m.header.frame_id, "n": len(r), "angle_min": round(m.angle_min, 6), "angle_max": round(m.angle_max, 6),
         "inc": round(m.angle_increment, 7), "angle_min+(n-1)inc": round(m.angle_min + (len(r) - 1) * m.angle_increment, 6),
         "time_increment": m.time_increment, "scan_time": round(m.scan_time, 5), "range_min": round(m.range_min, 4),
         "range_max": round(m.range_max, 3), "intensities": len(m.intensities),
         "valid_per_msg_min_max": [min(p["valid"] for p in per), max(p["valid"] for p in per)],
         "last": per[-1], "valid_index_first_last": [valid_idx[0], valid_idx[-1]] if valid_idx else None,
         "min_valid_range": round(min(r[i] for i in valid_idx), 4) if valid_idx else None}
    if a.dump_last:
        o["ranges"] = [x if math.isfinite(x) else None for x in r]
        o["intensities_last"] = [round(float(v), 3) for v in m.intensities]
    out[t] = o
    print(t, json.dumps({k: v for k, v in o.items() if k not in ("ranges", "intensities_last")}), flush=True)
if a.json:
    json.dump(out, open(a.json, "w"), indent=1)
n.destroy_node()
rclpy.shutdown()
