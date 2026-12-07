#!/usr/bin/env python3
"""[isaac_fleet_ws carto] PhysX lidar 스캔의 실제 광선 시각을 잰다 (cartographer 는 header.stamp = 첫 광선, 광선 i = stamp + i·time_increment 로 해석).
로봇을 제자리에서 일정 각속도로 돌리며 /f_scan, /b_scan 과 참값 /model/<robot>/pose 를 기록 → analyze 단계에서 광선 묶음(색인 구간)마다
지도 벽 (net_grid34.pgm) 과 가장 잘 맞는 시각 오프셋 τ (stamp 기준) 를 찾는다. 회전 중이므로 τ 가 틀리면 각도가 w·τ 만큼 어긋난다.
  ROS_DOMAIN_ID=193 python3 scan_timing_probe.py record --out probe.jsonl [--w 0.8] [--sec 20]
  python3 scan_timing_probe.py analyze probe.jsonl --map net_grid34.yaml
"""
import argparse, json, math, sys, time

ap = argparse.ArgumentParser()
ap.add_argument('mode', choices=['record', 'analyze']); ap.add_argument('path', nargs='?')
ap.add_argument('--out'); ap.add_argument('--robot', default='r1'); ap.add_argument('--w', type=float, default=0.8)
ap.add_argument('--sec', type=float, default=20.0); ap.add_argument('--map')
a = ap.parse_args()
# 하네스 xacro (mobile_robot_gz.urdf.xacro) 의 라이다 장착: (x, y, z, roll, pitch, yaw)
MOUNT = {'f_scan': (0.218, -0.218, math.pi, -math.pi / 4), 'b_scan': (-0.218, 0.218, math.pi, 3 * math.pi / 4)}

if a.mode == 'record':
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import Twist
    rclpy.init(); n = Node('isf_scan_timing_probe'); out = open(a.out, 'w')
    pub = n.create_publisher(Twist, '/cmd_vel', 10)

    def on_truth(m):
        for tr in m.transforms:
            if tr.child_frame_id == a.robot:
                q = tr.transform.rotation
                out.write(json.dumps({'k': 'truth', 't': tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9,
                                      'p': [tr.transform.translation.x, tr.transform.translation.y,
                                            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))]}) + '\n')

    def mk(topic):
        def cb(m):
            out.write(json.dumps({'k': topic, 't': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 'amin': m.angle_min,
                                  'ainc': m.angle_increment, 'tinc': m.time_increment, 'r': [round(x, 4) for x in m.ranges]}) + '\n')
        return cb
    n.create_subscription(TFMessage, f'/model/{a.robot}/pose', on_truth, qos_profile_sensor_data)
    for tp in MOUNT:
        n.create_subscription(LaserScan, '/' + tp, mk(tp), qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < a.sec:
        tw = Twist(); tw.angular.z = a.w if time.time() - t0 > 2.0 else 0.0; pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.02)
    for _ in range(10):
        pub.publish(Twist()); time.sleep(0.05)
    sys.exit(0)

import numpy as np, yaml  # noqa: E402
from PIL import Image  # noqa: E402
from scipy import ndimage  # noqa: E402
import os  # noqa: E402
y = yaml.safe_load(open(a.map)); img = np.array(Image.open(os.path.join(os.path.dirname(a.map), y['image'])).convert('L')).astype(float)
occ = (255 - img) / 255 > 0.65; free = (255 - img) / 255 < 0.196
face = occ & ndimage.binary_dilation(free); res = y['resolution']; ox, oy = y['origin'][:2]; H = occ.shape[0]
dt = ndimage.distance_transform_edt(~face) * res
rows = [json.loads(l) for l in open(a.path)]
tr = np.array([[r['t']] + r['p'] for r in rows if r['k'] == 'truth']); tr = tr[np.argsort(tr[:, 0])]
uw = np.unwrap(tr[:, 3])


def pose_at(t):
    return np.interp(t, tr[:, 0], tr[:, 1]), np.interp(t, tr[:, 0], tr[:, 2]), np.interp(t, tr[:, 0], uw)


def cost(topic, rr, amin, ainc, t_rays):
    mx, my, roll, myaw = MOUNT[topic]
    ang = amin + ainc * np.arange(len(rr)); ok = np.isfinite(rr) & (rr > 0.15) & (rr < 12)
    lx, ly = rr * np.cos(ang), rr * np.sin(ang)
    if abs(roll - math.pi) < 1e-6:
        ly = -ly
    bx = mx + math.cos(myaw) * lx - math.sin(myaw) * ly; by = my + math.sin(myaw) * lx + math.cos(myaw) * ly
    px, py, pyaw = pose_at(t_rays)
    wx = px + np.cos(pyaw) * bx - np.sin(pyaw) * by; wy = py + np.sin(pyaw) * bx + np.cos(pyaw) * by
    fi = (wx - ox) / res - 0.5; fj = (H - 1) - ((wy - oy) / res - 0.5)
    v = ndimage.map_coordinates(dt, [fj, fi], order=1, mode='constant', cval=1.0)
    return v, ok


res_out = {}
for topic in MOUNT:
    scans = [r for r in rows if r['k'] == topic]
    w = np.gradient(uw, tr[:, 0])
    scans = [s for s in scans if abs(np.interp(s['t'], tr[:, 0], w)) > 0.5 * abs(a.w)]
    if not scans:
        continue
    N = len(scans[0]['r']); tinc = scans[0]['tinc']; nb = 6
    best = []
    for b in range(nb):
        idx = np.arange(b * N // nb, (b + 1) * N // nb)
        taus = np.arange(-0.16, 0.081, 0.004); cs = []
        for tau in taus:
            acc = []
            for s in scans:
                rr = np.array(s['r'], dtype=float)
                v, ok = cost(topic, rr, s['amin'], s['ainc'], np.full(N, s['t'] + tau))
                sel = ok.copy(); sel[:] = False; sel[idx] = ok[idx]
                acc.append(np.minimum(v[sel], 0.3))
            cs.append(float(np.concatenate(acc).mean()))
        k = int(np.argmin(cs)); best.append({'rays': [int(idx[0]), int(idx[-1])], 'tau_best_s': round(float(taus[k]), 3), 'cost': round(cs[k], 4)})
    res_out[topic] = {'n_scans': len(scans), 'time_increment': tinc, 'sweep_s': tinc * (N - 1), 'by_ray_block': best}
print(json.dumps(res_out, indent=1))
