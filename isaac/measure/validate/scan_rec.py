#!/usr/bin/env python3
"""[isaac_fleet_ws validate] 한 로봇 도메인의 라이다 스캔과 Isaac 참값 자세를 기록한다 (읽기만, 아무것도 발행하지 않음).
  ROS_DOMAIN_ID=152 python3 scan_rec.py --robot r2 --out <판>/scanrec_r2 [--scans f_scan,b_scan] [--no-scans]
  → <out>_pose.npy (t_sim, x, y, yaw) 30 Hz,  <out>_<topic>_NNN.npz 청크 (60 s 마다: t, angle_min, inc, ranges[n_scan, n_beam])
SIGINT/SIGTERM 에 마지막 청크를 쓰고 끝난다. CAD 외형 대조는 scan_spot.py (호스트, numpy).
"""
import argparse, math, os, signal, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser()
ap.add_argument('--robot', required=True); ap.add_argument('--out', required=True)
ap.add_argument('--scans', default='f_scan,b_scan'); ap.add_argument('--no-scans', action='store_true')
ap.add_argument('--chunk-sec', type=float, default=60.0)
a = ap.parse_args()


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class R(Node):
    def __init__(self):
        super().__init__('isf_scan_rec_' + a.robot)
        self.pose = []; self.buf = {}; self.meta = {}; self.k = {}; self.last_flush = time.time()
        self.create_subscription(TFMessage, f'/model/{a.robot}/pose', self.on_pose, qos_profile_sensor_data)
        if not a.no_scans:
            for tp in a.scans.split(','):
                self.buf[tp] = []; self.k[tp] = 0
                self.create_subscription(LaserScan, '/' + tp, lambda m, tp=tp: self.on_scan(tp, m), qos_profile_sensor_data)

    def on_pose(self, m):
        for tr in m.transforms:
            if tr.child_frame_id == a.robot:
                t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                self.pose.append((t, tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation)))

    def on_scan(self, tp, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.buf[tp].append((t, m.angle_min, m.angle_increment, np.asarray(m.ranges, dtype=np.float32)))
        if time.time() - self.last_flush > a.chunk_sec:
            self.flush()

    def flush(self):
        self.last_flush = time.time()
        for tp, b in self.buf.items():
            if not b:
                continue
            n = max(len(r[3]) for r in b)
            R_ = np.full((len(b), n), np.nan, np.float32)
            for i, r in enumerate(b):
                R_[i, :len(r[3])] = r[3]
            np.savez_compressed(f'{a.out}_{tp}_{self.k[tp]:03d}.npz', t=np.array([r[0] for r in b]),
                                angle_min=np.array([r[1] for r in b]), inc=np.array([r[2] for r in b]), ranges=R_)
            self.k[tp] += 1; self.buf[tp] = []
        if self.pose:
            np.save(f'{a.out}_pose.npy', np.array(self.pose))


STOP = False


def _stop(*_):
    global STOP
    STOP = True


signal.signal(signal.SIGINT, _stop); signal.signal(signal.SIGTERM, _stop)
rclpy.init(); n = R()
while not STOP and rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.2)
n.flush()
print(f'[scan_rec {a.robot}] pose {len(n.pose)} chunks {n.k}', flush=True)
n.destroy_node()
try:
    rclpy.shutdown()
except Exception:
    pass
