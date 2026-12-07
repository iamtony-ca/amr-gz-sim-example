#!/usr/bin/env python3
"""[S5b 11-18] 뒤쪽 점 버림 기록기 (읽기만, 로봇 하나, 그 로봇 도메인). rear_stats.py 가 읽는다.

  ROS_DOMAIN_ID=<도메인> python3 rear_rec.py --robot r1 --out <폴더> [--snap-sec 2] [--chunk-sec 60] [--half 1.6]

구독 (읽기만, 서비스·파라미터 호출 없음):
  /tf                          odom→base_footprint (30 Hz) 만 남긴다 (x y z qx qy qz qw, stamp)
  /odom                        pose 전체 + twist 6 성분 (stamp)
  /model/<robot>/pose          참값 (world). gz 는 PosePublisher TFMessage 라 child 이름으로 고른다 (loc_logger.py 와 같은 규칙)
  /scan                        병합 스캔. 링 버퍼 (최근 2 s) 에만 두고 스냅샷 때 하나 고른다
  /local_costmap/costmap_raw   + _updates (full 만 받으면 값이 언다 — 옛 hold_probe.py Grid 규칙). local 은 always_send_full 이라 full 2 Hz
스냅샷 (--snap-sec 마다, costmap full/update 를 받은 뒤): local costmap 가운데 ±half m 자르기 + 그 stamp 의 0.25 s 앞에 가장 가까운 스캔.
  지표 정의는 옛 PRIV/history/ifw/results/block/hold/tools/local_rear.py:19-30 (0.45<r<1.5, 몸체 x ±0.35, z<0, 같은 셀 254).
출력: <out>/rear_<n>.npz (--chunk-sec 마다), 끝 (SIGINT/SIGTERM) 에 마지막 청크. <out>/rear_rec.json (설정·토픽·수).
콜백은 복사만 한다. 기록기 구독은 CPU 를 바꾸므로 이 기록기를 붙인 판은 지표용이다 (CPU 판정은 붙이지 않은 판으로).
"""
import argparse, collections, json, math, os, signal, sys, threading, time

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--robot', required=True, help='robots.json name (r1)')
ap.add_argument('--out', required=True)
ap.add_argument('--snap-sec', type=float, default=2.0)
ap.add_argument('--chunk-sec', type=float, default=60.0)
ap.add_argument('--half', type=float, default=1.6, help='local costmap 저장 반폭 (m, 가운데 = 로봇)')
ap.add_argument('--scan-lead', type=float, default=0.25, help='costmap stamp 보다 이만큼 앞의 스캔을 고른다 (s)')
ap.add_argument('--scan-topic', default='/scan')
ap.add_argument('--costmap', default='/local_costmap/costmap_raw')
a = ap.parse_args()

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from nav2_msgs.msg import Costmap, CostmapUpdate  # noqa: E402

LATCH = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   history=HistoryPolicy.KEEP_LAST)
UPD = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST)


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def pick(transforms, robot):  # SW/carto/loc_logger.py 와 같은 규칙
    names = [str(t.child_frame_id or '') for t in transforms]
    for i, n in enumerate(names):
        if n == robot:
            return transforms[i]
    for i, n in enumerate(names):
        if n.endswith('/' + robot) or n.endswith('::' + robot):
            return transforms[i]
    return transforms[0] if len(transforms) == 1 else None


class Rec(Node):
    def __init__(self):
        super().__init__('isf_rear_rec')
        self.lock = threading.RLock()   # 신호 처리기 (같은 스레드) 가 flush 를 부른다
        self.reset()
        self.nchunk = 0
        self.counts = collections.Counter()
        self.scan_buf = collections.deque(maxlen=60)   # (stamp, ranges, a0, da, frame)
        self.grid = None; self.meta = None; self.cm_st = None; self.cm_dirty = False
        self.last_snap = -1e9; self.t_chunk = time.time()
        self.frames = collections.Counter()
        self.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=100))
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(TFMessage, f'/model/{a.robot}/pose', self.on_model, qos_profile_sensor_data)
        self.create_subscription(LaserScan, a.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Costmap, a.costmap, self.on_full, LATCH)
        self.create_subscription(CostmapUpdate, a.costmap + '_updates', self.on_upd, UPD)
        self.create_timer(0.2, self.tick)

    def reset(self):
        self.tf = []; self.odom = []; self.model = []; self.snaps = []

    # --- 콜백: 복사만
    def on_tf(self, m):
        for tr in m.transforms:
            if tr.child_frame_id == 'base_footprint' and tr.header.frame_id == 'odom':
                v, q = tr.transform.translation, tr.transform.rotation
                with self.lock:
                    self.tf.append((stamp(tr.header), v.x, v.y, v.z, q.x, q.y, q.z, q.w))
                self.counts['tf'] += 1

    def on_odom(self, m):
        p, q, tl, ta = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        with self.lock:
            self.odom.append((stamp(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w, tl.x, tl.y, tl.z, ta.x, ta.y, ta.z))
        self.counts['odom'] += 1
        self.frames['odom:' + m.header.frame_id + '>' + m.child_frame_id] += 1

    def on_model(self, m):
        tr = pick(m.transforms, a.robot)
        if tr is None:
            return
        v, q = tr.transform.translation, tr.transform.rotation
        with self.lock:
            self.model.append((stamp(tr.header), v.x, v.y, v.z, q.x, q.y, q.z, q.w))
        self.counts['model'] += 1

    def on_scan(self, m):
        self.scan_buf.append((stamp(m.header), np.asarray(m.ranges, np.float32), m.angle_min, m.angle_increment, m.header.frame_id))
        self.counts['scan'] += 1
        self.frames['scan:' + m.header.frame_id] += 1

    def on_full(self, m):
        md = m.metadata
        self.meta = {'res': md.resolution, 'w': md.size_x, 'h': md.size_y, 'ox': md.origin.position.x,
                     'oy': md.origin.position.y, 'frame': m.header.frame_id}
        self.grid = np.frombuffer(bytes(m.data), np.uint8).reshape(md.size_y, md.size_x).copy()
        self.cm_st = stamp(m.header); self.cm_dirty = True
        self.counts['cm_full'] += 1
        self.frames['cm:' + m.header.frame_id] += 1

    def on_upd(self, u):
        if self.grid is None:
            return
        H, W = self.grid.shape
        blk = np.frombuffer(bytes(u.data), np.uint8).reshape(u.size_y, u.size_x)
        y1, x1 = min(H, u.y + u.size_y), min(W, u.x + u.size_x)
        self.grid[u.y:y1, u.x:x1] = blk[:y1 - u.y, :x1 - u.x]
        self.cm_st = stamp(u.header); self.cm_dirty = True
        self.counts['cm_upd'] += 1

    # --- 스냅샷·청크
    def tick(self):
        if self.cm_dirty and self.grid is not None and self.scan_buf and self.cm_st - self.last_snap >= a.snap_sec:
            self.cm_dirty = False
            t_want = self.cm_st - a.scan_lead
            sc = min(self.scan_buf, key=lambda s: abs(s[0] - t_want))
            md = self.meta; hw = int(round(a.half / md['res']))
            ci, cj = md['w'] // 2, md['h'] // 2
            i0, j0 = max(0, ci - hw), max(0, cj - hw)
            sub = self.grid[j0:min(md['h'], cj + hw), i0:min(md['w'], ci + hw)].copy()
            with self.lock:
                self.snaps.append({'cm_st': self.cm_st, 'cm': sub, 'hdr': dict(md, i0=i0, j0=j0),
                                   'sc_st': sc[0], 'r': sc[1], 'a0': sc[2], 'da': sc[3], 'sc_fr': sc[4]})
            self.last_snap = self.cm_st
            self.counts['snap'] += 1
        if time.time() - self.t_chunk >= a.chunk_sec:
            self.flush()

    def flush(self):
        with self.lock:
            tf, od, mo, sn = self.tf, self.odom, self.model, self.snaps
            self.reset()
        self.t_chunk = time.time()
        if not (tf or od or mo or sn):
            return
        d = {'tf': np.array(tf, np.float64).reshape(-1, 8), 'odom': np.array(od, np.float64).reshape(-1, 14),
             'model': np.array(mo, np.float64).reshape(-1, 8)}
        d['snap_meta'] = np.array([json.dumps({k: v for k, v in s.items() if k not in ('cm', 'r')}) for s in sn])
        for k, s in enumerate(sn):
            d[f'cm_{k}'] = s['cm']; d[f'r_{k}'] = s['r']
        p = os.path.join(a.out, f'rear_{self.nchunk:03d}.npz')
        np.savez_compressed(p, **d)
        self.nchunk += 1
        self.write_info()

    def write_info(self):
        info = {'robot': a.robot, 'domain': os.environ.get('ROS_DOMAIN_ID'), 'args': vars(a), 'chunks': self.nchunk,
                'counts': dict(self.counts), 'frames': dict(self.frames), 'wall': time.time()}
        with open(os.path.join(a.out, 'rear_rec.json'), 'w') as f:
            json.dump(info, f, indent=1)


def main():
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = Rec()
    done = threading.Event()

    def stop(*_):
        if done.is_set():
            return
        done.set()
        try:
            node.flush(); node.write_info()
        finally:
            os._exit(0)

    signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(node)
    except Exception as e:  # noqa: BLE001
        print('spin 끝:', e, file=sys.stderr)
    stop()


if __name__ == '__main__':
    main()
