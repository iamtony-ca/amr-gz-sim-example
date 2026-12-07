#!/usr/bin/env python3
"""[isaac_fleet_ws carto] 판 내내 위치 추정 오차를 기록한다 (AMCL·cartographer 공통).
/tracked_pose (cartographer 가 직접 발행 / AMCL 트랙은 tracked_pose_sim 이 TF 로 발행, frame map) 를 Isaac 참값
/model/<robot>/pose (world = map, grid34 offset 0; [d3] gz 는 PosePublisher 브리지 TFMessage) 와 같은 sim 시각으로 (참값 선형 보간) 비교해 jsonl 로 남긴다.
  ROS_DOMAIN_ID=151 python3 loc_logger.py --robot r1 --out <판>/loc_r1.jsonl [--hz 2] [--sec 0]
  python3 loc_logger.py --summary <판>/loc_r1.jsonl [--skip-sec 60]     # 요약만 (rclpy 불필요)
"""
import argparse, json, math, sys, time

ap = argparse.ArgumentParser()
ap.add_argument('--robot', default='r1'); ap.add_argument('--out', default=None)
ap.add_argument('--hz', type=float, default=2.0); ap.add_argument('--sec', type=float, default=0.0, help='wall s, 0 = until killed')
ap.add_argument('--summary', default=None); ap.add_argument('--skip-sec', type=float, default=0.0, help='summary: drop first sim seconds')
a = ap.parse_args()


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(len(v) * q))] if v else None


def summarize(path, skip):
    rows = [json.loads(l) for l in open(path) if l.strip()]
    if not rows:
        return {'n': 0}
    t0 = rows[0]['t']; rows = [r for r in rows if r['t'] - t0 >= skip]
    e = [r['err_m'] for r in rows]; y = [abs(r['err_yaw_deg']) for r in rows]
    mv = [r for r in rows if r.get('moving')]
    em = [r['err_m'] for r in mv]
    return {'n': len(rows), 'sim_span_s': round(rows[-1]['t'] - rows[0]['t'], 1) if rows else 0,
            'err_m': {'median': round(pct(e, .5), 4), 'p95': round(pct(e, .95), 4), 'max': round(max(e), 4)},
            'err_yaw_deg': {'median': round(pct(y, .5), 3), 'p95': round(pct(y, .95), 3), 'max': round(max(y), 3)},
            'moving': {'n': len(em), 'median': round(pct(em, .5), 4) if em else None, 'p95': round(pct(em, .95), 4) if em else None},
            'frac_gt_0p10': round(sum(1 for x in e if x > 0.10) / len(e), 4), 'frac_gt_0p25': round(sum(1 for x in e if x > 0.25) / len(e), 4),
            'frame': rows[0].get('frame')}


if a.summary:
    print(json.dumps(summarize(a.summary, a.skip_sec)))
    sys.exit(0)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def pick(transforms, robot):
    """[d3 11-18] 모델 본체 자세 고르기 — mobile_robot_gz_sim/scripts/truth_localizer.py pick_transform 과 같은 규칙.
    1) child_frame_id == robot (Isaac 은 여기서 잡힌다 = 예전과 같은 값)  2) '/robot'·'::robot' 으로 끝남 (gz 범위 이름)  3) transform 하나뿐."""
    names = [str(t.child_frame_id or '') for t in transforms]
    for i, n in enumerate(names):
        if n == robot:
            return transforms[i]
    for i, n in enumerate(names):
        if n.endswith('/' + robot) or n.endswith('::' + robot):
            return transforms[i]
    return transforms[0] if len(transforms) == 1 else None


class L(Node):
    def __init__(self):
        super().__init__('isf_loc_logger')
        self.buf = []; self.last = 0.0; self.n = 0
        self.out = open(a.out, 'a', buffering=1)
        self.create_subscription(TFMessage, f'/model/{a.robot}/pose', self.on_truth, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/tracked_pose', self.on_pose, 10)

    def on_truth(self, m):
        tr = pick(m.transforms, a.robot)
        if tr is not None:
            t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            self.buf.append((t, tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation)))
            if len(self.buf) > 300:
                del self.buf[:100]

    def truth_at(self, t):
        b = self.buf
        for k in range(len(b) - 1, 0, -1):
            if b[k - 1][0] <= t <= b[k][0]:
                t0, t1 = b[k - 1][0], b[k][0]
                f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                v = math.hypot(b[k][1] - b[k - 1][1], b[k][2] - b[k - 1][2]) / max(1e-6, t1 - t0)
                return (b[k - 1][1] + f * (b[k][1] - b[k - 1][1]), b[k - 1][2] + f * (b[k][2] - b[k - 1][2]),
                        wrap(b[k - 1][3] + f * wrap(b[k][3] - b[k - 1][3])), v)
        return None

    def on_pose(self, m):
        now = time.time()
        if now - self.last < 1.0 / a.hz:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        tr = self.truth_at(t)
        if tr is None:
            return
        self.last = now; self.n += 1
        yaw = yaw_of(m.pose.orientation)
        ex, ey = m.pose.position.x - tr[0], m.pose.position.y - tr[1]
        self.out.write(json.dumps({'t': round(t, 3), 'wall': round(now, 2), 'frame': m.header.frame_id,
                                   'est': [round(m.pose.position.x, 4), round(m.pose.position.y, 4), round(yaw, 4)],
                                   'truth': [round(tr[0], 4), round(tr[1], 4), round(tr[2], 4)],
                                   'err_m': round(math.hypot(ex, ey), 4), 'err_yaw_deg': round(math.degrees(wrap(yaw - tr[2])), 3),
                                   'moving': tr[3] > 0.05}) + '\n')


rclpy.init(); n = L(); t0 = time.time()
try:
    while rclpy.ok() and (a.sec <= 0 or time.time() - t0 < a.sec):
        rclpy.spin_once(n, timeout_sec=0.2)
except KeyboardInterrupt:
    pass
n.destroy_node()
try:
    rclpy.shutdown()
except Exception:
    pass
