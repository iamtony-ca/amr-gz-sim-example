#!/usr/bin/env python3
"""[isaac_fleet_ws carto] grid34 매핑 판용 주행기 — Isaac 참값 /model/<robot>/pose 로 통로 중심선을 따라 /cmd_vel 을 낸다.
Nav2·AMCL 없이 돈다 (cartographer mapping 만 켜 둔 판). 동시에 /tracked_pose (cartographer, carto_map 프레임) 와
참값(지도 프레임 M, grid34 는 world = map) 을 같은 sim 시각으로 짝지어 jsonl 로 남긴다 → fit_frame.py 가 C→M 변환을 구한다.

  ROS_DOMAIN_ID=191 python3 truth_route_driver.py --robot r1 --pairs <out>/pairs.jsonl [--route grid34_all] [--speed 0.4]

경로 grid34_all: 노드 x ∈ {-18,-13,-8,-3}, y ∈ {4,0,-4} (통로 중심; 지도 net_grid34.pgm 에서 확인) 의 17 개 변을 모두 한 번 이상 지나는
고리 (약 110 m). 시작·끝은 (-15.5, 0.0) 서쪽 방향 = 스폰.
"""
import argparse, json, math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped
from tf2_msgs.msg import TFMessage

ROUTES = {
    'grid34_all': [(-18, 0), (-18, 4), (-13, 4), (-13, 0), (-8, 0), (-8, 4), (-3, 4), (-3, 0), (-3, -4), (-8, -4),
                   (-8, 0), (-3, 0), (-8, 0), (-13, 0), (-13, -4), (-18, -4), (-18, 0), (-13, 0), (-13, 4), (-8, 4),
                   (-8, 0), (-8, -4), (-13, -4), (-13, 0), (-15.5, 0)],
    'short': [(-18, 0), (-18, 4), (-13, 4), (-13, 0), (-15.5, 0)],
}

ap = argparse.ArgumentParser()
ap.add_argument('--robot', default='r1')
ap.add_argument('--route', default='grid34_all', choices=sorted(ROUTES))
ap.add_argument('--speed', type=float, default=0.4)
ap.add_argument('--wmax', type=float, default=0.6)
ap.add_argument('--pairs', default=None, help='jsonl: {t, carto:[x,y,yaw], truth:[x,y,yaw]} (rad)')
ap.add_argument('--pair-hz', type=float, default=10.0)
ap.add_argument('--timeout', type=float, default=1500.0, help='wall s')
ap.add_argument('--final-yaw-deg', type=float, default=180.0)
a = ap.parse_args()


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


class Drv(Node):
    def __init__(self):
        super().__init__('isf_truth_route_driver')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(TFMessage, f'/model/{a.robot}/pose', self.on_truth, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/tracked_pose', self.on_tracked, 10)
        self.buf = []            # (t, x, y, yaw) truth, sim time
        self.truth = None
        self.route = list(ROUTES[a.route]); self.i = 0; self.done = False; self.phase = 'route'
        self.out = open(a.pairs, 'a', buffering=1) if a.pairs else None
        self.last_pair = 0.0; self.npairs = 0; self.dist = 0.0; self.prev = None
        self.t_start = time.time()
        self.create_timer(0.05, self.step)

    def on_truth(self, m):
        for tr in m.transforms:
            if tr.child_frame_id == a.robot:
                t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                p = (t, tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation))
                self.truth = p
                self.buf.append(p)
                if len(self.buf) > 300:
                    del self.buf[:100]
                if self.prev:
                    self.dist += math.hypot(p[1] - self.prev[1], p[2] - self.prev[2])
                self.prev = p

    def truth_at(self, t):
        b = self.buf
        if len(b) < 2 or t < b[0][0] or t > b[-1][0]:
            return None
        for k in range(len(b) - 1, 0, -1):
            if b[k - 1][0] <= t <= b[k][0]:
                t0, t1 = b[k - 1][0], b[k][0]
                f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                return (b[k - 1][1] + f * (b[k][1] - b[k - 1][1]), b[k - 1][2] + f * (b[k][2] - b[k - 1][2]),
                        wrap(b[k - 1][3] + f * wrap(b[k][3] - b[k - 1][3])))
        return None

    def on_tracked(self, m):
        if not self.out:
            return
        now = time.time()
        if now - self.last_pair < 1.0 / a.pair_hz:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        tr = self.truth_at(t)
        if tr is None:
            return
        self.last_pair = now; self.npairs += 1
        self.out.write(json.dumps({'t': round(t, 3), 'frame': m.header.frame_id,
                                   'carto': [m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)],
                                   'truth': list(tr)}) + '\n')

    def cmd(self, v, w):
        tw = Twist(); tw.linear.x = float(v); tw.angular.z = float(w); self.pub.publish(tw)

    def step(self):
        if self.done:
            return
        if time.time() - self.t_start > a.timeout:
            self.get_logger().error('timeout'); self.finish(2); return
        if not self.truth:
            return
        _, x, y, yaw = self.truth
        if self.phase == 'align':
            e = wrap(math.radians(a.final_yaw_deg) - yaw)
            if abs(e) < 0.03:
                self.finish(0); return
            self.cmd(0, max(-a.wmax, min(a.wmax, 1.5 * e))); return
        tx, ty = self.route[self.i]
        dx, dy = tx - x, ty - y; d = math.hypot(dx, dy)
        if d < 0.06:
            self.get_logger().info(f'wp {self.i} ({tx},{ty}) reached, dist {self.dist:.1f} m, pairs {self.npairs}')
            self.i += 1
            if self.i >= len(self.route):
                self.phase = 'align'; self.cmd(0, 0)
            return
        e = wrap(math.atan2(dy, dx) - yaw)
        if abs(e) > 0.25 or (d < 0.3 and abs(e) > 0.6):
            self.cmd(0, max(-a.wmax, min(a.wmax, 1.5 * e)))
        else:
            v = max(0.06, min(a.speed, 0.8 * d))
            self.cmd(v, max(-a.wmax, min(a.wmax, 2.0 * e)))

    def finish(self, rc):
        for _ in range(5):
            self.cmd(0, 0); time.sleep(0.05)
        self.done = True; self.rc = rc
        self.get_logger().info(f'finished rc={rc} dist {self.dist:.1f} m pairs {self.npairs} wall {time.time() - self.t_start:.0f} s')


rclpy.init(); n = Drv(); n.rc = 1
while rclpy.ok() and not n.done:
    rclpy.spin_once(n, timeout_sec=0.1)
print(json.dumps({'rc': n.rc, 'dist_m': round(n.dist, 2), 'pairs': n.npairs, 'wall_s': round(time.time() - n.t_start, 1)}), flush=True)
n.destroy_node(); rclpy.shutdown()
sys.exit(n.rc)
