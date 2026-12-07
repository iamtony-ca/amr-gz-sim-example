#!/usr/bin/env python3
"""[O41 12-07] Isaac + SIM_SAFETY_PLC=emu 정면 접근: /cmd_vel 을 v 로 계속 내고 (Nav2 없음 — PLC 만 본다)
/ros2_safety_plc_status_data (protective·warning·sto), /cmd_vel_plc, 참값 /model/r<MID>/pose 를 20 Hz 로 적는다.

    ROS_DOMAIN_ID=195 python3 -B plc_approach.py --mid 1 --v 0.3 --sec 25 --box-face 2.50 --out <폴더>

출력 <폴더>/approach.csv, approach.json (첫 warning·첫 protective 끊김·STO 꺼짐 시각, 그때와 끝의 몸체 앞면 ~ 상자 간격, 최대 속도).
몸체 앞면 = 참값 x + --front (기본 0.315, 실측 0.32 는 --front 0.32). 판정은 하지 않는다 (사람이 본다)."""
import argparse, csv, json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage
from safety_plc_monitoring_msgs.msg import SafetyPlcMonitoring

ap = argparse.ArgumentParser()
ap.add_argument('--mid', type=int, default=1); ap.add_argument('--v', type=float, default=0.3)
ap.add_argument('--sec', type=float, default=25.0); ap.add_argument('--box-face', type=float, default=2.50)
ap.add_argument('--front', type=float, default=0.315); ap.add_argument('--wait', type=float, default=30.0)
ap.add_argument('--out', required=True)
a = ap.parse_args()
dom = int(os.environ.get('ROS_DOMAIN_ID', '-1'))
if not 190 <= dom <= 199:
    sys.exit(f'ROS_DOMAIN_ID={dom}: 도구 구역 190–199 만')
os.makedirs(a.out, exist_ok=True)


class P(Node):
    def __init__(self):
        super().__init__('plc_approach')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.st = None; self.plc_cmd = None; self.pose = None
        self.create_subscription(SafetyPlcMonitoring, '/ros2_safety_plc_status_data', self._st, 10)
        self.create_subscription(Twist, '/cmd_vel_plc', lambda m: setattr(self, 'plc_cmd', m.linear.x), 10)
        self.create_subscription(TFMessage, f'/model/r{a.mid}/pose', self._pose, qos_profile_sensor_data)

    def _st(self, m):
        g = lambda k: getattr(m, k, None)
        self.st = {k: g(k) for k in ('protective_front', 'protective_rear', 'warning_front', 'warning_rear', 'sto')}

    def _pose(self, m):
        for t in m.transforms:
            self.pose = (t.transform.translation.x, t.transform.translation.y)


rclpy.init(); n = P()
t0 = time.monotonic()
while (n.st is None or n.pose is None) and time.monotonic() - t0 < a.wait:
    rclpy.spin_once(n, timeout_sec=0.1)
if n.st is None or n.pose is None:
    sys.exit(f'기다림 {a.wait} s 안에 status/pose 없음 (st {n.st is not None}, pose {n.pose is not None})')
rows = []; ev = {}; tw = Twist(); tw.linear.x = a.v
t0 = time.monotonic(); last = None
while time.monotonic() - t0 < a.sec:
    n.pub.publish(tw)
    end = time.monotonic() + 0.05
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.01)
    t = time.monotonic() - t0; x, y = n.pose; gap = a.box_face - (x + a.front)
    spd = None if last is None else math.hypot(x - last[1], y - last[2]) / max(t - last[0], 1e-3)
    last = (t, x, y)
    st = dict(n.st)
    rows.append({'t': round(t, 3), 'x': round(x, 4), 'y': round(y, 4), 'gap': round(gap, 4), 'speed': None if spd is None else round(spd, 3),
                 'cmd_plc': n.plc_cmd, **st})
    for k, cond in (('warning', st['warning_front']), ('protective_cut', st['protective_front'] is False), ('sto_off', st['sto'] is False)):
        if cond and k not in ev:
            ev[k] = {'t': round(t, 3), 'gap': round(gap, 4), 'speed': rows[-1]['speed']}
n.pub.publish(Twist())
with open(os.path.join(a.out, 'approach.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
sp = [r['speed'] for r in rows if r['speed'] is not None]
res = {'v_cmd': a.v, 'box_face': a.box_face, 'front': a.front, 'events': ev, 'final_gap': rows[-1]['gap'],
       'min_gap': min(r['gap'] for r in rows), 'max_speed': max(sp) if sp else None,
       'final_speed_avg_1s': round(sum(r['speed'] or 0 for r in rows[-20:]) / 20, 3), 'n': len(rows)}
json.dump(res, open(os.path.join(a.out, 'approach.json'), 'w'), indent=1)
print(json.dumps(res, ensure_ascii=False))
