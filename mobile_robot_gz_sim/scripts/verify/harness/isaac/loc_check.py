#!/usr/bin/env python3
"""[isaac_fleet_ws] 로봇 한 대 (한 도메인) 의 실시간 점검 — 짧게 붙였다 뗀다.
  ROS_DOMAIN_ID=<도메인> python3 loc_check.py --run <판 폴더> --robot r1 [--sec 30]
  - /clock: sim 시간 증가 / 벽시계 증가 (RTF), 수신 Hz
  - /tracked_pose (map->base_link, AMCL 기반) vs Isaac 참값 /model/<robot>/pose (30 Hz, world = map, grid34 offset 0): 위치·각도 오차
  - /multi_agent_infos: 메시지 안 로봇 이름·수 (fleet 이웃 정보가 오는지)
"""
import argparse, math, os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseStamped

ap = argparse.ArgumentParser(); ap.add_argument('--run', required=True); ap.add_argument('--robot', required=True)
ap.add_argument('--sec', type=float, default=30.0)
a = ap.parse_args()


def last_truth(path, robot):
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2); n = f.tell(); f.seek(max(0, n - 20000)); lines = f.read().decode(errors='replace').splitlines()
    except OSError:
        return None
    for l in reversed(lines):
        p = l.split()
        if len(p) >= 5 and p[1] == robot:
            return float(p[2]), float(p[3]), float(p[4])
    return None


class N(Node):
    def __init__(self):
        super().__init__('isf_loc_check')
        self.clk = []; self.err = []; self.agents = {}; self.nmai = 0
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.truth = None
        from tf2_msgs.msg import TFMessage
        self.create_subscription(TFMessage, f'/model/{a.robot}/pose', self.on_truth, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/tracked_pose', self.on_pose, 10)
        try:
            from robot_interfaces.msg import MultiAgentInfoArray
            self.create_subscription(MultiAgentInfoArray, '/multi_agent_infos', self.on_mai, 10)
        except Exception as e:  # noqa
            self.get_logger().warn(f'MultiAgentInfoArray import 실패: {e}')

    def on_clock(self, m):
        self.clk.append((time.time(), m.clock.sec + m.clock.nanosec * 1e-9))

    def on_truth(self, m):
        for tr in m.transforms:
            if tr.child_frame_id == a.robot:
                q = tr.transform.rotation
                self.truth = (tr.transform.translation.x, tr.transform.translation.y,
                              math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))

    def on_pose(self, m):
        t = self.truth   # Isaac 참값 30 Hz (world = map, grid34 offset 0)
        if not t: return
        q = m.pose.orientation; yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        dyaw = (yaw - t[2] + 180) % 360 - 180
        self.err.append((math.hypot(m.pose.position.x - t[0], m.pose.position.y - t[1]), abs(dyaw)))

    def on_mai(self, m):
        self.nmai += 1
        for f in ('agents', 'infos', 'data', 'multi_agent_infos', 'agent_infos'):
            if hasattr(m, f):
                for it in getattr(m, f):
                    k = None
                    for g in ('robot_name', 'name', 'robot_id', 'id', 'machine_id'):
                        if hasattr(it, g): k = f'{g}={getattr(it, g)}'; break
                    self.agents[k] = self.agents.get(k, 0) + 1
                break


rclpy.init(); n = N(); t0 = time.time()
while time.time() - t0 < a.sec:
    rclpy.spin_once(n, timeout_sec=0.1)
c = n.clk
res = {'robot': a.robot, 'domain': os.environ.get('ROS_DOMAIN_ID')}
if len(c) > 10:
    res['clock_hz_wall'] = round((len(c) - 1) / (c[-1][0] - c[0][0]), 1)
    res['rtf'] = round((c[-1][1] - c[0][1]) / (c[-1][0] - c[0][0]), 4)
if n.err:
    e = sorted(x[0] for x in n.err); y = sorted(x[1] for x in n.err)
    res['loc_err_m'] = {'n': len(e), 'median': round(e[len(e) // 2], 3), 'p95': round(e[int(len(e) * .95)], 3), 'max': round(e[-1], 3)}
    res['loc_err_yaw_deg'] = {'median': round(y[len(y) // 2], 2), 'max': round(y[-1], 2)}
res['multi_agent_infos'] = {'msgs': n.nmai, 'agents_seen': n.agents}
print(res, flush=True)
n.destroy_node(); rclpy.shutdown()
