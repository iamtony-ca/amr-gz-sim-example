#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-03] recovery MPPI 재현 rig — 로봇 1대 (사용자: "recovery planner 는 path 를 만들었는데 MPPI controller 가 주행을 못 함,
장애물이 근처지만 육안으로는 공간이 충분").

판(shot) 하나:
  1. CPU 확인 → staging 으로 순간이동 (gz set_pose + AMCL initialpose + costmap clear) 후 참값·AMCL 확인, 어긋나면 INVALID
  2. gz 참값 자세 기준으로 장애물(정적 상자)을 로봇 좌표계 상대 위치에 놓는다 (gap = costmap footprint 끝 → 상자 면)
  3. local/global costmap 이 상자를 그릴 때까지 기다린 뒤 footprint 외곽선 비용 snapshot
  4. 로봇 기준 상대 goal 들을 map 좌표로 바꿔 NavigateThroughPoses(behavior_tree=rig BT) 발송
     rig BT = 현장 Config + ManeuverSubtree 원문 (make_rig_bt.py) → RecoveryGridBased1/2 로 계획, 0.45 m 절단, RecoveryFollowPath1 추종
  5. 끝(또는 hard cap)까지 /rosout(controller·planner·bt_navigator·smoother)·/bt_error_code·참값 자세 기록
  6. 상자 제거, shot.json 기록, 분류(classify)

    source install/setup.bash; ROS_DOMAIN_ID=43 python3 maneuver_rig.py --cases cases/S0.yaml --out $SIM_RUNS/mppi_recov/S0
case 형식 (yaml 목록):
  - id: L010_F
    staging: [-10.5, 0.0, 180]          # 생략하면 --staging
    obstacles:                         # side: L(+y) R(-y) F(+x) B(-x) FL FR BL BR (로봇 좌표계)
      - {side: L, gap: 0.10, along: 0.0, sx: 1.2, sy: 0.15}      # sx = 로봇 x 방향 길이, sy = y 방향 길이
      - {side: FL, gap: 0.05, gap_y: 0.05, sx: 0.3, sy: 0.3}     # 모서리: gap = x 방향, gap_y = y 방향
    goals: [[1.5, 0.0, 0], [3.0, 0.0, 0]]   # 로봇 좌표계 (x, y, 상대 yaw 도)
    bt: AB                             # AB | A | B
    repeat: 2
    appear:                            # [10-05 S8 E3] 첫 controller goal 수신 후 after_goal_s 초에 그 순간 참값 기준으로 상자 생성
      - {after_goal_s: 0.8, side: F, gap: 0.20, sx: 0.3, sy: 0.6}

[10-05 S8 E0] --ab <yaml> : 판(shot) 단위 OLD/NEW 교대 (repeat k 짝수 OLD→NEW, 홀수 NEW→OLD). 판 직전에 rig 노드가
  /controller_server/set_parameters 로 값을 쓰고 get_parameters echo 로 확인 (다르면 INVALID_PARAM 으로 중단). 끝·SIGINT/TERM 에 NEW 복원.
  ab yaml: {node: /controller_server, params: {RecoveryFollowPath1.x: {old: .., new: .., type: double|integer}}}
"""
import argparse
import datetime
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import uuid

import rclpy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path
from rcl_interfaces.msg import Log, Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt16, String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'harness', 'multi'))
import pose_logger  # noqa: E402  gz 참값 자세 상주 구독 (/model/<r>/pose)

WORLD = 'corridor_net'
MODEL = 'r1'
FP_FRONT, FP_BACK, FP_HALF = 0.32, -0.315, 0.315      # costmap footprint (nav2_params.yaml:1162)
LOGGERS = ('controller_server', 'planner_server', 'bt_navigator', 'smoother_server',
           'roi_range_manager', 'velocity_modifier', 'robot_status_manager',
           'fleet_decision')                          # [10-06] fleet V2 recovery 단계 (3단계 RecoveryGridBased2Plain) 확인용
SDF = """<?xml version="1.0"?><sdf version="1.8"><model name="{name}"><static>true</static><link name="link">
<collision name="c"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>
<visual name="v"><geometry><box><size>{sx} {sy} {h}</size></box></geometry>
<material><ambient>0.9 0.2 0.2 1</ambient><diffuse>0.9 0.2 0.2 1</diffuse></material></visual></link></model></sdf>"""


def cpu_pct(sec=3.0):
    def rd():
        v = list(map(int, open('/proc/stat').readline().split()[1:]))
        return sum(v), v[3] + v[4]
    t0, i0 = rd()
    time.sleep(sec)
    t1, i1 = rd()
    return 100.0 * (1 - (i1 - i0) / max(1, t1 - t0))


def yaw_q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def to_world(px, py, rx, ry, ryaw):
    c, s = math.cos(ryaw), math.sin(ryaw)
    return rx + c * px - s * py, ry + s * px + c * py


def obstacle_center(o):
    """로봇 좌표계에서 상자 중심. gap 은 costmap footprint 끝에서 상자 면까지."""
    side, g, gy = o['side'], float(o['gap']), float(o.get('gap_y', o['gap']))
    sx, sy, al = float(o.get('sx', 0.3)), float(o.get('sy', 0.3)), float(o.get('along', 0.0))
    if side == 'L':
        return al, FP_HALF + g + sy / 2
    if side == 'R':
        return al, -(FP_HALF + g + sy / 2)
    if side == 'F':
        return FP_FRONT + g + sx / 2, al
    if side == 'B':
        return FP_BACK - g - sx / 2, al
    xs = FP_FRONT + g + sx / 2 if side[0] == 'F' else FP_BACK - g - sx / 2
    ys = FP_HALF + gy + sy / 2 if side[1] == 'L' else -(FP_HALF + gy + sy / 2)
    return xs, ys


def gz_create(name, x, y, yaw, sx, sy, h=0.8):
    """[11-03 corner] h = 상자 높이 (m, 기본 0.8 = 예전 고정값). 바닥에 놓이도록 z = h/2."""
    f = tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False)
    f.write(SDF.format(name=name, sx=sx, sy=sy, h=h))
    f.close()
    qz, qw = yaw_q(yaw)
    r = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/create', '--reqtype', 'gz.msgs.EntityFactory',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req',
                        f'sdf_filename: "{f.name}" name: "{name}" pose: {{position: {{x: {x} y: {y} z: {h / 2}}} '
                        f'orientation: {{z: {qz} w: {qw}}}}}'], capture_output=True, text=True)
    return 'data: true' in r.stdout


def gz_remove(name):
    r = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/remove', '--reqtype', 'gz.msgs.Entity',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
                       capture_output=True, text=True)
    return 'data: true' in r.stdout


def gz_set_pose(x, y, yaw):
    qz, qw = yaw_q(yaw)
    r = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype',
                        'gz.msgs.Boolean', '--timeout', '3000', '--req',
                        f'name: "{MODEL}" position: {{x: {x} y: {y} z: 0.01}} orientation: {{z: {qz} w: {qw}}}'],
                       capture_output=True, text=True)
    return 'data: true' in r.stdout


def apply_params(sets):
    """'[node:]name=value' 목록을 ros2 param set 으로 건다. 되돌릴 목록(원래 값)을 돌려준다."""
    restore = []
    for kv in sets:
        k, v = kv.split('=', 1)
        node, name = (k.split(':', 1) if ':' in k else ('/controller_server', k))
        g = subprocess.run(['ros2', 'param', 'get', node, name], capture_output=True, text=True, timeout=20).stdout.strip()
        old = g.split(':', 1)[1].strip() if ':' in g else None
        r = subprocess.run(['ros2', 'param', 'set', node, name, v], capture_output=True, text=True, timeout=20)
        print(f'[param] {node} {name} {old} -> {v}: {r.stdout.strip() or r.stderr.strip()}', flush=True)
        if old is not None:
            restore.append(f'{node}:{name}={old.lower() if old in ("True", "False") else old}')
    return restore


def true_pose():
    with pose_logger.LOCK:
        p = pose_logger.LAST.get(MODEL)
    return None if p is None else (p[0], p[1], math.radians(p[2]))


class Rig(Node):
    def __init__(self):
        super().__init__('mppi_recovery_rig')
        self.nav = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.tfb = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.lock = threading.Lock()
        self.rec = None                       # 기록 중인 shot dict
        q_log = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Log, '/rosout', self._on_log, q_log)
        self.create_subscription(UInt16, '/bt_error_code', self._on_err, 50)
        self.create_subscription(String, '/robot_status', self._on_status, 50)
        for tp in ('/plan', '/plan_truncated_short'):
            self.create_subscription(Path, tp, lambda m, tp=tp: self._on_path(tp, m), 20)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_cmd, 50)
        q_sel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           history=HistoryPolicy.KEEP_LAST)
        for tp in ('/planner_selector', '/current_planner'):      # [10-06] fleet 플래너 전환 · BT 가 실제 고른 플래너
            for q in (q_sel, 10):
                self.create_subscription(String, tp, lambda m, tp=tp: self._on_sel(tp, m), q)
        q_cm = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          history=HistoryPolicy.KEEP_LAST)
        self.cm = {}
        self.create_subscription(Costmap, '/local_costmap/costmap_raw', lambda m: self._on_cm('local', m), q_cm)
        self.create_subscription(Costmap, '/global_costmap/costmap_raw', lambda m: self._on_cm('global', m), q_cm)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.active_gh = None
        self.clear_l = self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.clear_g = self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.pcli = {}

    # ---------------- [10-05 S8 E0] 파라미터 직접 set/get ----------------
    def _call(self, srv, node, req, timeout=5.0):
        key = (srv.__name__, node)
        if key not in self.pcli:
            self.pcli[key] = self.create_client(srv, f"{node}/{'set_parameters' if srv is SetParameters else 'get_parameters'}")
        c = self.pcli[key]
        if not c.wait_for_service(timeout_sec=timeout):
            return None
        f = c.call_async(req)
        t_end = time.time() + timeout
        while not f.done() and time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return f.result() if f.done() else None

    def get_params(self, node, names):
        req = GetParameters.Request()
        req.names = list(names)
        r = self._call(GetParameters, node, req)
        if r is None:
            return None
        out = {}
        for n, v in zip(names, r.values):
            out[n] = (v.double_value if v.type == ParameterType.PARAMETER_DOUBLE else
                      v.integer_value if v.type == ParameterType.PARAMETER_INTEGER else None)
        return out

    def set_params(self, node, vals, types):
        req = SetParameters.Request()
        for n, v in vals.items():
            pv = ParameterValue()
            if types[n] == 'integer':
                pv.type, pv.integer_value = ParameterType.PARAMETER_INTEGER, int(v)
            else:
                pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(v)
            req.parameters.append(Parameter(name=n, value=pv))
        r = self._call(SetParameters, node, req)
        return r is not None and all(x.successful for x in r.results)

    def apply_arm(self, ab, arm):
        """arm('old'|'new') 값 쓰기 → echo. 성공이면 echo dict, 실패면 None."""
        node, P = ab['node'], ab['params']
        vals = {n: P[n][arm] for n in P}
        types = {n: P[n].get('type', 'double') for n in P}
        for _ in range(3):
            if self.set_params(node, vals, types):
                echo = self.get_params(node, list(P))
                if echo and all(echo[n] is not None and abs(float(echo[n]) - float(vals[n])) < 1e-9 for n in P):
                    return echo
            self.spin_for(1.0)
        return None

    # ---------------- 수신 ----------------
    def _on_log(self, m):
        if not any(k in m.name for k in LOGGERS):
            return
        with self.lock:
            if self.rec is not None:
                self.rec['rosout'].append({'t': time.time(), 'name': m.name, 'lvl': int(m.level), 'msg': m.msg})

    def _on_err(self, m):
        with self.lock:
            if self.rec is not None:
                self.rec['bt_error_code'].append({'t': time.time(), 'code': int(m.data)})

    def _on_status(self, m):
        with self.lock:
            if self.rec is not None and (not self.rec['status'] or self.rec['status'][-1]['s'] != m.data):
                self.rec['status'].append({'t': time.time(), 's': m.data})

    def _on_path(self, tp, m):
        with self.lock:
            if self.rec is None:
                return
            pts = []
            for ps in m.poses:
                q = ps.pose.orientation
                pts.append((round(ps.pose.position.x, 3), round(ps.pose.position.y, 3),
                            round(math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))), 1)))
            last = self.rec['paths'][-1] if self.rec['paths'] else None
            if last and last['topic'] == tp and last['pts'] == pts:     # 같은 경로 반복 발행은 한 번만
                return
            self.rec['paths'].append({'t': time.time(), 'topic': tp, 'frame': m.header.frame_id, 'pts': pts})

    def _on_sel(self, tp, m):
        with self.lock:
            if self.rec is not None:
                last = [x for x in self.rec.setdefault('sel', []) if x['topic'] == tp]
                if not last or last[-1]['v'] != m.data or time.time() - last[-1]['t'] > 0.5:
                    self.rec['sel'].append({'t': time.time(), 'topic': tp, 'v': m.data})

    def _on_cmd(self, m):
        with self.lock:
            if self.rec is not None:
                self.rec['cmd'].append((round(time.time(), 3), round(m.linear.x, 3), round(m.angular.z, 3)))

    def _on_cm(self, which, m):
        self.cm[which] = (time.time(), m)

    # ---------------- 도구 ----------------
    def spin_for(self, sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def tf_pose(self, parent, child='base_link'):
        try:
            t = self.tfb.lookup_transform(parent, child, rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def teleport(self, x, y, yaw):
        """[10-03] staging 복귀는 순간이동 (gz set_pose → AMCL initialpose → costmap clear). 현장 기본 BT 로 되돌아가게 하면
        GridBased(DUBIN, 전진만)가 제자리 회전 대신 고리를 돌다 벽에 모서리를 박는다 (S1 09:27, 이후 전부 무효)."""
        ok = gz_set_pose(x, y, yaw)
        self.spin_for(0.5)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = yaw_q(yaw)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.0004
        cov[35] = 0.0003
        m.pose.covariance = cov
        for _ in range(3):
            self.init_pub.publish(m)
            self.spin_for(0.3)
        self.spin_for(1.5)
        self.clear_costmaps()
        self.spin_for(2.0)
        return ok

    def clear_costmaps(self):
        for c in (self.clear_l, self.clear_g):
            if c.wait_for_service(timeout_sec=2.0):
                f = c.call_async(ClearEntireCostmap.Request())
                t_end = time.time() + 3
                while not f.done() and time.time() < t_end:
                    rclpy.spin_once(self, timeout_sec=0.05)

    def footprint_costs(self, which, frame):
        """costmap 의 footprint 외곽선(0.01 m 간격 표본) 최대 비용·254 칸 수, 중심 비용, 내부 최대."""
        if which not in self.cm:
            return None
        _, m = self.cm[which]
        pose = self.tf_pose(m.header.frame_id or frame)
        if pose is None:
            return None
        res, ox, oy = m.metadata.resolution, m.metadata.origin.position.x, m.metadata.origin.position.y
        nx, ny = m.metadata.size_x, m.metadata.size_y

        def cost(px, py):
            wx, wy = to_world(px, py, *pose)
            i, j = int((wx - ox) / res), int((wy - oy) / res)
            if 0 <= i < nx and 0 <= j < ny:
                return m.data[j * nx + i]
            return None
        corners = [(FP_FRONT, FP_HALF), (FP_FRONT, -FP_HALF), (FP_BACK, -FP_HALF), (FP_BACK, FP_HALF)]
        outline = []
        for (x0, y0), (x1, y1) in zip(corners, corners[1:] + corners[:1]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.01))
            for k in range(n):
                c = cost(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n)
                if c is not None:
                    outline.append(c)
        inner = [cost(x / 100.0, y / 100.0) for x in range(-30, 31, 3) for y in range(-30, 31, 3)]
        inner = [c for c in inner if c is not None]
        return {'outline_max': max(outline) if outline else None, 'outline_254': sum(1 for c in outline if c == 254),
                'outline_253': sum(1 for c in outline if c == 253), 'center': cost(0.0, 0.0),
                'inner_max': max(inner) if inner else None, 'frame': m.header.frame_id}

    def navigate(self, poses, bt, cap):
        """NavigateThroughPoses 발송 → 결과 dict. bt='' 이면 현장 기본 BT."""
        if not self.nav.wait_for_server(timeout_sec=10.0):
            return {'status': 'no_server'}
        goal = NavigateThroughPoses.Goal()
        for x, y, yaw in poses:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = yaw_q(yaw)
            goal.poses.append(p)
        goal.behavior_tree = bt
        fut = self.nav.send_goal_async(goal)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 10:
            rclpy.spin_once(self, timeout_sec=0.05)
        gh = fut.result() if fut.done() else None
        if gh is None or not gh.accepted:
            return {'status': 'rejected'}
        self.active_gh = gh
        rf = gh.get_result_async()
        while not rf.done() and time.time() - t0 < cap:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not rf.done():
            cf = gh.cancel_goal_async()
            t1 = time.time()
            while not cf.done() and time.time() - t1 < 5:
                rclpy.spin_once(self, timeout_sec=0.05)
            self.spin_for(1.0)
            self.active_gh = None
            return {'status': 'cap_cancel', 'sec': round(time.time() - t0, 2)}
        self.active_gh = None
        r = rf.result()
        return {'status': {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(r.status, str(r.status)),
                'error_code': int(r.result.error_code), 'error_msg': r.result.error_msg, 'sec': round(time.time() - t0, 2)}


def classify(rec):
    """controller 시도별 결과와 판 전체 라벨."""
    att, cur = [], None
    plan_fail = []
    for e in rec['rosout']:
        m, n = e['msg'], e['name']
        if 'planner_server' in n and 'failed to plan' in m:
            g = re.search(r'(\w+) plugin failed to plan.*?: "(.*)"', m)
            plan_fail.append({'t': e['t'], 'planner': g.group(1) if g else '?', 'why': g.group(2) if g else m[:80]})
        if 'controller_server' not in n:
            continue
        if m.startswith('Received a goal'):
            cur = {'t0': e['t'], 'opt_fail': 0, 'first_opt_fail': None, 'end': None}
            att.append(cur)
        elif cur is None:
            continue
        elif 'Optimizer fail' in m:
            cur['opt_fail'] += 1
            if cur['first_opt_fail'] is None:
                cur['first_opt_fail'] = round(e['t'] - cur['t0'], 2)
        elif cur['end'] is None and ('patience exceeded' in m or 'Failed to make progress' in m
                                     or 'Reached the goal' in m or 'Cancellation was successful' in m
                                     or (e['lvl'] >= 40 and m)):
            cur['end'] = ('104' if 'patience' in m else '105' if 'progress' in m else 'OK' if 'Reached' in m
                          else 'CANCEL' if 'Cancellation' in m else 'ERR:' + m[:60])
            cur['t1'] = e['t']
    for a in att:
        a['sec'] = round(a.get('t1', a['t0']) - a['t0'], 2) if a.get('t1') else None
        a['moved'] = moved(rec['poses'], a['t0'], a.get('t1') or a['t0'] + 30)
        t1 = a.get('t1') or a['t0'] + 30
        cm = [c for c in rec.get('cmd', []) if a['t0'] <= c[0] <= t1]
        if cm:
            a['cmd_n'] = len(cm)
            a['cmd_nonzero'] = round(sum(1 for c in cm if abs(c[1]) > 0.01 or abs(c[2]) > 0.02) / len(cm), 2)
            a['cmd_vx_mean_abs'] = round(sum(abs(c[1]) for c in cm) / len(cm), 3)
            a['cmd_wz_mean_abs'] = round(sum(abs(c[2]) for c in cm) / len(cm), 3)
            a['cmd_vx_neg_ratio'] = round(sum(1 for c in cm if c[1] < -0.01) / len(cm), 2)
        sp = [p for p in rec.get('paths', []) if p['topic'] == '/plan_truncated_short' and p['t'] <= a['t0'] + 0.5]
        if sp and sp[-1]['pts']:
            a['short'] = path_geom(sp[-1]['pts'])
    labels = []
    for a in att:
        e = a['end'] or 'OPEN'
        if e == '104' and a['first_opt_fail'] is not None and a['first_opt_fail'] < 0.6 and a['moved'] < 0.01:
            e = '104_FIRST'
        elif e == 'CANCEL' and a['sec'] and a['sec'] > 29:
            e = 'TIMEOUT30'
        elif e == 'OK' and a['moved'] < 0.05:
            e = 'OK_STILL'          # 짧은 경로 끝이 출발점 근처(cusp)라 곧바로 '도달' — 회복이 안 움직이고 성공 처리
        labels.append(e)
    return {'attempts': att, 'plan_fail': plan_fail, 'labels': labels}


def path_geom(pts):
    """짧은 경로 모양: 길이, 시작→끝 직선거리, 끝 yaw 변화, 방향 전환(cusp) 수, 후진 구간 비율."""
    L, cusp, rev, prev_dir = 0.0, 0, 0.0, None
    for (x0, y0, t0), (x1, y1, _) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        L += seg
        if seg < 1e-4:
            continue
        fwd = math.cos(math.atan2(y1 - y0, x1 - x0) - math.radians(t0)) >= 0
        if not fwd:
            rev += seg
        if prev_dir is not None and fwd != prev_dir:
            cusp += 1
        prev_dir = fwd
    return {'n': len(pts), 'len': round(L, 3), 'chord': round(math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1]), 3),
            'dyaw': round(abs(math.remainder(math.radians(pts[-1][2] - pts[0][2]), 2 * math.pi)) * 180 / math.pi, 1),
            'cusps': cusp, 'rev_ratio': round(rev / L, 2) if L > 0 else 0.0}


def goal_dist_end(poses, goals):
    """[10-04] 끝 자세(참값)에서 마지막 goal 까지 거리 (map≈gz, grid34 오프셋 0)."""
    if not poses or not goals:
        return None
    e = poses[-1]
    return round(math.hypot(e[1] - goals[-1][0], e[2] - goals[-1][1]), 3)


def moved(poses, t0, t1):
    pts = [p for p in poses if t0 <= p[0] <= t1]
    if len(pts) < 2:
        return 0.0
    return round(max(math.hypot(p[1] - pts[0][1], p[2] - pts[0][2]) for p in pts), 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cases', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--staging', nargs=3, type=float, default=(-10.5, 0.0, 180.0))
    ap.add_argument('--cap', type=float, default=120.0, help='판 하나 최대 s (A·B 각 계획 + Follow 30 s + 여유)')
    ap.add_argument('--settle', type=float, default=4.0, help='상자 놓은 뒤 costmap 반영 대기 s')
    ap.add_argument('--cpu-max', type=float, default=55.0)
    ap.add_argument('--only', default='', help='쉼표로 case id')
    ap.add_argument('--set', action='append', default=[], metavar='NODE_PARAM=VAL',
                    help='[10-03] 판 묶음 시작 전 ros2 param set (예: RecoveryFollowPath1.GoalAngleCritic.enabled=false, 노드 기본 /controller_server, '
                         '/planner_server:RecoveryGridBased1.cost_penalty=2.0 처럼 노드 지정 가능). 끝나면 원래 값으로 되돌린다')
    ap.add_argument('--variant', default='', help='summary 에 남길 변형 이름')
    ap.add_argument('--ab', default='', help='[10-05 S8 E0] OLD/NEW 값 yaml — 판 단위 교대')
    ap.add_argument('--repeat', type=int, default=0, help='[10-05] case repeat 덮어쓰기 (pilot dry run)')
    ap.add_argument('--pose-period', type=float, default=0.02, help='[10-05 S8 E1] 참값 자세 표본 주기 s')
    a = ap.parse_args()
    cases = yaml.safe_load(open(a.cases))
    if a.only:
        keep = set(a.only.split(','))
        cases = [c for c in cases if c['id'] in keep]
    os.makedirs(a.out, exist_ok=True)
    restore = apply_params(a.set)
    json.dump({'variant': a.variant, 'set': a.set, 'restore': restore}, open(os.path.join(a.out, f'params_{a.variant or "base"}.json'), 'w'), indent=1)
    threading.Thread(target=pose_logger.reader, args=(MODEL,), daemon=True).start()
    rclpy.init()
    rig = Rig()
    rig.spin_for(2.0)
    import signal

    ab = yaml.safe_load(open(a.ab)) if a.ab else None
    if ab:                                            # 시작 값이 NEW(amhs 기대값)가 아니면 중단 — 이어지는 5대 판이 NEW 를 쓴다
        cur = rig.get_params(ab['node'], list(ab['params']))
        bad = [n for n in ab['params'] if cur is None or cur.get(n) is None
               or abs(float(cur[n]) - float(ab['params'][n]['new'])) > 1e-9]
        json.dump({'start_values': cur, 'ab': ab}, open(os.path.join(a.out, 'ab_start.json'), 'w'), indent=1)
        if bad:
            print(f'[ab] 시작 값이 NEW 와 다름 → 중단: {bad} {cur}', flush=True)
            sys.exit(2)

    def _restore_new():
        if ab:
            ok = rig.apply_arm(ab, 'new')
            print(f'[ab] NEW 복원 {"OK" if ok else "실패!"}', flush=True)

    def _stop(*_):
        if rig.active_gh is not None:                 # 실행 중 goal 은 취소하고 끝낸다 (안 하면 로봇이 계속 간다)
            rig.active_gh.cancel_goal_async()
            rig.spin_for(1.0)
        _restore_new()
        apply_params(restore)
        os._exit(1)
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    summary = open(os.path.join(a.out, 'summary.jsonl'), 'a', buffering=1)
    for c in cases:
        for k in range(a.repeat or int(c.get('repeat', 1))):
            if not ab:
                run_case(rig, a, c, k, summary)
                continue
            for arm in (('old', 'new') if k % 2 == 0 else ('new', 'old')):
                echo = rig.apply_arm(ab, arm)
                if echo is None:
                    print(f"[{c['id']}_{arm.upper()}_r{k + 1}] INVALID_PARAM → 중단", flush=True)
                    summary.write(json.dumps({'id': f"{c['id']}_{arm.upper()}_r{k + 1}", 'labels': ['INVALID_PARAM']}) + '\n')
                    _restore_new()
                    sys.exit(3)
                run_case(rig, a, c, k, summary, arm=arm, echo=echo)
    _restore_new()
    apply_params(restore)
    rig.destroy_node()
    rclpy.shutdown()


def run_case(rig, a, c, k, summary, arm=None, echo=None):
    sid = f"{c['id']}_{arm.upper()}_r{k + 1}" if arm else f"{c['id']}_r{k + 1}"
    d = os.path.join(a.out, sid)
    os.makedirs(d, exist_ok=True)
    st = c.get('staging') or a.staging
    sx, sy, syaw = float(st[0]), float(st[1]), math.radians(float(st[2]))
    # 1. CPU · staging 복귀
    while True:
        cp = cpu_pct()
        if cp < a.cpu_max:
            break
        print(f'[{sid}] CPU {cp:.0f}% ≥ {a.cpu_max} → 대기', flush=True)
        time.sleep(20)
    for attempt in range(3):
        p = true_pose()
        if p is not None and math.hypot(p[0] - sx, p[1] - sy) <= 0.02 and abs(math.remainder(p[2] - syaw, 2 * math.pi)) <= math.radians(1.5) \
                and attempt > 0:
            break
        rig.teleport(sx, sy, syaw)
    p = true_pose()
    amcl = rig.tf_pose('map')
    bad = (p is None or amcl is None or math.hypot(p[0] - sx, p[1] - sy) > 0.03
           or abs(math.remainder(p[2] - syaw, 2 * math.pi)) > math.radians(2)
           or math.hypot(amcl[0] - p[0], amcl[1] - p[1]) > 0.05 or abs(math.remainder(amcl[2] - p[2], 2 * math.pi)) > math.radians(3))
    if bad:
        line = {'id': sid, 'labels': ['INVALID_STAGING'], 'true': p, 'amcl': amcl}
        summary.write(json.dumps(line, ensure_ascii=False) + '\n')
        print(f'[{sid}] staging 실패 → INVALID {line}', flush=True)
        return
    # 2. 장애물
    names = []
    obs_log = []
    for i, o in enumerate(c.get('obstacles', [])):
        cx, cy = obstacle_center(o)
        wx, wy = to_world(cx, cy, *p)
        name = f'rig_{uuid.uuid4().hex[:6]}_{i}'
        for _ in range(3):                         # [10-05 S8 pilot] K5 에서 create 가 한 번 실패 (data false) → 다시 시도
            ok = gz_create(name, wx, wy, p[2] + math.radians(float(o.get('yaw', 0.0))), float(o.get('sx', 0.3)), float(o.get('sy', 0.3)))
            if ok:
                break
            gz_remove(name)
            name = f'rig_{uuid.uuid4().hex[:6]}_{i}'
            time.sleep(0.5)
        names.append(name)
        obs_log.append({**o, 'center_robot': [round(cx, 3), round(cy, 3)], 'center_world': [round(wx, 3), round(wy, 3)],
                        'yaw_world_deg': round(math.degrees(p[2]) + float(o.get('yaw', 0.0)), 2), 'ok': ok})
    if not all(o['ok'] for o in obs_log):
        for n in names:
            gz_remove(n)
        line = {'id': sid, 'labels': ['INVALID_OBS'], 'obstacles': obs_log}
        summary.write(json.dumps(line, ensure_ascii=False) + '\n')
        print(f'[{sid}] 장애물 생성 실패 → INVALID {line}', flush=True)
        return
    rig.spin_for(a.settle)
    p1 = true_pose()
    pushed = math.hypot(p1[0] - p[0], p1[1] - p[1]) if p1 else None
    amcl = rig.tf_pose('map')
    fp_local = rig.footprint_costs('local', 'odom')
    fp_global = rig.footprint_costs('global', 'map')
    # 3. goal (로봇 좌표계 → map, AMCL 기준)
    goals = []
    if c.get('goals_map'):                         # 지도 좌표 그대로 (x, y, yaw 도)
        goals = [(float(gx), float(gy), math.radians(float(gyaw))) for gx, gy, gyaw in c['goals_map']]
    for gx, gy, gyaw in c.get('goals', []):
        wx, wy = to_world(gx, gy, *amcl)
        goals.append((wx, wy, amcl[2] + math.radians(gyaw)))
    if c.get('bt') == 'FIELD':                                  # [10-04] 현장 BT 전체 (본 주행 실패 → IntelligentRecovery 를 BT 가 스스로)
        bt = ''
    else:
        bt_src = os.path.join(HERE, 'bt', f"maneuver_rig_{c.get('bt', 'AB')}.xml")
        bt = os.path.join(d, f'rig_{uuid.uuid4().hex[:8]}.xml')     # bt_navigator 는 같은 파일명이면 다시 안 읽는다
        shutil.copy(bt_src, bt)
    rec = {'rosout': [], 'bt_error_code': [], 'status': [], 'poses': [], 'paths': [], 'cmd': [], 'amcl': []}
    stop = threading.Event()
    nchg = [0, None]                                  # [10-05 S8 E1] 값이 실제로 바뀐 표본 수 (= gz 갱신률)

    def pose_loop():
        i = 0
        while not stop.is_set():
            q = true_pose()
            if q:
                rec['poses'].append((time.time(), round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)))
                if q != nchg[1]:
                    nchg[0] += 1
                    nchg[1] = q
            if i % 5 == 0:
                am = rig.tf_pose('map')
                if am:
                    rec['amcl'].append((time.time(), round(am[0], 4), round(am[1], 4), round(math.degrees(am[2]), 2)))
            i += 1
            time.sleep(a.pose_period)
    appear_log, appear_names = [], []

    def appear_loop():                                # [10-05 S8 E3] 기동 중 출현
        t_goal = None
        while not stop.is_set() and t_goal is None:
            with rig.lock:
                for e in rec['rosout']:
                    if 'controller_server' in e['name'] and e['msg'].startswith('Received a goal'):
                        t_goal = e['t']
                        break
            time.sleep(0.02)
        if t_goal is None:
            return
        for j, o in enumerate(sorted(c.get('appear', []), key=lambda x: float(x['after_goal_s']))):
            while not stop.is_set() and time.time() < t_goal + float(o['after_goal_s']):
                time.sleep(0.01)
            if stop.is_set():
                return
            q = true_pose()
            cx, cy = obstacle_center(o)
            wx, wy = to_world(cx, cy, *q)
            name = f'rig_ap_{uuid.uuid4().hex[:6]}_{j}'
            t_req = time.time()
            ok = gz_create(name, wx, wy, q[2] + math.radians(float(o.get('yaw', 0.0))), float(o.get('sx', 0.3)), float(o.get('sy', 0.3)))
            appear_names.append(name)
            appear_log.append({**o, 't_goal': t_goal, 't_req': t_req, 't_spawn': time.time(), 'pose_at_req': [round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)],
                               'center_robot': [round(cx, 3), round(cy, 3)], 'center_world': [round(wx, 3), round(wy, 3)],
                               'yaw_world_deg': round(math.degrees(q[2]) + float(o.get('yaw', 0.0)), 2), 'ok': ok})
    with rig.lock:
        rig.rec = rec
    th = threading.Thread(target=pose_loop, daemon=True)
    th.start()
    if c.get('appear'):
        threading.Thread(target=appear_loop, daemon=True).start()
    t_start = time.time()
    res = rig.navigate(goals, bt, float(c.get('cap', a.cap)))
    rig.spin_for(1.0)
    stop.set()
    with rig.lock:
        rig.rec = None
    # 4. 정리
    for n in names + appear_names:
        gz_remove(n)
    cl = classify(rec)
    out = {'id': sid, 'case': c, 'time': datetime.datetime.now().strftime('%F %T'), 'staging': st,
           'true_start': [round(v, 4) for v in p[:2]] + [round(math.degrees(p[2]), 2)],
           'amcl_start': [round(v, 4) for v in amcl[:2]] + [round(math.degrees(amcl[2]), 2)],
           'pushed': round(pushed, 4) if pushed is not None else None, 'obstacles': obs_log,
           'goals_map': [[round(x, 3), round(y, 3), round(math.degrees(t), 1)] for x, y, t in goals],
           'fp_local': fp_local, 'fp_global': fp_global, 'result': res, 'labels': cl['labels'],
           'plan_fail': cl['plan_fail'], 'attempts': cl['attempts'],
           'moved_total': moved(rec['poses'], t_start, time.time()),
           'goal_dist_end': goal_dist_end(rec['poses'], goals),
           'recovery_entries': sum(1 for s2 in rec['status'] if s2['s'] == 'RECOVERY_RUNNING'),
           'bt_error_code': [e['code'] for e in rec['bt_error_code']], 'status': [s['s'] for s in rec['status']],
           'arm': arm, 'params_echo': echo, 'appear_log': appear_log, 'pose_changes': nchg[0], 'pose_samples': len(rec['poses']),
           'pose_rate_hz': round(nchg[0] / max(1e-3, rec['poses'][-1][0] - rec['poses'][0][0]), 1) if len(rec['poses']) > 1 else None}
    json.dump(out, open(os.path.join(d, 'shot.json'), 'w'), ensure_ascii=False, indent=1)
    json.dump(rec, open(os.path.join(d, 'raw.json'), 'w'), ensure_ascii=False)
    line = {k2: out[k2] for k2 in ('id', 'labels', 'moved_total', 'pushed', 'bt_error_code', 'goal_dist_end', 'recovery_entries')}
    line['variant'] = arm or a.variant
    line['pose_rate_hz'] = out['pose_rate_hz']
    line.update(result=res.get('status'), err=res.get('error_code'), fp_local=fp_local,
                plan_fail=[f"{x['planner']}:{x['why']}" for x in cl['plan_fail']],
                att=[{k3: x.get(k3) for k3 in ('end', 'sec', 'moved', 'opt_fail', 'first_opt_fail', 'cmd_nonzero',
                                                'cmd_vx_mean_abs', 'cmd_wz_mean_abs', 'short')} for x in cl['attempts']])
    summary.write(json.dumps(line, ensure_ascii=False) + '\n')
    print(f'[{sid}] {json.dumps(line, ensure_ascii=False)}', flush=True)
    rig.spin_for(2.0)


if __name__ == '__main__':
    main()
