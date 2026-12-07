#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[11-02 F2] N cm 근접 시험 rig — 로봇 1대, SIM_SAFETY_PLC=emu.

질문: 옆 벽이 몸체에서 N cm (0.5/1/2/3/4) 떨어져 있을 때, 정상 영역과 Narrow 영역에서
  ① 정지 상태로 PLC 가 protective 를 끊는가 (→ 3 s 뒤 Driving STO)
  ② 벽을 따라 직진하면 PLC 가 끊는가 (cmd_vel 직접 — Nav2 를 거치지 않아 PLC 만 본다)
  ③ Nav2 goal (현장 BT) 로 벽을 따라 갈 수 있는가 — BT pause, nav_safety_manager 축소/복원, planner·controller 까지 전부

판(shot) 하나 = case 한 줄:
  1. CPU 확인 → staging 순간이동 (maneuver_rig.teleport, 참값·AMCL 확인)
  2. set_area (normal → 1, narrow → 0) → status 의 case 가 기대값 (정지 2 / 15) 인지 확인, 아니면 INVALID_AREA
  3. 벽 (길이 sx, 두께 sy) 을 참값 기준 옆 gap 에 놓는다 (gap = 몸체 면 ±0.315 → 벽 면)
  4. 정지 관찰 static_s 초: PLC 상태 전이 + 스캔으로 잰 "protective 필드 경계까지 여유" (빔별 range − 필드 거리 최소값)
  5. mode drive: /cmd_vel 를 v 로 drive_s 초 → 0. mode nav: NavigateThroughPoses (현장 BT, goal 로봇 앞 goal_x m)
  6. 벽 제거 → set_area(1)

case 형식 (yaml 목록):
  - {id: L010_N_drive, side: L, gap: 0.010, area: narrow, mode: drive}    # mode: static | drive | nav
공통 기본값은 --wall-len --static-s --drive-v --drive-s --goal-x --cap.

    source install/setup.bash; ROS_DOMAIN_ID=43 python3 proximity_rig.py --cases cases_1102.yaml --out $SIM_RUNS/prox_1102/ideal
    python3 proximity_rig.py --summarize $SIM_RUNS/prox_1102/ideal
"""
import argparse
import datetime
import json
import math
import os
import sys
import threading
import time
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_SCRIPTS = os.path.normpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'mppi_recovery'))
sys.path.insert(0, SIM_SCRIPTS)

BODY_HALF = 0.315                                   # 현장 몸체 63 × 63 cm (sim 충돌 상자도 0.63)
FIELD_CFG = os.path.normpath(os.path.join(SIM_SCRIPTS, '..', 'config', 'safety_plc', 'nanoscan3_fields_1102.json'))


def case_of(m):
    """status 의 range 비트 → case (range1..8 = B1,B2,C1,C2,D1,D2,E1,E2, 쌍 2 가 값)."""
    return 1 + 8 * int(m.range2) + 4 * int(m.range4) + 2 * int(m.range6) + int(m.range8)


def body_gap(pose, st, side, gap):
    """staging 좌표계에서 몸체 네 모서리 중 벽 쪽으로 가장 나간 점 → 벽 면까지 간격 (m). 음수 = 겹침."""
    x, y, yaw = pose
    sx, sy, syaw = st
    c, s = math.cos(-syaw), math.sin(-syaw)
    dx, dy = x - sx, y - sy
    lx, ly = c * dx - s * dy, s * dx + c * dy
    dyaw = yaw - syaw
    ys = []
    for px, py in ((BODY_HALF, BODY_HALF), (BODY_HALF, -BODY_HALF), (-BODY_HALF, -BODY_HALF), (-BODY_HALF, BODY_HALF)):
        ys.append(ly + math.sin(dyaw) * px + math.cos(dyaw) * py)
    face = BODY_HALF + gap
    return face - max(ys) if side == 'L' else min(ys) + face


def rect(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * px - s * py, cy + s * px + c * py)
            for px, py in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (-sx / 2, -sy / 2), (sx / 2, -sy / 2))]


def _seg_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def _inside(p, poly):
    """볼록 다각형 안 (경계 포함)."""
    sgn = 0
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cr) < 1e-12:
            continue
        if sgn == 0:
            sgn = 1 if cr > 0 else -1
        elif (cr > 0) != (sgn > 0):
            return False
    return True


def poly_gap(A, B):
    """두 볼록 다각형 사이 최소 거리 (m). 겹치면 0."""
    if any(_inside(p, B) for p in A) or any(_inside(p, A) for p in B):
        return 0.0
    d = min(_seg_dist(p, B[i], B[(i + 1) % len(B)]) for p in A for i in range(len(B)))
    return min(d, min(_seg_dist(p, A[i], A[(i + 1) % len(A)]) for p in B for i in range(len(A))))


def box_gap(pose, wall):
    """몸체 (0.63 정사각, 참값 자세) ↔ 벽 상자 최소 거리 (m). 벽 끝·모서리까지 반영."""
    body = rect(pose[0], pose[1], pose[2], 2 * BODY_HALF, 2 * BODY_HALF)
    cx, cy = wall['center_world']
    return poly_gap(body, rect(cx, cy, math.radians(wall['yaw_deg']), wall['sx'], wall['sy']))


def summarize(out_dir):
    rows = [json.loads(x) for x in open(os.path.join(out_dir, 'summary.jsonl')) if x.strip()]
    hdr = ('id', 'case0', 'static: protF/R STO', 'margin F/R cm', 'run', 'moved', 'min_gap cm', 'STO off s', 'notes')
    print(' | '.join(hdr))
    print('|'.join(['---'] * len(hdr)))
    for r in rows:
        if 'static' not in r:
            print(f"{r['id']} | {','.join(r.get('labels', []))}")
            continue
        s = r['static']
        mg = s.get('margin_cm') or {}
        run = r.get('run') or {}
        notes = []
        if run.get('result'):
            notes.append(f"nav {run['result']} {run.get('sec', '')}s")
        if run.get('paused'):
            notes.append(f"PAUSED×{run['paused']}")
        if run.get('set_area'):
            notes.append('set_area ' + ''.join(str(x) for x in run['set_area']))
        if run.get('terminal'):
            notes.append('end ' + run['terminal'])
        if run.get('loc_bias_at_min_cm') is not None:
            notes.append(f"bias {run['loc_bias_at_min_cm']}")
        if run.get('err'):
            notes.append('err ' + ','.join(str(x) for x in sorted(set(run['err']))))
        if run.get('cases'):
            notes.append('case ' + '→'.join(str(x) for x in run['cases'][:8]))
        print(' | '.join(str(x) for x in (
            r['id'], r.get('case0'),
            f"{'끊김' if not s['prot_front_end'] else 'OK'}/{'끊김' if not s['prot_rear_end'] else 'OK'} {'ON' if s['sto_end'] else 'OFF'}",
            f"{mg.get('front', '-')}/{mg.get('rear', '-')}",
            r.get('mode'), run.get('moved', '-'), run.get('min_box_gap_cm', run.get('min_gap_cm', '-')), run.get('sto_off_s', '-'), '; '.join(notes))))


def prox_rig_class():
    """[11-03 corner] ProxRig 클래스를 돌려준다 (corner_rig.py 가 상속). 예전에는 main() 안에 정의돼 있었다 — 내용은 그대로."""
    import numpy as np
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.qos import qos_profile_sensor_data
    from safety_plc_interfaces.srv import SetArea
    from safety_plc_monitoring_msgs.msg import SafetyPlcMonitoring
    from sensor_msgs.msg import LaserScan
    import maneuver_rig as mr
    import safety_plc_emu_core as C

    mr.LOGGERS = mr.LOGGERS + tuple(x for x in ('safety_plc_emu', 'nav_safety_manager', 'navigation_manager', 'nav_stuck')
                                    if x not in mr.LOGGERS)      # 두 번 불려도 한 번만 더한다
    fields, _src = C.load_fields(FIELD_CFG)

    class ProxRig(mr.Rig):
        def __init__(self):
            super().__init__()
            self.plc = None
            self.scan = {}
            self.create_subscription(SafetyPlcMonitoring, '/ros2_safety_plc_status_data', self._on_plc, 20)
            self.create_subscription(LaserScan, '/f_scan', lambda m: self._on_scan('front', m), qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/b_scan', lambda m: self._on_scan('rear', m), qos_profile_sensor_data)
            self.create_subscription(Twist, '/cmd_vel_plc', self._on_plc_cmd, 50)
            self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
            self.area_cli = self.create_client(SetArea, '/set_area')
            # [SAFE2 R2] /amcl_pose (header stamp 포함) — TF 최신값 대신
            q_am = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl_pose, q_am)
            self.snap_n = {}

        def _on_amcl_pose(self, m):
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            with self.lock:
                if self.rec is not None:
                    self.rec.setdefault('amcl_pose', []).append(
                        (time.time(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, round(m.pose.pose.position.x, 4),
                         round(m.pose.pose.position.y, 4), round(math.degrees(yaw), 2),
                         round(m.pose.covariance[0], 6), round(m.pose.covariance[7], 6)))

        def _on_log(self, m):
            super()._on_log(m)
            # [SAFE2 R4] planner 실패 · fleet 정적 정지 때 costmap 조각 (종류별 처음 3 번)
            kind = None
            if 'planner_server' in m.name and 'failed to plan' in m.msg:
                kind = 'plan_fail'
            elif 'fleet_decision' in m.name and 'Halted due to static obstacle' in m.msg:
                kind = 'fleet_halt'
            if kind is None or self.rec is None or self.snap_n.get(kind, 0) >= 3:
                return
            self.snap_n[kind] = self.snap_n.get(kind, 0) + 1
            for which, frame in (('global', 'map'), ('local', 'odom')):
                sn = self.crop(which, frame, 0.9)
                if sn:
                    sn.update(kind=kind, msg=m.msg[:160])
                    with self.lock:
                        if self.rec is not None:
                            self.rec.setdefault('cm_snap', []).append(sn)

        def crop(self, which, frame, half):
            if which not in self.cm:
                return None
            _, m = self.cm[which]
            pose = self.tf_pose(m.header.frame_id or frame)
            if pose is None:
                return None
            res, ox, oy = m.metadata.resolution, m.metadata.origin.position.x, m.metadata.origin.position.y
            nx, ny = m.metadata.size_x, m.metadata.size_y
            i0, j0 = int((pose[0] - half - ox) / res), int((pose[1] - half - oy) / res)
            n = int(2 * half / res)
            i0, j0 = max(0, min(nx - n, i0)), max(0, min(ny - n, j0))
            rows = [list(m.data[(j0 + j) * nx + i0:(j0 + j) * nx + i0 + n]) for j in range(n)]
            return {'t': time.time(), 'which': which, 'frame': m.header.frame_id, 'res': res,
                    'origin': [round(ox + i0 * res, 4), round(oy + j0 * res, 4)], 'n': n,
                    'pose': [round(pose[0], 4), round(pose[1], 4), round(math.degrees(pose[2]), 2)], 'rows': rows}

        def _on_plc(self, m):
            self.plc = m
            key = (bool(m.protective_front), bool(m.protective_rear), bool(m.warning_front), bool(m.warning_rear),
                   bool(m.sto), case_of(m))
            with self.lock:
                if self.rec is not None:
                    tr = self.rec.setdefault('plc', [])
                    if not tr or tuple(tr[-1][1:]) != key:
                        tr.append([time.time(), *key])

        def _on_scan(self, k, m):
            self.scan[k] = m

        def _on_plc_cmd(self, m):
            with self.lock:
                if self.rec is not None:
                    self.rec.setdefault('cmd_plc', []).append((round(time.time(), 3), round(m.linear.x, 3), round(m.angular.z, 3)))

        def set_area(self, code):
            if not self.area_cli.wait_for_service(timeout_sec=5.0):
                return None
            req = SetArea.Request()
            req.input = int(code)
            f = self.area_cli.call_async(req)
            t_end = time.time() + 5
            while not f.done() and time.time() < t_end:
                rclpy.spin_once(self, timeout_sec=0.05)
            return f.result() if f.done() else None

        def margins(self):
            """지금 case 의 protective 필드 경계까지 여유 (cm, 음수 = 필드 안). 스캐너별 최소값과 그 빔 각도."""
            if self.plc is None:
                return None, None
            cs = case_of(self.plc)
            out, ang_out = {}, {}
            for k, sc in fields.items():
                m = self.scan.get(k)
                pf, _wf = sc.fields_for_case(cs)
                if m is None or pf is None:
                    continue
                n = len(m.ranges)
                ang = m.angle_min + m.angle_increment * np.arange(n)
                rng = np.asarray(m.ranges, float)
                ok = np.isfinite(rng) & (rng >= m.range_min) & (rng <= m.range_max)
                idx = np.rint((ang - sc.a0) / sc.da).astype(int)
                ok &= (idx >= 0) & (idx < sc.n)
                lim = sc.fields[pf][1][np.where(ok, idx, 0)]
                ok &= lim > 0
                if not ok.any():
                    continue
                d = np.where(ok, rng - lim, np.inf)
                i = int(np.argmin(d))
                out[k] = round(float(d[i]) * 100, 2)
                ang_out[k] = round(math.degrees(ang[i]), 1)
            return out, ang_out

    return ProxRig


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cases')
    ap.add_argument('--out')
    ap.add_argument('--summarize', default='')
    ap.add_argument('--staging', nargs=3, type=float, default=(-10.5, 0.0, 180.0))
    ap.add_argument('--wall-len', type=float, default=4.0)
    ap.add_argument('--wall-along', type=float, default=1.4, help='벽 중심의 로봇 앞쪽 위치 (m)')
    ap.add_argument('--wall-thick', type=float, default=0.15)
    ap.add_argument('--static-s', type=float, default=6.0)
    ap.add_argument('--drive-v', type=float, default=0.3)
    ap.add_argument('--drive-s', type=float, default=4.0)
    ap.add_argument('--goal-x', type=float, default=3.0)
    ap.add_argument('--cap', type=float, default=100.0)
    ap.add_argument('--settle', type=float, default=3.0)
    ap.add_argument('--cpu-max', type=float, default=55.0)
    ap.add_argument('--only', default='')
    a = ap.parse_args()
    if a.summarize:
        summarize(a.summarize)
        return

    import rclpy
    from geometry_msgs.msg import Twist
    import yaml
    import maneuver_rig as mr
    import pose_logger
    ProxRig = prox_rig_class()

    cases = yaml.safe_load(open(a.cases))
    if a.only:
        keep = set(a.only.split(','))
        cases = [c for c in cases if c['id'] in keep]
    os.makedirs(a.out, exist_ok=True)
    json.dump({'args': vars(a), 'field_cfg': FIELD_CFG, 'env': {k: os.environ.get(k) for k in (
        'SIM_LIDAR_NOISE', 'SIM_LIDAR_RES', 'SIM_SAFETY_PLC', 'ROS_DOMAIN_ID')}},
        open(os.path.join(a.out, 'rig_args.json'), 'w'), indent=1)
    threading.Thread(target=pose_logger.reader, args=(mr.MODEL,), daemon=True).start()
    rclpy.init()
    rig = ProxRig()
    rig.spin_for(2.0)
    import signal

    def _stop(*_):
        if rig.active_gh is not None:
            rig.active_gh.cancel_goal_async()
            rig.spin_for(1.0)
        rig.cmd_pub.publish(Twist())
        rig.set_area(1)
        os._exit(1)
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    summary = open(os.path.join(a.out, 'summary.jsonl'), 'a', buffering=1)
    for c in cases:
        run_shot(rig, a, c, summary, mr, Twist)
    rig.set_area(1)
    rig.destroy_node()
    rclpy.shutdown()


def shot_metrics(rec, run, st_pose, wall_d, side, gap, mode, t_run, t_obs, t_end):
    """[SAFE2] 판 하나의 지표 (raw rec → run dict 갱신). 저장된 raw.json 으로 다시 계산할 수 있게 순수 함수로 둔다."""
    poses = [x for x in rec['poses'] if x[0] >= t_run]
    # [11-03 corner] side=None → staging 옆선 기준 지표 (min_gap_cm, loc_bias) 생략, wall_d=None → 벽 상자 지표 생략.
    #   corner_rig 는 둘 다 None 으로 부르고 기둥별 간격을 따로 계산한다. 기존 호출 (둘 다 있음) 결과는 그대로.
    if mode != 'static' and poses:
        if side is not None:
            gaps = [body_gap((x[1], x[2], math.radians(x[3])), st_pose, side, gap) for x in poses]
        run['moved'] = round(math.hypot(poses[-1][1] - poses[0][1], poses[-1][2] - poses[0][2]), 3)
        if side is not None:
            run['min_gap_cm'] = round(min(gaps) * 100, 2)
        if wall_d is not None:
            bg = [(box_gap((x[1], x[2], math.radians(x[3])), wall_d), x[0]) for x in poses]
            g, tg = min(bg)
            stt = [x for x in rec['status'] if x['t'] <= tg]
            run['min_box_gap_cm'] = round(g * 100, 2)        # 벽 상자까지 다각형 거리 (벽 끝 반영)
            run['min_box_gap_t'] = round(tg - t_run, 2)
            run['min_box_gap_status'] = stt[-1]['s'] if stt else None   # 그 순간 robot_status (DRIVING / RECOVERY_RUNNING …)
        fin = poses[-1]
        run['end_true'] = [fin[1], fin[2], fin[3]]
    # [SAFE2 R2] 옆 방향 위치 오차 (+ = AMCL 이 실제보다 벽에서 멀다고 봄), /amcl_pose 기준
    ap = [x for x in rec.get('amcl_pose', []) if x[0] >= t_run]
    if ap and rec['poses'] and side is not None:
        import bisect
        pt = [x[0] for x in rec['poses']]
        c0, s0 = math.cos(-st_pose[2]), math.sin(-st_pose[2])

        def lat(x, y):
            dx, dy = x - st_pose[0], y - st_pose[1]
            return s0 * dx + c0 * dy
        sgn = 1.0 if side == 'L' else -1.0
        bias = []
        for x in ap:
            j = min(max(bisect.bisect_left(pt, x[0]), 0), len(pt) - 1)
            q = rec['poses'][j]
            bias.append((x[0], sgn * (lat(q[1], q[2]) - lat(x[2], x[3]))))
        run['loc_bias_max_cm'] = round(max(abs(b) for _, b in bias) * 100, 2)
        if 'min_box_gap_t' in run:
            tm = t_run + run['min_box_gap_t']
            prev = [b for t, b in bias if t <= tm] or [bias[0][1]]
            run['loc_bias_at_min_cm'] = round(prev[-1] * 100, 2)
            run['loc_confounded'] = abs(prev[-1]) > 0.015
    am = [x for x in rec['amcl'] if x[0] >= t_run]
    if am and rec['poses']:
        import bisect
        pt = [x[0] for x in rec['poses']]
        errs = []
        for x in am:
            j = min(max(bisect.bisect_left(pt, x[0]), 0), len(pt) - 1)
            q = rec['poses'][j]
            errs.append(math.hypot(x[1] - q[1], x[2] - q[2]))
        run['amcl_err_cm'] = {'max': round(max(errs) * 100, 2), 'mean': round(sum(errs) / len(errs) * 100, 2)}
    tr = [x for x in rec['plc'] if x[0] >= t_obs]
    sto_off, last_off = 0.0, None
    for x in tr:
        if not x[5] and last_off is None:
            last_off = x[0]
        elif x[5] and last_off is not None:
            sto_off += x[0] - last_off
            last_off = None
    if last_off is not None:
        sto_off += t_end - last_off
    before = [x for x in tr if x[0] < t_run]
    run_tr = before[-1:] + [x for x in tr if x[0] >= t_run]     # 동작 시작 때 상태부터
    run['sto_off_s'] = round(sto_off, 1)
    run['cases'] = [x[6] for i, x in enumerate(run_tr) if i == 0 or x[6] != run_tr[i - 1][6]]
    run['prot_trips'] = sum(1 for i in range(1, len(tr)) if (tr[i - 1][1] and not tr[i][1]) or (tr[i - 1][2] and not tr[i][2]))
    logs = [e for e in rec['rosout'] if e['t'] >= t_run]
    run['paused'] = sum(1 for e in logs if 'bt_navigator' in e['name'] and 'PAUSED]' in e['msg'] and 'UNPAUSED' not in e['msg'])
    run['set_area'] = [int(e['msg'].split('Request: ')[1].strip()) for e in logs
                       if 'nav_safety_manager' in e['name'] and e['msg'].startswith('Sending Service Request: ')
                       and e['msg'].split('Request: ')[1].strip().isdigit()]
    run['err'] = [e['code'] for e in rec['bt_error_code'] if e['t'] >= t_run]
    st_seq = [x['s'] for x in rec['status'] if x['t'] >= t_run]
    run['status'] = [x for i, x in enumerate(st_seq) if i == 0 or x != st_seq[i - 1]]
    run['plan_fail'] = sum(1 for e in logs if 'planner_server' in e['name'] and 'failed to plan' in e['msg'])
    run['fleet_halt'] = sum(1 for e in logs if 'fleet_decision' in e['name'] and 'Halted due to static obstacle' in e['msg'])
    run['goal_occupied'] = sum(1 for e in logs if 'Goal is OCCUPIED' in e['msg'])
    # 첫 원인 순서 (상대 s): error code · PLC 끊김/STO · fleet 정지 · 영역 변경 · 상태 변화
    ev = [(e['t'], f"err {e['code']}") for e in rec['bt_error_code'] if e['t'] >= t_run]
    for i in range(1, len(tr)):
        if tr[i][0] < t_run:
            continue
        if (tr[i - 1][1] and not tr[i][1]) or (tr[i - 1][2] and not tr[i][2]):
            ev.append((tr[i][0], 'PLC protective 끊김'))
        if tr[i - 1][5] and not tr[i][5]:
            ev.append((tr[i][0], 'STO off'))
    ev += [(e['t'], 'fleet static halt') for e in logs if 'fleet_decision' in e['name'] and 'Halted due to static obstacle' in e['msg']]
    ev += [(e['t'], 'set_area ' + e['msg'].split('Request: ')[1].strip()) for e in logs
           if 'nav_safety_manager' in e['name'] and e['msg'].startswith('Sending Service Request: ')
           and e['msg'].split('Request: ')[1].strip().isdigit()]
    ev += [(x['t'], x['s']) for x in rec['status'] if x['t'] >= t_run]
    ev.sort()
    run['timeline'] = [f'{t - t_run:.1f} {s}' for t, s in ev[:30]]

    def status_at(t):
        sts = [x['s'] for x in rec['status'] if x['t'] <= t]
        return sts[-1] if sts else None
    # [SAFE2 R5] recovery 중 최대 yaw 변화, PLC 첫 끊김 순간 간격, 끝난 원인 분류
    rec_yaw = [abs(math.remainder(math.radians(x[3]) - st_pose[2], 2 * math.pi)) for x in poses
               if status_at(x[0]) == 'RECOVERY_RUNNING']
    run['recovery_peak_yaw_deg'] = round(math.degrees(max(rec_yaw)), 2) if rec_yaw else None
    trip = [x[0] for i, x in enumerate(tr) if i and x[0] >= t_run and ((tr[i - 1][1] and not x[1]) or (tr[i - 1][2] and not x[2]))]
    if trip and poses and wall_d is not None:
        q = min(poses, key=lambda x: abs(x[0] - trip[0]))
        run['trip_box_gap_cm'] = round(box_gap((q[1], q[2], math.radians(q[3])), wall_d) * 100, 2)
        run['trip_status'] = status_at(trip[0])
    # 이동 없이 "Reached the goal" 로 끝난 controller 시도 수 (Received a goal → Reached, 그 사이 참값 이동 < 0.03 m)
    zero_reach, t_recv = 0, None
    for e in logs:
        if 'controller_server' not in e['name']:
            continue
        if e['msg'].startswith('Received a goal'):
            t_recv = e['t']
        elif 'Reached the goal' in e['msg'] and t_recv is not None:
            seg = [x for x in poses if t_recv <= x[0] <= e['t']]
            if seg and max(math.hypot(x[1] - seg[0][1], x[2] - seg[0][2]) for x in seg) < 0.03:
                zero_reach += 1
            t_recv = None
    run['zero_motion_reaches'] = zero_reach
    last_plc = tr[-1] if tr else None
    if run.get('plc_mode', 'emu') != 'emu':      # 스텁 PLC 는 STO 를 늘 False 로 낸다 — PLC 분류에 쓰지 않는다
        last_plc = None
    if run.get('result') == 'SUCCEEDED':
        cls = 'OK'
    elif run.get('moved', 0) < 0.02 and gap <= 0.02:
        cls = 'overlap_stay'                      # 09-27: padding 포함 footprint 가 벽에 닿음 → 정지 유지가 의도
    elif last_plc is not None and not last_plc[5] and last_plc[6] == 15:
        cls = 'narrow_plc_deadlock'
    elif last_plc is not None and not last_plc[5]:
        cls = 'plc_sto'
    elif run.get('result') in ('ABORTED', 'cap_cancel') and zero_reach >= 5:
        cls = 'rg1_livelock'
    elif run.get('paused', 0) and status_at(t_end) == 'PAUSED':
        cls = 'pause'
    elif run['err'] and run['err'][-1] in (305, 307, 308):
        cls = 'planner'
    elif run['err'] and run['err'][-1] in (104, 105):
        cls = 'controller'
    else:
        cls = 'other'
    run['terminal'] = cls
    return run


def run_shot(rig, a, c, summary, mr, Twist):
    sid = c['id']
    d = os.path.join(a.out, sid)
    os.makedirs(d, exist_ok=True)
    st = c.get('staging') or a.staging
    sx, sy, syaw = float(st[0]), float(st[1]), math.radians(float(st[2]))
    side, gap, area, mode = c['side'], float(c['gap']), c.get('area', 'normal'), c.get('mode', 'static')

    def bad(line):
        line['id'] = sid
        summary.write(json.dumps(line, ensure_ascii=False) + '\n')
        print(f'[{sid}] INVALID {line}', flush=True)

    while True:
        cp = mr.cpu_pct()
        if cp < a.cpu_max:
            break
        print(f'[{sid}] CPU {cp:.0f}% ≥ {a.cpu_max} → 대기', flush=True)
        time.sleep(20)
    # 1. staging
    rig.cmd_pub.publish(Twist())
    rig.set_area(1)
    for attempt in range(3):
        p = mr.true_pose()
        if p is not None and attempt > 0 and math.hypot(p[0] - sx, p[1] - sy) <= 0.01 \
                and abs(math.remainder(p[2] - syaw, 2 * math.pi)) <= math.radians(1.0):
            break
        rig.teleport(sx, sy, syaw)
    p = mr.true_pose()
    amcl = rig.tf_pose('map')
    if (p is None or amcl is None or math.hypot(p[0] - sx, p[1] - sy) > 0.02
            or abs(math.remainder(p[2] - syaw, 2 * math.pi)) > math.radians(1.5)
            or math.hypot(amcl[0] - p[0], amcl[1] - p[1]) > 0.05):
        return bad({'labels': ['INVALID_STAGING'], 'true': p, 'amcl': amcl})
    # 2. 영역
    r = rig.set_area(0 if area == 'narrow' else 1)
    rig.spin_for(1.0)
    case0 = case_of(rig.plc) if rig.plc is not None else None
    want = (15,) if area == 'narrow' else (1, 2)     # 정상: emu 정지 case 2, 스텁 case 1 (range7/8 없음)
    if r is None or case0 not in want:
        return bad({'labels': ['INVALID_AREA'], 'case0': case0, 'want': want})
    # 3. 벽 (참값 기준)
    p = mr.true_pose()
    o = {'side': side, 'gap': gap, 'along': float(c.get('along', a.wall_along)),
         'sx': float(c.get('wall_len', a.wall_len)), 'sy': a.wall_thick}
    # maneuver_rig.obstacle_center 는 costmap footprint 기준 (앞 0.32) — 옆(L/R) 은 0.315 로 몸체와 같다
    cx, cy = mr.obstacle_center(o)
    wx, wy = mr.to_world(cx, cy, *p)
    name = f'prox_{uuid.uuid4().hex[:6]}'
    ok = False
    for _ in range(3):
        ok = mr.gz_create(name, wx, wy, p[2], o['sx'], o['sy'])
        if ok:
            break
        mr.gz_remove(name)
        name = f'prox_{uuid.uuid4().hex[:6]}'
        time.sleep(0.5)
    if not ok:
        return bad({'labels': ['INVALID_OBS']})
    st_pose = p
    wall_d = {'center_world': [wx, wy], 'yaw_deg': math.degrees(p[2]), 'sx': o['sx'], 'sy': o['sy']}
    rec = {'rosout': [], 'bt_error_code': [], 'status': [], 'poses': [], 'paths': [], 'cmd': [], 'amcl': [], 'plc': [], 'cmd_plc': []}
    stop = threading.Event()

    def pose_loop():
        i = 0
        while not stop.is_set():
            q = mr.true_pose()
            if q:
                rec['poses'].append((time.time(), round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)))
            if i % 5 == 0:                       # [SAFE2] AMCL (map→base_link) — 격자 위상은 AMCL 자세로 정해진다
                am = rig.tf_pose('map')
                if am:
                    rec['amcl'].append((time.time(), round(am[0], 4), round(am[1], 4), round(math.degrees(am[2]), 2)))
            i += 1
            time.sleep(0.02)
    with rig.lock:
        rig.rec = rec
    threading.Thread(target=pose_loop, daemon=True).start()
    t_obs = time.time()
    rig.spin_for(a.settle)
    # 4. 정지 관찰
    rig.spin_for(max(0.0, a.static_s - a.settle))
    mg, mg_ang = rig.margins()
    m = rig.plc
    static = {'prot_front_end': bool(m.protective_front), 'prot_rear_end': bool(m.protective_rear),
              'warn_front_end': bool(m.warning_front), 'warn_rear_end': bool(m.warning_rear),
              'sto_end': bool(m.sto), 'case_end': case_of(m), 'margin_cm': mg, 'margin_angle_deg': mg_ang,
              'gap_true_cm': round(body_gap(mr.true_pose(), st_pose, side, gap) * 100, 2)}
    t_run = time.time()
    run = {}
    # 5. 동작
    if mode == 'drive':
        v = float(c.get('drive_v', a.drive_v))
        t_end = time.time() + float(c.get('drive_s', a.drive_s))
        cmd = Twist()
        cmd.linear.x = v
        while time.time() < t_end:
            rig.cmd_pub.publish(cmd)
            rig.spin_for(0.05)
        for _ in range(20):
            rig.cmd_pub.publish(Twist())
            rig.spin_for(0.05)
        rig.spin_for(1.5)
        run['drive_v'] = v
    elif mode == 'nav':
        amcl = rig.tf_pose('map')
        tq = mr.true_pose()
        run['amcl_at_goal'] = [round(amcl[0], 4), round(amcl[1], 4), round(math.degrees(amcl[2]), 2)]
        run['true_at_goal'] = [round(tq[0], 4), round(tq[1], 4), round(math.degrees(tq[2]), 2)] if tq else None
        # goal 은 AMCL 기준 로봇 좌표 (goal_x 앞, goal_y 왼쪽 +) — 벽은 참값 기준이므로 둘 차이를 같이 기록
        gx, gy = mr.to_world(float(c.get('goal_x', a.goal_x)), float(c.get('goal_y', 0.0)), *amcl)
        res = rig.navigate([(gx, gy, amcl[2])], '', float(c.get('cap', a.cap)))
        rig.spin_for(1.0)
        run.update(result=res.get('status'), sec=res.get('sec'), err=res.get('error_code'), err_msg=res.get('error_msg'))
    stop.set()
    with rig.lock:
        rig.rec = None
    mr.gz_remove(name)
    rig.cmd_pub.publish(Twist())
    rig.set_area(1)
    # 6. 정리·요약
    run['plc_mode'] = os.environ.get('SIM_SAFETY_PLC', 'stub').strip().lower()
    shot_metrics(rec, run, st_pose, wall_d, side, gap, mode, t_run, t_obs, time.time())
    out = {'id': sid, 'case': c, 'mode': mode, 'time': datetime.datetime.now().strftime('%F %T'), 'case0': case0,
           'staging_true': [round(st_pose[0], 4), round(st_pose[1], 4), round(math.degrees(st_pose[2]), 2)],
           'wall': {**o, 'center_world': [round(wx, 3), round(wy, 3)], 'yaw_deg': round(math.degrees(p[2]), 2)},
           'static': static, 'run': run}
    json.dump(out, open(os.path.join(d, 'shot.json'), 'w'), ensure_ascii=False, indent=1)
    json.dump(rec, open(os.path.join(d, 'raw.json'), 'w'), ensure_ascii=False)
    summary.write(json.dumps(out, ensure_ascii=False) + '\n')
    print(f"[{sid}] static={static} run={run}", flush=True)
    rig.spin_for(2.0)


if __name__ == '__main__':
    main()
