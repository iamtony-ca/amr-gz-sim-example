#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-05 S8] 경로 재생 A/B — 기록된 판의 /plan_truncated_short 를 그대로 RecoveryFollowPath1 에 다시 준다.

Smac 이 같은 자리에서도 가끔 다른 모양(K-turn)을 내서 rig A/B 로는 OLD/NEW 가 같은 경로를 받는다는 보장이 없다
(S8 B2 N3_open_UTURN_NEW_r2). 여기서는 planner 를 빼고 경로를 고정해 MPPI 8개 값의 효과만 본다.

판 하나: 원 판의 참값 출발 자세로 순간이동 → 원 판 장애물을 같은 world 위치에 다시 놓음 → arm 값 쓰기·echo →
FollowPath(controller RecoveryFollowPath1, super_relaxed_goal_checker, progress_checker_recovery), BT 와 같은 30 s 제한.
결과 폴더 형식은 maneuver_rig 와 같아 ab_metrics.py 로 그대로 분석한다.

    ROS_DOMAIN_ID=43 python3 path_replay.py --src <원 판 폴더> --name N3K --ab ab_d17.yaml --repeat 3 --out <폴더>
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

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionClient

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import maneuver_rig as mr  # noqa: E402


def follow(rig, cli, pts, cap):
    if not cli.wait_for_server(timeout_sec=10.0):
        return {'status': 'no_server'}
    g = FollowPath.Goal()
    path = Path()
    path.header.frame_id = 'map'
    path.header.stamp = rig.get_clock().now().to_msg()
    for x, y, yd in pts:
        p = PoseStamped()
        p.header = path.header
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = mr.yaw_q(math.radians(yd))
        path.poses.append(p)
    g.path = path
    g.controller_id = 'RecoveryFollowPath1'
    g.goal_checker_id = 'super_relaxed_goal_checker'
    g.progress_checker_id = 'progress_checker_recovery'
    t0 = time.time()
    fut = cli.send_goal_async(g)
    while not fut.done() and time.time() - t0 < 10:
        rclpy.spin_once(rig, timeout_sec=0.05)
    gh = fut.result() if fut.done() else None
    if gh is None or not gh.accepted:
        return {'status': 'rejected'}
    rig.active_gh = gh
    rf = gh.get_result_async()
    while not rf.done() and time.time() - t0 < cap:
        rclpy.spin_once(rig, timeout_sec=0.05)
    if not rf.done():                                  # BT 의 Timeout 30 과 같게 취소
        cf = gh.cancel_goal_async()
        t1 = time.time()
        while not cf.done() and time.time() - t1 < 5:
            rclpy.spin_once(rig, timeout_sec=0.05)
        rig.spin_for(1.0)
        rig.active_gh = None
        return {'status': 'timeout_cancel', 'sec': round(time.time() - t0, 2)}
    rig.active_gh = None
    r = rf.result()
    return {'status': {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(r.status, str(r.status)),
            'error_code': int(r.result.error_code), 'sec': round(time.time() - t0, 2)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True, help='원 판 폴더 (shot.json·raw.json)')
    ap.add_argument('--name', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--ab', required=True)
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--cap', type=float, default=30.0)
    ap.add_argument('--settle', type=float, default=4.0)
    ap.add_argument('--cpu-max', type=float, default=55.0)
    a = ap.parse_args()
    src = json.load(open(os.path.join(a.src, 'shot.json')))
    raw = json.load(open(os.path.join(a.src, 'raw.json')))
    sp = [p for p in raw['paths'] if p['topic'] == '/plan_truncated_short' and p['pts']]
    pts = sp[0]['pts']
    ab = yaml.safe_load(open(a.ab))
    os.makedirs(a.out, exist_ok=True)
    threading.Thread(target=mr.pose_logger.reader, args=(mr.MODEL,), daemon=True).start()
    rclpy.init()
    rig = mr.Rig()
    cli = ActionClient(rig, FollowPath, 'follow_path')
    rig.spin_for(2.0)
    cur = rig.get_params(ab['node'], list(ab['params']))
    if cur is None or any(abs(float(cur[n]) - float(ab['params'][n]['new'])) > 1e-9 for n in ab['params']):
        print(f'[replay] 시작 값이 NEW 와 다름 → 중단 {cur}', flush=True)
        sys.exit(2)
    import signal

    def _stop(*_):
        if rig.active_gh is not None:
            rig.active_gh.cancel_goal_async()
            rig.spin_for(1.0)
        rig.apply_arm(ab, 'new')
        os._exit(1)
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    summary = open(os.path.join(a.out, 'summary.jsonl'), 'a', buffering=1)
    sx, sy, syaw = src['true_start'][0], src['true_start'][1], math.radians(src['true_start'][2])
    for k in range(a.repeat):
        for arm in (('old', 'new') if k % 2 == 0 else ('new', 'old')):
            sid = f'{a.name}_{arm.upper()}_r{k + 1}'
            while mr.cpu_pct() >= a.cpu_max:
                time.sleep(20)
            echo = rig.apply_arm(ab, arm)
            if echo is None:
                print(f'[{sid}] INVALID_PARAM → 중단', flush=True)
                rig.apply_arm(ab, 'new')
                sys.exit(3)
            for att in range(3):
                p = mr.true_pose()
                if p and math.hypot(p[0] - sx, p[1] - sy) <= 0.01 and abs(math.remainder(p[2] - syaw, 2 * math.pi)) <= math.radians(1.0) \
                        and att > 0:
                    break
                rig.teleport(sx, sy, syaw)
            p = mr.true_pose()
            amcl = rig.tf_pose('map')
            if p is None or amcl is None or math.hypot(p[0] - sx, p[1] - sy) > 0.02 or \
                    abs(math.remainder(p[2] - syaw, 2 * math.pi)) > math.radians(1.5) or \
                    math.hypot(amcl[0] - p[0], amcl[1] - p[1]) > 0.05:
                summary.write(json.dumps({'id': sid, 'labels': ['INVALID_STAGING'], 'true': p, 'amcl': amcl}) + '\n')
                print(f'[{sid}] staging 실패', flush=True)
                continue
            names, obs_log = [], []
            for i, o in enumerate(src.get('obstacles', [])):
                name = f'rp_{uuid.uuid4().hex[:6]}_{i}'
                ok = mr.gz_create(name, o['center_world'][0], o['center_world'][1], math.radians(o['yaw_world_deg']),
                                  float(o.get('sx', 0.3)), float(o.get('sy', 0.3)))
                names.append(name)
                obs_log.append({**o, 'ok': ok})
            rig.spin_for(a.settle if names else 1.0)
            rec = {'rosout': [], 'bt_error_code': [], 'status': [], 'poses': [], 'paths': [], 'cmd': [], 'amcl': []}
            # ab_metrics 가 alt_goal 을 찾도록 재생 경로를 /plan_truncated_short 로 기록
            rec['paths'].append({'t': time.time(), 'topic': '/plan_truncated_short', 'frame': 'map', 'pts': pts})
            stop = threading.Event()

            def pose_loop():
                i = 0
                while not stop.is_set():
                    q = mr.true_pose()
                    if q:
                        rec['poses'].append((time.time(), round(q[0], 4), round(q[1], 4), round(math.degrees(q[2]), 2)))
                    if i % 5 == 0:
                        am = rig.tf_pose('map')
                        if am:
                            rec['amcl'].append((time.time(), round(am[0], 4), round(am[1], 4), round(math.degrees(am[2]), 2)))
                    i += 1
                    time.sleep(0.02)
            with rig.lock:
                rig.rec = rec
            th = threading.Thread(target=pose_loop, daemon=True)
            th.start()
            t_start = time.time()
            res = follow(rig, cli, pts, a.cap)
            rig.spin_for(1.0)
            stop.set()
            with rig.lock:
                rig.rec = None
            for n in names:
                mr.gz_remove(n)
            cl = mr.classify(rec)
            out = {'id': sid, 'case': {'id': a.name, 'bt': 'REPLAY', 'src': a.src}, 'time': datetime.datetime.now().strftime('%F %T'),
                   'true_start': [round(p[0], 4), round(p[1], 4), round(math.degrees(p[2]), 2)], 'pushed': 0.0,
                   'obstacles': obs_log, 'result': res, 'labels': cl['labels'], 'plan_fail': [], 'attempts': cl['attempts'],
                   'moved_total': mr.moved(rec['poses'], t_start, time.time()), 'recovery_entries': 0,
                   'arm': arm, 'params_echo': echo, 'appear_log': []}
            d = os.path.join(a.out, sid)
            os.makedirs(d, exist_ok=True)
            json.dump(out, open(os.path.join(d, 'shot.json'), 'w'), ensure_ascii=False, indent=1)
            json.dump(rec, open(os.path.join(d, 'raw.json'), 'w'), ensure_ascii=False)
            line = {'id': sid, 'labels': cl['labels'], 'result': res, 'moved': out['moved_total'],
                    'att': [{k3: x.get(k3) for k3 in ('end', 'sec', 'moved', 'opt_fail')} for x in cl['attempts']]}
            summary.write(json.dumps(line, ensure_ascii=False) + '\n')
            print(f'[{sid}] {json.dumps(line, ensure_ascii=False)}', flush=True)
            rig.spin_for(2.0)
    ok = rig.apply_arm(ab, 'new')
    print(f'[ab] NEW 복원 {"OK" if ok else "실패!"}', flush=True)


if __name__ == '__main__':
    main()
