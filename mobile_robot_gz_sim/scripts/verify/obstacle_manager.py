#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""롱런용 물리 장애물 배치·이동 관리자.

gz sim 에 실제 상자를 놓아 **라이다 -> costmap -> 회피/정지** 경로를 태운다.
관제가 내려주는 이웃 AMR(fake_fleet_server.py --neighbors)과는 성격이 다르다.
  - 이웃 AMR   : 센서에 안 잡히고 fleet 조정 로직을 태운다 (현장도 동일)
  - 물리 장애물: 라이다에 잡히고 costmap/회피/회복을 태운다 (사람, 적재물, 미등록 물체)

[좌표계 - 이게 핵심이다]
`ros_gz_sim create -x -y` 와 `/world/depot/set_pose` 는 **gz 월드 좌표**를 받는다.
ROS 의 map 프레임과 다르다. 실측으로 확인한 관계는 순수 평행이동이다(회전 없음):

    gz = map + (5.8628, 0.1704)

    검증: 로봇 gz(4.8588, 1.6214) yaw 1.5677  <->  map(-1.004, 1.451) yaw 1.568
          상자 gz(2.9872, 1.6735) -> 예측 map(-2.876, 1.503),
          라이다가 관측한 상자 앞면 x=-2.48 + 폭 절반 0.4 = 중심 -2.88 (5mm 이내 일치)

이 오프셋을 빼먹으면 장애물이 약 5.9 m 옆에 놓여, "라이다가 못 본다" 로 오진하게 된다.

[배치 원칙]
통로를 완전히 막으면 롱런이 무조건 실패한다. 지도 거리변환으로 "통과는 되되 빠듯한"
자리만 골랐고, 동적 장애물은 왕복 전 구간에서 경로 연결성이 유지되는 것을 미리 검증했다
(로봇 footprint 0.63x0.63 -> 통과에 0.47 m 필요).

사용법:
  python3 obstacle_manager.py                 # 배치 + 동적 이동 (Ctrl-C 로 정리 후 종료)
  python3 obstacle_manager.py --static-only   # 정적만
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

GZ = '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz'
WORLD = 'depot'
MAP_TO_GZ = (5.8628, 0.1704)

# 정적 장애물 크기(가로=세로). 통로를 좁히는 역할이라 조금 크게.
STATIC_SIZE = 0.8
# 높이는 모두 동일. 라이다 높이에 걸려야 보인다.
BOX_H = 1.0
# 로봇 footprint 는 0.63 x 0.63. 동적 장애물은 그보다 크지 않게 한다.
ROBOT_FOOTPRINT = 0.63

# [배치 원칙] 한 구간에 몰면 그 구간만 병목이 된다. 처음엔 P6->P7 에 정적1+동적1+이웃1
# 이 겹쳐서 그 구간만 평균 107초(다른 구간 30~44초)가 걸렸다. 그래서 구간별로 흩었다.
# 각 자리는 지도 거리변환으로 "옆을 지나갈 수 있는지" 미리 검증했다(로봇 소요 0.47 m).

# 정적 장애물 - 통로를 좁힌다
STATIC = [
    ('obs_static_1', (-7.5, 1.2)),     # P2->P3
    ('obs_static_2', (-2.0, -2.0)),    # P6->P7
    ('obs_static_3', (-10.5, -1.5)),   # P3->P4 (원래 여유 0.65 m 인 좁은 곳)
    ('obs_static_4', (-9.0, -5.0)),    # P4->P5 (우회 강제 구간)
]
# [주의] 정적 장애물은 웨이포인트에서 최소 2 m 는 떨어뜨린다. 목표점 바로 옆에 두면
# 팽창 비용이 목표 셀을 덮어 로봇이 도착 판정을 못 하고 그 자리에서 갇힌다.
# (실측: obs_static_4 를 P5 에서 1.1 m 떨어진 (-7.0,-6.0) 에 두자 로봇이 4 분간 정지)
MIN_WAYPOINT_GAP = 2.0

# 동적 장애물 - A<->B 왕복. 경로를 쓸고 지나가며 막았다 열었다 한다.
# 구간을 분산했고, 주기도 서로 다르게 해서 같은 지점에서 반복적으로 겹치지 않게 했다.
# (이름, A, B, 주기초, 한변크기). 크기는 로봇(0.63) 이하로 두고 서로 다르게 해서
# 큰 것/작은 것에 대한 반응을 함께 본다.
DYNAMIC = [
    ('obs_move_1', (-4.0, -5.8), (-2.5, -5.2), 55.0, 0.60),   # P5->P6, 로봇 크기급
    ('obs_move_2', (-2.0, 1.0), (-2.0, 3.0), 50.0, 0.45),     # P1->P2, 팔레트 정도
    ('obs_move_3', (-11.5, -1.0), (-11.5, 0.5), 65.0, 0.30),  # P3->P4, 작은 적재물 정도
]
assert all(d[4] <= ROBOT_FOOTPRINT for d in DYNAMIC), '동적 장애물이 로봇보다 크면 안 된다'

# fake_fleet_server.py 의 ROUTE 웨이포인트. 정적 장애물이 목표점에 붙지 않게 검사한다.
WAYPOINTS = [(0, 0), (-4, 2), (-11, 2), (-12, -5), (-6, -6.5), (-1, -5), (-1, 1.5)]
for _n, _p in STATIC:
    _d = min(math.hypot(_p[0] - w[0], _p[1] - w[1]) for w in WAYPOINTS)
    assert _d >= MIN_WAYPOINT_GAP, f'{_n} 이 웨이포인트에서 {_d:.2f} m 밖에 안 떨어졌다'

def hold_dist(size):
    """이 거리 안으로 들어갈 자리면 상자를 옮기지 않고 그 자리에 세운다.

    상자는 static 모델이라 set_pose 로 옮기면 물리 충돌이 없어 로봇을 그냥 통과한다.
    사람이 로봇 앞에서 멈춰 서듯, 겹칠 상황이면 이동을 보류한다.
    상자 반대각선 + 로봇 반대각선 + 여유 0.20
    """
    return size * 0.7071 + ROBOT_FOOTPRINT * 0.7071 + 0.20

SDF = '''<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material>
          <ambient>0.9 0.5 0.1 1</ambient><diffuse>0.9 0.5 0.1 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
'''


def to_gz(mx, my):
    return mx + MAP_TO_GZ[0], my + MAP_TO_GZ[1]


def remove(name):
    # [주의] gz service 가 응답 없이 매달릴 수 있다. subprocess 쪽에도 반드시 상한을 둔다.
    try:
        subprocess.run([GZ, 'service', '-s', f'/world/{WORLD}/remove',
                        '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '1500', '--req', f'name: "{name}" type: MODEL'],
                       capture_output=True, text=True, timeout=6)
    except subprocess.TimeoutExpired:
        pass


def model_exists(name):
    """gz model --list 로 실제 월드에 있는지 확인한다."""
    try:
        r = subprocess.run([GZ, 'model', '--list'],
                           capture_output=True, text=True, timeout=45)
    except subprocess.TimeoutExpired:
        return False
    return any(line.strip() == f'- {name}' for line in r.stdout.splitlines())


def spawn(name, mx, my, size=STATIC_SIZE):
    """장애물 한 개를 월드에 만든다.

    [주의] `ros2 run ros_gz_sim create` 는 쓰지 않는다. 생성 자체는 성공해도
    노드가 종료되지 않고 매달리는 경우가 있어(측정: 40s 초과) 배치가 중간에
    끊긴다. gz service 의 create 를 sdf_filename 으로 직접 부르면 즉시 돌아온다.
    """
    gx, gy = to_gz(mx, my)
    f = tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False)
    f.write(SDF.format(name=name, sx=size, sy=size, sz=BOX_H))
    f.close()
    try:
        subprocess.run(
            [GZ, 'service', '-s', f'/world/{WORLD}/create',
             '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '5000',
             '--req', f'sdf_filename: "{f.name}" name: "{name}" '
                      f'pose: {{position: {{x: {gx:.4f} y: {gy:.4f} z: {BOX_H/2:.2f}}}}}'],
            capture_output=True, text=True, timeout=20)
    except subprocess.TimeoutExpired:
        pass
    ok = model_exists(name)
    os.unlink(f.name)
    print(f'  배치 {name}: map({mx:+.2f},{my:+.2f}) -> gz({gx:.2f},{gy:.2f}) '
          f'크기 {size:.2f}m  {"OK" if ok else "실패"}', flush=True)
    return ok


def set_pose(name, mx, my):
    gx, gy = to_gz(mx, my)
    # gz service 가 매달릴 수 있으므로 subprocess 쪽에도 상한을 둔다.
    try:
        subprocess.run(
            [GZ, 'service', '-s', f'/world/{WORLD}/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '1500',
             '--req', f'name: "{name}" position: '
                      f'{{x: {gx:.4f} y: {gy:.4f} z: {BOX_H/2:.2f}}}'],
            capture_output=True, text=True, timeout=6)
    except subprocess.TimeoutExpired:
        pass


class RobotWatcher(Node):
    """로봇의 map 좌표를 따라간다. 상자가 로봇을 통과하지 않게 하는 용도."""

    def __init__(self):
        super().__init__('obstacle_manager_watcher')
        self.set_parameters([rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)

    def pose(self):
        try:
            t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--static-only', action='store_true')
    ap.add_argument('--rate', type=float, default=4.0, help='동적 갱신 Hz')
    args = ap.parse_args()

    names = [n for n, _ in STATIC] + [d[0] for d in DYNAMIC]
    print('이전 잔재 정리 중...', flush=True)
    # 이전 실행의 잔재 정리 (같은 이름이 남아 있으면 스폰이 실패한다)
    for n in names + ['probe_box', 'block_wall', 'drop_wall', 'verify_wall', 'block_all']:
        remove(n)
    time.sleep(1.0)

    # [주의] watcher 를 스폰보다 먼저 띄운다. 롱런 중에 상자를 만들면 하필 로봇이
    # 그 자리를 지나는 중일 수 있고, 그러면 상자가 로봇 안에서 생겨 로봇이 갇힌다.
    rclpy.init()
    watcher = RobotWatcher()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(watcher)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(2.0)

    def wait_clear(mx, my, size, limit=90.0):
        """그 자리에 로봇이 없을 때까지 기다린다. 시간 초과면 그냥 진행한다."""
        t0 = time.time()
        while time.time() - t0 < limit:
            rp = watcher.pose()
            if rp is None or math.hypot(mx - rp[0], my - rp[1]) >= hold_dist(size):
                return True
            time.sleep(0.5)
        return False

    print('정적 장애물')
    for n, p in STATIC:
        if not wait_clear(p[0], p[1], STATIC_SIZE):
            print(f'  경고 {n}: 로봇이 계속 그 자리에 있어 대기 한도 초과', flush=True)
        spawn(n, *p)
    print('동적 장애물 (로봇 footprint 0.63 m 이하)')
    for n, a, b, per, size in DYNAMIC:
        if not wait_clear(a[0], a[1], size):
            print(f'  경고 {n}: 로봇이 계속 그 자리에 있어 대기 한도 초과', flush=True)
        spawn(n, a[0], a[1], size)

    stop = {'v': False}
    def _sig(*_):
        stop['v'] = True
    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    if args.static_only:
        print('정적만 배치. 종료 신호까지 유지한다.', flush=True)
        while not stop['v']:
            time.sleep(0.5)
    else:
        print(f'동적 이동 시작 ({args.rate:.0f} Hz). Ctrl-C 로 정리 후 종료.', flush=True)
        t0 = time.time()
        period = 1.0 / args.rate
        held = {d[0]: 0 for d in DYNAMIC}   # 보류 횟수 (통계용)
        report = time.time()
        while not stop['v']:
            t = time.time() - t0
            rp = watcher.pose()
            for n, a, b, per, size in DYNAMIC:
                u = (t % per) / per
                f = u * 2.0 if u < 0.5 else (1.0 - u) * 2.0   # 삼각파 = 왕복
                nx = a[0] + (b[0] - a[0]) * f
                ny = a[1] + (b[1] - a[1]) * f
                # 로봇과 겹칠 자리면 옮기지 않는다(통과 방지). 로봇이 비키면 다시 따라간다.
                if rp is not None and math.hypot(nx - rp[0], ny - rp[1]) < hold_dist(size):
                    held[n] += 1
                    continue
                set_pose(n, nx, ny)
            if time.time() - report > 60.0:
                report = time.time()
                print(f'  [{time.strftime("%H:%M:%S")}] 이동 보류 누적: '
                      + ', '.join(f'{k}={v}' for k, v in held.items()), flush=True)
            time.sleep(period)

    print('\n장애물 정리 중...', flush=True)
    for n in names:
        remove(n)
    try:
        ex.shutdown(); watcher.destroy_node(); rclpy.shutdown()
    except Exception:
        pass
    print('정리 완료 - 월드에 잔재 없음', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
