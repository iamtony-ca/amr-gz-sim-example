#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""회복 구간 + 관제 pause + Timeout 만료 조합을 재현한다.

확인 항목
  R1. 회복 분기가 도는 동안 관제 pause 로 로봇이 실제로 멈추는가
      (BT 의 PauseBranch 는 tick 되지 않지만, controller_server 레벨이라 멈춰야 한다)
  R2. pause 로 멈춰 있는 동안에도 Timeout 이 계속 세는가
      -> 센다면, 현장에서 관제가 회복 중에 30초 넘게 pause 하면
         "멈춰 있었을 뿐인데" 회복 에스컬레이션으로 넘어간다는 뜻이다
  R3. pause 중 controller_server 의 부하 (제어 루프가 sleep 을 건너뛰는지)

검증 트리 behavior_trees/verify/recovery_pause_timeout_test.xml 을
NavigateThroughPoses 의 behavior_tree 필드로 지정해 보낸다 (msec 만 8000 으로 축소).
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
import rclpy.executors
from rclpy.action import ActionClient
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, UInt8
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy,
                       QoSHistoryPolicy)

HZ = os.sysconf('SC_CLK_TCK')
TIMEOUT_MS = 8000


def controller_pid():
    out = subprocess.run(['ps', '-eo', 'pid,args', '--no-headers'],
                         capture_output=True, text=True).stdout
    for line in out.split('\n'):
        if 'nav2_controller/controller_server' in line:
            return int(line.split()[0])
    return None


def cpu_ticks(pid):
    with open(f'/proc/{pid}/stat') as f:
        p = f.read().rsplit(')', 1)[1].split()
    return int(p[11]) + int(p[12])


class R(Node):
    def __init__(self):
        super().__init__('verify_recovery_pause_timeout')
        self.lock = threading.Lock()
        self.cmds = []          # (t, v, w)  최종 모터 지령
        self.nav_n = 0          # /cmd_vel_nav 카운트
        self.cli = ActionClient(self, __import__(
            'nav2_msgs.action', fromlist=['NavigateThroughPoses']).NavigateThroughPoses,
            'navigate_through_poses')
        # [주의] 이 시험은 NavigateThroughPoses 에 goal 을 직접 보내므로
        # navigation_manager 가 goal 을 소유하지 않는다. 그러면 /pause_command 는
        #   if self._goal_handle is None: return   ("not cancle goal, pause_callback")
        # 가드에 막혀 nav_pause_flag 가 발행되지 않는다.
        # 그래서 navigation_manager 가 실제로 하는 일(nav_pause_flag 발행)을 직접 한다.
        # 현장 경로(winros_bridge -> /pause_command -> navigation_manager)와 최종적으로
        # 같은 신호다.
        _tl = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_navpause = self.create_publisher(Bool, '/nav_pause_flag', _tl)
        self.pub_fleetpause = self.create_publisher(Bool, '/controller_pause_flag', _tl)
        self.pub_pause = self.create_publisher(UInt8, '/pause_command', 10)
        self.pub_resume = self.create_publisher(UInt8, '/resume_command', 10)
        self.pub_stop = self.create_publisher(UInt8, '/stop_command', 10)
        self.create_subscription(Twist, '/cmd_vel', self._c, 500)
        _tl2 = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                          reliability=QoSReliabilityPolicy.RELIABLE,
                          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.flag_nav = None
        self.flag_fleet = None
        self.create_subscription(Bool, '/nav_pause_flag',
                                 lambda m: setattr(self, 'flag_nav', m.data), _tl2)
        self.create_subscription(Bool, '/controller_pause_flag',
                                 lambda m: setattr(self, 'flag_fleet', m.data), _tl2)
        self.create_subscription(Twist, '/cmd_vel_nav', self._n, 5000)

    def _c(self, m):
        with self.lock:
            self.cmds.append((time.time(), m.linear.x, m.angular.z))

    def _n(self, _):
        with self.lock:
            self.nav_n += 1

    def moving_between(self, a, b):
        with self.lock:
            sel = [c for c in self.cmds if a <= c[0] <= b]
        if not sel:
            return None, 0
        nz = sum(1 for c in sel if abs(c[1]) > 1e-4 or abs(c[2]) > 1e-4)
        return nz / len(sel), len(sel)

    def nav_reset(self):
        with self.lock:
            self.nav_n = 0

    def nav_count(self):
        with self.lock:
            return self.nav_n

    def send(self, pub, v=1):
        m = UInt8(); m.data = v
        pub.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--pause-at', type=float, default=2.5,
                    help='goal 수락 후 몇 초에 pause 를 걸 것인가')
    ap.add_argument('--pause-hold', type=float, default=0.0,
                    help='0 이면 끝까지 pause 유지. >0 이면 그만큼 뒤 resume')
    ap.add_argument('--pause-topic', choices=['nav', 'fleet'], default='nav',
                    help='nav=/nav_pause_flag(관제), fleet=/controller_pause_flag(다중로봇)')
    ap.add_argument('--expect-held', action='store_true',
                    help='pause 중에는 Timeout 이 만료되지 않아야 한다 (moduler31 기대치)')
    ap.add_argument('--bt', default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', '..',
        'behavior_trees', 'verify', 'recovery_pause_timeout_test.xml'))
    args = ap.parse_args()

    pid = controller_pid()
    rclpy.init()
    n = R()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()

    if not n.cli.wait_for_server(timeout_sec=20.0):
        print('FATAL: navigate_through_poses 없음')
        return 2

    _b = Bool(); _b.data = False
    for _ in range(3):
        # [중요] pause 출처가 둘이므로 **양쪽 다** 비워야 한다.
        # 하나라도 true 로 남아 있으면 OR 조건이 계속 성립해 hold 가 안 풀린다.
        # (앞선 다중로봇 시험이 /controller_pause_flag 를 true 로 남겨 이 시험이
        #  "resume 이 안 먹는다" 로 오진된 적이 있다)
        n.pub_navpause.publish(_b)
        n.pub_fleetpause.publish(_b)
        n.send(n.pub_resume)
        n.send(n.pub_stop, 250)
        time.sleep(0.6)
    # [중요] pause 출처가 둘이라, 하나라도 true 면 OR 조건이 성립해 hold 가 안 풀린다.
    # 앞선 다중로봇 시험 직후에는 fleet_decision 이 아직 pause 를 내리는 중이라
    # 트리가 로드되는 순간 /controller_pause_flag=true 를 물고 시작한다.
    # 그래서 "둘 다 false 인 상태가 연속 5초 유지" 될 때까지 기다린 뒤 goal 을 보낸다.
    _q0 = time.time()
    _stable = 0.0
    while time.time() - _q0 < 180.0:
        if n.flag_nav is False and n.flag_fleet is False:
            _stable += 0.2
            if _stable >= 5.0:
                break
        else:
            _stable = 0.0
        time.sleep(0.2)
    print(f'  정적 상태 확인 (nav={n.flag_nav}, fleet={n.flag_fleet}, '
          f'대기 {time.time()-_q0:.1f}s)')
    time.sleep(1.0)

    # bt_navigator 는 직전 파일명과 같으면 트리를 다시 읽지 않는다
    uniq = tempfile.NamedTemporaryFile(prefix='recovery_pause_', suffix='.xml', delete=False)
    uniq.close()
    shutil.copyfile(os.path.abspath(args.bt), uniq.name)

    from nav2_msgs.action import NavigateThroughPoses
    g = NavigateThroughPoses.Goal()
    ps = PoseStamped()
    ps.header.frame_id = 'map'
    ps.header.stamp = n.get_clock().now().to_msg()
    ps.pose.position.x = float(args.goal[0])
    ps.pose.position.y = float(args.goal[1])
    ps.pose.orientation.w = 1.0
    g.poses = [ps]
    g.behavior_tree = uniq.name

    fut = n.cli.send_goal_async(g)
    t_send = time.time()
    while not fut.done() and time.time() - t_send < 15.0:
        time.sleep(0.05)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print('FATAL: goal 거부')
        return 2
    t_accept = time.time()
    print(f'  goal 수락 (+{t_accept-t_send:.2f}s), 회복 분기 Timeout = {TIMEOUT_MS} ms')

    rf = gh.get_result_async()

    # 주행 시작을 기다렸다가 pause
    time.sleep(args.pause_at)
    pp = n.pub_navpause if args.pause_topic == 'nav' else n.pub_fleetpause
    t_pause = time.time()
    bm = Bool(); bm.data = True
    for _ in range(3):
        pp.publish(bm)
        time.sleep(0.05)
    print(f'  +{t_pause-t_accept:.2f}s  pause 전송')
    n.nav_reset()
    c0 = cpu_ticks(pid) if pid else 0
    time.sleep(3.0)
    dt = 3.0
    cpu = 100.0 * ((cpu_ticks(pid) - c0) / HZ) / dt if pid else -1
    nav_hz = n.nav_count() / dt
    print(f'  pause 중: controller_server CPU {cpu:.1f}%, /cmd_vel_nav {nav_hz:.0f} Hz')

    # pause-hold 가 지정되면 그만큼 유지한 뒤 resume 한다.
    held_expired = False
    t_resume = None
    if args.pause_hold > 0:
        t_hold_end = t_pause + args.pause_hold
        while time.time() < t_hold_end:
            if rf.done():
                held_expired = True     # pause 중에 만료됐다 = 수정 전 동작
                break
            time.sleep(0.05)
        if not held_expired:
            bmr = Bool(); bmr.data = False
            # [진단] 3회만 보내면 안 풀리는 사례가 있어, 5초간 연속 발행해 본다.
            # 이래도 안 풀리면 전달 타이밍 문제가 아니라 수신 측 문제다.
            _t0 = time.time()
            while time.time() - _t0 < float(os.environ.get('RESUME_SECONDS', '0.15')):
                pp.publish(bmr); time.sleep(0.05)
            t_resume = time.time()
            print(f'  +{t_resume-t_accept:.2f}s  resume 전송 '
                  f'(pause 를 {args.pause_hold:.0f}초 유지, Timeout {TIMEOUT_MS/1000:.0f}초보다 길다)')

    while not rf.done() and time.time() - t_accept < 90.0:
        time.sleep(0.05)
    t_end = time.time()
    bm = Bool(); bm.data = False
    for _ in range(3):
        n.pub_navpause.publish(bm)
        time.sleep(0.05)
    n.send(n.pub_resume)

    if not rf.done():
        print('  [FAIL] R2: 60초가 지나도 액션이 끝나지 않음 (Timeout 미동작)')
        gh.cancel_goal_async()
        return 1

    status = rf.result().status
    name = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
            GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(status, str(status))
    elapsed = t_end - t_accept
    print(f'  액션 종료: {name}, goal 수락 후 {elapsed:.2f}s')

    ok = []
    def chk(nm, c, d=''):
        ok.append(c); print(f'  [{"PASS" if c else "FAIL"}] {nm}' + (f'   {d}' if d else ''))

    ratio, cnt = n.moving_between(t_pause + 1.0, min(t_end, t_pause + 3.0))
    chk('R1: 회복 중 관제 pause 로 로봇이 멈춘다',
        ratio is None or ratio < 0.05,
        f'움직임 비율 {(ratio*100 if ratio is not None else 0):.0f}% ({cnt} 샘플; '
        f'0 샘플은 cmd_vel 발행이 끊긴 것 = 정지)')

    expect = TIMEOUT_MS / 1000.0
    if args.expect_held:
        chk('R2: pause 중에는 Timeout 이 만료되지 않는다',
            not held_expired,
            f'pause {args.pause_hold:.0f}초 유지 중 만료 여부: '
            f'{"만료됨(수정 전 동작)" if held_expired else "만료 안 함"}')
        if t_resume is not None:
            after = t_end - t_resume
            chk('R2b: resume 후 다시 Timeout 을 센다',
                status == GoalStatus.STATUS_ABORTED and expect * 0.5 <= after <= expect + 4.0,
                f'resume 후 {after:.2f}s 에 {name} (Timeout {expect:.0f}s)')
    else:
        chk('R2: pause 중에도 Timeout 이 계속 센다',
            status == GoalStatus.STATUS_ABORTED and expect * 0.7 <= elapsed <= expect + 3.0,
            f'{elapsed:.2f}s (Timeout {expect:.0f}s). '
            f'pause 는 +{t_pause-t_accept:.1f}s 부터 계속 걸려 있었다')

    chk('R3: pause 중 제어 루프가 주기를 지킨다 (CPU < 50%)', cpu < 50.0,
        f'CPU {cpu:.1f}%, /cmd_vel_nav {nav_hz:.0f} Hz (설정 20 Hz)')

    ex.shutdown(); n.destroy_node(); rclpy.shutdown()
    nf = sum(1 for c in ok if not c)
    print('\n' + '=' * 64)
    print(f'회복+pause+Timeout: {len(ok)-nf}/{len(ok)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
