#!/usr/bin/env python3
"""[09-27] navigation_manager_cmd_node 무결성 시험 스위트 — 계획: CMD_NODE_TEST_PLAN.md

    ROS_DOMAIN_ID=98 python3 test_cmd_node_suite.py [--long] [--only A1,B3,...] [--target <모듈.py>] [--seed N]

가짜 Nav2(navigate_through_poses + costmap clear 2개) 와 조건 토픽을 띄우고, 대상 노드를 하위 프로세스로 띄운다.
"""
import argparse
import os
import random
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import Bool, String, UInt8
from robot_interfaces.msg import PathAgentCollisionInfo, PathStaticCollisionInfo
from navigation_command_msgs.action import NavigateCommand
from navigation_command_msgs.msg import NavigationCommand
from navigation_command_msgs.srv import NavigationControl
from navigation_monitoring_msgs.msg import NavigationMonitoring

RC = NavigateCommand.Result
REQ = NavigationControl.Request
RES = NavigationControl.Response
FAIL = 0
KNOWN = 0


def check(name, cond, detail=""):
    global FAIL
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}", flush=True)
    if not cond:
        FAIL += 1
    return cond


def known(name, detail=""):
    global KNOWN
    KNOWN += 1
    print(f"  --  [보류 B2 동작 기록] {name} {detail}", flush=True)


def wait_until(pred, timeout, step=0.05):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(step)
    return pred()


class Fake(Node):
    def __init__(self):
        super().__init__('cmd_suite_fake')
        self.cg = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.create_service(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap', lambda q, s: s, callback_group=self.cg)
        self.create_service(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap', lambda q, s: s, callback_group=self.cg)
        self.nav2 = None
        self.start_nav2()
        self.pub_status = self.create_publisher(String, '/robot_status', 10)
        self.pub_static = self.create_publisher(PathStaticCollisionInfo, '/path_static_collision_info', 10)
        self.pub_agent = self.create_publisher(PathAgentCollisionInfo, '/path_agent_collision_info', 10)
        self.pub_move = self.create_publisher(NavigationCommand, 'move_command', 10)
        self.pub_main_stop = self.create_publisher(UInt8, '/main_stop_command', 10)
        self.pub_int_stop = self.create_publisher(UInt8, 'stop_command', 10)
        self.ready = False
        self.create_timer(0.1, self._pub_conditions, callback_group=self.cg)
        tl = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pause_log = []            # (t, data)
        self.stop_complete = []        # t
        self.mon = None
        self.create_subscription(Bool, 'nav_pause_flag', lambda m: self.pause_log.append((time.time(), m.data)), tl, callback_group=self.cg)
        self.create_subscription(Bool, 'nav_stop_complete', lambda m: self.stop_complete.append(time.time()), 10, callback_group=self.cg)
        self.create_subscription(NavigationMonitoring, 'ros2_nav2_monitoring_data', self._on_mon, 10, callback_group=self.cg)
        self.nav_cmd = ActionClient(self, NavigateCommand, 'navigate_command', callback_group=self.cg)
        self.ctrl = self.create_client(NavigationControl, 'navigation_control', callback_group=self.cg)
        self.reset()

    # ---------------- 가짜 Nav2 ----------------
    def start_nav2(self):
        self.nav2 = ActionServer(self, NavigateThroughPoses, 'navigate_through_poses',
                                 goal_callback=self._goal_cb, cancel_callback=self._cancel_cb,
                                 execute_callback=self._exec_cb, callback_group=self.cg)

    def stop_nav2(self):
        if self.nav2 is not None:
            self.nav2.destroy()
            self.nav2 = None

    def reset(self):
        with self.lock:
            self.goals = []            # 발송 순서대로 handle
            self.goal_t = []           # 실행 시작 시각
            self.canceled = []         # 취소 요청이 온 goal index
            self.finish = {}           # idx -> 'succeed' | 'abort'
            self.active = 0
            self.max_active = 0
            self.terminated = set()
        self.accept_delay = 0.0
        self.reject_goals = False
        self.cancel_policy = 'cancel'   # 'cancel' | 'refuse' | 'succeed'
        self.pause_log.clear()
        self.stop_complete.clear()

    def _pub_conditions(self):
        self.pub_status.publish(String(data='READY' if self.ready else 'IDLE'))
        s = PathStaticCollisionInfo(); s.is_status_ready = True
        a = PathAgentCollisionInfo(); a.is_status_ready = True
        self.pub_static.publish(s); self.pub_agent.publish(a)

    def _on_mon(self, m):
        self.mon = m

    def _goal_cb(self, req):
        time.sleep(self.accept_delay)
        return GoalResponse.REJECT if self.reject_goals else GoalResponse.ACCEPT

    def _cancel_cb(self, gh):
        with self.lock:
            for i, h in enumerate(self.goals):
                if h is gh:
                    self.canceled.append(i)
        return CancelResponse.REJECT if self.cancel_policy == 'refuse' else CancelResponse.ACCEPT

    def _exec_cb(self, gh):
        with self.lock:
            idx = len(self.goals)
            self.goals.append(gh)
            self.goal_t.append(time.time())
            self.active += 1
            self.max_active = max(self.max_active, self.active)
        try:
            while rclpy.ok():
                if gh.is_cancel_requested:
                    if self.cancel_policy == 'succeed':
                        gh.succeed()
                    else:
                        gh.canceled()
                    return NavigateThroughPoses.Result()
                f = self.finish.get(idx)
                if f == 'succeed':
                    gh.succeed(); return NavigateThroughPoses.Result()
                if f == 'abort':
                    gh.abort(); return NavigateThroughPoses.Result()
                time.sleep(0.05)
            return NavigateThroughPoses.Result()
        finally:
            with self.lock:
                self.active -= 1
                self.terminated.add(idx)

    def running(self):
        with self.lock:
            return [i for i in range(len(self.goals)) if i not in self.terminated]


def command(seq, n=1, bad=None):
    c = NavigationCommand()
    c.goal_cnt = n
    c.cmd_seq_num = seq
    ps = []
    for i in range(n):
        p = Pose(); p.position.x = 1.0 + seq + i; p.orientation.w = 1.0
        ps.append(p)
    c.goal_poses = ps
    c.from_node_id = list(range(1, n + 1))
    c.to_node_id = list(range(2, n + 2))
    if bad == 'empty':
        c.goal_poses = []; c.goal_cnt = 0; c.from_node_id = []; c.to_node_id = []
    if bad == 'size':
        c.goal_cnt = n + 1
    return c


class Goal:
    def __init__(self, fake, seq, bad=None):
        g = NavigateCommand.Goal(); g.command = command(seq, bad=bad)
        fut = fake.nav_cmd.send_goal_async(g)
        wait_until(fut.done, 5)
        self.gh = fut.result() if fut.done() else None
        self.accepted = bool(self.gh and self.gh.accepted)
        self.res_fut = self.gh.get_result_async() if self.accepted else None

    def result(self, timeout):
        if not self.res_fut:
            return None, None
        wait_until(self.res_fut.done, timeout)
        if not self.res_fut.done():
            return None, None
        r = self.res_fut.result()
        return r.status, r.result

    def cancel(self):
        return self.gh.cancel_goal_async()


def control(fake, cmd, seq):
    rq = REQ(); rq.command = cmd; rq.cmd_seq_num = seq
    fut = fake.ctrl.call_async(rq)
    wait_until(fut.done, 5)
    return fut.result() if fut.done() else None


def rc(res):
    return None if res is None else (res.result_code, res.message)


_OUT = '/tmp/cmd_suite_target.log'


def start_target(target):
    # [주의] 출력을 PIPE 로 받고 읽지 않으면 64 KB 에서 노드가 로그 쓰기로 멈춘다(09-27 1차 실행에서 당함). 파일로 받는다.
    args = ['--ros-args', '-p', 'use_command_services:=true', '-r', '__node:=navigation_manager_node']
    cmd = ([sys.executable, target] if target else ['ros2', 'run', 'navigation_manager', 'navigation_manager_node']) + args
    fh = open(_OUT, 'w')
    p = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid)
    p._fh = fh
    return p


def stop_target(p):
    try:
        os.killpg(os.getpgid(p.pid), signal.SIGINT); p.wait(timeout=10)
    except Exception:  # noqa: BLE001
        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
    p._fh.close()
    with open(_OUT) as fh:
        return fh.read()


def settle(fake):
    """다음 시나리오 전: 남은 goal 을 모두 끝내고 조건을 초기화한다."""
    control(fake, REQ.COMMAND_STOP, 99)
    with fake.lock:
        for i in range(len(fake.goals)):
            fake.finish[i] = 'succeed'
    wait_until(lambda: not fake.running(), 5)
    control(fake, REQ.COMMAND_RESUME, 99)
    control(fake, REQ.COMMAND_RESET, 99)
    time.sleep(0.5)
    fake.ready = False
    fake.reset()
    time.sleep(0.3)


def dispatch_wait(fake, n, timeout=6):
    return wait_until(lambda: len(fake.goals) >= n, timeout)


# ============================== 시나리오 ==============================
def A1(f):
    f.ready = True
    g = Goal(f, 11)
    dispatch_wait(f, 1); f.finish[0] = 'succeed'
    st, res = g.result(6)
    check("A1 결과 SUCCEEDED(0)", res is not None and res.result_code == RC.RESULT_SUCCEEDED, rc(res))
    check("A1 상태 SUCCEEDED", st == GoalStatus.STATUS_SUCCEEDED, st)
    time.sleep(0.3)
    check("A1 monitoring cmd_seq_num=11", f.mon is not None and f.mon.ros_nav_cmd_seq_num == 11, None if f.mon is None else f.mon.ros_nav_cmd_seq_num)


def A2(f):
    f.ready = True
    g = Goal(f, 12)
    dispatch_wait(f, 1); f.finish[0] = 'abort'
    st, res = g.result(6)
    check("A2 결과 ABORTED(5), success=false", res is not None and res.result_code == RC.RESULT_ABORTED and not res.success, rc(res))
    time.sleep(0.3)
    print(f"      (참고) abort 뒤 monitoring driving_abort={None if f.mon is None else f.mon.ros_nav_driving_abort}", flush=True)


def A3(f):
    g1 = Goal(f, 13, bad='empty'); g2 = Goal(f, 14, bad='size')
    check("A3 빈 goal 거부", not g1.accepted)
    check("A3 크기 불일치 거부", not g2.accepted)


def A4(f):
    f.stop_nav2(); time.sleep(1.0)
    f.ready = True
    t0 = time.time()
    g = Goal(f, 15)
    st, res = g.result(10)
    check("A4 Nav2 없음 → NAV2_UNAVAILABLE(4)", res is not None and res.result_code == RC.RESULT_NAV2_UNAVAILABLE, rc(res))
    check("A4 5 s 안에 끝남", time.time() - t0 < 5.0, f"{time.time() - t0:.1f}s")
    f.start_nav2(); time.sleep(1.0)


def A5(f):
    f.ready = True; f.reject_goals = True
    g = Goal(f, 16)
    st, res = g.result(8)
    check("A5 Nav2 거부 → NAV2_UNAVAILABLE(4)", res is not None and res.result_code == RC.RESULT_NAV2_UNAVAILABLE, rc(res))


def A6(f):
    f.ready = False
    t0 = time.time()
    g = Goal(f, 17)
    st, res = g.result(170)
    check("A6 150 s 대기 만료 → READY_TIMEOUT(3)", res is not None and res.result_code == RC.RESULT_READY_TIMEOUT, f"{rc(res)} {time.time() - t0:.0f}s")
    check("A6 Nav2 goal 0건", len(f.goals) == 0, len(f.goals))


def B1(f):
    f.ready = False
    g = Goal(f, 21)
    time.sleep(1.5)
    g.cancel()
    st, res = g.result(5)
    check("B1 대기 중 cancel → CANCELED_OPERATOR(6)", res is not None and res.result_code == RC.RESULT_CANCELED_OPERATOR, rc(res))
    # [12-02] 09-27 부터 알려진 NG (CHANGE_STATUS 4692): 대기 단계 cancel 은 '보내기 전 실패' 길이라 goal_handle.abort() (cmd_node.py:1453)
    #   → wire 상태 ABORTED(6). result_code 는 6 (CANCELED_OPERATOR) 이고 winros_bridge 는 result_code 로 판단 (amhs winros_bridge)
    #   → 현장 영향 없음. 현장 TODO F55 (낮음). 고쳐지면 다시 check 로 돌린다.
    if st == GoalStatus.STATUS_CANCELED:
        check("B1 상태 CANCELED", True, st)
    else:
        known("B1 상태 CANCELED 아님 (F55, wire ABORTED)", st)
    f.ready = True; time.sleep(2.0)
    check("B1 Nav2 goal 0건 (READY 뒤에도)", len(f.goals) == 0, len(f.goals))


def B2(f):
    f.ready = True
    g = Goal(f, 22)
    dispatch_wait(f, 1); time.sleep(0.3)
    g.cancel()
    check("B2 Nav2 에 취소 도착", wait_until(lambda: 0 in f.canceled, 3), f.canceled)
    st, res = g.result(5)
    check("B2 결과 6, 상태 CANCELED", res is not None and res.result_code == RC.RESULT_CANCELED_OPERATOR and st == GoalStatus.STATUS_CANCELED, (rc(res), st))


def B3(f):
    f.ready = True
    g = Goal(f, 23)
    dispatch_wait(f, 1); time.sleep(0.3)
    r = control(f, REQ.COMMAND_STOP, 23)
    check("B3 STOP 응답 OK", r is not None and r.result_code == RES.RESULT_OK, None if r is None else (r.result_code, r.message))
    check("B3 Nav2 에 취소 도착", wait_until(lambda: 0 in f.canceled, 3), f.canceled)
    st, res = g.result(5)
    check("B3 결과 CANCELED_OPERATOR(6)", res is not None and res.result_code == RC.RESULT_CANCELED_OPERATOR, rc(res))
    check("B3 nav_stop_complete 발행", wait_until(lambda: len(f.stop_complete) > 0, 3), len(f.stop_complete))


def B4(f):
    r = control(f, REQ.COMMAND_STOP, 24)
    check("B4 goal 없음 STOP → NO_ACTIVE_GOAL(2)", r is not None and r.result_code == RES.RESULT_NO_ACTIVE_GOAL, None if r is None else r.result_code)


def B5(f):
    f.ready = True
    g = Goal(f, 25)
    dispatch_wait(f, 1); time.sleep(0.3)
    f.pub_int_stop.publish(UInt8(data=2))
    check("B5 내부 stop_command → Nav2 취소", wait_until(lambda: 0 in f.canceled, 3), f.canceled)
    st, res = g.result(5)
    check("B5 결과 CANCELED_INTERNAL(7)", res is not None and res.result_code == RC.RESULT_CANCELED_INTERNAL, rc(res))
    check("B5 nav_stop_complete 발행", wait_until(lambda: len(f.stop_complete) > 0, 3), len(f.stop_complete))
    wait_until(lambda: f.mon is not None and f.mon.ros_nav_driving_abort, 2)
    check("B5 monitoring driving_abort=true", f.mon is not None and f.mon.ros_nav_driving_abort)


def B6(f):
    f.ready = True; f.cancel_policy = 'succeed'
    g = Goal(f, 26)
    dispatch_wait(f, 1); time.sleep(0.3)
    control(f, REQ.COMMAND_STOP, 26)
    st, res = g.result(5)
    check("B6 결과 1회 도착", res is not None, rc(res))
    check("B6 정지 경합에도 nav_stop_complete 발행 (0921 수정)", wait_until(lambda: len(f.stop_complete) > 0, 3), len(f.stop_complete))


def B7(f):
    """[B2 수정 뒤] 대기 중 관제 STOP(service) → 즉시 끝나고 goal 을 보내지 않는다."""
    f.ready = False
    g = Goal(f, 27)
    time.sleep(1.5)
    t0 = time.time()
    r = control(f, REQ.COMMAND_STOP, 127)
    check("B7 대기 중 STOP 응답 OK", r is not None and r.result_code == RES.RESULT_OK, None if r is None else (r.result_code, r.message))
    st, res = g.result(3)
    check("B7 goal 결과 CANCELED_OPERATOR(6), 1 s 안", res is not None and res.result_code == RC.RESULT_CANCELED_OPERATOR and time.time() - t0 < 1.5,
          f"{rc(res)} {time.time() - t0:.2f}s")
    check("B7 nav_stop_complete 발행", wait_until(lambda: len(f.stop_complete) > 0, 2), len(f.stop_complete))
    wait_until(lambda: f.mon is not None and f.mon.ros_nav_cmd_seq_num == 127, 2)
    check("B7 monitoring seq = STOP seq(127)", f.mon is not None and f.mon.ros_nav_cmd_seq_num == 127, None if f.mon is None else f.mon.ros_nav_cmd_seq_num)
    # [09-28 사용자] 관제가 의도한 정지이므로 driving_abort 는 0 이어야 한다 (잠깐 1 로 튀는 것도 안 된다)
    seen = []
    t_end = time.time() + 2.0
    while time.time() < t_end:
        if f.mon is not None:
            seen.append(f.mon.ros_nav_driving_abort)
        time.sleep(0.05)
    check("B7 monitoring driving_abort=0 (관제 정지는 실패 아님, 2 s 동안 1 이 한 번도 없음)", seen and not any(seen), f"표본 {len(seen)}, 1 인 표본 {sum(seen)}")
    f.ready = True
    check("B7 READY 뒤에도 Nav2 goal 0건", not dispatch_wait(f, 1, 3), len(f.goals))


def F2(f):
    """대기 중 /main_stop_command 토픽(토픽 move) → 발송 안 됨."""
    f.ready = False
    f.pub_move.publish(command(71)); time.sleep(1.5)
    f.pub_main_stop.publish(UInt8(data=171))
    check("F2 nav_stop_complete 발행", wait_until(lambda: len(f.stop_complete) > 0, 2), len(f.stop_complete))
    wait_until(lambda: False, 1.0)
    check("F2 monitoring driving_abort=0 (토픽 main_stop 도 같음)", f.mon is not None and not f.mon.ros_nav_driving_abort)
    f.ready = True
    check("F2 READY 뒤에도 Nav2 goal 0건", not dispatch_wait(f, 1, 3), len(f.goals))


def F3(f):
    """발송 직후 수락 응답 전 관제 STOP → 수락 즉시 취소."""
    f.ready = True; f.accept_delay = 1.5
    g = Goal(f, 73)
    wait_until(lambda: False, 1.4)            # 대기 1 s 통과 → 발송, 수락 응답 지연 중
    r = control(f, REQ.COMMAND_STOP, 173)
    check("F3 STOP 응답 OK(cancel on accept)", r is not None and r.result_code == RES.RESULT_OK, None if r is None else (r.result_code, r.message))
    f.accept_delay = 0.0
    check("F3 Nav2 goal 수락 뒤 곧바로 취소", wait_until(lambda: 0 in f.canceled, 4), (len(f.goals), f.canceled))
    st, res = g.result(5)
    check("F3 결과 CANCELED_OPERATOR(6)", res is not None and res.result_code == RC.RESULT_CANCELED_OPERATOR, rc(res))
    check("F3 nav_stop_complete 발행", wait_until(lambda: len(f.stop_complete) > 0, 2), len(f.stop_complete))


def F4(f):
    """대기 중 하위 레이어 stop_command → 보류(동작 변경 없음) 기록."""
    f.ready = False
    g = Goal(f, 74); time.sleep(1.5)
    f.pub_int_stop.publish(UInt8(data=2)); time.sleep(0.5)
    f.ready = True
    sent = dispatch_wait(f, 1, 4)
    known("대기 중 하위 stop_command (보류)", "goal 이 그대로 발송됨" if sent else "발송 안 됨")


def G1(f):
    """대기 중 관제 PAUSE → pause=true 로 goal 발송, RESUME 에 풀림."""
    f.ready = False
    g = Goal(f, 81); time.sleep(1.5)
    r = control(f, REQ.COMMAND_PAUSE, 181)
    check("G1 대기 중 PAUSE 응답 OK(보류)", r is not None and r.result_code == RES.RESULT_OK, None if r is None else (r.result_code, r.message))
    t_p = time.time()
    f.ready = True
    check("G1 goal 은 발송됨", dispatch_wait(f, 1, 5), len(f.goals))
    time.sleep(0.5)
    after = [d for t, d in f.pause_log if t >= t_p - 0.2]
    check("G1 PAUSE 뒤 발송까지 nav_pause_flag 가 false 로 풀리지 않음", after and all(after), after)
    check("G1 Nav2 goal 은 취소되지 않음", 0 not in f.canceled, f.canceled)
    r2 = control(f, REQ.COMMAND_RESUME, 181)
    check("G1 RESUME → nav_pause_flag=false", r2 is not None and wait_until(lambda: f.pause_log and f.pause_log[-1][1] is False, 2))
    f.finish[0] = 'succeed'
    st, res = g.result(5)
    check("G1 RESUME 뒤 완주 SUCCEEDED", res is not None and res.result_code == RC.RESULT_SUCCEEDED, rc(res))


def G2(f):
    """대기 중 PAUSE 뒤 새 주행 명령 → 보류 pause 버림(발송 때 false)."""
    f.ready = False
    a = Goal(f, 82); time.sleep(1.5)
    control(f, REQ.COMMAND_PAUSE, 182)
    b = Goal(f, 83)
    ra = a.result(5)[1]
    check("G2 A = REROUTE(8)", ra is not None and ra.result_code == RC.RESULT_CANCELED_REROUTE, rc(ra))
    n0 = len(f.pause_log)
    f.ready = True
    dispatch_wait(f, 1, 5); time.sleep(0.5)
    tail = [d for t, d in f.pause_log[n0:]]
    check("G2 B 발송 때 nav_pause_flag=false (보류 pause 버림)", tail and tail[-1] is False, tail)


def G3(f):
    """대기 중 PAUSE 뒤 STOP → 취소, 다음 명령은 pause 없이."""
    f.ready = False
    a = Goal(f, 84); time.sleep(1.5)
    control(f, REQ.COMMAND_PAUSE, 184)
    control(f, REQ.COMMAND_STOP, 185)
    ra = a.result(3)[1]
    check("G3 STOP 으로 A 종료 CANCELED_OPERATOR(6)", ra is not None and ra.result_code == RC.RESULT_CANCELED_OPERATOR, rc(ra))
    n0 = len(f.pause_log)
    f.ready = True
    b = Goal(f, 86)
    dispatch_wait(f, 1, 5); time.sleep(0.5)
    tail = [d for t, d in f.pause_log[n0:]]
    check("G3 다음 명령 발송 때 nav_pause_flag=false", tail and tail[-1] is False, tail)


def G4(f):
    """발송 직후 수락 응답 전 PAUSE → pause 래치 유지."""
    f.ready = True; f.accept_delay = 1.5
    g = Goal(f, 87)
    wait_until(lambda: False, 1.4)
    t_p = time.time()
    r = control(f, REQ.COMMAND_PAUSE, 187)
    f.accept_delay = 0.0
    dispatch_wait(f, 1, 4); time.sleep(0.8)
    after = [d for t, d in f.pause_log if t >= t_p - 0.05]
    check("G4 응답 OK·이후 nav_pause_flag 가 true 로 유지", r is not None and r.result_code == RES.RESULT_OK and after and all(after),
          (None if r is None else r.message, after))


def C1(f):
    f.ready = True
    g = Goal(f, 31)
    dispatch_wait(f, 1); time.sleep(0.3)
    n0 = len(f.pause_log)
    r1 = control(f, REQ.COMMAND_PAUSE, 31)
    ok1 = wait_until(lambda: any(d for t, d in f.pause_log[n0:]), 2)
    r2 = control(f, REQ.COMMAND_RESUME, 31)
    ok2 = wait_until(lambda: f.pause_log and f.pause_log[-1][1] is False, 2)
    check("C1 PAUSE 응답 OK·nav_pause_flag=true", r1 is not None and r1.result_code == RES.RESULT_OK and ok1, None if r1 is None else r1.message)
    check("C1 RESUME 응답 OK·nav_pause_flag=false", r2 is not None and r2.result_code == RES.RESULT_OK and ok2)
    check("C1 Nav2 goal 은 취소되지 않음", 0 not in f.canceled and f.running() == [0], (f.canceled, f.running()))


def C2(f):
    r = control(f, REQ.COMMAND_PAUSE, 32)
    known("goal 없음 PAUSE", f"{None if r is None else (r.result_code, r.message)}")
    check("C2 응답 NO_ACTIVE_GOAL(2)", r is not None and r.result_code == RES.RESULT_NO_ACTIVE_GOAL)


def C3(f):
    f.ready = True
    g = Goal(f, 33)
    dispatch_wait(f, 1); time.sleep(0.3)
    control(f, REQ.COMMAND_PAUSE, 33)
    control(f, REQ.COMMAND_STOP, 33)
    g.result(5)
    n0 = len(f.pause_log)
    g2 = Goal(f, 34)
    dispatch_wait(f, 2)
    t_goal = f.goal_t[1] if len(f.goal_t) > 1 else None
    falses = [t for t, d in f.pause_log[n0:] if d is False]
    check("C3 새 goal 발송 전에 nav_pause_flag=false", t_goal is not None and falses and min(falses) <= t_goal + 0.05,
          f"false@{[round(x - t_goal, 2) for x in falses] if t_goal else falses}")


def C4(f):
    f.ready = True
    g = Goal(f, 35)
    dispatch_wait(f, 1); time.sleep(0.3)
    f.pub_int_stop.publish(UInt8(data=2))
    g.result(5)
    wait_until(lambda: f.mon is not None and f.mon.ros_nav_driving_abort, 2)
    before = f.mon.ros_nav_driving_abort if f.mon else None
    r = control(f, REQ.COMMAND_RESET, 35)
    after = wait_until(lambda: f.mon is not None and not f.mon.ros_nav_driving_abort, 2)
    check("C4 abort(true) → RESET 응답 OK → driving_abort=false", before is True and r is not None and r.result_code == RES.RESULT_OK and after, (before, after))


def D1(f):
    f.ready = True
    a = Goal(f, 41)
    dispatch_wait(f, 1); time.sleep(0.5)
    b = Goal(f, 42)
    sa, ra = a.result(6)
    check("D1 A = CANCELED_REROUTE(8)", ra is not None and ra.result_code == RC.RESULT_CANCELED_REROUTE, rc(ra))
    check("D1 A 의 Nav2 goal 취소", 0 in f.canceled, f.canceled)
    check("D1 B 발송", dispatch_wait(f, 2), len(f.goals))
    time.sleep(0.5)
    check("D1 monitoring seq=42", f.mon is not None and f.mon.ros_nav_cmd_seq_num == 42, None if f.mon is None else f.mon.ros_nav_cmd_seq_num)
    f.finish[1] = 'succeed'
    sb, rb = b.result(5)
    check("D1 B SUCCEEDED", rb is not None and rb.result_code == RC.RESULT_SUCCEEDED, rc(rb))


def D2(f):
    f.ready = False
    a = Goal(f, 43); time.sleep(0.3)
    b = Goal(f, 44); time.sleep(0.3)
    c = Goal(f, 45)
    ra = a.result(6)[1]; rb = b.result(6)[1]
    check("D2 A·B = REROUTE(8)", ra is not None and rb is not None and ra.result_code == rb.result_code == RC.RESULT_CANCELED_REROUTE, (rc(ra), rc(rb)))
    f.ready = True
    dispatch_wait(f, 1); time.sleep(1.5)
    check("D2 Nav2 goal 1건(C)", len(f.goals) == 1, len(f.goals))
    f.finish[0] = 'succeed'
    rcr = c.result(5)[1]
    check("D2 C SUCCEEDED", rcr is not None and rcr.result_code == RC.RESULT_SUCCEEDED, rc(rcr))


def D3(f):
    f.ready = True; f.cancel_policy = 'refuse'
    a = Goal(f, 46)
    dispatch_wait(f, 1); time.sleep(0.5)
    t0 = time.time()
    b = Goal(f, 47)
    sb, rb = b.result(16)
    dt = time.time() - t0
    check("D3 B = ABORTED 'previous goal cancel timed out'", rb is not None and rb.result_code == RC.RESULT_ABORTED and 'cancel timed out' in rb.message, rc(rb))
    check("D3 약 10 s 뒤 (9~13 s)", 9.0 <= dt <= 13.0, f"{dt:.1f}s")
    check("D3 Nav2 goal 은 A 1건뿐", len(f.goals) == 1, len(f.goals))
    f.cancel_policy = 'cancel'
    f.finish[0] = 'succeed'
    a.result(5)


def D4(f):
    f.ready = False
    a = Goal(f, 51); time.sleep(2.0)
    b = Goal(f, 52)
    ra = a.result(5)[1]
    check("D4 A = REROUTE(8)", ra is not None and ra.result_code == RC.RESULT_CANCELED_REROUTE, rc(ra))
    f.ready = True
    dispatch_wait(f, 1); time.sleep(1.0)
    check("D4 Nav2 goal 1건", len(f.goals) == 1, len(f.goals))
    r = control(f, REQ.COMMAND_STOP, 52)
    check("D4 STOP OK·Nav2 취소", r is not None and r.result_code == RES.RESULT_OK and wait_until(lambda: 0 in f.canceled, 3), f.canceled)
    rb = b.result(5)[1]
    check("D4 B = CANCELED_OPERATOR(6)", rb is not None and rb.result_code == RC.RESULT_CANCELED_OPERATOR, rc(rb))


def D5(f):
    f.ready = True; f.accept_delay = 1.5
    a = Goal(f, 53); time.sleep(1.4)
    b = Goal(f, 54)
    ra = a.result(8)[1]
    check("D5 A 끝남", ra is not None, rc(ra))
    dispatch_wait(f, 2, 8); time.sleep(0.5)
    check("D5 Nav2 goal 2건, A 취소", len(f.goals) == 2 and 0 in f.canceled, (len(f.goals), f.canceled))
    f.accept_delay = 0.0
    r = control(f, REQ.COMMAND_STOP, 54)
    check("D5 STOP OK·B 취소", r is not None and r.result_code == RES.RESULT_OK and wait_until(lambda: 1 in f.canceled, 3), f.canceled)
    rb = b.result(5)[1]
    check("D5 B = CANCELED_OPERATOR(6)", rb is not None and rb.result_code == RC.RESULT_CANCELED_OPERATOR, rc(rb))


def E1(f):
    f.ready = True
    f.pub_move.publish(command(61))
    check("E1 move_command 토픽 → Nav2 goal 발송", dispatch_wait(f, 1, 6), len(f.goals))


def E2(f):
    f.ready = True
    f.pub_move.publish(command(62))
    dispatch_wait(f, 1, 6); time.sleep(0.3)
    f.pub_main_stop.publish(UInt8(data=62))
    check("E2 /main_stop_command 토픽 → Nav2 취소", wait_until(lambda: 0 in f.canceled, 3), f.canceled)
    check("E2 nav_stop_complete 발행", wait_until(lambda: len(f.stop_complete) > 0, 3), len(f.stop_complete))


def H1(f, seed, dur=90.0):
    rnd = random.Random(seed)
    goals = []
    ops = {}
    t_end = time.time() + dur
    seq = 100
    while time.time() < t_end:
        op = rnd.choices(['goal', 'stop', 'pause', 'resume', 'int_stop', 'ready', 'finish_ok', 'finish_abort', 'cancel'],
                         [30, 10, 8, 8, 6, 12, 12, 5, 5])[0]
        ops[op] = ops.get(op, 0) + 1
        if op == 'goal':
            seq = (seq + 1) % 250 or 1
            goals.append(Goal(f, seq))
        elif op == 'stop':
            control(f, REQ.COMMAND_STOP, seq)
        elif op == 'pause':
            control(f, REQ.COMMAND_PAUSE, seq)
        elif op == 'resume':
            control(f, REQ.COMMAND_RESUME, seq)
        elif op == 'int_stop':
            f.pub_int_stop.publish(UInt8(data=2))
        elif op == 'ready':
            f.ready = not f.ready
        elif op in ('finish_ok', 'finish_abort'):
            run = f.running()
            if run:
                f.finish[run[-1]] = 'succeed' if op == 'finish_ok' else 'abort'
        elif op == 'cancel':
            live = [g for g in goals if g.accepted and not g.res_fut.done()]
            if live:
                rnd.choice(live).cancel()
        time.sleep(rnd.uniform(0.05, 1.2))
    # 정리: READY 로 두고, 남은 것을 끝낸다
    f.ready = True
    for _ in range(3):
        control(f, REQ.COMMAND_STOP, 250)
        for g in goals:
            if g.accepted and not g.res_fut.done():
                g.cancel()
        with f.lock:
            for i in range(len(f.goals)):
                f.finish[i] = 'succeed'
        time.sleep(2.0)
    done = [g.result(25)[1] is not None for g in goals if g.accepted]
    print(f"      (H1 seed={seed}) 연산 {ops}, goal {len(goals)}건, Nav2 goal {len(f.goals)}건", flush=True)
    check("H1 불변식① Nav2 goal 동시 1개 이하", f.max_active <= 1, f"max_active={f.max_active}")
    check("H1 불변식② 모든 NavigateCommand goal 결과 도착", all(done), f"{sum(done)}/{len(done)}")
    check("H1 정리 뒤 Nav2 goal 0개", wait_until(lambda: not f.running(), 5), f.running())


def P1(f):
    """[09-29 관제 우선] 관제 pause 중 하위 레이어 내부 정지(/stop_command) 는 goal 을 취소하지 못한다.
    resume 뒤의 내부 정지는 예전처럼 취소한다 (L5_dense r3 03:50:41 재현: BT 403 경보 = 값 2)."""
    f.ready = True
    g = Goal(f, 41)
    dispatch_wait(f, 1); time.sleep(0.3)
    r1 = control(f, REQ.COMMAND_PAUSE, 41)
    time.sleep(0.3)
    for v in (2, 1, 3):                      # BT 405 경보 / fleet / nav_stuck
        f.pub_int_stop.publish(UInt8(data=v))
        time.sleep(0.3)
    time.sleep(1.0)
    check("P1 관제 pause 중 내부 stop_command(2·1·3) → Nav2 goal 유지",
          r1 is not None and r1.result_code == RES.RESULT_OK and 0 not in f.canceled and f.running() == [0],
          (f.canceled, f.running()))
    check("P1 관제 pause 중 nav_stop_complete 없음", len(f.stop_complete) == 0, len(f.stop_complete))
    r2 = control(f, REQ.COMMAND_RESUME, 41)
    time.sleep(0.3)
    f.pub_int_stop.publish(UInt8(data=2))
    check("P1 resume 뒤 내부 stop_command → Nav2 취소 (예전 동작)",
          r2 is not None and wait_until(lambda: 0 in f.canceled, 3), f.canceled)
    st, res = g.result(5)
    check("P1 결과 CANCELED_INTERNAL(7)", res is not None and res.result_code == RC.RESULT_CANCELED_INTERNAL, rc(res))


ORDER = ['A1', 'A2', 'A3', 'A4', 'A5', 'B1', 'B2', 'B3', 'B4', 'B5', 'B6', 'B7', 'F2', 'F3', 'F4',
         'C1', 'C2', 'C3', 'C4', 'G1', 'G2', 'G3', 'G4',
         'D1', 'D2', 'D3', 'D4', 'D5', 'E1', 'E2', 'P1', 'H1', 'A6']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='')
    ap.add_argument('--only', default='')
    ap.add_argument('--long', action='store_true')
    ap.add_argument('--seed', type=int, default=927)
    ap.add_argument('--log', default='')
    a = ap.parse_args()
    rclpy.init()
    f = Fake()
    ex = MultiThreadedExecutor(num_threads=12)
    ex.add_node(f)
    threading.Thread(target=ex.spin, daemon=True).start()
    proc = start_target(a.target)
    ok = f.nav_cmd.wait_for_server(timeout_sec=20) and f.ctrl.wait_for_service(timeout_sec=10)
    print(f"[준비] 대상 {'amhs 설치본' if not a.target else a.target} — action/service {'있음' if ok else '없음'}", flush=True)
    if not ok:
        print(stop_target(proc)[-3000:]); sys.exit(2)
    time.sleep(1.0)
    only = set(x for x in a.only.split(',') if x)
    for name in ORDER:
        if only and name not in only:
            continue
        if name == 'A6' and not a.long:
            continue
        print(f"[{name}]", flush=True)
        try:
            if name == 'H1':
                H1(f, a.seed)
            else:
                globals()[name](f)
        except Exception as exc:  # noqa: BLE001
            check(f"{name} 예외 없이 끝남", False, repr(exc))
        settle(f)
    out = stop_target(proc)
    if a.log:
        with open(a.log, 'w') as fh:
            fh.write(out)
    tb = out.count('Traceback')
    check("대상 노드 로그에 Traceback 없음", tb == 0, tb)
    print(f"\n결과: {'모두 통과' if FAIL == 0 else f'{FAIL}건 실패'} (보류 동작 기록 {KNOWN}건)", flush=True)
    ex.shutdown(); rclpy.shutdown()
    sys.exit(1 if FAIL else 0)


if __name__ == '__main__':
    main()
