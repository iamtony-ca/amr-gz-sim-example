#!/usr/bin/env python3
"""[09-27] B1 검증 — navigation_manager action 방식에서 겹친 주행 명령이 동시에 돌지 않는가.

가짜 Nav2(navigate_through_poses action, costmap clear 서비스 2개)와 조건 토픽(/robot_status,
/path_static_collision_info, /path_agent_collision_info)을 띄우고, 시험 대상 navigation_manager 를
하위 프로세스로 띄운다.

    ROS_DOMAIN_ID=98 python3 test_b1_navigation_manager.py            # amhs 설치본 (use_command_services=true)
    ROS_DOMAIN_ID=98 python3 test_b1_navigation_manager.py --target <모듈.py>   # 다른 사본 (예: B1 수정 전)

시나리오
  S1 대기 중 겹침  : A 가 목표 점유 대기 중 B 도착 → A 는 REROUTE(8) 로 끝나고, B 만 Nav2 로 1건 발송,
                     B 주행 중 STOP(service) → Nav2 goal 취소가 실제로 도착, B 결과 CANCELED_OPERATOR(6)
  S2 응답 대기 중 겹침: A 가 Nav2 로 발송됐고 수락 응답이 늦는(1.5 s) 사이에 B 도착 → A 의 Nav2 goal 이 취소되고
                     B 가 발송, 이후 STOP 이 B 의 Nav2 goal 을 취소한다 (STOP 이 NO_ACTIVE_GOAL 이 아님)
  S3 회귀        : 단독 주행 → Nav2 성공 → 결과 SUCCEEDED(0)
  S4 토픽 방식 선택: use_command_services=false 로 띄우면 action 서버가 없다 (기존 토픽 방식)
"""
import argparse
import os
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
from geometry_msgs.msg import Pose
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import String
from robot_interfaces.msg import PathAgentCollisionInfo, PathStaticCollisionInfo
from navigation_command_msgs.action import NavigateCommand
from navigation_command_msgs.msg import NavigationCommand
from navigation_command_msgs.srv import NavigationControl

FAIL = 0


def check(name, cond, detail=""):
    global FAIL
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}", flush=True)
    if not cond:
        FAIL += 1


class Fake(Node):
    def __init__(self):
        super().__init__('b1_fake_nav2')
        cg = ReentrantCallbackGroup()
        self.goals = []            # [(t, seq_tag, handle_ref)]
        self.canceled = []         # 취소 요청 도착 순서 (goal index)
        self.accept_delay = 0.0
        self.finish = {}           # idx -> 'succeed'
        self.lock = threading.Lock()
        self.create_service(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap', lambda rq, rs: rs, callback_group=cg)
        self.create_service(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap', lambda rq, rs: rs, callback_group=cg)
        self.nav2 = ActionServer(self, NavigateThroughPoses, 'navigate_through_poses',
                                 goal_callback=self._goal_cb, cancel_callback=self._cancel_cb,
                                 execute_callback=self._exec_cb, callback_group=cg)
        self.pub_status = self.create_publisher(String, '/robot_status', 10)
        self.pub_static = self.create_publisher(PathStaticCollisionInfo, '/path_static_collision_info', 10)
        self.pub_agent = self.create_publisher(PathAgentCollisionInfo, '/path_agent_collision_info', 10)
        self.ready = False
        self.create_timer(0.1, self._pub_conditions, callback_group=cg)
        self.nav_cmd = ActionClient(self, NavigateCommand, 'navigate_command', callback_group=cg)
        self.ctrl = self.create_client(NavigationControl, 'navigation_control', callback_group=cg)

    def _pub_conditions(self):
        self.pub_status.publish(String(data='READY' if self.ready else 'IDLE'))
        s = PathStaticCollisionInfo(); s.is_status_ready = True
        a = PathAgentCollisionInfo(); a.is_status_ready = True
        self.pub_static.publish(s); self.pub_agent.publish(a)

    def _goal_cb(self, req):
        time.sleep(self.accept_delay)          # 수락 응답 지연 (S2)
        return GoalResponse.ACCEPT

    def _cancel_cb(self, gh):
        with self.lock:
            for i, (_, h) in enumerate(self.goals):
                if h is gh:
                    self.canceled.append(i)
        return CancelResponse.ACCEPT

    def _exec_cb(self, gh):
        with self.lock:
            idx = len(self.goals)
            self.goals.append((time.time(), gh))
        while rclpy.ok():
            if gh.is_cancel_requested:
                gh.canceled()
                return NavigateThroughPoses.Result()
            if self.finish.get(idx) == 'succeed':
                gh.succeed()
                return NavigateThroughPoses.Result()
            time.sleep(0.05)
        return NavigateThroughPoses.Result()


def command(seq):
    c = NavigationCommand()
    c.goal_cnt = 1
    c.cmd_seq_num = seq
    p = Pose(); p.position.x = 1.0 + seq; p.orientation.w = 1.0
    c.goal_poses = [p]
    c.from_node_id = [1]
    c.to_node_id = [2]
    return c


def send(fake, seq):
    g = NavigateCommand.Goal(); g.command = command(seq)
    fut = fake.nav_cmd.send_goal_async(g)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < 5:
        time.sleep(0.02)
    gh = fut.result()
    return gh, gh.get_result_async()


def wait_result(fut, timeout):
    t0 = time.time()
    while not fut.done() and time.time() - t0 < timeout:
        time.sleep(0.05)
    return fut.result().result if fut.done() else None


def control(fake, cmd, seq):
    rq = NavigationControl.Request(); rq.command = cmd; rq.cmd_seq_num = seq
    fut = fake.ctrl.call_async(rq)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < 5:
        time.sleep(0.02)
    return fut.result() if fut.done() else None


def start_target(target, use_cmd):
    env = dict(os.environ)
    ros_args = ['--ros-args', '-p', f'use_command_services:={"true" if use_cmd else "false"}',
                '-r', '__node:=navigation_manager_node']
    if target:
        cmd = [sys.executable, target] + ros_args
    else:
        cmd = ['ros2', 'run', 'navigation_manager', 'navigation_manager_node'] + ros_args
    # 출력은 파일로 (PIPE 를 읽지 않으면 64 KB 에서 노드가 멈춘다)
    fh = open('/tmp/b1_target.log', 'w')
    p = subprocess.Popen(cmd, env=env, stdout=fh, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid)
    p._fh = fh
    return p


def stop_target(p):
    try:
        os.killpg(os.getpgid(p.pid), signal.SIGINT)
        p.wait(timeout=10)
    except Exception:  # noqa: BLE001
        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
    p._fh.close()
    with open('/tmp/b1_target.log') as fh:
        return fh.read()


def reset_fake(fake):
    with fake.lock:
        fake.goals.clear(); fake.canceled.clear(); fake.finish.clear()
    fake.accept_delay = 0.0
    fake.ready = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='')
    ap.add_argument('--log', default='')
    a = ap.parse_args()
    rclpy.init()
    fake = Fake()
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(fake)
    threading.Thread(target=ex.spin, daemon=True).start()

    proc = start_target(a.target, True)
    ok = fake.nav_cmd.wait_for_server(timeout_sec=20) and fake.ctrl.wait_for_service(timeout_sec=10)
    print(f"[준비] 대상 {'설치본' if not a.target else a.target}, action/service 서버 {'있음' if ok else '없음'}", flush=True)
    if not ok:
        print(stop_target(proc)[-2000:]); sys.exit(2)
    time.sleep(1.0)

    RC = NavigateCommand.Result
    # ---------------- S1 ----------------
    print("[S1] 대기 중 겹침", flush=True)
    reset_fake(fake)
    ghA, rA = send(fake, 11)
    time.sleep(2.0)                                   # A 는 IDLE 이라 목표 점유 대기 중
    ghB, rB = send(fake, 12)
    resA = wait_result(rA, 5.0)
    check("A 가 5 s 안에 끝남", resA is not None)
    check("A 결과 = CANCELED_REROUTE(8)", resA is not None and resA.result_code == RC.RESULT_CANCELED_REROUTE,
          f"{None if resA is None else (resA.result_code, resA.message)}")
    check("A 가 끝난 시점까지 Nav2 goal 0건", len(fake.goals) == 0, f"{len(fake.goals)}")
    fake.ready = True
    t0 = time.time()
    while len(fake.goals) < 1 and time.time() - t0 < 6:
        time.sleep(0.05)
    time.sleep(1.0)
    check("READY 뒤 Nav2 goal 정확히 1건(B)", len(fake.goals) == 1, f"{len(fake.goals)}")
    r = control(fake, NavigationControl.Request.COMMAND_STOP, 12)
    check("B 주행 중 STOP → 수락(OK)", r is not None and r.result_code == NavigationControl.Response.RESULT_OK,
          f"{None if r is None else (r.result_code, r.message)}")
    t0 = time.time()
    while 0 not in fake.canceled and time.time() - t0 < 3:
        time.sleep(0.05)
    check("Nav2 에 B 취소 도착", 0 in fake.canceled, f"{fake.canceled}")
    resB = wait_result(rB, 5.0)
    check("B 결과 = CANCELED_OPERATOR(6)", resB is not None and resB.result_code == RC.RESULT_CANCELED_OPERATOR,
          f"{None if resB is None else (resB.result_code, resB.message)}")
    time.sleep(1.0)

    # ---------------- S2 ----------------
    print("[S2] 수락 응답 대기 중 겹침", flush=True)
    reset_fake(fake)
    fake.ready = True
    fake.accept_delay = 1.5
    ghA, rA = send(fake, 21)
    time.sleep(1.4)                                   # A: 대기 1 s 통과 → Nav2 로 발송, 수락 응답 지연 중
    ghB, rB = send(fake, 22)
    resA = wait_result(rA, 8.0)
    check("A 가 끝남", resA is not None, f"{None if resA is None else (resA.result_code, resA.message)}")
    t0 = time.time()
    while len(fake.goals) < 2 and time.time() - t0 < 8:
        time.sleep(0.05)
    time.sleep(0.5)
    check("Nav2 goal 2건(A, B) 이고 A 는 취소됨", len(fake.goals) == 2 and 0 in fake.canceled,
          f"goals={len(fake.goals)} canceled={fake.canceled}")
    fake.accept_delay = 0.0
    r = control(fake, NavigationControl.Request.COMMAND_STOP, 22)
    check("B 주행 중 STOP → 수락(OK, NO_ACTIVE_GOAL 아님)",
          r is not None and r.result_code == NavigationControl.Response.RESULT_OK,
          f"{None if r is None else (r.result_code, r.message)}")
    t0 = time.time()
    while 1 not in fake.canceled and time.time() - t0 < 3:
        time.sleep(0.05)
    check("Nav2 에 B 취소 도착", 1 in fake.canceled, f"{fake.canceled}")
    resB = wait_result(rB, 5.0)
    check("B 결과 = CANCELED_OPERATOR(6)", resB is not None and resB.result_code == RC.RESULT_CANCELED_OPERATOR,
          f"{None if resB is None else (resB.result_code, resB.message)}")
    time.sleep(1.0)

    # ---------------- S3 ----------------
    print("[S3] 단독 주행 회귀", flush=True)
    reset_fake(fake)
    fake.ready = True
    gh, rr = send(fake, 31)
    t0 = time.time()
    while len(fake.goals) < 1 and time.time() - t0 < 6:
        time.sleep(0.05)
    fake.finish[0] = 'succeed'
    res = wait_result(rr, 6.0)
    check("단독 주행 SUCCEEDED(0)", res is not None and res.result_code == RC.RESULT_SUCCEEDED,
          f"{None if res is None else (res.result_code, res.message)}")

    out = stop_target(proc)
    if a.log:
        with open(a.log, 'w') as f:
            f.write(out)

    # ---------------- S4 ----------------
    if not a.target:
        print("[S4] use_command_services=false → 기존 토픽 방식", flush=True)
        proc = start_target('', False)
        time.sleep(6.0)
        names = [n for n, _ in fake.get_node_names_and_namespaces()]
        acts = [n for n, _ in rclpy.action.get_action_server_names_and_types_by_node(fake, 'navigation_manager_node', '/')] \
            if 'navigation_manager_node' in names else None
        out2 = stop_target(proc)
        check("노드 기동", 'navigation_manager_node' in names, f"{names}")
        check("navigate_command action 서버 없음", acts is not None and not any('navigate_command' in x for x in acts), f"{acts}")
        check("기동 로그에 토픽 방식 선택", '기존 토픽 방식' in out2)

    print(f"\n결과: {'모두 통과' if FAIL == 0 else f'{FAIL}건 실패'}", flush=True)
    ex.shutdown()
    rclpy.shutdown()
    sys.exit(1 if FAIL else 0)


if __name__ == '__main__':
    main()
