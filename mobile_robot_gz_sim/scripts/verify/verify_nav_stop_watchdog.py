#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fleet_decision 의 /nav_stop_complete 유실 watchdog 을 검증한다.

fleet_decision_node 를 실제로 띄우고 last-goal-occupied 경로로 몰아
스스로 /stop_command 를 쏘게 만든 다음, /nav_stop_complete 를 **일부러 주지
않는다**. 그 상태에서 노드가 영구히 굳는지, 아니면 watchdog 이 풀어주는지를
관측 가능한 신호(agent 충돌에 대한 pause 발행)로 확인한다.

sim 스택은 필요 없다 - fleet_decision 단독 + 토픽 주입이면 결정적으로 재현된다.

    ROS_DOMAIN_ID=78 python3 verify_nav_stop_watchdog.py
    ROS_DOMAIN_ID=78 python3 verify_nav_stop_watchdog.py --module /tmp/fd_old.py
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import os
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy,
                       QoSDurabilityPolicy)
from std_msgs.msg import Bool, String, UInt8
from robot_interfaces.msg import (PathStaticCollisionInfo, PathAgentCollisionInfo,
                                  MultiAgentInfoArray, MultiAgentInfo)

WS = os.environ.get("MY_WS_DIR", _SP.WS + "")
DEFAULT_MODULE = os.path.join(
    WS, "src/amhs/software/multi_agent_behavior/multi_agent_behavior/"
        "fleet_decision_node.py")

GOAL_OCC_TIMEOUT = 6.0      # 원래 100초. 시험용으로 줄인다.
WD_TIMEOUT = 8.0            # watchdog 타임아웃
MY_ID = 1
OTHER_ID = 3


class Harness(Node):
    def __init__(self):
        super().__init__("watchdog_harness")
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

        self.pub_status = self.create_publisher(String, "/robot_status", 10)
        self.pub_static = self.create_publisher(
            PathStaticCollisionInfo, "/path_static_collision_info", 10)
        self.pub_agent_col = self.create_publisher(
            PathAgentCollisionInfo, "/path_agent_collision_info", 10)
        self.pub_agents = self.create_publisher(
            MultiAgentInfoArray, "/multi_agent_infos", 10)

        self._lock = threading.Lock()
        self.stop_cmds = []          # (t, value)
        self.pause_events = []       # (t, bool)
        self.states = []             # (t, str)

        self.create_subscription(UInt8, "/stop_command", self._on_stop, 10)
        self.create_subscription(Bool, "/controller_pause_flag",
                                 self._on_pause, latched)
        self.create_subscription(String, "/decision_state", self._on_state, 10)

        # 주입 상태
        self.inject_last_goal_occupied = False
        self.inject_agent_collision = False
        self.create_timer(0.1, self._tick)

    # ---- 관측 ----
    def _on_stop(self, msg):
        with self._lock:
            self.stop_cmds.append((time.time(), int(msg.data)))

    def _on_pause(self, msg):
        with self._lock:
            self.pause_events.append((time.time(), bool(msg.data)))

    def _on_state(self, msg):
        with self._lock:
            self.states.append((time.time(), msg.data))

    def snapshot(self):
        with self._lock:
            return (list(self.stop_cmds), list(self.pause_events),
                    list(self.states))

    # ---- 주입 ----
    def _tick(self):
        s = String()
        s.data = "DRIVING"
        self.pub_status.publish(s)

        m = PathStaticCollisionInfo()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.replan_request = False
        m.is_goal_occupied = False
        m.is_last_goal_occupied = self.inject_last_goal_occupied
        self.pub_static.publish(m)

        arr = MultiAgentInfoArray()
        for mid in (MY_ID, OTHER_ID):
            a = MultiAgentInfo()
            a.header.stamp = m.header.stamp
            a.header.frame_id = "map"
            a.machine_id = mid
            a.mode = "auto"
            arr.agents.append(a)
        self.pub_agents.publish(arr)

        c = PathAgentCollisionInfo()
        c.header.stamp = m.header.stamp
        c.header.frame_id = "map"
        if self.inject_agent_collision:
            c.machine_id = [OTHER_ID]
            c.type_id = ["AMR_MANIPULATOR_2P_TRAY"]
            c.x = [1.0]
            c.y = [1.0]
            c.ttc_first = [2.0]
            c.note = ["agent footprint overlap"]
        else:
            c.note = ["non_collision"]
        self.pub_agent_col.publish(c)


def wait_for(pred, timeout, poll=0.1):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(poll)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--module", default=DEFAULT_MODULE)
    args = ap.parse_args()

    has_wd = "nav_stop_complete_timeout_sec" in open(args.module,
                                                     encoding="utf-8").read()
    print(f"대상 모듈: {args.module}")
    print(f"watchdog 파라미터 존재: {has_wd}")

    cmd = [sys.executable, args.module, "--ros-args",
           "-r", "__node:=fleet_decision_node",
           "-p", f"my_machine_id:={MY_ID}",
           "-p", f"goal_occupied_timeout_sec:={GOAL_OCC_TIMEOUT}",
           "-p", "replan_clear_timeout_sec:=2.0",
           "-p", "wait_obstacle_sec:=3.0"]
    if has_wd:
        cmd += ["-p", f"nav_stop_complete_timeout_sec:={WD_TIMEOUT}"]

    log = open("/tmp/fd_watchdog.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)

    rclpy.init()
    h = Harness()
    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(h)
    threading.Thread(target=exe.spin, daemon=True).start()

    results = []

    def check(name, ok, detail=""):
        results.append((ok, name, detail))
        print(f"  [{'OK' if ok else 'NG'}] {name}" + (f"  - {detail}" if detail else ""))

    try:
        time.sleep(4.0)          # 노드 기동 + 토픽 매칭
        h.snapshot()

        print("\n[1] last_goal_occupied 주입 -> pause 발행되는가")
        h.inject_last_goal_occupied = True
        got = wait_for(lambda: any(v for _, v in h.snapshot()[1]), 6.0)
        check("last_goal_occupied 에 pause(True) 로 반응", got)

        print(f"\n[2] {GOAL_OCC_TIMEOUT}s 타임아웃 -> /stop_command 발행되는가")
        got = wait_for(lambda: any(v == 1 for _, v in h.snapshot()[0]),
                       GOAL_OCC_TIMEOUT + 6.0)
        check("goal-occupied 타임아웃에 STOP(1) 발행", got)
        t_stop = time.time()

        print("\n[3] /nav_stop_complete 를 주지 않는다 -> 조정이 죽는가")
        h.inject_last_goal_occupied = False
        time.sleep(2.0)
        h.inject_agent_collision = True     # 새 충돌을 넣어본다
        n_pause_before = len(h.snapshot()[1])

        # watchdog 이 없으면 여기서 영원히 무반응이어야 한다
        deaf = not wait_for(
            lambda: len(h.snapshot()[1]) > n_pause_before, 4.0)
        check("통지 전에는 새 충돌에 무반응 (정지 시퀀스 우선)", deaf,
              "무반응 확인" if deaf else "반응해버림")

        print(f"\n[4] watchdog: {WD_TIMEOUT}s 뒤 조정이 살아나는가")
        recovered = wait_for(
            lambda: len(h.snapshot()[1]) > n_pause_before,
            WD_TIMEOUT + 10.0)
        dt = time.time() - t_stop
        check("새 agent 충돌에 다시 pause 로 반응", recovered,
              f"STOP 이후 {dt:.1f}s")

        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        log.close()

        txt = open("/tmp/fd_watchdog.log", encoding="utf-8").read()
        wd_fired = "[watchdog]" in txt
        check("watchdog 로그(error)가 남았는가", wd_fired == has_wd,
              f"로그 {'있음' if wd_fired else '없음'}")

    finally:
        try:
            proc.kill()
        except Exception:
            pass
        h.destroy_node()
        rclpy.shutdown()

    npass = sum(1 for ok, _, _ in results if ok)
    print(f"\n{npass}/{len(results)} 통과")
    return 0 if npass == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
