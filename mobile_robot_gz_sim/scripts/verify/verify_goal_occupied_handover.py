#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""goal_occupied -> last_goal_occupied 전이 인계를 확정한다.

두 조건이 시간적으로 겹쳐야만 타는 경로라 sim 에서는 재현이 운에 맡겨진다
(2026-09-16 실측: SM 이 +80.3s 에 끝나고 last=True 가 +97.0s 에 와서 17초 차이로 빗나감).
여기서는 플래그를 직접 주입해 겹치게 만든다.

  1) is_goal_occupied=True, is_last_goal_occupied=False  -> goal_occupied SM 잠금
  2) 잠금 중(25초 타임아웃 전)에 is_last_goal_occupied=True 로 전환
  3) 인계가 일어나 last_goal 분기가 맡아야 한다

예전에는 :548 의 진입 조건에 is_processing_goal_occupied_pause is False 가 있어
넘어가지 못하고 25초 replan 사이클에 갇혔다(livelock).

    ROS_DOMAIN_ID=79 python3 verify_goal_occupied_handover.py
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy,
                       QoSDurabilityPolicy)
from rcl_interfaces.msg import Log
from std_msgs.msg import Bool, String, UInt8
from robot_interfaces.msg import (PathStaticCollisionInfo, PathAgentCollisionInfo,
                                  MultiAgentInfoArray)

WS = os.environ.get("MY_WS_DIR", _SP.WS + "")
MODULE = os.path.join(
    WS, "src/amhs/software/multi_agent_behavior/multi_agent_behavior/"
        "fleet_decision_node.py")


class H(Node):
    def __init__(self):
        super().__init__("handover_harness")
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.p_status = self.create_publisher(String, "/robot_status", 10)
        self.p_static = self.create_publisher(
            PathStaticCollisionInfo, "/path_static_collision_info", 10)
        self.p_col = self.create_publisher(
            PathAgentCollisionInfo, "/path_agent_collision_info", 10)
        self.p_agents = self.create_publisher(
            MultiAgentInfoArray, "/multi_agent_infos", 10)

        self._lock = threading.Lock()
        self.ev = []            # (t, kind, value)
        self.create_subscription(Bool, "/controller_pause_flag",
                                 lambda m: self._e("pause", bool(m.data)), latched)
        self.create_subscription(String, "/decision_state",
                                 lambda m: self._e("state", m.data), 10)
        self.create_subscription(UInt8, "/stop_command",
                                 lambda m: self._e("stop", int(m.data)), 10)
        self.create_subscription(Bool, "/remove_passed_goals",
                                 lambda m: self._e("rmv_passed", bool(m.data)), latched)
        self.create_subscription(Bool, "/remove_first_goals",
                                 lambda m: self._e("rmv_first", bool(m.data)), latched)
        self.create_subscription(Log, "/rosout", self._rosout, 100)

        self.goal_occ = False
        self.last_goal_occ = False
        self.create_timer(0.1, self._tick)

    def _e(self, kind, value):
        with self._lock:
            self.ev.append((time.time(), kind, value))

    def _rosout(self, m):
        for pat, key in (("인계한다", "handover"),
                         ("last Goal is occupied. Forcing Pause", "last_lock"),
                         ("Goal is occupied. Forcing Pause", "goal_lock"),
                         ("Goal Occupied detected timeout", "goal_timeout")):
            if pat in m.msg:
                self._e("log:" + key, m.msg[:150])
                return

    def since(self, t0):
        with self._lock:
            return [e for e in self.ev if e[0] >= t0]

    def _tick(self):
        now = self.get_clock().now().to_msg()
        s = String(); s.data = "DRIVING"; self.p_status.publish(s)

        m = PathStaticCollisionInfo()
        m.header.stamp = now; m.header.frame_id = "map"
        m.replan_request = False
        m.is_goal_occupied = self.goal_occ
        m.is_last_goal_occupied = self.last_goal_occ
        m.is_status_ready = True
        self.p_static.publish(m)

        c = PathAgentCollisionInfo()
        c.header.stamp = now; c.header.frame_id = "map"
        c.note = ["non_collision"]; c.is_status_ready = True
        self.p_col.publish(c)

        a = MultiAgentInfoArray()
        a.header.stamp = now; a.header.frame_id = "map"
        self.p_agents.publish(a)


def first(evs, kind, pred=lambda v: True):
    for t, k, v in evs:
        if k == kind and pred(v):
            return t, v
    return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--switch-at", type=float, default=8.0,
                    help="SM 잠금 후 몇 초에 last_goal_occupied 로 전환할지 "
                         "(goal_occupied 25초 타임아웃 전이어야 한다)")
    a = ap.parse_args()

    left = [ln for ln in subprocess.run(
                ["pgrep", "-a", "-f", "fleet_decision_node"],
                capture_output=True, text=True).stdout.splitlines()
            if MODULE in ln]
    if left:
        print(f"이미 떠 있는 fleet_decision 이 {len(left)}개 있다. 먼저 정리할 것.")
        return 2

    cmd = [sys.executable, MODULE, "--ros-args",
           "-r", "__node:=fleet_decision_node",
           "-p", "my_machine_id:=2",
           "-p", "enable_goal_occupied_handling:=true",
           "-p", "goal_occupied_timeout_sec:=100.0",
           "-p", "replan_clear_timeout_sec:=2.0"]
    log = open("/tmp/fd_handover.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)

    rclpy.init(); h = H()
    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(h); threading.Thread(target=exe.spin, daemon=True).start()

    res = []
    try:
        time.sleep(4.0)
        t0 = time.time()

        print(f"\n[1] is_goal_occupied=True, last=False  -> goal_occupied SM 잠금")
        h.goal_occ, h.last_goal_occ = True, False
        time.sleep(3.0)
        t_lock, _ = first(h.since(t0), "log:goal_lock")
        res.append(("goal_occupied SM 이 잠긴다", t_lock is not None))
        print(f"    잠금 로그: {'있음' if t_lock else '없음'}")

        print(f"[2] {a.switch_at:.0f}초에 last_goal_occupied=True 로 전환 (잠금 중)")
        time.sleep(max(0.0, a.switch_at - 3.0))
        t_sw = time.time()
        h.last_goal_occ = True

        time.sleep(4.0)
        evs = h.since(t_sw)
        t_ho, msg_ho = first(evs, "log:handover")
        res.append(("인계 로그가 뜬다", t_ho is not None))
        print(f"    인계 로그: {msg_ho[:110] if msg_ho else '없음'}")

        t_last, _ = first(evs, "log:last_lock")
        res.append(("last_goal 분기가 인계받아 잠근다", t_last is not None))
        print(f"    last_goal 잠금: {'있음' if t_last else '없음'}"
              + (f" (+{t_last-t_sw:.1f}s)" if t_last else ""))

        # 래치 정리 확인
        rmv_false = [v for _, k, v in evs if k in ("rmv_passed", "rmv_first") and v is False]
        res.append(("인계 시 goal 제거 래치가 내려간다", len(rmv_false) >= 2))
        print(f"    remove_* False 발행: {len(rmv_false)}건")

        # 25초 타임아웃(goal_occupied)이 안 떠야 한다 - 인계됐으므로
        time.sleep(20.0)
        t_to, _ = first(h.since(t_sw), "log:goal_timeout")
        res.append(("인계 후 goal_occupied 25초 타임아웃이 안 뜬다", t_to is None))
        print(f"    goal_occupied 타임아웃: {'떴다(NG)' if t_to else '안 뜸'}")

    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=5)
        except Exception:
            try: os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception: pass
        time.sleep(1.0)
        log.close(); h.destroy_node(); rclpy.shutdown()

    print()
    n = sum(1 for _, ok in res if ok)
    for name, ok in res:
        print(f"  [{'OK' if ok else 'NG'}] {name}")
    print(f"\n  {n}/{len(res)} 통과")
    return 0 if n == len(res) else 1


if __name__ == "__main__":
    sys.exit(main())
