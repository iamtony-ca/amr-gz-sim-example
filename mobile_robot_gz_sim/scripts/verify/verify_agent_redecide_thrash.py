#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""재평가 도입의 부작용(결정 진동)을 확인한다.

"대상이 바뀌면 재평가" 를 넣으면, 막는 로봇이 빠르게 번갈아 잡힐 때
매번 Phase 0 로 되돌아가 대기 시간이 영영 쌓이지 않을 수 있다.
그러면 pause 만 계속 쏘고 아무 진전이 없다.

두 대가 번갈아 대상으로 잡히는 상황을 만들어, 정해진 시간 안에
시퀀스가 끝나는지(resume 이 나오는지) 본다.

    ROS_DOMAIN_ID=79 python3 verify_agent_redecide_thrash.py [--module PATH] [--period 0.3]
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
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, String
from robot_interfaces.msg import (PathAgentCollisionInfo, PathStaticCollisionInfo,
                                  MultiAgentInfoArray, MultiAgentInfo, AgentStatus)

WS = os.environ.get("MY_WS_DIR", _SP.WS + "")
DEFAULT_MODULE = os.path.join(
    WS, "src/amhs/software/multi_agent_behavior/multi_agent_behavior/"
        "fleet_decision_node.py")
MY_ID, A_ID, B_ID = 5, 7, 9      # 둘 다 my_id 보다 커서 같은 결정(TYPE_10, 2s)이 나온다


def mkpath(node, pts):
    p = Path(); p.header.frame_id = "map"
    p.header.stamp = node.get_clock().now().to_msg()
    for x, y in pts:
        ps = PoseStamped(); ps.header.frame_id = "map"
        ps.pose.position.x = float(x); ps.pose.position.y = float(y)
        ps.pose.orientation.w = 1.0
        p.poses.append(ps)
    return p


class H(Node):
    def __init__(self):
        super().__init__("thrash_harness")
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.p_status = self.create_publisher(String, "/robot_status", 10)
        self.p_agents = self.create_publisher(MultiAgentInfoArray, "/multi_agent_infos", 10)
        self.p_col = self.create_publisher(PathAgentCollisionInfo, "/path_agent_collision_info", 10)
        self.p_static = self.create_publisher(PathStaticCollisionInfo, "/path_static_collision_info", 10)
        self._lock = threading.Lock()
        self.pause_ev, self.state_ev = [], []
        self.create_subscription(Bool, "/controller_pause_flag",
                                 lambda m: self._p(bool(m.data)), latched)
        self.create_subscription(String, "/decision_state",
                                 lambda m: self._st(m.data), 10)
        self.alternate = False
        self.period = 0.3
        self.target = None
        self._rr = 0
        self._t_swap = time.time()
        self.create_timer(0.1, self._tick)

    def _p(self, v):
        with self._lock: self.pause_ev.append((time.time(), v))
    def _st(self, v):
        with self._lock: self.state_ev.append((time.time(), v))
    def clear(self):
        with self._lock: self.pause_ev.clear(); self.state_ev.clear()
    def snap(self):
        with self._lock: return list(self.pause_ev), list(self.state_ev)

    def _tick(self):
        now = self.get_clock().now().to_msg()
        m = String(); m.data = "DRIVING"; self.p_status.publish(m)
        st = PathStaticCollisionInfo()
        st.header.stamp = now; st.header.frame_id = "map"; st.is_status_ready = True
        self.p_static.publish(st)

        mid = [MY_ID, A_ID, B_ID][self._rr % 3]; self._rr += 1
        arr = MultiAgentInfoArray(); arr.header.stamp = now; arr.header.frame_id = "map"
        a = MultiAgentInfo()
        a.header.stamp = now; a.header.frame_id = "map"
        a.machine_id = mid; a.type_id = "AMR_MANIPULATOR_2P_TRAY"
        a.mode = "auto"; a.reroute = False
        a.status = AgentStatus(phase=AgentStatus.STATUS_MOVING)
        a.current_twist.linear.x = 0.3
        a.truncated_path = (mkpath(self, [(0, 0), (3, 0)]) if mid == MY_ID
                            else mkpath(self, [(5, 0), (2, 0)]))
        a.current_pose.header.frame_id = "map"
        a.current_pose.pose.orientation.w = 1.0
        arr.agents.append(a)
        self.p_agents.publish(arr)

        if self.alternate and time.time() - self._t_swap >= self.period:
            self._t_swap = time.time()
            self.target = B_ID if self.target == A_ID else A_ID

        c = PathAgentCollisionInfo()
        c.header.stamp = now; c.header.frame_id = "map"; c.is_status_ready = True
        if self.target is None:
            c.note = ["non_collision"]
        else:
            c.machine_id = [self.target]; c.type_id = ["AMR_MANIPULATOR_2P_TRAY"]
            c.x = [1.0]; c.y = [0.0]; c.ttc_first = [2.0]
            c.note = ["agent footprint overlap"]
        self.p_col.publish(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--module", default=DEFAULT_MODULE)
    ap.add_argument("--period", type=float, default=0.3,
                    help="대상이 번갈아 바뀌는 주기(초)")
    ap.add_argument("--budget", type=float, default=25.0)
    a = ap.parse_args()

    src = open(a.module, encoding="utf-8").read()
    has_fix = "_locked_target_id" in src
    print(f"대상 모듈: {a.module}\n재평가 수정 적용: {has_fix}\n"
          f"대상 교대 주기: {a.period}s (기대 대기 2.0s + 안정화 1.5s)")

    cmd = [sys.executable, a.module, "--ros-args",
           "-r", "__node:=fleet_decision_node",
           "-p", f"my_machine_id:={MY_ID}",
           "-p", "use_reroute:=true",
           "-p", "wait_detect_amr_sec:=2.0",
           "-p", "wait_other_amr_long_sec:=20.0",
           "-p", "agent_wait_before_resume:=3.0"]
    if has_fix:
        cmd += ["-p", "agent_cache_ttl_sec:=5.0"]
    log = open("/tmp/fd_thrash.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)

    rclpy.init(); h = H(); h.period = a.period
    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(h); threading.Thread(target=exe.spin, daemon=True).start()

    try:
        time.sleep(5.0)
        h.clear()
        t0 = time.time()
        h.target = A_ID
        h.alternate = True

        resumed_at = None
        while time.time() - t0 < a.budget:
            pe, _ = h.snap()
            for t, v in pe:
                if v is False and t > t0 + 0.5:
                    resumed_at = t - t0
                    break
            if resumed_at:
                break
            time.sleep(0.05)

        h.alternate = False
        h.target = None
        pe, se = h.snap()
        n_pause_true = sum(1 for _, v in pe if v is True)
        n_lock = sum(1 for _, v in se if "PAUSE" in v)
        time.sleep(0.5)
    finally:
        proc.terminate()
        try: proc.wait(timeout=5)
        except subprocess.TimeoutExpired: proc.kill()
        log.close(); h.destroy_node(); rclpy.shutdown()

    txt = open("/tmp/fd_thrash.log", encoding="utf-8").read()
    n_redecide = txt.count("잠금 대상 변경")

    print(f"\n  pause(True) 발행  : {n_pause_true}회")
    print(f"  시퀀스 잠금       : {n_lock}회")
    print(f"  재평가 트리거     : {n_redecide}회")
    print(f"  resume 까지       : "
          + (f"{resumed_at:.2f}s" if resumed_at else f"{a.budget:.0f}s 안에 없음"))

    ok = resumed_at is not None
    print("\n  [{}] 대상이 계속 바뀌어도 시퀀스가 끝난다"
          .format("OK" if ok else "NG"))
    if not ok:
        print("       -> 진동: 재평가가 대기 시간을 계속 리셋해 진전이 없다")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
