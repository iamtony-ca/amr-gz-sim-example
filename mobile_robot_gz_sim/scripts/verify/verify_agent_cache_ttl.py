#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""이웃 캐시 병합 수정의 안전장치(TTL 만료)를 검증한다.

on_agents 를 '교체'에서 '병합'으로 바꾸면 떠난 이웃이 캐시에 영원히 남을 수
있다. 그러면 관제 링크가 끊겨도 몇 분 전 자세/경로로 판단하게 된다(B-5).
그래서 TTL 만료를 같이 넣었는데, 그게 실제로 도는지 본다.

  T1. 이웃 2대를 발행하다 1대를 끊으면 TTL 후 캐시에서 빠지는가
  T2. 빠진 이웃과의 충돌은 보수적으로 TYPE_11(일반 장애물)로 떨어지는가
  T3. 계속 발행 중인 이웃은 남아서 정상 결정(TYPE_9/10)이 나오는가

    ROS_DOMAIN_ID=79 python3 verify_agent_cache_ttl.py [--module PATH]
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

MY_ID, KEEP_ID, DROP_ID = 5, 2, 9
TTL = 3.0


def mkpath(node, pts):
    p = Path()
    p.header.frame_id = "map"
    p.header.stamp = node.get_clock().now().to_msg()
    for x, y in pts:
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.w = 1.0
        p.poses.append(ps)
    return p


class H(Node):
    def __init__(self):
        super().__init__("cache_ttl_harness")
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.p_status = self.create_publisher(String, "/robot_status", 10)
        self.p_agents = self.create_publisher(MultiAgentInfoArray, "/multi_agent_infos", 10)
        self.p_col = self.create_publisher(PathAgentCollisionInfo, "/path_agent_collision_info", 10)
        self.p_static = self.create_publisher(PathStaticCollisionInfo, "/path_static_collision_info", 10)
        self._lock = threading.Lock()
        self.states = []
        self.create_subscription(String, "/decision_state",
                                 lambda m: self._s(m.data), 10)
        self.create_subscription(Bool, "/controller_pause_flag", lambda m: None, latched)
        self.publish_ids = [MY_ID, KEEP_ID, DROP_ID]
        self.target = None
        self._rr = 0
        self.create_timer(0.1, self._tick)

    def _s(self, v):
        with self._lock:
            self.states.append((time.time(), v))

    def clear(self):
        with self._lock:
            self.states.clear()

    def last_pause_state(self, since):
        with self._lock:
            for t, v in self.states:
                if t >= since and "PAUSE" in v:
                    return v
        return None

    def _tick(self):
        now = self.get_clock().now().to_msg()
        m = String(); m.data = "DRIVING"; self.p_status.publish(m)
        st = PathStaticCollisionInfo()
        st.header.stamp = now; st.header.frame_id = "map"; st.is_status_ready = True
        self.p_static.publish(st)

        if self.publish_ids:          # winros_bridge 처럼 한 번에 한 대
            mid = self.publish_ids[self._rr % len(self.publish_ids)]
            self._rr += 1
            arr = MultiAgentInfoArray()
            arr.header.stamp = now; arr.header.frame_id = "map"
            a = MultiAgentInfo()
            a.header.stamp = now; a.header.frame_id = "map"
            a.machine_id = mid
            a.type_id = "AMR_MANIPULATOR_2P_TRAY"
            a.mode = "auto"
            a.reroute = False
            a.status = AgentStatus(phase=AgentStatus.STATUS_MOVING)
            a.current_twist.linear.x = 0.3
            a.truncated_path = (mkpath(self, [(0, 0), (3, 0)]) if mid == MY_ID
                                else mkpath(self, [(5, 0), (2, 0)]))
            a.current_pose.header.frame_id = "map"
            a.current_pose.pose.orientation.w = 1.0
            arr.agents.append(a)
            self.p_agents.publish(arr)

        c = PathAgentCollisionInfo()
        c.header.stamp = now; c.header.frame_id = "map"; c.is_status_ready = True
        if self.target is None:
            c.note = ["non_collision"]
        else:
            c.machine_id = [self.target]
            c.type_id = ["AMR_MANIPULATOR_2P_TRAY"]
            c.x = [1.0]; c.y = [0.0]; c.ttc_first = [2.0]
            c.note = ["agent footprint overlap"]
        self.p_col.publish(c)


def probe(h, target, label):
    """충돌을 한 번 일으켜 어떤 StopType 으로 결정되는지 본다."""
    h.target = None
    time.sleep(4.5)
    h.clear()
    t0 = time.time()
    h.target = target
    end = time.time() + 8.0
    while time.time() < end:
        v = h.last_pause_state(t0)
        if v:
            h.target = None
            kind = v.split(":")[0].strip()
            print(f"  {label}: {kind}")
            return kind
        time.sleep(0.05)
    h.target = None
    print(f"  {label}: (무응답)")
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--module", default=DEFAULT_MODULE)
    a = ap.parse_args()

    has_ttl = "agent_cache_ttl_sec" in open(a.module, encoding="utf-8").read()
    print(f"대상 모듈: {a.module}\n병합/TTL 수정 적용: {has_ttl}")

    cmd = [sys.executable, a.module, "--ros-args",
           "-r", "__node:=fleet_decision_node",
           "-p", f"my_machine_id:={MY_ID}",
           "-p", "use_reroute:=true",
           "-p", "wait_other_amr_long_sec:=20.0",
           "-p", "wait_detect_amr_sec:=2.0",
           "-p", "agent_wait_before_resume:=3.0"]
    if has_ttl:
        cmd += ["-p", f"agent_cache_ttl_sec:={TTL}"]
    log = open("/tmp/fd_ttl.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)

    rclpy.init()
    h = H()
    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(h)
    threading.Thread(target=exe.spin, daemon=True).start()

    res = []
    try:
        time.sleep(5.0)
        print("\n[1] 3대 모두 발행 중 — 두 이웃 다 정상 결정이 나와야 한다")
        k_keep = probe(h, KEEP_ID, f"ID {KEEP_ID}(낮음)")
        k_drop = probe(h, DROP_ID, f"ID {DROP_ID}(높음)")
        res.append(("발행 중 낮은 ID -> TYPE_9", k_keep == "TYPE_9"))
        res.append(("발행 중 높은 ID -> TYPE_10", k_drop == "TYPE_10"))

        print(f"\n[2] ID {DROP_ID} 발행 중단 -> TTL {TTL}s 후 캐시에서 빠지는가")
        h.publish_ids = [MY_ID, KEEP_ID]
        time.sleep(TTL + 3.0)
        txt = open("/tmp/fd_ttl.log", encoding="utf-8").read()
        evicted = f"agent {DROP_ID} 소식 끊김" in txt
        res.append((f"ID {DROP_ID} 만료 로그", evicted == has_ttl))
        print(f"  만료 로그: {'있음' if evicted else '없음'}")

        print("\n[3] 만료된 이웃 / 살아있는 이웃의 결정")
        k_drop2 = probe(h, DROP_ID, f"ID {DROP_ID}(만료됨)")
        k_keep2 = probe(h, KEEP_ID, f"ID {KEEP_ID}(발행 중)")
        res.append((f"만료된 ID -> TYPE_11 로 보수 처리", k_drop2 == "TYPE_11"))
        res.append((f"살아있는 ID -> TYPE_9 유지", k_keep2 == "TYPE_9"))

    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        log.close()
        h.destroy_node()
        rclpy.shutdown()

    print("\n" + "-" * 58)
    npass = 0
    for name, ok in res:
        npass += ok
        print(f"  [{'OK' if ok else 'NG'}] {name}")
    print("-" * 58)
    print(f"{npass}/{len(res)} 통과")
    return 0 if npass == len(res) else 1


if __name__ == "__main__":
    sys.exit(main())
