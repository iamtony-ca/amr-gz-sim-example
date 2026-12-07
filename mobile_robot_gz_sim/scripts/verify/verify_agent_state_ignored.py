#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-4: 경로가 다를 때 상대의 정지/고장 상태를 보지 않는 것을 확인한다.

_decide_obstacle_action 은 _check_vehicle_status 를 SAME_PATH 분기에서만
호출한다. DIFFERENT_PATH 분기(TYPE_5~10)는 ID 비교만 한다. 그래서 고장나
멈춘 로봇이 통로를 막고 있어도 "나보다 ID가 작으니 양보" 로 150초를 센다.

막는 로봇의 AgentStatus.phase 를 바꿔가며 결정이 달라지는지 본다.

  --with-self : 내 자신의 정보도 방송에 포함시킨다.
                _check_vehicle_path 는 _cached_agents[my_id] 가 있어야
                경로 비교에 도달한다. 없으면 무조건 DIFFERENT_PATH 다.
                (sim 의 fake_fleet_server 는 자기 자신을 보내지 않는다)

    ROS_DOMAIN_ID=79 python3 verify_agent_state_ignored.py [--with-self] [--same-dir]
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
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, String
from robot_interfaces.msg import (PathAgentCollisionInfo, PathStaticCollisionInfo,
                                  MultiAgentInfoArray, MultiAgentInfo, AgentStatus)

WS = os.environ.get("MY_WS_DIR", _SP.WS + "")
MODULE = os.path.join(
    WS, "src/amhs/software/multi_agent_behavior/multi_agent_behavior/"
        "fleet_decision_node.py")

MY_ID, BLOCK_ID = 5, 2          # BLOCK_ID < MY_ID -> 내가 양보하는 쪽

PHASES = [
    ("MOVING",                AgentStatus.STATUS_MOVING,                 "정상 주행 중"),
    ("PATH_SEARCHING",        AgentStatus.STATUS_PATH_SEARCHING,         "경로 탐색 중"),
    ("WAITING_FOR_OBS",       AgentStatus.STATUS_WAITING_FOR_OBS,        "장애물로 대기"),
    ("ARRIVED",               AgentStatus.STATUS_ARRIVED,                "목적지 도착"),
    ("MANUAL_RUNNING",        AgentStatus.STATUS_MANUAL_RUNNING,         "수동 조작 중"),
    ("ERROR",                 AgentStatus.STATUS_ERROR,                  "고장 정지"),
    ("WAITING_FOR_SAFETY",    AgentStatus.STATUS_WAITING_FOR_SAFETY,     "세이프티 정지"),
    ("WAITING_FOR_FLOWCTRL",  AgentStatus.STATUS_WAITING_FOR_FLOWCONTROL, "흐름제어 정지"),
    ("CHARGING",              AgentStatus.STATUS_CHARGING,               "충전 중"),
    ("MARKING",               AgentStatus.STATUS_MARKING,                "로더 도킹 중"),
    ("LOADING",               AgentStatus.STATUS_LOADING,                "적재 중(~50s)"),
    ("UNLOADING",             AgentStatus.STATUS_UNLOADING,              "하역 중(~50s)"),
    ("AUTORECOVERY",          AgentStatus.STATUS_AUTORECOVERY,           "자동 회복 중"),
    ("PAUSE",                 AgentStatus.STATUS_PAUSE,                  "일시정지"),
]

# 격하되어야 하는 상태 (immobile_agent_phases 기본값)
EXPECT_DOWNGRADE = {"ERROR", "CHARGING"}
# 격하되면 안 되는 상태 (ID 우선순위 유지)
#  - 이적재(MARKING/LOADING/UNLOADING)는 50초 내외로 끝나는 유한 정지라
#    우회하지 않고 기다린다. Early Exit 가 작업 종료 3초 뒤 원경로로 보낸다.
EXPECT_PRIORITY = {"MOVING", "PATH_SEARCHING", "WAITING_FOR_OBS", "ARRIVED",
                   "WAITING_FOR_SAFETY", "WAITING_FOR_FLOWCTRL",
                   "AUTORECOVERY", "PAUSE",
                   "MARKING", "LOADING", "UNLOADING"}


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
    def __init__(self, with_self, same_dir):
        super().__init__("agent_state_harness")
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
                                 lambda m: self._st(m.data), 10)
        self.create_subscription(Bool, "/controller_pause_flag", lambda m: None, latched)

        self.with_self = with_self
        self.same_dir = same_dir
        self.phase = AgentStatus.STATUS_MOVING
        self.moving = True          # twist 를 실을지
        self.target = None
        self._rr = 0
        self.create_timer(0.1, self._tick)

    def _st(self, v):
        with self._lock: self.states.append((time.time(), v))
    def clear(self):
        with self._lock: self.states.clear()
    def first_pause(self, since):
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

        ids = [MY_ID, BLOCK_ID] if self.with_self else [BLOCK_ID]
        mid = ids[self._rr % len(ids)]
        self._rr += 1

        arr = MultiAgentInfoArray()
        arr.header.stamp = now; arr.header.frame_id = "map"
        a = MultiAgentInfo()
        a.header.stamp = now; a.header.frame_id = "map"
        a.machine_id = mid
        a.type_id = "AMR_MANIPULATOR_2P_TRAY"
        a.mode = "auto"
        a.reroute = False
        a.current_pose.header.frame_id = "map"
        a.current_pose.pose.orientation.w = 1.0
        if mid == MY_ID:
            a.status = AgentStatus(phase=AgentStatus.STATUS_MOVING)
            a.current_twist.linear.x = 0.3
            a.truncated_path = mkpath(self, [(0, 0), (3, 0)])        # +x 방향
        else:
            a.status = AgentStatus(phase=self.phase)
            a.current_twist.linear.x = 0.3 if self.moving else 0.0
            # same_dir 면 나와 같은 +x, 아니면 반대 -x
            a.truncated_path = (mkpath(self, [(1, 0), (4, 0)]) if self.same_dir
                                else mkpath(self, [(5, 0), (2, 0)]))
        arr.agents.append(a)
        self.p_agents.publish(arr)

        c = PathAgentCollisionInfo()
        c.header.stamp = now; c.header.frame_id = "map"; c.is_status_ready = True
        if self.target is None:
            c.note = ["non_collision"]
        else:
            c.machine_id = [self.target]; c.type_id = ["AMR_MANIPULATOR_2P_TRAY"]
            c.x = [1.0]; c.y = [0.0]; c.ttc_first = [2.0]
            c.note = ["agent footprint overlap"]
        self.p_col.publish(c)


def probe(h, phase, moving):
    h.target = None
    h.phase = phase
    h.moving = moving
    time.sleep(5.0)              # 이전 시퀀스 해제 + 캐시에 새 상태 반영
    h.clear()
    t0 = time.time()
    h.target = BLOCK_ID
    end = time.time() + 8.0
    while time.time() < end:
        v = h.first_pause(t0)
        if v:
            h.target = None
            return v
        time.sleep(0.05)
    h.target = None
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--with-self", action="store_true")
    ap.add_argument("--same-dir", action="store_true",
                    help="상대 경로를 나와 같은 방향으로 준다")
    ap.add_argument("--immobile-phases", default=None,
                    help="immobile_agent_phases 를 덮어쓴다 (예: '14,19' / 'none')")
    a = ap.parse_args()

    left = [ln for ln in subprocess.run(
                ["pgrep", "-a", "-f", "fleet_decision_node"],
                capture_output=True, text=True).stdout.splitlines()
            if MODULE in ln]
    if left:
        print(f"이미 떠 있는 fleet_decision 이 {len(left)}개 있다. 먼저 정리할 것.")
        return 2

    print(f"내 정보 방송: {'포함' if a.with_self else '미포함(현재 sim/관제와 동일)'}")
    print(f"상대 경로 방향: {'나와 같음' if a.same_dir else '반대'}")
    print(f"my_id={MY_ID}, 막는 로봇={BLOCK_ID} (ID 가 작으므로 내가 양보하는 쪽)\n")

    cmd = [sys.executable, MODULE, "--ros-args",
           "-r", "__node:=fleet_decision_node",
           "-p", f"my_machine_id:={MY_ID}",
           "-p", "use_reroute:=true",
           "-p", "wait_other_amr_long_sec:=150.0",
           "-p", "wait_detect_amr_sec:=2.0",
           "-p", "wait_abnormal_long_sec:=100.0",
           "-p", "wait_obstacle_sec:=15.0",
           "-p", "agent_wait_before_resume:=3.0",
           "-p", "agent_cache_ttl_sec:=5.0"]
    if a.immobile_phases is not None:
        if a.immobile_phases.lower() == "none":
            cmd += ["-p", "immobile_agent_phases:=[]"]
        else:
            cmd += ["-p", f"immobile_agent_phases:=[{a.immobile_phases}]"]
        print(f"immobile_agent_phases 덮어쓰기: {a.immobile_phases}")
    log = open("/tmp/fd_state.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)

    rclpy.init(); h = H(a.with_self, a.same_dir)
    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(h); threading.Thread(target=exe.spin, daemon=True).start()

    rows = []
    try:
        time.sleep(4.0)
        for name, ph, desc in PHASES:
            # 정지 상태들은 twist 도 0 으로 준다 (현장에서 그렇다)
            moving = ph in (AgentStatus.STATUS_MOVING, AgentStatus.STATUS_PATH_SEARCHING)
            v = probe(h, ph, moving)
            rows.append((name, desc, v or "(무응답)"))
            print(f"  {name:22} {desc:14} -> {v}")
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=5)
        except Exception:
            try: os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception: pass
        time.sleep(1.0)
        log.close(); h.destroy_node(); rclpy.shutdown()

    kinds = {}
    for _, _, v in rows:
        k = v.split(":")[0].strip()
        kinds[k] = kinds.get(k, 0) + 1
    print("\n  결정 분포: " + ", ".join(f"{k}={v}" for k, v in sorted(kinds.items())))

    if a.immobile_phases is not None:
        return 0     # 파라미터 덮어쓰기 모드에서는 분포만 본다

    print()
    ok = True
    for name, desc, v in rows:
        kind = v.split(":")[0].strip()
        if name in EXPECT_DOWNGRADE:
            good = (kind == "TYPE_11")
            print(f"  [{'OK' if good else 'NG'}] {name:22} 격하 기대 -> {kind}")
            ok &= good
        elif name in EXPECT_PRIORITY:
            good = (kind != "TYPE_11")
            print(f"  [{'OK' if good else 'NG'}] {name:22} 우선순위 유지 기대 -> {kind}")
            ok &= good
    print(f"\n  [{'OK' if ok else 'NG'}] 전체")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
