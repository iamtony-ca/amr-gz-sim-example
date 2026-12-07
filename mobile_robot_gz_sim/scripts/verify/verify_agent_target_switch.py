#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-2: Phase 0 에서 고정된 결정이 대상 변경에 재평가되지 않는 것을 재현한다.

fleet_decision_node 를 실제로 띄우고 /path_agent_collision_info 를 주입해
  1) 낮은 ID(내가 양보해야 하는 상대)로 시퀀스를 잠그고
  2) 충돌이 끊기지 않은 채 대상만 높은 ID(상대가 양보해야 하는)로 바꾼다
이때 대기 시간이 재평가되는지, 아니면 사라진 상대 기준으로 끝까지 세는지 본다.

sim 스택은 필요 없다. 시간을 줄이기 위해 대기 파라미터를 축소해서 띄운다.
  wait_other_amr_long_sec = 20.0  (현장 150.0)
  wait_detect_amr_sec     =  2.0  (현장   2.0)
  agent_wait_before_resume=  3.0  (현장   3.0)

    ROS_DOMAIN_ID=79 python3 verify_agent_target_switch.py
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
from std_msgs.msg import Bool, String, UInt8
from robot_interfaces.msg import (PathAgentCollisionInfo, PathStaticCollisionInfo,
                                  MultiAgentInfoArray, MultiAgentInfo, AgentStatus)

WS = os.environ.get("MY_WS_DIR", _SP.WS + "")
DEFAULT_MODULE = os.path.join(
    WS, "src/amhs/software/multi_agent_behavior/multi_agent_behavior/"
        "fleet_decision_node.py")

MY_ID = 5
LOW_ID = 2      # < MY_ID  -> 내가 양보 (WAIT_OHTHER_AMR, TYPE_9, 20s)
HIGH_ID = 9     # > MY_ID  -> 상대가 양보 (WAIT_DETECT_AMR, TYPE_10, 2s)
FLEET_IDS = [MY_ID, LOW_ID, HIGH_ID]   # run 시점에 --neighbors 로 늘어난다

W_OTHER_LONG = 20.0
W_DETECT = 2.0
W_CLEAR = 3.0


def mkpath(node, pts):
    from nav_msgs.msg import Path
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


class Harness(Node):
    def __init__(self):
        super().__init__("agent_switch_harness")
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_status = self.create_publisher(String, "/robot_status", 10)
        self.pub_agents = self.create_publisher(
            MultiAgentInfoArray, "/multi_agent_infos", 10)
        self.pub_col = self.create_publisher(
            PathAgentCollisionInfo, "/path_agent_collision_info", 10)
        self.pub_static = self.create_publisher(
            PathStaticCollisionInfo, "/path_static_collision_info", 10)

        self._lock = threading.Lock()
        self.events = []        # (t, kind, value)

        self.create_subscription(Bool, "/controller_pause_flag",
                                 lambda m: self._ev("pause", bool(m.data)), latched)
        self.create_subscription(String, "/decision_state",
                                 lambda m: self._ev("state", m.data), 10)
        self.create_subscription(Bool, "/request_replan",
                                 lambda m: self._ev("replan", bool(m.data)), latched)
        self.create_subscription(UInt8, "/stop_command",
                                 lambda m: self._ev("stop", int(m.data)), 10)

        self.target = None      # None = 충돌 없음
        # winros_bridge 는 이웃 패킷 1개당 agent 1개짜리 배열을 발행한다
        # (amhs winros_bridge). realistic=True 면 그 형태를 흉내낸다.
        self.realistic = False
        self._rr = 0
        self.create_timer(0.1, self._tick)

    def _ev(self, kind, value):
        with self._lock:
            self.events.append((time.time(), kind, value))

    def since(self, t0):
        with self._lock:
            return [e for e in self.events if e[0] >= t0]

    def _tick(self):
        now = self.get_clock().now().to_msg()

        s = String(); s.data = "DRIVING"
        self.pub_status.publish(s)

        # 정적 장애물 상태머신은 꺼둔다 (agent 쪽만 보려고)
        st = PathStaticCollisionInfo()
        st.header.stamp = now; st.header.frame_id = "map"
        st.is_status_ready = True
        self.pub_static.publish(st)

        ids = tuple(FLEET_IDS)
        if self.realistic:
            # 한 번에 한 대씩, 라운드로빈 (현장 형태)
            ids = (ids[self._rr % len(ids)],)
            self._rr += 1

        arr = MultiAgentInfoArray()
        arr.header.stamp = now; arr.header.frame_id = "map"
        for mid in ids:
            a = MultiAgentInfo()
            a.header.stamp = now; a.header.frame_id = "map"
            a.machine_id = mid
            a.type_id = "AMR_MANIPULATOR_2P_TRAY"
            a.mode = "auto"
            a.reroute = False
            a.status = AgentStatus(phase=AgentStatus.STATUS_MOVING)
            a.current_twist.linear.x = 0.3
            # 내 경로는 +x, 상대 경로는 -x -> 내적 -1 -> DIFFERENT_PATH
            a.truncated_path = (mkpath(self, [(0, 0), (3, 0)]) if mid == MY_ID
                                else mkpath(self, [(5, 0), (2, 0)]))
            a.current_pose.header.frame_id = "map"
            a.current_pose.pose.orientation.w = 1.0
            arr.agents.append(a)
        self.pub_agents.publish(arr)

        c = PathAgentCollisionInfo()
        c.header.stamp = now; c.header.frame_id = "map"
        c.is_status_ready = True
        t = self.target
        if t is None:
            c.note = ["non_collision"]
        else:
            c.machine_id = [t]
            c.type_id = ["AMR_MANIPULATOR_2P_TRAY"]
            c.x = [1.0]; c.y = [0.0]
            c.ttc_first = [2.0]
            c.note = ["agent footprint overlap"]
        self.pub_col.publish(c)


def wait_event(h, t0, kind, pred, timeout):
    """조건을 만족하는 이벤트가 올 때까지 기다리고 (경과초, 값) 을 준다."""
    end = time.time() + timeout
    while time.time() < end:
        for t, k, v in h.since(t0):
            if k == kind and pred(v):
                return (t - t0, v)
        time.sleep(0.05)
    return (None, None)


def run_case(h, name, desc, lock_target, switch_target, switch_at, budget):
    print(f"\n### {name} — {desc}")
    h.target = None
    time.sleep(W_CLEAR + 2.0)          # 이전 케이스 상태 완전 해제
    with h._lock:
        h.events.clear()
    t0 = time.time()

    h.target = lock_target
    dt, state = wait_event(h, t0, "state", lambda v: "PAUSE" in v, 8.0)
    if dt is None:
        print("  [NG] 시퀀스가 잠기지 않았다")
        return None
    print(f"  t+{dt:5.2f}s  잠금: {state}")
    t_lock = t0 + dt

    if switch_target is not None:
        time.sleep(max(0.0, switch_at - (time.time() - t_lock)))
        h.target = switch_target
        print(f"  t+{time.time()-t_lock:5.2f}s  대상 전환 "
              f"{lock_target} -> {switch_target} (충돌 끊김 없음)")
    else:
        time.sleep(max(0.0, switch_at - (time.time() - t_lock)))
        h.target = None
        print(f"  t+{time.time()-t_lock:5.2f}s  충돌 소멸")

    dt_r, _ = wait_event(h, t_lock, "pause", lambda v: v is False, budget)
    if dt_r is None:
        print(f"  [--] {budget:.0f}s 안에 resume 없음")
        return None
    print(f"  t+{dt_r:5.2f}s  resume 발행  (잠금 시점 기준)")
    return dt_r, state


def run_fallback_rate(h, trials):
    """충돌 에피소드를 반복하며 TYPE_11 폴백이 몇 번 나오는지 센다.

    _cached_agents 가 1칸이면 _decide_obstacle_action 이 agent None 으로 떨어져
    우선순위 트리를 건너뛰고 TYPE_11 WAIT 을 낸다. 캐시가 누적되면 사라져야 한다.
    """
    print(f"\n### C4 — 로봇 {len(FLEET_IDS)}대에서 결정 폴백률 ({trials}회)")
    kinds = {}
    for k in range(trials):
        h.target = None
        time.sleep(W_CLEAR + 1.5)          # 이전 시퀀스 해제
        with h._lock:
            h.events.clear()
        t0 = time.time()
        # LOW/HIGH 를 번갈아 - 둘 다 정상 결정이 나와야 정상
        h.target = LOW_ID if k % 2 == 0 else HIGH_ID
        dt, state = wait_event(h, t0, "state", lambda v: "PAUSE" in v, 8.0)
        if dt is None:
            kinds["(무응답)"] = kinds.get("(무응답)", 0) + 1
            continue
        kind = state.split(":")[0].strip()
        kinds[kind] = kinds.get(kind, 0) + 1
    h.target = None

    total = sum(kinds.values())
    fallback = kinds.get("TYPE_11", 0)
    print(f"  결정 분포: " + ", ".join(f"{kk}={vv}" for kk, vv in sorted(kinds.items())))
    print(f"  폴백(TYPE_11) {fallback}/{total} = {100.0*fallback/max(1,total):.0f}%")
    return (fallback, total)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--realistic", action="store_true",
                    help="winros_bridge 처럼 agent 1개씩 나눠 발행한다")
    ap.add_argument("--module", default=DEFAULT_MODULE)
    ap.add_argument("--neighbors", type=int, default=0,
                    help="C4 폴백률 측정에 쓸 총 로봇 대수 (0 이면 C4 생략)")
    ap.add_argument("--trials", type=int, default=12,
                    help="C4 충돌 에피소드 반복 횟수")
    a = ap.parse_args()

    if a.neighbors:
        extra = [i for i in range(11, 11 + a.neighbors) if i != MY_ID]
        FLEET_IDS.extend(extra[:max(0, a.neighbors - len(FLEET_IDS))])

    cmd = [sys.executable, a.module, "--ros-args",
           "-r", "__node:=fleet_decision_node",
           "-p", f"my_machine_id:={MY_ID}",
           "-p", "use_reroute:=true",
           "-p", f"wait_other_amr_long_sec:={W_OTHER_LONG}",
           "-p", f"wait_detect_amr_sec:={W_DETECT}",
           "-p", f"agent_wait_before_resume:={W_CLEAR}",
           "-p", "simple_mode:=false"]
    log = open("/tmp/fd_switch.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)

    rclpy.init()
    h = Harness()
    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(h)
    h.realistic = a.realistic
    threading.Thread(target=exe.spin, daemon=True).start()

    print("발행 형태: " + ("현장형 (agent 1개/메시지, 라운드로빈)"
                         if a.realistic else "일괄형 (agent 3개/메시지)"))

    out = {}
    try:
        time.sleep(4.0)

        out["C1"] = run_case(
            h, "C1 (대조군)",
            f"ID {LOW_ID} 로 잠금 후 충돌이 완전히 사라짐 -> Early Exit 이 도는가",
            LOW_ID, None, 4.0, W_OTHER_LONG + 10.0)

        out["C2"] = run_case(
            h, "C2 (본건)",
            f"ID {LOW_ID}(20s 대기) 로 잠금 후 ID {HIGH_ID}(2s 대기) 로 전환",
            LOW_ID, HIGH_ID, 4.0, W_OTHER_LONG + 10.0)

        out["C3"] = run_case(
            h, "C3 (역방향)",
            f"ID {HIGH_ID}(2s 대기) 로 잠금 후 ID {LOW_ID}(20s 대기) 로 전환",
            HIGH_ID, LOW_ID, 1.0, W_OTHER_LONG + 10.0)

        if a.neighbors:
            out["C4"] = run_fallback_rate(h, a.trials)

    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        log.close()
        h.destroy_node()
        rclpy.shutdown()

    print("\n" + "=" * 74)
    print("결과 해석")
    print("=" * 74)

    def val(k):
        return out[k][0] if out.get(k) else None

    c1, c2, c3 = val("C1"), val("C2"), val("C3")
    ok = True

    if c1 is None:
        print("  C1: 측정 실패 - 나머지 해석 불가"); ok = False
    else:
        exp = 4.0 + W_CLEAR
        good = abs(c1 - exp) < 2.0
        print(f"  C1  resume {c1:5.2f}s   기대 {exp:.1f}s (전환 4s + clear {W_CLEAR}s)"
              f"   -> Early Exit {'정상' if good else '이상'}")
        ok &= good

    if c2 is not None:
        redecided = abs(c2 - (4.0 + W_DETECT)) < 2.5
        stale = abs(c2 - W_OTHER_LONG) < 3.0
        print(f"  C2  resume {c2:5.2f}s")
        print(f"        재평가했다면 ~{4.0 + W_DETECT:.1f}s,  "
              f"사라진 ID {LOW_ID} 기준을 유지했다면 ~{W_OTHER_LONG:.1f}s")
        print(f"        -> {'재평가함' if redecided else ('묵은 결정 유지 (B-2 재현)' if stale else '판정 불가')}")

    if out.get("C4"):
        fb, tot = out["C4"]
        print(f"  C4  폴백 {fb}/{tot} = {100.0*fb/max(1,tot):.0f}%  "
              f"(로봇 {len(FLEET_IDS)}대, 0% 이어야 정상)")

    if c3 is not None:
        print(f"  C3  resume {c3:5.2f}s")
        print(f"        재평가했다면 ~{1.0 + W_OTHER_LONG:.1f}s,  "
              f"묵은 ID {HIGH_ID} 기준을 유지했다면 ~{W_DETECT:.1f}s")
        early = c3 < (W_DETECT + 3.0)
        print(f"        -> {'묵은 결정 유지: 양보해야 할 상대에게 조기 출발 (B-2 재현)' if early else '재평가함'}")

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
