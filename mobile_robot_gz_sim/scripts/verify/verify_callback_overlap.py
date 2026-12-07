#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fleet_decision 의 두 타이머가 실제로 겹쳐 도는지 재고, 콜백 소요시간을 잰다.

`check_collision_obstacle` 와 `check_collision_agent` 는 ReentrantCallbackGroup
+ MultiThreadedExecutor(6) 아래 10Hz 로 돈다. 둘은 제어권 플래그 5개를
한쪽이 쓰고 다른 쪽이 읽는다(쓰기-쓰기는 없음):

    is_processing_agent_pause, is_processing_replan_pause,
    is_processing_goal_occupied_pause, is_processing_last_goal_occupied_pause,
    nav_stop_complete_

Python 이라 값이 깨지지는 않지만, "플래그를 확인하고 → 자기 pause 에 진입"
사이에 상대가 끼어들면 둘이 각자 pause/resume 을 발행할 수 있다(check-then-act).
성립 조건은 **두 콜백이 시간적으로 겹치는 것**이다. 그걸 여기서 직접 센다.

amhs 는 건드리지 않는다. 모듈 전역 심볼만 바꿔치기해서 두 설정을 비교한다.

  python3 verify_callback_overlap.py --group reentrant   --dur 90
  python3 verify_callback_overlap.py --group mutex       --dur 90
"""
import argparse
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool, String
from robot_interfaces.msg import (PathStaticCollisionInfo,
                                  PathAgentCollisionInfo, MultiAgentInfoArray,
                                  MultiAgentInfo)

import multi_agent_behavior.fleet_decision_node as M


class Probe:
    """콜백 진입/이탈 구간을 기록하고 겹침을 센다."""
    def __init__(self):
        self.lock = threading.Lock()
        self.active = {}          # name -> 진입시각
        self.spans = {"obstacle": [], "agent": []}
        self.overlaps = 0
        self.overlap_ms = 0.0

    def wrap(self, obj, name, attr):
        orig = getattr(obj, attr)

        def wrapped(*a, **k):
            t0 = time.perf_counter()
            with self.lock:
                # 지금 상대 콜백이 돌고 있으면 겹침이다
                for other, ts in self.active.items():
                    if other != name:
                        self.overlaps += 1
                self.active[name] = t0
            try:
                return orig(*a, **k)
            finally:
                t1 = time.perf_counter()
                with self.lock:
                    self.active.pop(name, None)
                    self.spans[name].append((t0, t1))
        setattr(obj, attr, wrapped)


def stats(sp):
    if not sp:
        return "  (호출 없음)"
    d = sorted((b - a) * 1000.0 for a, b in sp)
    n = len(d)
    return (f"  호출 {n}회  소요 중앙 {d[n // 2]:.2f}ms  "
            f"p95 {d[int(n * 0.95)]:.2f}ms  최대 {d[-1]:.2f}ms")


def period_jitter(sp):
    if len(sp) < 3:
        return "  (표본 부족)"
    starts = [a for a, _ in sp]
    gaps = sorted((starts[i + 1] - starts[i]) * 1000.0 for i in range(len(starts) - 1))
    n = len(gaps)
    return (f"  주기 중앙 {gaps[n // 2]:.1f}ms  p95 {gaps[int(n * 0.95)]:.1f}ms  "
            f"최대 {gaps[-1]:.1f}ms  (목표 100ms)")


class Stim(rclpy.node.Node):
    """두 상태머신이 모두 바쁘게 돌도록 자극을 준다."""
    def __init__(self):
        super().__init__("overlap_stim")
        self.ps = self.create_publisher(PathStaticCollisionInfo,
                                        "/path_static_collision_info", 10)
        self.pa = self.create_publisher(PathAgentCollisionInfo,
                                        "/path_agent_collision_info", 10)
        self.pg = self.create_publisher(MultiAgentInfoArray, "/multi_agent_infos", 10)
        self.pst = self.create_publisher(String, "/robot_status", 10)
        self.pnc = self.create_publisher(Bool, "/nav_stop_complete", 10)
        self.n = 0
        self.create_timer(0.05, self.tick)

    def tick(self):
        self.n += 1
        self.pst.publish(String(data="DRIVING"))
        self.pnc.publish(Bool(data=True))

        s = PathStaticCollisionInfo()
        s.header.stamp = self.get_clock().now().to_msg(); s.header.frame_id = "map"
        s.replan_request = (self.n // 40) % 2 == 0
        s.is_status_ready = True
        s.hit_x, s.hit_y = -1.0, -2.0
        self.ps.publish(s)

        a = PathAgentCollisionInfo()
        a.header = s.header
        if (self.n // 30) % 2 == 0:
            tid = 3 if (self.n // 60) % 2 == 0 else 11
            a.machine_id = [tid]; a.type_id = ["AMR_MANIPULATOR_2P_TRAY"]
            a.x = [-1.0]; a.y = [-2.0]; a.ttc_first = [2.0]; a.note = ["stim"]
        else:
            a.note = ["non_collision"]
        a.is_status_ready = True
        self.pa.publish(a)

        arr = MultiAgentInfoArray()
        arr.header = s.header
        ag = MultiAgentInfo()
        ag.machine_id = 3 if self.n % 2 else 11
        ag.type_id = "AMR_MANIPULATOR_2P_TRAY"
        ag.header = s.header
        ag.current_pose.header = s.header
        arr.agents.append(ag)
        self.pg.publish(arr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--group", choices=["reentrant", "mutex"], required=True)
    ap.add_argument("--dur", type=float, default=90.0)
    a = ap.parse_args()

    if a.group == "mutex":
        # 모듈이 line 66 에서 전역 심볼을 그때그때 찾아 쓰므로 바꿔치기가 먹는다
        M.ReentrantCallbackGroup = MutuallyExclusiveCallbackGroup

    rclpy.init()
    node = M.FleetDecisionNode()
    probe = Probe()
    probe.wrap(node, "obstacle", "check_collision_obstacle")
    probe.wrap(node, "agent", "check_collision_agent")
    # 래핑은 타이머 생성 뒤라 반영이 안 된다 -> 타이머를 다시 만든다
    for t in list(node.timers):
        node.destroy_timer(t)
    node.create_timer(0.1, node.check_collision_obstacle, callback_group=node.cb_group)
    node.create_timer(0.1, node.check_collision_agent, callback_group=node.cb_group)

    stim = Stim()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node); ex.add_node(stim)
    th = threading.Thread(target=ex.spin, daemon=True); th.start()
    time.sleep(a.dur)
    ex.shutdown()
    node.destroy_node(); stim.destroy_node(); rclpy.shutdown()

    label = ("A 현재 (ReentrantCallbackGroup)" if a.group == "reentrant"
             else "B 변경 (MutuallyExclusiveCallbackGroup)")
    print(f"\n======== {label}  {a.dur:.0f}s ========")
    print(f"  콜백 겹침 횟수 : {probe.overlaps}"
          + ("   <-- check-then-act 경합 성립" if probe.overlaps else "   (겹침 없음)"))
    print("  check_collision_obstacle")
    print("  " + stats(probe.spans["obstacle"]))
    print("  " + period_jitter(probe.spans["obstacle"]))
    print("  check_collision_agent")
    print("  " + stats(probe.spans["agent"]))
    print("  " + period_jitter(probe.spans["agent"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
