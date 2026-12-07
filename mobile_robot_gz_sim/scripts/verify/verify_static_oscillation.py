#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""정적 장애물 진동(pause <-> resume 왕복) 방어 로직 A/B 검증.

현장 증상: 맵에 없는 정적 장애물이 생겼고 주행 경로가 그 lethal cost 에
아슬아슬하게 걸치면, path_validator 의 replan_request 가 True/False 를
반복한다. fleet_decision 은 True 마다 pause 진입하면서
`_pause_start_time = now` 로 타이머를 0 으로 되돌리기 때문에
replan_pause_timeout_sec(15s) 에 영영 도달하지 못하고 무한히 왕복한다.
상황을 바꾸는 유일한 행동인 replan 이 발행되지 않는다.

이 스크립트는 그 진동을 **합성 입력으로 재현**한다. path_validator 대신
/path_static_collision_info 를 직접 흔든다.

  A (static_rejoin_window_sec=0.0) = 수정 전 동작. replan 이 나오면 안 된다.
  B (static_rejoin_window_sec=5.0) = 수정 후. 누적이 쌓여 replan 이 나와야 한다.

사용:
  python3 verify_static_oscillation.py --window 0.0 --dur 70
  python3 verify_static_oscillation.py --window 5.0 --dur 70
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
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy,
                       QoSDurabilityPolicy)
from std_msgs.msg import Bool, String, UInt8
from robot_interfaces.msg import PathStaticCollisionInfo

EXE = (_SP.WS + "/install/multi_agent_behavior/lib/"
       "multi_agent_behavior/fleet_decision_node")
YAML = (_SP.WS + "/install/multi_agent_behavior/share/"
        "multi_agent_behavior/config/fleet_decision.yaml")


class Harness(Node):
    def __init__(self, on_s, off_s):
        super().__init__("osc_harness")
        self.on_s, self.off_s = on_s, off_s
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_static = self.create_publisher(
            PathStaticCollisionInfo, "/path_static_collision_info", 10)
        self.pub_status = self.create_publisher(String, "/robot_status", 10)
        self.pub_stopdone = self.create_publisher(Bool, "/nav_stop_complete", 10)

        self.create_subscription(Bool, "/controller_pause_flag",
                                 self.on_pause, latched)
        self.create_subscription(Bool, "/request_replan", self.on_replan, latched)
        self.create_subscription(UInt8, "stop_command", self.on_stop, 10)
        self.create_subscription(String, "/decision_state", self.on_state, 10)

        self.t0 = time.time()
        self.pause_events = []      # (t, value)
        self.replan_events = []     # t (True 만)
        self.stop_events = []       # t
        self.states = []
        self.blocked = False
        self.create_timer(0.1, self.tick)
        self.create_timer(0.5, self.heartbeat)
        self.phase_t = time.time()

    # --- 구독 ---
    def on_pause(self, m):
        if not self.pause_events or self.pause_events[-1][1] != m.data:
            self.pause_events.append((time.time() - self.t0, m.data))
    def on_replan(self, m):
        if m.data:
            self.replan_events.append(time.time() - self.t0)
    def on_stop(self, m):
        if m.data == 1:
            self.stop_events.append(time.time() - self.t0)
    def on_state(self, m):
        self.states.append((time.time() - self.t0, m.data))

    # --- 자극 ---
    def heartbeat(self):
        self.pub_status.publish(String(data="DRIVING"))
        self.pub_stopdone.publish(Bool(data=True))

    def tick(self):
        now = time.time()
        dur = self.on_s if self.blocked else self.off_s
        if now - self.phase_t >= dur:
            self.blocked = not self.blocked
            self.phase_t = now
        m = PathStaticCollisionInfo()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.replan_request = self.blocked
        m.is_goal_occupied = False
        m.is_last_goal_occupied = False
        m.is_status_ready = True
        m.hit_x, m.hit_y = -1.0, -2.0
        self.pub_static.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--window", type=float, required=True,
                    help="static_rejoin_window_sec (0.0 = 수정 전 동작)")
    ap.add_argument("--retry", type=int, default=10)
    ap.add_argument("--dur", type=float, default=70.0)
    ap.add_argument("--on", type=float, default=4.0, help="차단 유지 시간")
    ap.add_argument("--off", type=float, default=2.5,
                    help="해제 유지 시간 (replan_clear_timeout_sec=2.0 보다 커야 Early Resume 발생)")
    # [FIX] 예전에는 기본값이 44 로 고정이라, 셸의 ROS_DOMAIN_ID 가 다르면
    # 하네스와 노드가 **서로 다른 도메인**에 떠서 아무 통신도 못 했다.
    # 그런데 노드는 멀쩡히 뜨고 자극만 안 닿으므로, 결과가 "전부 0" 으로 나와
    # 마치 기능이 죽은 것처럼 보인다. 주변 환경값을 따르게 한다.
    ap.add_argument("--domain", type=int,
                    default=int(os.environ.get("ROS_DOMAIN_ID", 44)))
    a = ap.parse_args()

    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = str(a.domain)
    os.environ["ROS_DOMAIN_ID"] = str(a.domain)   # 하네스 자신도 같은 도메인
    print(f"도메인 {a.domain} (하네스/노드 동일)")
    log = open(f"/tmp/osc_w{a.window}.log", "w")
    proc = subprocess.Popen(
        [EXE, "--ros-args", "-r", "__node:=fleet_decision_node",
         "--params-file", YAML,
         "-p", f"static_rejoin_window_sec:={a.window}",
         "-p", f"static_max_replan_retry:={a.retry}",
         "-p", "my_id:=1"],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    time.sleep(4.0)

    rclpy.init(args=None)
    h = Harness(a.on, a.off)
    try:
        end = time.time() + a.dur
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(h, timeout_sec=0.1)
    finally:
        h.destroy_node(); rclpy.shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM); proc.wait(timeout=5)
        except Exception:
            try: os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception: pass
        log.close()

    label = "A (수정 전 동작)" if a.window == 0.0 else "B (수정 후)"
    print(f"\n======== {label}  window={a.window}s retry_max={a.retry} "
          f"자극 {a.on}s ON / {a.off}s OFF, {a.dur:.0f}s ========")
    pauses = [t for t, v in h.pause_events if v]
    print(f"  pause 진입 횟수      : {len(pauses)}")
    print(f"  replan 발행 횟수     : {len(h.replan_events)}"
          + (f"  (첫 발행 t={h.replan_events[0]:.1f}s)" if h.replan_events else "  <- 한 번도 안 나옴"))
    print(f"  stop_command(관제보고): {len(h.stop_events)}"
          + (f"  t={h.stop_events[0]:.1f}s" if h.stop_events else ""))
    with open(f"/tmp/osc_w{a.window}.log") as f:
        txt = f.read()
    import re
    tmo = len(re.findall(r"Obstacle detected timeout", txt))
    carry = len(re.findall(r"짧은 간격.*이어받는다", txt))
    reset = len(re.findall(r"다른 상황으로 본다", txt))
    print(f"  '누적 도달(timeout)' : {tmo}")
    print(f"  '경과 이어받음'      : {carry}")
    print(f"  '추적 초기화'        : {reset}")
    for m in re.findall(r"replan 시도 \d+/\d+", txt)[:12]:
        print(f"    - {m}")
    print(f"  로그: /tmp/osc_w{a.window}.log")
    return 0


if __name__ == "__main__":
    sys.exit(main())
