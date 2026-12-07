#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""롱런 시나리오 오케스트레이터 - 변경점 전부에 자극을 준다.

fake_fleet_server 는 정해진 경로를 계속 돌 뿐이라, 그것만으로는 수정한 항목
대부분이 한 번도 실행되지 않는다. 이 스크립트가 옆에서 돌면서 국면을 바꾼다.

국면 한 바퀴(약 12분)에서 덮는 것:

  P0 기본주행  이웃 8대 상시            -> B-2a 캐시 병합, PV-1 귀속, winros 부하
  P1 부동로봇  통로에 ERROR 로봇 배치   -> B-4 격하(TYPE_11), B-2b 잠금 대상 재평가
  P2 goal점유  goal 위에 박스           -> C-1 점유 처리, moduler32 BT, 전이 인계
  P3 진동      경로에 걸치는 박스 왕복  -> static_rejoin_window / max_replan_retry
  P4 STOP      주행 중 main stop 주입   -> A-1 정지 통지, A-1b watchdog 무장/해제
  P5 이웃이탈  이웃 3대 발행 중단       -> B-5 캐시 TTL(양 노드)

각 국면 진입/이탈을 stdout 에 남기므로, 사후 집계에서 어느 국면의 사건인지
구분할 수 있다.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy,
                       QoSDurabilityPolicy)
from geometry_msgs.msg import PoseStamped

V = os.path.dirname(os.path.abspath(__file__))
PLACE = os.path.join(V, "place_box.py")
WIGGLE = os.path.join(V, "wiggle_box.py")

# 경로 waypoint (fake_fleet_server.WAYPOINTS 와 동일)
P5, P6 = (-6.0, -6.5), (-1.0, -5.0)
LEG_X = -1.0                      # P6->P7 직선
IMMOBILE_PHASE = 14               # AgentStatus ERROR


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


def box(*a):
    subprocess.run([sys.executable, PLACE] + list(a),
                   capture_output=True, text=True)


class Pose(Node):
    """로봇이 특정 구간에 있는지 본다. 자극은 반드시 주행 중에 걸어야 한다."""
    def __init__(self):
        super().__init__("soak_scenario_pose")
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         durability=QoSDurabilityPolicy.VOLATILE)
        self.xy = None
        self.create_subscription(PoseStamped, "/tracked_pose", self.cb, qos)

    def cb(self, m):
        self.xy = (m.pose.position.x, m.pose.position.y)

    def wait_leg(self, x0, y0, x1, y1, tol=0.9, timeout=240.0):
        """(x0,y0)-(x1,y1) 선분 근처에 올 때까지 기다린다."""
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.xy is None:
                continue
            px, py = self.xy
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
            d = math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))
            if d <= tol:
                return True
        return False

    def sleep(self, sec):
        end = time.time() + sec
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.2)


class Ctl:
    def __init__(self, path):
        self.path = path

    def send(self, **kw):
        with open(self.path, "a") as f:
            f.write(json.dumps(kw) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--control-file", required=True)
    ap.add_argument("--cycles", type=int, default=0, help="0 = 무한")
    ap.add_argument("--skip", default="", help="건너뛸 국면 (예: P4,P5)")
    a = ap.parse_args()

    skip = {x.strip() for x in a.skip.split(",") if x.strip()}
    rclpy.init()
    p = Pose()
    ctl = Ctl(a.control_file)
    c = 0
    try:
        while rclpy.ok() and (a.cycles == 0 or c < a.cycles):
            c += 1
            log(f"########## 시나리오 사이클 {c} ##########")

            # ---- P0 기본주행 ----
            log("[P0] 기본주행 90s (이웃 8대, 캐시 병합/귀속/부하)")
            p.sleep(90)

            # ---- P1 부동 로봇 (B-4) ----
            if "P1" not in skip:
                log(f"[P1] 부동 로봇 투입: id=5 @ P5-P6 중간, phase={IMMOBILE_PHASE}(ERROR)")
                ctl.send(hold={"5": [-3.5, -5.75, IMMOBILE_PHASE]})
                p.sleep(120)
                ctl.send(unhold=[5])
                log("[P1] 해제")
                p.sleep(20)

            # ---- P2 goal 점유 (C-1) ----
            if "P2" not in skip:
                log("[P2] goal(P6) 점유 박스 투입")
                box("--at", str(P6[0]), str(P6[1]), "--name", "goalbox", "--size", "0.45")
                p.sleep(120)
                box("--remove", "goalbox")
                log("[P2] 제거")
                p.sleep(20)

            # ---- P3 진동 (정적 진동 방어) ----
            if "P3" not in skip:
                log("[P3] 진동: P6->P7 구간 진입 대기 후 박스 왕복")
                if p.wait_leg(LEG_X, -4.5, LEG_X, -2.0, tol=0.9, timeout=240):
                    by = -1.5
                    box("--at", str(LEG_X + 0.46), str(by), "--name", "oscbox", "--size", "0.3")
                    log(f"[P3] 박스 투입 ({LEG_X + 0.46:.2f},{by}) -> 왕복 120s")
                    subprocess.run([sys.executable, WIGGLE, "--name", "oscbox",
                                    "--y", str(by), "--near", "0.46", "--far", "0.58",
                                    "--period", "4.0", "--dur", "120"],
                                   capture_output=True, text=True)
                    box("--remove", "oscbox")
                    log("[P3] 제거")
                else:
                    log("[P3] [SKIP] 구간 진입을 못 봄")
                p.sleep(20)

            # ---- P4 STOP 주입 (A-1) ----
            if "P4" not in skip:
                log("[P4] 주행 중 main stop 3회 주입")
                for i in range(3):
                    p.sleep(25)
                    ctl.send(stop=1)
                    log(f"[P4] stop #{i + 1} 발행")
                p.sleep(30)

            # ---- P5 이웃 이탈 (B-5 TTL) ----
            if "P5" not in skip:
                log("[P5] 이웃 3대(11,12,13) 발행 중단 -> TTL 5s 후 캐시에서 제거되어야 함")
                ctl.send(drop=[11, 12, 13])
                p.sleep(60)
                ctl.send(restore=True)
                log("[P5] 복구")
                p.sleep(30)
    except KeyboardInterrupt:
        pass
    finally:
        box("--remove", "goalbox")
        box("--remove", "oscbox")
        try:
            ctl.send(unhold=[5]); ctl.send(restore=True)
        except Exception:
            pass
        p.destroy_node(); rclpy.shutdown()
        log(f"시나리오 종료 (사이클 {c})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
