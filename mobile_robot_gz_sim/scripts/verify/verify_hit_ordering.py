#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""path_validator 가 발행하는 충돌 상대 목록이 '급한 순' 인지 확인한다.

fleet_decision 은 msg.machine_id[0] 하나만 읽으므로(fleet_decision_node.py:1108),
여러 대가 동시에 걸렸을 때 0번에 무엇이 실리는지가 곧 대기/우회 판단 대상이 된다.
예전에는 hits 가 agent_cache_(unordered_map) 해시 순서라 사실상 무작위였다.

기대 순서:
  1) 종류  - footprint 겹침(상대 몸체가 그 점 위) 이 경로 튜브 겹침보다 먼저
  2) 같은 종류 안 - footprint: TTC 오름차순, 단 멈춘 상대(TTC<0)는 0 으로 쳐서 최우선
                    path tube: 거리 오름차순
  3) 동점이면 machine_id 오름차순 (결정성)

**다중 hit 메시지를 한 건도 못 보면 PASS 가 아니라 SKIP 이다.**
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from robot_interfaces.msg import PathAgentCollisionInfo

FOOTPRINT = 0
PATH_TUBE = 1


def kind_of(note: str) -> int:
    return PATH_TUBE if "truncated_path" in note else FOOTPRINT


def key_of(kind: int, ttc: float) -> tuple:
    if kind == FOOTPRINT:
        return (0, ttc if ttc >= 0.0 else 0.0)
    return (1, 0.0)          # path tube 끼리는 거리 기준이나 메시지에 거리가 없다


class Checker(Node):
    def __init__(self):
        super().__init__("hit_order_checker")
        self.create_subscription(PathAgentCollisionInfo,
                                 "/path_agent_collision_info", self.on_msg, 20)
        self.multi = 0        # 2건 이상 실린 메시지 수
        self.bad = []         # 순서가 어긋난 사례
        self.samples = []

    def on_msg(self, m):
        n = len(m.machine_id)
        if n < 2:
            return
        self.multi += 1
        rows = []
        for i in range(n):
            note = m.note[i] if i < len(m.note) else ""
            ttc = float(m.ttc_first[i]) if i < len(m.ttc_first) else -1.0
            rows.append((int(m.machine_id[i]), kind_of(note), ttc, note))

        keys = [key_of(k, t) for (_, k, t, _) in rows]
        ok = all(keys[i] <= keys[i + 1] for i in range(len(keys) - 1))
        # 같은 키면 machine_id 오름차순이어야 한다
        if ok:
            for i in range(len(rows) - 1):
                if keys[i] == keys[i + 1] and rows[i][0] > rows[i + 1][0]:
                    ok = False
                    break
        if len(self.samples) < 8:
            self.samples.append((ok, rows))
        if not ok:
            self.bad.append(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dur", type=float, default=300.0)
    a = ap.parse_args()

    rclpy.init()
    c = Checker()
    end = time.time() + a.dur
    try:
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(c, timeout_sec=0.2)
    finally:
        c.destroy_node(); rclpy.shutdown()

    print(f"\n======== hits 순서 검증 ({a.dur:.0f}s) ========")
    print(f"  2건 이상 실린 메시지 : {c.multi}")
    print(f"  순서 위반            : {len(c.bad)}")
    for ok, rows in c.samples:
        tag = "OK " if ok else "BAD"
        desc = "  ".join(
            f"id={i} {'FP' if k == FOOTPRINT else 'TUBE'} ttc={t:.1f}"
            for (i, k, t, _) in rows)
        print(f"    [{tag}] {desc}")

    if c.multi == 0:
        print("\n  [SKIP] 다중 hit 이 한 번도 안 생겼다. 자극이 안 걸린 것이므로 "
              "PASS 로 볼 수 없다.")
        return 2
    if c.bad:
        print("\n  [FAIL] 순서 위반 발생")
        return 1
    print("\n  [PASS] 모든 다중 hit 메시지가 급한 순")
    return 0


if __name__ == "__main__":
    sys.exit(main())
