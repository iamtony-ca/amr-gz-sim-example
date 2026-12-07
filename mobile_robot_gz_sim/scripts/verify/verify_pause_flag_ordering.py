#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A-2 검증 - /controller_pause_flag 에 publisher 가 2개인 것이 실제 문제인가.

fleet_decision_node.py 는 **같은 토픽**에 publisher 를 둘 만든다:

    self.pub_cmd_resume = create_publisher(Bool, "/controller_pause_flag", qos_req)  # False 전용
    self.pub_cmd_pause  = create_publisher(Bool, "/controller_pause_flag", qos_req)  # True 전용
    qos_req = RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)

DDS 는 같은 writer 안에서는 순서를 보장하지만 **서로 다른 writer 사이는 보장하지
않는다.** pause(True) 직후 resume(False) 를 보냈는데 구독자가 역순으로 받으면,
래치에 True 가 남아 풀려야 할 pause 가 걸린 채로 있는다.

여기서 재는 것은 "수신 순서가 뒤집혔나" 가 아니라 **"조용해진 뒤 래치의 최종값이
보낸 최종값과 같은가"** 다. KEEP_LAST(1) 이라 중간 샘플이 정당하게 버려질 수
있으므로, 중간 순서가 아니라 최종 상태가 맞는지가 실제 증상과 맞닿는다.

  A: publisher 2개 (현재 코드 구조)
  B: publisher 1개 (합쳤을 때)   <- 대조군

  python3 verify_pause_flag_ordering.py --rounds 200
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy,
                       QoSDurabilityPolicy)
from std_msgs.msg import Bool

TOPIC = "/a2_pause_flag_probe"


def qos():
    # fleet_decision_node.py 의 qos_req 와 동일하게 맞춘다
    return QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                      reliability=QoSReliabilityPolicy.RELIABLE,
                      durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class Sub(Node):
    def __init__(self):
        super().__init__("a2_sub")
        self.seen = []
        self.create_subscription(Bool, TOPIC, self.cb, qos())

    def cb(self, m):
        self.seen.append((time.perf_counter(), bool(m.data)))


class Pub(Node):
    def __init__(self, split):
        super().__init__("a2_pub")
        self.split = split
        if split:
            # 현재 코드와 같은 구조: True 전용 / False 전용 writer 를 따로
            self.p_pause = self.create_publisher(Bool, TOPIC, qos())
            self.p_resume = self.create_publisher(Bool, TOPIC, qos())
        else:
            self.p = self.create_publisher(Bool, TOPIC, qos())

    def pause(self):
        (self.p_pause if self.split else self.p).publish(Bool(data=True))

    def resume(self):
        (self.p_resume if self.split else self.p).publish(Bool(data=False))


def run_sub_proc(dur, out):
    """구독자만 별도 프로세스로. 실제 배치(fleet_decision <-> bt_navigator)와 같은
    프로세스 간 경로를 태우기 위해서다. 같은 프로세스 안에서만 재면 전송 경로가
    달라져 결론이 약해진다."""
    rclpy.init()
    sub = Sub()
    end = time.time() + dur
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(sub, timeout_sec=0.002)
    with open(out, "w") as f:
        for t, v in sub.seen:
            f.write(f"{t:.6f} {int(v)}\n")
    sub.destroy_node(); rclpy.shutdown()


def run_pub_proc(split, rounds, gap, settle, mark):
    """발행자만. 라운드 경계를 mark 파일에 남겨 사후에 대조한다."""
    rclpy.init()
    pub = Pub(split)
    time.sleep(3.0)                     # 디스커버리
    rows = []
    for i in range(rounds):
        t0 = time.perf_counter()
        pub.pause()
        if gap > 0:
            time.sleep(gap)
        pub.resume()
        t1 = time.perf_counter()
        rows.append((t0, t1))
        time.sleep(settle)
    with open(mark, "w") as f:
        for a, b in rows:
            f.write(f"{a:.6f} {b:.6f}\n")
    pub.destroy_node(); rclpy.shutdown()


def run(split, rounds, gap, settle):
    rclpy.init()
    sub = Sub()
    pub = Pub(split)
    # 디스커버리
    end = time.time() + 3.0
    while time.time() < end:
        rclpy.spin_once(sub, timeout_sec=0.05)

    wrong = 0
    nothing = 0
    for i in range(rounds):
        sub.seen.clear()
        pub.pause()
        if gap > 0:
            t = time.time() + gap
            while time.time() < t:
                rclpy.spin_once(sub, timeout_sec=0.001)
        pub.resume()                      # 마지막으로 보낸 값 = False
        t = time.time() + settle
        while time.time() < t:
            rclpy.spin_once(sub, timeout_sec=0.002)

        if not sub.seen:
            nothing += 1
        elif sub.seen[-1][1] is not False:
            wrong += 1                    # 래치 최종값이 True 로 남았다

    sub.destroy_node(); pub.destroy_node(); rclpy.shutdown()
    return wrong, nothing


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rounds", type=int, default=200)
    ap.add_argument("--settle", type=float, default=0.05,
                    help="resume 후 조용해질 때까지 기다리는 시간(초)")
    ap.add_argument("--gaps", default="0,0.001,0.005,0.02",
                    help="pause 와 resume 사이 간격(초) 목록")
    ap.add_argument("--role", choices=["both", "sub", "pub"], default="both",
                    help="sub/pub 으로 나누면 프로세스 간 경로를 탄다 (실제 배치 형태)")
    ap.add_argument("--split", type=int, default=1, help="role=pub 일 때 publisher 개수 2(1)/1(0)")
    ap.add_argument("--gap", type=float, default=0.0, help="role=pub 일 때 간격")
    ap.add_argument("--dur", type=float, default=60.0, help="role=sub 일 때 수신 시간")
    ap.add_argument("--out", default="/tmp/a2_seen.txt")
    ap.add_argument("--mark", default="/tmp/a2_mark.txt")
    a = ap.parse_args()

    if a.role == "sub":
        run_sub_proc(a.dur, a.out); print(f"수신 기록 -> {a.out}"); return 0
    if a.role == "pub":
        run_pub_proc(bool(a.split), a.rounds, a.gap, a.settle, a.mark)
        print(f"발행 기록 -> {a.mark}"); return 0

    gaps = [float(g) for g in a.gaps.split(",")]
    print("=" * 66)
    print(" A-2  /controller_pause_flag publisher 2개 문제 검증")
    print(f"      QoS: RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)")
    print(f"      각 조건 {a.rounds}회, pause -> (간격) -> resume 후 {a.settle}s 대기")
    print(f"      판정: 조용해진 뒤 래치 최종값이 False(resume) 가 아니면 결함")
    print("=" * 66)

    bad_total = 0
    for gap in gaps:
        print(f"\n  --- 간격 {gap * 1000:.0f}ms ---")
        for split, label in ((True, "A 현재 (publisher 2개)"),
                             (False, "B 대조 (publisher 1개)")):
            wrong, nothing = run(split, a.rounds, gap, a.settle)
            pct = 100.0 * wrong / a.rounds
            flag = "  <-- 결함" if wrong else ""
            if split:
                bad_total += wrong
            print(f"    {label:26s} 최종값 오류 {wrong:4d}/{a.rounds} ({pct:5.1f}%)"
                  f"  수신없음 {nothing}{flag}")

    print("\n" + "=" * 66)
    if bad_total == 0:
        print("  [결론] publisher 2개 구조에서 래치 최종값이 뒤집힌 사례 0건.")
        print("         이 QoS/전송 조건에서는 A-2 가 증상으로 드러나지 않는다.")
    else:
        print(f"  [결론] publisher 2개 구조에서 {bad_total}건의 래치 최종값 오류.")
        print("         두 publisher 를 하나로 합쳐야 한다.")
    print("=" * 66)
    return 0


if __name__ == "__main__":
    sys.exit(main())
