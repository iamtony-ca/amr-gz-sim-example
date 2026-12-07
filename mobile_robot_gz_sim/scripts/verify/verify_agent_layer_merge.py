#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AgentLayer 가 이웃을 **몇 대나** 코스트맵에 칠하는가.

`/multi_agent_infos` 는 메시지 1개당 agent 1대만 싣는다
(amhs winros_bridge). 그래서 이 토픽을 쓰는 쪽은 전부 **누적**을 해야
한다. `fleet_decision` 은 B-2a 로, `path_validator` 는 PV-1 로 고쳤다.
`agent_layer.cpp:278` 의 `infosCallback` 은 아직 `last_infos_ = msg` -
**교체**다. 그렇다면 코스트맵에는 마지막 1대만 남는다.

이웃 N 대를 로봇 주위 ROI 안에 세워 두고, 코스트맵에 실제로 칠해진 agent
수를 센다. 기대(결함이 있다면): 동시에 최대 1대.

  python3 verify_agent_layer_merge.py --agents 1,3,11,12 --sec 40
"""
import argparse
import collections
import math
import sys
import time

import rclpy
from rclpy.node import Node
from robot_interfaces.msg import AgentLayerMetaArray, MultiAgentInfoArray


class N(Node):
    def __init__(self, expect, meta_topic="/global_costmap/agent_layer_meta"):
        super().__init__("verify_agent_layer_merge")
        self.expect = expect
        self.agents = {}
        self.samples = []          # (t, 칠해진 agent 집합)
        self.rx = collections.Counter()
        self.create_subscription(MultiAgentInfoArray, "/multi_agent_infos",
                                 self.ag, 50)
        self.create_subscription(AgentLayerMetaArray, meta_topic, self.meta, 5)

    def ag(self, m):
        for a in m.agents:
            self.rx[a.machine_id] += 1
            self.agents[a.machine_id] = (a.current_pose.pose.position.x,
                                         a.current_pose.pose.position.y,
                                         time.time())

    def meta(self, m):
        cells = [(c.position.x, c.position.y) for c in m.cells]
        now = time.time()
        painted = set()
        for mid, (x, y, t) in self.agents.items():
            if now - t > 3.0:
                continue
            if any(math.hypot(cx - x, cy - y) < 0.6 for cx, cy in cells):
                painted.add(mid)
        # 칠해진 덩어리가 어느 agent 것인지도 남긴다 (귀속)
        near = None
        if cells and self.agents:
            near = min(self.agents.items(),
                       key=lambda kv: min(math.hypot(cx - kv[1][0], cy - kv[1][1])
                                          for cx, cy in cells))[0]
        self.samples.append((now, frozenset(painted), len(cells), near))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--agents", default="1,3,11,12")
    ap.add_argument("--sec", type=float, default=40.0)
    ap.add_argument("--meta-topic", default="/global_costmap/agent_layer_meta",
                    help="local costmap 은 /local_costmap/agent_layer_meta")
    a = ap.parse_args()
    expect = [int(x) for x in a.agents.split(",")]

    rclpy.init()
    n = N(expect, a.meta_topic)
    t0 = time.time()
    while time.time() - t0 < a.sec:
        rclpy.spin_once(n, timeout_sec=0.2)

    print("=" * 74)
    print(f" AgentLayer 누적 검증 - 이웃 여러 대를 동시에 칠하는가  [{a.meta_topic}]")
    print("=" * 74)
    print(f"  세워둔 이웃: {expect}")
    print(f"  /multi_agent_infos 수신 건수 (agent 별): {dict(sorted(n.rx.items()))}")
    print(f"  → 관제는 {len(n.rx)} 대를 모두 내려보내고 있다.")

    if not n.samples:
        print("\n  agent_layer_meta 를 한 건도 못 받았다. 판정 불가.")
        return 2

    nonzero = [x for x in n.samples if x[2] > 0]
    sizes = collections.Counter(len(x[1]) for x in n.samples)
    who = collections.Counter(m for x in n.samples for m in x[1])
    print(f"\n  코스트맵에 셀이 하나라도 칠해진 표본: "
          f"{len(nonzero)} / {len(n.samples)}")
    if nonzero:
        cc = [x[2] for x in nonzero]
        print(f"  칠해졌을 때의 셀 수: 최소 {min(cc)} 중앙값 "
              f"{sorted(cc)[len(cc) // 2]} 최대 {max(cc)}")
        # [함정] meta 가 agent 정보보다 먼저 오면 귀속이 None 이라 int 와 정렬이 안 된다.
        attrib = collections.Counter(x[3] for x in nonzero if x[3] is not None)
        print(f"  가장 가까운 agent 로 귀속한 덩어리: {dict(sorted(attrib.items()))}")
    print(f"\n  코스트맵 표본 {len(n.samples)}건")
    print(f"  동시에 칠해진 agent 수의 분포: "
          f"{dict(sorted(sizes.items()))}")
    print(f"  표본에 등장한 횟수 (agent 별): {dict(sorted(who.items()))}")
    mx = max(len(x[1]) for x in n.samples)
    print(f"\n  동시에 칠해진 최대 agent 수 = {mx} / {len(expect)}")
    if mx <= 1:
        print("  ** 결함 확인: 여러 대가 ROI 안에 있어도 코스트맵에는 한 번에 "
              "한 대만 칠해진다. **")
        print("     agent_layer.cpp:278 infosCallback 이 last_infos_ = msg 로")
        print("     덮어쓰기 때문이다. fleet_decision(B-2a) / path_validator(PV-1)")
        print("     와 같은 결함이고, agent_layer 에만 남아 있다.")
    else:
        print("  여러 대가 동시에 칠해진다. 누적이 되고 있다 (AL-1 수정 후 기대값).")
    # 한 번도 안 칠해진 agent — 미등록 machine_id (footprint 없음) 나 자기 자신이면 정상
    missing = [m for m in expect if who.get(m, 0) == 0]
    if missing:
        print(f"  한 번도 안 칠해진 agent: {missing}")
        print("     (common_ammr.yaml 미등록 id 거나 자기 자신이면 정상. 스택 로그의")
        print("      'No footprint data found in YAML for machine_id' 로 구분)")
    if mx <= 1 and who:
        # 결함 상태에서만 의미 있는 지표: 관제 송신 순서의 끝 agent 가 유리한가
        top = who.most_common(1)[0]
        print(f"\n  가장 많이 칠해진 agent: id {top[0]} ({top[1]}/{len(n.samples)} 표본)")
        print("  관제가 한 주기에 여러 대를 연달아 보내면 **마지막 1대만** 남는다.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
