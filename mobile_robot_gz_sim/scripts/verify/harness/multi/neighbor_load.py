#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[4단계] 이웃 N 대 부하 단독 측정 — 22대 운영이 로봇 PC 에서 성립하는지 본다.

sim 으로 22대를 띄울 수는 없다. 대신 **이웃 정보만 진짜처럼 쏟아붓고** 그걸 받는 쪽
(`fleet_decision`, `path_validator`, `agent_layer` 를 품은 costmap) 의 CPU 를 잰다.
관제(amhs winros_bridge)는 메시지 1개에 agent 1대만 싣는다 — 여기서도 그렇게 보낸다.

  ROS_DOMAIN_ID=43 python3 neighbor_load.py --agents 21 --rate 5 --path-points 60 --sec 180

--agents 0 으로 한 번, --agents 21 로 한 번 재서 **차이**를 보는 것이 목적이다.
"""
import argparse
import collections
import math
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from robot_interfaces.msg import MultiAgentInfo, MultiAgentInfoArray, AgentStatus

WATCH = ("fleet_decision_node", "path_validator_node", "controller_server",
         "planner_server", "bt_navigator", "navigation_manager")


def cpu_of(names):
    """프로세스 이름별 %CPU 합계."""
    out = subprocess.run(["ps", "-eo", "pcpu,args"], capture_output=True, text=True).stdout
    tot = collections.Counter()
    for line in out.splitlines()[1:]:
        try:
            pc, args = line.strip().split(None, 1)
            pc = float(pc)
        except ValueError:
            continue
        for n in names:
            if n in args:
                tot[n] += pc
                break
    return tot


class Feeder(Node):
    def __init__(self, n_agents, rate, pts, radius, center):
        super().__init__("neighbor_load_feeder")
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(MultiAgentInfoArray, "/multi_agent_infos", qos)
        self.n = n_agents
        self.pts = pts
        self.radius = radius
        self.cx, self.cy = center
        self.k = 0
        self.sent = 0
        if n_agents > 0:
            self.create_timer(1.0 / (rate * n_agents), self.tick)

    def tick(self):
        i = self.k % self.n
        self.k += 1
        mid = 11 + i                                   # 내 id 와 안 겹치게
        th = 2.0 * math.pi * i / self.n + 0.05 * self.k / self.n
        x = self.cx + self.radius * math.cos(th)
        y = self.cy + self.radius * math.sin(th)
        yaw = th + math.pi / 2.0
        a = MultiAgentInfo()
        a.machine_id = mid
        a.type_id = "AMR_MANIPULATOR_2P_TRAY"
        a.current_pose.header.frame_id = "map"
        a.current_pose.pose.position.x = x
        a.current_pose.pose.position.y = y
        a.current_pose.pose.orientation.z = math.sin(yaw / 2)
        a.current_pose.pose.orientation.w = math.cos(yaw / 2)
        a.status.phase = AgentStatus.STATUS_MOVING
        a.truncated_path.header.frame_id = "map"
        for j in range(self.pts):                      # 앞으로 뻗는 경로 (0.1 m 간격)
            p = PoseStamped()
            p.header.frame_id = "map"
            p.pose.position.x = x + 0.1 * j * math.cos(yaw)
            p.pose.position.y = y + 0.1 * j * math.sin(yaw)
            p.pose.orientation.w = 1.0
            a.truncated_path.poses.append(p)
        m = MultiAgentInfoArray()
        m.agents.append(a)
        self.pub.publish(m)
        self.sent += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--agents", type=int, default=21)
    ap.add_argument("--rate", type=float, default=5.0, help="agent 1대당 Hz")
    ap.add_argument("--path-points", type=int, default=60)
    ap.add_argument("--radius", type=float, default=3.0)
    ap.add_argument("--center", default="-6.0,0.8")
    ap.add_argument("--sec", type=float, default=180.0)
    ap.add_argument("--warmup", type=float, default=20.0)
    ap.add_argument("--watch", default=",".join(WATCH))
    args = ap.parse_args()
    cx, cy = (float(v) for v in args.center.split(","))
    names = [s for s in args.watch.split(",") if s]

    rclpy.init()
    f = Feeder(args.agents, args.rate, args.path_points, args.radius, (cx, cy))
    t0 = time.time()
    samples = []
    idle0 = None

    def read_idle():
        with open("/proc/stat") as fp:
            v = [float(x) for x in fp.readline().split()[1:]]
        return sum(v), v[3] + v[4]

    prev = read_idle()
    while time.time() - t0 < args.sec:
        rclpy.spin_once(f, timeout_sec=0.05)
        if len(samples) < (time.time() - t0) // 5:      # 5 s 마다
            cur = read_idle()
            dt, di = cur[0] - prev[0], cur[1] - prev[1]
            prev = cur
            busy = 100.0 * (1.0 - di / dt) if dt > 0 else 0.0
            samples.append((time.time() - t0, busy, cpu_of(names)))
    use = [s for s in samples if s[0] >= args.warmup]
    print(f"이웃 {args.agents} 대 x {args.rate} Hz (경로 {args.path_points} 점), "
          f"보낸 메시지 {f.sent} 개, 표본 {len(use)} 개 ({args.warmup:.0f}s 이후)")
    if use:
        print(f"  전체 CPU 사용률 평균 {sum(s[1] for s in use)/len(use):5.1f} % "
              f"(최대 {max(s[1] for s in use):5.1f} %)")
        agg = collections.Counter()
        for _, _, c in use:
            for k, v in c.items():
                agg[k] += v
        for k, v in agg.most_common():
            print(f"  {k:24s} {v/len(use):6.1f} %")
    f.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
