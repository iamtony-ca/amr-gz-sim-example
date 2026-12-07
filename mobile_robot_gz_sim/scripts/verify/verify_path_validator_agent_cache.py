#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""path_validator 가 이웃을 한 번에 한 대만 보던 문제를 검증한다.

winros_bridge 는 이웃 패킷 1개당 agent 1개짜리 배열을 발행한다
(amhs winros_bridge). path_validator 가 last_agents_ 를 통째로
교체하면 한 tick 에 이웃 한 대만 검사 대상이 되어, 다른 로봇이 goal 을
막고 있어도 agent 로 귀속되지 않고 정적 장애물로 떨어진다.

READY 상태의 goal 점유 검사 경로를 그대로 태운다.
  - goal 셀을 agent 마스크로 막는다
  - 그 자리에 로봇 BLOCK_ID 를 세운다
  - 이웃 N대를 winros_bridge 처럼 한 대씩 라운드로빈 발행한다

관측:
  귀속 성공 -> /path_agent_collision_info 에 machine_id=[BLOCK_ID]
  귀속 실패 -> /path_static_collision_info 의 replan_request=true (일반 장애물)

    ROS_DOMAIN_ID=79 python3 verify_path_validator_agent_cache.py --neighbors 8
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
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy,
                       QoSDurabilityPolicy)
from tf2_ros import TransformBroadcaster
from nav2_msgs.msg import Costmap
from robot_interfaces.msg import (MultiAgentInfoArray, MultiAgentInfo, AgentStatus,
                                  PathAgentCollisionInfo, PathStaticCollisionInfo)

WS = os.environ.get("MY_WS_DIR", _SP.WS + "")
PARAMS = os.path.join(WS, "src/amhs/software/replan_monitor/config/path_validator.params.yaml")

SELF_ID = 1
BLOCK_ID = 3          # goal 을 막고 있는 로봇
GOAL = (2.0, 0.0)
RES, SX, SY = 0.05, 200, 200
OX, OY = -5.0, -5.0


def costmap_msg(node, marks=()):
    m = Costmap()
    m.header.frame_id = "map"
    m.header.stamp = node.get_clock().now().to_msg()
    m.metadata.resolution = RES
    m.metadata.size_x = SX
    m.metadata.size_y = SY
    m.metadata.origin.position.x = OX
    m.metadata.origin.position.y = OY
    m.metadata.origin.orientation.w = 1.0
    data = bytearray(SX * SY)
    for (wx, wy, cost) in marks:
        mx = int((wx - OX) / RES)
        my = int((wy - OY) / RES)
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                x, y = mx + dx, my + dy
                if 0 <= x < SX and 0 <= y < SY:
                    data[y * SX + x] = cost
    m.data = list(data)
    return m


class H(Node):
    def __init__(self, ids):
        super().__init__("pv_cache_harness")
        self.ids = ids
        self._rr = 0
        self.tfb = TransformBroadcaster(self)
        self.p_status = self.create_publisher(String, "/robot_status", 10)
        self.p_goals = self.create_publisher(Path, "/remaining_goals", 10)
        # path_validator 는 코스트맵을 TRANSIENT_LOCAL 로 구독한다 (:286, :292)
        cm_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                            reliability=QoSReliabilityPolicy.RELIABLE,
                            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.p_cm = self.create_publisher(Costmap, "/global_costmap/costmap_raw", cm_qos)
        self.p_mask = self.create_publisher(
            Costmap, "/global_costmap/agent_layer/raw_costmap_raw", cm_qos)
        self.p_agents = self.create_publisher(MultiAgentInfoArray, "/multi_agent_infos", 10)

        self._lock = threading.Lock()
        self.agent_hits = []      # machine_id 리스트
        self.static_replans = 0
        self.create_subscription(PathAgentCollisionInfo, "/path_agent_collision_info",
                                 self._on_agent, 10)
        self.create_subscription(PathStaticCollisionInfo, "/path_static_collision_info",
                                 self._on_static, 10)
        self.create_timer(0.05, self._tick)

    def _on_agent(self, m):
        if m.machine_id:
            with self._lock:
                self.agent_hits.append(int(m.machine_id[0]))

    def _on_static(self, m):
        if m.replan_request:
            with self._lock:
                self.static_replans += 1

    def reset(self):
        with self._lock:
            self.agent_hits.clear(); self.static_replans = 0

    def result(self):
        with self._lock:
            return list(self.agent_hits), self.static_replans

    def _tick(self):
        now = self.get_clock().now().to_msg()

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "map"
        t.child_frame_id = "base_link"
        t.transform.rotation.w = 1.0
        self.tfb.sendTransform(t)

        s = String(); s.data = "READY"; self.p_status.publish(s)

        p = Path(); p.header.frame_id = "map"; p.header.stamp = now
        ps = PoseStamped(); ps.header.frame_id = "map"; ps.header.stamp = now
        ps.pose.position.x, ps.pose.position.y = GOAL
        ps.pose.orientation.w = 1.0
        p.poses.append(ps)
        self.p_goals.publish(p)

        if self._rr % 20 == 0:      # 코스트맵은 자주 보낼 필요 없다
            self.p_cm.publish(costmap_msg(self))                    # 정적: 비어있음
            self.p_mask.publish(costmap_msg(self, [(*GOAL, 254)]))  # agent 마스크: goal 차단

        # winros_bridge 처럼 한 번에 한 대
        mid = self.ids[self._rr % len(self.ids)]
        self._rr += 1
        arr = MultiAgentInfoArray()
        arr.header.stamp = now; arr.header.frame_id = "map"
        a = MultiAgentInfo()
        a.header.stamp = now; a.header.frame_id = "map"
        a.machine_id = mid
        a.type_id = "AMR_MANIPULATOR_2P_TRAY"
        a.mode = "auto"
        a.status = AgentStatus(phase=AgentStatus.STATUS_MOVING)
        a.current_pose.header.frame_id = "map"
        a.current_pose.pose.orientation.w = 1.0
        if mid == BLOCK_ID:
            a.current_pose.pose.position.x = GOAL[0]      # goal 위에 서 있다
            a.current_pose.pose.position.y = GOAL[1]
        elif mid == SELF_ID:
            pass                                          # 원점
        else:
            a.current_pose.pose.position.x = -4.0         # goal 에서 멀다
            a.current_pose.pose.position.y = -4.0 + 0.2 * (mid % 5)
        arr.agents.append(a)
        self.p_agents.publish(arr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--neighbors", type=int, default=8,
                    help="라운드로빈할 총 로봇 대수")
    ap.add_argument("--secs", type=float, default=20.0)
    ap.add_argument("--drop-blocker", action="store_true",
                    help="중간에 막는 로봇의 발행을 끊어 TTL 만료를 확인한다")
    a = ap.parse_args()

    src = open(os.path.join(
        WS, "src/amhs/software/replan_monitor/src/path_validator_node.cpp"),
        encoding="utf-8").read()
    has_fix = "agent_cache_" in src
    print(f"병합/TTL 수정 적용: {has_fix}")

    ids = [SELF_ID, BLOCK_ID] + [i for i in range(11, 11 + a.neighbors)][:max(0, a.neighbors - 2)]
    print(f"라운드로빈 대상: {ids}  (막는 로봇 = {BLOCK_ID})")

    # [주의] "ros2 run" 으로 띄우면 terminate() 가 래퍼만 죽이고 노드가 남는다.
    # 남은 인스턴스가 같은 토픽에 계속 발행해 측정이 통째로 오염된다.
    # 실행 파일을 직접 띄우고 프로세스 그룹째 정리한다.
    exe_path = os.path.join(WS, "install/replan_monitor/lib/replan_monitor/path_validator_node")
    if not os.path.exists(exe_path):
        print(f"실행 파일이 없다: {exe_path}")
        return 2

    # pgrep -f 는 패턴 문자열을 담은 셸 명령줄까지 잡는다.
    # 실행 파일로 시작하는 프로세스만 센다.
    left = [ln for ln in subprocess.run(
                ["pgrep", "-a", "-f", "path_validator_node"],
                capture_output=True, text=True).stdout.splitlines()
            if len(ln.split(None, 1)) > 1
            and ln.split(None, 1)[1].startswith(exe_path)]
    if left:
        print(f"이미 떠 있는 path_validator 가 {len(left)}개 있다. 먼저 정리할 것.")
        for ln in left:
            print("   ", ln)
        return 2

    cmd = [exe_path, "--ros-args", "--params-file", PARAMS,
           "-p", f"self_machine_id:={SELF_ID}"]
    log = open("/tmp/pv_cache.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)

    rclpy.init()
    h = H(ids)
    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(h)
    threading.Thread(target=exe.spin, daemon=True).start()

    try:
        time.sleep(6.0)          # 노드 기동 + 코스트맵/TF 채우기
        h.reset()
        if a.drop_blocker:
            time.sleep(a.secs / 2.0)
            before = h.result()
            h.ids = [i for i in h.ids if i != BLOCK_ID]   # 막는 로봇 발행 중단
            print(f"  BLOCK_ID {BLOCK_ID} 발행 중단 "
                  f"(그 전까지 귀속 {sum(1 for m in before[0] if m == BLOCK_ID)}회)")
            h.reset()
            time.sleep(a.secs / 2.0)
        else:
            time.sleep(a.secs)
        hits, statics = h.result()
    finally:
        import signal
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        time.sleep(1.5)
        log.close()
        h.destroy_node()
        rclpy.shutdown()

    correct = sum(1 for m in hits if m == BLOCK_ID)
    wrong = len(hits) - correct
    total = correct + wrong + statics
    print(f"\n  agent 로 귀속 (machine_id={BLOCK_ID}) : {correct}")
    if wrong:
        print(f"  agent 로 귀속했으나 다른 ID        : {wrong}")
    print(f"  정적 장애물로 떨어짐 (replan)      : {statics}")
    print(f"  합계                               : {total}")
    if total:
        print(f"\n  귀속 성공률: {100.0*correct/total:.0f}%   "
              f"(로봇 {len(ids)}대, 100% 이어야 정상)")
    ok = total > 0 and correct == total
    print(f"  [{'OK' if ok else 'NG'}] 막고 있는 로봇으로 항상 귀속된다")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
