#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gz sim 통합 검증용 종합 기록기.

GZ_SIM_TEST_PLAN.md 의 S1~S8 이 공통으로 필요로 하는 관측을 한 곳에서 모은다.
netns 밖(호스트)에서 돌린다. JSONL 로 흘려 쓰므로 언제든 읽을 수 있다.

    python3 sim_metrics_recorder.py --out /tmp/simmetrics.jsonl
    python3 sim_metrics_recorder.py --summary /tmp/simmetrics.jsonl   # 집계만
"""
import argparse
import collections
import hashlib
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy,
                       QoSDurabilityPolicy)
from nav_msgs.msg import Path
from action_msgs.msg import GoalStatusArray
from rcl_interfaces.msg import Log
from std_msgs.msg import Bool, String, UInt8
from robot_interfaces.msg import PathAgentCollisionInfo, PathStaticCollisionInfo

# fleet_decision / path_validator 로그에서 잡아낼 표지들
# 롱런 사후 집계용. 각 수정분이 "실제로 자극을 받았는지" 를 여기서 센다.
# 문구를 바꾸면 soak_report.py 의 판정도 같이 손봐야 한다.
LOG_MARKERS = {
    # [09-28 OP·NS·RR] 관제 우선·nav_stuck·정적 재시도 초기화. 가장 앞에 두어 일반 마커보다 먼저 잡는다.
    "op_회수":          "[OP] fleet 기동 회수",
    "op_불허":          "[OP] fleet 기동 불허",
    "op_사전불허":      "[OP] 기동 조건은 됐지만 불허",   # [09-28 1번 _op_may] 공지·부수 효과 전에 불허 (공지 없음)
    "op_pause해제":     "[OP] 관제 pause 해제",
    "op_도킹":          "[OP] 도킹",
    "retry_reset":      "[retry reset]",
    "정적_자리벗어남":  "정적 해제 지점에서",
    "정적_새상황":      "그 자리를 벗어났었다",
    "ns_timeout":       "TIMEOUT 발생",
    "ns_추적시작":      "위치 트래킹을 시작",
    "ns_추적중지":      "위치 트래킹을 중지",
    "ns_pause":         "관제 pause: 무진전 시계",
    "ns_pause해제":     "초를 빼고 이어서",
    # [정책 v2] sim 실험군 (fleet_policy_v2). 앞에 두어 일반 마커보다 먼저 잡히게 한다.
    "v2_결정":          "[V2 decide]",
    "v2_감속":          "[V2] speed limit",
    "v2_속도복원":      "[V2] speed restored",
    "v2_정지격상":      "→ PAUSE (",
    "v2_aging":         "[V2] aging",
    "v2_무진전보고":    "[V2 no-progress]",
    "v2_M6_자기발자국": "[V2 M-6]",
    "v2_M11_같은자리":  "같은 자리 재차단",
    "v2_match재결정":   "match 상대가 정지",
    "v2_순환":          "[V2 cycle]",
    "v2_밀어내기":      "[V2 push]",
    "v2_이력후퇴":      "[V2 retreat]",
    # A-1 / A-1b
    "watchdog":        "[watchdog]",
    "정지완료발행":     "nav_stop_complete published",
    # B-2b 잠금 대상 재평가
    "재평가":           "잠금 대상 변경",
    "대상캐시":         "New Agent Collision Data Cached",
    # B-5 캐시 TTL (양 노드)
    # [함정] 세 노드가 모두 "... 소식 끊김 ..." 을 찍는다. 첫 매칭에서 끊으므로(break)
    # 패턴이 겹치면 전부 앞 항목으로 귀속된다 — 롱런 2·3차에서 pv 만료 24건이 fd 로
    # 잡혀 "B-5 pv SKIP" 이 났다. 노드별 접두사로 서로 배타적이게 둔다.
    # [B-7] agent 쪽 재시도 상한 / 재진입 이어받기 (2026-09-18)
    "agent_replan시도":  "agent replan 시도",
    "agent_상한보고":    "agent replan 상한 도달",
    "agent_이어받기":    "같은 상대(",
    "agent_추적초기화":  "agent 재시도 추적 초기화",
    "캐시만료_fd":      "[on_agents] agent",     # fleet_decision_node
    "캐시만료_pv":      "[agents] agent",        # path_validator_node
    "캐시만료_al":      "[AgentLayer] agent",    # global/local costmap (AL-1 수정 후 추가)
    # B-4 부동 상대 격하
    "격하":             "스스로 움직일 수 없는 상태",
    "격하_fallback":    "target_id is 0. Fallback to WAIT",
    # C-1 goal 점유
    "goal점유pause":    "Goal is occupied. Forcing Pause",
    "lastgoal점유pause": "last Goal is occupied. Forcing Pa",
    "goal점유타임아웃": "Goal Occupied detected timeout",
    # 정적 진동 방어
    "진동_이어받기":    "짧은 간격",
    "진동_초기화":      "다른 상황으로 본다",
    "진동_replan시도":  "replan 시도 ",
    "진동_에스컬레이션": "자력 우회 불가",
    "정적_타임아웃":    "Obstacle detected timeout",
    "정적_조기재개":    "Path clear for",
    # agent 쪽 상태머신
    "agent_pause시작":  "[Phase 0] Sequence Locked",
    "agent_조기재개":   "Early Resume after waiting",
    "agent_타임아웃":   "[Phase 2] Agent Timeout reached",
    # [B-6/B-7] agent 쪽 조치 발행과 재개. 정적 쪽과 달리 재시도 횟수를 세는
    # 곳이 없어서, 같은 상대에게 몇 번이나 replan 을 쐈는지는 이 마커로만 센다.
    "agent_조치발행":   "[Phase 2] Publishing command",
    "agent_재개":       "[Phase 3] Stabilization complete",
}


# [09-28 OP] fleet 기동 시작 공지 (decision_state). 이것이 보이면 --signal-dir 의 man_<mid> 에 시각을 적는다
# (하네스 relay 의 --pause-on-maneuver / --stop-on-maneuver 가 본다).
MANEUVER_START = ("RETREAT", "] escape", "BACKOFF ")
MANEUVER_EXCLUDE = ("failed", "FAILED", "skip")


class Rec(Node):
    def __init__(self, out, signal_file=None):
        super().__init__("sim_metrics_recorder")
        self.f = open(out, "w", buffering=1, encoding="utf-8")
        self.signal_file = signal_file
        self._goal_state = {}
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(String, "/decision_state", self._decision, 10)
        self.create_subscription(String, "/robot_status",
                                 lambda m: self._w("robot_status", m.data), 10)
        self.create_subscription(Bool, "/nav_stop_complete",
                                 lambda m: self._w("nav_stop_complete", m.data), 10)
        self.create_subscription(UInt8, "/stop_command",
                                 lambda m: self._w("stop_command", int(m.data)), 10)
        self.create_subscription(UInt8, "/main_stop_command",
                                 lambda m: self._w("main_stop_command", int(m.data)), 10)
        self.create_subscription(Bool, "/controller_pause_flag",
                                 lambda m: self._w("controller_pause_flag", bool(m.data)),
                                 latched)
        self.create_subscription(Bool, "/request_replan",
                                 lambda m: self._w("request_replan", bool(m.data)), latched)
        self.create_subscription(PathAgentCollisionInfo, "/path_agent_collision_info",
                                 self._agent, 10)
        self.create_subscription(PathStaticCollisionInfo, "/path_static_collision_info",
                                 self._static, 10)
        # [B-7] replan 을 쏜 뒤 경로가 실제로 바뀌는가. 바뀌지 않으면 같은 곳에
        # 다시 막히고, agent 쪽에는 이를 세는 카운터가 없어 무한히 반복된다.
        self.create_subscription(Path, "/plan", self._plan, 10)
        self.create_subscription(Log, "/rosout", self._rosout, 100)
        # [09-28 OP] 관제 pause 래치, 도킹, goal 제거·reroute 요청, behavior_server 기동(BackUp·DriveOnHeading·Spin)
        self.create_subscription(Bool, "/nav_pause_flag",
                                 lambda m: self._w("nav_pause_flag", bool(m.data)), latched)
        # request_reroute 발행은 VOLATILE 이라 TRANSIENT_LOCAL 구독과 안 맞는다 → 셋 다 VOLATILE 로 받는다
        for t in ("/remove_first_goals", "/remove_passed_goals", "/request_reroute"):
            self.create_subscription(Bool, t, lambda m, _t=t: self._w(_t.strip("/"), bool(m.data)), 10)
        try:
            from docking_monitoring_msgs.msg import DockingMonitoring
            self._dock_last = None
            self.create_subscription(DockingMonitoring, "ros2_dock_monitoring_data", self._dock, 10)
        except ImportError:
            pass
        for act in ("backup", "drive_on_heading", "spin"):
            self.create_subscription(GoalStatusArray, f"/{act}/_action/status",
                                     lambda m, _a=act: self._action(_a, m), latched)
        self.get_logger().info(f"recording -> {out}")

    def _decision(self, m):
        self._w("decision_state", m.data)
        if (self.signal_file and any(p in m.data for p in MANEUVER_START)
                and not any(p in m.data for p in MANEUVER_EXCLUDE)):
            with open(self.signal_file, "w") as fh:
                fh.write(m.data[:200] + "\n")

    def _dock(self, m):
        v = (bool(m.ros_dock_docking), bool(m.ros_dock_docking_complete))
        if v != self._dock_last:
            self._dock_last = v
            self._w("dock", {"docking": v[0], "complete": v[1]})

    def _action(self, act, m):
        """goal 상태가 바뀔 때만 적는다 (1 ACCEPTED 2 EXECUTING 3 CANCELING 4 SUCCEEDED 5 CANCELED 6 ABORTED)."""
        for st in m.status_list:
            gid = bytes(st.goal_info.goal_id.uuid).hex()[:8]
            if self._goal_state.get((act, gid)) != st.status:
                self._goal_state[(act, gid)] = st.status
                self._w("behavior", {"action": act, "goal": gid, "status": int(st.status)})

    def _w(self, topic, value):
        self.f.write(json.dumps({"t": time.time(), "topic": topic, "value": value},
                                ensure_ascii=False) + "\n")

    def _agent(self, m):
        note = m.note[0] if m.note else ""
        if "non_collision" in note:
            self._w("agent_collision", {"clear": True})
        else:
            self._w("agent_collision",
                    {"clear": False,
                     "ids": [int(i) for i in m.machine_id],
                     "ttc": [round(float(v), 2) for v in m.ttc_first],
                     "goal_occ": bool(m.is_goal_occupied),
                     "last_goal_occ": bool(m.is_last_goal_occupied)})

    def _plan(self, m):
        """경로의 지문. 점 개수/길이/거친 해시로 '같은 경로인가' 를 판정한다."""
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        ln = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                 for i in range(len(pts) - 1))
        sig = hashlib.md5(
            b"".join(b"%d,%d;" % (int(x * 10), int(y * 10)) for x, y in pts)
        ).hexdigest()[:10]
        self._w("plan", {"n": len(pts), "len": round(ln, 2), "sig": sig,
                         "end": [round(pts[-1][0], 2), round(pts[-1][1], 2)] if pts else None})

    def _static(self, m):
        self._w("static_collision",
                {"replan": bool(m.replan_request),
                 "goal_occ": bool(m.is_goal_occupied),
                 "last_goal_occ": bool(m.is_last_goal_occupied),
                 "ready": bool(m.is_status_ready)})

    def _rosout(self, m):
        for key, pat in LOG_MARKERS.items():
            if pat in m.msg:
                self._w("log:" + key, {"node": m.name, "msg": m.msg[:220]})
                break


def summarize(path):
    ev = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    ev.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    if not ev:
        print("기록 없음")
        return 1
    t0, t1 = ev[0]["t"], ev[-1]["t"]
    print(f"기간 {t1 - t0:.0f}초, 이벤트 {len(ev)}건\n")

    c = collections.Counter(e["topic"] for e in ev)
    print("[토픽별 건수]")
    for k, v in sorted(c.items()):
        print(f"  {k:26} {v}")

    print("\n[/decision_state StopType 분포]")
    st = collections.Counter(e["value"].split(":")[0].strip()
                             for e in ev if e["topic"] == "decision_state"
                             and "PAUSE" in e["value"])
    for k, v in sorted(st.items(), key=lambda x: -x[1]):
        print(f"  {k:12} {v}")
    if not st:
        print("  (없음)")

    print("\n[agent 귀속 vs 정적 처리]")
    agent_hit = sum(1 for e in ev if e["topic"] == "agent_collision"
                    and not e["value"]["clear"])
    static_replan = sum(1 for e in ev if e["topic"] == "static_collision"
                        and e["value"]["replan"])
    tot = agent_hit + static_replan
    print(f"  agent 귀속 {agent_hit} / 정적 replan {static_replan}"
          + (f"  -> 귀속률 {100.0*agent_hit/tot:.0f}%" if tot else ""))
    ids = collections.Counter()
    for e in ev:
        if e["topic"] == "agent_collision" and not e["value"]["clear"]:
            ids.update(e["value"]["ids"])
    if ids:
        print(f"  귀속된 machine_id: {dict(ids)}")

    print("\n[정지 통지 정합]")
    ms = sum(1 for e in ev if e["topic"] == "main_stop_command")
    sc = sum(1 for e in ev if e["topic"] == "stop_command")
    nsc = sum(1 for e in ev if e["topic"] == "nav_stop_complete")
    print(f"  main_stop {ms} / stop_command {sc} / nav_stop_complete {nsc}")

    print("\n[로그 표지]")
    for key in LOG_MARKERS:
        n = sum(1 for e in ev if e["topic"] == "log:" + key)
        flag = ""
        if key == "watchdog" and n:
            flag = "  <-- 정상 경로에서는 0 이어야 한다"
        print(f"  {key:16} {n}{flag}")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/tmp/simmetrics.jsonl")
    ap.add_argument("--summary", default=None, metavar="JSONL")
    ap.add_argument("--signal-file", default=None,
                    help="[09-28 OP] fleet 기동 시작 공지가 보이면 이 파일에 적는다 (relay --pause-on-maneuver 용)")
    a = ap.parse_args()
    if a.summary:
        return summarize(a.summary)
    rclpy.init()
    n = Rec(a.out, a.signal_file)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.f.close()
        n.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
