#!/usr/bin/env python3
"""[09-26] 후진 관련 변경점 단위시험 — 통합 판(40분 × 3) 전에 로직이 의도대로인지, 헛점이 없는지 확인한다.

    source install/setup.bash && ROS_DOMAIN_ID=90 python3 verify_retreat_v2_units.py

대상 (모두 sim 복제본 fleet_decision_node.py / 후진 BT):
  A. V2.35 후퇴 도달 판정 — 목표 거리에 비례한 허용 오차 (0.3 m 후퇴가 출발하자마자 '도달' 로 끝나던 버그)
  B. V2.33b 필요 후진 거리 — 이웃 앞길(10점, 짧으면 연장)과 내 몸체의 겹침
  C. V2.34/34b 후진 공통 관문 — 정적 끼임 / 앞길 겹침 / 구역 점유 / 상호 정지 / 조정 대기
  D. 관문이 후진 입구 두 곳에 걸리는지, 이미 시작한 기동의 다음 단계는 막지 않는지
  E. V2.26c 교차로 탈출 연결 — 진입 보류(V2.26)가 꺼져 있어도 탈출(V2.26b)이 불리는지
  F. 이웃 정지 시간(_agent_still) — 자세 이력(3 s)보다 긴 정지를 잴 수 있는지
  G. V2.36 BT 구조 — 곡선 후진 가지가 최상단에 있고, 성공을 돌려주지 않고, 쓰는 키가 모두 정의돼 있는지
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import math
import time
import os
import sys
import xml.etree.ElementTree as ET
from collections import deque

import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from robot_interfaces.msg import MultiAgentInfo, AgentStatus

from multi_agent_behavior.fleet_decision_node import FleetDecisionNode

FAIL = 0


def check(name, cond, detail=""):
    global FAIL
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}")
    if not cond:
        FAIL += 1


def path(pts, frame="map"):
    p = Path()
    p.header.frame_id = frame
    for (x, y) in pts:
        ps = PoseStamped()
        ps.header.frame_id = frame
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.w = 1.0
        p.poses.append(ps)
    return p


def agent(mid, x, y, yaw=0.0, pts=(), area=0, occ=False, phase=AgentStatus.STATUS_MOVING):
    a = MultiAgentInfo()
    a.machine_id = mid
    a.type_id = "AMR_MANIPULATOR_2P_TRAY"
    a.current_pose.pose.position.x, a.current_pose.pose.position.y = float(x), float(y)
    a.current_pose.pose.orientation.z = math.sin(yaw / 2)
    a.current_pose.pose.orientation.w = math.cos(yaw / 2)
    a.status.phase = phase
    a.truncated_path = path(pts)
    a.area_id = area
    a.occupancy = occ
    return a


def line(x0, y0, yaw, n=10, step=0.05):
    """현장 이웃 앞길처럼 10점짜리 짧은 경로 (기본 0.45 m)."""
    return [(x0 + i * step * math.cos(yaw), y0 + i * step * math.sin(yaw)) for i in range(n)]


def set_agents(n, *agents):
    n._cached_agents = {int(a.machine_id): a for a in agents}


def main():
    rclpy.init(args=["--ros-args", "-p", "v2_enable:=true", "-p", "operator_priority_enable:=false", "-p", "my_machine_id:=1", "-p", "use_sim_time:=false",
                     "-p", "yield_bt_enable:=true", "-p", "retreat_need_enable:=true",
                     "-p", "retreat_gate_enable:=true", "-p", "yield_reach_frac:=0.3",
                     "-p", "junction_escape_enable:=true", "-p", "junction_exit_enable:=false",
                     "-p", "retreat_gate_mutual_sec:=20.0"])
    n = FleetDecisionNode()
    pose = [0.0, 0.0, 0.0]
    n._own_pose = lambda: tuple(pose)
    n._yield_target_ok = lambda me, x, y: True          # 지도 검사는 이 시험의 대상이 아니다
    now = n.get_clock().now()

    # ------------------------------------------------------------------
    print("[A] V2.35 후퇴 도달 판정")
    n._yield_publish(now, (-0.3, 0.0, 0.0, "시험 0.3 m"))
    check("0.3 m 목표 → 허용 오차 0.09 m", abs(n._yield_tol - 0.09) < 1e-6, f"{n._yield_tol:.3f}")
    n._v2_yield_tick()
    check("출발 직후에는 '도달' 아님 (이전 버그: 0.4 m 안이라 즉시 완료)", n._yield_active is True)
    pose[0] = -0.15
    n._v2_yield_tick()
    check("절반(0.15 m) 갔을 때도 아직 진행 중", n._yield_active is True)
    pose[0] = -0.25
    n._v2_yield_tick()
    check("0.05 m 남으면 완료", n._yield_active is False and n._backup_state == "succeeded")
    pose[0] = 0.0
    n._backup_state = "idle"
    n._yield_publish(now, (-2.0, 0.0, 0.0, "시험 2.0 m"))
    check("2.0 m 목표 → 상한 0.4 m 유지", abs(n._yield_tol - 0.4) < 1e-6, f"{n._yield_tol:.3f}")
    n._yield_publish(now, (-0.1, 0.0, 0.0, "시험 0.1 m"))
    check("0.1 m 목표 → 하한 0.05 m", abs(n._yield_tol - 0.05) < 1e-6, f"{n._yield_tol:.3f}")
    n._yield_finish(True, "시험 정리")
    n._backup_state = "idle"
    saved = n.yield_reach_frac
    n.yield_reach_frac = 0.0
    n._yield_publish(now, (-0.3, 0.0, 0.0, "기존 동작"))
    n._v2_yield_tick()
    check("frac=0(기존 동작) 이면 0.3 m 목표는 즉시 완료 — 버그 재현", n._yield_active is False)
    n.yield_reach_frac = saved
    n._backup_state = "idle"

    # ------------------------------------------------------------------
    print("[B] V2.33b 필요 후진 거리 (나는 원점, +x 를 봄, 후진 방향 -x)")
    me = (0.0, 0.0, 0.0)
    cases = [
        ("정면 대치(앞길 0.45 m, 나를 향함)", [agent(2, 1.2, 0.0, math.pi, line(1.2, 0.0, math.pi))], (1.0, 1)),
        ("교차(0.6 m 옆을 +y 로)", [agent(2, 0.6, -1.0, math.pi / 2, line(0.6, -1.0, math.pi / 2))], (0.3, 1)),
        ("교차(0.3 m 옆, 더 물러나야)", [agent(2, 0.3, -1.0, math.pi / 2, line(0.3, -1.0, math.pi / 2))], (0.5, 1)),
        ("뒤따라옴(물러나면 가까워짐)", [agent(2, -1.0, 0.0, 0.0, line(-1.0, 0.0, 0.0))], (0.3, 1)),
        ("앞길 없는 정면 로봇(방향만)", [agent(2, 1.0, 0.0, math.pi, [])], (1.0, 1)),
        ("멀리 있는 로봇", [agent(2, 5.0, 5.0, 0.0, line(5.0, 5.0, 0.0))], (0.3, 0)),
        ("옆 차선 평행(1.0 m 옆)", [agent(2, 0.5, 1.0, 0.0, line(0.5, 1.0, 0.0))], (0.3, 0)),
    ]
    for name, ags, want in cases:
        set_agents(n, *ags)
        got = n._retreat_need(me, -1.0, 0.0)
        check(name, abs(got[0] - want[0]) < 1e-6 and got[1] == want[1], f"{tuple(round(v, 2) for v in got)} 기대 {want}")
    set_agents(n, agent(1, 0.0, 0.0, 0.0, line(0.0, 0.0, 0.0)), agent(2, 5.0, 5.0))
    check("자기 자신은 이웃으로 치지 않는다", n._retreat_need(me, -1.0, 0.0) == (0.3, 0))

    # ------------------------------------------------------------------
    print("[C] V2.34/34b 후진 공통 관문")
    t_now = n.get_clock().now()
    n._agent_still = {}
    n._own_hist = deque(maxlen=600)

    def me_stuck(sec):
        n._own_hist.clear()
        t = t_now.nanoseconds * 1e-9
        n._own_hist.extend([(t - sec - 10, 2.0, 0.0), (t - sec, 0.1, 0.0), (t - 0.5, 0.0, 0.0)])

    def neighbour_still(mid, x, y, sec):
        a = agent(mid, x, y, 0.0, line(x, y, 0.0))
        for i in range(int(sec) + 1):
            n._v2_record_agent(a, t_now - Duration(seconds=sec - i))
        return a

    n.is_processing_goal_occupied_pause = False
    me_stuck(30)
    set_agents(n, agent(1, 0, 0), agent(2, 5.0, 5.0))
    ok, why = n._retreat_gate()
    check("정적 끼임(1.5 m 안에 이웃 없음) → 허용", ok, why)
    n.is_processing_goal_occupied_pause = True
    ok, why = n._retreat_gate()
    check("이웃 없음 + 목표 점유 대기 중 → 보류(끼임이 아니라 기다리는 중)", not ok, why)
    n.is_processing_goal_occupied_pause = False
    set_agents(n, agent(1, 0, 0), agent(2, 1.2, 0.0, math.pi, line(1.2, 0.0, math.pi)))
    ok, why = n._retreat_gate()
    check("정면 대치(내가 앞길을 막음) → 허용", ok, why)
    a2 = agent(2, 0.5, 1.0, 0.0, line(0.5, 1.0, 0.0))
    for i in range(10):                                   # 이웃은 움직이는 중 (0.5 m/s)
        a2.current_pose.pose.position.x = 0.5 + 0.5 * i
        n._v2_record_agent(a2, t_now - Duration(seconds=9 - i))
    a2.current_pose.pose.position.x = 0.5
    set_agents(n, agent(1, 0, 0), a2)
    ok, why = n._retreat_gate()
    check("옆 차선 평행 통과(막지 않음, 이웃은 움직임) → 보류", not ok, why)
    set_agents(n, agent(1, 0, 0, area=3, occ=True), agent(2, 0.5, 1.0, 0.0, line(0.5, 1.0, 0.0), area=3, occ=False))
    ok, why = n._retreat_gate()
    check("내가 구역 점유 + 같은 구역 대기 로봇 → 허용", ok, why)
    set_agents(n, agent(1, 0, 0, area=3, occ=True), agent(2, 0.5, 1.0, 0.0, line(0.5, 1.0, 0.0), area=0))
    n._agent_still = {}
    ok, why = n._retreat_gate()
    check("구역 점유만(대기 로봇 없음) → 보류", not ok, why)
    n._agent_still = {}
    a2 = neighbour_still(2, 0.5, 1.0, 30)
    set_agents(n, agent(1, 0, 0), a2)
    me_stuck(30)
    ok, why = n._retreat_gate()
    check("가까운 이웃과 둘 다 30 s 정지(상호 정지) → 허용", ok, why)
    me_stuck(10)
    ok, why = n._retreat_gate()
    check("이웃은 30 s 정지, 나는 10 s → 보류", not ok, why)
    n._agent_still = {}
    a2 = neighbour_still(2, 0.5, 1.0, 10)
    me_stuck(30)
    ok, why = n._retreat_gate()
    check("나는 30 s 정지, 이웃은 10 s → 보류", not ok, why)
    n.retreat_gate_enable = False
    check("관문 꺼짐 → 판정 없이 허용", n._retreat_gate_check("_v2_unwedge_tick") is True)
    n.retreat_gate_enable = True

    # ------------------------------------------------------------------
    print("[D] 관문이 후진 입구에 걸리는가")
    n._agent_still = {}
    me_stuck(30)
    a2 = agent(2, 0.5, 1.0, 0.0, line(0.5, 1.0, 0.0))
    for i in range(10):
        a2.current_pose.pose.position.x = 0.5 + 0.5 * i
        n._v2_record_agent(a2, t_now - Duration(seconds=9 - i))
    a2.current_pose.pose.position.x = 0.5
    set_agents(n, agent(1, 0, 0), a2)                     # 보류돼야 하는 상황
    n._backup_state = "idle"
    n._gate_denied = 0
    n.current_robot_status = "DRIVING"                    # BT 후퇴 경로를 쓰는 상태 (IDLE/READY 면 직선 기동으로 빠진다)
    gate_calls = []
    orig_gate_check = n._retreat_gate_check
    n._retreat_gate_check = lambda caller: gate_calls.append(caller) or orig_gate_check(caller)
    calls = []
    orig_yield_start = n._yield_start
    n._yield_start = lambda now_, away=None: calls.append("yield_start") or True

    def _v2_unwedge_tick():                               # 규칙 이름을 흉내 낸 호출자
        n._backup_send(n.get_clock().now())

    def _maneuver_next():                                 # 이미 시작한 기동의 다음 단계
        n._backup_send(n.get_clock().now())

    _v2_unwedge_tick()
    check("규칙에서 부른 _backup_send → 보류, failed 로 정리", n._backup_state == "failed" and n._gate_denied == 1 and not calls,
          f"state={n._backup_state} denied={n._gate_denied} calls={calls}")
    n._backup_state = "idle"
    _maneuver_next()
    check("기동 다음 단계(_maneuver_next) → 관문 건너뜀, 후퇴 진행", gate_calls == ["_v2_unwedge_tick"] and calls == ["yield_start"],
          f"gate_calls={gate_calls} calls={calls}")
    n._backup_state = "idle"
    calls.clear()
    n._backup_send(n.get_clock().now(), dist=0.2)
    check("남은 거리 이어 가기(dist 지정) → 관문 건너뜀, 후퇴 진행", gate_calls == ["_v2_unwedge_tick"] and calls == ["yield_start"],
          f"gate_calls={gate_calls} calls={calls}")

    def _junction_escape():
        return n._retreat_along_history(n.get_clock().now(), 1.2, None)

    calls.clear()
    r = _junction_escape()
    check("규칙에서 부른 _retreat_along_history → 관문 판정, False, 후진 없음",
          r is False and not calls and gate_calls[-1] == "_junction_escape", f"gate_calls={gate_calls}")
    n._yield_start = orig_yield_start
    n._retreat_gate_check = orig_gate_check
    n._backup_state = "idle"

    # ------------------------------------------------------------------
    print("[E] V2.26c 교차로 탈출 연결")
    esc = []
    orig_esc = n._junction_escape
    n._junction_escape = lambda now_, area: esc.append(area)
    set_agents(n, agent(1, 0, 0, area=5, occ=True))
    n.junction_exit_enable, n.junction_escape_enable = False, True
    n._v2_junction_exit_tick()
    check("진입 보류 꺼짐 + 탈출 켜짐 → 탈출 호출(이전 버그: 0회)", esc == [5], f"{esc}")
    esc.clear()
    n.junction_exit_enable, n.junction_escape_enable = False, False
    n._v2_junction_exit_tick()
    check("둘 다 꺼짐 → 호출 없음", esc == [])
    n.junction_exit_enable, n.junction_escape_enable = True, True
    n._v2_junction_exit_tick()
    check("둘 다 켜짐(v228) → 탈출 호출", esc == [5])
    esc.clear()
    set_agents(n, agent(1, 0, 0, area=5, occ=False))
    n.junction_exit_enable, n.junction_escape_enable = False, True
    n._v2_junction_exit_tick()
    check("구역 접근 중(점유 아님) → 탈출 호출 없음", esc == [])
    n._junction_escape = orig_esc
    n.junction_exit_enable = False

    # ------------------------------------------------------------------
    print("[F] 이웃 정지 시간 (_agent_still)")
    n._agent_still = {}
    t_now = n.get_clock().now()
    a9 = agent(9, 3.0, 3.0)
    for i in range(26):
        n._v2_record_agent(a9, t_now - Duration(seconds=25 - i))
    s = n._agent_stuck_sec(9, t_now)
    check("25 s 제자리 → 약 25 s (자세 이력 3 s 보다 길게)", abs(s - 25.0) < 0.6, f"{s:.1f}")
    a9.current_pose.pose.position.x = 3.5
    n._v2_record_agent(a9, t_now)
    check("0.5 m 움직이면 0 으로", n._agent_stuck_sec(9, t_now) < 0.1)
    a9.current_pose.pose.position.x = 3.6
    n._v2_record_agent(a9, t_now + Duration(seconds=5))
    check("0.1 m 흔들림은 정지로 본다(5 s)", abs(n._agent_stuck_sec(9, t_now + Duration(seconds=5)) - 5.0) < 0.1)
    check("소식이 2 s 넘게 끊기면 0", n._agent_stuck_sec(9, t_now + Duration(seconds=9)) == 0.0)
    check("기록 없는 이웃 → 0", n._agent_stuck_sec(42, t_now) == 0.0)

    # ------------------------------------------------------------------
    print("[G] V2.36 BT 구조 (moduler32_v2_yield_top2.xml)")
    here = os.path.dirname(os.path.abspath(__file__))
    bt = _SP.AMHS + "/software/navigation/amr_navigation2/amr_bringup/behavior_trees/moduler32_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold.xml"  # amhs BT
    root = ET.parse(bt).getroot()
    main = [b for b in root if b.get("ID") == "MainTree"][0]
    top = list(main)
    check("MainTree 의 유일한 자식 = ReactiveFallback", len(top) == 1 and top[0].tag == "ReactiveFallback")
    rf = list(top[0])
    check("첫 자식 = ForceFailure(후진 가지), 둘째 = 기존 NavigateRecovery",
          len(rf) == 2 and rf[0].tag == "ForceFailure" and rf[1].tag == "RecoveryNode" and rf[1].get("name") == "NavigateRecovery")
    seq = list(rf[0])[0]
    kids = list(seq)
    check("가지의 첫 노드 = /request_yield 하트비트 확인(YieldFlagFresh — CheckFlagCondition 은 QoS·소비 문제로 못 쓴다)",
          kids[0].tag == "YieldFlagFresh" and kids[0].get("flag_topic") == "/request_yield")
    check("가지 안에 CheckFlagCondition 이 남아 있지 않다", seq.find(".//CheckFlagCondition") is None)
    cf = [el.get("name") for el in root.iter("CheckFlagCondition") if el.get("flag_topic") == "/request_yield"]
    check("BT 전체에서 /request_yield 를 CheckFlagCondition(TRANSIENT_LOCAL)로 구독하는 곳이 없다(하트비트 QoS 불일치 방지)",
          not cf, f"{cf}")
    fp = seq.find(".//ReactiveSequence/FollowPath")
    rs = seq.find(".//ReactiveSequence")
    check("FollowPath 는 ReactiveSequence(플래그, FollowPath) 안에 있다 — 플래그가 꺼지면 멈춘다",
          fp is not None and list(rs)[0].tag == "YieldFlagFresh")
    check("FollowPath 컨트롤러 = ControllerSelector 가 채운 {yield_controller}", fp is not None and fp.get("controller_id") == "{yield_controller}")
    sel = seq.find("ControllerSelector")
    check("ControllerSelector 가 {yield_controller} 를 채운다",
          sel is not None and sel.get("selected_controller") == "{yield_controller}")
    planners = [c.get("planner_id") for c in seq.iter("ComputePathToPose")]
    check("후진 플래너 A→B (cfg_reverse_planner → cfg_reverse_planner_b)", planners == ["{cfg_reverse_planner}", "{cfg_reverse_planner_b}"], f"{planners}")
    text = open(bt).read()
    defined = set()
    for el in root.iter():
        for k in ("output_key", "selected_controller", "path", "goal", "output_path", "output_goals"):
            v = el.get(k)
            if v:
                defined.add(v.strip("{}"))
    used = set()
    for el in seq.iter():
        for k, v in el.attrib.items():
            if v.startswith("{") and v.endswith("}") and k not in ("error_code_id",):
                used.add(v.strip("{}"))
    missing = sorted(u for u in used if u not in defined and u != "node")
    check("가지가 읽는 블랙보드 키가 모두 어디선가 정의된다", not missing, f"없음: {missing}")
    known = set(el.tag for b in root for el in b.iter() if b.get("ID") != "MainTree") | {
        "ReactiveFallback", "ForceFailure", "ReactiveSequence", "Sequence", "Fallback", "Wait", "RecoveryNode",
        "YieldFlagFresh"}                                # yield_bt_nodes 에 새로 등록(gtest 로 따로 검증)
    unknown = sorted(set(el.tag for el in rf[0].iter()) - known)
    check("가지에 쓴 노드 종류가 모두 이 트리의 다른 곳에서도 쓰이는 것(등록된 플러그인)", not unknown, f"{unknown}")
    old = bt[:-4] + "_bk260927.xml"   # amhs: 이관 전 원본 BT
    check("기존 BT 파일은 그대로(최상단 후진 가지 없음)", "YieldTopOrNavigate" not in open(old).read())

    # ------------------------------------------------------------------
    print("[H] V2.36d 후퇴·회복 토픽 QoS — 1회성 트리거는 TRANSIENT_LOCAL, 주기 하트비트는 VOLATILE (사용자 원칙)")
    from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy
    from std_msgs.msg import Bool
    want = {"/request_yield": QoSDurabilityPolicy.VOLATILE, "/yield_goal": QoSDurabilityPolicy.VOLATILE,
            "/recovery_cmd_clear": QoSDurabilityPolicy.TRANSIENT_LOCAL, "/recovery_cmd_maneuver_a": QoSDurabilityPolicy.TRANSIENT_LOCAL}
    for topic, d in want.items():
        dur = [i.qos_profile.durability for i in n.get_publishers_info_by_topic(topic)]
        check(f"{topic} 발행 QoS = {d.name}", dur and all(x == d for x in dur), f"{dur}")
    tl = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
    vol = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.VOLATILE)

    def collect(nodes, sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            for x in nodes:
                rclpy.spin_once(x, timeout_sec=0.05)

    probe = rclpy.create_node("recov_probe")
    rec = []
    probe.create_subscription(Bool, "/recovery_cmd_clear", lambda m: rec.append(m.data), tl)
    collect([probe], 1.5)
    check("회복 명령(트리거): 노드가 뜬 뒤 늦게 붙은 TRANSIENT_LOCAL 구독자도 초기값 false 를 받는다", rec[-1:] == [False], f"{rec}")
    yprobe = rclpy.create_node("yield_probe")
    got = []
    yprobe.create_subscription(Bool, "/request_yield", lambda m: got.append(m.data), vol)
    collect([yprobe], 0.8)
    check("후퇴 플래그(하트비트): 후퇴 전에는 아무것도 흐르지 않는다(잔여값 없음)", got == [], f"{got}")
    n.current_robot_status = "DRIVING"
    n._backup_state = "idle"
    n._yield_publish(n.get_clock().now(), (-0.5, 0.0, 0.0, "H 시험"))
    t_end = time.time() + 1.6
    while time.time() < t_end:
        rclpy.spin_once(yprobe, timeout_sec=0.05)
        n._v2_yield_beat()
        time.sleep(0.45)
    check("후퇴 중에는 true 하트비트가 계속 흐른다", len(got) >= 3 and all(got), f"{len(got)}개")
    n._yield_finish(True, "H 시험 끝")
    collect([yprobe], 0.5)
    check("후퇴가 끝나면 false", got[-1:] == [False], f"마지막 {got[-1:]}")
    late = []
    yprobe2 = rclpy.create_node("yield_probe2")
    yprobe2.create_subscription(Bool, "/request_yield", lambda m: late.append(m.data), vol)
    collect([yprobe2], 1.0)
    check("끝난 뒤 늦게 붙은 구독자에게는 아무것도 재전달되지 않는다", late == [], f"{late}")
    for x in (probe, yprobe, yprobe2):
        x.destroy_node()

    # ------------------------------------------------------------------
    print("[I] V2.37 종료 상태의 BT 후진 금지 / 관제 정지(/nav_pause_flag) 중 후진 금지")
    n._yield_bt_fail_t = None
    n.yield_bt_active_only = False
    n.current_robot_status = "SUCCEEDED"
    check("설정 꺼짐: SUCCEEDED 에서도 BT 후진(기존 동작 — 실패 원인)", n._yield_bt_ready(n.get_clock().now()) is True)
    n.yield_bt_active_only = True
    for st, want in (("SUCCEEDED", False), ("CANCELED", False), ("FAILED", False), ("READY", False), ("IDLE", False),
                     ("DRIVING", True), ("PAUSED", True), ("RECOVERY_RUNNING", True), ("RECEIVED_GOAL", True)):
        n.current_robot_status = st
        check(f"설정 켜짐: {st:16s} → BT 후진 {'사용' if want else '안 씀(직접 기동)'}", n._yield_bt_ready(n.get_clock().now()) is want)
    subs = n.get_subscriptions_info_by_topic("/nav_pause_flag")
    check("/nav_pause_flag 구독 = TRANSIENT_LOCAL (1회성 트리거)",
          subs and all(x.qos_profile.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL for x in subs), f"{[x.qos_profile.durability for x in subs]}")
    pnode = rclpy.create_node("nav_pause_probe")
    ppub = pnode.create_publisher(Bool, "/nav_pause_flag", tl)
    ppub.publish(Bool(data=True))
    t_end = time.time() + 1.0
    while time.time() < t_end and not n._nav_paused:
        rclpy.spin_once(n, timeout_sec=0.1)
    check("관제 pause(true) 수신", n._nav_paused is True)
    n.respect_nav_pause = True
    n.retreat_gate_enable = False
    check("관제 정지 중 → 관문이 꺼져 있어도 후진 보류", n._retreat_gate_check("_v2_unwedge_tick") is False)
    n.retreat_gate_enable = True
    n._backup_state = "idle"
    n.current_robot_status = "DRIVING"
    calls = []
    orig_ys = n._yield_start
    n._yield_start = lambda now_, away=None: calls.append(1) or True

    def _v2_unwedge_tick():
        n._backup_send(n.get_clock().now())
    _v2_unwedge_tick()
    check("관제 정지 중 규칙의 _backup_send → failed, 후진 없음(직선 BackUp 도 안 나감)", n._backup_state == "failed" and not calls)
    n.respect_nav_pause = False
    n.retreat_gate_enable = False
    check("respect_nav_pause 꺼짐 → 기존 동작(보류 안 함)", n._retreat_gate_check("_v2_unwedge_tick") is True)
    n.respect_nav_pause = True
    ppub.publish(Bool(data=False))
    t_end = time.time() + 1.0
    while time.time() < t_end and n._nav_paused:
        rclpy.spin_once(n, timeout_sec=0.1)
    check("관제 resume(false) 수신 → 다시 허용", n._nav_paused is False and n._retreat_gate_check("_v2_unwedge_tick") is True)
    n._yield_start = orig_ys
    n.retreat_gate_enable = True
    pnode.destroy_node()

    # ------------------------------------------------------------------
    print("[J] 후방 사전 검사 _rear_blocked (직선 BackUp·DriveOnHeading 을 보내기 전) — 09-27 충돌 안전 점검")
    from nav_msgs.msg import OccupancyGrid

    def grid(cells, res=0.02, size=200, unknown=()):
        g = OccupancyGrid()
        g.info.resolution = res
        g.info.width = g.info.height = size
        g.info.origin.position.x = g.info.origin.position.y = -size * res / 2
        data = [0] * (size * size)
        for (x, y, v) in cells:
            i = int((x - g.info.origin.position.x) / res); j = int((y - g.info.origin.position.y) / res)
            data[j * size + i] = v
        for (x, y) in unknown:
            i = int((x - g.info.origin.position.x) / res); j = int((y - g.info.origin.position.y) / res)
            data[j * size + i] = -1
        n._lc_grid = g
        n._lc_data = data
        n._lc_at = n.get_clock().now()

    n.rear_check_enable = True
    n._lc_odom = (0.0, 0.0, 0.0)                         # 원점, +x 를 봄 → 후진은 -x
    n._lc_fp = [(0.32, 0.315), (0.32, -0.315), (-0.315, -0.315), (-0.315, 0.315)]   # 현장 발자국
    rear = -0.315
    wall = [(rear - 0.30, y / 100.0, 100) for y in range(-60, 61, 1)]      # 뒤 0.30 m, 폭 1.2 m 벽
    grid([])
    check("빈 지도 → 막힘 아님", n._rear_blocked(0.5) is False)
    grid(wall)
    check("벽 0.30 m 뒤, 후진 0.2 m → 막힘 아님", n._rear_blocked(0.2) is False)
    r = n._rear_blocked(0.3)
    check("벽 0.30 m 뒤, 후진 0.3 m → 막힘(여유 +5 cm 포함)", r is True, f"막힌 지점 {n._rear_block_at} m")
    check("  막힌 지점은 벽에 닿는 거리(0.28~0.32 m) — 여유 거리 없이 '닿는 곳'에서 판정", r is True and 0.26 <= n._rear_block_at <= 0.32, f"{n._rear_block_at}")
    grid([(rear - 0.20, 0.0, 100)])
    check("몸체 한가운데 뒤 좁은 기둥(2 cm) 0.20 m 뒤, 후진 0.2 m → 막힘(몸체 안쪽 칸까지 본다)", n._rear_blocked(0.2) is True, f"{n._rear_block_at}")
    grid([(rear - 0.10, y / 100.0, 99) for y in range(-60, 61)])
    check("inscribed(99) 칸만 0.10 m 뒤 → 막힘으로 보지 않는다(LETHAL 기준, 여유 거리 없음)", n._rear_blocked(0.3) is False)
    grid([], unknown=[(rear - 0.10, 0.0)])
    check("unknown 칸 → 막힘으로 본다(nav2 NO_INFORMATION 과 같게)", n._rear_blocked(0.3) is True)
    grid(wall)
    n._lc_at = n.get_clock().now() - Duration(seconds=5.0)
    check("지도가 3 s 넘게 오래됨 → 판단 불가(None) → 호출자는 그대로 보낸다", n._rear_blocked(0.3) is None)
    grid([(0.32 + 0.15, y / 100.0, 100) for y in range(-60, 61)])
    check("전진 방향(sign=+1): 앞 0.15 m 벽, 전진 0.2 m → 막힘", n._rear_blocked(0.2, sign=1.0) is True)
    check("전진 방향 검사는 뒤를 보지 않는다(뒤로 0.5 m → 막힘 아님)", n._rear_blocked(0.5) is False)

    # ------------------------------------------------------------------
    print("[L] 시험용 후진 입력(/fleet_decision/test_retreat) — 규칙과 같은 입구로 들어가는가 (V2.39 후진 감시는 중복이라 뺐다)")
    from std_msgs.msg import String as _S
    check("기본값에서는 시험 입력 구독이 없다", not n.get_subscriptions_info_by_topic("/fleet_decision/test_retreat"))
    got = []
    orig_bs = n._backup_send
    n._backup_send = lambda now_, dist=None: got.append(dist)
    n._on_test_retreat(_S(data='{"kind":"backup","dist":1.0,"speed":0.3}'))
    check("backup 요청 → _backup_send(dist=1.0), 속도 0.3 반영", got == [1.0] and abs(n.yield_backoff_speed - 0.3) < 1e-9, f"{got} {n.yield_backoff_speed}")
    n._backup_send = orig_bs
    n.yield_backoff_speed = 0.1
    pose[0], pose[1], pose[2] = 0.0, 0.0, 0.0
    n.current_robot_status = "DRIVING"
    n._on_test_retreat(_S(data='{"kind":"yield","dist":0.8}'))
    check("yield 요청 → 곡선 후진 시작, 목표는 뒤 0.8 m", n._yield_active and abs(n._yield_target[0] + 0.8) < 1e-6 and abs(n._yield_target[1]) < 1e-6, f"{n._yield_target}")
    n._yield_finish(True, "L 시험 끝")
    n._backup_state = "idle"
    n._on_test_retreat(_S(data='잘못된 입력'))
    check("해석 못 하는 입력 → 무시(예외 없음)", True)

    print(f"\n결과: {'모두 통과' if FAIL == 0 else f'{FAIL}건 실패'}")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if FAIL else 0)


if __name__ == "__main__":
    main()
