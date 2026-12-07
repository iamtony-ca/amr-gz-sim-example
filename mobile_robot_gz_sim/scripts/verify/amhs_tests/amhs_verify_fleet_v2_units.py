#!/usr/bin/env python3
"""fleet_decision v2 (sim 실험군) 순수 함수 단위시험 — sim 없이 노드를 띄워 합성 입력으로 판정을 확인한다.

    source install/setup.bash && python3 verify_fleet_v2_units.py

확인하는 것: 이웃 속도 추정(자세 이력), 정지 분류, 같은 경로 겹침 비율(호송/대향/교차),
상호 차단 판정, 동적 우선순위(aging), 결정 트리 v2 의 모드·대기시간, 속도 명령 되돌리기.
"""
import math
import sys
import time

import rclpy
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from robot_interfaces.msg import MultiAgentInfo, AgentStatus, ModifierControl

from multi_agent_behavior.fleet_decision_node import (
    FleetDecisionNode, MovingCommand, MovingStopType, SAME_PATH, DIFFERENT_PATH)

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


def agent(mid, x, y, yaw=0.0, phase=AgentStatus.STATUS_MOVING, pts=()):
    a = MultiAgentInfo()
    a.machine_id = mid
    a.type_id = "AMR_MANIPULATOR_2P_TRAY"
    a.current_pose.pose.position.x, a.current_pose.pose.position.y = float(x), float(y)
    a.current_pose.pose.orientation.z = math.sin(yaw / 2)
    a.current_pose.pose.orientation.w = math.cos(yaw / 2)
    a.status.phase = phase
    a.truncated_path = path(pts)
    return a


def main():
    rclpy.init(args=["--ros-args", "-p", "v2_enable:=true", "-p", "operator_priority_enable:=false", "-p", "my_machine_id:=2", "-p", "use_sim_time:=false"])
    n = FleetDecisionNode()
    t0 = n.get_clock().now()

    # 자기 자세는 TF 대신 고정값으로 바꿔 끼운다
    n._own_pose = lambda: (0.0, 0.0, 0.0)

    print("[1] 이웃 속도 추정")
    a1 = agent(1, 0.0, 2.0)
    for i in range(8):
        a1.current_pose.pose.position.x = 0.5 * i * 0.2      # 0.5 m/s
        n._v2_record_agent(a1, t0 + Duration(seconds=0.2 * i))
    now = t0 + Duration(seconds=1.4)
    sp = n._agent_speed(1, now)
    check("0.5 m/s 추정", sp is not None and abs(sp - 0.5) < 0.05, f"{sp}")
    check("moving 분류", n._agent_stop_class(a1, now) == "moving")
    a3 = agent(3, 5.0, 5.0, phase=AgentStatus.STATUS_PAUSE)
    for i in range(8):
        n._v2_record_agent(a3, t0 + Duration(seconds=0.2 * i))
    check("PAUSE 정지 = yielding", n._agent_stop_class(a3, now) == "yielding")
    a4 = agent(4, 5.0, 5.0, phase=AgentStatus.STATUS_LOADING)
    for i in range(8):
        n._v2_record_agent(a4, t0 + Duration(seconds=0.2 * i))
    check("LOADING 정지 = working", n._agent_stop_class(a4, now) == "working")
    a5 = agent(5, 5.0, 5.0, phase=AgentStatus.STATUS_ERROR)
    check("ERROR = immobile", n._agent_stop_class(a5, now) == "immobile")
    a6 = agent(6, 5.0, 5.0, phase=AgentStatus.STATUS_MOVING)
    for i in range(8):
        n._v2_record_agent(a6, t0 + Duration(seconds=0.2 * i))
    check("MOVING 인데 속도 0 = yielding (phase 지연)", n._agent_stop_class(a6, now) == "yielding")

    print("[2] 같은 경로 판정 (겹침 비율)")
    n._own_path = path([(i * 0.25, 0.0) for i in range(20)])       # 동쪽 5 m
    n._own_path_t = n.get_clock().now()
    convoy = agent(1, 2.0, 0.1, pts=[(2.0 + i * 0.5, 0.1) for i in range(10)])
    check("호송(같은 방향, 0.1 m 옆) = SAME", n._same_path_v2(convoy) == SAME_PATH)
    headon = agent(1, 4.0, 0.0, yaw=math.pi, pts=[(4.0 - i * 0.5, 0.0) for i in range(10)])
    check("대향(같은 선, 반대 방향) = DIFFERENT", n._same_path_v2(headon) == DIFFERENT_PATH)
    cross = agent(1, 2.5, -2.0, yaw=math.pi / 2, pts=[(2.5, -2.0 + i * 0.5) for i in range(10)])
    check("교차 = DIFFERENT", n._same_path_v2(cross) == DIFFERENT_PATH)
    n._own_path = path([(i * 0.25, 0.0) for i in range(12)] + [(3.0, i * 0.25) for i in range(1, 9)])  # ㄱ 자
    corner = agent(1, 1.0, 0.1, pts=[(1.0 + i * 0.5, 0.1) for i in range(5)] + [(3.1, i * 0.5) for i in range(1, 6)])
    check("모서리 호송 = SAME (v1 벡터 비교는 실패하던 경우)", n._same_path_v2(corner) == SAME_PATH)

    print("[3] 상호 차단·우선순위")
    blocker = agent(1, 3.0, 0.0, yaw=math.pi, phase=AgentStatus.STATUS_PAUSE,
                    pts=[(3.0 - i * 0.5, 0.0) for i in range(8)])   # 경로가 (0,0) 을 지난다
    check("상대 경로가 내 발자국을 지남 = blocked_by_me", n._target_blocked_by_me(blocker))
    away = agent(1, 3.0, 3.0, phase=AgentStatus.STATUS_PAUSE, pts=[(3.0 + i * 0.5, 3.0) for i in range(8)])
    check("상대 경로가 멀다 = not blocked", not n._target_blocked_by_me(away))
    now2 = n.get_clock().now()
    check("id 우선: my 2 vs target 1 → 상대 우선", not n._i_have_priority(blocker, now2))
    n._v2_pause_since = now2 - Duration(seconds=70)          # 내가 70 s 째 PAUSE
    n._agent_pause_since.pop(1, None)
    check("aging: 내가 60 s 넘게 기다림, 상대 0 → 내가 우선", n._i_have_priority(blocker, now2))
    n._agent_pause_since[1] = now2 - Duration(seconds=130)   # 상대는 130 s 째 PAUSE (level 2)
    check("aging: 상대가 더 오래 기다림 → 상대 우선", not n._i_have_priority(blocker, now2))
    n._v2_pause_since = None
    n._agent_pause_since.pop(1, None)

    print("[4] 결정 트리 v2")
    n._own_path = path([(i * 0.25, 0.0) for i in range(20)])
    n._own_path_t = n.get_clock().now()
    n._cached_agents = {}
    n._agent_hist.clear(); n._agent_pause_since.clear(); n._agent_stop_since.clear()   # [1] 의 이력이 섞이지 않게
    # (a) 교차, 상대 주행 중, 상대 id 3 (내가 우선), 충돌점 2 m 앞 → TYPE_10 / slow / 30 s
    a = agent(3, 2.0, -1.5, yaw=math.pi / 2, pts=[(2.0, -1.5 + i * 0.5) for i in range(10)])
    tn = n.get_clock().now()
    for i in range(8):
        a.current_pose.pose.position.y = -1.5 + 0.1 * i
        n._v2_record_agent(a, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[3] = a
    n.latest_agent_collision_xy = (2.0, 0.0)
    cmd, st = n._decide_obstacle_action(3, (2.0, 0.0))
    check("(a) 교차·주행·우선 → TYPE_10 slow 30 s",
          st == MovingStopType.TYPE_10 and n._v2_pending_mode == "slow" and n._v2_pending_timeout == 30.0,
          f"{st.name} {n._v2_pending_mode} {n._v2_pending_timeout}")
    # (b) 같은 상황, 충돌점 0.5 m → pause, 10 s
    n.latest_agent_collision_xy = (0.5, 0.0)
    cmd, st = n._decide_obstacle_action(3, (0.5, 0.0))
    check("(b) 가까운 충돌점 → pause 10 s", n._v2_pending_mode == "pause" and n._v2_pending_timeout == 10.0,
          f"{n._v2_pending_mode} {n._v2_pending_timeout}")
    # (c) 호송: 같은 경로, 선두 주행 0.4 m/s, id 1 → TYPE_2 match 100 s
    b = agent(1, 2.0, 0.05, pts=[(2.0 + i * 0.5, 0.05) for i in range(10)])
    for i in range(8):
        b.current_pose.pose.position.x = 2.0 + 0.08 * i
        n._v2_record_agent(b, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[1] = b
    n.latest_agent_collision_xy = (2.0, 0.0)
    cmd, st = n._decide_obstacle_action(1, (2.0, 0.0))
    check("(c) 호송 선두 주행 → TYPE_2 match", st == MovingStopType.TYPE_2 and n._v2_pending_mode == "match",
          f"{st.name} {n._v2_pending_mode} {n._v2_pending_timeout}")
    # (d) 호송 선두 정지(PAUSE) → TYPE_12, 60 s
    c = agent(1, 2.0, 0.05, phase=AgentStatus.STATUS_PAUSE, pts=[(2.0 + i * 0.5, 0.05) for i in range(10)])
    n._agent_hist.pop(1, None)
    for i in range(8):
        n._v2_record_agent(c, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[1] = c
    cmd, st = n._decide_obstacle_action(1, (2.0, 0.0))
    check("(d) 호송 선두 정지 → TYPE_12 60 s", st == MovingStopType.TYPE_12 and n._v2_pending_timeout == 60.0,
          f"{st.name} {n._v2_pending_timeout}")
    # (e) 우선 로봇(id 1) 이 PAUSE 로 내 발자국을 지나는 경로 → 상호 차단, TYPE_9 10 s
    d = agent(1, 3.0, 0.0, yaw=math.pi, phase=AgentStatus.STATUS_PAUSE, pts=[(3.0 - i * 0.5, 0.0) for i in range(8)])
    n._agent_hist.pop(1, None)
    for i in range(8):
        n._v2_record_agent(d, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[1] = d
    n._own_path = path([(i * 0.25, 1.0) for i in range(20)])   # 내 경로는 다른 선 (같은 경로 아님)
    n._own_path_t = n.get_clock().now()
    cmd, st = n._decide_obstacle_action(1, (2.0, 0.0))
    check("(e) 상호 차단 → TYPE_9 10 s", st == MovingStopType.TYPE_9 and n._v2_pending_timeout == 10.0,
          f"{st.name} {n._v2_pending_timeout} {n._v2_reason}")
    # (e2) 관제 cross_agent_id 가 나(2) 인 정지 우선 로봇 → 상호 차단 확정, TYPE_9 10 s
    d2 = agent(1, 3.0, 3.0, phase=AgentStatus.STATUS_PAUSE, pts=[(3.0 + i * 0.5, 3.0) for i in range(8)])  # 경로는 나를 안 지남
    d2.cross_agent_id = 2
    n._agent_hist.pop(1, None)
    for i in range(8):
        n._v2_record_agent(d2, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[1] = d2
    cmd, st = n._decide_obstacle_action(1, (2.0, 0.0))
    check("(e2) cross_agent_id=me → 상호 차단 TYPE_9 10 s", st == MovingStopType.TYPE_9 and n._v2_pending_timeout == 10.0 and 'cross_agent_id' in n._v2_reason,
          f"{st.name} {n._v2_pending_timeout} {n._v2_reason[:40]}")
    # (f) 정지 상대(작업 중) 내가 우선 → TYPE_10 2 s (우회)
    e = agent(3, 2.0, 0.0, phase=AgentStatus.STATUS_LOADING, pts=[])
    n._agent_hist.pop(3, None)
    for i in range(8):
        n._v2_record_agent(e, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[3] = e
    cmd, st = n._decide_obstacle_action(3, (2.0, 0.0))
    check("(f) 작업 중 정지, 내가 우선 → TYPE_10 2 s", st == MovingStopType.TYPE_10 and n._v2_pending_timeout == 2.0,
          f"{st.name} {n._v2_pending_timeout}")
    # (g) v2_enable=false → v1 트리 (자기 레코드 없음 → DIFFERENT → id 비교 → TYPE_10, 2 s)
    n.v2_enable = False
    cmd, st = n._decide_obstacle_action(3, (2.0, 0.0))
    check("(g) v2 off → v1 TYPE_10", st == MovingStopType.TYPE_10 and n._pause_timeout_for(cmd) == 2.0)
    n.v2_enable = True

    print("[5] 속도 명령")
    sent = []
    n.pub_speed_ctrl.publish = lambda m: sent.append((m.command_type, m.linear_value, m.angular_value))
    ext = ModifierControl(); ext.command_type = ModifierControl.TYPE_SPEED_LIMIT; ext.linear_value = 0.15; ext.angular_value = 0.5
    n._on_speed_ctrl(ext)
    n._v2_mode = "slow"; n._v2_apply_speed(n.get_clock().now())
    check("slow → LIMIT 0.1", sent[-1][0] == 1 and abs(sent[-1][1] - 0.1) < 1e-6)
    echo = ModifierControl(); echo.command_type = 1; echo.linear_value = 0.1; echo.angular_value = 0.3
    n._on_speed_ctrl(echo)
    check("자기 에코는 외부값으로 안 잡힘", n._external_speed_ctrl is ext)
    n._v2_restore_speed("test")
    check("복원 = 외부값 0.15", sent[-1][0] == 1 and abs(sent[-1][1] - 0.15) < 1e-6 and not n._speed_limited)

    print("[6] 교차 예측 감속")
    n._agent_hist.clear(); n._cached_agents = {}
    n._own_path = path([(i * 0.25, 0.0) for i in range(24)]); n._own_path_t = n.get_clock().now()
    n._own_twist.linear.x = 0.5
    n.current_robot_status = "DRIVING"
    n.is_processing_agent_pause = False
    tn = n.get_clock().now()
    x = agent(1, 2.5, -2.4, yaw=math.pi / 2, pts=[(2.5, -2.4 + i * 0.5) for i in range(10)])
    for i in range(8):
        x.current_pose.pose.position.y = -2.4 + 0.1 * i
        n._v2_record_agent(x, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[1] = x
    sent.clear()
    n._check_predicted_conflicts()
    check("동시 도착 예상, 상대 우선 → 미리 감속", n._pre_slow_active and sent and sent[-1][1] < 0.5, f"{sent[-1:] }")
    n._cached_agents[1].truncated_path = path([(6.0, -2.4 + i * 0.5) for i in range(10)])   # 경로가 안 만남
    n._check_predicted_conflicts()
    check("교차 없음 → 복원(외부값 0.15)", not n._pre_slow_active and abs(sent[-1][1] - 0.15) < 1e-6)
    n._cached_agents = {}
    x3 = agent(3, 2.5, -2.4, yaw=math.pi / 2, pts=[(2.5, -2.4 + i * 0.5) for i in range(10)])
    for i in range(8):
        x3.current_pose.pose.position.y = -2.4 + 0.1 * i
        n._v2_record_agent(x3, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[3] = x3
    n._check_predicted_conflicts()
    check("내가 우선(id 2 < 3) → 감속 안 함", not n._pre_slow_active)
    n._cached_agents = {}; n._agent_hist.clear()
    x4 = agent(1, 2.5, -2.4, yaw=math.pi / 2, pts=[(2.5, -2.4 + i * 0.25) for i in range(3)])   # 0.5 m 짜리 짧은 경로
    for i in range(8):
        x4.current_pose.pose.position.y = -2.4 + 0.1 * i
        n._v2_record_agent(x4, tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[1] = x4
    n._check_predicted_conflicts()
    check("짧은 상대 경로(0.5 m) 도 진행 방향 연장으로 예측", n._pre_slow_active)

    print("[8] [V2.1] 대기 순환 검출")
    n.cycle_detect_enable = True
    n._cached_agents = {}; n._agent_hist.clear(); n._agent_pause_since.clear(); n._agent_stop_since.clear()
    n._own_pose = lambda: (0.0, 0.0, 0.0)                      # 나(2) 는 (0,0) 에서 +x 를 본다
    tn = n.get_clock().now()
    def stopped(mid, x, y, yaw, cross=0):
        a = agent(mid, x, y, yaw=yaw, phase=AgentStatus.STATUS_PAUSE)
        a.cross_agent_id = cross
        for i in range(8):
            n._v2_record_agent(a, tn - Duration(seconds=1.6 - 0.2 * i))
        n._cached_agents[mid] = a
        return a
    # 3-순환: 나(2) → 3 (내 앞 1.5 m, 북쪽을 봄) → 1 (3 의 북쪽 1.5 m, 서쪽을 봄) → 나 (1 의 남서 2.1 m)
    stopped(3, 1.5, 0.0, math.pi / 2)
    stopped(1, 1.5, 1.5, math.pi)
    n.is_processing_agent_pause = True; n._locked_target_id = 3; n._v2_mode = "pause"
    ch = n._detect_cycle(tn)
    check("3-순환 검출 (2→3→1→2)", ch == [2, 3, 1], f"{ch}")
    check("후진 순번: id 큰 쪽부터 → 나(2) 는 1번", ch is not None and n._cycle_rank(ch) == 1)
    # 1 이 동쪽을 보면(나를 안 봄) 순환이 아니다
    n._cached_agents[1] = stopped(1, 1.5, 1.5, 0.0)
    check("상대가 나를 안 보면 순환 없음", n._detect_cycle(tn) is None)
    # 관제 cross_agent_id 로 닫히는 2-순환: 3 이 '나(2) 때문' 이라고 보고
    n._cached_agents[3] = stopped(3, 1.5, 0.0, math.pi / 2, cross=2)
    ch = n._detect_cycle(tn)
    check("cross_agent_id 로 2-순환 (2→3→2)", ch == [2, 3], f"{ch}")
    check("2-순환 후진 순번: 3 이 먼저, 나는 1번", n._cycle_rank(ch) == 1)
    # 주행 중인 상대는 간선을 만들지 않는다
    mv = agent(3, 1.5, 0.0, yaw=math.pi / 2, phase=AgentStatus.STATUS_MOVING); mv.cross_agent_id = 2
    for i in range(8):
        n._v2_record_agent(agent(3, 1.5, 0.0 + 0.1 * i, yaw=math.pi / 2), tn - Duration(seconds=1.6 - 0.2 * i))
    n._cached_agents[3] = mv
    check("주행 중 상대 → 순환 없음", n._detect_cycle(tn) is None)
    # goal 점유(정적) 대기: 잠긴 상대가 없어도 내 전방 반경 안 정지 로봇을 '기다리는 상대' 로 본다
    n.is_processing_agent_pause = False; n._locked_target_id = 0
    n.is_processing_last_goal_occupied_pause = True
    n._cached_agents = {}; n._agent_hist.clear()
    stopped(3, 1.6, 0.3, math.pi / 2, cross=2)
    ch = n._detect_cycle(tn)
    check("goal 점유 대기 중 2-순환 (전방 정지 로봇이 나를 보고)", ch == [2, 3], f"{ch}")
    # 나를 빼고 도는 고리(3↔1) 는 내 일이 아니다
    n._cached_agents = {}; n._agent_hist.clear()
    stopped(3, 1.5, 0.0, math.pi / 2, cross=1); stopped(1, 1.5, 1.5, -math.pi / 2, cross=3)
    check("나를 빼고 도는 고리 → None", n._detect_cycle(tn) is None)
    n.is_processing_last_goal_occupied_pause = False

    print("[9] [V2.1] 이력 후퇴 계획·밀어내기 양보")
    tn = n.get_clock().now(); tsec = tn.nanoseconds * 1e-9
    n._own_hist.clear()
    # 서쪽에서 동쪽으로 3 m 달려와 (0,0) 에서 북동(45°) 을 보고 섰다
    for i in range(7):
        n._own_hist.append((tsec - 14 + 2 * i, -3.0 + 0.5 * i, 0.0))
    n._own_hist.append((tsec - 1, 0.0, 0.0))
    n._own_pose = lambda: (0.0, 0.0, math.pi / 4)
    tg = n._retreat_target(2.0)
    check("이력 2 m 뒤 = (-2,0)", tg is not None and abs(tg[0] + 2.0) < 0.05 and abs(tg[1]) < 0.05, f"{tg}")
    pl = n._plan_retreat(2.0)
    check("45° 틀어져 있으면 spin(135°)+drive", pl is not None and [k for k, _ in pl["steps"]] == ["spin", "drive"]
          and abs(abs(pl["steps"][0][1]) - 3 * math.pi / 4) < 0.05, f"{pl}")
    n._own_pose = lambda: (0.0, 0.0, 0.0)                  # 동쪽을 보면 온 길이 바로 뒤 → backup
    pl = n._plan_retreat(2.0)
    check("온 길이 바로 뒤 → backup", pl is not None and [k for k, _ in pl["steps"]] == ["backup"], f"{pl}")
    n._own_pose = lambda: (0.0, 0.0, math.pi)              # 서쪽을 보면 바로 앞 → drive
    pl = n._plan_retreat(2.0)
    check("온 길이 바로 앞 → drive", pl is not None and [k for k, _ in pl["steps"]] == ["drive"], f"{pl}")
    # 보고한 로봇이 온 길(서쪽) 에 있으면 이력 후보는 기각되고 반대쪽(동쪽 = 바로 뒤) BackUp 을 고른다
    pl = n._plan_retreat(2.0, away_from=(-2.5, 0.0))
    check("보고 로봇이 온 길 쪽 → 이력 기각, 멀어지는 backup", pl is not None and pl["cand"] == "back"
          and [k for k, _ in pl["steps"]] == ["backup"] and pl["target"][0] > 1.5, f"{pl}")
    pl = n._plan_retreat(2.0, away_from=(2.5, 0.0))
    check("보고 로봇이 반대쪽 → 이력(앞) drive 유지", pl is not None and pl["cand"] == "hist", f"{pl}")
    n._own_pose = lambda: (0.0, 0.0, math.pi / 2)          # 북쪽을 보고, 보고 로봇이 남쪽 2 m: 이력(서) 도 0.83 m 멀어지므로 이력 우선
    pl = n._plan_retreat(2.0, away_from=(0.0, -2.0))
    check("이력(서) 이 0.5 m 이상 멀어지면 이력 우선 (spin+drive)", pl is not None and pl["cand"] == "hist"
          and [k for k, _ in pl["steps"]] == ["spin", "drive"], f"{pl}")
    # 온 길이 남쪽이고 보고 로봇도 남쪽 → 이력·뒤 모두 가까워짐 → 앞(북) 으로
    n._own_hist.clear()
    for i in range(7):
        n._own_hist.append((tsec - 14 + 2 * i, 0.0, -3.0 + 0.5 * i))
    n._own_hist.append((tsec - 1, 0.0, 0.0))
    pl = n._plan_retreat(2.0, away_from=(0.0, -2.5))
    check("온 길·뒤가 모두 보고 로봇 쪽 → 앞(북) drive", pl is not None and pl["cand"] == "ahead"
          and [k for k, _ in pl["steps"]] == ["drive"], f"{pl}")
    pl = n._plan_retreat(2.0, away_from=(0.0, 2.5))
    check("보고 로봇이 북쪽 → 이력(남) = backup", pl is not None and pl["cand"] == "hist"
          and [k for k, _ in pl["steps"]] == ["backup"], f"{pl}")
    # 무진전 시간: 마지막 1 s 만 (0,0) 근처
    n._own_hist.clear()
    for i in range(20):
        n._own_hist.append((tsec - 20 + i, 0.0 if i >= 8 else -3.0 + 0.4 * i, 0.0))
    st = n._stuck_sec(tn)
    check("무진전 12 s", 11.0 <= st <= 13.5, f"{st:.1f}")
    # 밀어내기 조건: 우선 로봇 1 이 cross_agent_id=2(나) 보고, 정지, 나는 12 s 무진전, 조정 대기 아님, status DRIVING
    n.push_yield_enable = True; n.is_processing_agent_pause = False; n.is_processing_replan_pause = False
    n.current_robot_status = 'RECOVERY_RUNNING'; n.nav_stop_complete_ = True; n._backup_state = "idle"
    n._cached_agents = {}; n._agent_hist.clear(); n._agent_pause_since.clear(); n._agent_stop_since.clear()
    a1 = agent(1, 2.0, 0.0, yaw=math.pi, phase=AgentStatus.STATUS_PAUSE); a1.cross_agent_id = 2
    tn = n.get_clock().now()
    for i in range(9):
        n._v2_record_agent(a1, tn - Duration(seconds=8.0 - 1.0 * i))    # 8 s 째 정지, 마지막 표본은 지금 (속도 추정 유효)
    n._cached_agents[1] = a1
    sent = []
    n._retreat_along_history = lambda now, d, away=None: (sent.append(d) or True)
    n._v2_push_tick()
    check("우선 로봇의 보고 + 무진전 → 이력 후퇴 2 m", sent == [2.0] and n._push_paused, f"{sent}")
    n._push_paused = False; n._push_done.clear(); sent.clear()
    a3 = agent(3, 2.0, 0.0, yaw=math.pi, phase=AgentStatus.STATUS_PAUSE); a3.cross_agent_id = 2
    n._cached_agents = {3: a3}; n._agent_hist.clear(); n._agent_pause_since.clear(); n._agent_stop_since.clear()
    tn = n.get_clock().now()
    for i in range(9):
        n._v2_record_agent(a3, tn - Duration(seconds=8.0 - 1.0 * i))
    n._v2_push_tick()
    check("낮은 우선(3) 의 보고에는 안 물러남", sent == [])
    n._cached_agents = {1: a1}; n._agent_hist.clear(); n._agent_pause_since.clear(); n._agent_stop_since.clear(); tn = n.get_clock().now()
    for i in range(9):
        n._v2_record_agent(a1, tn - Duration(seconds=1.6 - 0.2 * i))    # 막 선 로봇(1.6 s) 의 보고 → 아직 안 물러남
    n._v2_push_tick()
    check("막 선 우선 로봇의 보고(1.6 s) 는 보류", sent == [])
    n._cached_agents = {1: a1}; n.is_processing_agent_pause = True
    n._v2_push_tick()
    check("내가 조정 대기 중이면 push 는 쉰다 (cycle/mutual 이 맡음)", sent == [])
    n.is_processing_agent_pause = False
    # 기하 판정: PATH_SEARCH(1) 로 서 있는 우선 로봇은 "나를 기다림" 이 아니다; PAUSE 로 5 s 이상 서서 나를 보면 맞다
    n._push_done.clear(); sent.clear()
    n._retreat_along_history = lambda now, d, away=None: (sent.append(d) or True)
    n._plan_retreat = lambda d, away=None: {"steps": [("drive", d)], "target": (-2.0, 0.0)}
    ps = agent(1, 2.0, 0.0, yaw=math.pi, phase=AgentStatus.STATUS_PATH_SEARCHING); ps.cross_agent_id = 0
    n._cached_agents = {1: ps}; n._agent_hist.clear(); n._agent_pause_since.clear(); n._agent_stop_since.clear()
    for i in range(8):
        n._v2_record_agent(ps, tn - Duration(seconds=1.6 - 0.2 * i))
    n._v2_push_tick()
    check("PATH_SEARCH 정지 상대(보고 없음) → push 안 함", sent == [])
    pz = agent(1, 2.0, 0.0, yaw=math.pi, phase=AgentStatus.STATUS_PAUSE); pz.cross_agent_id = 0
    n._cached_agents = {1: pz}; n._agent_hist.clear(); n._agent_pause_since.clear(); n._agent_stop_since.clear()
    for i in range(8):
        n._v2_record_agent(pz, tn - Duration(seconds=8.0 - 1.0 * i))
    n._v2_push_tick()
    check("PAUSE 로 7 s 서서 나를 보는 우선 로봇 → push", sent == [2.0], f"{sent}")

    print("[10] [V2.1] 기동 stop-and-go (사용자 09-20: 후방 장애물 → 정지, 비면 남은 거리 재개)")
    n.stopgo_enable = True; n.stopgo_retry_sec = 2.0; n.stopgo_max_sec = 30.0
    t0 = n.get_clock().now()
    n._backup_state = "running"; n._man_begin("backup", 1.2, t0)
    class FB: pass
    fb = FB(); fb.feedback = FB(); fb.feedback.distance_traveled = 0.5
    n._man_feedback(fb)
    check("장애물 중단 → waiting, 남은 0.7 m", n._man_aborted(t0, "test") and n._backup_state == "waiting"
          and abs(n._man_ctx["target"] - n._man_ctx["done"] - 0.7) < 1e-6, f"{n._man_ctx}")
    sent = []
    n._backup_send = lambda now, dist=None: sent.append(("backup", dist))
    n._v2_maneuver_tick()
    check("재시도 시각 전엔 재개 안 함", sent == [])
    n._man_ctx["next"] = t0 - Duration(seconds=1)
    n._v2_maneuver_tick()
    check("시각 지나면 남은 0.7 m 로 backup 재개", len(sent) == 1 and abs(sent[0][1] - 0.7) < 1e-6, f"{sent}")
    # 두 번째 중단, 누적 0.5+0.6 = 1.1 → 남은 0.1 이하 → 완료 취급(False)
    n._backup_state = "running"; n._man_ctx["resuming"] = True; n._man_begin("backup", 0.7, t0)
    fb.feedback.distance_traveled = 0.6; n._man_feedback(fb)
    check("남은 거리 0.1 m 이하면 재개 대신 완료", n._man_aborted(t0, "test") is False and n._man_ctx["target"] - n._man_ctx["done"] <= 0.1 + 1e-6)
    # 시한 초과 → 포기
    n._backup_state = "running"; n._man_ctx = None; n._man_begin("drive", 2.0, t0 - Duration(seconds=40))
    fb.feedback.distance_traveled = 0.2; n._man_feedback(fb)
    check("30 s 시한 초과 → 포기(False)", n._man_aborted(t0, "test") is False)
    n.stopgo_enable = False; n._man_ctx = None; n._backup_state = "idle"

    print("[11] [V2.1] BT 양보 후퇴 목표 고르기 (사용자 09-20: 이미 지나온 goal, 점유면 더 앞의 goal)")
    n.yield_bt_enable = True
    n._passed_goals.clear(); n._prev_goals = []
    n._cached_agents = {}; n._agent_hist.clear()

    def goals_path(pts):
        pth = Path(); pth.header.frame_id = "map"
        for (x, y) in pts:
            ps = PoseStamped(); ps.pose.position.x = float(x); ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            pth.poses.append(ps)
        return pth

    n._on_remaining_goals(goals_path([(-2.0, 0.0), (0.5, 0.0), (4.0, 0.0)]))
    n._on_remaining_goals(goals_path([(0.5, 0.0), (4.0, 0.0)]))
    check("목록 앞에서 사라진 goal = 지나온 goal", [round(g[0], 1) for g in n._passed_goals] == [-2.0], f"{list(n._passed_goals)}")
    n._on_remaining_goals(goals_path([(4.0, 0.0)]))
    check("두 번째도 순서대로 기록", [round(g[0], 1) for g in n._passed_goals] == [-2.0, 0.5], f"{list(n._passed_goals)}")

    n._own_pose = lambda: (1.0, 0.0, 0.0)          # 나는 (1,0), 막은 로봇은 앞쪽 (3,0)
    pick = n._pick_yield_goal((3.0, 0.0))
    check("가까운 지나온 goal(0.5 m)은 건너뛰고 (-2,0) 방향 선택", pick is not None and pick[0] < 0.0 and '지나온' in pick[3], f"{pick}")
    check("먼 goal 은 방향만 쓰고 거리를 자른다 (2.5 m)", pick is not None and abs(math.hypot(pick[0] - 1.0, pick[1]) - 2.5) < 0.05, f"{pick}")
    a9 = agent(9, -2.1, 0.2, phase=AgentStatus.STATUS_PAUSE)
    n._cached_agents = {9: a9}
    pick2 = n._pick_yield_goal((3.0, 0.0))
    check("그 goal 이 점유되면 이력 후보로 넘어간다", pick2 is None or '지나온' not in pick2[3], f"{pick2}")
    n._cached_agents = {}
    pick3 = n._pick_yield_goal((-5.0, 0.0))        # 막은 로봇이 뒤쪽이면 뒤로 가면 안 된다
    check("막은 로봇 쪽으로 가는 지나온 goal 은 제외", pick3 is None or '지나온' not in pick3[3], f"{pick3}")
    # 후퇴 진행 중 무진전 → 조기 실패, 그리고 조정 시퀀스 재잠금 시 정리
    n._own_pose = lambda: (1.0, 0.0, 0.0)
    n._passed_goals.clear(); n._passed_goals.append((-2.0, 0.0, 0.0))
    sent_flags = []
    n.pub_yield_flag.publish = lambda m: sent_flags.append(m.data)
    n.pub_yield_goal.publish = lambda m: None
    n.pub_ctrl_sel.publish = lambda m: None
    n.pub_cmd_resume.publish = lambda m: None
    t_y = n.get_clock().now()
    check("후퇴 시작", n._yield_start(t_y, (3.0, 0.0)) and n._yield_active and sent_flags == [True])
    n._yield_start_t = t_y - Duration(seconds=20)      # 20 s 경과, 위치 그대로
    n._yield_idx = max(0, len(n._yield_cands) - 1)     # 마지막 후보까지 쓴 상태 (순차 재시도 소진)
    n._v2_yield_tick()
    check("20 s 무진전 → 조기 실패, 플래그 내림", not n._yield_active and sent_flags[-1] is False
          and n._backup_state == "failed", f"{sent_flags}")
    n._backup_state = "idle"
    check("후퇴 재시작", n._yield_start(n.get_clock().now(), (3.0, 0.0)) and n._yield_active)
    n._yield_finish(False, "테스트: 조정 시퀀스 재잠금")
    check("재잠금 정리 시 플래그 false", not n._yield_active and sent_flags[-1] is False)
    n._yield_bt_fail_t = None
    n._backup_state = "idle"; n._yield_start(n.get_clock().now(), (3.0, 0.0))
    n._yield_finish(False, "테스트: 조정 시퀀스 재잠금")
    check("재잠금 실패는 BT 후퇴를 막지 않는다", n._yield_bt_ready(n.get_clock().now()))
    n._backup_state = "idle"; n._yield_start(n.get_clock().now(), (3.0, 0.0))
    n._yield_finish(False, "테스트: 후퇴 경로 없음")
    check("경로 실패 뒤에는 직선 기동으로 되돌린다", not n._yield_bt_ready(n.get_clock().now()))
    n._yield_bt_fail_t = n.get_clock().now() - Duration(seconds=100)
    check("90 s 지나면 다시 BT 후퇴", n._yield_bt_ready(n.get_clock().now()))
    n._passed_goals.clear(); n._passed_goals.append((-9.0, 0.0, 0.0))     # 10 m 뒤 goal
    pk = n._pick_yield_goal((3.0, 0.0))
    check("먼 지나온 goal 은 방향만 쓰고 2.5 m 로 자른다",
          pk is not None and '지나온' in pk[3] and abs(math.hypot(pk[0] - 1.0, pk[1]) - 2.5) < 0.05, f"{pk}")
    # [09-20] 후진 전용 플래너(ReverseReedsShepp) 는 앞쪽 목표를 못 푼다 → 뒤쪽 부채꼴만
    n.yield_bt_enable = True
    for _m in ('_plan_retreat', '_retreat_along_history'):
        n.__dict__.pop(_m, None)      # 앞 절에서 씌운 가짜를 벗긴다 (인스턴스 속성 제거 → 진짜 메서드)
    n._own_pose = lambda: (0.0, 0.0, 0.0)                 # 동쪽을 본다
    n._passed_goals.clear(); n._passed_goals.append((3.0, 0.0, 0.0))     # 앞쪽 3 m goal
    n._own_hist.clear()
    tsec2 = n.get_clock().now().nanoseconds * 1e-9
    for i in range(6):
        n._own_hist.append((tsec2 - 10 + 2 * i, 3.0 - 0.6 * i, 0.0))     # 앞에서 왔다 = 이력도 앞쪽
    n._own_hist.append((tsec2, 0.0, 0.0))
    pk2 = n._pick_yield_goal((0.0, 3.0))
    check("앞쪽 지나온 goal 은 후진으로 못 가므로 제외", pk2 is None or '지나온' not in pk2[3], f"{pk2}")
    check("대신 '바로 뒤' 후보를 쓴다", pk2 is not None and '바로 뒤' in pk2[3] and pk2[0] < -1.0, f"{pk2}")
    n._passed_goals.clear(); n._passed_goals.append((-2.0, 0.0, 0.0))    # 뒤쪽 2 m goal
    pk3 = n._pick_yield_goal((3.0, 0.0))
    check("뒤쪽 지나온 goal 은 그대로 쓴다", pk3 is not None and '지나온' in pk3[3] and pk3[0] < 0, f"{pk3}")

    # [09-20] 지도 검사: 통로(가로 띠 y∈[-1,1]) 밖 목표는 거른다 (큐18 1판: '바로 뒤' 가 벽 너머로 잡혔다)
    grid = OccupancyGrid()
    grid.info.resolution = 0.1; grid.info.width = 200; grid.info.height = 60
    grid.info.origin.position.x = -10.0; grid.info.origin.position.y = -3.0
    data = []
    for gy in range(grid.info.height):
        wy = -3.0 + (gy + 0.5) * 0.1
        row = [0 if -1.0 <= wy <= 1.0 else 100] * grid.info.width
        data += row
    grid.data = data
    n._on_map(grid)
    check("통로 안은 자유", n._map_free(0.0, 0.0))
    check("통로 밖(벽)은 막힘", not n._map_free(0.0, -2.2))
    check("경로 구간이 벽을 지나면 막힘", not n._path_free(0.0, 0.0, 0.0, -2.2))
    n._own_pose = lambda: (0.0, 0.0, math.pi / 2)          # 북쪽을 본다 → '바로 뒤' 는 남쪽(벽)
    n._passed_goals.clear(); n._own_hist.clear()
    pk4 = n._pick_yield_goal((0.0, 3.0))
    check("벽 너머 '바로 뒤' 는 쓰지 않는다", pk4 is None or n._map_free(pk4[0], pk4[1]), f"{pk4}")
    n._own_pose = lambda: (0.0, 0.0, 0.0)                  # 동쪽 → 뒤는 통로 안
    pk5 = n._pick_yield_goal((3.0, 0.0))
    check("통로 안에서는 뒤쪽 후보를 쓴다", pk5 is not None and pk5[0] < 0 and n._map_free(pk5[0], pk5[1]), f"{pk5}")
    # [12] [V2.2] 교차로 판정과 '빠져나간 뒤 정지'
    print("[12] [V2.2] 교차로 비우기")
    cross = OccupancyGrid()
    cross.info.resolution = 0.1; cross.info.width = 120; cross.info.height = 120
    cross.info.origin.position.x = -6.0; cross.info.origin.position.y = -6.0
    cells = []
    for gy in range(cross.info.height):
        wy = -6.0 + (gy + 0.5) * 0.1
        row = []
        for gx in range(cross.info.width):
            wx = -6.0 + (gx + 0.5) * 0.1
            free = (-1.0 <= wy <= 1.0) or (-1.0 <= wx <= 1.0)     # 십자 통로
            row.append(0 if free else 100)
        cells += row
    cross.data = cells
    n._on_map(cross)
    n.junction_keep_clear = True
    n.junction_probe_m = 1.2; n.junction_open_dirs = 3
    n.junction_clear_ahead_m = 1.5; n.junction_clear_max_sec = 6.0
    check("십자 한가운데 = 교차로", n._in_junction(0.0, 0.0))
    check("가로 통로 한가운데(교차로 밖) = 교차로 아님", not n._in_junction(4.0, 0.0))
    n._own_pose = lambda: (0.0, 0.0, 0.0)
    n._own_path = path([(0.2 * i, 0.0) for i in range(1, 16)])     # 동쪽으로 3 m
    n._own_path_t = n.get_clock().now()
    n._cached_agents = {}
    check("교차로 + 앞이 비었으면 빠져나간 뒤 정지", n._junction_should_clear(n.get_clock().now()))
    blocker = agent(7, 1.0, 0.0, phase=AgentStatus.STATUS_PAUSE)
    n._cached_agents = {7: blocker}
    n._junction_clear_since = None
    check("앞에 로봇이 있으면 그냥 정지", not n._junction_should_clear(n.get_clock().now()))
    n._cached_agents = {}
    n._own_pose = lambda: (4.0, 0.0, 0.0)
    n._junction_clear_since = None
    check("교차로 밖이면 그냥 정지", not n._junction_should_clear(n.get_clock().now()))
    n.junction_keep_clear = False

    # [13] [사용자 09-20] 직전 goal 실패 → 더 전 goal 로 순차 재시도
    print("[13] 후퇴 후보 순차 재시도")
    n.yield_bt_enable = True
    n._on_map(cross)                                        # 십자 통로 지도 재사용
    n._own_pose = lambda: (3.0, 0.0, 0.0)                   # 동쪽을 보고 가로 통로에 있다
    n._cached_agents = {}; n._agent_hist.clear()
    n._passed_goals.clear()
    for g in ((2.0, 0.0, 0.0), (0.5, 0.0, 0.0), (-2.0, 0.0, 0.0)):
        n._passed_goals.append(g)                           # 최신이 뒤: (-2,0) 이 가장 최근
    n.yield_goal_min_m = 0.5; n.yield_goal_max_m = 6.0; n.push_retreat_m = 1.0
    cands = n._yield_candidates((5.0, 0.0))
    check("후보가 여러 개 (지나온 goal 최신부터)", len(cands) >= 2, f"{[c[3] for c in cands]}")
    check("첫 후보가 가장 최근 지나온 goal", '지나온' in cands[0][3] and abs(cands[0][0] + 2.0) < 0.1, f"{cands[0]}")
    check("모든 후보의 방향이 현재 방향", all(abs(c[2]) < 1e-6 for c in cands))
    sent = []
    n.pub_yield_goal.publish = lambda m: sent.append((m.pose.position.x, m.pose.position.y))
    n.pub_yield_flag.publish = lambda m: None
    n.pub_ctrl_sel.publish = lambda m: None
    n.pub_cmd_resume.publish = lambda m: None
    t_y = n.get_clock().now()
    n._backup_state = "idle"
    check("후퇴 시작 = 첫 후보 발행", n._yield_start(t_y, (5.0, 0.0)) and len(sent) == 1)
    n.yield_try_sec = 8.0; n.yield_no_move_sec = 40.0
    n._yield_start_t = t_y - Duration(seconds=9)            # 9 s 무진전 → 다음 후보로
    n._v2_yield_tick()
    check("못 움직이면 더 전 goal 로 넘어간다", len(sent) == 2 and sent[1] != sent[0], f"{sent}")
    check("후보 색인 증가", n._yield_idx == 1 and n._yield_active)
    n._yield_idx = len(n._yield_cands) - 1
    n._yield_start_t = n.get_clock().now() - Duration(seconds=45)
    n._v2_yield_tick()
    check("후보를 모두 쓰면 실패로 끝낸다", not n._yield_active and n._backup_state == "failed")
    n.yield_bt_enable = False

    n._map_msg = None
    n.yield_bt_enable = False
    n.yield_bt_enable = False

    # ---------------- [V2.7] 정면 대치 해소 ----------------
    print("[V2.7] 2대 정면 대치")
    n.standoff_enable = True
    n.v2_enable = True
    n.standoff_after_sec = 25.0; n.standoff_dist_m = 1.4
    n.standoff_cone_deg = 70.0; n.standoff_face_deg = 110.0
    n.standoff_retreat_m = 1.0; n.standoff_cooldown_sec = 25.0
    n._cached_agents = {}; n._agent_hist.clear()
    n._agent_pause_since.clear(); n._agent_stop_since.clear()
    n._own_pose = lambda: (0.0, 0.0, 0.0)                    # 나는 원점에서 +x 를 본다
    ts = n.get_clock().now()
    n._own_hist.clear()
    for k in range(40):                                       # 40 s 제자리
        n._own_hist.append((ts.nanoseconds * 1e-9 - 40 + k, 0.0, 0.0))

    def put(mid, x, y, yaw, stopped_sec=40.0):
        a = agent(mid, x, y, yaw, phase=AgentStatus.STATUS_PAUSE)
        n._cached_agents[mid] = a
        h = n._agent_hist.setdefault(mid, __import__("collections").deque(maxlen=64))
        h.clear()
        for j in range(int(stopped_sec)):
            h.append((ts.nanoseconds * 1e-9 - stopped_sec + j, x, y))
        return a

    b = put(3, 1.0, 0.0, math.pi)                             # 1.0 m 앞에서 나를 마주 본다
    check("정면 대치 상대 검출", n._standoff_partner(ts) == 3)
    put(3, 1.0, 0.0, 0.0)                                     # 같은 방향(줄서기)
    check("같은 방향이면 대치 아님", n._standoff_partner(ts) is None)
    put(3, 1.0, 0.0, math.pi, stopped_sec=5.0)                # 막 멈춤
    check("상대가 방금 멈췄으면 대치 아님", n._standoff_partner(ts) is None)
    put(3, 2.5, 0.0, math.pi)                                 # 너무 멀다
    check("거리 밖이면 대치 아님", n._standoff_partner(ts) is None)
    put(3, 0.2, 1.0, math.pi)                                 # 옆(부채꼴 밖)
    check("내 앞이 아니면 대치 아님", n._standoff_partner(ts) is None)

    b = put(3, 1.0, 0.0, math.pi)
    calls = []
    n._retreat_along_history = lambda now, d, away=None: (calls.append((d, away)) or True)
    n._publish_pause = lambda: None
    n._publish_state = lambda s: None
    n.pub_cmd_resume.publish = lambda m: None
    n._backup_state = "idle"; n.nav_stop_complete_ = True
    n._yield_active = False; n._unwedge_active = False
    n._standoff_active = False; n._standoff_last = None
    n._standoff_sig = None; n._standoff_since = None
    n._v2_standoff_tick()                                     # 1회차 = 검출만
    check("첫 틱은 검출만 (아직 안 물러남)", n._standoff_sig == 3 and not calls)
    n._v2_pause_since = None
    n._v2_standoff_tick()                                     # my_id 2 < 3 → 내가 우선 → 버틴다
    check("우선권자는 버틴다", not calls and not n._standoff_active)
    n.my_id = 5                                               # 내가 후순위
    n._v2_standoff_tick()
    check("후순위가 물러난다", len(calls) == 1 and abs(calls[0][0] - 1.0) < 1e-6, f"{calls}")
    check("상대 반대쪽으로", calls[0][1] == (1.0, 0.0))
    check("후퇴 중 표시", n._standoff_active)
    n._v2_standoff_tick()
    check("후퇴 중에는 또 안 보낸다", len(calls) == 1)
    n._backup_state = "succeeded"
    n._v2_standoff_tick()
    check("후퇴 끝나면 해제", not n._standoff_active and n._backup_state == "idle")
    n.my_id = 2
    n.standoff_enable = False

    # ---------------- [V2.16] 기동 상태 굳음 감시 ----------------
    print("[V2.16] 기동 상태 전역 감시")
    n.v2_enable = True
    n.maneuver_watchdog_sec = 5.0
    n._man_wd_state = None; n._man_wd_since = None
    n._backup_state = "idle"; n._man_ctx = None; n._maneuver = None
    n._yield_active = False; n._unwedge_active = False
    n._standoff_active = False; n._push_paused = False
    n._backup_cancel = lambda: None
    n._publish_state = lambda s: None
    n.pub_cmd_resume.publish = lambda m: None
    n._v2_maneuver_watchdog_tick()
    check("idle 이면 아무것도 안 한다", n._backup_state == "idle")
    for st in ("sending", "running", "waiting"):
        n._backup_state = st
        n._man_wd_state = None; n._man_wd_since = None
        n._yield_active = True; n._unwedge_active = True; n._standoff_active = True
        n._v2_maneuver_watchdog_tick()                 # 1회차: 상태 기억만
        check(f"'{st}' 첫 틱은 기록만", n._backup_state == st)
        n._man_wd_since = n.get_clock().now() - Duration(seconds=6)
        n._v2_maneuver_watchdog_tick()
        check(f"'{st}' 가 굳으면 해제", n._backup_state == "idle", f"state={n._backup_state}")
        check(f"'{st}' 딸린 플래그도 해제",
              not (n._yield_active or n._unwedge_active or n._standoff_active))
    n._backup_state = "sending"
    n._man_wd_state = None; n._man_wd_since = None
    n._v2_maneuver_watchdog_tick()
    n._backup_state = "idle"                           # 정상 종료
    n._v2_maneuver_watchdog_tick()
    n._man_wd_since = n.get_clock().now() - Duration(seconds=6)
    n._v2_maneuver_watchdog_tick()
    check("정상 종료 뒤에는 경보 없음", n._backup_state == "idle")
    n.maneuver_watchdog_sec = 90.0

    # ---------------- [V2.17] 공용 통로 줄 교착 해소 ----------------
    print("[V2.17] 줄 검출과 순번")
    n.v2_enable = True; n.line_evac_enable = True
    n.line_min_n = 3; n.line_gap_m = 2.0
    n.line_stuck_sec = 60.0; n.line_turn_sec = 25.0
    n._line_sig = None; n._line_since = None
    n.my_id = 2
    n._cached_agents = {}; n._agent_hist.clear()
    n._agent_pause_since.clear(); n._agent_stop_since.clear()
    n._own_pose = lambda: (0.0, 0.0, 0.0)
    tl = n.get_clock().now()
    n._own_hist.clear()
    for k in range(80):
        n._own_hist.append((tl.nanoseconds * 1e-9 - 80 + k, 0.0, 0.0))

    def line_put(mid, x, y, stopped=80.0):
        a = agent(mid, x, y, 0.0, phase=AgentStatus.STATUS_PAUSE)
        n._cached_agents[mid] = a
        h = n._agent_hist.setdefault(mid, __import__("collections").deque(maxlen=64))
        h.clear()
        for j in range(int(stopped)):
            h.append((tl.nanoseconds * 1e-9 - stopped + j, x, y))

    line_put(1, 1.5, 0.0); line_put(3, 3.0, 0.0)      # 나(0,0) - 1(1.5) - 3(3.0) 일렬
    mem = n._line_members(tl)
    check("줄 검출 (3대)", sorted(m[0] for m in mem) == [1, 2, 3], f"{[m[0] for m in mem]}")
    order = n._line_order(mem)
    check("가로 줄은 +x 끝부터", order == [3, 1, 2], f"{order}")

    line_put(3, 9.0, 0.0)                              # 멀리 떨어진 로봇은 줄이 아니다
    mem = n._line_members(tl)
    check("간격 밖은 제외 → 줄 아님", mem == [], f"{[m[0] for m in mem]}")

    line_put(3, 3.0, 0.0); line_put(1, 1.5, 0.0, stopped=5.0)   # 막 멈춘 로봇
    check("방금 멈춘 로봇은 줄에서 빠진다", n._line_members(tl) == [])

    line_put(1, 1.5, 0.0); line_put(3, 3.0, 0.0)
    n._line_sig = None; n._line_since = None
    n._publish_state = lambda s: None
    t1 = n._line_my_turn(tl)
    check("줄이 잡히면 참/거짓을 준다", t1 in (True, False), f"{t1}")
    check("첫 차례는 +x 끝(3번)", t1 is False)          # my_id=2 는 순서 3번째
    n._line_since = n.get_clock().now() - Duration(seconds=55)   # 2번째 차례(25s x 2)
    n._line_sig = (1, 2, 3)
    check("시간이 지나면 차례가 돈다", n._line_my_turn(n.get_clock().now()) is True)

    n._cached_agents = {}
    check("줄이 흩어지면 None", n._line_my_turn(n.get_clock().now()) is None)
    n.line_evac_enable = False
    n.my_id = 2

    n.destroy_node()
    rclpy.shutdown()
    print(f"\n결과: 실패 {FAIL}")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
