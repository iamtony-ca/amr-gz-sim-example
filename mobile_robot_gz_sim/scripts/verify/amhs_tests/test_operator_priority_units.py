#!/usr/bin/env python3
"""[09-28] fleet_decision 관제 명령 우선·자기 기동 허가(OP) 단위시험 — amhs 모듈 대상.

현장 사고: 도킹·이적재(SUCCEEDED) 뒤 출발할 때 unwedge 가 "90 s 무진전" 으로 후진했다.
    source install/setup.bash && ROS_DOMAIN_ID=97 python3 test_operator_priority_units.py
"""
import sys
import time

import rclpy
from rclpy.duration import Duration
from std_msgs.msg import Bool, String

import importlib.util
import os
if os.environ.get('FDN_MODULE'):                 # [09-29] 다른 사본(예: _bk260929)을 시험할 때
    _spec = importlib.util.spec_from_file_location('fdn_under_test', os.environ['FDN_MODULE'])
    _mod = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_mod)
    FleetDecisionNode = _mod.FleetDecisionNode
else:
    from multi_agent_behavior.fleet_decision_node import FleetDecisionNode

FAIL = 0


def check(name, cond, detail=""):
    global FAIL
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}", flush=True)
    if not cond:
        FAIL += 1


class Rec:
    """publish 기록기 (pub.publish 를 대신한다)."""
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


class FakeGH:
    def __init__(self):
        self.canceled = 0

    def cancel_goal_async(self):
        self.canceled += 1


def status(n, s):
    n.robot_status_callback(String(data=s))


def main():
    rclpy.init(args=["--ros-args", "-p", "my_machine_id:=1", "-p", "use_sim_time:=false", "-p", "v2_enable:=true",
                     "-p", "operator_priority_enable:=true", "-p", "unwedge_enable:=true",
                     "-p", "standoff_enable:=true", "-p", "push_yield_enable:=true",
                     "-p", "junction_escape_enable:=true", "-p", "no_progress_report_sec:=0.0"])
    n = FleetDecisionNode()
    pose = [0.0, 0.0, 0.0]
    n._own_pose = lambda: (pose[0], pose[1], pose[2])
    now = n.get_clock().now()
    t = now.nanoseconds * 1e-9

    def stationary(sec):
        n._own_hist.clear()
        n._own_hist.append((t - sec, pose[0], pose[1]))

    # ------------------------------------------------------------------
    print("[A] 무진전 시계 — 이번 관제 명령의 활성 시간만")
    stationary(600.0)
    status(n, "SUCCEEDED")
    check("A1 SUCCEEDED 로 10 분 서 있음(이적재) → 무진전 0", n._stuck_sec(now) == 0.0, n._stuck_sec(now))
    status(n, "RECEIVED_GOAL")
    s = n._stuck_sec(n.get_clock().now())
    check("A2 새 명령(RECEIVED_GOAL) 직후 → 무진전 ≈ 0 (예전: 600 s → unwedge)", s < 1.0, f"{s:.2f}")
    n._active_since = n.get_clock().now() - Duration(seconds=20)
    status(n, "DRIVING")
    s = n._stuck_sec(n.get_clock().now())
    check("A3 활성 20 s·제자리(회전 명령) → 무진전 ≈ 20 s (unwedge 기준 75 s 미만)", 19.0 < s < 21.5, f"{s:.1f}")
    status(n, "PAUSED")
    s2 = n._stuck_sec(n.get_clock().now())
    check("A4 DRIVING→PAUSED(둘 다 활성) 은 다시 시작하지 않음", abs(s2 - s) < 1.5, f"{s2:.1f}")
    status(n, "SUCCEEDED"); status(n, "READY")
    n._active_since = n.get_clock().now() - Duration(seconds=200)
    if getattr(n, '_ready_since', None) is not None:   # [09-30 D11] READY 200 s 를 흉내 내려면 READY 진입 시각도 당긴다
        n._ready_since = n._ready_since - Duration(seconds=200)
    status(n, "RECEIVED_GOAL")
    s = n._stuck_sec(n.get_clock().now())
    check("A5 READY 200 s 대기 → RECEIVED_GOAL(출발) 에서 다시 시작", s < 1.0, f"{s:.2f}")
    n.operator_priority = False
    check("A6 operator_priority 끄면 예전 계산(600 s)", n._stuck_sec(n.get_clock().now()) > 590)
    n.operator_priority = True

    # ------------------------------------------------------------------
    print("[B] 상태별 허가표")
    table = {  # status: (yield, self)
        'RECEIVED_GOAL': (True, True), 'PLANNING': (True, True), 'DRIVING': (True, True), 'READY': (True, True),
        'PAUSED': (True, False), 'RECOVERY_RUNNING': (True, False), 'RECOVERY_SUCCESS': (True, False),
        'RECOVERY_FAILURE': (True, False),
        'IDLE': (False, False), 'SUCCEEDED': (False, False), 'CANCELED': (False, False), 'FAILED': (False, False)}
    bad = []
    for st, (y, sf) in table.items():
        n.current_robot_status = st
        n._nav_paused = False; n._docking = False
        if (n._motion_allowed('yield'), n._motion_allowed('self')) != (y, sf):
            bad.append((st, n._motion_allowed('yield'), n._motion_allowed('self')))
        n._nav_paused = True
        if n._motion_allowed('yield') or n._motion_allowed('self'):
            bad.append((st, 'nav_paused 인데 허용'))
        n._nav_paused = False; n._docking = True
        if n._motion_allowed('yield') or n._motion_allowed('self'):
            bad.append((st, 'docking 인데 허용'))
        n._docking = False
    check("B1 12 상태 × (양보·자기) × (관제 pause·도킹) 허가표 일치", not bad, bad)

    # ------------------------------------------------------------------
    print("[C] 입구 관문 — 호출 규칙으로 종류 판정")
    n.current_robot_status = 'PAUSED'
    check("C1 PAUSED(fleet): unwedge(자기 구출) 불허", not n._op_gate('_v2_unwedge_tick'))
    check("C2 PAUSED(fleet): 밀어내기(양보) 허용", n._op_gate('_v2_push_tick') and n._man_kind == 'yield')
    n.current_robot_status = 'DRIVING'
    # [09-30 사용자 결정 D10 (가)] 교차로 탈출은 'junction'(교차로 비우기) 종류 — PAUSED·RECOVERY 에서도 허용. 자기 구출(self)은 unwedge 만.
    check("C3 DRIVING: 교차로 탈출 허용·종류 junction 기록", n._op_gate('_junction_escape') and n._man_kind == 'junction')
    n.current_robot_status = 'RECOVERY_RUNNING'
    check("C4 이어지는 단계는 기록된 종류(junction)로 판정 → RECOVERY 에서도 허용 (D10)", n._op_gate('_v2_maneuver_tick'))
    n.current_robot_status = 'DRIVING'
    n._op_gate('_v2_unwedge_tick')
    n.current_robot_status = 'RECOVERY_RUNNING'
    check("C4b unwedge(self) 로 시작한 기동의 이어지는 단계는 RECOVERY 에서 불허 (그대로)", not n._op_gate('_v2_maneuver_tick'))
    n.current_robot_status = 'IDLE'
    check("C5 IDLE: 밀어내기 불허", not n._op_gate('_v2_push_tick'))
    n.current_robot_status = 'READY'
    check("C6 READY: 밀어내기·unwedge 허용", n._op_gate('_v2_push_tick') and n._op_gate('_v2_unwedge_tick'))

    # ------------------------------------------------------------------
    print("[D] 입구 함수 — 불허면 goal 을 보내지 않는다")
    sent = []
    n._backup_client.send_goal_async = lambda *a, **k: sent.append(a) or None
    n._drive_client.send_goal_async = lambda *a, **k: sent.append(a) or None

    def _v2_standoff_tick():          # 호출 규칙 이름을 흉내 낸다
        n._backup_send(n.get_clock().now())

    def _v2_unwedge_tick():
        n._drive_send(0.7)

    def _junction_escape():
        return n._retreat_along_history(n.get_clock().now(), 1.0, None)

    for st in ('SUCCEEDED', 'IDLE', 'CANCELED', 'FAILED'):
        n.current_robot_status = st
        n._backup_state = "idle"
        _v2_standoff_tick()
        _v2_unwedge_tick()
        r = _junction_escape()
        if sent or r or n._backup_state != "failed":
            check(f"D1 {st}: 정면 대치 BackUp·unwedge 전진·교차로 탈출 모두 막힘", False, (len(sent), r, n._backup_state))
            break
    else:
        check("D1 종료 상태 4개: 정면 대치 BackUp·unwedge 전진·교차로 탈출 모두 막힘(goal 0건)", True)
    n.current_robot_status = 'DRIVING'; n._nav_paused = True; n._backup_state = "idle"
    _v2_standoff_tick()
    check("D2 관제 pause 중 BackUp 막힘", not sent and n._backup_state == "failed")
    n._nav_paused = False

    # ------------------------------------------------------------------
    print("[E] 허가 상실 → 진행 중 fleet 기동 즉시 회수")
    finished = []
    orig_yf = n._yield_finish
    n._yield_finish = lambda ok, why: (finished.append(why), setattr(n, '_yield_active', False))

    def arm():
        gh1, gh2 = FakeGH(), FakeGH()
        n._backup_goal_handle = gh1; n._maneuver_goal_handle = gh2
        n._backup_state = "running"; n._man_kind = 'yield'
        n._man_ctx = {"kind": "backup", "target": 1.0, "done": 0.0, "traveled": 0.3,
                      "deadline": n.get_clock().now() + Duration(seconds=30), "next": None, "retries": 0, "resuming": False}
        n._maneuver = {"steps": [("drive", 0.5)]}
        n._yield_active = True
        finished.clear()
        return gh1, gh2

    # [L1 확인] 거둘 기동이 없을 때의 관제 pause(교차로 흐름제어의 짧은 pause 등)는 회수·로그를 하지 않는다
    n.current_robot_status = 'DRIVING'
    n._backup_state = "idle"; n._man_ctx = None; n._maneuver = None; n._yield_active = False
    revs = []
    orig_rev = n._op_revoke
    n._op_revoke = lambda why: revs.append(why)
    n._nav_paused = False
    n._on_nav_pause(Bool(data=True))
    check("E0 기동 없음 + 관제 pause → 회수 호출 없음(로그 소음 없음)", not revs, revs)
    n._on_nav_pause(Bool(data=False))
    n._op_revoke = orig_rev
    n._nav_paused = False; n._nav_pause_since = None
    gh1, gh2 = arm()
    n._on_nav_pause(Bool(data=True))
    check("E1 관제 pause → BackUp·Drive 취소, 문맥·예약 삭제, 곡선 후진 종료",
          gh1.canceled == 1 and gh2.canceled == 1 and n._man_ctx is None and n._maneuver is None
          and n._backup_state == "failed" and finished, (gh1.canceled, gh2.canceled, n._backup_state, finished))
    check("E2 관제 pause 시각 기록", n._nav_pause_since is not None)
    n._nav_paused = False; n._nav_pause_since = None
    for st, why in (('CANCELED', '관제 STOP'), ('SUCCEEDED', '도착(도킹 전)'), ('IDLE', 'IDLE')):
        n.current_robot_status = 'DRIVING'
        gh1, gh2 = arm()
        n.current_robot_status = st
        n._op_guard_tick()
        check(f"E3 {st}({why}) 로 바뀜 → 감시 틱이 회수", gh1.canceled == 1 and n._man_ctx is None and finished,
              (gh1.canceled, finished))
    n.current_robot_status = 'DRIVING'
    gh1, gh2 = arm()
    from docking_monitoring_msgs.msg import DockingMonitoring
    dm = DockingMonitoring(); dm.ros_dock_docking = True
    n._on_dock_monitoring(dm)
    n._op_guard_tick()
    check("E4 도킹 시작 → 회수·이후 불허", gh1.canceled == 1 and not n._motion_allowed('yield'))
    dm.ros_dock_docking = False; n._on_dock_monitoring(dm)
    n.current_robot_status = 'PAUSED'
    gh1, gh2 = arm(); n._man_kind = 'self'
    n._op_guard_tick()
    check("E5 자기 구출 기동 중 fleet PAUSED → 회수 (양보성만 허용)", gh1.canceled == 1)
    n.current_robot_status = 'PAUSED'
    gh1, gh2 = arm(); n._man_kind = 'yield'
    n._op_guard_tick()
    check("E6 양보 기동 중 fleet PAUSED → 유지", gh1.canceled == 0 and n._man_ctx is not None)

    # E7: 회수 뒤 결과 콜백이 stop-and-go 재개를 예약하지 않는다
    n.current_robot_status = 'CANCELED'
    n._op_guard_tick()

    class _R:
        status = 5

        class result:
            error_code = 0

    class _F:
        def result(self):
            return _R()
    n._backup_result(_F())
    check("E7 회수 뒤 BackUp 결과(CANCELED) → 재개 예약 없음", n._man_ctx is None and n._backup_state == "failed",
          (n._man_ctx, n._backup_state))
    n._yield_finish = orig_yf
    n._yield_active = False

    # ------------------------------------------------------------------
    print("[F] 관제 pause 중 판단 정지 + 해제 때 대기 시계 이어서 세기 (6 분 pause)")
    stop_rec, pause_rec, resume_rec = Rec(), Rec(), Rec()
    n.pub_cmd_stop, n.pub_cmd_pause, n.pub_cmd_resume = stop_rec, pause_rec, resume_rec
    n.current_robot_status = 'DRIVING'
    status(n, 'DRIVING')
    n._backup_state = "idle"
    n._on_nav_pause(Bool(data=True))
    base = n.get_clock().now()
    # 관제 pause 가 6 분째다. pause 가 걸리던 순간 정적 대기는 50 s 째, agent 대기는 20 s 째, 주행 활성은 30 s 째였다.
    n._nav_pause_since = base - Duration(seconds=360)
    n._pause_start_time = n._nav_pause_since - Duration(seconds=50)
    n._agent_pause_start_time = n._nav_pause_since - Duration(seconds=20)
    n._active_since = n._nav_pause_since - Duration(seconds=30)
    n.is_processing_last_goal_occupied_pause = True
    n.static_is_last_goal_occupied_ = True
    stationary(400.0)
    for fn in (n.check_collision_obstacle, n.check_collision_agent, n._check_no_progress, n._v2_unwedge_tick,
               n._v2_standoff_tick, n._v2_push_tick, n._v2_junction_exit_tick, n._v2_goal_finish_tick):
        fn()
    check("F1 관제 pause 6 분 동안 fleet STOP·pause·resume 발행 0 (마지막 goal 점유 100 s 규칙도 정지)",
          not stop_rec.msgs and not pause_rec.msgs and not resume_rec.msgs,
          (len(stop_rec.msgs), len(pause_rec.msgs), len(resume_rec.msgs)))
    n._on_nav_pause(Bool(data=False))
    after = n.get_clock().now()
    el_static = (after - n._pause_start_time).nanoseconds * 1e-9
    el_agent = (after - n._agent_pause_start_time).nanoseconds * 1e-9
    check("F2 해제 뒤 정적 대기 시계 ≈ 50 s (pause 6 분 제외)", 49 < el_static < 52, f"{el_static:.1f}")
    check("F3 해제 뒤 agent 대기 시계 ≈ 20 s", 19 < el_agent < 22, f"{el_agent:.1f}")
    s = n._stuck_sec(after)
    check("F4 해제 직후 무진전 ≈ 30 s (pause 6 분 제외, 실제 정지 400 s) → unwedge(75 s) 안 남", 28 < s < 32, f"{s:.1f}")

    # [09-29] pause 직전까지 달리던 로봇 (sim op_bt_V1 04:31:43 재현): 활성 30 s·pause 1 s 전까지 이동 → 60 s 관제 pause → 해제
    status(n, 'DRIVING')
    n._on_nav_pause(Bool(data=True))
    base = n.get_clock().now()
    tb = base.nanoseconds * 1e-9
    n._nav_pause_since = base - Duration(seconds=60)
    n._active_since = n._nav_pause_since - Duration(seconds=30)
    n._own_hist.clear()
    n._own_hist.append((tb - 60 - 5, pose[0] - 2.0, pose[1]))     # pause 5 s 전: 2 m 뒤에 있었다 (달리는 중)
    n._own_hist.append((tb - 60 - 1, pose[0], pose[1]))           # pause 1 s 전: 지금 자리에 닿음
    n._own_hist.append((tb, pose[0], pose[1]))                    # pause 내내 제자리 (시각만 갱신)
    n._on_nav_pause(Bool(data=False))
    s5 = n._stuck_sec(n.get_clock().now())
    check("F5 pause 직전까지 달리다 60 s 관제 pause → 해제 직후 무진전 ≈ 1 s (예전: 활성 시각 이후 약 30 s → junction-escape 20 s 발동)",
          s5 < 3.0, f"{s5:.1f}")

    # ------------------------------------------------------------------
    print("[G] 현장 사고 재현: 도착 → 10 분 이적재(SUCCEEDED) → 새 명령 → unwedge 틱")
    calls = []
    orig_bs, orig_ds = n._backup_send, n._drive_send
    n._backup_send = lambda *a, **k: calls.append('backup')
    n._drive_send = lambda *a, **k: calls.append('drive')
    n.is_processing_last_goal_occupied_pause = False; n.static_is_last_goal_occupied_ = False
    n._unwedge_active = False; n._unwedge_last = None; n._backup_state = "idle"
    status(n, 'SUCCEEDED')
    stationary(600.0)
    n._v2_unwedge_tick()
    status(n, 'RECEIVED_GOAL'); status(n, 'DRIVING')
    n._v2_unwedge_tick(); n._v2_standoff_tick(); n._v2_junction_exit_tick()
    check("G1 이적재 10 분 뒤 출발 → unwedge·정면 대치·교차로 탈출 기동 0 (예전: 후진 0.7 m)", not calls, calls)
    status(n, 'DRIVING')
    n._active_since = n.get_clock().now() - Duration(seconds=100)
    n._v2_unwedge_tick()
    check("G2 대조: 주행 중 100 s 진짜 무진전이면 unwedge 는 동작", calls, calls)
    n._backup_send, n._drive_send = orig_bs, orig_ds

    print(f"\n결과: {'모두 통과' if FAIL == 0 else f'{FAIL}건 실패'}")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if FAIL else 0)


if __name__ == "__main__":
    main()
