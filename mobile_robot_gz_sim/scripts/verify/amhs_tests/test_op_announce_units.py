#!/usr/bin/env python3
"""[09-28 미결 1] OP 불허 기동의 공지·부수 효과 — 현행(amhs) 과 초안(_op_may) 비교 단위시험.

현행: 기동 규칙이 decision_state 공지 · /cmd/pause · 시도 횟수·쿨다운을 먼저 쓰고, 전송 함수 입구(_op_gate)에서 막힌다.
      sim op_l2_A 12:00:17 — RECOVERY_RUNNING 에서 unwedge 불허인데 pause 가 나가 BT 복구가 1 s 붙잡혔다
      ("Recovery held by fleet"), 시도 1/6 을 썼고, "자기 구출 실패" ERROR 가 찍혔다.
초안: 규칙이 부수 효과를 내기 전에 _op_may(rule) 로 같은 허가표를 본다.

    source install/setup.bash && ROS_DOMAIN_ID=97 python3 test_op_announce_units.py            # 현행 amhs (현상 기록)
    FDN_MODULE=<초안 경로> ROS_DOMAIN_ID=97 python3 test_op_announce_units.py                  # 초안 (기대 동작 확인)
판정: 초안에는 "기대" 항목이 모두 OK 여야 한다. 현행은 [현상] 줄이 무엇을 하는지만 적는다(NG 가 정상).
"""
import importlib.util
import os
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.publisher import Publisher
from std_msgs.msg import String

if os.environ.get('FDN_MODULE'):
    _spec = importlib.util.spec_from_file_location('fdn_under_test', os.environ['FDN_MODULE'])
    _mod = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_mod)
    FleetDecisionNode = _mod.FleetDecisionNode
    LABEL = f"FDN_MODULE={os.environ['FDN_MODULE']}"
else:
    from multi_agent_behavior.fleet_decision_node import FleetDecisionNode
    LABEL = "현행 install (amhs)"

FAIL = 0


def check(name, cond, detail=""):
    global FAIL
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}", flush=True)
    if not cond:
        FAIL += 1


class FakeFut:
    def add_done_callback(self, cb):
        pass


class Rec:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


def main():
    rclpy.init(args=["--ros-args", "-p", "my_machine_id:=1", "-p", "use_sim_time:=false", "-p", "v2_enable:=true",
                     "-p", "operator_priority_enable:=true", "-p", "unwedge_enable:=true",
                     "-p", "standoff_enable:=true", "-p", "push_yield_enable:=true",
                     "-p", "junction_escape_enable:=true", "-p", "no_progress_report_sec:=0.0"])
    n = FleetDecisionNode()
    print(f"대상: {LABEL}")
    pubs = {}
    for k, v in list(vars(n).items()):
        if isinstance(v, Publisher):
            r = Rec()
            setattr(n, k, r)
            pubs[k] = r
    sent = []
    n._backup_client.send_goal_async = lambda *a, **k: sent.append('backup') or FakeFut()
    n._backup_client.wait_for_server = lambda timeout_sec=None: True
    n._drive_client.send_goal_async = lambda *a, **k: sent.append('drive') or FakeFut()
    n._drive_client.wait_for_server = lambda timeout_sec=None: True
    pose = [0.0, 0.0, 0.0]
    n._own_pose = lambda: (pose[0], pose[1], pose[2])
    n._rear_blocked = lambda *a, **k: False
    n._yield_bt_ready = lambda now: False
    has_may = hasattr(n, '_op_may')

    def state_msgs(key):
        return [m.data for m in pubs['pub_state'].msgs if key in m.data]

    def reset(status):
        for r in pubs.values():
            r.msgs.clear()
        sent.clear()
        n.robot_status_callback(String(data=status))
        n.current_robot_status = status
        n._backup_state = "idle"; n._unwedge_active = False; n._unwedge_last = None; n._unwedge_tries = 0
        n._unwedge_anchor = None; n._unwedge_exhausted_at = None
        n._jx_escape_last = None; n._jx_escape_active = False; n._yield_active = False
        n.nav_stop_complete_ = True
        n.is_processing_agent_pause = n.is_processing_replan_pause = False
        n.is_processing_goal_occupied_pause = n.is_processing_last_goal_occupied_pause = False
        now = n.get_clock().now()
        n._active_since = now - Duration(seconds=100)          # 활성 100 s 무진전
        n._own_hist.clear()
        n._own_hist.append((now.nanoseconds * 1e-9 - 100.0, pose[0], pose[1]))
        return now

    # ------------------------------------------------------------------
    print("[U] unwedge (자기 구출) — RECOVERY_RUNNING 은 불허 (양보성만)")
    reset('RECOVERY_RUNNING')
    n._v2_unwedge_tick()
    pause_n = len(pubs['pub_cmd_pause'].msgs)
    ann = state_msgs('unwedge] escape')
    tries = n._unwedge_tries
    print(f"  [현상] pause {pause_n}건, 공지 {len(ann)}건, 시도 {tries}, 전송 {sent}, backup_state {n._backup_state}")
    check("U1 불허면 /cmd/pause 를 내지 않는다 (BT 복구를 붙잡지 않는다)", pause_n == 0, pause_n)
    check("U2 불허면 decision_state 에 escape 공지를 내지 않는다", not ann, ann)
    check("U3 불허면 시도 횟수를 쓰지 않는다", tries == 0, tries)
    check("U4 불허면 goal 전송 0", not sent, sent)
    n._v2_unwedge_tick()                                  # 다음 틱: 현행은 여기서 "자기 구출 실패" + resume
    fail_ann = state_msgs('unwedge] FAILED')
    check("U5 다음 틱에 '자기 구출 실패' 공지가 없다", not fail_ann, fail_ann)

    print("[U'] 대조: DRIVING 이면 unwedge 동작 (허가)")
    reset('DRIVING')
    n._v2_unwedge_tick()
    check("U6 DRIVING: 공지 1 + 전송 1 (허가 경로는 그대로)",
          len(state_msgs('unwedge] escape')) == 1 and len(sent) == 1, (state_msgs('unwedge] escape'), sent))

    # ------------------------------------------------------------------
    # [09-30 사용자 결정 D10 (가)] 교차로 탈출은 PAUSED·RECOVERY 에서도 허용된다 → 불허 경우는 도킹 중으로 본다
    print("[J] 교차로 탈출 — 도킹 중이면 불허 (공지·쿨다운 없음)")
    now = reset('PAUSED')
    n._docking = True
    n._junction_escape(now, 3)
    ann = state_msgs('junction-escape] RETREAT')
    print(f"  [현상] 공지 {len(ann)}건, 쿨다운 기록 {n._jx_escape_last is not None}, 전송 {sent}")
    check("J1 불허면 RETREAT 공지 없음", not ann, ann)
    check("J2 불허면 쿨다운을 쓰지 않는다 (허가가 돌아오면 바로 판단)", n._jx_escape_last is None)
    n._docking = False
    print("[J'] D10: fleet PAUSED 에서도 교차로 탈출 허가 → RETREAT 공지")
    now = reset('PAUSED')
    n._junction_escape(now, 3)
    check("J3 PAUSED 교차로 탈출 허가 (D10) — RETREAT 공지 1", len(state_msgs('junction-escape] RETREAT')) == 1,
          state_msgs('junction-escape] RETREAT'))

    # ------------------------------------------------------------------
    if has_may:
        print("[T] _op_may 허가표 = 전송 관문 _op_gate 허가표 (의미 불변)")
        rules = ('_v2_unwedge_tick', '_junction_escape', '_v2_push_tick', '_v2_standoff_tick',
                 '_v2_cycle_tick', '_v2_phase1_tick')
        bad = []
        for st in ('READY', 'RECEIVED_GOAL', 'PLANNING', 'DRIVING', 'PAUSED', 'RECOVERY_RUNNING',
                   'RECOVERY_SUCCESS', 'RECOVERY_FAILURE', 'IDLE', 'SUCCEEDED', 'CANCELED', 'FAILED'):
            for nav_p, dock in ((False, False), (True, False), (False, True)):
                n.current_robot_status = st; n._nav_paused = nav_p; n._docking = dock
                for r in rules:
                    if n._op_may(r) != n._op_gate(r, start=False):
                        bad.append((st, nav_p, dock, r))
        n._nav_paused = False; n._docking = False
        check("T1 12 상태 × (평소·관제 pause·도킹) × 규칙 6 — 두 판정이 모두 같다", not bad, bad[:5])
    else:
        print("[T] 건너뜀 — 이 모듈에는 _op_may 가 없다 (현행)")

    print(f"\n결과: {'모두 통과' if FAIL == 0 else f'{FAIL}건 NG'}  ({LABEL})")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if FAIL else 0)


if __name__ == "__main__":
    main()
