#!/usr/bin/env python3
"""[10-01 사용자 결정 D14 (가)] 종료 상태로 들어오는 순간 진행 중인 fleet 기동을 바로 거둔다 — amhs 모듈 대상.

관제 새 move 는 CANCELED(약 10 ms) → READY 로 지나간다. 0.1 s 주기 guard 만으로는 놓쳤고, READY 는 "허용" 이라
기동이 새 명령 뒤에도 이어졌다 (sim L5f_dense4 r5, L5g_dense2 r4). 여기서는 guard 틱 없이 상태 콜백만으로 회수되는지 본다.

    source install/setup.bash && ROS_DOMAIN_ID=96 python3 test_d14_terminal_revoke_units.py
    FDN_MODULE=<다른 사본.py> 로 옛 코드에 돌려 NG 가 나는지도 본다.
"""
import importlib.util
import os
import sys

import rclpy
from rclpy.duration import Duration
from std_msgs.msg import String

if os.environ.get('FDN_MODULE'):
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


class FakeGH:
    def __init__(self):
        self.canceled = 0

    def cancel_goal_async(self):
        self.canceled += 1


def status(n, s):
    n.robot_status_callback(String(data=s))


def main():
    rclpy.init(args=["--ros-args", "-p", "my_machine_id:=1", "-p", "use_sim_time:=false", "-p", "v2_enable:=true",
                     "-p", "operator_priority_enable:=true", "-p", "junction_escape_enable:=true",
                     "-p", "unwedge_enable:=true", "-p", "no_progress_report_sec:=0.0"])
    n = FleetDecisionNode()
    n._own_pose = lambda: (0.0, 0.0, 0.0)
    finished = []
    n._yield_finish = lambda ok, why: (finished.append(why), setattr(n, '_yield_active', False))

    def arm(kind='yield'):
        """진행 중인 fleet 후퇴 기동 (BackUp + 곡선 후진 + stop-and-go 문맥)."""
        gh1, gh2 = FakeGH(), FakeGH()
        n._backup_goal_handle = gh1
        n._maneuver_goal_handle = gh2
        n._backup_state = "running"
        n._man_kind = kind
        n._man_ctx = {"kind": "backup", "target": 1.2, "done": 0.0, "traveled": 0.5,
                      "deadline": n.get_clock().now() + Duration(seconds=30), "next": None, "retries": 0,
                      "resuming": False}
        n._maneuver = {"steps": [("drive", 0.7)]}
        n._yield_active = True
        finished.clear()
        return gh1, gh2

    def cleared():
        return (n._man_ctx is None and n._maneuver is None and not n._yield_active
                and n._backup_state not in ("sending", "running", "waiting"))

    n._nav_paused, n._docking = False, False

    # ------------------------------------------------------------------
    print("[L] D14 — 종료 상태로 들어오는 순간 회수 (guard 틱 없이)")
    status(n, "DRIVING")
    _, gh2 = arm()
    status(n, "CANCELED")
    check("L1 DRIVING 중 후퇴 → CANCELED 수신 즉시 회수 (Drive 취소·문맥 삭제·양보 종료)",
          cleared() and gh2.canceled == 1 and finished, f"{finished}")
    status(n, "READY")
    check("L2 이어진 READY(10 ms 뒤)에서 기동이 남아 있지 않다", not n._op_busy())

    for st in ("FAILED", "SUCCEEDED", "IDLE"):
        status(n, "DRIVING")
        arm()
        status(n, st)
        check(f"L3 종료 상태 {st} → 즉시 회수", cleared())

    # 교차로 비우기(junction) 를 RECOVERY 에서 하다가 관제 새 명령
    status(n, "RECOVERY_RUNNING")
    arm('junction')
    check("L4 준비: RECOVERY 중 교차로 비우기는 허용 상태 (D10 그대로)", n._motion_allowed('junction'))
    status(n, "CANCELED")
    check("L4 RECOVERY 중 교차로 비우기 → CANCELED 즉시 회수", cleared())

    # ------------------------------------------------------------------
    print("[M] 회수하지 않는 경우 (그대로)")
    revs = []
    orig = n._op_revoke
    n._op_revoke = lambda why, **kw: revs.append((why, kw))   # [12-02] D23 (10-06) 뒤 refund= 인자도 받는다
    status(n, "DRIVING")
    n._backup_state = "idle"; n._man_ctx = None; n._maneuver = None; n._yield_active = False
    status(n, "CANCELED")
    check("M1 기동이 없으면 CANCELED 에도 회수 호출 없음 (로그 소음 없음)", not revs, revs)
    status(n, "DRIVING")
    arm()
    for st in ("READY", "PLANNING", "DRIVING"):
        status(n, st)
    check("M2 READY·PLANNING·DRIVING 전환은 회수 안 함", not revs, revs)
    # [12-02] D23 (가) (10-06, fleet_decision_node.py:1570): READY → RECEIVED_GOAL 은 '새 명령' 이라 기동을 거두고 쿨다운을 돌려준다.
    #   D14 (10-01) 를 쓸 때는 회수 안 함이 기대값이었다 — 이 시험이 D23 을 따라가지 못해 12-02 까지 TypeError 로 멈췄다.
    status(n, "READY")
    status(n, "RECEIVED_GOAL")
    check("M2b READY → RECEIVED_GOAL 은 새 명령 → 회수 1 회, refund=True (D23)",
          len(revs) == 1 and revs[0][1].get('refund') is True and 'READY -> RECEIVED_GOAL' in revs[0][0], revs)
    revs.clear()
    status(n, "DRIVING")
    arm()
    status(n, "PAUSED")
    status(n, "RECOVERY_RUNNING")
    check("M3 PAUSED·RECOVERY 전환은 상태 콜백에서 회수 안 함 (종류별 판정은 guard 몫, D10 그대로)", not revs, revs)
    n.operator_priority = False
    status(n, "CANCELED")
    check("M4 operator_priority 끔이면 회수 안 함", not revs, revs)
    n.operator_priority = True
    n._op_revoke = orig

    n.destroy_node()
    rclpy.shutdown()
    print(f"\n== {'전부 통과' if FAIL == 0 else f'NG {FAIL}'}")
    sys.exit(1 if FAIL else 0)


if __name__ == '__main__':
    main()
