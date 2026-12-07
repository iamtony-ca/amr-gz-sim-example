#!/usr/bin/env python3
"""[09-30 사용자 결정 D10·D11 (가)] fleet_decision 단위시험 — amhs 모듈 대상.

D10: RECOVERY_* (와 PAUSED) 중에도 교차로 비우기(junction-escape)는 허용한다. unwedge(자기 구출)는 그대로 불허.
     관제 pause·도킹·종료 상태는 그대로 금지.
D11: abort·취소(CANCELED/FAILED) 뒤 같은 자리(0.3 m 안)·180 s 안·도킹 없이 받은 새 명령이면 무진전 시계를 이어서 센다.
     SUCCEEDED 뒤, 자리를 벗어난 뒤, 도킹 뒤, READY 가 10 s 넘게 이어진 뒤에는 지금처럼 새로 잡는다.

    source install/setup.bash && ROS_DOMAIN_ID=96 python3 test_jx_recovery_stuck_carry_units.py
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


def status(n, s):
    n.robot_status_callback(String(data=s))


def main():
    rclpy.init(args=["--ros-args", "-p", "my_machine_id:=1", "-p", "use_sim_time:=false", "-p", "v2_enable:=true",
                     "-p", "operator_priority_enable:=true", "-p", "junction_escape_enable:=true",
                     "-p", "unwedge_enable:=true", "-p", "no_progress_report_sec:=0.0"])
    n = FleetDecisionNode()
    pose = [0.0, 0.0, 0.0]
    n._own_pose = lambda: (pose[0], pose[1], pose[2])

    def hist_from(sec):
        now = n.get_clock().now()
        t = now.nanoseconds * 1e-9
        n._own_hist.clear()
        n._own_hist.append((t - sec, pose[0], pose[1]))
        return now

    # ------------------------------------------------------------------
    print("[J] D10 — RECOVERY 중 junction-escape 허용, unwedge 는 불허")
    n._nav_paused, n._docking = False, False
    for st in ("RECOVERY_RUNNING", "RECOVERY_SUCCESS", "RECOVERY_FAILURE", "PAUSED"):
        status(n, st)
        check(f"J1 {st}: junction-escape 허용", n._op_may('_junction_escape') is True)
        check(f"J2 {st}: unwedge 는 여전히 불허", n._op_may('_v2_unwedge_tick') is False)
    status(n, "RECOVERY_RUNNING")
    n._nav_paused = True
    check("J3 관제 pause 중이면 RECOVERY 라도 junction-escape 불허", n._op_may('_junction_escape') is False)
    n._nav_paused, n._docking = False, True
    check("J4 도킹 중이면 불허", n._op_may('_junction_escape') is False)
    n._docking = False
    for st in ("IDLE", "SUCCEEDED", "CANCELED", "FAILED"):
        status(n, st)
        check(f"J5 종료 상태 {st}: 불허", n._op_may('_junction_escape') is False)
    status(n, "RECOVERY_RUNNING")
    check("J6 전송 관문(_op_gate)도 junction-escape 를 RECOVERY 에서 통과", n._op_gate('_junction_escape') is True)
    check("J7 그때 기록된 기동 종류로 guard 가 회수하지 않는다 (RECOVERY 유지 중)",
          n._motion_allowed(n._man_kind) is True, n._man_kind)
    status(n, "CANCELED")
    check("J8 종료 상태가 되면 guard 기준으로 불허 (회수 대상)", n._motion_allowed(n._man_kind) is False)

    # ------------------------------------------------------------------
    print("[K] D11 — abort·취소 뒤 같은 자리 재명령이면 무진전 시계를 이어서 센다")
    status(n, "IDLE")
    status(n, "RECEIVED_GOAL")
    n._active_since = n.get_clock().now() - Duration(seconds=40)   # 이번 명령이 40 s 전에 시작
    status(n, "DRIVING")
    status(n, "RECOVERY_RUNNING")
    now = hist_from(40.0)
    s0 = n._stuck_sec(now)
    check("K0 준비: 40 s 제자리", 39.0 <= s0 <= 41.5, f"{s0:.1f}")
    status(n, "CANCELED")                  # 관제 재명령으로 이전 goal 취소
    status(n, "READY")                     # 곧 새 명령
    status(n, "RECEIVED_GOAL")
    s1 = n._stuck_sec(n.get_clock().now())
    check("K1 CANCELED → READY(짧게) → RECEIVED_GOAL, 같은 자리 → 시계 이어짐 (예전: 0 으로 리셋)", s1 >= 39.0, f"{s1:.1f}")
    status(n, "RECOVERY_RUNNING")
    status(n, "FAILED")
    status(n, "RECEIVED_GOAL")
    s2 = n._stuck_sec(n.get_clock().now())
    check("K2 FAILED 뒤 같은 자리 새 명령 → 이어짐", s2 >= 39.0, f"{s2:.1f}")

    # SUCCEEDED 뒤에는 새로 잡는다 (09-28 결정: 작업·도킹 시간을 넘기지 않음)
    status(n, "SUCCEEDED")
    hist_from(300.0)
    status(n, "RECEIVED_GOAL")
    s3 = n._stuck_sec(n.get_clock().now())
    check("K3 SUCCEEDED 뒤 새 명령 → 새로 잡음", s3 < 1.0, f"{s3:.2f}")

    # 자리를 벗어난 뒤 새 명령
    n._active_since = n.get_clock().now() - Duration(seconds=40)
    status(n, "DRIVING")
    hist_from(40.0)
    status(n, "CANCELED")
    pose[0] = 0.8
    hist_from(0.0)
    status(n, "RECEIVED_GOAL")
    s4 = n._stuck_sec(n.get_clock().now())
    check("K4 CANCELED 뒤 0.8 m 옮긴 자리에서 새 명령 → 새로 잡음", s4 < 1.0, f"{s4:.2f}")
    pose[0] = 0.0

    # 도킹이 끼면 새로 잡는다
    n._active_since = n.get_clock().now() - Duration(seconds=40)
    status(n, "DRIVING")
    hist_from(40.0)
    status(n, "CANCELED")
    if hasattr(n, '_on_dock_monitoring'):
        class _D:
            ros_dock_docking = 1
        n._on_dock_monitoring(_D())
        _D.ros_dock_docking = 0
        n._on_dock_monitoring(_D())
    status(n, "RECEIVED_GOAL")
    s5 = n._stuck_sec(n.get_clock().now())
    check("K5 CANCELED 뒤 도킹을 거친 새 명령 → 새로 잡음", s5 < 1.0, f"{s5:.2f}")

    # READY 가 10 s 넘게 이어지면(목표 점유로 정말 기다림) RECEIVED_GOAL 에서 새로 잡는다
    n._active_since = n.get_clock().now() - Duration(seconds=40)
    status(n, "DRIVING")
    hist_from(40.0)
    status(n, "CANCELED")
    status(n, "READY")
    if hasattr(n, '_ready_since') and n._ready_since is not None:
        n._ready_since = n._ready_since - Duration(seconds=15)
    status(n, "RECEIVED_GOAL")
    s6 = n._stuck_sec(n.get_clock().now())
    check("K6 READY 가 15 s 이어진 뒤 RECEIVED_GOAL → 새로 잡음", s6 < 1.0, f"{s6:.2f}")

    # 180 s 넘게 지난 뒤 새 명령
    n._active_since = n.get_clock().now() - Duration(seconds=40)
    status(n, "DRIVING")
    hist_from(40.0)
    status(n, "CANCELED")
    if hasattr(n, '_last_end') and n._last_end:
        n._last_end['t'] = n._last_end['t'] - Duration(seconds=200)
    status(n, "RECEIVED_GOAL")
    s7 = n._stuck_sec(n.get_clock().now())
    check("K7 종료 뒤 200 s 지나 받은 새 명령 → 새로 잡음", s7 < 1.0, f"{s7:.2f}")

    n.destroy_node()
    rclpy.shutdown()
    print(f"\n== {'전부 통과' if FAIL == 0 else f'NG {FAIL}'}")
    sys.exit(1 if FAIL else 0)


if __name__ == '__main__':
    main()
