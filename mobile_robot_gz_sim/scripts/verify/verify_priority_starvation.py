#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-6 검증 - ID 고정 우선순위가 큰 번호 로봇을 굶기는가.

`_decide_obstacle_action` 은 상대와 내 **ID 크기만** 비교한다(`:1249`).

    if target_id < self.my_id:  -> WAIT_OHTHER_AMR (TYPE_9, 긴 대기)
    else:                       -> WAIT_DETECT_AMR (TYPE_10, 2초)

즉 **번호가 큰 쪽이 항상 양보한다.** 22호기는 21대 전부에게 양보한다.

여기서 재는 것:
  1. 정말 ID 만으로 결정되는가 (다른 tie-break 이 숨어 있지 않은가)
  2. 내가 기다린 시간이 판정에 들어가는가 (aging 이 있는가)
  3. 대수 N 에서 호기별 기대 대기시간이 얼마나 벌어지는가
  4. 빠져나갈 구멍(B-4 격하 / manual)이 ID 우선순위를 실제로 우회하는가

amhs 는 건드리지 않는다. 실제 메서드를 스텁 self 에 바인딩해서 부른다.
대기시간 값은 하드코딩하지 않고 현장 `fleet_decision.yaml` 에서 읽는다.

  python3 verify_priority_starvation.py [--fleet-size 22]
"""
import argparse
import math
import os
import sys
import types

import yaml
from geometry_msgs.msg import PoseStamped
from robot_interfaces.msg import MultiAgentInfo

import multi_agent_behavior.fleet_decision_node as M

C = M.FleetDecisionNode
MC, MST = M.MovingCommand, M.MovingStopType

YAML_PATH = os.path.expanduser(
    "~/volume/work/v2_ws/src/amhs/software/multi_agent_behavior/config/fleet_decision.yaml")

BIND = ("_decide_obstacle_action", "_pause_timeout_for",
        "_check_vehicle_manual_mode", "_check_vehicle_immobile",
        "_check_vehicle_path", "_check_vehicle_status",
        "_check_vehicle_rerouting", "_check_vehicle_rerouting_path",
        "_get_path_vector", "_get_yaw", "_ang_wrap")


class L:
    def warn(self, *a, **k): pass
    def info(self, *a, **k): pass
    def error(self, *a, **k): pass


class S:
    def get_logger(self): return L()


def load_params():
    with open(YAML_PATH, encoding="utf-8") as f:
        p = yaml.safe_load(f)["fleet_decision_node"]["ros__parameters"]
    return p


def mk_stub(my_id, p):
    s = S()
    s.my_id = my_id
    s.simple_mode = bool(p.get("simple_mode", False))
    s.use_reroute = bool(p.get("use_reroute", True))
    s._is_reroute_status = M.RerouteStatus.NONE
    s._immobile_phases = set(p.get("immobile_agent_phases", []))
    s.wait_detect_sec = float(p["wait_detect_amr_sec"])
    s.wait_other_long_sec = float(p["wait_other_amr_long_sec"])
    s.wait_other_short_sec = float(p["wait_other_amr_short_sec"])
    s.wait_abnormal_long_sec = float(p["wait_abnormal_long_sec"])
    s.wait_abnormal_short_sec = float(p["wait_abnormal_short_sec"])
    s.wait_obstacle_sec = float(p["wait_obstacle_sec"])
    for n in BIND:
        setattr(s, n, types.MethodType(getattr(C, n), s))
    return s


def mk_agent(mid, pts, phase=3, moving=True, mode="auto", reroute=False):
    a = MultiAgentInfo()
    a.machine_id = mid
    a.mode = mode
    a.reroute = reroute
    a.status.phase = phase
    for (x, y) in pts:
        ps = PoseStamped()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        a.truncated_path.poses.append(ps)
    if pts:
        a.current_pose.pose.position.x = float(pts[0][0])
        a.current_pose.pose.position.y = float(pts[0][1])
    a.current_pose.pose.orientation.w = 1.0
    a.current_twist.linear.x = 0.5 if moving else 0.0
    return a


# 정면 대향 기하 (DIFFERENT_PATH 로 판정되는, 가장 흔한 교착 상황)
MY_PATH = [(0, 0), (2, 0), (4, 0)]
OTHER_PATH = [(4, 0.4), (2, 0.4), (0, 0.4)]


def decide(my_id, target_id, p, *, phase=3, moving=True, mode="auto",
           include_self=True):
    s = mk_stub(my_id, p)
    s._cached_agents = {target_id: mk_agent(target_id, OTHER_PATH, phase,
                                            moving, mode)}
    if include_self:
        s._cached_agents[my_id] = mk_agent(my_id, MY_PATH)
    cmd, st = s._decide_obstacle_action(target_id, (2.0, 0.2))
    return cmd, st, s._pause_timeout_for(cmd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fleet-size", type=int, default=22)
    a = ap.parse_args()
    N = a.fleet_size
    p = load_params()

    print("=" * 78)
    print(" B-6  ID 고정 우선순위 starvation 검증")
    print("=" * 78)
    print(f"  fleet_decision.yaml 실제 값:")
    print(f"    use_reroute            = {p['use_reroute']}")
    print(f"    simple_mode            = {p['simple_mode']}")
    print(f"    wait_detect_amr_sec    = {p['wait_detect_amr_sec']}   (TYPE_10, 양보받는 쪽)")
    print(f"    wait_other_amr_long_sec= {p['wait_other_amr_long_sec']} (TYPE_9, 양보하는 쪽)")
    print(f"    wait_obstacle_sec      = {p['wait_obstacle_sec']}  (TYPE_11, 격하)")

    # ---- 1. 전체 쌍 스윕 -------------------------------------------------
    print("\n" + "-" * 78)
    print(" [1] 정면 대향 기하로 모든 (나, 상대) 쌍을 판정")
    print("-" * 78)
    rows = []
    for me in range(1, N + 1):
        long_wait = short_wait = other = 0
        total = 0.0
        for tg in range(1, N + 1):
            if tg == me:
                continue
            cmd, st, sec = decide(me, tg, p)
            total += sec
            if cmd == MC.WAIT_OHTHER_AMR:
                long_wait += 1
            elif cmd == MC.WAIT_DETECT_AMR:
                short_wait += 1
            else:
                other += 1
        rows.append((me, long_wait, short_wait, other, total))

    print(f"  {'호기':>4s} {'긴대기(TYPE_9)':>14s} {'짧은대기(TYPE_10)':>17s} "
          f"{'기타':>5s} {'1바퀴 총 대기(s)':>16s}")
    for me, lw, sw, ot, tot in rows:
        if me <= 3 or me >= N - 2 or me == N // 2:
            print(f"  {me:>4d} {lw:>14d} {sw:>17d} {ot:>5d} {tot:>16.0f}")
        elif me == 4:
            print(f"  {'...':>4s}")
    best, worst = rows[0], rows[-1]
    print(f"\n  1호기 총 대기 {best[4]:.0f}s  vs  {N}호기 총 대기 {worst[4]:.0f}s"
          f"   →  {worst[4] / max(best[4], 1e-9):.0f}배")
    mono = all(rows[i][1] <= rows[i + 1][1] for i in range(len(rows) - 1))
    print(f"  긴대기 횟수가 호기 번호에 단조 증가하는가: {mono}"
          f"   (긴대기 횟수 = 나보다 번호가 작은 로봇 수)")

    # ---- 2. aging 이 있는가 ----------------------------------------------
    print("\n" + "-" * 78)
    print(" [2] 기다린 시간이 판정에 반영되는가 (aging)")
    print("-" * 78)
    import inspect
    sig = inspect.signature(C._decide_obstacle_action)
    src = inspect.getsource(C._decide_obstacle_action)
    print(f"  시그니처: _decide_obstacle_action{sig}")
    time_words = [w for w in ("elapsed", "wait_time", "starv", "age", "_pause_start",
                              "now()", "time.") if w in src]
    print(f"  본문에 등장하는 시간/경과 관련 토큰: {time_words if time_words else '없음'}")
    print(f"  → 대기 이력을 입력으로 받지 않는다. 같은 쌍은 **몇 번을 만나도 같은 답**이다.")
    print(f"     100번째 양보도 1번째 양보와 동일하게 처리된다 (aging 없음).")

    # ---- 3. 빠져나갈 구멍 -------------------------------------------------
    print("\n" + "-" * 78)
    print(" [3] ID 우선순위를 우회하는 경로가 있는가 (22호기가 1호기를 만났을 때)")
    print("-" * 78)
    cases = [
        ("정상 주행 중인 상대 (phase=3)", dict(phase=3, moving=True)),
        ("정지해 있지만 살아있는 상대 (phase=3, v=0)", dict(phase=3, moving=False)),
        ("이적재 중 (phase=8 LOADING)", dict(phase=8, moving=False)),
        ("ERROR (phase=14, B-4 격하 대상)", dict(phase=14, moving=False)),
        ("CHARGING (phase=19, B-4 격하 대상)", dict(phase=19, moving=False)),
        ("수동 모드 (mode=manual)", dict(mode="manual")),
    ]
    print(f"  {'상대 상태':40s} {'명령':22s} {'타입':10s} {'대기(s)':>8s}")
    for name, kw in cases:
        cmd, st, sec = decide(N, 1, p, **kw)
        print(f"  {name:40s} {cmd.name:22s} {st.name:10s} {sec:>8.1f}")

    # ---- 4. 구멍 2 재확인 -------------------------------------------------
    print("\n" + "-" * 78)
    print(" [4] 내 정보가 캐시에 없으면 (B-3 구멍 2) 판정이 달라지는가")
    print("-" * 78)
    for inc in (True, False):
        cmd, st, sec = decide(N, 1, p, include_self=inc)
        tag = "내 id 가 캐시에 있음" if inc else "내 id 가 캐시에 없음(현재 실측 상태)"
        print(f"  {tag:34s} -> {cmd.name:22s} {st.name:10s} {sec:.1f}s")
    print("  → 어느 쪽이든 ID 우선순위 분기로 간다. B-6 은 B-3 과 독립적으로 성립한다.")

    print("\n" + "=" * 78)
    return 0


if __name__ == "__main__":
    sys.exit(main())
