#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-3 검증 - `_check_vehicle_path` 가 chord 벡터만 보는 것이 실제 오판을 내는가.

fleet_decision_node.py 의 판정식:

    my_vec    = truncated_path 의 poses[0] -> poses[-1] 단위벡터
    other_vec = 상대 것도 동일
    dot > 0.707 (45도) 이면 SAME_PATH, 아니면 DIFFERENT_PATH

즉 **경로 중간이 어떻게 생겼는지, 두 로봇이 어디에 있는지는 안 본다.**
시작점과 끝점만 잇는다. 굽은 경로에서 chord 가 실제 진행 방향과 달라지면
오판이 생길 수 있다는 것이 B-3 의 주장이다.

**중요한 전제**: 이 함수는 path_validator 가 이미 충돌을 잡은 뒤에만 불린다.
그래서 "멀리 떨어진 평행 통로를 SAME_PATH 로 본다" 는 시나리오는 애초에
성립하지 않는다(충돌 자체가 없다). 진짜 위험은 **가까이서 만나는데 chord 가
꺾여 방향을 반대로 읽는 경우**다. 그것만 골라서 잰다.

amhs 는 건드리지 않는다. 실제 메서드를 스텁 self 에 바인딩해서 부른다.

  python3 verify_path_direction.py
"""
import math
import sys
import types

from geometry_msgs.msg import Pose, PoseStamped
from robot_interfaces.msg import MultiAgentInfo

import multi_agent_behavior.fleet_decision_node as M

C = M.FleetDecisionNode
SAME, DIFF = M.SAME_PATH, M.DIFFERENT_PATH


def mk_agent(mid, pts, yaw_deg=0.0):
    a = MultiAgentInfo()
    a.machine_id = mid
    for (x, y) in pts:
        ps = PoseStamped()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        a.truncated_path.poses.append(ps)
    if pts:
        a.current_pose.pose.position.x = float(pts[0][0])
        a.current_pose.pose.position.y = float(pts[0][1])
    q = math.radians(yaw_deg)
    a.current_pose.pose.orientation.z = math.sin(q / 2.0)
    a.current_pose.pose.orientation.w = math.cos(q / 2.0)
    return a


class S:
    my_id = 2
    # [FIX] 전방 창. 0 이면 예전 동작(끝점까지). --window 로 바꾼다.
    path_dir_window_m = 0.5

    def get_logger(self):
        class L:
            def warn(self, *a, **k): pass
            def info(self, *a, **k): pass
        return L()


def bind(stub):
    for name in ("_check_vehicle_path", "_get_path_vector", "_get_yaw", "_ang_wrap"):
        setattr(stub, name, types.MethodType(getattr(C, name), stub))


# (이름, 내 경로, 상대 경로, 물리적으로 맞는 답, 설명)
CASES = [
    ("직선 동일방향",
     [(0, 0), (3, 0), (6, 0)], [(2, 0.4), (5, 0.4), (8, 0.4)], SAME,
     "같은 통로를 같은 방향. 가장 기본"),

    ("직선 정면대향",
     [(0, 0), (3, 0), (6, 0)], [(8, 0.4), (5, 0.4), (2, 0.4)], DIFF,
     "같은 통로를 마주보고. 반드시 DIFFERENT 여야"),

    ("직교 교차",
     [(0, 0), (3, 0), (6, 0)], [(4, -3), (4, 0), (4, 3)], DIFF,
     "십자로에서 교차. 다른 경로가 맞다"),

    ("코너: 나는 직진, 상대는 같은 통로 진입 후 좌회전",
     [(0, 0), (4, 0), (8, 0)], [(1, 0.4), (5, 0.4), (5, 4)], SAME,
     "충돌 지점 부근에서는 둘 다 +x 로 같은 방향인데, "
     "상대 chord 가 꺾여 45도를 넘으면 DIFFERENT 로 오판"),

    ("코너: 둘 다 같은 L 자 경로, 진행 구간만 다름",
     [(0, 0), (4, 0), (4, 4)], [(4, 0.4), (4, 4), (4, 8)], SAME,
     "상대는 이미 코너를 돌아 +y, 나는 아직 +x. chord 로는 45도 경계"),

    ("코너: 마주보는데 chord 가 같은 쪽",
     [(0, 0), (4, 0), (4, 4)], [(4.4, 4), (4.4, 0), (8, 0)], DIFF,
     "실제로는 서로 마주 오는데 chord 내적이 양수가 되면 SAME 오판"),

    ("상대 경로가 아주 짧음 (<0.1m)",
     [(0, 0), (3, 0), (6, 0)], [(3, 0.4), (3.02, 0.4)], None,
     "벡터를 못 만들어 yaw fallback 으로 넘어간다"),
]


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--window", type=float, default=None,
                    help="전방 구간 길이(m). 0 이면 수정 전 동작(끝점까지)")
    a = ap.parse_args()
    stub = S()
    if a.window is not None:
        stub.path_dir_window_m = a.window
    bind(stub)
    print(f"  path_dir_window_m = {stub.path_dir_window_m}"
          + ("   (수정 전 동작)" if stub.path_dir_window_m <= 0 else ""))
    print("=" * 78)
    print(" B-3  _check_vehicle_path (chord 벡터 비교) 오판 검증")
    print("      판정식: truncated_path 시작->끝 단위벡터 내적 > 0.707 이면 SAME_PATH")
    print("=" * 78)

    wrong = []
    for name, mine, other, expect, desc in CASES:
        stub._cached_agents = {
            2: mk_agent(2, mine, yaw_deg=0.0),
            3: mk_agent(3, other, yaw_deg=0.0),
        }
        got = stub._check_vehicle_path(stub._cached_agents[3])
        mv = stub._get_path_vector(stub._cached_agents[2].truncated_path.poses)
        ov = stub._get_path_vector(stub._cached_agents[3].truncated_path.poses)
        dot = (mv[0] * ov[0] + mv[1] * ov[1]) if (mv and ov) else float("nan")
        gs = "SAME" if got == SAME else "DIFF"
        if expect is None:
            verdict = "(yaw fallback)"
        elif got == expect:
            verdict = "OK"
        else:
            verdict = "** 오판 **"
            wrong.append((name, desc))
        es = "-" if expect is None else ("SAME" if expect == SAME else "DIFF")
        print(f"\n  {name}")
        print(f"    내 chord={mv}  상대 chord={ov}  내적={dot:+.3f}")
        print(f"    기대 {es:4s}  판정 {gs:4s}   {verdict}")
        print(f"    {desc}")

    print("\n" + "=" * 78)
    if not wrong:
        print("  [결론] 시험한 기하에서 오판 없음. 현재 판정식으로 충분하다.")
    else:
        print(f"  [결론] 오판 {len(wrong)}건:")
        for n, d in wrong:
            print(f"     - {n}: {d}")
        print("         충돌 지점 부근의 국소 방향(진행 방향)을 쓰도록 고치면 해결된다.")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    sys.exit(main())
