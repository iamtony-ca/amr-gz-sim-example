#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""_move_result_callback 의 /nav_stop_complete 발행 조건을 전수 검증한다.

실제 NavigationManagerNode 를 띄우고 _move_result_callback 을 직접 호출해,
goal 종료 상태 x 정지 진행 여부 x 재라우팅 여부의 모든 조합에서
/nav_stop_complete 가 나오는지 관측한다. 로직을 흉내내지 않고 진짜 코드를 돈다.

--module 로 변경 전 소스를 지정하면 A/B 비교가 된다.

    # 변경 후 (작업 트리)
    ROS_DOMAIN_ID=77 python3 verify_stop_complete_matrix.py

    # 변경 전 (커밋에서 꺼냄)
    cd "$AMHS_DIR" && git show 6e9178a:software/navigation/navigation_manager/\
navigation_manager/navigation_manager_node.py > /tmp/nm_old.py
    ROS_DOMAIN_ID=77 python3 verify_stop_complete_matrix.py --module /tmp/nm_old.py
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import importlib.util
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from std_msgs.msg import Bool

WS = os.environ.get("MY_WS_DIR", _SP.WS + "")
DEFAULT_MODULE = os.path.join(
    WS, "src/amhs/software/navigation/navigation_manager/"
        "navigation_manager/navigation_manager_node.py")


def load_module(path):
    spec = importlib.util.spec_from_file_location("nm_under_test", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["nm_under_test"] = mod
    spec.loader.exec_module(mod)
    return mod


class FakeResult:
    def __init__(self, status):
        self.status = status


class FakeFuture:
    def __init__(self, status):
        self._r = FakeResult(status)

    def result(self):
        return self._r


class Observer(Node):
    def __init__(self):
        super().__init__("stop_complete_observer")
        self.hits = []
        self._lock = threading.Lock()
        self.create_subscription(Bool, "/nav_stop_complete", self._cb, 10)

    def _cb(self, msg):
        with self._lock:
            self.hits.append(bool(msg.data))

    def take(self):
        with self._lock:
            out = list(self.hits)
            self.hits.clear()
        return out


# (status, stop_in_flight, reroute_in_flight, 기대 발행 여부, 설명)
CASES = [
    (GoalStatus.STATUS_CANCELED,  True,  False, True,
     "정상 정지: STOP -> cancel -> CANCELED"),
    (GoalStatus.STATUS_CANCELED,  True,  True,  True,
     "재라우팅 중 정지: CANCELED + reroute_in_flight"),
    (GoalStatus.STATUS_CANCELED,  False, False, False,
     "정지와 무관한 취소: 통지 불필요"),
    (GoalStatus.STATUS_SUCCEEDED, True,  False, True,
     "[경합] cancel 전에 goal 이 SUCCEEDED 로 먼저 끝남"),
    (GoalStatus.STATUS_ABORTED,   True,  False, True,
     "[경합] cancel 전에 goal 이 ABORTED 로 먼저 끝남"),
    (GoalStatus.STATUS_SUCCEEDED, False, False, False,
     "평범한 도착: 통지 불필요"),
    (GoalStatus.STATUS_ABORTED,   False, False, False,
     "평범한 실패: 통지 불필요"),
]

STATUS_NAME = {
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--module", default=DEFAULT_MODULE)
    args = ap.parse_args()

    print(f"대상 모듈: {args.module}")
    mod = load_module(args.module)

    rclpy.init()
    node = mod.NavigationManagerNode()
    obs = Observer()

    exe = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    exe.add_node(node)
    exe.add_node(obs)
    t = threading.Thread(target=exe.spin, daemon=True)
    t.start()
    time.sleep(1.5)          # 구독 매칭 대기 (VOLATILE 이라 놓치면 안 된다)
    obs.take()

    results = []
    for status, sif, rif, expect, desc in CASES:
        with node._state_lock:
            node._stop_in_flight = sif
            node._reroute_in_flight = rif
            node.nav_stop_command = False
            node._goal_handle = object()
        node._goal_finished_event.clear()

        node._move_result_callback(FakeFuture(status))
        time.sleep(0.5)
        got = len(obs.take()) > 0
        ok = (got == expect)
        results.append((ok, STATUS_NAME[status], sif, rif, expect, got, desc))

        # 부수 상태도 확인: _stop_in_flight 는 어떤 경로로든 내려가야 한다
        assert node._stop_in_flight is False, \
            f"_stop_in_flight 가 남았다: {STATUS_NAME[status]}/{sif}/{rif}"

    exe.shutdown()
    node.destroy_node()
    obs.destroy_node()
    rclpy.shutdown()

    print()
    print(f"{'':2} {'status':10} {'stop':5} {'rrt':5} {'기대':5} {'실측':5}  설명")
    print("-" * 92)
    npass = 0
    for ok, sname, sif, rif, expect, got, desc in results:
        npass += ok
        print(f"{'OK' if ok else 'NG':2} {sname:10} "
              f"{str(sif):5} {str(rif):5} {str(expect):5} {str(got):5}  {desc}")
    print("-" * 92)
    print(f"{npass}/{len(results)} 통과")
    return 0 if npass == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
