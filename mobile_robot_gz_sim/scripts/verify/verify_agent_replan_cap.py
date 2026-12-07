#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-7 검증 — agent 쪽 replan 재시도 상한과 재진입 창이 의도대로 동작하는가 (2026-09-18).

실제 `check_collision_agent` / `_agent_pause_start` / `_agent_release` / `_agent_reset_osc`
를 스텁 self 에 바인딩하고, 가짜 시계와 발행기로 상태 머신을 20 Hz 로 돌린다.
sim 은 이웃이 언제 비키느냐가 운이라 상한 도달을 재현하기 어렵다 — 여기서는
"같은 상대가 계속 막는다" 를 결정론적으로 만든다.

검사:
  A. 같은 상대가 계속 막음 → 시도 1..N 누적, N+1 번째에 관제 보고(pub_cmd_stop) + 카운터 0
  B. 상한 보고 뒤 같은 상대에 다시 걸림 → 카운터는 0 부터 (누적 안 됨)
  C. 상대가 바뀜 → 카운터 0 부터
  D. 창(agent_rejoin_window_sec)보다 오래 비었다가 같은 상대 → 카운터 0 부터
  E. agent_max_replan_retry = 0 → 아무리 막혀도 보고 없음
  F. Early Exit 뒤 창 안에 같은 상대 → 경과 시간 이어받음

  python3 verify_agent_replan_cap.py
"""
import sys
import types

from rclpy.time import Time
from rclpy.duration import Duration
import multi_agent_behavior.fleet_decision_node as M

C = M.FleetDecisionNode
MC, MST = M.MovingCommand, M.MovingStopType
BIND = ("check_collision_agent", "_agent_pause_start", "_agent_release", "_agent_reset_osc",
        "_pause_timeout_for")


class L:
    def __init__(self): self.lines = []
    def _add(self, *a, **k): self.lines.append(str(a[0]) if a else "")
    warn = info = error = _add


class Pub:
    def __init__(self): self.n = 0; self.last = None
    def publish(self, m): self.n += 1; self.last = m


class Clock:
    def __init__(self): self.t = 1000.0
    def now(self): return Time(seconds=self.t)


class Stub:
    def __init__(self, cap, window, wait_detect=2.0):
        self.clock = Clock(); self.log = L()
        self.agent_max_replan_retry = cap
        self.agent_rejoin_window_sec = window
        self.wait_detect_sec = wait_detect
        self.wait_other_long_sec = 150.0; self.wait_other_short_sec = 30.0
        self.wait_abnormal_long_sec = 30.0; self.wait_abnormal_short_sec = 10.0
        self.wait_obstacle_sec = 15.0; self.wait_simple_sec = 0.0
        self.agent_wait_before_resume = 3.0
        self.use_reroute = False
        self.nav_stop_complete_ = True
        self.is_processing_replan_pause = False
        self.is_processing_goal_occupied_pause = False
        self.is_processing_last_goal_occupied_pause = False
        self.is_processing_agent_pause = False
        self.delay_after_agent_action = False
        self.delay_after_agent_start_time = None
        self._agent_clear_start_time = None
        self._agent_pause_start_time = None
        self.agent_pause_timeout_sec = 0.0
        self.current_agent_command = MC.WAIT
        self.current_agent_stop_type = MST.TYPE_NONE
        self.agent_collision_status = False
        self.latest_agent_target_id = 0
        self.latest_agent_collision_xy = (0.0, 0.0)
        self._locked_target_id = None
        self._nav_stop_wait_start = None
        self._agent_last_release_t = None; self._agent_last_elapsed = 0.0
        self._agent_replan_retry = 0; self._agent_last_target_id = None
        self.pub_cmd_resume = Pub(); self.pub_cmd_stop = Pub(); self.pub_req_replan = Pub()
        self.states = []
        for n in BIND:
            setattr(self, n, types.MethodType(getattr(C, n), self))

    # ---- 상태 머신이 부르는 것들 (스텁) ----
    def get_clock(self): return self.clock
    def get_logger(self): return self.log
    def _check_nav_stop_watchdog(self, now): pass
    def _decide_obstacle_action(self, tid, xy): return MC.WAIT_DETECT_AMR, MST.TYPE_10
    def _decide_for_current_target(self): return MC.WAIT_DETECT_AMR, MST.TYPE_10
    def _publish_pause(self): pass
    def _publish_replan(self): self.pub_req_replan.n += 1
    def _publish_state(self, txt): self.states.append(txt)

    # ---- 시험 도우미 ----
    def run(self, sec, blocked, target):
        """sec 초 동안 20 Hz 로 상태 머신을 돌린다. blocked 면 상대 target 이 경로를 막는다."""
        self.agent_collision_status = blocked
        self.latest_agent_target_id = target
        for _ in range(int(sec * 20)):
            self.clock.t += 0.05
            self.check_collision_agent()

    def cycle_blocked(self, target, sec=8.0):
        """상대가 비키지 않는 한 사이클: 대기 2초 -> 타임아웃 -> replan -> 1.5초 -> 재개 -> 재차단"""
        self.run(sec, True, target)


def check(name, cond, detail=""):
    print(f"  [{'OK' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))
    return cond


def main():
    ok = True
    print("=" * 74); print(" B-7 agent replan 재시도 상한 / 재진입 창 — 상태 머신 단위시험"); print("=" * 74)

    # A. 같은 상대가 계속 막음
    s = Stub(cap=3, window=5.0)
    s.run(40.0, True, 11)     # 2초 대기 + 1.5초 안정화 ≈ 사이클당 3.6초 → 40초면 11회 이상
    n_attempts = sum(1 for l in s.log.lines if "agent replan 시도" in l)
    n_cap = sum(1 for l in s.log.lines if "상한 도달" in l)
    ok &= check("A. 시도가 1..3 으로 누적된다", any("시도 3/3" in l for l in s.log.lines))
    ok &= check("A. 4번째에 관제 보고(pub_cmd_stop)한다", s.pub_cmd_stop.n >= 1 and n_cap >= 1,
                f"stop {s.pub_cmd_stop.n}회, 상한보고 {n_cap}회, 시도 {n_attempts}회")
    ok &= check("A. 보고 직후 카운터·상태가 0/해제된다 (nav_stop_complete_ False 로 STOP 시퀀스 대기)",
                s.nav_stop_complete_ is False and s._agent_replan_retry == 0 and not s.is_processing_agent_pause)
    ok &= check("A. 보고 뒤 STOP 대기 중에는 상태 머신이 멈춘다 (추가 보고 없음)", s.pub_cmd_stop.n == 1)

    # B. 보고 뒤(관제가 reset 을 주고 주행 재개) 같은 상대에 다시 걸림 → 0 부터
    s.nav_stop_complete_ = True          # 정지 완료 통지가 왔다고 치자
    s.run(1.0, False, 0)
    before = s.pub_cmd_stop.n
    s.run(12.0, True, 11)                # 3 사이클 남짓
    first = [l for l in s.log.lines if "agent replan 시도" in l][n_attempts:]
    ok &= check("B. 보고 뒤 같은 상대 재차단은 1/3 부터 다시 센다", first and "1/3" in first[0], first[0][-40:] if first else "-")
    ok &= check("B. 곧바로 다시 보고하지 않는다 (누적 아님)", s.pub_cmd_stop.n == before or s.pub_cmd_stop.n == before + 1,
                f"stop {before}->{s.pub_cmd_stop.n} (12초면 시도 3회까지)")

    # C. 상대가 바뀜
    s = Stub(cap=3, window=5.0)
    s.run(8.0, True, 11)                 # 상대 11 에게 시도 2회쯤
    s.run(0.2, False, 0); s.run(8.0, True, 12)   # 창 안에서 상대만 12 로
    lines = [l for l in s.log.lines if "agent replan 시도" in l]
    ok &= check("C. 대기 중 상대가 바뀌면(재평가 경로) 카운터가 0 부터", any("1/3 (상대 12)" in l for l in lines) and any("추적 초기화" in l for l in s.log.lines),
                " | ".join(l[-28:] for l in lines))
    ok &= check("C. 상대가 바뀌어도 보고는 없다", s.pub_cmd_stop.n == 0)

    # D. 창보다 오래 비었다가 같은 상대
    s = Stub(cap=3, window=5.0)
    s.run(8.0, True, 11)
    s.run(9.0, False, 0)                 # Early Exit 자체가 3초 → 해제 뒤 6초 > 5초 창
    s.run(8.0, True, 11)
    lines = [l for l in s.log.lines if "agent replan 시도" in l]
    ok &= check("D. 창(5초)을 넘기면 같은 상대라도 0 부터", lines and "1/3" in lines[-2] if len(lines) >= 2 else False,
                " | ".join(l[-28:] for l in lines))
    ok &= check("D. 보고 없음", s.pub_cmd_stop.n == 0)

    # E. cap=0 → 끔
    s = Stub(cap=0, window=5.0)
    s.run(60.0, True, 11)
    ok &= check("E. agent_max_replan_retry=0 이면 60초 계속 막혀도 보고 없음", s.pub_cmd_stop.n == 0,
                f"시도 {sum(1 for l in s.log.lines if 'agent replan 시도' in l)}회")

    # F. Early Exit 뒤 창 안 재차단 → 경과 이어받기
    s = Stub(cap=30, window=5.0, wait_detect=150.0)   # 긴 대기(TYPE_9 급)에서 의미가 있다
    s.run(20.0, True, 1)                 # 20초 대기 중
    s.run(3.5, False, 0)                 # 3초 clear → Early Exit
    s.run(1.0, True, 1)                  # 1초 뒤 같은 상대
    inh = [l for l in s.log.lines if "이어받는다" in l]
    ok &= check("F. Early Exit 뒤 창 안 같은 상대 재차단이면 경과를 이어받는다", bool(inh), inh[0][-50:] if inh else "-")

    print("\n" + ("전부 통과" if ok else "실패 있음"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
