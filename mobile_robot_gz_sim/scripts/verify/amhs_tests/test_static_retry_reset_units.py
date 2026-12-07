#!/usr/bin/env python3
"""[09-28 현장 이상 2] 정적 장애물 replan 재시도 횟수 초기화 단위시험 — amhs fleet_decision 대상.

현장: 경로에 살짝 걸치는 장애물을 두고 반복 롱런 → 바퀴마다 replan 1회가 **다음 바퀴로 누적**되어
      10바퀴째 "같은 상황에서 replan 10회 실패 → 관제 보고" 로 cancel 됐다 (간격 557 s 인데 같은 자리라 이어받음).
수정 (사용자 결정): 새 관제 명령·goal 종료 때 항상 초기화(F-a·F-b), 한 명령 안에서도 해제 지점에서 2.0 m
      벗어난 적이 있으면 새 상황(F-c). 제자리에서 agent 정지가 끼는 경우(M-11 목적)는 계속 이어받는다.

실제 상태기계(check_collision_obstacle)를 가짜 시계로 돌린다.
    source install/setup.bash && ROS_DOMAIN_ID=97 python3 test_static_retry_reset_units.py
    FDN_MODULE=<fleet_decision_node_bk260928b.py 경로> 로 주면 수정 전 파일로 같은 시나리오를 돌린다(차이 확인용).
"""
import importlib.util
import os
import sys

import rclpy
from rclpy.publisher import Publisher
from rclpy.time import Time
from robot_interfaces.msg import PathStaticCollisionInfo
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


class Rec:
    def __init__(self, name):
        self.name = name
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


class FakeClock:
    def __init__(self, clock_type, t0_ns):
        self.clock_type = clock_type
        self.ns = t0_ns

    def now(self):
        return Time(nanoseconds=self.ns, clock_type=self.clock_type)


class Sim:
    """노드 + 가짜 시계 + 가짜 자세. 0.1 s 틱으로 check_collision_obstacle, 0.5 s 마다 자세 이력."""

    def __init__(self, n):
        self.n = n
        real = n.get_clock()
        self.clock = FakeClock(real.clock_type, real.now().nanoseconds)
        n.get_clock = lambda: self.clock
        self.pose = [0.0, 0.0, 0.0]
        n._own_pose = lambda: (self.pose[0], self.pose[1], self.pose[2])
        self.pubs = {}
        for k, v in list(vars(n).items()):
            if isinstance(v, Publisher):
                r = Rec(k)
                setattr(n, k, r)
                self.pubs[k] = r
        self.k = 0

    def stops(self):
        return len(self.pubs['pub_cmd_stop'].msgs) if 'pub_cmd_stop' in self.pubs else 0

    def status(self, s):
        self.n.robot_status_callback(String(data=s))

    def flag(self, on, hit=(1.0, 0.0)):
        m = PathStaticCollisionInfo()
        m.replan_request = bool(on)
        m.hit_x, m.hit_y = float(hit[0]), float(hit[1])
        self.n.on_replan_flag(m)

    def run(self, sec, move_to=None):
        """sec 초 동안 틱. move_to 를 주면 그 사이 자세를 직선으로 옮긴다."""
        steps = int(round(sec / 0.1))
        x0, y0 = self.pose[0], self.pose[1]
        for i in range(steps):
            self.clock.ns += 100_000_000
            if move_to is not None:
                f = (i + 1) / steps
                self.pose[0] = x0 + (move_to[0] - x0) * f
                self.pose[1] = y0 + (move_to[1] - y0) * f
            self.n.check_collision_obstacle()
            self.k += 1
            if self.k % 5 == 0:
                self.n._v2_own_hist_tick()

    def block_and_replan(self, hit=(1.0, 0.0), clear_after=True):
        """막힘 → 15 s pause → replan → 1.5 s 뒤 재개.
        clear_after 면 replan 직후(새 경로가 비었을 때 path_validator 가 하듯) 막힘 해제를 알린다.
        clear_after=False 면 새 경로도 막혀 있다(막힘 유지 → 재개 즉시 다시 pause)."""
        self.flag(True, hit)
        self.run(15.5)
        if clear_after:
            self.flag(False, hit)
        self.run(2.5)
        return self.n._static_replan_retry

    def long_idle(self, sec):
        """이적재·다음 바퀴 사이: 틱 없이 시간만 (상태가 종료라 SM 은 어차피 멈춘다)."""
        self.clock.ns += int(sec * 1e9)


def fresh():
    n = FleetDecisionNode()
    return Sim(n)


def main():
    rclpy.init(args=["--ros-args", "-p", "my_machine_id:=1", "-p", "use_sim_time:=false", "-p", "v2_enable:=true",
                     "-p", "operator_priority_enable:=true", "-p", "no_progress_report_sec:=0.0",
                     "-p", "static_same_spot_m:=0.3", "-p", "static_max_replan_retry:=10"])
    print(f"대상: {os.environ.get('FDN_MODULE') or 'amhs multi_agent_behavior (설치본)'}")

    # ------------------------------------------------------------------
    print("[R1] 현장 재현: 같은 자리 장애물을 12바퀴 — 바퀴마다 새 관제 명령")
    s = fresh()
    retries = []
    for lap in range(12):
        s.status("RECEIVED_GOAL"); s.status("DRIVING")
        s.pose[:] = [0.0, 0.0, 0.0]
        r = s.block_and_replan()
        retries.append(r)
        s.run(20.0, move_to=(30.0, 0.0))       # 통과해서 노선 끝까지
        s.status("SUCCEEDED")
        s.long_idle(520.0)                      # 이적재·한 바퀴 (현장 간격 557 s)
        s.pose[:] = [0.0, 0.0, 0.0]
    check("R1-1 12바퀴 동안 관제 보고(STOP) 0 (예전: 11바퀴째 보고·cancel)", s.stops() == 0, f"STOP {s.stops()}회")
    check("R1-2 바퀴마다 replan 재시도가 1 부터", all(r == 1 for r in retries), retries)

    # ------------------------------------------------------------------
    print("[R2] 한 명령 안에서 같은 장애물을 두 번 지남")
    s = fresh()
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    r1 = s.block_and_replan()
    s.run(6.0, move_to=(2.5, 0.0))             # 해제 지점에서 2.5 m
    s.run(6.0, move_to=(0.0, 0.0))             # 돌아옴 (노선이 같은 자리를 다시 지남)
    r2 = s.block_and_replan()
    check("R2-1 2.5 m 벗어났다 돌아와 같은 자리 재차단 → 새 상황 (재시도 1)", (r1, r2) == (1, 1), (r1, r2))
    s = fresh()
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    r1 = s.block_and_replan()
    s.run(6.0, move_to=(1.5, 0.0))             # 1.5 m 만 (2.0 m 미만)
    s.run(6.0, move_to=(0.0, 0.0))
    r2 = s.block_and_replan()
    check("R2-2 1.5 m 만 움직였으면 같은 상황 이어받음 (재시도 2)", (r1, r2) == (1, 2), (r1, r2))

    # ------------------------------------------------------------------
    print("[R3] M-11 목적 유지: 제자리에서 긴 간격(agent 정지 끼움) 뒤 같은 자리 재차단")
    s = fresh()
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    r1 = s.block_and_replan()
    s.run(60.0, move_to=(0.3, 0.0))            # 60 s, 0.3 m 만 (agent 정지 흉내)
    r2 = s.block_and_replan()
    check("R3-1 60 s 간격이지만 제자리 → 이어받음 (재시도 2)", (r1, r2) == (1, 2), (r1, r2))

    print("[R4] 정말 못 지나감: 제자리에서 계속 막힘 → 10회 뒤 관제 보고 (기존 동작)")
    s = fresh()
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    for i in range(12):
        s.block_and_replan(clear_after=False)
        if s.stops():
            break
    check("R4-1 replan 10회 뒤 11번째에서 관제 보고 1회", s.stops() == 1, f"STOP {s.stops()}회 (루프 {i + 1})")

    print("[R7] 09-29 D1-ⓑ: BT 가 recovery 안(RECOVERY_*)에 있으면 replan 요청은 내되 시도 횟수에 넣지 않는다")
    s = fresh()
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    r1 = s.block_and_replan(clear_after=False)            # PAUSED/DRIVING 에서 1회 → 1
    s.status("RECOVERY_RUNNING")
    reps0 = len(s.pubs['pub_req_replan'].msgs) if 'pub_req_replan' in s.pubs else -1
    for _ in range(12):                                    # recovery 에 붙잡힌 채 12번 시한 도달
        s.block_and_replan(clear_after=False)
    r_rec = s.n._static_replan_retry
    reps1 = len(s.pubs['pub_req_replan'].msgs) if 'pub_req_replan' in s.pubs else -1
    check("R7-1 RECOVERY 중 시한 12번 → 시도 횟수 그대로(1), 관제 보고 0",
          r1 == 1 and r_rec == 1 and s.stops() == 0, (r1, r_rec, s.stops()))
    check("R7-2 RECOVERY 중에도 replan 요청은 낸다 (래치 — recovery 뒤 계산)", reps1 > reps0, (reps0, reps1))
    s.status("PAUSED")
    r2 = s.block_and_replan(clear_after=False)
    check("R7-3 recovery 에서 나오면(PAUSED) 다시 센다 (1 → 2)", r2 == 2, r2)

    print("[R5] 짧은 간격(5 s 안) 진동: 경과 이어받기 (기존 동작)")
    s = fresh()
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    s.flag(True); s.run(6.0)                    # 6 s pause
    s.flag(False); s.run(2.5)                   # 2 s clear → 조기 재개(해제)
    s.run(1.0)
    s.flag(True); s.run(0.2)                    # 3 s 뒤 재차단
    el = (s.clock.now() - s.n._pause_start_time).nanoseconds * 1e-9 if s.n._pause_start_time else -1
    check("R5-1 재진입 경과가 이전 6 s 를 이어받음", el > 5.5, f"{el:.1f}s")

    # ------------------------------------------------------------------
    print("[R6] 초기화 시점")
    s = fresh()
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    s.block_and_replan(); s.run(1.0); s.block_and_replan(clear_after=False)
    before = s.n._static_replan_retry
    s.flag(False); s.run(3.0)
    s.status("SUCCEEDED")
    check("R6-1 대기 진행 없이 SUCCEEDED 로 끝나도 초기화 (예전: 남음)", before >= 2 and s.n._static_replan_retry == 0,
          f"{before} → {s.n._static_replan_retry}")
    s.status("RECEIVED_GOAL"); s.status("DRIVING")
    s.block_and_replan(); s.run(1.0); s.block_and_replan(clear_after=False)
    s.flag(False); s.run(3.0)
    before = s.n._static_replan_retry
    s.status("READY")
    s.status("RECEIVED_GOAL")
    check("R6-2 READY → RECEIVED_GOAL(새 명령 출발) 에서 초기화", before >= 2 and s.n._static_replan_retry == 0,
          f"{before} → {s.n._static_replan_retry}")
    s.status("DRIVING")
    s.block_and_replan(); s.run(1.0); s.block_and_replan(clear_after=False)
    s.flag(False); s.run(3.0)
    before = s.n._static_replan_retry
    s.status("PAUSED"); s.status("DRIVING"); s.status("RECOVERY_RUNNING"); s.status("DRIVING")
    check("R6-3 명령 안의 상태 변화(PAUSED·RECOVERY)는 초기화하지 않음", s.n._static_replan_retry == before,
          f"{before} → {s.n._static_replan_retry}")

    print()
    print(f"== {'전부 통과' if FAIL == 0 else f'실패 {FAIL}건'}")
    rclpy.shutdown()
    return 1 if FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
