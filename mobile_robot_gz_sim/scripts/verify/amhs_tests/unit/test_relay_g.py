#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# [10-06 D26-G] 하네스(relay) 현장 맞춤 단위 시험 — sim·ROS·소켓·프로세스 없음.
#   NEW = verify/staged_1006/fleet_relay_server.py (G-0·G-1·G-2 수정본, 아직 적용 전)
#   OLD = verify/fleet_relay_server.py (784a4a37…, 지금 chain 이 돌리는 것 — import 만, 수정 없음)
#   PYTHONDONTWRITEBYTECODE=1 python3 test_relay_g.py        (pytest 로도 돈다)
#   (a) G-0 Robot.phase(): field 매핑이 현장 DrivingControl 흉내대로 나오는가 (상태 비트 조합별, 실제 Status.parse 로 60 B 해석)
#       legacy 매핑이 OLD.phase 와 모든 비트 조합에서 같은가
#   (b) 기존 시나리오 31개 × 로봇별 × 변형 4개를 OLD·NEW step engine 에 같은 가짜 입력으로 돌려 호출 순서·로그가 같은가
#   (c) 새 step: loop sec/until/on_timeout, wait_pose still_sec/on_timeout, wait_ready on_timeout, pin_wp
#   (d) 새 계획 op_swap2_*: run_plan 치환 + ab_queue POLICY/cfg 분리(bash 그대로) + run_ab 인자 분리 + NEW argparse 통과
#       + 시나리오 route 이름이 모두 정의돼 있는가 + waypoint·스폰·노선 직선이 지도(+keepout) 위 빈 칸인가
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import glob
import importlib.machinery
import importlib.util
import json
import math
import os
import re
import struct
import subprocess
import sys
import tempfile
import threading
import types

sys.dont_write_bytecode = True        # verify 아래에 __pycache__ 를 만들지 않는다 (live 폴더)
VERIFY = _SP.VERIFY + '/'
EXP = VERIFY + 'harness/multi/experiments/'
REPO = os.path.abspath(VERIFY + '../../..')                      # amr-gz-sim-example
sys.path.insert(0, VERIFY)          # staged 사본도 fake_fleet_server 를 여기서 찾는다
sys.path.insert(0, EXP)


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path, loader=importlib.machinery.SourceFileLoader(name, path))   # .bk 확장자도
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


# [10-07] G 적용 뒤: OLD = G 전 백업 (784a4a37), NEW = live relay (Q35 4 m 통일 포함)
OLD = load(_SP.SIM_RUNS + '/fleet_relay_server.py.bk261006b', 'relay_old')
NEW = load(VERIFY + 'fleet_relay_server.py', 'relay_new')
import fake_fleet_server as FFS     # noqa: E402  (OLD·NEW 가 같은 WAYPOINTS dict 를 쓴다)
from gen_lane_corner import map_check   # noqa: E402

PASS = []
FAIL = []


def check(cond, what):
    (PASS if cond else FAIL).append(what)
    if not cond:
        print('  FAIL', what)


# ------------------------------------------------------------------ (a) phase
class FakeSock:
    def __init__(self, *a):
        self.sent = []

    def setsockopt(self, *a):
        pass

    def bind(self, *a):
        pass

    def settimeout(self, *a):
        pass

    def sendto(self, pkt, addr):
        self.sent.append(pkt)


FAKE_SOCKET = types.SimpleNamespace(socket=FakeSock, AF_INET=0, SOCK_DGRAM=0, SOL_SOCKET=0, SO_RCVBUF=0,
                                    timeout=TimeoutError)


def mk_robot(mod, mid=1):
    real = mod.socket
    mod.socket = FAKE_SOCKET
    try:
        return mod.Robot({'mid': mid, 'base_port': 30000 + 10 * mid}, '127.0.0.1')
    finally:
        mod.socket = real


def status(seq=0, activation=0, driving=0, path_search=0, pause=0, reached=0, obstacle=0,
           recovery=0, abort=0, abnormal=0):
    b = bytearray(60)
    b[34] = activation | driving << 1 | path_search << 2 | pause << 3 | reached << 6 | obstacle << 7
    b[35] = abnormal | recovery << 2 | abort << 5
    struct.pack_into('<II', b, 36, 1, 2)
    b[50] = seq & 0xFF
    return FFS.Status.parse(bytes(b))


def test_phase_field():
    NEW.PHASE_MAP, NEW.ABORT_PHASE = 'field', NEW.PH_AUTORECOVERY
    NEW.OP_HOLD.clear(); NEW.FLOW_STATE.clear()
    r = mk_robot(NEW)
    check(r.phase(None) == 0, 'field: STATUS 없음 → 0')
    check(r.phase(status(driving=1, pause=1)) == 0, 'field: 부팅 뒤 명령 없음 → 0 (DC init 96)')
    seq = r.next_seq()
    r.send_move(seq, [(-9.6, 0.4, 0)])
    r._move_t -= 5.0                                    # 유예 지남
    old_seq = (seq - 1) & 0xFF
    check(r.phase(status(seq=old_seq)) == 3, 'field: READY (seq 미수신, 비트 0) → 3 (DC 957·2424)')
    check(r.phase(status(seq=old_seq, pause=1)) == 3, 'field: READY + pause 비트 → 3 (seq 불일치면 비트 안 봄)')
    check(r.phase(status(seq=old_seq, obstacle=1)) == 3, 'field: READY + obstacle → 3')
    check(r.phase(status(seq=old_seq, reached=1)) == 3, 'field: READY + 직전 reached → 3')
    check(r.phase(status(seq=seq, activation=1)) == 3, 'field: 수락 (activation) → 3')
    check(r.phase(status(seq=seq, activation=1, driving=1)) == 3, 'field: DRIVING → 3')
    check(r.phase(status(seq=seq, driving=1, recovery=1)) == 3, 'field: RECOVERY 비트 (obstacle 없음) → 3')
    check(r.phase(status(seq=seq, path_search=1)) == 3, 'field: path_search 만 → 3 (현장 1 미사용)')
    check(r.phase(status(seq=seq, driving=1, obstacle=1)) == 2, 'field: obstacle → 2 (DC 982)')
    check(r.phase(status(seq=seq, driving=1, obstacle=1, recovery=1)) == 2, 'field: obstacle+recovery → 2')
    check(r.phase(status(seq=seq, driving=1, pause=1)) == 15, 'field: ros_nav_pause → 15 (DC 989)')
    check(r.phase(status(seq=seq, driving=1, pause=1, obstacle=1)) == 2, 'field: obstacle 가 pause 보다 먼저 (DC 982 → 989)')
    check(r.phase(status(seq=seq)) == 3, 'field: 수락 뒤 비트 모두 0 → 3')
    check(r.phase(status(seq=seq, reached=1)) == 4, 'field: 도착 → 4 (DC 1203)')
    # [10-06 검토] 도착은 다음 move 까지 래치 — pause·obstacle 비트를 보지 않는다 (DC 1203, ExecuteThread 196-210)
    check(r.phase(status(seq=seq, pause=1)) == 4 and r.phase(status(seq=seq, obstacle=1)) == 4,
          'field: 도착 뒤 pause·obstacle 비트 → 4 유지')
    seq = r.next_seq()
    r.send_move(seq, [(-9.6, 0.4, 0)])
    r._move_t -= 5.0
    old_seq = (seq - 1) & 0xFF
    check(r.phase(status(seq=old_seq, reached=1)) == 3, 'field: 새 move → 도착 래치 해제, READY 3')
    # [10-06 검토] sim 은 READY 중에도 관제 pause 를 보내고 navigation_manager B2 FIX 가 seq 를 돌려준다.
    #   현장 Windows 는 seq 일치 전 pause 를 ROS 로 안 보내므로 수락 (activation/driving) 전에는 3.
    NEW.OP_HOLD[r.mid] = 0.0
    check(r.phase(status(seq=seq)) == 3, 'field: READY 중 관제 pause 로 seq 가 돌아와도 수락 전이면 3')
    check(r.phase(status(seq=seq, pause=1)) == 3, 'field: READY 중 관제 pause + pause 비트 → 3')
    check(r.phase(status(seq=old_seq)) == 3, 'field: 관제 pause 중이라도 seq 미수신이면 3')
    check(r.phase(status(seq=seq, driving=1)) == 15, 'field: 수락 뒤 관제 DrivingPause (OP_HOLD) → 15 (DC 972)')
    NEW.OP_HOLD.clear()
    # 흐름제어 대기
    NEW.FLOW_STATE[r.mid] = {'state': 'WAITING', 'paused': True}
    check(r.phase(status(seq=seq, driving=1, pause=1, obstacle=1)) == 17, 'field: 흐름제어 대기 → 17 (DC 1016)')
    NEW.FLOW_STATE[r.mid] = {'state': 'OCCUPY', 'paused': False}
    check(r.phase(status(seq=seq, driving=1)) == 3, 'field: 흐름제어 점유(통과) → 3')
    NEW.FLOW_STATE.clear()
    # abort: 유예 안 → 래치 없음
    r._move_t = NEW.time.time()
    check(r.phase(status(seq=seq, abort=1)) == 3 and not r._field_abort, 'field: move 직후 1 s 안 abort 비트는 직전 goal 것 → 무시')
    r._move_t -= 5.0
    check(r.phase(status(seq=seq, driving=1, pause=1, abort=1)) == 15 and not r._field_abort,
          'field: PAUSE(15) 중 abort → AutoRecovery 안 탐 (DC 941 은 MOVING·WAIT_OBS 만)')
    check(r.phase(status(seq=seq, abort=1)) == 10 and r._field_abort, 'field: MOVING 중 abort → 10 (AutoRecovery, DC 294)')
    check(r.phase(status(seq=seq)) == 10, 'field: abort 비트가 꺼져도 (reset) 다음 move 까지 10 유지')
    seq2 = r.next_seq()
    r.send_move(seq2, [(-9.6, 0.4, 0)])
    check(not r._field_abort and r.phase(status(seq=seq)) == 3, 'field: 새 move → 래치 해제, READY 3')
    r._move_t -= 5.0
    check(r.phase(status(seq=seq, abort=1)) == 10, 'field: READY 중 abort (READY timeout) → 10')
    seq3 = r.next_seq()
    r.send_move(seq3, [(-9.6, 0.4, 0)])
    r._move_t -= 5.0
    NEW.ABORT_PHASE = NEW.PH_ERROR
    check(r.phase(status(seq=seq3, driving=1, obstacle=1, abort=1)) == 14, 'field: --abort-phase 14 → 14 (WAIT_OBS 중 abort)')
    NEW.ABORT_PHASE = NEW.PH_AUTORECOVERY
    # 관제 STOP 뒤 → legacy
    seq4 = r.next_seq()
    r.send_move(seq4, [(-9.6, 0.4, 0)])
    r.ever_driven = True
    r.send_stop(seq4)
    st = status(seq=r._seq)
    check(r.phase(st) == r._phase_legacy(st) == 4, 'field: 관제 STOP 뒤 → legacy (ever_driven, 비트 0 → 4)')
    # 흐름제어 pause 를 보낸 뒤 (seq +1) 아직 수신 전 → 3, 수신 뒤 → 17
    seq5 = r.next_seq()
    r.send_move(seq5, [(-9.6, 0.4, 0)])
    NEW.FLOW_STATE[r.mid] = {'state': 'WAITING', 'paused': True}
    r.send_pause(seq5)
    check(r.phase(status(seq=seq5, driving=1)) == 3, 'field: 흐름제어 pause seq 수신 전 → 3 (DC 957)')
    check(r.phase(status(seq=r._seq, driving=1)) == 17, 'field: 흐름제어 pause seq 수신 뒤 → 17')
    NEW.FLOW_STATE.clear()


def test_phase_legacy_equals_old():
    NEW.PHASE_MAP = 'legacy'
    ro, rn = mk_robot(OLD), mk_robot(NEW)
    n = same = 0
    for ev in (False, True):
        ro.ever_driven = rn.ever_driven = ev
        for bits in range(1 << 9):
            kw = dict(zip(('activation', 'driving', 'path_search', 'pause', 'reached', 'obstacle', 'recovery', 'abort',
                           'abnormal'), ((bits >> i) & 1 for i in range(9))))
            st = status(**kw)
            n += 1
            same += ro.phase(st) == rn.phase(st)
    check(same == n, f'legacy: OLD.phase 와 {same}/{n} 조합 같음')
    check(ro.phase(None) == rn.phase(None) == 0, 'legacy: None → 0')
    NEW.PHASE_MAP = 'field'


# ------------------------------------------------------------------ (b)(c) step engine
class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def time(self):
        return self.t

    def sleep(self, d):
        self.t += max(float(d), 1e-6)

    def strftime(self, *a):
        return '00:00:00'


class FakeRobot:
    def __init__(self, mid, rec, pose_fn=None):
        self.mid, self.name, self.rec = mid, f'r{mid}', rec
        self._seq = 0
        self.pose_fn = pose_fn
        self.clock = None

    def next_seq(self):
        self._seq = (self._seq + 1) % 256
        return self._seq

    def send_reset(self):
        self.rec.append(('reset', self.mid, round(self.clock.t, 3)))

    def snap(self):
        p = self.pose_fn(self.clock.t) if self.pose_fn else None
        return None, p, []


def run_engine(mod, steps, me, others, results, marks, route_dt=7.0, flag_dir=None):
    """mod.scenario_runner 를 가짜 시계·가짜 drive_route 로 돌려 (기록, 로그) 를 돌려준다."""
    rec = []
    clock = FakeClock()
    saved = {k: getattr(mod, k) for k in ('time', 'log', 'drive_route', 'yaw_goal', '_box_request', '_route_side_actions',
                                           'FLAG_DIR')}
    k_call = [0]

    def drive_route(robot, seq, names, st_to, g_to, on_pass):
        r = results[k_call[0] % len(results)]
        k_call[0] += 1
        clock.t += route_dt
        rec.append(('route', robot.mid, seq, tuple(names), st_to, g_to, round(clock.t, 3), r))
        return r, 0

    mod.time = clock
    mod.log = lambda m: rec.append(('log', m))
    mod.drive_route = drive_route
    mod.yaw_goal = lambda robot, deg, ev, *a: rec.append(('yaw', deg)) or 'success'
    mod._box_request = lambda robot, op, name, *a, **kw: rec.append(('box', op, name)) or True
    mod._route_side_actions = lambda *a, **kw: None
    mod.FLAG_DIR = flag_dir
    robots = [me] + others
    for r in robots:
        r.rec, r.clock = rec, clock
    mod.ALL_ROBOTS[:] = robots
    mod.SCENARIO_MARKS.clear()
    mod.SCENARIO_MARKS.update(marks)
    wp_before = dict(FFS.WAYPOINTS)
    try:
        mod.scenario_runner(me, steps, threading.Event(), 160.0, 600.0)
    finally:
        for k, v in saved.items():
            setattr(mod, k, v)
        mod.ALL_ROBOTS[:] = []
        FFS.WAYPOINTS.clear()
        FFS.WAYPOINTS.update(wp_before)
    return rec


def all_marks(robots):
    out = set()

    def walk(steps):
        for s in steps:
            if s['step'] in ('mark', 'wait_ready'):
                out.add(s.get('name', ''))
            if s['step'] == 'pause_at_node' or (s['step'] == 'route' and s.get('pause_at_node', {}).get('mark')):
                out.add(s['pause_at_node']['mark'])
            if s['step'] == 'loop':
                walk(s['steps'])
    for v in robots.values():
        walk(v)
    return out


def test_old_scenarios_unchanged():
    files = sorted(glob.glob(EXP + 'scenarios/*.json'))
    files = [f for f in files if not os.path.basename(f).startswith('swap2_')]      # 새 파일은 OLD 가 못 돈다 (새 키)
    variants = [
        ('success', ['success'], True, 0.1),
        ('mixed', ['abort', 'success', 'start_timeout', 'op_stop', 'goal_timeout', 'stuck_at_goal'], True, 0.1),
        ('nomarks', ['abort', 'success'], False, 0.02),
        ('allfail', ['abort'], False, 0.02),
    ]
    n = same = 0
    for f in files:
        robots = json.load(open(f))['robots']
        for mid, steps in robots.items():
            for vname, results, with_marks, v in variants:
                marks = all_marks(robots) if with_marks else set()
                outs = []
                for mod in (OLD, NEW):
                    other = FakeRobot(1 if str(mid) != '1' else 2, None, lambda t, v=v: (-15.0 + v * (t - 1000.0), 0.4, 0.0, t))
                    me = FakeRobot(int(mid), None, lambda t: (-9.6, 0.4, math.pi, t))
                    outs.append(run_engine(mod, steps, me, [other], results, marks))
                n += 1
                if outs[0] == outs[1] and outs[0]:
                    same += 1
                else:
                    a, b = outs
                    i = next((k for k in range(min(len(a), len(b))) if a[k] != b[k]), min(len(a), len(b)))
                    print(f'  diff {os.path.basename(f)} r{mid} {vname} @{i}: OLD {a[i] if i < len(a) else None} / '
                          f'NEW {b[i] if i < len(b) else None}')
    check(same == n, f'기존 시나리오 {len(files)}개: OLD·NEW 호출 순서·로그 같음 {same}/{n} (로봇×변형)')
    return len(files), n


def logs(rec, pat):
    return [x[1] for x in rec if x[0] == 'log' and re.search(pat, x[1])]


def test_new_steps():
    route = {'step': 'route', 'names': ['GA'], 'expect': 'any', 'goal_timeout': 300}
    FFS.WAYPOINTS['GA'] = (-9.6, 0.4, 0.0)
    me = FakeRobot(2, None, lambda t: (-9.6, 0.4, math.pi, t))
    # loop until success: abort, abort, start_timeout, success → 4 회, reset 3 회
    rec = run_engine(NEW, [{'step': 'loop', 'sec': 480, 'until': 'success', 'steps': [route, {'step': 'sleep', 'sec': 2}]},
                           {'step': 'mark', 'name': 'after'}], me, [],
                     ['abort', 'abort', 'start_timeout', 'success', 'abort'], set())
    rr = [x for x in rec if x[0] == 'route']
    check(len(rr) == 4 and [x[7] for x in rr] == ['abort', 'abort', 'start_timeout', 'success'],
          'loop until success: 실패 3회 뒤 success 에서 멈춤 (4회)')
    check(all(x[3] == ('GA',) for x in rr) and len({x[2] for x in rr}) == 4, 'loop: 매번 같은 goal, 새 seq')
    check(len([x for x in rec if x[0] == 'reset']) == 3, 'loop: 실패마다 reset (3회), success 뒤 reset 없음')
    gaps = [round(rr[i + 1][6] - rr[i][6], 3) for i in range(3)]
    check(gaps == [11.0, 11.0, 11.0], f'loop: 재전송 간격 = route 7 + reset 2 + sleep 2 s ({gaps})')
    check(bool(logs(rec, r'step 0 loop end result=until_success iter=4')), 'loop: 결과 until_success iter=4')
    check(bool(logs(rec, r'step 1 mark end')), 'loop: 뒤 step 계속')
    # loop sec 만료 (모두 abort): 100 s, 회차당 7+2+2=11 s → t=0,11,..,99 → 10 회
    rec = run_engine(NEW, [{'step': 'loop', 'sec': 100, 'until': 'success', 'steps': [route, {'step': 'sleep', 'sec': 2}]}],
                     me, [], ['abort'], set())
    nr = len([x for x in rec if x[0] == 'route'])
    check(nr == 10 and bool(logs(rec, r'result=sec_elapsed iter=10')), f'loop sec 100: 10회 뒤 sec_elapsed ({nr})')
    # count 없음 + sec 없음 + until → success 까지 무한 (여기서는 25 번째에 success)
    res = ['abort'] * 24 + ['success']
    rec = run_engine(NEW, [{'step': 'loop', 'until': 'success', 'steps': [route]}], me, [], res, set())
    check(len([x for x in rec if x[0] == 'route']) == 25, 'loop count 없음: 횟수 제한 없이 success 까지 (25회)')
    # count + until: count 가 먼저 끝나면 count
    rec = run_engine(NEW, [{'step': 'loop', 'count': 3, 'until': 'success', 'steps': [route]}], me, [], ['abort'], set())
    check(len([x for x in rec if x[0] == 'route']) == 3 and bool(logs(rec, 'result=count iter=3')), 'loop count+until: 3회 뒤 count')
    # on_timeout invalid
    with tempfile.TemporaryDirectory() as td:
        rec = run_engine(NEW, [{'step': 'loop', 'sec': 30, 'until': 'success', 'on_timeout': 'invalid', 'steps': [route]},
                               {'step': 'mark', 'name': 'x'}], me, [], ['abort'], set(), flag_dir=td)
        check(bool(logs(rec, 'scenario_invalid')) and not logs(rec, 'step 1 mark'), 'loop on_timeout invalid: 뒤 step 안 감')
        check(os.path.exists(os.path.join(td, 'scenario_invalid_2')), 'invalid: 판 폴더에 scenario_invalid_<mid> 파일')
        check(bool(logs(rec, 'scenario_done')), 'invalid 뒤에도 scenario_done 로그')
    # wait_pose still: r1 이 0.1 m/s 로 1.5 m 간 뒤 (t=15 s) 멈춤 → 8 s 뒤 ok_still
    def p_move_stop(t):
        dt = min(t - 1000.0, 15.0)
        return (-15.0 + 0.1 * dt, 0.4, 0.0, t)
    r1 = FakeRobot(1, None, p_move_stop)
    wp = {'step': 'wait_pose', 'robot': '1', 'x': -12.0, 'y': 0.4, 'r': 0.3, 'still_sec': 8, 'still_after_m': 1.0,
          'timeout': 240, 'on_timeout': 'invalid'}
    rec = run_engine(NEW, [wp, {'step': 'pin_wp', 'name': 'SW1', 'robot': '1', 'yaw': 180},
                           {'step': 'route', 'names': ['SW1'], 'expect': 'any'}], me, [r1], ['success'], set())
    ok = logs(rec, r'wait_pose end result=ok_still \(-13\.50,0\.40\)')
    check(bool(ok), 'wait_pose still: 1.5 m 움직인 뒤 8 s 정지 → ok_still (-13.50,0.40)')
    t_ok = [x for x in rec if x[0] == 'route'][0][6] - 7.0
    check(abs(t_ok - (1000.0 + 15.0 + 8.0)) < 0.6, f'wait_pose still: 정지 8 s 뒤 통과 (t={t_ok - 1000:.1f})')
    check(bool(logs(rec, r'pin_wp end result=ok SW1=\(-13\.50,0\.40,180\) gap=3\.90m')), 'pin_wp: r1 자리 + yaw 180 + 간격 3.90 m')
    check([x for x in rec if x[0] == 'route'][0][3] == ('SW1',), 'pin_wp 다음 route 가 SW1 로')
    # wait_pose: 처음부터 서 있는 로봇은 still_after_m 전에는 통과 안 함 → timeout → invalid
    r1s = FakeRobot(1, None, lambda t: (-15.0, 0.4, 0.0, t))
    rec = run_engine(NEW, [dict(wp, timeout=60), {'step': 'mark', 'name': 'x'}], me, [r1s], ['success'], set())
    check(bool(logs(rec, 'scenario_invalid reason=wait_pose 0 timeout')) and not logs(rec, 'step 1 mark'),
          'wait_pose: 출발 전 정지는 still 로 안 침 → timeout → invalid')
    # wait_pose: 위치 도달이 먼저면 예전 결과 문자열 'ok (x,y)'
    r1f = FakeRobot(1, None, lambda t: (-15.0 + 0.2 * (t - 1000.0), 0.4, 0.0, t))
    rec = run_engine(NEW, [wp], me, [r1f], ['success'], set())
    check(bool(logs(rec, r'wait_pose end result=ok \(-1[12]\.\d\d,0\.40\)$')), 'wait_pose: 반경 도달 → ok (x,y) (예전과 같은 문자열)')
    # wait_pose still_sec 없음 + on_timeout 없음 → 예전처럼 timeout 뒤 다음 step
    rec = run_engine(NEW, [{'step': 'wait_pose', 'robot': '1', 'x': -12.0, 'y': 0.4, 'r': 0.3, 'timeout': 30},
                           {'step': 'mark', 'name': 'x'}], me, [r1s], ['success'], set())
    check(bool(logs(rec, 'wait_pose end result=timeout')) and bool(logs(rec, 'step 1 mark end')),
          'wait_pose (새 키 없음): timeout 뒤 다음 step (예전 그대로)')
    # wait_ready on_timeout invalid
    rec = run_engine(NEW, [{'step': 'wait_ready', 'name': 'nope', 'timeout': 10, 'on_timeout': 'invalid'},
                           {'step': 'mark', 'name': 'x'}], me, [], ['success'], set())
    check(bool(logs(rec, 'scenario_invalid reason=wait_ready')) and not logs(rec, 'step 1 mark'), 'wait_ready on_timeout invalid')
    # pin_wp 자세 없음 → invalid
    r1n = FakeRobot(1, None, None)
    rec = run_engine(NEW, [{'step': 'pin_wp', 'name': 'SW1', 'robot': '1'}], me, [r1n], ['success'], set())
    check(bool(logs(rec, 'scenario_invalid reason=pin_wp')), 'pin_wp: 상대 자세 없음 → invalid')
    # pin_wp 로 등록한 이름은 실제 refine_waypoints 가 찾는다
    FFS.WAYPOINTS['SWX'] = (-13.5, 0.4, 180.0)
    check(NEW.refine_waypoints(['SWX']) == [(-13.5, 0.4, 180.0, 'SWX')], 'pin_wp 이름 → refine_waypoints 동작')
    FFS.WAYPOINTS.pop('SWX', None)
    FFS.WAYPOINTS.pop('GA', None)


# ------------------------------------------------------------------ (d) 계획 파일
def bash_policy(pol):
    """ab_queue.sh 의 POLICY 칸 처리 그대로 (bash 로)."""
    sh = ('POL=$1; DIL=""; case "$POL" in *%*) DIL=${POL##*%}; POL=${POL%\\%*};; esac; '
          'CFG=""; case "$POL" in *@*) CFG=${POL#*@}; POL=${POL%@*};; esac; '
          'LAY=""; case "$POL" in *l) LAY=v2; POL=${POL%l};; esac; printf "%s|%s|%s|%s" "$POL" "$CFG" "$LAY" "$DIL"')
    return subprocess.run(['bash', '-c', sh, '_', pol], capture_output=True, text=True, check=True).stdout.split('|')


def scen_names(steps, pinned):
    out = []
    for s in steps:
        if s['step'] == 'pin_wp':
            pinned.add(s['name'])
        if s['step'] == 'route':
            out.append((tuple(s['names']), frozenset(pinned)))
        if s['step'] == 'loop':
            out += scen_names(s['steps'], pinned)
    return out


def line_free(x0, x1, y, yaml_path, r=0.35):
    pts = {}
    n = int(abs(x1 - x0) / 0.05) + 1
    for i in range(n + 1):
        x = x0 + (x1 - x0) * i / n
        pts[f'{x:.2f}'] = (x, y)
    return map_check(pts, yaml_path, r)


def test_plans():
    ref = open(EXP + 'plans/op_swap_c1_ready_d18.txt').read().splitlines()[-1].split()
    plans = sorted(glob.glob(EXP + 'plans/op_swap2_*.txt'))
    check(len(plans) == 11, f'계획 11개 ({len(plans)})')
    ok_parse = 0
    for p in plans:
        name = os.path.basename(p)[:-4]
        raw = open(p, encoding='utf-8').read()
        check('@@@' not in raw, f'{name}: "@@@" 없음')
        body = [ln for ln in raw.splitlines() if ln and not ln.startswith('#')]
        check(len(body) == 1, f'{name}: 실행 줄 1개')
        envs = re.findall(r'^#env\s+(\S+)', raw, re.M)
        check(envs == ['SIM_BT_THROUGH_POSES=moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml'],
              f'{name}: #env BT 같음')
        rawline = body[0]
        if 'v2off' in name:
            check(' v1@@REPO@/mobile_robot_gz_sim/scripts/verify/amhs_tests/fleet_decision_v2off_1006.yaml ' in rawline,
                  f'{name}: POLICY 칸 텍스트 = v1@@REPO@/...v2off_1006.yaml')
        # run_plan.sh 치환
        runs = '/tmp/RUNS_X'
        line = rawline.replace('@RUNS@', runs).replace('@REPO@', REPO)
        t = line.split()
        D, MINS, POL, MAPV, COR, LIM = t[:6]
        rest = t[6:]
        if rest and rest[0] == '--':
            rest = rest[1:]
        pol, cfg, lay, dil = bash_policy(POL)
        check(pol == 'v1' and lay == '' and dil == '', f'{name}: POLICY → v1 ({pol})')
        if 'v2off' in name:
            check(cfg == REPO + '/mobile_robot_gz_sim/scripts/verify/amhs_tests/fleet_decision_v2off_1006.yaml'
                  and os.path.isfile(cfg), f'{name}: FLEET_CFG 파일 있음')
        else:
            check(cfg == '', f'{name}: FLEET_CFG 없음')
        check(D == f'{runs}/swap2_{name[len("op_swap2_"):]}' and MINS == '8', f'{name}: 폴더·분')
        mapv, mask = MAPV.split('+')
        check(os.path.isfile(mapv) and os.path.isfile(mask) and COR == 'world:grid34' and LIM == '-', f'{name}: MAP/mask/world')
        # 형식이 1판과 같은가 (토큰 자리)
        check(t[3:6] == [x.replace('@REPO@', REPO) for x in ref[3:6]] and t.count('--') == ref.count('--') == 2,
              f'{name}: 1판 계획과 같은 형식')
        # run_ab.sh: 로봇 인자 / 릴레이 인자
        k = rest.index('--')
        robot_args, relay = rest[:k], rest[k + 1:]
        robots = [tuple(map(float, robot_args[i + 1].split(':'))) for i in range(0, len(robot_args), 2)]
        check(all(robot_args[i] == '--robot' for i in range(0, len(robot_args), 2)) and len(robots) == 2, f'{name}: --robot 2개')
        # NEW argparse 통과 (robots.json 이 없어서 parse 다음 줄에서 FileNotFoundError 가 나야 정상)
        saved_argv, saved = sys.argv, (NEW.PHASE_MAP, NEW.ABORT_PHASE, NEW.STUCK_AT_GOAL_SEC, NEW.IDLE_ABORT_SEC)
        sys.argv = ['fleet_relay_server.py', '--robots', '/nonexistent_d26g/robots.json'] + relay
        try:
            NEW.main()
            parsed = 'no_error'
        except FileNotFoundError:
            parsed = 'ok'
        except SystemExit as e:
            parsed = f'argparse_exit {e.code}'
        finally:
            sys.argv = saved_argv
            NEW.PHASE_MAP, NEW.ABORT_PHASE, NEW.STUCK_AT_GOAL_SEC, NEW.IDLE_ABORT_SEC = saved
        check(parsed == 'ok', f'{name}: NEW relay argparse 통과 ({parsed})')
        ok_parse += parsed == 'ok'
        # 옛 relay 로는 안 뜨는가 (--phase-map 미지원 → 적용 전 실수로 돌리면 바로 드러난다)
        sys.argv = ['fleet_relay_server.py', '--robots', '/nonexistent_d26g/robots.json'] + relay
        _stderr = sys.stderr
        try:
            sys.stderr = open(os.devnull, 'w')
            OLD.main()
            old_parsed = 'no_error'
        except FileNotFoundError:
            old_parsed = 'ok'
        except SystemExit as e:
            old_parsed = f'argparse_exit {e.code}'
        finally:
            sys.stderr.close()
            sys.stderr = _stderr
            sys.argv = saved_argv
        check(old_parsed == 'argparse_exit 2', f'{name}: 옛 relay 는 인자 오류로 거부 ({old_parsed})')
        # 릴레이 인자: waypoint, 시나리오
        wps = {}
        for i, a in enumerate(relay):
            if a == '--wp':
                n_, x, y, yaw = relay[i + 1].split(':')
                wps[n_] = (float(x), float(y), float(yaw))
        sc_path = relay[relay.index('--scenario') + 1]
        check(os.path.basename(sc_path) == f'swap2_{name[len("op_swap2_"):]}.json' and os.path.isfile(sc_path),
              f'{name}: 시나리오 파일 있음')
        check(relay[relay.index('--map-yaml') + 1] == mapv and '--phase-map' in relay
              and relay[relay.index('--phase-map') + 1] == 'field', f'{name}: --map-yaml·--phase-map field')
        sc = json.load(open(sc_path))['robots']
        check(sorted(sc) == ['1', '2'], f'{name}: 시나리오 로봇 1·2')
        undefined = []
        for mid, steps in sc.items():
            for names, pinned in scen_names(steps, set()):
                undefined += [n_ for n_ in names if n_ not in wps and n_ not in pinned]
        check(not undefined, f'{name}: route 이름이 모두 --wp 또는 앞선 pin_wp 로 정의 ({undefined})')
        # 지도 점검: waypoint·스폰 + 같은 차선 직선 (지도 + keepout)
        pts = {f'wp:{k_}': v[:2] for k_, v in wps.items()}
        pts.update({f'spawn:r{int(r[0])}': (r[1], r[2]) for r in robots})
        xs = [v[0] for v in pts.values()]
        bad = []
        for yml in (mapv, mask):
            bad += map_check(pts, yml)
            bad += line_free(min(xs), max(xs), 0.4, yml)
        check(not bad, f'{name}: waypoint {len(wps)}·스폰 2·차선 직선 {min(xs):.2f}~{max(xs):.2f} 빈 칸 ({bad[:3]})')
    # map_check 가 실제로 막힌 칸을 잡는지 (지도 밖·벽 한 점)
    mapy = REPO + '/mobile_robot_gz_sim/maps/net_grid34.yaml'
    check(map_check({'out': (-100.0, -100.0)}, mapy) != [], 'map_check: 지도 밖은 막힘으로 잡음')
    wall = None
    for yy in [i * 0.05 for i in range(0, 80)]:
        if map_check({'w': (-10.5, 0.4 + yy)}, mapy, r=0.0):
            wall = 0.4 + yy
            break
    check(wall is not None, f'map_check: 차선 위쪽 벽 검출 (y≈{wall})')
    return len(plans), ok_parse


if __name__ == '__main__':
    test_phase_field()
    test_phase_legacy_equals_old()
    nf, nrun = test_old_scenarios_unchanged()
    test_new_steps()
    npl, nparse = test_plans()
    print(f'기존 시나리오 {nf}개 / 비교 {nrun}건, 새 계획 {npl}개 (argparse 통과 {nparse})')
    print(f'PASS {len(PASS)}  FAIL {len(FAIL)}')
    sys.exit(1 if FAIL else 0)
