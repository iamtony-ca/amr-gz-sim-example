#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# [12-03 O11·N19] relay --field-start (현장 관제 PC 프로그램 출발 장치) 단위 시험 — sim·ROS·소켓·프로세스 없음.
#   PYTHONDONTWRITEBYTECODE=1 python3 test_relay_field_start.py
#   (1) off 는 예전과 같다: 보낸 명령 1 개 = 원래 노선 (시작 노드 포함), 회전 없음
#   (2) skip: 시작 노드 0.04 m → 뺌, 출발 뒤 on_pass(뺀 노드)·통과 수 +1 / 0.12 m (Inposition 안, 0.10 초과) → 그대로 /
#       0.30 m (Inposition 밖) → 그대로 / 노드 하나뿐이면 안 뺌 / 출발 전 실패면 통과로 안 셈
#   (3) rotate: 첫 목표 방향 차 30° → 회전 없음, 90° → goalCnt 1 (x·y 그대로, yaw = 목표 방향) 뒤 노선은 새 seq,
#       회전 abort → ('abort', 0) 노선 안 보냄, -45° 경계 = 회전 (현장 fabs < 45 만 건너뜀)
#   (4) both: 뺀 뒤 남은 첫 노드 방향으로 회전 판단 (현장 GlobalPlanInformation[0] 순서)
#   (5) DRIVE_CTX 'seq0' = 호출자 seq, 'seq' = 실제 노선 seq, 'skip_n'
#   (6) argparse 기본 off (소스)
import math
import os
import sys
import threading
import time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_relay_g as T          # noqa: E402  (load·VERIFY 재사용)

M = T.load(T.VERIFY + 'fleet_relay_server.py', 'relay_fstart')
LOG = []
M.log = lambda m: LOG.append(m)
RES = []


def check(c, what):
    RES.append(bool(c))
    print(('PASS ' if c else 'FAIL ') + what)


class St:
    def __init__(self, seq, driving=False, reached=False, abort=False, next_node=0):
        self.seq, self.driving, self.reached, self.abort, self.next_node = seq, driving, reached, abort, next_node
        self.activation = self.path_search = self.pause = self.obstacle = self.recovery = False
        self.dist, self.cur_node = 0.0, 0


class Bot:
    """send_move 를 기록하고, 마지막 명령에 대해 정해진 각본으로 status 를 돌려준다.
    script(kind) : 'rot' 명령 (점 하나) / 'route' 명령 → 'ok' | 'abort' | 'nostart'."""
    def __init__(self, pose, rot='ok', route='ok'):
        self.mid, self.name = 9, 'r9'
        self.pose = pose
        self.sent = []
        self._seq = 0
        self.cmd_seq = None
        self._owned = set()
        self.rot, self.route = rot, route
        self.t_sent = None
        self._wd_kind = None
        self.result = {'ok': 0, 'fail': 0, 'segments': 0}

    def next_seq(self):
        self._seq = (self._seq + 1) % 256
        return self._seq

    def cur_seq(self):
        return self.cmd_seq if self.cmd_seq is not None else 0

    def owns(self, st_seq, move_seq):
        return st_seq == (move_seq & 0xFF)

    def send_move(self, seq, pts):
        self.cmd_seq = seq & 0xFF
        self.sent.append((seq, list(pts)))
        self.t_sent = time.time()

    def send_stop(self, seq, op=True):
        pass

    @property
    def status(self):
        return self.snap()[0]

    def snap(self):
        if not self.sent:
            return None, self.pose, []
        seq, pts = self.sent[-1]
        kind = 'rot' if len(pts) == 1 and self.rot is not None and self.cmd_seq is not None and \
            abs(pts[0][0] - self.pose[0]) < 1e-9 and abs(pts[0][1] - self.pose[1]) < 1e-9 else 'route'
        mode = self.rot if kind == 'rot' else self.route
        dt = time.time() - self.t_sent
        if mode == 'ok':
            if kind == 'rot':
                return St(seq, reached=dt > 0.15), (self.pose[0], self.pose[1], math.radians(pts[0][2])), []
            if dt < 0.15:
                return St(seq), self.pose, []
            return St(seq, driving=True, reached=dt > 0.35, next_node=2 + len(pts) - 1), self.pose, []
        if mode == 'abort':
            return St(seq, abort=dt > 1.2), self.pose, []
        return St(None), self.pose, []        # nostart


WP = {'S': (0.0, 0.0, 0.0), 'A': (2.0, 0.0, 0.0), 'B': (2.0, 2.0, 90.0), 'N': (0.0, 2.0, 90.0)}
M.WAYPOINTS.clear()
M.WAYPOINTS.update(WP)
M.STUCK_AT_GOAL_SEC = 0.0
M.IDLE_ABORT_SEC = 0.0


def run(mode, pose, names, rot='ok', route='ok', st_to=1.5):
    M.FIELD_START = mode
    b = Bot(pose, rot=rot, route=route)
    passed = []
    ctx_seen = {}

    def watch():
        t0 = time.time()
        while time.time() - t0 < 3.0:
            c = M.DRIVE_CTX.get(b.mid)
            if c:
                ctx_seen.update(c)
                return
            time.sleep(0.01)
    w = threading.Thread(target=watch, daemon=True)
    w.start()
    seq = b.next_seq()
    r = M.drive_route(b, seq, list(names), st_to, 5.0, passed.append)
    w.join(0.1)
    return b, r, passed, seq, ctx_seen


# (1) off
b, r, p, s0, _ = run('off', (0.04, 0.0, 0.0), ['S', 'A', 'B'])
check(len(b.sent) == 1 and b.sent[0][0] == s0 and b.sent[0][1][0][:2] == (0.0, 0.0), '(1) off: 명령 1 개, 호출자 seq, 첫 점 = 시작 노드 S')
check(r[0] == 'success', f'(1) off: success ({r})')

# (2) skip
b, r, p, s0, ctx = run('skip', (0.04, 0.0, 0.0), ['S', 'A', 'B'])
check(len(b.sent) == 1 and b.sent[0][1][0][:2] == (2.0, 0.0), '(2a) skip 0.04 m: 첫 점 = A (S 뺌)')
check(r[0] == 'success' and p[:1] == ['S'] and r[1] == 2, f'(2a) 출발 때 on_pass(S) 먼저, 통과 수 2 ({r}, {p})')
check(ctx.get('skip_n') == 1 and ctx.get('seq0') == s0 and ctx.get('seq') == s0, f'(5) skip 만: seq 그대로, skip_n 1 ({ctx})')
b, r, p, _, _ = run('skip', (0.12, 0.0, 0.0), ['S', 'A', 'B'])
check(b.sent[0][1][0][:2] == (0.0, 0.0), '(2b) skip 0.12 m (Inposition 안, 0.10 초과): S 그대로')
b, r, p, _, _ = run('skip', (0.0, 0.30, 0.0), ['S', 'A', 'B'])
check(b.sent[0][1][0][:2] == (0.0, 0.0), '(2c) skip 0.30 m (Inposition 밖): S 그대로')
b, r, p, _, _ = run('skip', (0.0, 0.0, 0.0), ['S'])
check(len(b.sent[0][1]) == 1 and b.sent[0][1][0][:2] == (0.0, 0.0), '(2d) 노드 하나뿐: 안 뺌')
b, r, p, _, _ = run('skip', (0.04, 0.0, 0.0), ['S', 'A', 'B'], route='nostart', st_to=0.5)
check(r == ('start_timeout', 0) and p == [], f'(2e) 출발 전 실패: 통과로 안 셈 ({r}, {p})')

# (3) rotate
b, r, p, s0, _ = run('rotate', (0.0, 0.0, math.radians(30)), ['S', 'A', 'B'])
check(len(b.sent) == 1, '(3a) 차 30°: 회전 없음 (명령 1 개)')
# S 에서 0.3 m 떨어져 서서 북쪽 (90°) 을 볼 때 첫 목표 = S (뒤쪽 아래, 방향 -90°) → 차 180°
b, r, p, s0, ctx = run('rotate', (0.0, 0.3, math.radians(90)), ['S', 'A', 'B'])
ok = len(b.sent) == 2 and len(b.sent[0][1]) == 1 and b.sent[0][1][0][:2] == (0.0, 0.3) \
    and abs(b.sent[0][1][0][2] - (-90.0)) < 1e-6
check(ok, f'(3b) 차 180°: 먼저 점 하나 (x·y 그대로, yaw -90) ({b.sent[0] if b.sent else None})')
check(len(b.sent) == 2 and b.sent[1][0] != s0 and b.sent[0][0] != s0 and b.sent[1][0] > b.sent[0][0],
      f'(3b) 회전·노선 모두 호출자 seq 뒤 새 seq ({[x[0] for x in b.sent]}, 호출자 {s0})')
check(r[0] == 'success' and ctx.get('seq0') == s0 and ctx.get('seq') == b.sent[1][0],
      f'(5) 회전 뒤 DRIVE_CTX seq0 = 호출자, seq = 노선 ({ctx})')
b, r, p, s0, _ = run('rotate', (0.0, 0.3, math.radians(90)), ['S', 'A', 'B'], rot='abort')
check(r == ('rot_abort', 0) and len(b.sent) == 1, f'(3c) 회전 abort: rot_abort (현장 ERR_GLOBAL_PLAN_FAIL, reroute 아님), 노선 안 보냄 ({r}, 명령 {len(b.sent)})')
check('rot_abort' not in M.FIELD_RESEND_RESULTS, '(3c) rot_abort 는 시나리오 field 재전송 대상 아님')
# (3g) 관제 pause (OP_HOLD) 중에는 회전 시한이 멈춘다: 도착 보고 없는 회전 + OP_HOLD 1.2 s, 시한 = 0.3 + ROT_SEC
_rs = M.FIELD_START_ROT_SEC
M.FIELD_START_ROT_SEC = 0.0
M.OP_HOLD[9] = time.time()
threading.Timer(1.2, lambda: M.OP_HOLD.pop(9, None)).start()
t_ = time.time()
b, r, p, s0, _ = run('rotate', (0.0, 0.3, math.radians(90)), ['S', 'A', 'B'], rot='nostart', st_to=0.3)
el = time.time() - t_
M.FIELD_START_ROT_SEC = _rs
check(r == ('start_timeout', 0) and el > 1.2, f'(3g) OP_HOLD 동안 회전 시한 멈춤 ({r}, {el:.2f} s > 1.2)')
b, r, p, s0, _ = run('rotate', (0.0, 0.0, math.radians(45)), ['S', 'A', 'B'])
# 첫 목표 = S (자기 자리, 1 mm 안) → 회전 건너뜀
check(len(b.sent) == 1, '(3d) 첫 목표가 1 mm 안: 회전 건너뜀')
b, r, p, s0, _ = run('rotate', (-0.5, 0.0, math.radians(45)), ['S', 'A', 'B'])
check(len(b.sent) == 2, '(3e) 차 정확히 45°: 회전함 (현장 fabs < 45 만 건너뜀)')
b, r, p, s0, _ = run('rotate', (-0.5, 0.0, math.radians(44)), ['S', 'A', 'B'])
check(len(b.sent) == 1, '(3f) 차 44°: 회전 없음')

# (4) both: S 0.04 m 위, 북쪽을 봄 → S 를 빼고 A (동쪽, 0°) 기준 차 90° → 회전 yaw 0
b, r, p, s0, ctx = run('both', (0.04, 0.0, math.radians(90)), ['S', 'A', 'B'])
ok = len(b.sent) == 2 and len(b.sent[0][1]) == 1 and abs(b.sent[0][1][0][2] - math.degrees(math.atan2(0.0, 2.0 - 0.04))) < 1e-6 \
    and b.sent[1][1][0][:2] == (2.0, 0.0)
check(ok, f'(4) both: 뺀 뒤 A 방향으로 회전, 노선 첫 점 A ({[x[1][0] for x in b.sent]})')
check(r[0] == 'success' and 'S' in p and ctx.get('skip_n') == 1, f'(4) both: on_pass(S), skip_n 1 ({r}, {p})')

# (7) [12-03 리뷰] skip 뒤 첫 노드가 모서리면 현장 RefineWayPoint 처럼 제자리 회전 점을 넣는다 (S>A>B, A 에서 90°)
b, r, p, s0, _ = run('skip', (0.04, 0.0, 0.0), ['S', 'A', 'B'])
check(b.sent[0][1] == [(2.0, 0.0, 0.0), (2.0, 0.0, 90.0), (2.0, 2.0, 90.0)], f'(7) skip: A 모서리 점 (2,0,90) 유지 ({b.sent[0][1]})')
check(r == ('success', 2), f'(7) 끼운 점은 통과 수에 안 셈 ({r})')

# (6) argparse 기본
src = open(T.VERIFY + 'fleet_relay_server.py').read()
check("default='off'" in src.split("'--field-start'")[1][:200], '(6) --field-start 기본 off (소스)')
check(M.FIELD_START_SKIP_M == 0.10 and M.FIELD_START_INPOS_M == 0.25 and M.FIELD_START_ROT_DEG == 45.0, '(6) 상수 = 현장 값')

print(f'\n{sum(RES)}/{len(RES)} PASS')
sys.exit(0 if all(RES) else 1)
