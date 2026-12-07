#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 L1-H1] relay 관제 운영 흉내 자체 확인 — ROS·gz 없이 가짜 winros_bridge 로 돌린다.

가짜 브리지(fake_bridge_ops.py)는 root netns, relay 는 실제 하네스처럼 netns fleet 에서 돈다.
  C0 옵션 없음 → 수정 전 relay 와 명령열이 같다
  C1 dwell·도킹 플래그·yaw 목표
  C2 긴 관제 pause 동안 relay 시한 동결 (goal_timeout 보다 긴 주행+pause 가 성공)
  C3 시나리오 모드: 주행 중 pause, yaw, dwell, 관제 STOP(op_stop), 두 대 순서 맞추기(mark)
  C4 흐름제어 resume 억제 / pause 끝에 흐름제어가 잡고 있으면 resume 을 넘긴다 (모듈 직접 호출)
  C5 기동 신호 파일 → 즉시 관제 pause / STOP
  C12 [10-01] 주행 중 주기 명령: r1 Stop 직후 Move(같은 쓰레드), r2 Move 중 Move → 다음 action 으로 이어져 완주 / abort 뒤 Stop
  C11 [10-01 D14 재현] 기동 신호 DELAY 뒤 Move 중 Move(Stop·reset 없음) / Stop → Move, cooldown
사용: python3 test_relay_ops.py [--out <폴더>]   (sudo 가 비밀번호 없이 되어야 한다)
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
VERIFY = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
RELAY = os.path.join(VERIFY, 'fleet_relay_server.py')
RELAY_OLD = os.environ.get('RELAY_OLD', _SP.SIM_RUNS + '/fleet_relay_server.py.before_ops')
FAKE = os.path.join(HERE, 'fake_bridge_ops.py')

FAIL = []


def check(name, cond, detail=''):
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}", flush=True)
    if not cond:
        FAIL.append(name)


WPS = ['--wp', 'A:6.0:0.0:0', '--wp', 'B:6.0:6.0:90', '--wp', 'C:0.0:6.0:180', '--wp', 'D:0.0:0.0:-90',
       '--wp', 'L:14.0:0.0:0', '--wp', 'E:0.0:-5.0:0', '--wp', 'F:5.0:-5.0:0']


def make_dir(root, name):
    d = os.path.join(root, name)
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d)
    cfg = {'robot_ip': '10.249.0.15', 'server_ip': '10.249.0.14', 'robots': [
        {'mid': 1, 'name': 'r1', 'base_port': 6101, 'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        {'mid': 2, 'name': 'r2', 'base_port': 6111, 'x': 0.0, 'y': -5.0, 'yaw': 0.0}]}
    json.dump(cfg, open(os.path.join(d, 'robots.json'), 'w'), indent=1)
    return d


def run_case(d, relay_args, dur, relay=RELAY, during=None, fake_args=()):
    """가짜 브리지 + relay 를 dur 초 돌린다. during(d) 는 옆에서 도는 함수(파일 쓰기 등)."""
    fb = subprocess.Popen([sys.executable, FAKE, '--robots', f'{d}/robots.json', '--log', f'{d}/bridge.jsonl',
                           '--duration', str(dur + 5)] + list(fake_args),
                          stdout=open(f'{d}/bridge.out', 'w'), stderr=subprocess.STDOUT)
    time.sleep(1.0)
    # 수정 전 사본은 verify 폴더 밖에 있다 → fake_fleet_server 를 찾도록 PYTHONPATH 를 준다
    cmd = ['sudo', '-E', 'ip', 'netns', 'exec', 'fleet', 'env', f'PYTHONPATH={VERIFY}', 'timeout', '-s', 'INT', str(dur),
           sys.executable, relay, '--robots', f'{d}/robots.json', '--neighbor-hz', '1', '--wait-status', '20'] + relay_args
    with open(f'{d}/relay.log', 'w') as lf:
        rp = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT)
        th = None
        if during is not None:
            th = threading.Thread(target=during, args=(d,), daemon=True)
            th.start()
        rp.wait()
    fb.wait()
    return load(d)


def load(d):
    br = [json.loads(line) for line in open(f'{d}/bridge.jsonl') if line.strip()]
    rl = open(f'{d}/relay.log').read()
    return br, rl


def cmds(br, mid):
    return [r for r in br if r['mid'] == mid and r['kind'] != 'pose']


def poses(br, mid, t0, t1):
    return [r for r in br if r['mid'] == mid and r['kind'] == 'pose' and t0 <= r['t'] <= t1]


def ops_times(rl, pat):
    """relay.log 에서 [OPS] 줄의 시각(HH:MM:SS → 오늘 epoch, 1 s 해상도)."""
    out = []
    for line in rl.splitlines():
        if '[OPS]' in line and re.search(pat, line):
            m = re.match(r'\[?(\d\d):(\d\d):(\d\d)(?:\.(\d+))?', line)
            if m:
                lt = time.localtime()
                base = time.mktime((lt.tm_year, lt.tm_mon, lt.tm_mday, int(m[1]), int(m[2]), int(m[3]), 0, 0, -1))
                out.append(base + (float('0.' + m[4]) if m[4] else 0.0))
    return out


NETNS_SETUP = """
if ! sudo ip netns exec fleet true 2>/dev/null; then
  sudo ip netns del fleet 2>/dev/null; sudo ip link del veth-amr 2>/dev/null
  sudo ip netns add fleet && sudo ip link add veth-amr type veth peer name veth-fleet \\
    && sudo ip link set veth-fleet netns fleet \\
    && sudo ip addr add 10.249.0.15/24 dev veth-amr && sudo ip link set veth-amr up \\
    && sudo ip netns exec fleet ip addr add 10.249.0.14/24 dev veth-fleet \\
    && sudo ip netns exec fleet ip link set veth-fleet up \\
    && sudo ip netns exec fleet ip link set lo up || exit 3
fi
"""


def ensure_netns():
    """[09-29] 재부팅 뒤에는 netns fleet 이 없다 — launch_multi.sh 와 같은 방법으로 만든다.
    (09-29 00:30 재부팅 직후 self-test 가 `setting the network namespace "fleet" failed` 로 네트워크 판 전부 NG 였다.)"""
    r = subprocess.run(['bash', '-c', NETNS_SETUP])
    if r.returncode != 0:
        print('netns fleet 을 만들지 못했다 — 네트워크 판(C0~C3·C5·C6)은 무효', flush=True)
        sys.exit(3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=_SP.SIM_RUNS + '/op_h1_selftest')
    ap.add_argument('--only', default='')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    only = set(a.only.split(',')) if a.only else None

    def want(c):
        return only is None or c in only

    if any(want(c) for c in ('C0', 'C1', 'C2', 'C3', 'C5', 'C6', 'C11', 'C12')):
        ensure_netns()

    # ---------------------------------------------------------------- C0
    if want('C0'):
        print('[C0] 옵션 없음: 수정 전 relay 와 명령열 비교')
        args = WPS + ['--route', '1:A,B,C', '--route', '2:E,F', '--loops', '2']
        seqs = {}
        for tag, rel in (('new', RELAY), ('old', RELAY_OLD)):
            d = make_dir(a.out, f'C0_{tag}')
            # [10-03 D16] 새 relay 는 고리 노선을 기본으로 나눈다 — 수정 전과 비교할 때는 끈다
            br, rl = run_case(d, args + (['--split-loop', 'off'] if tag == 'new' else []), 70, relay=rel)
            seqs[tag] = {m: [(c['kind'], c.get('n'), json.dumps(c.get('goals'))) for c in cmds(br, m)] for m in (1, 2)}
            print(f'    {tag}: r1 {[k for k, *_ in seqs[tag][1]]} r2 {[k for k, *_ in seqs[tag][2]]}')
        check('C0-1 r1·r2 명령 종류·목표가 수정 전과 같다', seqs['new'] == seqs['old'])
        check('C0-2 명령이 실제로 있었다 (각 2회 이상)', all(len(seqs['new'][m]) >= 2 for m in (1, 2)))

    # ---------------------------------------------------------------- C1
    if want('C1'):
        print('[C1] dwell 8 s(도킹 4 s) + yaw +90')
        d = make_dir(a.out, 'C1')
        dock_seen = []

        def watch(dd):
            f = os.path.join(dd, 'dock_1')
            t_end = time.time() + 60
            while time.time() < t_end:
                dock_seen.append((time.time(), os.path.exists(f)))
                time.sleep(0.1)
        br, rl = run_case(d, WPS + ['--route', '1:A,B', '--loops', '2', '--dwell', '1:8:4', '--yaw-goal', '1:90',
                                '--split-loop', 'off'],           # [10-03] yaw 를 '목표 1개' 로 가려내므로 노선은 한 작업
                          60, during=watch)
        c1 = cmds(br, 1)
        moves = [c for c in c1 if c['kind'] == 'move']
        # 순서: 노선1, yaw, 노선2, yaw
        kinds = ['yaw' if c['n'] == 1 else 'route' for c in moves]
        check('C1-1 명령 순서 route → yaw → route → yaw', kinds[:4] == ['route', 'yaw', 'route', 'yaw'], kinds)
        ds, de = ops_times(rl, r'r1 dwell_start'), ops_times(rl, r'r1 dwell_end')
        check('C1-2 dwell 8 s 동안 새 명령 없음', bool(ds) and bool(de) and 7.0 <= de[0] - ds[0] <= 9.5
              and not any(ds[0] + 1.0 < c['t'] < de[0] - 1.0 for c in moves),
              f'{(de[0] - ds[0]) if ds and de else None}')
        spans, cur = [], None           # 켜진 구간들 (dwell 이 두 번)
        for t, e in dock_seen:
            if e and cur is None:
                cur = t
            elif not e and cur is not None:
                spans.append(t - cur)
                cur = None
        check('C1-3 도킹 플래그가 dwell 마다 약 4 s 켜졌다 꺼짐 (2회)', len(spans) == 2 and cur is None
              and all(3.3 <= x <= 4.8 for x in spans), [round(x, 1) for x in spans])
        if len(moves) >= 2:
            y = moves[1]
            dx = math.hypot(y['goals'][0][0] - y['x'], y['goals'][0][1] - y['y'])
            dyaw = (y['goals'][0][2] - y['yaw'] + 180) % 360 - 180
            check('C1-4 yaw 목표 = 현재 x·y, yaw +90', dx < 0.05 and abs(dyaw - 90) < 2.0, f'dxy {dx:.3f} dyaw {dyaw:.1f}')
        if len(moves) >= 4:
            y = moves[3]                    # [09-29] 바퀴마다 부호 교대 — 두 번째 yaw 는 -90
            dyaw2 = (y['goals'][0][2] - y['yaw'] + 180) % 360 - 180
            check('C1-6 두 번째 yaw 목표는 -90 (바퀴마다 교대)', abs(dyaw2 + 90) < 2.0, f'dyaw {dyaw2:.1f}')
        check('C1-5 yaw 목표 결과 success', 'yaw_goal_result' in rl and 'result=success' in rl)

    # ---------------------------------------------------------------- C2
    if want('C2'):
        print('[C2] 긴 관제 pause 동안 relay 시한 동결 (주행 약 14 s + pause 8 s > goal_timeout 17 s)')
        d = make_dir(a.out, 'C2')
        br, rl = run_case(d, WPS + ['--route', '1:L', '--loops', '1', '--goal-timeout', '17', '--op-pause', '1:3:8'], 45)
        c1 = cmds(br, 1)
        pz = [c for c in c1 if c['kind'] == 'pause']
        rs = [c for c in c1 if c['kind'] == 'resume']
        check('C2-1 pause 1회 → 약 8 s 뒤 resume 1회', len(pz) == 1 and len(rs) == 1 and 7.5 <= rs[0]['t'] - pz[0]['t'] <= 9.5,
              f'pause {len(pz)} resume {len(rs)}')
        if pz and rs:
            p = poses(br, 1, pz[0]['t'] + 0.3, rs[0]['t'] - 0.1)
            mv = max(math.hypot(q['x'] - p[0]['x'], q['y'] - p[0]['y']) for q in p) if p else 9
            check('C2-2 pause 동안 가짜 로봇 정지', mv < 0.02, f'{mv:.3f} m')
        check('C2-3 goal_timeout 없이 완주', '[OK] loop 1 L' in rl and 'goal_timeout' not in rl)
        check('C2-4 pause 는 주행 중·끝 목표 2 m 밖에서', pz and pz[0]['x'] < 12.0, pz[0]['x'] if pz else None)

    # ---------------------------------------------------------------- C3
    if want('C3'):
        print('[C3] 시나리오 모드')
        d = make_dir(a.out, 'C3')
        scen = {'robots': {
            '1': [{'step': 'route', 'names': ['L'], 'pause_after': 2, 'pause_dur': 4},
                  {'step': 'yaw', 'deg': -90},
                  {'step': 'dwell', 'sec': 3, 'dock': 2},
                  {'step': 'route', 'names': ['A'], 'stop_after': 2, 'expect': 'op_stop'},
                  {'step': 'mark', 'name': 'r1_done'},
                  {'step': 'loop', 'count': 2, 'steps': [{'step': 'route', 'names': ['D']},
                                                         {'step': 'route', 'names': ['A']}]}],
            '2': [{'step': 'wait_ready', 'name': 'r1_done', 'timeout': 60},
                  {'step': 'route', 'names': ['F']}]}}
        json.dump(scen, open(f'{d}/scen.json', 'w'))
        br, rl = run_case(d, WPS + ['--scenario', f'{d}/scen.json'], 90)
        ends = re.findall(r'r(\d) step (\S+) (\w+) end result=(.*)', rl)
        print('    ' + ' | '.join(f'r{m} {t} {k} {r}' for m, t, k, r in ends))
        check('C3-1 모든 단계가 기대 결과 (UNEXPECTED 없음)', ends and not any('UNEXPECTED' in r for *_, r in ends)
              and 'scenario_done' in rl)
        c1 = cmds(br, 1)
        check('C3-2 주행 중 pause·resume 각 1회, 관제 STOP 1회',
              [c['kind'] for c in c1].count('pause') == 1 and [c['kind'] for c in c1].count('resume') == 1
              and [c['kind'] for c in c1].count('stop') == 1)
        r2_first = [c for c in cmds(br, 2) if c['kind'] == 'move']
        mark_t = ops_times(rl, r'r1 step 4 mark end')
        check('C3-3 r2 는 r1 의 mark 뒤에 출발', bool(r2_first) and bool(mark_t) and r2_first[0]['t'] >= mark_t[0] - 1.0)
        loops = re.findall(r'r1 step 5\.\d\.\d route end result=success', rl)
        check('C3-4 loop 2회 × route 2개 성공', len(loops) == 4, len(loops))

    # ---------------------------------------------------------------- C4
    if want('C4'):
        print('[C4] 흐름제어 resume 억제 (모듈 직접)')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        sent = []

        class FakeR:
            mid, name = 7, 'r7'

            def snap(self):
                class S:
                    seq, pause = 5, True
                return S(), (0, 0, 0), []

            def send(self, port, mid, args=b''):
                sent.append(mid)
            p_general = 0
            status = None
            send_resume = R.Robot.send_resume
            send_pause = R.Robot.send_pause
            cur_seq = R.Robot.cur_seq
            next_seq = R.Robot.next_seq                 # [10-01] 현장처럼 제어 명령도 새 seq
            _ctl_seq = R.Robot._ctl_seq
            _seq, _seq_lock, _owned = 0, threading.Lock(), set()
        r = FakeR()
        R.OP_HOLD[7] = time.time()
        r.send_resume(5)
        check('C4-1 관제 pause 중 흐름제어 resume 은 안 보냄', R.MSG_DRIVING_RESUME not in sent, sent)
        r.send_resume(5, op=True)
        check('C4-2 관제 pause 자신의 resume 은 보냄', sent.count(R.MSG_DRIVING_RESUME) == 1, sent)
        R.OP_HOLD.pop(7, None)
        sent.clear()
        R.FLOW_STATE[7] = {'paused': True}
        ev = threading.Event()
        R.op_pause(r, 0.2, 'test', ev)
        check('C4-3 pause 끝에 흐름제어가 세워 두었으면 resume 을 넘긴다', sent == [R.MSG_DRIVING_PAUSE], sent)
        R.FLOW_STATE[7] = {'paused': False}
        sent.clear()
        R.op_pause(r, 0.2, 'test', ev)
        check('C4-4 흐름제어가 안 잡고 있으면 pause → resume', sent == [R.MSG_DRIVING_PAUSE, R.MSG_DRIVING_RESUME], sent)

    # ---------------------------------------------------------------- C7
    if want('C7'):
        print('[C7] [10-01 현장 맞춤] move·pause·resume·stop 이 한 카운터를 +1 (현장 RosNavCmdSeq), 상태는 owns 로 이동 명령에 묶는다 (모듈 직접)')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        pkts = []

        class FakeR7:
            mid, name, p_general = 8, 'r8', 0

            class _St:
                seq = 0
            status = _St()
            next_seq = R.Robot.next_seq
            owns = R.Robot.owns
            _ctl_seq = R.Robot._ctl_seq
            send_move = R.Robot.send_move
            send_pause = R.Robot.send_pause
            send_resume = R.Robot.send_resume
            send_stop = R.Robot.send_stop
            cur_seq = R.Robot.cur_seq

            def __init__(self):
                self._seq, self._seq_lock, self._owned = 0, threading.Lock(), set()

            def send(self, port, mid, args=b''):
                pkts.append((mid, args[:1] if mid != R.MSG_DRIVING_CMD_INFO else args[4:5]))
        r = FakeR7()
        check('C7-1 이동 명령 전에는 STATUS seq 를 쓴다', r.cur_seq() == 0, r.cur_seq())
        m = r.next_seq()
        r.send_move(m, [(0.0, 0.0, 0.0)])
        r.send_pause(r.cur_seq())
        r.send_resume(r.cur_seq())
        r.send_stop(r.cur_seq())
        got = [(k, a[0]) for k, a in pkts]
        check('C7-2 move 1 · pause 2 · resume 3 · stop 4 (보낼 때마다 +1, 현장 DrivingControl 과 같음)',
              got == [(R.MSG_DRIVING_CMD_INFO, 1), (R.MSG_DRIVING_PAUSE, 2), (R.MSG_DRIVING_RESUME, 3),
                      (R.MSG_DRIVING_STOP, 4)], got)
        check('C7-3 owns: move 1 의 상태는 seq 1~4 모두 (pause·resume·stop 뒤 navigation_manager 가 보고 seq 를 바꿈)',
              all(r.owns(q, 1) for q in (1, 2, 3, 4)) and not r.owns(5, 1) and not r.owns(0, 1))
        m2 = r.next_seq()
        r.send_move(m2, [(0.0, 0.0, 0.0)])
        check('C7-4 새 move(5) 뒤에는 옛 move 1 의 상태로 보지 않는다', not r.owns(2, 1) and not r.owns(5, 1) and r.owns(5, 5))
        r._seq = 254
        check('C7-5 255 다음 0 (현장 RosNavCmdSeq: 255 이상이면 0)', (r.next_seq(), r.next_seq(), r.next_seq()) == (255, 0, 1))

    # ---------------------------------------------------------------- C8
    if want('C8'):
        print('[C8] 흐름제어·관제 pause 대기 중 새 move 뒤 pause 를 다시 건다 (09-29 D10 확인, 모듈 직접)')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        pk8 = []

        class FakeR8:
            mid, name, p_general = 9, 'r9', 0

            class _St:
                seq = 0
            status = _St()
            next_seq = R.Robot.next_seq
            _ctl_seq = R.Robot._ctl_seq
            send_move = R.Robot.send_move
            send_pause = R.Robot.send_pause
            cur_seq = R.Robot.cur_seq

            def __init__(self):
                self._seq, self._seq_lock, self._owned = 0, threading.Lock(), set()

            def send(self, port, mid, args=b''):
                pk8.append((mid, args[:1] if mid != R.MSG_DRIVING_CMD_INFO else args[4:5]))
        r = FakeR8()
        for st in ('WAITING', 'REQUEST'):
            R.FLOW_STATE[9] = {'state': st, 'area': 'H2V2', 'paused': True, 'occupancy': False}
            r.send_move(5, [(0.0, 0.0, 0.0)])
            check(f'C8-1 {st} 중 새 move → paused 표시를 내려 다음 틱이 pause 를 다시 보낸다',
                  R.FLOW_STATE[9]['paused'] is False, R.FLOW_STATE[9])
        R.FLOW_STATE[9] = {'state': 'OCCUPANCY', 'area': 'H2V2', 'paused': False, 'occupancy': True}
        r.send_move(6, [(0.0, 0.0, 0.0)])
        check('C8-2 허가 받은(OCCUPANCY) 로봇은 건드리지 않는다', R.FLOW_STATE[9]['state'] == 'OCCUPANCY'
              and R.FLOW_STATE[9]['paused'] is False, R.FLOW_STATE[9])
        R.FLOW_STATE.pop(9, None)
        pk8.clear()
        R.OP_HOLD[9] = time.time()
        r._seq = 6
        r.send_move(r.next_seq(), [(0.0, 0.0, 0.0)])
        got = [(m, a[0]) for m, a in pk8]
        check('C8-3 관제 pause(OP_HOLD) 중 새 move(7) 는 move 만 보내고 pause 는 ROS 수신 확인 뒤로 미룬다 (10-02, C13)',
              got == [(R.MSG_DRIVING_CMD_INFO, 7)] and r._op_repause is True, (got, getattr(r, '_op_repause', None)))
        r._op_repause = False
        R.OP_HOLD.pop(9, None)
        pk8.clear()
        r.send_move(8, [(0.0, 0.0, 0.0)])
        got = [(m, a[0]) for m, a in pk8]
        check('C8-4 대기·관제 pause 가 아니면 move 만 보낸다', got == [(R.MSG_DRIVING_CMD_INFO, 8)], got)

    # ---------------------------------------------------------------- C13
    if want('C13'):
        print('[C13] [10-02 현장 맞춤] 흐름제어·관제 pause 재전송은 ROS 가 마지막 seq 를 되돌려 준 뒤에만 (DrivingControl:957, 모듈 직접)')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        pk13 = []

        class _St13:
            seq = 0

        class FakeR13:
            mid, name, p_general = 13, 'r13', 0
            pose = (0.0, 0.0, 0.0, 0.0)
            next_seq = R.Robot.next_seq
            _ctl_seq = R.Robot._ctl_seq
            send_move = R.Robot.send_move
            send_pause = R.Robot.send_pause
            send_resume = R.Robot.send_resume
            cur_seq = R.Robot.cur_seq
            acked = R.Robot.acked

            def __init__(self):
                self._seq, self._seq_lock, self._owned = 0, threading.Lock(), set()
                self._op_repause, self._ack_wait_logged = False, False
                self.status = _St13()

            def send(self, port, mid, args=b''):
                pk13.append(mid)
        r = FakeR13()
        save = (list(R.ALL_ROBOTS), list(R.JUNCTIONS))
        R.ALL_ROBOTS[:] = [r]
        R.JUNCTIONS[:] = [('JX', -0.9, -0.9, 0.9, 0.9)]
        R.ACS_AREA.clear(); R.ACS_REQ.clear()
        R.ACS_AREA['JX'] = {91: time.time(), 92: time.time()}      # 정원 2 가득 → 허가 안 남
        R.FLOW_STATE[13] = {'state': 'WAITING', 'area': 'JX', 'deadline': time.time() + 99, 'retry': 0, 'acs': True,
                            'v2v': 0, 'occupancy': False, 'paused': True, 'rel_retry': 0}
        r._seq = 20
        r.status.seq = 20
        r.send_move(r.next_seq(), [(0.0, 0.0, 0.0)])                 # move 21, ROS 는 아직 20 보고
        ev = threading.Event()
        th = threading.Thread(target=R.flow_control_manager, args=(ev,), daemon=True)
        th.start()
        time.sleep(0.5)
        check('C13-1 새 move(21) 뒤 ROS 가 21 을 되돌려 주기 전에는 흐름제어 pause 를 안 보낸다',
              R.MSG_DRIVING_PAUSE not in pk13 and R.FLOW_STATE[13]['paused'] is False, pk13)
        r.status.seq = 21
        time.sleep(0.4)
        check('C13-2 21 수신 확인 뒤 pause 를 한 번 보낸다 (seq 22)',
              pk13.count(R.MSG_DRIVING_PAUSE) == 1 and R.FLOW_STATE[13]['paused'] is True and r._seq == 22, (pk13, r._seq))
        # 허가 → resume 도 수신 확인 뒤
        R.ACS_AREA['JX'] = {13: time.time()}
        time.sleep(0.4)
        check('C13-3 허가가 와도 pause(22) 수신 확인 전에는 resume 을 안 보낸다',
              R.MSG_DRIVING_RESUME not in pk13 and R.FLOW_STATE[13]['state'] == 'OCCUPANCY', (pk13, R.FLOW_STATE[13]['state']))
        r.status.seq = 22
        time.sleep(0.4)
        check('C13-4 22 확인 뒤 resume 한 번', pk13.count(R.MSG_DRIVING_RESUME) == 1, pk13)
        # 관제 pause(OP_HOLD) 중 새 move → 수신 확인 뒤 관제 pause
        pk13.clear()
        R.FLOW_STATE.pop(13, None)
        r.pose = (5.0, 5.0, 0.0, 0.0)                                  # 교차로 밖
        R.OP_HOLD[13] = time.time()
        m = r.next_seq()
        r.send_move(m, [(0.0, 0.0, 0.0)])
        time.sleep(0.4)
        check('C13-5 관제 pause 중 새 move → 수신 확인 전에는 pause 안 보냄', pk13 == [R.MSG_DRIVING_CMD_INFO], pk13)
        r.status.seq = m
        time.sleep(0.4)
        check('C13-6 수신 확인 뒤 관제 pause 한 번', pk13 == [R.MSG_DRIVING_CMD_INFO, R.MSG_DRIVING_PAUSE] and not r._op_repause, pk13)
        ev.set(); th.join(1.0)
        R.OP_HOLD.pop(13, None)
        R.FLOW_STATE.pop(13, None)
        R.ACS_AREA.clear(); R.ACS_REQ.clear()
        R.ALL_ROBOTS[:], R.JUNCTIONS[:] = save

    # ---------------------------------------------------------------- C14
    if want('C14'):
        print('[C14] [10-03 사용자 D16 (가)] 고리 노선을 두 작업으로 — 마지막 goal 이 출발 자리가 아니게 (모듈 직접)')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        save = (dict(R.WAYPOINTS), list(R.JUNCTIONS), R.SPLIT_LOOP)
        R.WAYPOINTS.update({'S0': (0.0, 0.0, 0.0), 'A1': (3.0, 0.0, 0.0), 'X_J': (5.0, 0.0, 0.0), 'B2': (8.0, 0.0, 0.0),
                            'C3': (8.0, 4.0, 0.0), 'D4': (4.0, 4.0, 0.0), 'E5': (0.0, 4.0, 0.0)})
        R.JUNCTIONS[:] = [('JX', 4.1, -0.9, 5.9, 0.9)]
        rt = ['A1', 'X_J', 'B2', 'C3', 'D4', 'E5', 'S0']
        jobs = R.split_loop_jobs(rt)
        check('C14-1 두 작업, 합치면 원래 노선 그대로', len(jobs) == 2 and jobs[0] + jobs[1] == rt, jobs)
        check('C14-2 작업마다 마지막 goal 이 그 작업 출발 자리(앞 작업 끝)가 아니다',
              jobs[0][-1] != rt[-1] and jobs[1][-1] != jobs[0][-1], jobs)
        check('C14-3 나누는 자리는 교차로 노드(_J)·허가 구역 밖, 가운데에 가까운 곳 (C3)', jobs[0][-1] == 'C3', jobs[0][-1])
        jobs2 = R.split_loop_jobs(['A1', 'X_J', 'S0'])
        check('C14-4 가운데가 교차로 노드(_J)면 피해서 첫 노드에서 나눈다 (교차로 한가운데서 끝나는 작업 없음)',
              jobs2 == [['A1'], ['X_J', 'S0']], jobs2)
        check('C14-5 노드 2개는 [A]·[S0] 두 작업, 1개는 그대로',
              R.split_loop_jobs(['A1', 'S0']) == [['A1'], ['S0']] and R.split_loop_jobs(['S0']) == [['S0']])
        check('C14-7 마지막 앞이 모두 _J 면 나누지 않는다', R.split_loop_jobs(['X_J', 'S0']) == [['X_J', 'S0']])
        R.SPLIT_LOOP = False
        check('C14-6 --split-loop off 면 예전처럼 한 작업', R.split_loop_jobs(rt) == [rt])
        R.WAYPOINTS.clear(); R.WAYPOINTS.update(save[0]); R.JUNCTIONS[:] = save[1]; R.SPLIT_LOOP = save[2]

    # ---------------------------------------------------------------- C15
    if want('C15'):
        print('[C15] [10-03 사용자 Q15] 흐름제어 = 경로상 교차로 폴리곤까지 N m 남으면 요청·pause, 폴리곤 밖·경로가 안 지나가면 반납 (모듈 직접)')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        pk15 = []

        class _St15:
            seq, next_node = 30, 2

        class FakeR15:
            mid, name, p_general = 15, 'r15', 0
            next_seq = R.Robot.next_seq
            _ctl_seq = R.Robot._ctl_seq
            send_pause = R.Robot.send_pause
            send_resume = R.Robot.send_resume
            cur_seq = R.Robot.cur_seq
            acked = R.Robot.acked
            owns = R.Robot.owns

            def __init__(self):
                self._seq, self._seq_lock, self._owned = 30, threading.Lock(), set()
                self._op_repause, self._ack_wait_logged = False, False
                self.status = _St15()
                self.cmd_seq = 30
                self.pose = (-3.0, 0.0, 0.0, 0.0)

            def send(self, port, mid, args=b''):
                pk15.append(mid)
                self.status.seq = self._seq                  # ROS 가 곧바로 수신 확인
        r = FakeR15()
        save = (list(R.ALL_ROBOTS), list(R.JUNCTIONS), R.FLOW_TRIGGER, R.JUNCTION_APPROACH_M)
        R.ALL_ROBOTS[:] = [r]
        R.JUNCTIONS[:] = [('JX', -0.9, -0.9, 0.9, 0.9)]
        R.FLOW_TRIGGER, R.JUNCTION_APPROACH_M = 'path', 1.2
        R.ACS_AREA.clear(); R.ACS_REQ.clear(); R.FLOW_STATE.pop(15, None)
        R.ACS_AREA['JX'] = {91: time.time(), 92: time.time()}       # 정원 가득 → 대기
        ev = threading.Event()
        th = threading.Thread(target=R.flow_control_manager, args=(ev,), daemon=True)
        th.start()

        def ctx(pts):
            R.DRIVE_CTX[15] = {'seq': 30, 'goal': pts[-1], 'pts': pts}
        ctx([(3.0, 0.0, 0.0)])
        time.sleep(0.3)
        check('C15-1 경로상 구역까지 2.1 m (> 1.2) 면 요청 없음', R.FLOW_STATE[15]['state'] == 'INIT', R.FLOW_STATE[15]['state'])
        r.pose = (-2.0, 0.0, 0.0, 0.0)
        time.sleep(0.4)
        check('C15-2 1.1 m 남으면 요청 → 정원이 차 있어 pause', R.FLOW_STATE[15]['state'] == 'WAITING'
              and R.FLOW_STATE[15]['paused'] and pk15.count(R.MSG_DRIVING_PAUSE) == 1, (R.FLOW_STATE[15], pk15))
        ctx([(-6.0, 0.0, 180.0)])                                     # 새 작업이 구역을 안 지나감
        time.sleep(0.4)
        check('C15-3 새 경로가 구역을 안 지나가면 요청을 거두고 resume', R.FLOW_STATE[15]['state'] == 'INIT'
              and pk15.count(R.MSG_DRIVING_RESUME) == 1 and 15 not in R.ACS_REQ.get('JX', {}), (R.FLOW_STATE[15], pk15))
        # 옆을 스치는 경로 (예전 사각형 방식이면 넓힌 영역 안이라 요청했다)
        r.pose = (-3.0, -2.0, 0.0, 0.0)
        ctx([(3.0, -2.0, 0.0)])
        time.sleep(0.4)
        check('C15-4 폴리곤 옆 1.1 m 를 지나가는 경로는 요청 없음', R.FLOW_STATE[15]['state'] == 'INIT', R.FLOW_STATE[15]['state'])
        # 노선 끝점이 폴리곤 밖 0.5 m (A1·A2 의 r4_V2S4 모양), 주행 끝남
        R.DRIVE_CTX.pop(15, None)
        r.pose = (0.0, -1.4, 0.0, 0.0)
        time.sleep(0.4)
        check('C15-5 폴리곤 밖 0.5 m 에 선 로봇(주행 없음)은 허가를 안 쥔다', R.FLOW_STATE[15]['state'] == 'INIT'
              and 15 not in R.ACS_AREA.get('JX', {}), R.FLOW_STATE[15])
        # 허가 받고 지나가기
        R.ACS_AREA['JX'] = {}
        r.pose = (-2.0, 0.0, 0.0, 0.0)
        ctx([(3.0, 0.0, 0.0)])
        time.sleep(0.5)
        R.ACS_AREA['JX'][15] = time.time()                          # ACS 허가
        time.sleep(0.4)
        check('C15-6 허가 → 점유', R.FLOW_STATE[15]['state'] == 'OCCUPANCY', R.FLOW_STATE[15]['state'])
        r.pose = (0.0, 0.0, 0.0, 0.0)
        time.sleep(0.3)
        check('C15-7 폴리곤 안에서는 계속 점유', R.FLOW_STATE[15]['state'] == 'OCCUPANCY', R.FLOW_STATE[15]['state'])
        r.pose = (1.5, 0.0, 0.0, 0.0)
        time.sleep(0.5)
        check('C15-8 폴리곤을 빠져나가 경로가 다시 안 들어가면 반납', R.FLOW_STATE[15]['state'] == 'INIT'
              and 15 not in R.ACS_AREA.get('JX', {}), R.FLOW_STATE[15])
        R.FLOW_TRIGGER = 'rect'
        R.DRIVE_CTX.pop(15, None)
        r.pose = (0.0, -1.4, 0.0, 0.0)
        time.sleep(0.4)
        check('C15-9 --flow-trigger rect 면 예전처럼 넓힌 사각형 안이면 요청', R.FLOW_STATE[15]['state'] in ('REQUEST', 'WAITING', 'OCCUPANCY'),
              R.FLOW_STATE[15]['state'])
        ev.set(); th.join(1.0)
        R.DRIVE_CTX.pop(15, None); R.FLOW_STATE.pop(15, None)
        R.ACS_AREA.clear(); R.ACS_REQ.clear()
        R.ALL_ROBOTS[:], R.JUNCTIONS[:] = save[0], save[1]
        R.FLOW_TRIGGER, R.JUNCTION_APPROACH_M = save[2], save[3]

    # ---------------------------------------------------------------- C9
    if want('C9'):
        print('[C9] ACS → V2V 전환 시간 = 현장 300 × TimeoutLevel (09-29 D12 정정, 모듈 직접)')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        check('C9-1 요청 응답 대기 기본 5 s (현장 TimeoutLevel 기본 5000 ms)', R.FLOW_REQ_RESP_SEC == 5.0, R.FLOW_REQ_RESP_SEC)
        check('C9-2 V2V 전환 재요청 횟수 300 (현장 retry_checker_)', R.FLOW_RETRY_LIMIT == 300, R.FLOW_RETRY_LIMIT)
        check('C9-3 개방 응답 대기는 그대로 2 s (release_response_checker_)', R.FLOW_RESP_SEC == 2.0, R.FLOW_RESP_SEC)
        src = open(os.path.join(VERIFY, 'fleet_relay_server.py')).read()
        check('C9-4 요청 대기 기한이 FLOW_REQ_RESP_SEC 를 쓴다',
              "f['deadline'] = now_t + FLOW_REQ_RESP_SEC" in src and '--acs-timeout-level-sec' in src)

    # ---------------------------------------------------------------- C10
    if want('C10'):
        print('[C10] ACS 허가 = 요청 순간 비어 있으면 (09-30 사용자 Q3), 시간초과 = 허가 없이 진입 (Q2), 모듈 직접')
        sys.path.insert(0, VERIFY)
        import fleet_relay_server as R
        save = (R.JUNCTION_CAPACITY, R.FLOW_GRANT_MODE)
        R.JUNCTION_CAPACITY = 1
        now = 1000.0
        def reset(reqs, held=None):
            R.ACS_REQ.clear(); R.ACS_AREA.clear()
            R.ACS_REQ['JX'] = dict(reqs); R.ACS_AREA['JX'] = dict(held or {})
            for m in (91, 92, 93):
                R.FLOW_STATE[m] = {'state': 'WAITING', 'area': 'JX', 'paused': True, 'occupancy': False}
        R.FLOW_GRANT_MODE = 'on_request'
        reset({91: now - 3.0, 92: now - 0.1})
        R._acs_grant_once(now)
        check('C10-1 요청 순간(0.1 s 전) 호기만 허가, 3 s 전 요청(먼저 온) 호기는 다음 요청까지 대기',
              set(R.ACS_AREA['JX']) == {92}, R.ACS_AREA['JX'])
        reset({91: now - 3.0})
        R._acs_grant_once(now)
        check('C10-2 방금 요청한 호기가 없으면 자리가 있어도 아무도 허가하지 않는다', R.ACS_AREA['JX'] == {}, R.ACS_AREA['JX'])
        R.FLOW_STATE[93]['state'] = 'OCCUPANCY'
        reset({92: now - 0.1}, held={93: now - 100.0})
        R.FLOW_STATE[93].update(state='OCCUPANCY', occupancy=True)
        R._acs_grant_once(now)
        check('C10-3 구역 안 점유 호기는 45 s 넘어도 허가를 쥔다 (강제 해제 없음) → 정원 1 이라 92 대기',
              set(R.ACS_AREA['JX']) == {93}, R.ACS_AREA['JX'])
        R.FLOW_GRANT_MODE = 'fifo'
        reset({91: now - 3.0, 92: now - 0.1})
        R._acs_grant_once(now)
        check('C10-4 fifo 모드는 예전처럼 먼저 온 호기(91)', set(R.ACS_AREA['JX']) == {91}, R.ACS_AREA['JX'])
        src = open(os.path.join(VERIFY, 'fleet_relay_server.py')).read()
        check('C10-5 시간초과 기본 = 허가 없이 진입', "FLOW_TIMEOUT_MODE = 'enter'" in src and '허가 없이 진입 (현장 동작)' in src)
        for m in (91, 92, 93):
            R.FLOW_STATE.pop(m, None)
        R.ACS_REQ.clear(); R.ACS_AREA.clear()
        R.JUNCTION_CAPACITY, R.FLOW_GRANT_MODE = save

    # ---------------------------------------------------------------- C5
    if want('C5'):
        print('[C5] 기동 신호 파일 → 관제 pause(r1) / STOP(r2)')
        d = make_dir(a.out, 'C5')
        wrote = {}

        def signal(dd):
            time.sleep(6.0)
            for mid in (1, 2):
                f = os.path.join(dd, f'man_{mid}')
                with open(f, 'w') as fh:
                    fh.write('[V2 yield] RETREAT test\n')
                wrote[mid] = time.time()
        br, rl = run_case(d, WPS + ['--route', '1:L', '--route', '2:F', '--loops', '1',
                                    '--pause-on-maneuver', '1:3', '--stop-on-maneuver', '2'], 35, during=signal)
        pz = [c for c in cmds(br, 1) if c['kind'] == 'pause']
        rs = [c for c in cmds(br, 1) if c['kind'] == 'resume']
        st2 = [c for c in cmds(br, 2) if c['kind'] == 'stop']
        check('C5-1 r1 신호 뒤 0.5 s 안 pause, 약 3 s 뒤 resume', pz and rs and 0 <= pz[0]['t'] - wrote.get(1, 0) < 0.5
              and 2.5 <= rs[0]['t'] - pz[0]['t'] <= 4.5, f"{(pz[0]['t'] - wrote.get(1, 0)) if pz else None}")
        check('C5-2 r2 신호 뒤 0.5 s 안 관제 STOP', st2 and 0 <= st2[0]['t'] - wrote.get(2, 0) < 0.5)

    # ---------------------------------------------------------------- C11
    if want('C11'):
        print('[C11] D14 재현: 기동 신호 1 s 뒤 r1 Move 중 Move(Stop·reset 없음) / r2 Stop → Move, 같은 로봇 cooldown')
        d = make_dir(a.out, 'C11')
        wrote = {}

        def signal(dd):
            time.sleep(4.0)
            for mid in (1, 2):                                    # 공지만 (실행 표시 아님) → 넣지 않아야 한다
                with open(os.path.join(dd, f'man_{mid}'), 'w') as fh:
                    fh.write('[V2 junction-escape] RETREAT 1.2 m (area 5)\n')
            wrote['ann'] = time.time()
            time.sleep(2.0)
            for mid in (1, 2):                                    # 실제 실행 표시
                with open(os.path.join(dd, f'man_{mid}'), 'w') as fh:
                    fh.write('[V2 yield] RETREAT to (1.00,2.00) [바로 뒤]\n')
                wrote[mid] = time.time()
            time.sleep(4.0)
            with open(os.path.join(dd, 'man_1'), 'w') as fh:     # cooldown 안 두 번째 실행 신호
                fh.write('[V2 yield] RETREAT to (3.00,4.00) [바로 뒤]\n')
            wrote['1b'] = time.time()
        br, rl = run_case(d, WPS + ['--route', '1:L', '--route', '2:L', '--loops', '1',      # r2 도 긴 노선 (짧으면 신호 전에 끝나 not_driving 으로 건너뜀)
                                    '--d14-on-maneuver', '1:move:1.0:90', '--d14-on-maneuver', '2:stop:1.0:90'],
                          35, during=signal)
        c1 = cmds(br, 1)
        mv1 = [c for c in c1 if c['kind'] == 'move']
        inj = [c for c in mv1 if c['t'] > wrote.get(1, 1e18)]
        between = [c['kind'] for c in c1 if mv1 and mv1[0]['t'] < c['t'] < (inj[0]['t'] if inj else 0)]
        check('C11-1 r1 신호 1 s 뒤 새 seq Move (0.7~2.0 s)', inj and 0.7 <= inj[0]['t'] - wrote[1] <= 2.0
              and inj[0]['seq'] != mv1[0]['seq'], f"{(inj[0]['t'] - wrote[1]) if inj else None}")
        check('C11-2 r1 첫 Move 와 새 Move 사이에 stop·reset 없음 (Move 중 Move)',
              inj and not any(k in ('stop', 'reset') for k in between), between)
        check('C11-3 r1 cooldown 안 두 번째 신호는 건너뜀 (Move 1번만)',
              len([c for c in inj if c['t'] > wrote.get('1b', 1e18)]) <= 1 and 'd14_skip cooldown' in rl
              and rl.count('r1 d14_move') == 1, rl.count('r1 d14_move'))
        check('C11-0 공지만 있는 신호(실행 표시 없음)에는 넣지 않는다',
              not [c for c in c1 if c['kind'] in ('move', 'stop') and wrote.get('ann', 1e18) < c['t'] < wrote.get(1, 0)])
        c2 = cmds(br, 2)
        st2 = [c for c in c2 if c['kind'] == 'stop' and c['t'] > wrote.get(2, 1e18)]
        mv2 = [c for c in c2 if c['kind'] == 'move' and st2 and c['t'] > st2[0]['t']]
        check('C11-4 r2 신호 1 s 뒤 관제 STOP, 그 뒤 노선 재전송 (Stop → Move)',
              st2 and 0.7 <= st2[0]['t'] - wrote[2] <= 2.0 and mv2,
              f"{(st2[0]['t'] - wrote[2]) if st2 else None} move_after={len(mv2)}")

    # ---------------------------------------------------------------- C12
    if want('C12'):
        print('[C12] 주행 중 주기 명령: r1 Stop 직후 Move / r2 Move 중 Move — 이전 action 취소, 다음 action 으로 이어져 완주')
        d = make_dir(a.out, 'C12')
        br, rl = run_case(d, WPS + ['--route', '1:L', '--route', '2:L', '--loops', '1',
                                    '--cmd-burst', '1:stopmove:4:3', '--cmd-burst', '2:move:4:3'], 45)
        c1 = cmds(br, 1)
        pairs = [(c, n) for c, n in zip(c1, c1[1:]) if c['kind'] == 'stop']
        check('C12-1 r1 Stop 다음 명령은 0.3 s 안 Move (같은 쓰레드)',
              pairs and all(n['kind'] == 'move' and n['t'] - c['t'] < 0.3 for c, n in pairs),
              [(round(n['t'] - c['t'], 3), n['kind']) for c, n in pairs][:4])
        mv2 = [c for c in cmds(br, 2) if c['kind'] == 'move']
        k2 = [c['kind'] for c in cmds(br, 2)]
        check('C12-2 r2 Move 가 2번 넘게, 사이에 stop·reset 없음 (Move 중 Move), seq 는 늘어난다',
              len(mv2) >= 2 and 'stop' not in k2 and 'reset' not in k2
              and all(((b['seq'] - a['seq']) % 256) >= 1 for a, b in zip(mv2, mv2[1:])), [c['seq'] for c in mv2])
        check('C12-3 두 로봇 모두 노선 완주 (다음 action 으로 이어짐)',
              re.search(r'r1\] \[OK\] loop 1', rl) and re.search(r'r2\] \[OK\] loop 1', rl))
        src = open(os.path.join(VERIFY, 'fleet_relay_server.py')).read()
        check('C12-4 abort·stuck_at_goal 뒤 reset 이 아니라 Stop (현장 AutoRecovery)',
              src.count('robot.send_stop(robot.cur_seq())') >= 2
              and 'robot.send_reset()\n                # [09-23] 막힌 구간을' not in src)

    # ---------------------------------------------------------------- C6
    if want('C6'):
        print('[C6] 노드 도착 시 pause(+mark) / fleet pause 뒤 관제 pause / opcmd 파일 명령')
        d = make_dir(a.out, 'C6')
        scen = {'robots': {
            '1': [{'step': 'route', 'names': ['A', 'B', 'C'], 'pause_at_node': {'node': 1, 'dur': 3, 'mark': 'n1'}},
                  {'step': 'route', 'names': ['D'], 'expect': 'op_stop'}],
            '2': [{'step': 'wait_ready', 'name': 'n1', 'timeout': 60},
                  {'step': 'route', 'names': ['F', 'E'], 'pause_on_fleet_pause': {'after': 2, 'dur': 3}}]}}
        json.dump(scen, open(f'{d}/scen.json', 'w'))
        wrote = {}

        def opcmds(dd):
            t_end = time.time() + 60
            while time.time() < t_end:
                try:
                    if 'r1 step 1 route start' in open(f'{dd}/relay.log').read():
                        break
                except OSError:
                    pass
                time.sleep(0.1)
            time.sleep(2.0)
            for k, txt in (('pause', 'pause 2'), ('stop', 'stop')):
                f = os.path.join(dd, 'opcmd_1')
                with open(f + '.tmp', 'w') as fh:
                    fh.write(txt + '\n')
                os.rename(f + '.tmp', f)
                wrote[k] = time.time()
                time.sleep(4.0)
        t_fake = time.time()
        br, rl = run_case(d, WPS + ['--scenario', f'{d}/scen.json'], 70, during=opcmds,
                          fake_args=['--fleet-pause', '2:14:26'])
        c1, c2 = cmds(br, 1), cmds(br, 2)
        pz1 = [c for c in c1 if c['kind'] == 'pause']
        rs1 = [c for c in c1 if c['kind'] == 'resume']
        st1 = [c for c in c1 if c['kind'] == 'stop']
        check('C6-1 노드 A 에 닿은 순간 관제 pause, 약 3 s 뒤 resume',
              len(pz1) >= 1 and abs(pz1[0]['x'] - 6.0) < 0.3 and abs(pz1[0]['y']) < 0.3 and rs1
              and 2.5 <= rs1[0]['t'] - pz1[0]['t'] <= 4.5 and 'node_reached' in rl,
              f"pause@({pz1[0]['x']},{pz1[0]['y']})" if pz1 else pz1)
        check('C6-2 r2 는 r1 의 노드 표시(mark) 뒤에 출발',
              [c for c in c2 if c['kind'] == 'move'] and pz1
              and [c for c in c2 if c['kind'] == 'move'][0]['t'] >= pz1[0]['t'] - 0.5)
        p_op = [c for c in pz1[1:] if c['t'] >= wrote.get('pause', 1e18) - 0.1]
        check('C6-3 opcmd pause → 0.5 s 안 pause, 약 2 s 뒤 resume',
              p_op and p_op[0]['t'] - wrote['pause'] < 0.5
              and any(1.5 <= r['t'] - p_op[0]['t'] <= 3.5 for r in rs1), p_op[:1])
        check('C6-4 opcmd stop → 0.5 s 안 관제 STOP, 노선 op_stop',
              st1 and 0 <= st1[0]['t'] - wrote.get('stop', 1e18) < 0.5 and 'route end result=op_stop' in rl)
        pz2 = [c for c in c2 if c['kind'] == 'pause']
        rs2 = [c for c in c2 if c['kind'] == 'resume']
        lag = (pz2[0]['t'] - (t_fake + 14.0)) if pz2 else None
        check('C6-5 fleet pause 비트 2 s 뒤 관제 pause 3 s', pz2 and rs2 and 1.5 <= lag <= 3.2
              and 2.5 <= rs2[0]['t'] - pz2[0]['t'] <= 4.5 and 'fleet_pause_seen' in rl,
              f'lag {lag:.2f}s' if lag is not None else 'pause 없음')

    print()
    print('== ' + ('전부 통과' if not FAIL else f'실패 {len(FAIL)}건: {FAIL}'))
    return 1 if FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
