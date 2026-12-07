#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-30 시나리오 발굴 A] 관제 명령 경계 상황 구동기 (verify/SCENARIO_DISCOVERY_0930.md A 절).

로봇 상태를 기록 파일(r<mid>.jsonl, poses.log, man_<mid>)로 보고, 경계 상황이 되면 관제 명령을
relay 경로(<판>/opcmd_<mid> → relay → winros_bridge)로 넣는다. ROS 에 붙지 않아 CPU 를 거의 안 쓴다.

트리거 (로봇마다 한 번 넣으면 --cooldown 초 쉰다, 관제 명령으로 붙잡힌 로봇은 동시에 --max-hold 대까지):
  T1 recovery   상태 RECOVERY_* 가 2 s 이상          → pause 45
  T2 maneuver   man_<mid> 갱신 (fleet 기동 시작)      → pause 30 / stop 번갈아
  T3 junction   교차로 칸 안 + DRIVING                → pause 90
  T4 flowwait   접근 구간 + nav_pause 켜짐(우리가 건 것 아님) → stop
  T5 burst      DRIVING + 1 s 에 0.1 m 넘게 움직임    → pause 1 을 2 s 간격 6번
  T6 fleetwait  controller_pause 켜짐 5 s 이상         → pause 60

    python3 op_edge_driver.py --dir <판 폴더> [--mids 1,2,3,4,5] [--start-after 120]
    python3 op_edge_driver.py --dir <끝난 판> --replay        # 명령을 쓰지 않고 어디서 무엇이 걸렸을지 출력 (시험용)
"""
import argparse
import datetime
import json
import math
import os
import subprocess
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
HOLD_SEC = {'T1': 45.0, 'T2p': 30.0, 'T2s': 5.0, 'T3': 90.0, 'T4': 5.0, 'T5': 12.0, 'T6': 60.0}
ORDER = ['T3', 'T1', 'T6', 'T4', 'T5', 'T2']
CAP = {'T1': 99, 'T2': 99, 'T3': 10, 'T4': 10, 'T5': 8, 'T6': 99}   # 한 판 상한 — 자주 성립하는 T5·T3 가 판을 채우지 않게


def junctions(spec):
    out = subprocess.run(['python3', os.path.join(HERE, 'build_network.py'), '--spec', spec, '--junction-args'],
                         capture_output=True, text=True).stdout.split()
    js = []
    for i, tok in enumerate(out):
        if tok == '--junction':
            n, x0, y0, x1, y1 = out[i + 1].split(':')
            js.append((n, float(x0), float(y0), float(x1), float(y1)))
    return js


def in_rect(x, y, j, m=0.0):
    return j[1] - m <= x <= j[3] + m and j[2] - m <= y <= j[4] + m


class Robot:
    def __init__(self, mid):
        self.mid = mid
        self.status, self.status_since = None, 0.0
        self.nav_pause, self.fleet_pause, self.fleet_since = False, False, 0.0
        self.pose, self.pose_hist = None, []
        self.man_m = None
        self.next_ok = 0.0          # cooldown 끝
        self.hold_until = 0.0       # 우리가 건 관제 명령이 붙잡는 끝
        self.t2_stop = False
        self.jsonl_off = 0


class Driver:
    def __init__(self, a):
        self.a = a
        self.d = a.dir
        self.js = junctions(a.spec)
        self.r = {m: Robot(m) for m in a.mids}
        self.count = {k: 0 for k in ORDER}
        self.poses_off = 0
        self.day = datetime.date.today()
        self.log = None                 # 판 폴더가 생긴 뒤(run_live) 연다

    # ---------- 입력 ----------
    def read_jsonl(self, rb, upto=None):
        f = os.path.join(self.d, f'r{rb.mid}.jsonl')
        if not os.path.exists(f):
            return []
        evs = []
        with open(f) as fh:
            fh.seek(rb.jsonl_off)
            for line in fh:
                if not line.endswith('\n'):
                    break
                e = json.loads(line)
                if upto is not None and e['t'] > upto:
                    break
                rb.jsonl_off += len(line.encode())
                evs.append(e)
        return evs

    def apply(self, rb, e):
        t, tp, v = e['t'], e['topic'], e.get('value')
        if tp == 'robot_status':
            if v != rb.status:
                rb.status, rb.status_since = v, t
        elif tp == 'nav_pause_flag':
            rb.nav_pause = bool(v)
        elif tp == 'controller_pause_flag':
            if bool(v) and not rb.fleet_pause:
                rb.fleet_since = t
            rb.fleet_pause = bool(v)

    def read_poses(self, upto=None):
        f = os.path.join(self.d, 'poses.log')
        if not os.path.exists(f):
            return
        with open(f) as fh:
            fh.seek(self.poses_off)
            for line in fh:
                if not line.endswith('\n'):
                    break
                p = line.split()
                if len(p) < 4:
                    self.poses_off += len(line.encode())
                    continue
                t = datetime.datetime.combine(self.day, datetime.time.fromisoformat(p[0])).timestamp()
                if upto is not None and t > upto:
                    break
                self.poses_off += len(line.encode())
                mid = int(p[1][1:])
                if mid in self.r:
                    rb = self.r[mid]
                    rb.pose = (t, float(p[2]), float(p[3]))
                    rb.pose_hist.append(rb.pose)
                    rb.pose_hist = [q for q in rb.pose_hist if t - q[0] <= 3.0]

    # ---------- 판단 ----------
    def where(self, rb):
        if rb.pose is None:
            return None, None
        _, x, y = rb.pose
        inside = next((j[0] for j in self.js if in_rect(x, y, j)), None)
        near = next((j[0] for j in self.js if in_rect(x, y, j, 1.2)), None)
        return inside, near

    def moved_1s(self, rb):
        if len(rb.pose_hist) < 2:
            return 0.0
        t1, x1, y1 = rb.pose_hist[-1]
        old = [q for q in rb.pose_hist if t1 - q[0] >= 1.0]
        if not old:
            return 0.0
        _, x0, y0 = old[-1]
        return math.hypot(x1 - x0, y1 - y0)

    def candidates(self, rb, now):
        inside, near = self.where(rb)
        st = rb.status or ''
        ours = now < rb.hold_until
        c = {}
        if st.startswith('RECOVERY_') and now - rb.status_since >= 2.0 and not rb.nav_pause:
            c['T1'] = ('pause', 45)
        man = os.path.join(self.d, f'man_{rb.mid}')
        if not self.a.replay and os.path.exists(man):
            m = os.path.getmtime(man)
            if rb.man_m is None:
                rb.man_m = m
            elif m > rb.man_m:
                rb.man_m = m
                rb.t2_stop = not rb.t2_stop
                c['T2'] = ('stop', None) if rb.t2_stop else ('pause', 30)
        if inside and st == 'DRIVING' and not rb.nav_pause:
            c['T3'] = ('pause', 90)
        if near and not inside and rb.nav_pause and not ours and st not in ('IDLE', 'SUCCEEDED', 'CANCELED', 'FAILED'):
            c['T4'] = ('stop', None)
        if st == 'DRIVING' and not rb.nav_pause and self.moved_1s(rb) > 0.1:
            c['T5'] = ('burst', 6)
        if rb.fleet_pause and now - rb.fleet_since >= self.a.t6_after and not rb.nav_pause:
            c['T6'] = ('pause', int(self.a.t6_hold))
        if self.a.triggers:                               # [10-01 D4] 고른 트리거만
            c = {k: v for k, v in c.items() if k in self.a.triggers}
        return c, inside, near

    def tick(self, now):
        holding = sum(1 for rb in self.r.values() if now < rb.hold_until)
        for rb in self.r.values():
            if now < rb.next_ok:
                continue
            c, inside, near = self.candidates(rb, now)
            if not c:
                continue
            # 덜 쓰인 트리거부터 (고르게 섞이도록)
            for k in sorted(c, key=lambda k: (self.count[k], ORDER.index(k))):
                if self.count[k] >= CAP[k]:
                    continue
                cmd, arg = c[k]
                if cmd in ('pause', 'burst') and holding >= self.a.max_hold:
                    continue
                self.fire(rb, k, cmd, arg, now, inside, near)
                if cmd in ('pause', 'burst'):
                    holding += 1
                break

    def fire(self, rb, k, cmd, arg, now, inside, near):
        self.count[k] += 1
        hk = 'T2s' if (k == 'T2' and cmd == 'stop') else ('T2p' if k == 'T2' else k)
        rb.hold_until = now + (self.a.t6_hold if k == 'T6' else HOLD_SEC[hk])
        rb.next_ok = now + self.a.cooldown
        rec = {'t': round(now, 3), 'hms': datetime.datetime.fromtimestamp(now).strftime('%T'), 'mid': rb.mid,
               'trigger': k, 'cmd': cmd, 'arg': arg, 'status': rb.status, 'nav_pause': rb.nav_pause,
               'fleet_pause': rb.fleet_pause, 'pose': rb.pose[1:] if rb.pose else None, 'junction': inside, 'near': near,
               # [10-01 D4] 그 순간 5 m 안 다른 로봇과 그 로봇의 fleet 대기 여부 (서로 대기인지 가른다)
               'others': [{'mid': o.mid, 'dist': round(math.hypot(o.pose[1] - rb.pose[1], o.pose[2] - rb.pose[2]), 2),
                           'fleet_pause': o.fleet_pause, 'fleet_sec': round(now - o.fleet_since, 1) if o.fleet_pause else 0.0,
                           'status': o.status}
                          for o in self.r.values() if o is not rb and o.pose and rb.pose
                          and math.hypot(o.pose[1] - rb.pose[1], o.pose[2] - rb.pose[2]) < 5.0]}
        if self.a.replay:
            print(json.dumps(rec, ensure_ascii=False))
            return
        self.log.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self.log.flush()
        if cmd == 'burst':
            threading.Thread(target=self.burst, args=(rb.mid, int(arg)), daemon=True).start()
        else:
            self.opcmd(rb.mid, 'stop' if cmd == 'stop' else f'pause {arg}')

    def opcmd(self, mid, text):
        f = os.path.join(self.d, f'opcmd_{mid}')
        tmp = f + '.tmp'
        with open(tmp, 'w') as fh:
            fh.write(text + '\n')
        os.replace(tmp, f)

    def burst(self, mid, n):
        for _ in range(n):
            self.opcmd(mid, 'pause 1')
            time.sleep(2.0)

    # ---------- 실행 ----------
    def run_live(self):
        relay = os.path.join(self.d, 'relay.log')
        while not os.path.exists(relay):
            time.sleep(2)
        self.log = open(os.path.join(self.d, 'op_edge.jsonl'), 'a')
        t0 = time.time() + self.a.start_after
        print(f'[op_edge] relay 확인, {self.a.start_after:.0f} s 뒤 시작. 교차로 {len(self.js)}곳', flush=True)
        while True:
            now = time.time()
            self.read_poses()
            for rb in self.r.values():
                for e in self.read_jsonl(rb):
                    self.apply(rb, e)
            if now >= t0:
                self.tick(now)
            if os.path.exists(os.path.join(self.d, 'op_edge.stop')) or now > t0 + self.a.max_sec:
                break
            time.sleep(0.2)

    def run_replay(self):
        # 끝난 판을 0.5 s 간격으로 되짚는다 (T2 는 파일 시각이 하나뿐이라 뺀다)
        ts = []
        for rb in self.r.values():
            f = os.path.join(self.d, f'r{rb.mid}.jsonl')
            with open(f) as fh:
                first = json.loads(fh.readline())['t']
                ts.append(first)
        self.day = datetime.date.fromtimestamp(min(ts))
        t = min(ts) + self.a.start_after
        end = max(os.path.getmtime(os.path.join(self.d, f'r{m}.jsonl')) for m in self.r)
        while t < end:
            self.read_poses(upto=t)
            for rb in self.r.values():
                for e in self.read_jsonl(rb, upto=t):
                    self.apply(rb, e)
            self.tick(t)
            t += 0.5
        print(json.dumps({'counts': self.count}, ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--mids', default='1,2,3,4,5')
    ap.add_argument('--spec', default='grid34')
    ap.add_argument('--cooldown', type=float, default=180.0)
    ap.add_argument('--max-hold', type=int, default=2)
    ap.add_argument('--start-after', type=float, default=120.0)
    ap.add_argument('--replay', action='store_true')
    ap.add_argument('--max-sec', type=float, default=2400.0, help='시작 뒤 이만큼 지나면 끝낸다 (40 분 판)')
    ap.add_argument('--triggers', default='', help='[10-01] 쓸 트리거만 (예: T6). 비우면 전부')
    ap.add_argument('--t6-after', type=float, default=5.0, help='[10-01] T6: fleet 대기가 이만큼 이어지면')
    ap.add_argument('--t6-hold', type=float, default=60.0, help='[10-01] T6: 관제 pause 길이 (D4 = 400)')
    a = ap.parse_args()
    a.triggers = {t for t in a.triggers.split(",") if t}   # [10-01 D4]
    a.mids = [int(x) for x in a.mids.split(',')]
    d = Driver(a)
    d.run_replay() if a.replay else d.run_live()


if __name__ == '__main__':
    main()
