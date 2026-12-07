#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 H1 단위 확인] 가짜 winros_bridge — relay(fleet_relay_server.py) 의 관제 운영 흉내를 ROS 없이 시험한다.

로봇마다 UDP 포트 3개(base, base+1, base+2)를 root netns 에서 연다. relay 는 실제 하네스처럼 netns fleet 에서 돈다.
단순 운동 모델: 목표를 향해 1.0 m/s 직진 → 도착하면 목표 yaw 로 90°/s 회전 → 다음 목표.
  PAUSE(8017) = 제자리 정지(pause 비트), RESUME(8018) = 재개, STOP(8019) = 취소, RESET(8039) = 초기화.
받은 명령은 모두 --log 에 JSON 한 줄씩 남긴다(시각·로봇·종류·seq·자세). 판정은 test_relay_ops.py 가 한다.
"""
import argparse
import json
import math
import socket
import struct
import threading
import time

HDR = b'99AMR001'
M_ONLINE, M_STATUS, M_PATH_REQ, M_PATH_REPLY = 7777, 8000, 8035, 8036
M_MOVE, M_PAUSE, M_RESUME, M_STOP, M_RESET, M_NEIGHBOR = 8015, 8017, 8018, 8019, 8039, 8034
GOAL_STRIDE = 32
V_LIN, W_ANG = 1.0, math.radians(90.0)
MIN_GOAL_SEC = 1.2           # [10-02] 발송(seq 보고) 뒤 완료까지 최소 시간 — 상태 보고 1 Hz 를 한 번은 거친다


class FakeRobot:
    def __init__(self, spec, logf, lock):
        self.mid = spec['mid']
        self.name = spec['name']
        b = spec['base_port']
        self.p_online, self.p_general, self.p_stcon = b, b + 1, b + 2
        self.x, self.y, self.th = spec['x'], spec['y'], math.radians(spec['yaw'])
        self.seq = 0                # 보고 seq (ros_nav_cmd_seq_num)
        self.cmd_seq = 0            # [10-02] 마지막 받은 명령 seq (_nav2_cmd_data.cmd_seq_num) — move 는 발송(대기 끝) 때 보고
        self.goals = []
        self.idx = 0
        self.mode = 'idle'          # idle | wait | drive | done | canceled
        self.wait_until = 0.0
        self.pause = False
        self.fleet_window = None        # (t0, t1) epoch — 이 동안 fleet 조정 pause 흉내 (pause 비트 + 정지)
        self.lock = threading.Lock()
        self.logf, self.loglock = logf, lock
        self.peer = None
        self.socks = {}
        for p in (self.p_online, self.p_general, self.p_stcon):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(('0.0.0.0', p))
            s.settimeout(0.2)
            self.socks[p] = s
        self.stop_flag = False

    def log(self, kind, **kw):
        rec = dict(t=round(time.time(), 3), mid=self.mid, kind=kind, x=round(self.x, 3), y=round(self.y, 3),
                   yaw=round(math.degrees(self.th), 1), mode=self.mode, pause=self.pause, **kw)
        with self.loglock:
            self.logf.write(json.dumps(rec) + '\n')
            self.logf.flush()

    def fleet_paused(self):
        w = self.fleet_window
        return w is not None and w[0] <= time.time() <= w[1] and self.mode == 'drive'

    def reply(self, port, mid, body):
        if self.peer is None:
            return
        self.socks[port].sendto(HDR + struct.pack('<H', mid) + body, (self.peer, port))

    def status_body(self):
        b = bytearray(60)
        a = c = 0
        with self.lock:
            if self.mode in ('wait', 'drive'):
                a |= 0x01
            if self.mode == 'drive':
                a |= 0x02
            # 실제 navigation_manager 처럼 관제 pause 는 pause 비트(ros_nav_pause)를 켜지 않는다 (fleet 조정 pause 전용)
            if self.fleet_paused():
                a |= 0x08                    # fleet 조정 pause 흉내 (--fleet-pause 창)
            if self.mode == 'done':
                a |= 0x40
            nxt = self.idx + 2 if self.mode in ('drive', 'done') else 0
            struct.pack_into('<II', b, 36, self.idx + 1, nxt)
            dist = 0.0
            if self.mode == 'drive' and self.idx < len(self.goals):
                gx, gy, _ = self.goals[self.idx]
                dist = math.hypot(gx - self.x, gy - self.y)
            struct.pack_into('<f', b, 44, dist)
            struct.pack_into('<H', b, 48, len(self.goals))
            b[50] = self.seq & 0xFF
        b[34], b[35] = a, c
        return bytes(b)

    def rx(self, port):
        s = self.socks[port]
        while not self.stop_flag:
            try:
                data, addr = s.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(data) < 10:
                continue
            self.peer = addr[0]
            mid = struct.unpack_from('<H', data, 8)[0]
            body = data[10:]
            if mid == M_ONLINE:
                self.reply(self.p_online, M_ONLINE, bytes(1) + struct.pack('<ddd', self.x, self.y, self.th))
            elif mid == M_STATUS:
                self.reply(self.p_stcon, M_STATUS, self.status_body())
            elif mid == M_PATH_REQ:
                self.reply(self.p_general, M_PATH_REPLY, struct.pack('<II', 4, 0))
            elif mid == M_MOVE:
                (n,) = struct.unpack_from('<I', body, 0)
                seq = body[4]
                goals = []
                for i in range(n):
                    x, y, yaw, _f, _t = struct.unpack_from('<dddII', body, 5 + i * GOAL_STRIDE)
                    goals.append((x, y, yaw))
                with self.lock:
                    # [10-02] 현장 navigation_manager 처럼 새 move 의 seq 는 Nav2 수락(대기 끝) 때 보고한다 (_move_response_callback)
                    self.cmd_seq, self.goals, self.idx = seq, goals, 0
                    self.mode, self.wait_until = 'wait', time.time() + 1.0
                    # 현장 cmd_node B2: 대기 중 pause 는 보류 — 새 명령은 보류 pause 를 버린다
                    self.pause = False
                self.log('move', seq=seq, n=n, goals=[[round(g[0], 2), round(g[1], 2), round(math.degrees(g[2]), 1)] for g in goals])
            elif mid in (M_PAUSE, M_RESUME, M_STOP):
                seq = body[0] if body else -1
                with self.lock:
                    if seq >= 0:             # [10-02] navigation_manager 는 pause·resume·stop 의 seq 를 곧바로 보고한다
                        self.cmd_seq = self.seq = seq
                    if mid == M_PAUSE:
                        self.pause = True
                    elif mid == M_RESUME:
                        self.pause = False
                    else:
                        if self.mode in ('wait', 'drive'):
                            self.mode = 'canceled'
                        self.pause = False
                self.log({M_PAUSE: 'pause', M_RESUME: 'resume', M_STOP: 'stop'}[mid], seq=seq)
            elif mid == M_RESET:
                with self.lock:
                    self.mode, self.pause = 'idle', False
                self.log('reset')
            elif mid == M_NEIGHBOR:
                pass

    def step(self, dt):
        with self.lock:
            if self.mode == 'wait' and time.time() >= self.wait_until:
                self.mode = 'drive'
                self.seq = self.cmd_seq
                self.drive_t0 = time.time()
            if self.mode != 'drive' or self.pause:
                return
            w = self.fleet_window
            if w is not None and w[0] <= time.time() <= w[1]:
                return
            gx, gy, gyaw = self.goals[self.idx]
            d = math.hypot(gx - self.x, gy - self.y)
            if d > 0.02:
                h = math.atan2(gy - self.y, gx - self.x)
                step = min(d, V_LIN * dt)
                self.x += step * math.cos(h)
                self.y += step * math.sin(h)
                return
            e = (gyaw - self.th + math.pi) % (2 * math.pi) - math.pi
            if abs(e) > math.radians(1.0):
                self.th += max(-W_ANG * dt, min(W_ANG * dt, e))
                return
            if self.idx + 1 >= len(self.goals) and time.time() - getattr(self, 'drive_t0', 0.0) < MIN_GOAL_SEC:
                return                       # [10-02] Nav2 는 제자리 goal 도 수락→SUCCEEDED 까지 최소 1 s 남짓 걸린다 (보고 주기 1 Hz)
            self.idx += 1
            if self.idx >= len(self.goals):
                self.idx = len(self.goals) - 1
                self.mode = 'done'

    def start(self):
        for p in self.socks:
            threading.Thread(target=self.rx, args=(p,), daemon=True).start()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--robots', required=True)
    ap.add_argument('--log', required=True)
    ap.add_argument('--duration', type=float, default=120.0)
    ap.add_argument('--fleet-pause', action='append', default=[], metavar='MID:T0:T1',
                    help='시작 후 T0~T1 초 동안 그 로봇에 fleet 조정 pause 흉내(STATUS pause 비트 + 정지)')
    a = ap.parse_args()
    cfg = json.load(open(a.robots))
    logf = open(a.log, 'w')
    lock = threading.Lock()
    robots = [FakeRobot(r, logf, lock) for r in cfg['robots']]
    t_start = time.time()
    for spec in a.fleet_pause:
        mid, t0, t1 = spec.split(':')
        for r in robots:
            if r.mid == int(mid):
                r.fleet_window = (t_start + float(t0), t_start + float(t1))
    for r in robots:
        r.start()
    t_end = time.time() + a.duration
    last = time.time()
    k = 0
    while time.time() < t_end:
        time.sleep(0.05)
        now = time.time()
        for r in robots:
            r.step(now - last)
        last = now
        k += 1
        if k % 5 == 0:                      # 0.25 s 마다 자세 기록 (변위 판정용)
            for r in robots:
                r.log('pose')
    for r in robots:
        r.stop_flag = True


if __name__ == '__main__':
    main()
