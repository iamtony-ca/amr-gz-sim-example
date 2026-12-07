#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""winros_bridge 의 move 직후 sleep_for(200ms) 가 STATUS 응답에 주는 영향 측정.

winros_bridge 의 runCommand 는 단일 스레드 executor 위의 UDP 수신 경로다.
거기서 200ms 자면 그 동안 STATUS 요청 응답과 이웃 데이터 처리가 같이 멈춘다.
관제는 STATUS 를 폴링하므로, move 를 보낸 직후 STATUS 간격이 벌어져야 한다.

관제 대역(netns)에서 STATUS 를 폴링하며 수신 간격을 재고,
move 명령 직후 구간과 평상시 구간을 비교한다.
"""
import os, sys, time, statistics, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import Fleet, WAYPOINTS, MSG_DRIVING_STOP, log

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0

fl = Fleet(); fl.start()
t0 = time.time()
while time.time() - t0 < 30 and fl.snap() is None:
    time.sleep(0.2)
if fl.snap() is None:
    print('FATAL: STATUS 없음'); sys.exit(2)

# STATUS 수신 간격을 계속 기록한다 (stamp 가 바뀐 것만)
gaps = []            # (수신시각, 직전 수신과의 간격)
move_times = []      # move 를 보낸 시각
last_stamp = None
last_rx = None

def sample():
    global last_stamp, last_rx
    s = fl.snap()
    if s is not None and s.stamp != last_stamp:
        now = time.time()
        if last_rx is not None:
            gaps.append((now, now - last_rx))
        last_rx = now
        last_stamp = s.stamp

log(f'측정 시작 ({DUR:.0f}초). move 를 주기적으로 보내며 STATUS 간격을 잰다.')
seq = 60
t_start = time.time()
next_move = t_start + 8.0
while time.time() - t_start < DUR:
    sample()
    if time.time() >= next_move:
        seq = 60 if seq >= 90 else seq + 1
        # 짧은 목표를 반복해서 move 만 자주 보낸다
        fl.send_move(seq, [WAYPOINTS['P1']])
        move_times.append(time.time())
        next_move = time.time() + 8.0
    time.sleep(0.01)

fl.stop = True

if len(gaps) < 20:
    print(f'표본 부족: {len(gaps)}'); sys.exit(1)

# move 직후 0.5초 안에 관측된 간격 vs 그 외
near, far = [], []
for t, g in gaps:
    if any(0 <= t - mt <= 0.5 for mt in move_times):
        near.append(g)
    else:
        far.append(g)

def stat(name, xs):
    if not xs:
        print(f'  {name}: 표본 없음'); return
    xs = sorted(xs)
    p95 = xs[int(len(xs)*0.95)] if len(xs) > 5 else xs[-1]
    print(f'  {name:<22} n={len(xs):<5} median={statistics.median(xs)*1000:6.1f}ms  '
          f'p95={p95*1000:6.1f}ms  max={max(xs)*1000:6.1f}ms')

print()
print(f'move 전송 {len(move_times)}회, STATUS 간격 표본 {len(gaps)}개')
stat('move 직후 0.5초', near)
stat('평상시', far)
print()
big = [g for _, g in gaps if g > 0.19]
print(f'  200ms 이상 벌어진 간격: {len(big)}건 / 전체 {len(gaps)}건 '
      f'({100.0*len(big)/len(gaps):.1f}%)')
if big:
    print(f'    그중 최대 {max(big)*1000:.0f}ms')
