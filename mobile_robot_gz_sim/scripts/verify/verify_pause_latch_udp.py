#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""관제 RESUME 없이 pause 가 남은 채 다음 move 가 오는 상황을 관제 경로(UDP)로 검증한다.

배경
----
controller_server 의 `pause_flag_` 는 `/nav_pause_flag` 콜백에서만 쓰이고
(controller_server.cpp:709 가 유일한 쓰기) goal 시작/종료/취소 어디서도 초기화되지
않는다. false 를 내보내는 곳은 관제 RESUME 하나뿐이었다. BT 의 InitSequence 가
goal 마다 내보내는 것은 `/controller_pause_flag` 로 **토픽이 다르다**.

따라서  PAUSE -> STOP(취소) -> 새 MOVE  순서에서 RESUME 이 빠지면 컨트롤러가
computeControl 의 pause 분기에 걸려 0 속도만 계속 발행한다.

  [수정 전] 새 move 는 goal 은 수락되지만 로봇이 한 발도 못 나간다.
  [수정 후] navigation_manager 가 send_goal_async 직전에 /nav_pause_flag=false 를
           발행하므로 정상 주행한다.

`/nav_pause_flag` 는 TRANSIENT_LOCAL 이라 그 false 가 래치를 덮어쓴다. 즉 이후
controller_server 가 재기동해도 옛 pause 로 되살아나지 않는다 -> Q3 에서 확인한다.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import (Fleet, MSG_DRIVING_PAUSE, MSG_DRIVING_RESUME,
                               MSG_DRIVING_STOP, log)   # noqa: E402

res = []


def check(name, ok, detail=''):
    res.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))


def wait_for(fl, pred, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        s = fl.snap()
        if s is not None and pred(s):
            return True
        time.sleep(0.05)
    return False


def travel(fl, seconds, seq=None):
    """seconds 동안 distance_remaining 이 얼마나 줄었는지.

    [주의] fl.snap() 은 마지막으로 받은 STATUS 를 돌려준다(stale snapshot).
    stamp 가 바뀐 것만 세고, seq 를 주면 그 seq 의 샘플만 본다.
    """
    d0 = d1 = None
    n = drv = 0
    last = None
    t0 = time.time()
    while time.time() - t0 < seconds:
        s = fl.snap()
        if s is not None and s.stamp != last and (seq is None or s.seq == seq):
            last = s.stamp
            if d0 is None:
                d0 = s.dist
            d1 = s.dist
            n += 1
            drv += int(s.driving)
        time.sleep(0.02)
    moved = (d0 - d1) if (d0 is not None and d1 is not None) else 0.0
    return moved, n, drv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--domain', type=int, default=88)
    ap.add_argument('--tag', default='')
    args = ap.parse_args()

    fl = Fleet()
    fl.start()
    if not wait_for(fl, lambda s: True, 30.0):
        print('FATAL: STATUS 수신 실패')
        return 2

    # 앞선 goal 이 남아 있으면 "Overlapping move_command" 로 흐름이 달라진다. 비운다.
    for _ in range(3):
        fl.send_u8(MSG_DRIVING_STOP, 250)
        time.sleep(0.6)
    time.sleep(4.0)
    # 이 시험은 "pause 가 남아 있는 상태" 를 만드는 것이 목적이므로, 시작 시점에는
    # 반대로 pause 가 확실히 풀려 있어야 한다.
    fl.send_u8(MSG_DRIVING_RESUME, 249)
    time.sleep(1.5)
    log(f'  준비 완료{(" [" + args.tag + "]") if args.tag else ""}')

    print('\n=== 1단계. 주행 -> PAUSE -> STOP (RESUME 없음) ===')
    fl.send_move(201, [(*args.goal, 180.0)])
    if not wait_for(fl, lambda s: s.seq == 201 and s.driving, 60.0):
        check('주행 시작', False)
        return 1
    check('주행 시작', True)
    wait_for(fl, lambda s: s.seq == 201 and s.dist > 0.5, 30.0)
    time.sleep(2.0)
    mv, n, drv = travel(fl, 5.0, seq=201)
    check('PAUSE 전에 실제로 전진 중', mv > 0.3, f'{mv:.2f} m')

    fl.send_u8(MSG_DRIVING_PAUSE, 201)
    log('  DRIVING_PAUSE 전송')
    time.sleep(3.0)
    mvp, _, _ = travel(fl, 5.0, seq=201)
    check('PAUSE 로 전진이 멈춤', abs(mvp) < 0.10, f'{mvp:.3f} m')

    # [주의] 래치 값은 여기서 못 읽는다. 이 스크립트는 관제 대역(netns fleet)에서
    # 도는데 그 안에는 domain 88 의 DDS 가 보이지 않는다. 래치 관측은 호스트 쪽의
    # nav_pause_flag_recorder.py 가 같은 시간대에 기록한다.

    fl.send_u8(MSG_DRIVING_STOP, 201)
    log('  DRIVING_STOP 전송 (RESUME 은 일부러 보내지 않는다)')
    time.sleep(4.0)

    print('\n=== 2단계. RESUME 없이 새 MOVE ===')
    fl.send_move(202, [(*args.home, 0.0)])
    accepted = wait_for(fl, lambda s: s.seq == 202, 60.0)
    check('새 move 의 seq 가 관제로 보고됨', accepted)

    # 경로가 잡히길 기다린 뒤 실제 이동량을 본다.
    wait_for(fl, lambda s: s.seq == 202 and s.dist > 0.5, 40.0)
    time.sleep(2.0)
    mv2, n2, drv2 = travel(fl, 12.0, seq=202)
    check('*** 핵심: RESUME 없이도 새 move 가 실제로 주행한다 ***',
          mv2 > 0.3, f'{mv2:.3f} m 진행 (샘플 {n2}, driving {drv2}/{n2})')

    arrived = wait_for(fl, lambda s: s.seq == 202 and s.reached, 180.0)
    check('새 move 가 목표 도착', arrived)

    print('\n=== 3단계. 회귀: PAUSE/RESUME 은 그대로 동작해야 한다 ===')
    fl.send_move(203, [(*args.goal, 180.0)])
    if wait_for(fl, lambda s: s.seq == 203 and s.driving, 60.0):
        wait_for(fl, lambda s: s.seq == 203 and s.dist > 0.5, 30.0)
        time.sleep(2.0)
        fl.send_u8(MSG_DRIVING_PAUSE, 203)
        time.sleep(3.0)
        mv3, _, _ = travel(fl, 5.0, seq=203)
        check('회귀: PAUSE 가 여전히 로봇을 세운다', abs(mv3) < 0.10, f'{mv3:.3f} m')
        fl.send_u8(MSG_DRIVING_RESUME, 203)
        time.sleep(3.0)
        mv4, _, _ = travel(fl, 8.0, seq=203)
        check('회귀: RESUME 으로 전진 재개', mv4 > 0.3, f'{mv4:.3f} m')
    else:
        check('회귀 주행 시작', False)

    fl.send_u8(MSG_DRIVING_STOP, 203)
    time.sleep(2.0)
    fl.send_u8(MSG_DRIVING_RESUME, 248)      # 다음 시험을 위해 깨끗이
    time.sleep(1.0)
    fl.send_move(204, [(*args.home, 0.0)])
    wait_for(fl, lambda s: s.seq == 204 and s.reached, 200.0)

    fl.stop = True
    nf = sum(1 for _, ok, _ in res if not ok)
    print('\n' + '=' * 62)
    tag = f' [{args.tag}]' if args.tag else ''
    print(f'pause 래치 (관제 서버 경로){tag}: {len(res)-nf}/{len(res)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
