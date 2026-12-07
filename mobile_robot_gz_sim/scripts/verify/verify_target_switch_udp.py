#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""S5 — 잠금 대상 변경 시 재평가를 관제 경로(UDP)로 검증한다.

경로 한가운데에 이웃을 세워 fleet_decision 이 시퀀스를 잠그게 한 뒤,
**충돌이 끊기지 않도록** 같은 자리에서 이웃 ID 만 바꾼다.

  1단계  ID 1 (my_id=2 보다 작음)  -> 내가 양보 -> TYPE_9  · 150초
  2단계  ID 3 (my_id=2 보다 큼)    -> 상대가 양보 -> TYPE_10 ·   2초

기대 (수정 후):
  - 스택 로그에 `잠금 대상 변경 1 -> 3. 재평가: WAIT_OHTHER_AMR -> WAIT_DETECT_AMR`
  - 전환 후 수 초 안에 resume. 150초를 끝까지 세지 않는다
  - pause(True) 재발행 없음 (진동하지 않는다)

변경 전이라면 사라진 ID 1 기준 150초를 끝까지 센다.

    sudo -E ip netns exec fleet python3 verify_target_switch_udp.py
"""
import argparse
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import Fleet, MSG_DRIVING_STOP, log            # noqa: E402
from verify_fleet_neighbor_udp import (Injector, neighbor_packet,     # noqa: E402
                                       wait_for, observe)

STATUS_MOVING = 3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--neighbor', nargs=2, type=float, default=[-4.0, 0.0])
    ap.add_argument('--first-id', type=int, default=1, help='낮은 ID (내가 양보)')
    ap.add_argument('--second-id', type=int, default=3, help='높은 ID (상대가 양보)')
    ap.add_argument('--switch-at', type=float, default=8.0,
                    help='잠금 후 몇 초에 대상을 바꿀지')
    ap.add_argument('--budget', type=float, default=100.0)
    ap.add_argument('--settle', type=float, default=6.0,
                    help='주입 전에 주행시킬 시간 (경로 확정용)')
    ap.add_argument('--origin', nargs=2, type=float,
                    default=[-13.314467, -8.237445])
    ap.add_argument('--resolution', type=float, default=0.05)
    a = ap.parse_args()

    fl = Fleet()
    fl.start()
    time.sleep(2.0)

    log('홈 복귀')
    fl.send_move(200, [(*a.home, 0.0)])
    wait_for(fl, lambda s: s.seq == 200 and s.reached, 180.0)
    time.sleep(2.0)

    log(f'목표 전송 {a.goal}')
    fl.send_move(201, [(*a.goal, 0.0)])
    if not wait_for(fl, lambda s: s.seq == 201 and s.driving, 60.0):
        log('주행 시작 실패'); fl.stop = True; return 1

    # [중요] 이웃을 경로 계획 '전'에 넣으면 플래너가 처음부터 피해 가서
    # 충돌 자체가 생기지 않는다. 로봇이 그 경로에 확실히 올라탄 뒤에 넣는다.
    # (verify_fleet_neighbor_udp.py 도 4초 기준 주행 후에 주입한다)
    log(f'  경로에 올라탈 때까지 {a.settle:.0f}초 주행')
    time.sleep(a.settle)

    nx, ny = a.neighbor
    traj = [(nx + 0.3 * k, ny, 0) for k in range(6)]

    pkt1, _, _ = neighbor_packet(a.first_id, nx, ny, 0, a.origin, a.resolution,
                                 traj=traj, status=STATUS_MOVING)
    pkt2, _, _ = neighbor_packet(a.second_id, nx, ny, 0, a.origin, a.resolution,
                                 traj=traj, status=STATUS_MOVING)

    inj = Injector(fl, pkt1, hz=10.0)
    inj.start()
    log(f'1단계: 이웃 ID {a.first_id} 주입 (낮은 ID -> 내가 양보)')
    t_lock = time.time()

    # 로봇이 멈출 때까지 기다린다. 안 멈추면 이 시험은 성립하지 않는다.
    stopped = wait_for(fl, lambda s: s.pause, 30.0)
    log(f'  pause 비트: {"섬" if stopped else "안 섬"} (+{time.time()-t_lock:.1f}s)')
    if not stopped:
        inj.stop = True
        print()
        print('  [SKIP] 이웃이 경로를 막지 못해 시퀀스가 잠기지 않았다. '
              '판정 불가 (--settle 을 늘리거나 --neighbor 위치를 조정할 것)')
        fl.send_u8(MSG_DRIVING_STOP, 201)
        time.sleep(2.0)
        fl.stop = True
        return 2

    time.sleep(max(0.0, a.switch_at - (time.time() - t_lock)))
    inj.pkt = pkt2                      # 같은 자리, ID 만 교체 (끊김 없음)
    t_switch = time.time()
    log(f'2단계: 대상 전환 {a.first_id} -> {a.second_id} '
        f'(+{t_switch-t_lock:.1f}s, 충돌 끊김 없음)')

    # 재개(= pause 비트 내려감)까지 잰다
    resumed = wait_for(fl, lambda s: not s.pause, a.budget)
    dt_switch = time.time() - t_switch
    dt_lock = time.time() - t_lock
    inj.stop = True
    log(f'  이웃 패킷 {inj.sent}개 전송, 주입 중단')

    print()
    print('=' * 62)
    if not resumed:
        print(f'  [NG] {a.budget:.0f}초 안에 재개되지 않음 '
              f'(잠금 후 {dt_lock:.1f}s)')
        ok = False
    else:
        print(f'  전환 후 {dt_switch:.1f}s 에 재개  (잠금 후 {dt_lock:.1f}s)')
        print(f'    재평가했다면  : 전환 후 ~3.5s (2초 대기 + 1.5초 안정화)')
        print(f'    묵은 결정이라면: 잠금 후 ~150s')
        ok = dt_switch < 30.0 and dt_lock < 100.0
        print(f'  [{"OK" if ok else "NG"}] 대상 변경이 재평가되었다')
    print('=' * 62)

    fl.send_u8(MSG_DRIVING_STOP, 201)
    time.sleep(3.0)
    fl.send_move(202, [(*a.home, 0.0)])
    wait_for(fl, lambda s: s.seq == 202 and s.reached, 180.0)
    fl.stop = True
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
