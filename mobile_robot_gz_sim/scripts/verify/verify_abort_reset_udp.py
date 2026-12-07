#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""abort / reset 수정을 **관제 서버 관점에서** 검증한다.

verify_abort_reset.py 는 ROS 토픽(/move_command, /reset_command,
/ros2_nav2_monitoring_data)을 직접 쓴다. 이 스크립트는 같은 시나리오를
winros_bridge 의 UDP 프로토콜로 수행한다. 즉 현장 관제 서버가 실제로 보는 값
(STATUS 패킷의 abort/driving 비트)으로 판정한다.

  U1. 도달 불가 목표 -> STATUS 의 abort 비트가 선다
  U2. DRIVING_RESET 후 abort 비트가 계속 0 으로 남는다      (수정의 효과)
  U3. 주행 중 DRIVING_RESET 이 와도 driving 비트가 유지된다 (회귀 방지)

실행 (network namespace 안에서):
  sudo ip netns exec fleet python3 verify_abort_reset_udp.py
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import (Fleet, MSG_DRIVING_STOP, log)   # noqa: E402

res = []


def check(name, ok, detail=''):
    res.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))


def sample(fl, seconds, field):
    """seconds 동안 STATUS 를 모아 (해당 필드가 True 인 횟수, 총 샘플수)."""
    seen = []
    t0 = time.time()
    last = None
    while time.time() - t0 < seconds:
        s = fl.snap()
        if s is not None and s.stamp != last:
            last = s.stamp
            seen.append(getattr(s, field))
        time.sleep(0.02)
    return sum(1 for v in seen if v), len(seen)


def wait_for(fl, pred, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        s = fl.snap()
        if s is not None and pred(s):
            return True
        time.sleep(0.05)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bad-goal', nargs=2, type=float, default=[100.0, 100.0])
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--abort-timeout', type=float, default=240.0)
    args = ap.parse_args()

    fl = Fleet()
    fl.start()
    if not wait_for(fl, lambda s: True, 30.0):
        print('FATAL: STATUS 수신 실패 (winros_bridge 확인)')
        return 2
    log('STATUS 수신 확인')

    # 앞선 goal 이 남아 있으면 navigation_manager 가 "Overlapping move_command" 로
    # 새 명령을 버린다. 시험 시작 전에 확실히 비운다.
    for i in range(3):
        fl.send_u8(MSG_DRIVING_STOP, 250)
        time.sleep(0.6)
    time.sleep(4.0)
    log('  기존 goal 정리 완료')

    print('\n=== U1/U2. 실제 abort -> DRIVING_RESET ===')
    fl.send_move(91, [(*args.bad_goal, 0.0)])
    got = wait_for(fl, lambda s: s.seq == 91 and s.abort, args.abort_timeout)
    check('U1: 도달 불가 목표로 STATUS.abort 비트가 섬', got)

    if got:
        time.sleep(1.0)
        fl.send_reset()
        log('  DRIVING_RESET 전송')
        time.sleep(0.5)
        n_true, n = sample(fl, 6.0, 'abort')
        check(f'U2: reset 후 6초간 abort 비트가 계속 0 (샘플 {n})',
              n > 20 and n_true == 0, f'abort=1 인 샘플 {n_true}')

    fl.send_u8(MSG_DRIVING_STOP, 91)
    time.sleep(3.0)

    print('\n=== U3. 주행 중 DRIVING_RESET ===')
    fl.send_move(92, [(*args.goal, 180.0)])
    started = wait_for(fl, lambda s: s.seq == 92 and s.driving, 60.0)
    check('U3: 주행 시작', started)
    if started:
        time.sleep(5.0)
        fl.send_reset()
        log('  주행 중 DRIVING_RESET 전송')
        time.sleep(0.5)
        n_true, n = sample(fl, 6.0, 'driving')
        check(f'U3: reset 후에도 driving 비트 유지 (샘플 {n})',
              n > 20 and n_true > n * 0.9,
              f'driving=1 인 샘플 {n_true}/{n}')

    fl.send_u8(MSG_DRIVING_STOP, 92)
    time.sleep(3.0)
    fl.send_move(93, [(*args.home, 0.0)])
    wait_for(fl, lambda s: s.seq == 93 and s.reached, 180.0)

    fl.stop = True
    nf = sum(1 for _, ok, _ in res if not ok)
    print('\n' + '=' * 60)
    print(f'abort/reset (관제 서버 경로): {len(res)-nf}/{len(res)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
