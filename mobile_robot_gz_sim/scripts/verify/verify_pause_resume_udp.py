#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pause / resume / stop 을 관제 서버 경로(UDP)로 검증한다.

moduler28 -> moduler30 전환으로 실제 도는 트리가 바뀌었고, pause 경로는 롱런이
타지 않는다. robot_status_manager 가 매칭하는 `WaitUntilUnpausedAndClear` /
`CancelControl` 노드도 이 경로에서만 RUNNING 이 된다.

판정은 STATUS 패킷만으로 한다 (관제 서버가 실제로 보는 값):
  - 정지 여부는 `distance_remaining` 이 더 이상 줄지 않는 것으로 본다.
    (`/cmd_vel` 은 정지 시 아예 발행이 끊겨서 "샘플 0" 이 되므로 판정 근거로 부적절)
  - `pause` 비트, `driving` 비트도 같이 본다.

  Q1. 주행 중 DRIVING_PAUSE -> 거리 감소가 멈춘다
  Q2. DRIVING_RESUME       -> 거리 감소가 재개되고 목표에 도착한다
  Q3. 주행 중 DRIVING_STOP  -> 거리 감소가 멈추고 driving 비트가 내려간다
"""
import argparse
import os
import statistics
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


def travel(fl, seconds):
    """seconds 동안 distance_remaining 이 얼마나 줄었는지 + 플래그 통계."""
    d0 = None
    d1 = None
    flags = {'pause': 0, 'driving': 0, 'n': 0}
    last = None
    t0 = time.time()
    while time.time() - t0 < seconds:
        s = fl.snap()
        if s is not None and s.stamp != last:
            last = s.stamp
            if d0 is None:
                d0 = s.dist
            d1 = s.dist
            flags['n'] += 1
            flags['pause'] += int(s.pause)
            flags['driving'] += int(s.driving)
        time.sleep(0.02)
    moved = (d0 - d1) if (d0 is not None and d1 is not None) else 0.0
    return moved, flags


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    args = ap.parse_args()

    fl = Fleet()
    fl.start()
    if not wait_for(fl, lambda s: True, 30.0):
        print('FATAL: STATUS 수신 실패')
        return 2

    # 앞선 goal 이 남아 있으면 navigation_manager 가 "Overlapping move_command" 로
    # 새 명령을 버린다. 시험 시작 전에 확실히 비운다.
    for i in range(3):
        fl.send_u8(MSG_DRIVING_STOP, 250)
        time.sleep(0.6)
    time.sleep(4.0)
    log('  기존 goal 정리 완료')

    print('\n=== Q1/Q2. pause -> resume ===')
    fl.send_move(101, [(*args.goal, 180.0)])
    started = wait_for(fl, lambda s: s.seq == 101 and s.driving, 60.0)
    check('주행 시작', started)
    if not started:
        return 1

    # [주의] 목표 수락 직후 distance_remaining 은 0.00 으로 시작했다가 경로가 나오면
    # 전체 길이로 "점프" 한다. 그 구간을 기준 측정에 넣으면 거리가 늘어난 것으로 보인다.
    # 경로가 잡히고 값이 줄기 시작한 뒤에 측정한다.
    wait_for(fl, lambda s: s.seq == 101 and s.dist > 0.5, 30.0)
    time.sleep(2.0)
    moved, f = travel(fl, 5.0)
    log(f'  기준: 5초간 {moved:.2f} m 진행 (driving {f["driving"]}/{f["n"]})')
    check('pause 전에 실제로 전진 중', moved > 0.3, f'{moved:.2f} m')

    fl.send_u8(MSG_DRIVING_PAUSE, 101)
    log('  DRIVING_PAUSE 전송')
    time.sleep(3.0)                     # 감속 시간
    moved_p, fp = travel(fl, 6.0)
    check('Q1: pause 후 전진이 멈춤', abs(moved_p) < 0.10,
          f'{moved_p:.3f} m (pause비트 {fp["pause"]}/{fp["n"]}, driving {fp["driving"]}/{fp["n"]})')
    # [기존 사항] 관제가 건 pause 는 STATUS 의 pause 비트를 세우지 않는다.
    # navigation_manager 는 nav_pause_flag 로 controller_server 를 세우고(정지는 됨),
    # ros_nav_pause 는 /controller_pause_flag 에서 오는데 그건 fleet_decision_node
    # (다중로봇 조정)만 발행한다. moduler28/29/30 모두 동일하므로 BT 변경과 무관.
    log(f'  [참고] 관제 pause 중 STATUS.pause 비트: {fp["pause"]}/{fp["n"]} '
        f'(0 이면 서버는 자기 pause 가 먹혔는지 상태로 확인할 수 없다)')

    fl.send_u8(MSG_DRIVING_RESUME, 101)
    log('  DRIVING_RESUME 전송')
    time.sleep(3.0)
    moved_r, fr = travel(fl, 8.0)
    check('Q2: resume 후 전진 재개', moved_r > 0.3,
          f'{moved_r:.3f} m (driving {fr["driving"]}/{fr["n"]})')
    check('Q2: resume 후 목표 도착',
          wait_for(fl, lambda s: s.seq == 101 and s.reached, 180.0))

    print('\n=== Q3. 주행 중 stop ===')
    fl.send_move(102, [(*args.home, 0.0)])
    started = wait_for(fl, lambda s: s.seq == 102 and s.driving, 60.0)
    check('복귀 주행 시작', started)
    if started:
        travel(fl, 5.0)
        fl.send_u8(MSG_DRIVING_STOP, 102)
        log('  DRIVING_STOP 전송')
        time.sleep(3.0)
        moved_s, fs = travel(fl, 6.0)
        check('Q3: stop 후 전진이 멈춤', abs(moved_s) < 0.10, f'{moved_s:.3f} m')
        check('Q3: stop 후 driving 비트 내려감', fs['driving'] < fs['n'] * 0.1,
              f'driving {fs["driving"]}/{fs["n"]}')

    fl.send_move(103, [(*args.home, 0.0)])
    wait_for(fl, lambda s: s.seq == 103 and s.reached, 180.0)

    fl.stop = True
    nf = sum(1 for _, ok, _ in res if not ok)
    print('\n' + '=' * 60)
    print(f'pause/resume/stop (관제 서버 경로): {len(res)-nf}/{len(res)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
