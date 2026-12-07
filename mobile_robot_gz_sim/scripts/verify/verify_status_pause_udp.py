#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""관제 pause 가 /robot_status 에 반영되는지 관제 경로(UDP)로 검증한다.

[주의] STATUS 의 cmd_seq 는 byte50 = **1바이트**다. seq 를 255 초과로 주면
돌아오는 값이 잘려서 `s.seq == seq` 가 영원히 성립하지 않는다.

배경
----
robot_status_manager 는 PAUSED 를 BT 노드 이름으로만 판정해 왔다
(`WaitUntilUnpausedAndClear` RUNNING, `CancelControl` in running_nodes).
그 두 노드는 moduler31 의 `PauseBranch` 안에만 있고, 그 브랜치의 진입 조건은
`/controller_pause_flag` -- fleet_decision(다중로봇 조정) 전용 토픽이다.

관제 PAUSE 는 `/nav_pause_flag` 로 controller_server 를 직접 세운다. BT 는
PauseBranch 를 타지 않으므로 `FollowPath_Main` 이 RUNNING 인 채로 남고, 로봇이
실제로 서 있는데도 상태는 DRIVING 으로 보고됐다.

  [수정 전] 관제 pause 중 /robot_status = DRIVING
  [수정 후] 관제 pause 중 /robot_status = PAUSED, resume 하면 DRIVING 복귀

회귀 항목
--------
가장 위험한 것은 **READY 를 덮어쓰면 안 된다**는 점이다. navigation_manager 의
`_run_move` 는 목표 점유 대기에서 `robot_status == "READY"` 를 기다리는데,
'PAUSE -> STOP -> 새 MOVE' 순서에서는 그 대기 구간에 nav_pause_flag 가 아직
true 다. READY 까지 PAUSED 로 덮으면 그 대기가 영영 안 풀린다(= 새로운 정지).
Q4 가 정확히 그 순서를 태운다.

판정
----
로봇 상태는 호스트 쪽 `robot_status_probe.py` 기록으로, 실제 정지/주행은 관제가
받는 STATUS 의 `distance_remaining` 감소량으로 각각 본다.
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
    """[주의] fl.snap() 은 마지막 수신분을 돌려준다. stamp 가 바뀐 것만 센다."""
    d0 = d1 = None
    n = 0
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
        time.sleep(0.02)
    return ((d0 - d1) if (d0 is not None and d1 is not None) else 0.0), n


def mark(tag):
    """호스트 쪽 상태 기록과 맞추기 위한 구간 표시."""
    print(f'@@MARK {time.time():.3f} {tag}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--tag', default='')
    args = ap.parse_args()

    fl = Fleet()
    fl.start()
    if not wait_for(fl, lambda s: True, 30.0):
        print('FATAL: STATUS 수신 실패')
        return 2

    for _ in range(3):
        fl.send_u8(MSG_DRIVING_STOP, 250)
        time.sleep(0.6)
    time.sleep(4.0)
    fl.send_u8(MSG_DRIVING_RESUME, 249)      # pause 가 안 걸린 상태에서 시작
    time.sleep(1.5)

    # [주의] 앞선 회차의 도착 지점이 그대로 남아 있으면, 같은 좌표로 move 를 보냈을 때
    # 즉시 SUCCEEDED 로 끝나 측정 구간이 통째로 사라진다(실측: 주행 0.00 m).
    # 시험 전에 반드시 출발점으로 되돌린다.
    log('  출발점으로 복귀 중...')
    fl.send_move(40, [(*args.home, 0.0)])
    if not wait_for(fl, lambda s: s.seq == 40 and s.reached, 200.0):
        log('  경고: 복귀 미완료 - 그대로 진행한다')
    time.sleep(3.0)
    log(f'  준비 완료{(" [" + args.tag + "]") if args.tag else ""}')

    # ================================================================
    print('\n=== Q1/Q2. 주행 중 관제 PAUSE -> 상태가 PAUSED 인가 ===')
    fl.send_move(41, [(*args.goal, 180.0)])
    if not wait_for(fl, lambda s: s.seq == 41 and s.driving, 60.0):
        check('주행 시작', False)
        return 1
    check('주행 시작', True)
    wait_for(fl, lambda s: s.seq == 41 and s.dist > 0.5, 30.0)
    time.sleep(2.0)
    mark('DRIVING_WINDOW_BEGIN')
    mv, _ = travel(fl, 4.0, seq=41)
    mark('DRIVING_WINDOW_END')
    check('PAUSE 전에 실제로 전진 중', mv > 0.3, f'{mv:.2f} m')

    fl.send_u8(MSG_DRIVING_PAUSE, 41)
    log('  DRIVING_PAUSE 전송')
    time.sleep(4.0)                       # 감속 + 상태 반영(타이머 1초 주기)
    mark('PAUSED_WINDOW_BEGIN')
    mvp, _ = travel(fl, 6.0, seq=41)
    mark('PAUSED_WINDOW_END')
    check('PAUSE 로 전진이 멈춤', abs(mvp) < 0.10, f'{mvp:.3f} m')

    fl.send_u8(MSG_DRIVING_RESUME, 41)
    log('  DRIVING_RESUME 전송')
    time.sleep(4.0)
    mark('RESUMED_WINDOW_BEGIN')
    mvr, _ = travel(fl, 6.0, seq=41)
    mark('RESUMED_WINDOW_END')
    check('RESUME 으로 전진 재개', mvr > 0.3, f'{mvr:.3f} m')
    check('RESUME 후 목표 도착', wait_for(fl, lambda s: s.seq == 41 and s.reached, 180.0))

    # ================================================================
    print('\n=== Q3. 다중로봇 pause 경로(/controller_pause_flag)는 그대로여야 한다 ===')
    # 이 경로는 이 시험에서 건드리지 않는다. 위 구간 내내 PauseBranch 가 뜨지
    # 않았음을 호스트 기록으로 확인한다(BT 유래 PAUSED 와 구분되는지).
    check('Q3 은 호스트 기록으로 판정 (아래 참조)', True)

    # ================================================================
    print('\n=== Q4. [회귀] PAUSE -> STOP -> 새 MOVE 가 여전히 주행하는가 ===')
    # nav_pause_flag 가 true 인 채로 _run_move 의 READY 대기 구간에 들어간다.
    # READY 를 PAUSED 로 덮으면 여기서 영영 멈춘다.
    fl.send_move(42, [(*args.goal, 180.0)])
    if not wait_for(fl, lambda s: s.seq == 42 and s.driving, 60.0):
        check('Q4 주행 시작', False)
    else:
        wait_for(fl, lambda s: s.seq == 42 and s.dist > 0.5, 30.0)
        time.sleep(2.0)
        fl.send_u8(MSG_DRIVING_PAUSE, 42)
        time.sleep(3.0)
        fl.send_u8(MSG_DRIVING_STOP, 42)
        log('  PAUSE -> STOP (RESUME 없음)')
        time.sleep(4.0)

        mark('READY_GATE_BEGIN')
        fl.send_move(43, [(*args.home, 0.0)])
        wait_for(fl, lambda s: s.seq == 43 and s.dist > 0.5, 40.0)
        time.sleep(2.0)
        mv4, n4 = travel(fl, 10.0, seq=43)
        mark('READY_GATE_END')
        check('*** 회귀: RESUME 없는 새 MOVE 가 여전히 주행한다 ***',
              mv4 > 0.3, f'{mv4:.3f} m (샘플 {n4})')
        check('회귀: 그 MOVE 가 목표 도착',
              wait_for(fl, lambda s: s.seq == 43 and s.reached, 180.0))

    # ================================================================
    print('\n=== Q5. [회귀] 도착 후 상태가 PAUSED 로 굳지 않는가 ===')
    mark('AFTER_ARRIVAL_BEGIN')
    time.sleep(6.0)
    mark('AFTER_ARRIVAL_END')
    check('Q5 는 호스트 기록으로 판정 (아래 참조)', True)

    fl.stop = True
    nf = sum(1 for _, ok, _ in res if not ok)
    print('\n' + '=' * 62)
    tag = f' [{args.tag}]' if args.tag else ''
    print(f'관제 pause 의 상태 반영{tag}: {len(res)-nf}/{len(res)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
