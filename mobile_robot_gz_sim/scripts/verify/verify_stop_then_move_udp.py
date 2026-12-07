#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""관제 stop 직후 곧바로 move 가 올 때의 거동을 관제 경로(UDP)로 확인한다.

현장 시퀀스:
  주행 중 -> DRIVING_STOP(=/main_stop_command) -> 수 ms 뒤 DRIVING_CMD_INFO(move)
관제는 이 사이 ros_nav_driving 을 보고 move 를 날린다.

확인 항목
  Q1. 마지막 move 가 실제로 수행되어 목표에 도착하는가
  Q2. abort 비트가 서지 않는가
      (관제 stop 은 의도된 정지다. abort 는 관제에게 reroute 요청 신호라서
       여기서 서면 관제가 "로봇이 새 경로를 원한다" 로 오해한다)
  Q3. ros_nav_driving 이 stop 에서 내려갔다가 새 move 에서 다시 올라오는가
      또 그 사이 얼마나 오래 False 로 머무는가
  Q4. seq 가 마지막 move 의 것으로 보고되는가

    sudo -E ip netns exec fleet python3 verify_stop_then_move_udp.py --gap 0.005
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import Fleet, MSG_DRIVING_STOP, log   # noqa: E402

P1 = (0.0, 0.0, 0.0)
FAR = (-8.0, 0.0, 180.0)
ALT = (-6.0, -6.5, 0.0)


def wait(fl, pred, t):
    t0 = time.time()
    while time.time() - t0 < t:
        s = fl.snap()
        if s is not None and pred(s):
            return True
        time.sleep(0.02)
    return False


def sample(fl, seconds, tag, t_ref):
    """STATUS 를 촘촘히 훑어 변화만 찍는다."""
    rows = []
    last = None
    t0 = time.time()
    while time.time() - t0 < seconds:
        s = fl.snap()
        if s is not None:
            cur = (s.seq, int(s.driving), int(s.pause), int(s.abort),
                   int(s.abnormal), int(s.recovery), int(s.reached))
            if cur != last:
                last = cur
                rows.append((time.time() - t_ref,) + cur + (round(s.dist, 2),))
        time.sleep(0.02)
    for r in rows:
        log(f"  {tag} +{r[0]:6.2f}s seq={r[1]:3d} driving={r[2]} pause={r[3]} "
            f"abort={r[4]} abnormal={r[5]} recovery={r[6]} reached={r[7]} dist={r[8]}")
    return rows


def soak(a):
    """stop -> move 시퀀스를 반복해 실패율을 잰다."""
    gaps = ([float(g) for g in a.gaps.split(',')] if a.gaps else [a.gap])
    fl = Fleet(); fl.start(); time.sleep(2.0)
    res = []
    seq = 190
    for k in range(a.rounds):
        gap = gaps[k % len(gaps)]
        sa = (seq % 250) + 1; seq = sa
        ss = (seq % 250) + 1; seq = ss
        sb = (seq % 250) + 1; seq = sb

        fl.send_move(sa, [P1])
        wait(fl, lambda s: s.seq == sa and s.reached, 180.0)
        time.sleep(1.5)

        sa2 = (seq % 250) + 1; seq = sa2
        fl.send_move(sa2, [FAR])
        if not wait(fl, lambda s: s.seq == sa2 and s.driving, 60.0):
            res.append((k + 1, gap, False, False, False, '주행 시작 실패'))
            log(f'  라운드 {k+1}: 주행 시작 실패')
            continue
        time.sleep(a.drive_first)

        fl.send_u8(MSG_DRIVING_STOP, ss)
        time.sleep(gap)
        fl.send_move(sb, [ALT])

        reached = wait(fl, lambda s: s.seq == sb and s.reached, 200.0)
        # 도착 직전까지의 abort 관측
        saw_abort = False
        t0 = time.time()
        while time.time() - t0 < 2.0:
            s = fl.snap()
            if s is not None and s.abort:
                saw_abort = True
                break
            time.sleep(0.05)
        ok = reached and not saw_abort
        res.append((k + 1, gap, reached, saw_abort, ok, ''))
        log(f'  라운드 {k+1:2d} gap={gap*1000:5.1f}ms  도착={reached}  abort={saw_abort}'
            f'  -> {"OK" if ok else "NG"}')

    fl.stop = True
    time.sleep(0.5)
    print()
    print('=' * 60)
    n_ok = sum(1 for r in res if r[4])
    for r in res:
        if not r[4]:
            print(f'  [NG] 라운드 {r[0]} gap={r[1]*1000:.1f}ms '
                  f'도착={r[2]} abort={r[3]} {r[5]}')
    print(f'  {n_ok}/{len(res)} 통과')
    print('=' * 60)
    return 0 if n_ok == len(res) else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gap', type=float, default=0.005,
                    help='stop 과 move 사이 간격(초)')
    ap.add_argument('--drive-first', type=float, default=6.0)
    ap.add_argument('--observe', type=float, default=25.0)
    ap.add_argument('--rounds', type=int, default=1,
                    help='반복 횟수. 간헐적 실패를 잡으려면 늘린다')
    ap.add_argument('--gaps', default=None,
                    help="쉼표 구분 간격 목록(초). 예: '0,0.002,0.004,0.01,0.05'. "
                         "지정하면 라운드마다 순환한다")
    a = ap.parse_args()

    if a.rounds > 1 or a.gaps:
        return soak(a)

    fl = Fleet(); fl.start(); time.sleep(2.0)

    log('홈 복귀')
    fl.send_move(180, [P1])
    wait(fl, lambda s: s.seq == 180 and s.reached, 180.0)
    time.sleep(2.0)

    seq_a, seq_stop, seq_b = 181, 182, 183

    log(f'1) 첫 move seq={seq_a} -> {FAR}')
    fl.send_move(seq_a, [FAR])
    if not wait(fl, lambda s: s.seq == seq_a and s.driving, 60.0):
        log('주행 시작 실패'); fl.stop = True; return 1
    log(f'   주행 확인, {a.drive_first}s 주행')
    time.sleep(a.drive_first)

    t_ref = time.time()
    log(f'2) main_stop(seq={seq_stop}) 전송')
    fl.send_u8(MSG_DRIVING_STOP, seq_stop)
    time.sleep(a.gap)
    log(f'3) 곧바로 move seq={seq_b} -> {ALT}  (간격 {a.gap*1000:.0f}ms)')
    fl.send_move(seq_b, [ALT])

    log('--- STATUS 추이 ---')
    rows = sample(fl, a.observe, 'obs', t_ref)

    # 도착 대기
    reached = wait(fl, lambda s: s.seq == seq_b and s.reached, 240.0)

    fl.stop = True
    time.sleep(0.5)

    driving_rows = [r for r in rows if r[2] == 1]
    abort_rows = [r for r in rows if r[4] == 1]
    seqs = sorted({r[1] for r in rows})

    print()
    print('=' * 66)
    ok1 = reached
    print(f'  [{"OK" if ok1 else "NG"}] Q1 마지막 move(seq={seq_b}) 가 목표에 도착')
    ok2 = not abort_rows
    print(f'  [{"OK" if ok2 else "NG"}] Q2 abort 비트가 서지 않음'
          + ('' if ok2 else f'  <- {len(abort_rows)}개 샘플에서 abort=1'))
    if driving_rows:
        first_drv = driving_rows[0][0]
        print(f'  [--] Q3 stop 이후 driving 이 다시 1 이 된 시각: +{first_drv:.2f}s')
    else:
        print(f'  [NG] Q3 관측 {a.observe:.0f}s 동안 driving 이 한 번도 1 이 되지 않음')
    print(f'  [--] Q4 관측된 seq: {seqs}  (마지막 move={seq_b})')
    print('=' * 66)
    return 0 if (ok1 and ok2) else 1


if __name__ == '__main__':
    sys.exit(main())
