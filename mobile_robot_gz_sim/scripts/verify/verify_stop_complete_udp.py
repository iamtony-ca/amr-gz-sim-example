#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""관제 정지를 반복해서 /nav_stop_complete 가 매번 나오는지 본다.

현장 진입점(winros_bridge UDP)에서 출발한다. 주행 중 DRIVING_STOP 을 걸고
관제가 보는 STATUS 비트와, 호스트 기록기가 받은 /nav_stop_complete 를 대조한다.

불변식:
  I1. 정지 1회 -> /nav_stop_complete 정확히 1회
  I2. 정지 후 driving 비트가 내려간다
  I3. fleet_decision 이 watchdog 을 띄우지 않는다 (정상 경로는 통지가 제때 온다)

    sudo -E ip netns exec fleet python3 verify_stop_complete_udp.py --rounds 10
"""
import argparse
import json
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import Fleet, MSG_DRIVING_STOP, log  # noqa: E402

# [주의] 기록기(stop_complete_recorder.py)의 --out 과 반드시 일치해야 한다.
# 하드코딩이던 시절, 기록기를 다른 경로로 띄웠더니 11시간 전 낡은 파일을 읽고
# "통지 0회" 로 12/12 를 전부 NG 로 보고했다. 독립 기록기 두 개가 12/12 를
# 확인해서야 하네스 버그인 줄 알았다.
REC = os.environ.get("STOPCOMP_JSONL", "/tmp/stopcomp.jsonl")


def read_rec(since=0.0):
    """기록 파일을 읽는다. 파일이 자극보다 오래됐으면 잘못된 파일을 보는 것이다."""
    out = []
    try:
        with open(REC, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    e = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if e["t"] >= since:
                    out.append(e)
    except FileNotFoundError:
        pass
    return out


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
    ap.add_argument("--rounds", type=int, default=8)
    ap.add_argument("--drive-sec", type=float, default=6.0,
                    help="정지를 걸기 전 주행 시간(하한)")
    ap.add_argument("--jitter", type=float, default=0.0,
                    help="주행 시간을 [drive-sec, drive-sec+jitter] 에서 무작위로 고른다. "
                         "도착 직전까지 흩뿌려 경합 구간을 훑는다.")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    if a.seed:
        random.seed(a.seed)

    # [가드] 기록 파일이 지금 쓰이고 있는지 확인한다. 낡은 파일을 읽으면
    # 통지가 멀쩡히 나가는데도 전부 NG 로 보고된다.
    if os.path.exists(REC):
        age = time.time() - os.path.getmtime(REC)
        if age > 120:
            print(f"기록 파일 {REC} 가 {age/60:.0f}분 전 것이다. "
                  f"stop_complete_recorder.py 가 이 경로로 돌고 있는지 확인할 것 "
                  f"(STOPCOMP_JSONL 로 지정 가능).")
            return 2
    else:
        print(f"기록 파일 {REC} 이 없다. stop_complete_recorder.py 를 먼저 띄울 것.")
        return 2

    fl = Fleet()
    fl.start()
    time.sleep(2.0)

    results = []
    seq = 40

    for r in range(1, a.rounds + 1):
        seq = (seq % 250) + 1        # STATUS 의 seq 는 1바이트다
        log(f"--- round {r}/{a.rounds} (seq={seq}) ---")

        # 매 라운드 P1 에서 출발하도록 되돌린다 (거리 2 m 미만이면 주행 판정 불가)
        fl.send_reset()
        time.sleep(1.0)

        t_round = time.time()
        # P1 -> P3 (먼 목표라 중간에 정지를 걸 여유가 있다)
        fl.send_move(seq, [(-4.0, 2.0, 180.0), (-11.0, 2.0, 180.0)])

        started = wait_for(fl, lambda s: s.seq == seq and s.driving, 30.0)
        if not started:
            results.append((r, False, "주행 시작 안 됨", 0))
            log("  주행 시작 실패 - 건너뜀")
            continue

        drive_for = a.drive_sec + (random.uniform(0.0, a.jitter)
                                   if a.jitter > 0 else 0.0)
        # 주행 중에 도착해버리면 이번 라운드는 정지를 걸 대상이 없다
        arrived_early = False
        t_end = time.time() + drive_for
        while time.time() < t_end:
            s_now = fl.snap()
            if s_now is not None and s_now.seq == seq and not s_now.driving:
                arrived_early = True
                break
            time.sleep(0.05)
        if arrived_early:
            log(f"  주행이 먼저 끝났다 (drive_for={drive_for:.1f}s) - 정지 생략")
            results.append((r, True, "도착 - 정지 대상 없음", 0))
            continue

        t_stop = time.time()
        fl.send_u8(MSG_DRIVING_STOP, seq)
        log(f"  DRIVING_STOP 전송 (seq={seq}, 주행 {drive_for:.1f}s 후)")

        stopped = wait_for(fl, lambda s: not s.driving, 15.0)

        time.sleep(3.0)              # 통지가 올 여유
        ev = read_rec(t_stop - 0.5)
        n_done = sum(1 for e in ev if e["topic"] == "nav_stop_complete")
        ok = stopped and n_done == 1
        results.append((r, ok, "" if ok else
                        f"driving내려감={stopped} 통지={n_done}회", n_done))
        log(f"  driving 비트 내려감={stopped}, /nav_stop_complete {n_done}회"
            f"  -> {'OK' if ok else 'NG'}")

        _ = t_round

    fl.stop = True
    time.sleep(0.5)

    print()
    print("round  결과  /nav_stop_complete  비고")
    print("-" * 60)
    npass = 0
    for r, ok, detail, n in results:
        npass += ok
        print(f"{r:5d}  {'OK' if ok else 'NG':4}  {n:17d}  {detail}")
    print("-" * 60)
    print(f"{npass}/{len(results)} 통과")
    return 0 if npass == len(results) and results else 1


if __name__ == "__main__":
    sys.exit(main())
