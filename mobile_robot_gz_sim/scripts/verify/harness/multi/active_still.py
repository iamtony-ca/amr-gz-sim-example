#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-29 L4] 교착 지표 — "스스로 움직여야 할 때" 멈춰 있던 가장 긴 시간.

longest_still.py 는 dwell·operator pause·flow control 대기·종료 상태까지 정지로 센다.
운영 흉내(L4)에서는 그 값이 dwell(최대 10 분)과 교차로 대기로 채워져 교착 지표가 되지 못한다.
여기서는 로봇 상태가 활성(RECEIVED_GOAL/PLANNING/DRIVING/PAUSED/RECOVERY_*)이면서
/nav_pause_flag 가 꺼져 있는(관제·흐름제어 pause 아님) 구간만 보고, 그 안에서 0.2 m 넘게 못 움직인 가장 긴 구간을 잰다.

    python3 active_still.py <판 폴더> [--move 0.2]
"""
import argparse
import datetime
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

ACTIVE = {'RECEIVED_GOAL', 'PLANNING', 'DRIVING', 'PAUSED', 'RECOVERY_RUNNING', 'RECOVERY_SUCCESS', 'RECOVERY_FAILURE'}


def hms(t):
    return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--move', type=float, default=0.2)
    a = ap.parse_args()
    cfg = json.load(open(f'{a.run_dir}/robots.json'))
    day = None
    ref = None          # [11-05] 첫 상태 표본 epoch — 자세 시각을 이 기준에 맞춰 편다
    rows = {}
    for r in cfg['robots']:
        name, mid = r['name'], r['mid']
        ev = []
        for line in open(f'{a.run_dir}/r{mid}.jsonl'):
            e = json.loads(line)
            if e['topic'] in ('robot_status', 'nav_pause_flag'):
                ev.append((e['t'], e['topic'], e['value']))
        ev.sort()
        if day is None and ev:
            day = datetime.datetime.fromtimestamp(ev[0][0]).date()
            ref = ev[0][0]
        rows[name] = ev
    poses = {n: [] for n in rows}
    for line in open(f'{a.run_dir}/poses.log'):
        p = line.split()
        if len(p) >= 4 and p[1] in poses:
            t = datetime.datetime.combine(day, datetime.time.fromisoformat(p[0])).timestamp()
            t = C.unwrap(t, ref)     # [11-05] 예전: 모든 자세를 첫날 날짜로 — 자정 뒤 자세가 하루 앞으로 가 상태와 어긋났다
            poses[p[1]].append((t, float(p[2]), float(p[3])))

    print('| 로봇 | 활성·pause 아님 최장 정지 | 시작 | 위치 | 그때 상태 | 상태 무관·pause 제외 최장 정지 | 시작 |')
    print('| --- | --- | --- | --- | --- | --- | --- |')
    for name, ev in rows.items():
        st, npf = None, False
        k = 0
        best = (0.0, None, None, None)
        anchor = None
        for t, x, y in poses[name]:
            while k < len(ev) and ev[k][0] <= t:
                if ev[k][1] == 'robot_status':
                    st = ev[k][2]
                else:
                    npf = bool(ev[k][2])
                k += 1
            if st in ACTIVE and not npf:
                if anchor is None or math.hypot(x - anchor[1], y - anchor[2]) > a.move:
                    anchor = (t, x, y, st)
                dur = t - anchor[0]
                if dur > best[0]:
                    best = (dur, anchor[0], (round(anchor[1], 2), round(anchor[2], 2)), anchor[3])
            else:
                anchor = None
        d, t0, xy, s = best
        # [09-29 L5m_dense2] goal 이 FAILED → 재명령을 되풀이하는 교착은 위 지표가 FAILED 마다 다시 센다(11 분 교착을 1.3 분으로 셈).
        #   상태와 무관하게, /nav_pause_flag 구간만 빼고 0.2 m 안에 머문 최장 시간도 낸다 (dwell 이 있는 판에서는 dwell 도 들어간다).
        k2, npf2, anchor2, acc, best2 = 0, False, None, 0.0, (0.0, None)
        prev_t = None
        for t, x, y in poses[name]:
            while k2 < len(ev) and ev[k2][0] <= t:
                if ev[k2][1] == 'nav_pause_flag':
                    npf2 = bool(ev[k2][2])
                k2 += 1
            if anchor2 is None or math.hypot(x - anchor2[1], y - anchor2[2]) > a.move:
                anchor2, acc = (t, x, y), 0.0
            elif prev_t is not None and not npf2:
                acc += t - prev_t
            if acc > best2[0]:
                best2 = (acc, anchor2[0])
            prev_t = t
        print(f'| {name} | {d / 60:.1f} 분 | {hms(t0) if t0 else "-"} | {xy} | {s} | {best2[0] / 60:.1f} 분 | '
              f'{hms(best2[1]) if best2[1] else "-"} |')


if __name__ == '__main__':
    main()
