#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-02] 판의 측정이 믿을 만한지 두 가지를 본다 (A1_block_cor2·A2_v2off_dense2 에서 찾음).

1. 제자리 통과 (가짜 완주)
   relay `[OK] loop` 줄 가운데, 같은 로봇의 앞 [OK] 줄 뒤 참값으로 0.3 m 도 안 움직인 것.
   하네스 노선은 고리라 마지막 goal = 지금 자리다. 뒤쪽 goal 이 막혀 경로 계산이 실패하면
   BT recovery 가 goal 을 하나씩 지우고(의도된 동작) 마지막 goal 만 남아 곧바로 SUCCEEDED → relay 가 같은 노선을
   다시 보낸다. 로봇은 그 자리에 선 채 중간 노드·완주가 계속 세어진다 → ab_summary 완주 수가 부풀려진다.
2. 대기 중 새 move 뒤 pause 잃음 (허가 없이 진입)
   relay `대기 중 새 move` 뒤, 그 로봇의 다음 RECEIVED_GOAL 직전 nav_pause_flag 가 False 이고
   그 뒤에도 다시 True 가 안 된 경우. 예전 relay 는 새 move 1 ms 뒤 pause 를 보내 navigation_manager 가
   옛 goal 에 붙였다(현장은 ROS seq 수신 확인 뒤 보낸다, relay 10-02 수정).

    python3 run_integrity.py <판 폴더> [<판 폴더> ...]
"""
import bisect
import collections
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

OK_RE = re.compile(r'\[(\d\d:\d\d:\d\d)\] \[(r\d+)\] \[OK\] loop')
NEWMOVE_RE = re.compile(r'\[(\d\d:\d\d:\d\d)\] \[flow\]\[r(\d+)\] 대기 중 새 move')
STILL_M = 0.3


def poses(d, t0=None):
    # [11-05] 예전: 'HH:MM:SS' 문자열 목록에 bisect — 자정을 넘긴 판에서 순서가 뒤집혀 엉뚱한 자세와 짝지었다.
    #   판 기준 t0 (C.run_t0) 에 맞춰 편 초로 바꾼다. 자정을 안 넘는 판은 결과가 같다.
    p = collections.defaultdict(lambda: ([], []))
    for line in open(os.path.join(d, 'poses.log')):
        f = line.split()
        if len(f) < 4:
            continue
        p[f[1]][0].append(C.unwrap(C.sod(f[0][:8]), t0))
        p[f[1]][1].append((float(f[2]), float(f[3])))
    return p


def idle_passes(d, P, t0=None):
    prev, tot, still = {}, collections.Counter(), collections.Counter()
    for line in open(os.path.join(d, 'relay.log'), errors='replace'):
        m = OK_RE.match(line)
        if not m:
            continue
        t, r = m.groups()
        t = C.unwrap(C.sod(t), t0)
        ts, xy = P[r]
        if not ts:
            continue
        i = max(0, bisect.bisect_right(ts, t) - 1)
        tot[r] += 1
        if r in prev and math.dist(xy[i], xy[prev[r]]) < STILL_M:
            still[r] += 1
        prev[r] = i
    return tot, still


def lost_pauses(d, t0=None):
    ev = []
    for line in open(os.path.join(d, 'relay.log'), errors='replace'):
        m = NEWMOVE_RE.match(line)
        if m:
            ev.append((m.group(1), int(m.group(2))))
    rec, res, lost = {}, collections.Counter(), []
    for t, m in ev:
        if m not in rec:
            rec[m] = []
            for line in open(os.path.join(d, f'r{m}.jsonl')):
                try:
                    e = json.loads(line)
                except ValueError:
                    continue
                if e['topic'] in ('nav_pause_flag', 'robot_status'):
                    rec[m].append((C.epoch_sod(e['t'], t0), e['topic'], e['value']))   # [11-05] 편 초 (예전: 'HH:MM:SS.f' 문자열)
        ts = C.unwrap(C.sod(t), t0)
        win = [x for x in rec[m] if ts <= x[0] <= ts + 8]
        rg = next((x[0] for x in win if x[1] == 'robot_status' and x[2] == 'RECEIVED_GOAL'), None)
        if rg is None:
            res['8 s 안 출발 없음'] += 1
            continue
        before = [x[2] for x in win if x[1] == 'nav_pause_flag' and x[0] <= rg]
        after = [x[2] for x in win if x[1] == 'nav_pause_flag' and x[0] > rg]
        if before and before[-1] is False and not any(after):
            res['pause 잃음'] += 1
            lost.append(f'{t} r{m}')
        elif before and before[-1] is True or any(after):
            res['pause 유지'] += 1
        else:
            res['판정 불가'] += 1
    return len(ev), res, lost


def main():
    for d in sys.argv[1:]:
        d = d.rstrip('/')
        t0 = C.run_t0(d)
        P = poses(d, t0)
        tot, still = idle_passes(d, P, t0)
        n, s = sum(tot.values()), sum(still.values())
        print(f'### {os.path.basename(d)}')
        print(f'통과 줄 {n}, 제자리 {s} ({100.0 * s / n if n else 0:.0f} %), 실제 이동 {n - s}'
              + (f'  로봇별 제자리 {dict(sorted(still.items()))}' if s else ''))
        ne, res, lost = lost_pauses(d, t0)
        print(f'대기 중 새 move {ne}: {dict(res) or "-"}' + (f'  잃음 {lost[:6]}' if lost else ''))


if __name__ == '__main__':
    main()
