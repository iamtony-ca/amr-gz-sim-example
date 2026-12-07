#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-30 시나리오 발굴 A] op_edge_driver.py 가 넣은 관제 명령마다 결과를 판정한다.

명령마다:
  - 붙잡힌 동안 변위 (pause: 명령 뒤 1 s ~ 명령 + dur, stop: 명령 뒤 1 s ~ 5 s)   > 0.05 m 면 이상
  - 해제 뒤 다시 움직이기(0.2 m)까지 걸린 시간 (pause·burst). 60 s 넘게 안 움직이면 그때 상태와 함께 표시
  - stop 뒤 5 s 안 상태에 CANCELED 가 있었는지

    python3 op_edge_report.py <판 폴더>
"""
import bisect
import datetime
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)


def load(d):
    evs = [json.loads(l) for l in open(os.path.join(d, 'op_edge.jsonl'))]
    day = datetime.date.fromtimestamp(evs[0]['t']) if evs else datetime.date.today()
    ref = C.poses_ref_epoch(d, evs[0]['t'] if evs else None)   # [11-05 fix] 첫 사건이 아니라 poses.log 첫 줄 기준
    poses = {}
    for line in open(os.path.join(d, 'poses.log')):
        p = line.split()
        if len(p) < 4:
            continue
        t = C.unwrap(datetime.datetime.combine(day, datetime.time.fromisoformat(p[0])).timestamp(), ref)   # [11-05] 자정 넘김: poses.log 첫 줄 epoch 기준으로 편다 (예전: 모두 첫날 날짜)
        poses.setdefault(int(p[1][1:]), []).append((t, float(p[2]), float(p[3])))
    status = {}
    for m in poses:
        f = os.path.join(d, f'r{m}.jsonl')
        status[m] = [(e['t'], e['value']) for e in map(json.loads, open(f)) if e['topic'] == 'robot_status']
    return evs, poses, status


def at(seq, t):
    i = bisect.bisect_right([q[0] for q in seq], t) - 1
    return seq[max(i, 0)]


def max_disp(ps, t0, t1):
    ref = at(ps, t0)
    return max((math.hypot(x - ref[1], y - ref[2]) for (t, x, y) in ps if t0 <= t <= t1), default=0.0)


def move_after(ps, t0, lim=0.2, horizon=300.0):
    ref = at(ps, t0)
    for (t, x, y) in ps:
        if t0 <= t <= t0 + horizon and math.hypot(x - ref[1], y - ref[2]) > lim:
            return t - t0
    return None


def main():
    d = sys.argv[1]
    evs, poses, status = load(d)
    print('| 시각 | 로봇 | 트리거 | 명령 | 그때 상태 | 붙잡힌 동안 최대 변위 m | 해제 뒤 출발 s | 해제 시점 상태 | 판정 |')
    print('| --- | --- | --- | --- | --- | --- | --- | --- | --- |')
    bad = 0
    for e in evs:
        m, t, cmd, arg = e['mid'], e['t'], e['cmd'], e['arg']
        ps, sts = poses.get(m, []), status.get(m, [])
        if cmd == 'pause':
            t_end = t + float(arg)
        elif cmd == 'burst':
            t_end = t + 2.0 * int(arg)
        else:
            # STOP: 제동(1 s) 뒤부터 다음 새 명령(RECEIVED_GOAL) 전까지만 본다 — relay(관제 흉내)가 곧 새 명령을 보낸다
            nxt = [tt for (tt, v) in sts if tt > t + 0.5 and v == 'RECEIVED_GOAL']
            t_end = min(t + 5.0, nxt[0]) if nxt else t + 5.0
        disp = max_disp(ps, t + 1.0, t_end) if cmd != 'burst' and t_end > t + 1.0 else 0.0
        verdict = []
        if cmd != 'burst' and disp > 0.05:
            verdict.append('붙잡힌 동안 움직임')
        rel_st = at(sts, t_end)[1] if sts else '-'
        go = None
        if cmd in ('pause', 'burst'):
            go = move_after(ps, t_end)
            if go is None or go > 60:
                verdict.append(f'해제 뒤 {"300 s 넘게" if go is None else f"{go:.0f} s"} 제자리')
        else:
            win = [v for (tt, v) in sts if t <= tt <= t + 5.0]
            if 'CANCELED' not in win:
                verdict.append(f'5 s 안 CANCELED 없음 ({",".join(dict.fromkeys(win)) or "상태 변화 없음"})')
        bad += bool(verdict)
        print(f"| {e['hms']} | r{m} | {e['trigger']} | {cmd} {arg if arg is not None else ''} | {e['status']} "
              f"| {disp:.3f} | {'-' if go is None else f'{go:.0f}'} | {rel_st} | {'; '.join(verdict) or 'OK'} |")
    cnt = {}
    for e in evs:
        cnt[e['trigger']] = cnt.get(e['trigger'], 0) + 1
    print(f'\n명령 {len(evs)}개 {cnt} · 이상 표시 {bad}개 (해제 뒤 제자리는 fleet·흐름제어 대기일 수 있어 로그로 확인)')


if __name__ == '__main__':
    main()
