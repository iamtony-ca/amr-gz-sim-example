#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-01 D14 재현 판정] relay --d14-on-maneuver 가 넣은 관제 새 명령마다 fleet 기동이 어떻게 끝났는지 본다.

입력: relay.log 의 `[OPS] rN d14_move|d14_stop seq=… t=<epoch>`, r<mid>.jsonl (robot_status·decision_state), poses.log
명령마다:
  - 그 순간 fleet 기동이 **실제로 움직이는 중**이었나
      양보 후진(BT YieldFollowPath): decision_state `[V2 yield] RETREAT to` ~ `[V2 yield] DONE|FAILED` / `[OP] maneuver revoked`
      Nav2 action(backup·drive_on_heading): behavior 기록 status 2(실행) ~ 3·4·5·6
    (기동 시작 공지만 있고 gate 가 막아 실행하지 않은 경우는 기동으로 보지 않는다 — L5d14_move r3 11:33:29)
  - 명령 뒤 10 s 안 로봇 상태 흐름, 첫 종료 상태(IDLE/SUCCEEDED/CANCELED/FAILED) 시각
  - 기동 끝 공지 시각·문구, 종료 상태 뒤 몇 s 만에 끝났나
  - 종료 상태부터 기동 끝까지(없으면 2 s) 참값 이동
판정:
  회수 OK      : 종료 상태 뒤 0.3 s 안에 기동이 끝남 (D14 기대)
  계속         : 종료 상태 뒤 0.3 s 넘게 기동이 이어짐 (D14 이전 모양)
  종료상태 없음: 새 명령 뒤 종료 상태를 거치지 않음 → D14 (종료 상태 회수) 가 걸릴 수 없는 모양
  기동 없음    : 명령 순간 이미 기동이 끝나 있었음 (시험 안 됨)
  먼저 끝남    : 명령 뒤 종료 상태 전에 기동이 끝남

    python3 d14_report.py <판 폴더> [<판 폴더> ...]
"""
import bisect
import datetime
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

TERMINAL = ('IDLE', 'SUCCEEDED', 'CANCELED', 'FAILED')
EV = re.compile(r'\[OPS\] r(\d+) (d14|burst)_(move|stopmove|stop) seq=(\d+)(?: delay=\S+)? t=([\d.]+)')
ST_TO = re.compile(r'^\[(\d\d:\d\d:\d\d)\] \[r(\d+)\] \[FAIL:start_timeout\]')
REVOKE_TOL = 0.3


def load(d):
    evs, sto = [], []
    for line in open(os.path.join(d, 'relay.log'), errors='replace'):
        g = EV.search(line)
        if g:
            evs.append((int(g.group(1)), f'{g.group(2)}_{g.group(3)}', int(g.group(4)), float(g.group(5))))
        h = ST_TO.search(line)
        if h:
            sto.append((h.group(1), int(h.group(2))))
    day = datetime.date.fromtimestamp(evs[0][3]) if evs else datetime.date.today()
    ref = C.poses_ref_epoch(d, evs[0][3] if evs else None)   # [11-05 fix] 첫 사건이 아니라 poses.log 첫 줄 기준
    sto = [(C.unwrap(datetime.datetime.combine(day, datetime.time.fromisoformat(hms)).timestamp(), ref), m) for hms, m in sto]   # [11-05] 자정 넘김: poses.log 첫 줄 epoch 기준으로 편다 (예전: 모두 첫날 날짜)
    poses = {}
    for line in open(os.path.join(d, 'poses.log')):
        p = line.split()
        if len(p) < 4:
            continue
        t = C.unwrap(datetime.datetime.combine(day, datetime.time.fromisoformat(p[0])).timestamp(), ref)   # [11-05] 자정 넘김: poses.log 첫 줄 epoch 기준으로 편다 (예전: 모두 첫날 날짜)
        poses.setdefault(int(p[1][1:]), ([], []))
        poses[int(p[1][1:])][0].append(t)
        poses[int(p[1][1:])][1].append((float(p[2]), float(p[3])))
    rec = {}
    for m in {e[0] for e in evs}:
        st, ds, bh = [], [], []
        for line in open(os.path.join(d, f'r{m}.jsonl')):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e['topic'] == 'robot_status':
                st.append((e['t'], e['value']))
            elif e['topic'] == 'decision_state':
                ds.append((e['t'], str(e['value'])))
            elif e['topic'] == 'behavior':
                bh.append((e['t'], e['value']))
        rec[m] = (st, ds, intervals(ds, bh))
    return evs, poses, rec, sto


def follow(ev, rec, sto):
    """[10-01] 명령 뒤 다음 action 으로 이어졌나: 10 s 안 RECEIVED_GOAL, 그 뒤 20 s 안 DRIVING 또는 PAUSED(흐름제어·fleet 대기),
    60 s 안 relay start_timeout 없음."""
    mid, _, _, t = ev
    st = rec[mid][0]
    rg = next((tt for tt, v in st if t < tt <= t + 10 and v == 'RECEIVED_GOAL'), None)
    go = next((tt for tt, v in st if rg and rg <= tt <= rg + 20 and v in ('DRIVING', 'PAUSED')), None)
    to = any(m == mid and t < tt <= t + 60 for tt, m in sto)
    ok = rg is not None and go is not None and not to
    return ('이어짐' if ok else '멈춤'), (round(go - t, 1) if go else None), to


def intervals(ds, bh):
    """실제로 움직이던 fleet 기동 구간 [(시작, 끝, 이름, 끝 문구)]. 끝이 없으면 끝=None."""
    out = []
    ys = None
    for t, v in ds:
        if '[V2 yield] RETREAT' in v and ys is None:
            ys = (t, v)
        elif ys is not None and ('[V2 yield] DONE' in v or '[V2 yield] FAILED' in v or '[OP] maneuver revoked' in v):
            out.append((ys[0], t, 'yield', v))
            ys = None
    if ys is not None:
        out.append((ys[0], None, 'yield', ''))
    run = {}
    for t, v in bh:
        k = (v.get('action'), v.get('goal'))
        if v.get('status') == 2 and k not in run:
            run[k] = t
        elif v.get('status') in (3, 4, 5, 6) and k in run:
            out.append((run.pop(k), t, v.get('action'), f"status {v.get('status')}"))
    for k, t in run.items():
        out.append((t, None, k[0], ''))
    return sorted(out)


def disp(ps, t0, t1):
    pt, pxy = ps
    i = max(0, bisect.bisect_right(pt, t0) - 1)
    j = bisect.bisect_right(pt, t1) - 1
    if j < i:
        return 0.0
    x0, y0 = pxy[i]
    return max(math.hypot(pxy[k][0] - x0, pxy[k][1] - y0) for k in range(i, j + 1))


def judge(ev, poses, rec):
    mid, mode, seq, t = ev
    st, ds, ivs = rec[mid]
    act = [iv for iv in ivs if iv[0] <= t and (iv[1] is None or iv[1] > t)]
    flow = []
    for tt, v in st:
        if t - 0.2 <= tt <= t + 10 and (not flow or flow[-1][1] != v):
            flow.append((tt, v))
    term = next(((tt, v) for tt, v in flow if tt >= t - 0.05 and v in TERMINAL), None)
    row = {'mid': mid, 'mode': mode, 't': t, 'flow': ' → '.join(f'{v}(+{tt - t:.2f})' for tt, v in flow[:6]),
           'man': ', '.join(iv[2] for iv in act) or None, 'term': term, 'end': None, 'lag': None, 'move': None,
           'why': ''}
    if not act:
        row['verdict'] = '기동 없음'
        return row
    ends = [iv[1] for iv in act]
    te = None if any(e is None for e in ends) else max(ends)
    row['end'] = (te, '; '.join(iv[3][:40] for iv in act)) if te else None
    rv = [v for tt, v in ds if term and abs(tt - term[0]) <= 0.5 and '[OP] maneuver revoked' in v]
    row['why'] = rv[0][len('[OP] maneuver revoked '):] if rv else ''
    if term is None:
        row['verdict'] = '종료상태 없음'
        row['move'] = disp(poses[mid], t, te if te else t + 5)
        return row
    if te is not None and te < term[0] - 0.05:
        row['verdict'] = '먼저 끝남'
        row['lag'] = te - term[0]
        row['move'] = 0.0
        return row
    row['lag'] = (te - term[0]) if te else None
    row['move'] = disp(poses[mid], term[0], te if te else term[0] + 2.0)
    row['verdict'] = '회수 OK' if (row['lag'] is not None and row['lag'] <= REVOKE_TOL) else '계속'
    return row


def main():
    for d in sys.argv[1:]:
        evs, poses, rec, sto = load(d)
        print(f'\n### {os.path.basename(d.rstrip("/"))} — 넣은 명령 {len(evs)}개')
        print('| 시각 | 로봇 | 종류 | 그때 기동 | 상태 흐름 (명령 뒤 s) | 기동 끝 | 회수 원인 | 종료상태→끝 s | 이동 m | 기동 판정 | 다음 action | 출발 s |')
        print('| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |')
        fcnt = {}
        cnt = {}
        for ev in evs:
            r = judge(ev, poses, rec)
            fv, fgo, fto = follow(ev, rec, sto)
            cnt[(r['mode'], r['verdict'])] = cnt.get((r['mode'], r['verdict']), 0) + 1
            fcnt[(r['mode'], fv)] = fcnt.get((r['mode'], fv), 0) + 1
            if r['verdict'] == '기동 없음' and fv == '이어짐' and not os.environ.get('D14_ALL'):
                continue                                  # 표는 기동이 겹쳤거나 멈춘 것만 (D14_ALL=1 이면 전부)
            end = r['end'][1][:45] if r.get('end') else '-'
            lag = f"{r['lag']:.2f}" if r.get('lag') is not None else '-'
            mv = f"{r['move']:.2f}" if r.get('move') is not None else '-'
            print(f"| {datetime.datetime.fromtimestamp(r['t']).strftime('%T')} | r{r['mid']} | {r['mode']} | "
                  f"{r['man'] or '-'} | {r['flow']} | {end} | {r['why'] or '-'} | {lag} | {mv} | {r['verdict']} | "
                  f"{fv}{' (start_timeout)' if fto else ''} | {fgo if fgo is not None else '-'} |")
        print('\n기동 판정: ' + ', '.join(f'{m}/{v} {n}' for (m, v), n in sorted(cnt.items())))
        print('다음 action: ' + ', '.join(f'{m}/{v} {n}' for (m, v), n in sorted(fcnt.items())))


if __name__ == '__main__':
    main()
