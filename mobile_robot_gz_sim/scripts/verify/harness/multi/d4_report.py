#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-01 D4 = S13] fleet 대기 중 건 긴 관제 pause(op_edge_driver T6)마다 판정한다.

명령마다:
  - 서로 대기였나: 그 순간 5 m 안 다른 로봇이 fleet 대기(controller_pause) 또는 PAUSED 였나 (op_edge.jsonl 의 others)
  - pause 동안 참값 최대 변위 (pause 시작 1 s 뒤 ~ 해제)                       > 0.02 m 면 이상
  - 해제 로그 `[OP] 관제 pause 해제 — Ns 동안 fleet 판단 정지, 대기 시계 N개를 이어서 센다` (log:op_pause해제)
  - 해제 뒤 10 s 안 몰림: /stop_command · /remove_first_goals · /remove_passed_goals · /request_replan(True) · fleet 기동 공지
    (`RETREAT`·`] escape`·`BACKOFF ` 중 실패·skip 아닌 것)                        하나라도 있으면 표시 (정상 판단일 수도 있어 로그로 확인)
  - 해제 뒤 60 s 안 다시 움직였나 (0.2 m)
  - pause 전 대기: 관제 pause 직전에 시작된 fleet 대기(log:goal점유pause·agent_pause시작·정적 pause 등)부터 pause 까지의 시간.
    몰림 항목마다 "실효 대기 = pause 전 대기 + 해제 뒤 시각" 을 붙인다 → 규칙 기준(10·15·20 s 등)과 맞으면 이어 센 정상 동작이다.
    pause 시간까지 대기로 쳤다면 해제 직후(+0~0.5 s) 여러 동작이 한꺼번에 나온다 (S13 이 겨냥한 결함).

    python3 d4_report.py <판 폴더>
"""
import bisect
import datetime
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

MAN_START = ("RETREAT", "] escape", "BACKOFF ")
MAN_EXCL = ("failed", "FAILED", "skip")


def main():
    d = sys.argv[1]
    evs = [e for e in map(json.loads, open(os.path.join(d, 'op_edge.jsonl'))) if e.get('trigger') == 'T6']
    day = datetime.date.fromtimestamp(evs[0]['t']) if evs else datetime.date.today()
    ref = C.poses_ref_epoch(d, evs[0]['t'] if evs else None)   # [11-05 fix] 첫 사건이 아니라 poses.log 첫 줄 기준
    poses = {}
    for line in open(os.path.join(d, 'poses.log')):
        p = line.split()
        if len(p) < 4:
            continue
        t = C.unwrap(datetime.datetime.combine(day, datetime.time.fromisoformat(p[0])).timestamp(), ref)   # [11-05] 자정 넘김: poses.log 첫 줄 epoch 기준으로 편다 (예전: 모두 첫날 날짜)
        poses.setdefault(int(p[1][1:]), ([], []))
        poses[int(p[1][1:])][0].append(t)
        poses[int(p[1][1:])][1].append((float(p[2]), float(p[3])))

    def disp(m, t0, t1):
        pt, pxy = poses[m]
        i = max(0, bisect.bisect_right(pt, t0) - 1)
        j = bisect.bisect_right(pt, t1) - 1
        x0, y0 = pxy[i]
        return max((math.hypot(pxy[k][0] - x0, pxy[k][1] - y0) for k in range(i, j + 1)), default=0.0)

    def moved_after(m, t0, lim=0.2, horizon=60.0):
        pt, pxy = poses[m]
        i = max(0, bisect.bisect_right(pt, t0) - 1)
        x0, y0 = pxy[i]
        for k in range(i, len(pt)):
            if pt[k] > t0 + horizon:
                break
            if math.hypot(pxy[k][0] - x0, pxy[k][1] - y0) > lim:
                return round(pt[k] - t0, 1)
        return None

    print('| 시각 | 로봇 | 그때 상태 | 서로 대기 (5 m 안, fleet 대기·PAUSED) | pause 전 대기 s | pause 동안 변위 m | 해제 로그 | 해제 뒤 10 s 동작 | 해제 뒤 출발 s | 판정 |')
    print('| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |')
    bad = 0
    for e in evs:
        m, t, dur = e['mid'], e['t'], float(e['arg'])
        rec = [json.loads(line) for line in open(os.path.join(d, f'r{m}.jsonl'))]
        npf = [(r['t'], bool(r['value'])) for r in rec if r['topic'] == 'nav_pause_flag']
        # 실제 관제 pause 구간: 명령 뒤 첫 nav_pause True ~ 그 뒤 첫 False
        on = next((tt for tt, v in npf if tt >= t - 0.5 and v), None)
        off = next((tt for tt, v in npf if on and tt > on and not v), None)
        rel = off if off else t + dur
        mutual = [f"r{o['mid']} {o['dist']} m {'fleet대기' if o['fleet_pause'] else o['status']}"
                  for o in e.get('others', []) if o['fleet_pause'] or o['status'] == 'PAUSED']
        dp = disp(m, (on or t) + 1.0, rel)
        ws = [r['t'] for r in rec if r['topic'] in ('log:goal점유pause', 'log:agent_pause시작', 'log:정적_pause시작')
              and r['t'] <= (on or t)]
        pre = ((on or t) - ws[-1]) if ws else None
        rlog = [r['value']['msg'] for r in rec if r['topic'] == 'log:op_pause해제' and abs(r['t'] - rel) <= 3.0]
        burst = []
        for r in rec:
            if not (rel <= r['t'] <= rel + 10.0):
                continue
            tp, v = r['topic'], r['value']
            if tp in ('stop_command', 'remove_first_goals', 'remove_passed_goals'):
                burst.append(f"{tp}+{r['t'] - rel:.1f}" + (f"(실효 {pre + r['t'] - rel:.0f}s)" if pre is not None else ''))
            elif tp == 'request_replan' and v:
                burst.append(f"replan+{r['t'] - rel:.1f}" + (f"(실효 {pre + r['t'] - rel:.0f}s)" if pre is not None else ''))
            elif tp == 'decision_state' and any(k in str(v) for k in MAN_START) and not any(k in str(v) for k in MAN_EXCL):
                burst.append(f"기동({str(v)[:30]})+{r['t'] - rel:.1f}")
        go = moved_after(m, rel)
        verdict = []
        if dp > 0.02:
            verdict.append('pause 중 움직임')
        if not rlog:
            verdict.append('해제 로그 없음')
        if len([b for b in burst if float(b.split('+')[1].split('(')[0]) <= 0.5]) >= 2:
            verdict.append('해제 순간 여러 동작 몰림')
        bad += bool(verdict)
        print(f"| {e['hms']} | r{m} | {e['status']} | {', '.join(mutual) or '-'} | {f'{pre:.0f}' if pre is not None else '-'} | {dp:.3f} | "
              f"{rlog[0][len('[OP] 관제 pause 해제 — '):] if rlog else '-'} | {', '.join(burst[:4]) or '-'} | "
              f"{go if go is not None else '60 s 넘게'} | {'; '.join(verdict) or 'OK'} |")
    print(f'\n관제 pause {len(evs)}건, 이상 표시 {bad}건')


if __name__ == '__main__':
    main()
