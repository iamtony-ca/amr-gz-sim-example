#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-03] maneuver_rig.py 결과 요약 — case 별로 시도(attempt) 결과를 모은다.

    python3 summarize.py <out 폴더> [<out 폴더> ...]
열:
  판 결과        판마다 시도 라벨 연쇄 (PlanA → PlanB). OK·104·104_FIRST·105·TIMEOUT30·CANCEL·OPEN
  MPPI 실패 판   계획은 됐는데(시도가 있었는데) 104/105/TIMEOUT/OK_STILL(안 움직이고 도달) 이 한 번이라도 나온 판 수
  느림           OK 인데 시도 시간이 10 s 넘은 판 수 (0.45 m 기동인데)
  짧은 경로      첫 시도의 /plan_truncated_short 모양 — 후진 비율, yaw 변화(도), cusp 수
  cmd           첫 시도의 MPPI 출력 평균 |vx|·|wz|, 0 아닌 명령 비율
  계획 실패      planner_server 'failed to plan' (planner:이유)
"""
import collections
import json
import os
import sys


def main():
    rows = collections.OrderedDict()
    for d in sys.argv[1:]:
        for line in open(os.path.join(d, 'summary.jsonl')):
            r = json.loads(line)
            cid = r['id'].rsplit('_r', 1)[0]
            rows.setdefault(cid, []).append(r)
    print('| case | 판 | 판 결과 | MPPI 실패 판 | 느림(OK>10s) | 첫 시도 s | 이동 m | 짧은 경로 후진·dyaw·cusp | cmd |vx|·|wz|·nz | Optimizer fail | 계획 실패 |')
    print('| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |')
    tot = collections.Counter()
    for cid, rs in rows.items():
        res = [' → '.join(r['labels']) or '-' for r in rs]
        bad = sum(1 for r in rs if any(l in ('104', '104_FIRST', '105', 'TIMEOUT30', 'OK_STILL') for l in r['labels']))
        slow = sum(1 for r in rs for a in r.get('att', [])[:1] if a['end'] == 'OK' and (a['sec'] or 0) > 10)
        a0 = [r['att'][0] for r in rs if r.get('att')]
        sec = '/'.join(f"{a['sec']:.0f}" if a['sec'] else '-' for a in a0)
        mv = '/'.join(f"{a['moved']:.2f}" for a in a0)
        sh = '/'.join(f"{a['short']['rev_ratio']:.1f}·{a['short']['dyaw']:.0f}·{a['short']['cusps']}" if a.get('short') else '-' for a in a0)
        cmd = '/'.join(f"{a.get('cmd_vx_mean_abs', 0):.2f}·{a.get('cmd_wz_mean_abs', 0):.2f}·{a.get('cmd_nonzero', 0):.1f}" for a in a0)
        of = '/'.join(','.join(str(x['opt_fail']) for x in r.get('att', [])) or '-' for r in rs)
        pf = sorted({p for r in rs for p in r.get('plan_fail', [])})
        print(f"| {cid} | {len(rs)} | {'; '.join(res)} | {bad} | {slow} | {sec} | {mv} | {sh} | {cmd} | {of} | {', '.join(pf)[:80] or '-'} |")
        tot['shots'] += len(rs)
        tot['bad'] += bad
        tot['slow'] += slow
    print(f"\n판 {tot['shots']}, MPPI 실패 판 {tot['bad']}, 느린 성공 {tot['slow']}")


if __name__ == '__main__':
    main()
