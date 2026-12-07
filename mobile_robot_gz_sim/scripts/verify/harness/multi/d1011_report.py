#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-01 D10·D11 검증] 판마다 D10·D11 이 실제로 쓰였는지 센다.

- fleet 공지(decision_state, r*.jsonl)의 RETREAT 를 종류별로 센다. junction-escape 는 그 순간 로봇 상태(robot_status)도 본다.
  PAUSED·RECOVERY_* 에서 나온 junction-escape = D10 으로 새로 허용된 것.
- launch stdout(r*.log)에서 횟수만 센다 (시간 간격 계산에는 쓰지 않는다 — 줄 쪼개짐):
  · `[OP] 기동 조건은 됐지만 불허 — <rule> (<kind>) status <st>` 를 rule·status 별로
  · `[OP] 같은 자리 재명령` (D11)
  · `[V2 junction-escape] … 후방 … 막혔다` (후방이 막혀 못 뺀 것)
  · `[V2 junction-escape] 빠져나오기 완료/실패`

    python3 d1011_report.py <판 폴더> [<판 폴더> ...]
"""
import bisect
import collections
import json
import os
import re
import sys

RETREAT = re.compile(r'\[V2 ([a-z-]+)\] RETREAT')
OP_DENY = re.compile(r'\[OP\] 기동 조건은 됐지만 불허 — (\S+) \((\w+)\) status (\S+?),')


def run(d):
    out = collections.OrderedDict()
    tot = collections.Counter()
    deny = collections.Counter()
    for m in range(1, 6):
        jf, lf = os.path.join(d, f'r{m}.jsonl'), os.path.join(d, f'r{m}.log')
        if not os.path.exists(jf):
            continue
        st_t, st_v, ret = [], [], []
        for line in open(jf):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e['topic'] == 'robot_status':
                st_t.append(e['t'])
                st_v.append(e['value'])
            elif e['topic'] == 'decision_state':
                g = RETREAT.search(str(e['value']))
                if g:
                    ret.append((e['t'], g.group(1)))
        c = collections.Counter()
        for t, kind in ret:
            i = bisect.bisect_right(st_t, t) - 1
            st = st_v[i] if i >= 0 else '-'
            c[f'RETREAT {kind}'] += 1
            if kind == 'junction-escape' and (st == 'PAUSED' or st.startswith('RECOVERY')):
                c['jx@PAUSED/RECOVERY (D10)'] += 1
        if os.path.exists(lf):
            for line in open(lf, errors='replace'):
                if '[OP] 같은 자리 재명령' in line:
                    c['같은 자리 재명령 (D11)'] += 1
                elif '[OP] 기동 조건은 됐지만 불허' in line:
                    g = OP_DENY.search(line)
                    c['OP 불허'] += 1
                    if g:
                        deny[f'{g.group(1)}({g.group(2)}) @{g.group(3)}'] += 1
                elif '[V2 junction-escape]' in line and '막혔다' in line:
                    c['jx 후방 막힘'] += 1
                elif '[V2 junction-escape] 빠져나오기' in line:
                    c['jx ' + ('완료' if '완료' in line else '실패')] += 1
        out[m] = c
        tot.update(c)
    return out, tot, deny


def main():
    keys = ['RETREAT junction-escape', 'jx@PAUSED/RECOVERY (D10)', 'jx 완료', 'jx 실패', 'jx 후방 막힘',
            '같은 자리 재명령 (D11)', 'OP 불허', 'RETREAT standoff', 'RETREAT push', 'RETREAT cycle']
    for d in sys.argv[1:]:
        per, tot, deny = run(d)
        print(f'\n### {os.path.basename(d.rstrip("/"))}')
        print('| 로봇 | ' + ' | '.join(keys) + ' |')
        print('| --- ' * (len(keys) + 1) + '|')
        for m, c in per.items():
            print(f'| r{m} | ' + ' | '.join(str(c.get(k, 0)) for k in keys) + ' |')
        print('| 합 | ' + ' | '.join(str(tot.get(k, 0)) for k in keys) + ' |')
        if deny:
            print('OP 불허 내역: ' + ', '.join(f'{k} {v}' for k, v in deny.most_common()))


if __name__ == '__main__':
    main()
