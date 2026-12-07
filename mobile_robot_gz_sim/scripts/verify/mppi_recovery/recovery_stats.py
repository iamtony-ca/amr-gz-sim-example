#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-04] 복수대 판의 recovery·MPPI 통계 — 개선안(D17) 회귀 비교용.

판 폴더마다 (로봇 r*.log 의 문구 개수 — 개수만 센다, 시간 간격은 보지 않는다):
  Optimizer fail      'Optimizer fail to compute path'
  104 patience        'Controller patience exceeded'
  105 no progress     'Failed to make progress'
  maneuver 시작       controller 'Received a goal' 중 RecoveryFollowPath1 이 받은 것은 따로 못 가르므로 BT 'Executing Maneuver'(1 s 간격 기록) 대신
                      r*.jsonl 의 robot_status RECOVERY_RUNNING 진입 횟수
  escape              '[RecoveryGridBased2 escape]' 줄 (직선→goal / 직선 탈출 / 탈출 없음)
  Start occupied      planner 'Start occupied'
  Collision(Graceful) 'Collision detected in trajectory' (advanced_graceful_controller)

    python3 recovery_stats.py <판 폴더> [<판 폴더> ...]
"""
import glob
import json
import os
import sys

KEYS = [('opt_fail', 'Optimizer fail to compute path'), ('p104', 'Controller patience exceeded'),
        ('p105', 'Failed to make progress'), ('start_occ', 'Start occupied'),
        ('esc_goal', 'escape] start cannot rotate -> straight'), ('esc_none', 'no straight escape'),
        ('graceful_coll', 'Collision detected in trajectory')]


def count(path):
    c = {k: 0 for k, _ in KEYS}
    with open(path, errors='replace') as f:
        for line in f:
            for k, s in KEYS:
                if s in line:
                    c[k] += 1
    return c


def recov_entries(path):
    n, prev = 0, None
    for line in open(path):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        if e.get('topic') == 'robot_status':
            v = e['value']
            if v == 'RECOVERY_RUNNING' and prev != 'RECOVERY_RUNNING':
                n += 1
            prev = v
    return n


def main():
    cols = [k for k, _ in KEYS] + ['recovery_entries']
    print('| 판 | ' + ' | '.join(cols) + ' |')
    print('|' + '---|' * (len(cols) + 1))
    for d in sys.argv[1:]:
        tot = {k: 0 for k in cols}
        for lg in sorted(glob.glob(os.path.join(d, 'r[0-9].log'))):
            for k, v in count(lg).items():
                tot[k] += v
        for js in sorted(glob.glob(os.path.join(d, 'r[0-9].jsonl'))):
            tot['recovery_entries'] += recov_entries(js)
        print(f'| {os.path.basename(d.rstrip("/"))} | ' + ' | '.join(str(tot[k]) for k in cols) + ' |')


if __name__ == '__main__':
    main()
