#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-04] 개선안(D17) A/B 판별용 귀속 통계 — 늘어난 실패가 개선 코드에서 나왔는지 가른다 (워크플로 wf_a43eedde 의 방법).

로봇 r*.log 의 줄 안에 찍힌 ROS 시각(첫 '[LEVEL YYYY-MM-DD HH:MM:SS.mmm' )으로 판단한다 (줄 순서로 시간 간격을 추정하지 않는다).
  graceful_pre      첫 recovery maneuver('Executing Maneuver') 이전의 Graceful 'Collision detected in trajectory' 줄 — 개선 코드가 안 돈 구간 (편차 기준선)
  graceful_post     그 뒤
  graceful_after30  maneuver 시작 또는 escape 로그 뒤 30 s 안의 Graceful 줄
  reset_sim         sim_regulated_mppi_controller optimizer 'Optimizer reset' (RecoveryFollowPath1, 개선 대상)
  reset_orig        원본 regulated_mppi_controller optimizer 'Optimizer reset' (YieldFollowPath 등)
  p104_graceful / p104_mppi  'patience exceeded' 직전 실패 줄의 종류
  maneuvers         'Executing Maneuver' 줄 수 (1 s 간격 기록이라 근사)
  escape            '[RecoveryGridBased2 escape]' 줄

    python3 attr_stats.py <판 폴더> [<판 폴더> ...]
"""
import datetime
import glob
import os
import re
import sys

TS = re.compile(r'\[(?:INFO|WARN|ERROR|DEBUG|FATAL) (\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)')


def ts(line):
    m = TS.search(line)
    if not m:
        return None
    return datetime.datetime.strptime(m.group(1)[:23], '%Y-%m-%d %H:%M:%S.%f').timestamp()


def per_run(d):
    c = dict(graceful_pre=0, graceful_post=0, graceful_after30=0, reset_sim=0, reset_orig=0,
             p104_graceful=0, p104_mppi=0, maneuvers=0, escape=0)
    first_man = None
    events = []          # (t, kind)
    logs = sorted(glob.glob(os.path.join(d, 'r[0-9].log')))
    for lg in logs:      # 1차: 판 전체 첫 maneuver 시각
        for line in open(lg, errors='replace'):
            if 'Executing Maneuver' in line:
                t = ts(line)
                if t and (first_man is None or t < first_man):
                    first_man = t
                break
    for lg in logs:
        last_fail = None
        trig = []        # 이 로봇의 maneuver/escape 시각
        gr = []
        for line in open(lg, errors='replace'):
            if 'Executing Maneuver' in line:
                c['maneuvers'] += 1
                t = ts(line)
                if t:
                    trig.append(t)
            elif 'RecoveryGridBased2 escape]' in line:
                c['escape'] += 1
                t = ts(line)
                if t:
                    trig.append(t)
            elif 'Collision detected in trajectory' in line:
                last_fail = 'graceful'
                t = ts(line)
                if t:
                    gr.append(t)
            elif 'Optimizer fail to compute path' in line:
                last_fail = 'mppi'
            elif 'Optimizer reset' in line:
                if 'sim_regulated_mppi_controller' in line:
                    c['reset_sim'] += 1
                else:
                    c['reset_orig'] += 1
            elif 'patience exceeded' in line:
                if last_fail == 'mppi':
                    c['p104_mppi'] += 1
                else:
                    c['p104_graceful'] += 1
        trig.sort()
        for t in gr:
            if first_man is None or t < first_man:
                c['graceful_pre'] += 1
            else:
                c['graceful_post'] += 1
            if any(0 <= t - x <= 30.0 for x in trig):
                c['graceful_after30'] += 1
    c['first_maneuver_s'] = None
    start = os.path.join(d, 'START')
    if first_man and os.path.exists(start):
        hh = open(start).read().strip()
        day = datetime.datetime.fromtimestamp(first_man).date()
        t0 = datetime.datetime.combine(day, datetime.time.fromisoformat(hh)).timestamp()
        c['first_maneuver_s'] = round(first_man - t0)
    return c


def main():
    cols = ['graceful_pre', 'graceful_post', 'graceful_after30', 'reset_sim', 'reset_orig', 'p104_graceful', 'p104_mppi',
            'maneuvers', 'escape', 'first_maneuver_s']
    print('| 판 | ' + ' | '.join(cols) + ' |')
    print('|' + '---|' * (len(cols) + 1))
    for d in sys.argv[1:]:
        c = per_run(d)
        print(f'| {os.path.basename(d.rstrip("/"))} | ' + ' | '.join(str(c[k]) for k in cols) + ' |')


if __name__ == '__main__':
    main()
