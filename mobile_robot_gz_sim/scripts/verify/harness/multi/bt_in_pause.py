#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-29 BT 관제 pause gate] operator pause(/nav_pause_flag, flow control pause 포함) 구간 안에서 BT 가 한 일을 센다.

moduler32 는 관제 pause 를 몰라 그 안에서도 경로 계산·403·405(→ /stop_command 2)·recovery 를 돌 수 있고,
moduler33 은 gate 로 막는다. 같은 계획을 두 BT 로 돌린 판을 이 표로 비교한다 (verify/BT_OP_PAUSE_GATE_0929.md).

    python3 bt_in_pause.py <판 폴더> [<판 폴더> ...]
"""
import datetime
import glob
import json
import os
import re
import sys

ANSI = re.compile(r'\x1b\[[0-9;]*m')
TS = re.compile(r'\[(?:INFO|WARN|ERROR) ([0-9-]+ [0-9:.]+) ')
KEYS = [('경로계산', r'ComputeValidatedPathSyncAction\]\[dyn cb\]'), ('403', r'validation_error_code_id : 403'),
        ('405', r'Emitting error 405'), ('stop2', r"Uint8TopicPublisherAction\] Publishing value '2'"),
        ('recovery', r'\[!!! RECOVERY !!!\]'), ('goal제거', r'Remov(ing|e).*[Gg]oal|RemovePassedGoals|RemoveFirstGoals'),
        ('OP_PAUSE로그', r'\[OP PAUSE\]'), ('관제우선무시', r'\[관제 우선\]')]


def windows(jsonl):
    iv, on = [], None
    for line in open(jsonl):
        e = json.loads(line)
        if e['topic'] != 'nav_pause_flag':
            continue
        if e['value'] and on is None:
            on = e['t']
        elif not e['value'] and on is not None:
            # 켜진 직후 0.6 s 는 뺀다 (이미 돌던 한 틱). [10-02] 0.2 → 0.6 s: 경로 계산 한 번이 0.2~0.5 s 라
            #   pause 직전에 시작한 계산의 결과가 pause 안에 찍혔다 (DA_edge r5 2건, D4_dense1 r1 2건 — 시작은 모두 pause 전).
            if e["t"] > on + 0.6:
                iv.append((on + 0.6, e["t"]))
            on = None
    return iv


def main():
    print('| 판 | pause 구간 수 | 합계 s | ' + ' | '.join(k for k, _ in KEYS) + ' |')
    print('| --- | --- | --- | ' + ' | '.join('---' for _ in KEYS) + ' |')
    for d in sys.argv[1:]:
        tot = {k: 0 for k, _ in KEYS}
        nw, secs = 0, 0.0
        for jl in sorted(glob.glob(os.path.join(d, 'r*.jsonl'))):
            mid = re.search(r'r(\d+)\.jsonl$', jl).group(1)
            iv = windows(jl)
            nw += len(iv)
            secs += sum(b - a for a, b in iv)
            logf = os.path.join(d, f'r{mid}.log')
            if not iv or not os.path.exists(logf):
                continue
            for line in open(logf, errors='replace'):
                line = ANSI.sub('', line)
                m = TS.search(line)
                if not m:
                    continue
                t = datetime.datetime.strptime(m.group(1), '%Y-%m-%d %H:%M:%S.%f').timestamp()
                if not any(a <= t <= b for a, b in iv):
                    continue
                for k, pat in KEYS:
                    if re.search(pat, line):
                        tot[k] += 1
        print(f'| {os.path.basename(d.rstrip("/"))} | {nw} | {secs:.0f} | ' + ' | '.join(str(tot[k]) for k, _ in KEYS) + ' |')


if __name__ == '__main__':
    main()
