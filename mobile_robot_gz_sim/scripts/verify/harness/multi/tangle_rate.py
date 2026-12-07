#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-23] **엉킴 발생률**로 판정한다.

같은 설정에서 완주가 27 과 688 로 갈렸다(25배). 이건 정책 차이가 아니라 판이 초반에
**엉키느냐 아니냐**로 갈리는 것이다. 그래서 완주 평균은 엉킴 유무에 지배되어 비교에 못 쓴다.

판정 순서:
  ① 엉킴 발생률 — 5대 전원이 연속 TANGLE_MIN 분 이상 정지한 판의 비율
  ② 엉킨 판이 스스로 풀렸는가 (마지막 10분에 이동이 돌아왔는가)
  ③ 정상 판만 모은 완주 수 (처리량)

  python3 tangle_rate.py --label <이름> <판폴더>... [--label ...]
"""
import argparse
import collections
import math
import os
import sys

STOP_EPS = 0.002
TANGLE_MIN = 5          # 연속 정지 분


def profile(run):
    per, prev = collections.defaultdict(collections.Counter), {}
    p = os.path.join(run, 'poses.log')
    if not os.path.exists(p):
        return None
    t0 = None
    for line in open(p):
        f = line.split()
        if len(f) < 5:
            continue
        # [09-28] 분 키를 정수로 — 자정을 넘긴 판은 다음 날 분으로 이어 붙인다 (HH:MM 문자열 정렬이 뒤집혔다)
        mm = int(f[0][:2]) * 60 + int(f[0][3:5])
        if t0 is None:
            t0 = mm
        if mm < t0 - 60:
            mm += 1440
        t, r, x, y = mm, f[1], float(f[2]), float(f[3])
        if r in prev:
            per[r][t] += 1 if math.dist((x, y), prev[r]) > STOP_EPS else 0
        prev[r] = (x, y)
    mins = sorted({m for r in per for m in per[r]})
    first = next((m for m in mins if any(per[r][m] > 0 for r in per)), None)
    live = [m for m in mins if first is None or m >= first]
    stop = [all(per[r][m] == 0 for r in per) for m in live]
    # 가장 긴 연속 정지
    best = cur = 0
    for s in stop:
        cur = cur + 1 if s else 0
        best = max(best, cur)
    tail = live[-10:]
    recovered = any(any(per[r][m] > 0 for r in per) for m in tail)
    return dict(minutes=len(live), longest_stop=best,
                tangled=best >= TANGLE_MIN, recovered=recovered,
                stopped=sum(stop))


def done(run):
    p = os.path.join(run, 'relay.log')
    if not os.path.exists(p):
        return 0
    return sum(1 for line in open(p, errors='ignore') if '[OK]' in line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', action='append', default=[])
    ap.add_argument('runs', nargs='*')
    a, rest = ap.parse_known_args()
    groups, cur = [], None
    for tok in sys.argv[1:]:
        if tok == '--label':
            cur = None
            continue
        if cur is None and not os.path.isdir(tok):
            groups.append((tok, []))
            cur = groups[-1][1]
        elif os.path.isdir(tok):
            if not groups:
                groups.append(('(무명)', []))
                cur = groups[-1][1]
            groups[-1][1].append(tok)
    print(f'{"묶음":22s} {"판":>3s} {"엉킴":>7s} {"회복":>6s} {"최장정지":>9s} {"정상판 완주":>16s}')
    for name, runs in groups:
        pr = [(r, profile(r)) for r in runs]
        pr = [(r, p) for r, p in pr if p]
        if not pr:
            continue
        tang = [p for _, p in pr if p['tangled']]
        ok = [done(r) for r, p in pr if not p['tangled']]
        rec = sum(1 for p in tang if p['recovered'])
        avg = f'{sum(ok) // len(ok)} ({min(ok)}~{max(ok)})' if ok else '-'
        print(f'{name:22s} {len(pr):3d} {len(tang):3d}/{len(pr):<3d} {rec:3d}/{len(tang):<3d} '
              f'{max(p["longest_stop"] for _, p in pr):6d} 분 {avg:>16s}')
        for r, p in pr:
            mark = '엉킴' if p['tangled'] else '정상'
            print(f'    - {os.path.basename(r.rstrip("/")):16s} {mark}  최장정지 {p["longest_stop"]:2d}분  '
                  f'정지 {p["stopped"]:2d}/{p["minutes"]}분  완주 {done(r)}')


if __name__ == '__main__':
    main()
