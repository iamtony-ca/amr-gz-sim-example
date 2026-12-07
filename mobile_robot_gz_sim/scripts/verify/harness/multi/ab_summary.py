#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-21] 같은 설정 여러 판을 **묶어서** 본다. 판 하나씩 비교하면 안 되는 이유가 실측으로 드러났다
(같은 설정에서 완주 68 ~ 413, 6배 편차). 평균·폭과 '잼이 난 판의 비율' 로 판정한다.

  python3 ab_summary.py --label 기준 <폴더>... [--label 실험 <폴더>...] [--minutes 40]
"""
import argparse, collections, glob, math, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C


def one(d, minutes):
    since = C.relay_start(d); t0 = C.sod(since)
    t1 = t0 + minutes * 60 if minutes else 1e9
    ok, fail, dur = C.relay_results(d, t0, t1)
    mind, contact, standoff = C.poses(d, t0, t1)
    alarms = C.watch_alarms(d)
    per = sorted(ok.values(), reverse=True)
    dead = 0
    for f in sorted(glob.glob(os.path.join(d, 'r[0-9].log'))):
        if 'Traceback (most recent call last)' in open(f, errors='replace').read():
            dead += 1
    return {
        'name': os.path.basename(d),
        'done': sum(ok.values()),
        'per': per,
        'min_per': min(per) if per else 0,
        'jam': sum(int(n) for n in re.findall(r'개별 잼 (\d+)', alarms)),
        'crash': sum(int(n) for n in re.findall(r'충돌 (\d+)', alarms)),
        'nogo': 1 if '완주 없음' in alarms else 0,
        'standoff': standoff or 0,
        'dead': dead,
    }


def stat(v):
    if not v:
        return '-'
    m = sum(v) / len(v)
    return f'{m:.0f} ({min(v)}~{max(v)})'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', action='append', nargs='+', required=True,
                    metavar=('NAME', 'DIR'), help='--label 이름 폴더...')
    ap.add_argument('--minutes', type=float, default=40)
    a = ap.parse_args()
    print(f'{"묶음":10s} {"판":3s} {"완주 평균(최소~최대)":22s} {"로봇최소":12s} '
          f'{"개별잼":8s} {"충돌":8s} {"완주없음":8s} {"대치표본":10s} {"노드사망":8s}')
    print('-' * 100)
    for grp in a.label:
        name, dirs = grp[0], grp[1:]
        rs = [one(d, a.minutes) for d in dirs if os.path.exists(os.path.join(d, 'relay.log'))]
        if not rs:
            print(f'{name:10s} (실행 없음)'); continue
        print(f'{name:10s} {len(rs):3d} {stat([r["done"] for r in rs]):22s} '
              f'{stat([r["min_per"] for r in rs]):12s} '
              f'{stat([r["jam"] for r in rs]):8s} {stat([r["crash"] for r in rs]):8s} '
              f'{sum(r["nogo"] for r in rs)}/{len(rs):<6d} '
              f'{stat([r["standoff"] for r in rs]):10s} {sum(r["dead"] for r in rs)}')
        for r in rs:
            print(f'    - {r["name"]:18s} 완주 {r["done"]:4d}  {"/".join(str(x) for x in r["per"])}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
