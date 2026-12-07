#!/usr/bin/env python3
"""sweep 결과(jsonl 여러 개) 요약: 범주별 수, FAIL_DUBINS_FEASIBLE 의 거리·방위·yaw·area 분포, 대표 사례.

사용: python3 summarize_sweep.py runs/a.jsonl [runs/b.jsonl ...] [--top 20]
"""
import argparse
import collections
import json


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('files', nargs='+')
    ap.add_argument('--top', type=int, default=20)
    ap.add_argument('--category', default='FAIL_DUBINS_FEASIBLE')
    a = ap.parse_args()
    recs = []
    for f in a.files:
        for line in open(f):
            r = json.loads(line)
            if r.get('meta'):
                continue
            r['_file'] = f
            recs.append(r)
    cat = collections.Counter(r['category'] for r in recs)
    print('== 범주별')
    for k, v in sorted(cat.items()):
        print(f'  {k:32s} {v}')
    sent = [r for r in recs if not r['category'].startswith('SKIP')]
    print(f'  (보낸 계획 {len(sent)}건)')
    sel = [r for r in recs if r['category'] == a.category]
    if not sel:
        return
    print(f'\n== {a.category} {len(sel)}건 분포 (분모 = 같은 조건에서 보낸 계획 수)')
    for key in ('dist', 'bearing_deg', 'gyaw_rel_deg', 'area', 'error_name', 'feasible_by', 'map', 'server'):
        tot = collections.Counter(r.get(key) for r in sent)
        c = collections.Counter(r.get(key) for r in sel)
        row = ', '.join(f'{k}:{c[k]}/{tot[k]}' for k in sorted(c, key=lambda x: (str(type(x)), x)))
        print(f'  {key:14s} {row}')
    print(f'\n== 대표 사례 (Dubins 최단 길이 순, 앞 {a.top}건)')
    sel.sort(key=lambda r: (r.get('dubins_free_len') or 99, r['dist']))
    for r in sel[:a.top]:
        print(f"  #{r['idx']:<6} {r['map']:<16} {r['area']:<9} s=({r['sx']:.2f},{r['sy']:.2f},{r['syaw_deg']:.0f}) "
              f"g=({r['gx']:.2f},{r['gy']:.2f},{r['gyaw_deg']:.0f}) d={r['dist']} -> {r.get('error_name')} "
              f"wall={r.get('wall_time')} dubins_free={r.get('dubins_free_word')}:{r.get('dubins_free_len')} "
              f"oracle_dubin={r.get('or_dubin_ok')} oracle_rs={r.get('or_rs_ok')}  [{r['_file']}]")


if __name__ == '__main__':
    main()
