#!/usr/bin/env python3
"""원인 고정(root cause) 시험용 case 묶음을 만든다 (10-11).

지도별로 이전 sweep(dyn = GridBased) 결과에서 고른다:
  DF : FAIL_DUBINS_FEASIBLE 전부 (충돌 없는 r0.3 전진 Dubins 곡선이 있는데 실패)
  IN : INTUITIVE 실패 전부 (점 로봇으로는 Dubins 가능, footprint 로는 불가 — analyze_s1011.py intuitive_fail.tsv)
  OF : 그 밖의 실패 전부 (RS_ONLY / NO_FEASIBLE 중 IN 아닌 것)
  OK : 성공 표본 (부작용: 성공→실패, 경로 길이, 시간)
출력: cases_<key>.jsonl (sweep_planner.py --cases 입력, idx 새로 매김), cases_<key>_index.tsv
"""
import json
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, '..', 'runs')
SETS = {
    # key: (dyn.jsonl 목록, intuitive tsv run 이름, 표본 수 IN/OF/OK)
    'r003': (['s1011/grid34_r003', 's1011w2/grid34_r003'], 'grid34_r003', 9999, 9999, 400),
    'r005': (['s1011/grid34_r005', 's1011w2/grid34_r005'], 'grid34_r005', 9999, 9999, 400),
    'r005mm': (['s1011/grid34_r005_resparam'], 'grid34_r005_resparam', 9999, 9999, 100),
}


def pkey(r):
    return (round(float(r['sx']), 3), round(float(r['sy']), 3), round(float(r['syaw_deg']), 2),
            round(float(r['gx']), 3), round(float(r['gy']), 3))


def load_intuitive():
    s = {}
    for sub in ('s1011', 's1011w2'):
        p = os.path.join(RUNS, sub, 'analysis', 'intuitive_fail.tsv')
        lines = open(p).read().splitlines()
        hdr = lines[0].split('\t')
        for ln in lines[1:]:
            r = dict(zip(hdr, ln.split('\t')))
            if r['server'] != 'dyn':
                continue
            s.setdefault(r['run'], set()).add(pkey(r))
    return s


def main():
    rng = random.Random(1011)
    intu = load_intuitive()
    for key, (srcs, irun, nin, nof, nok) in SETS.items():
        recs = []
        for s in srcs:
            for ln in open(os.path.join(RUNS, s, 'dyn.jsonl')):
                r = json.loads(ln)
                if r.get('meta') or r.get('category', '').startswith('SKIP'):
                    continue
                r['_src'] = f"{s}/dyn#{r['idx']}"
                recs.append(r)
        iset = intu.get(irun, set())
        df = [r for r in recs if r['category'] == 'FAIL_DUBINS_FEASIBLE']
        fails = [r for r in recs if r['category'].startswith('FAIL') and r['category'] != 'FAIL_DUBINS_FEASIBLE']
        inn = [r for r in fails if pkey(r) in iset]
        of = [r for r in fails if pkey(r) not in iset]
        ok = [r for r in recs if r['category'] == 'OK']
        print(f'{key}: DF {len(df)} IN {len(inn)} OF {len(of)} OK {len(ok)} (intuitive keys {len(iset)})')
        pick = [('DF', r) for r in df]
        pick += [('IN', r) for r in rng.sample(inn, min(nin, len(inn)))]
        pick += [('OF', r) for r in rng.sample(of, min(nof, len(of)))]
        pick += [('OK', r) for r in rng.sample(ok, min(nok, len(ok)))]
        with open(os.path.join(HERE, f'cases_{key}.jsonl'), 'w') as jf, \
                open(os.path.join(HERE, f'cases_{key}_index.tsv'), 'w') as tf:
            tf.write('idx\tgrp\tsrc\torig_category\torig_error\torig_wall\tarea\tdist\tstart_clear_insc\tgoal_clear_insc\n')
            for i, (g, r) in enumerate(pick):
                out = {k: r[k] for k in ('sx', 'sy', 'syaw_deg', 'gx', 'gy', 'gyaw_deg', 'area', 'category')}
                out['idx'] = i
                jf.write(json.dumps(out) + '\n')
                tf.write(f"{i}\t{g}\t{r['_src']}\t{r['category']}\t{r.get('error_name', '')}\t{r.get('wall_time', '')}"
                         f"\t{r['area']}\t{r['dist']}\t{r.get('start_clear_insc', '')}\t{r.get('goal_clear_insc', '')}\n")
        print(f'  -> {len(pick)} cases')


if __name__ == '__main__':
    main()
