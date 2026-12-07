#!/usr/bin/env python3
"""원인 고정 시험 분석 (ROS 불필요).
사용: python3 analyze_rc.py [runs]
기준은 같은 시험의 base (현장 파라미터, 같은 하네스·같은 case 재질의). 이전 sweep 결과가 아니다.
출력: runs/analysis/rc_summary.tsv, rc_fixed_cases.tsv, rc_broken_cases.tsv, 화면 표
"""
import json
import os
import statistics as st
import sys

RC = os.path.dirname(os.path.abspath(__file__))
ROOT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(RC, 'runs')
OUT = os.path.join(ROOT, 'analysis')
os.makedirs(OUT, exist_ok=True)
GRPS = ['DF', 'IN', 'OF', 'OK']


def load(path):
    d = {}
    for ln in open(path):
        r = json.loads(ln)
        if r.get('meta'):
            continue
        d[int(r['case_id'])] = r
    return d


def index(key):
    rows = open(os.path.join(RC, f'cases_{key}_index.tsv')).read().splitlines()
    h = rows[0].split('\t')
    return {int(x.split('\t')[0]): dict(zip(h, x.split('\t'))) for x in rows[1:]}


def ok(r):
    return r is not None and r.get('status') == 'succeeded' and r.get('n_poses', 0) > 0


def med(xs):
    return round(st.median(xs), 3) if xs else ''


def p95(xs):
    if not xs:
        return ''
    xs = sorted(xs)
    return round(xs[min(len(xs) - 1, int(0.95 * len(xs)))], 3)


def main():
    summ = open(os.path.join(OUT, 'rc_summary.tsv'), 'w')
    cols = ['set', 'variant', 'n'] + [f'{g}_{k}' for g in GRPS for k in ('base_fail', 'fixed', 'broke')] + [
        'fixed_rev', 'fixed_fpcol', 'fixed_enderr>2cm', 'fixed_yawerr>3', 'ok_len_ratio_med', 'ok_len_ratio_p95',
        'ok_rev_paths', 'ok_fpcol_paths', 'ok_enderr>2cm', 'ok_wall_med', 'ok_wall_p95', 'fail_wall_med',
        'all_wall_p95', 'err_counts']
    summ.write('\t'.join(cols) + '\n')
    fx = open(os.path.join(OUT, 'rc_fixed_cases.tsv'), 'w')
    fx.write('set\tvariant\tidx\tgrp\tbase_err\tbase_wall\tvar_wall\tpath_len\trev\tfpcol\tend_err\tyaw_err\tarea\tdist\tsrc\n')
    br = open(os.path.join(OUT, 'rc_broken_cases.tsv'), 'w')
    br.write('set\tvariant\tidx\tgrp\tvar_err\tvar_wall\tbase_len\tarea\tdist\tsrc\n')
    for key in ('r003', 'r005', 'r005mm'):
        d = os.path.join(ROOT, key)
        if not os.path.isdir(d):
            continue
        idx = index(key)
        bpath = os.path.join(d, 'base.jsonl')
        if not os.path.exists(bpath):
            continue
        base = load(bpath)
        vars_ = sorted(f[:-6] for f in os.listdir(d) if f.endswith('.jsonl'))
        vars_.sort(key=lambda v: (v != 'base', v))
        print(f'\n== {key}  (base fail: ' + ', '.join(
            f"{g} {sum(1 for i, r in base.items() if idx[i]['grp'] == g and not ok(r))}/"
            f"{sum(1 for i in base if idx[i]['grp'] == g)}" for g in GRPS) + ')')
        print(f"{'variant':12s} " + ' '.join(f'{g}:fix/brk' for g in GRPS) +
              '  fixRev fixFp  lenR_med  okWall_med/p95  failWall_med')
        for v in vars_:
            res = load(os.path.join(d, v + '.jsonl'))
            row = {'set': key, 'variant': v, 'n': len(res)}
            fixed, okboth = [], []
            errc = {}
            for g in GRPS:
                ids = [i for i in base if idx[i]['grp'] == g]
                bf = [i for i in ids if not ok(base[i])]
                fixed_g = [i for i in bf if ok(res.get(i))]
                broke_g = [i for i in ids if ok(base[i]) and i in res and not ok(res[i])]
                row[f'{g}_base_fail'] = len(bf)
                row[f'{g}_fixed'] = len(fixed_g)
                row[f'{g}_broke'] = len(broke_g)
                fixed += [(g, i) for i in fixed_g]
                okboth += [i for i in ids if ok(base[i]) and ok(res.get(i))]
                for i in broke_g:
                    r = res[i]
                    br.write(f"{key}\t{v}\t{i}\t{g}\t{r.get('error_name')}\t{r.get('wall_time')}\t"
                             f"{base[i].get('path_len')}\t{idx[i]['area']}\t{idx[i]['dist']}\t{idx[i]['src']}\n")
            for r in res.values():
                if not ok(r):
                    errc[r.get('error_name')] = errc.get(r.get('error_name'), 0) + 1
            fr = [res[i] for _, i in fixed]
            row['fixed_rev'] = sum(1 for r in fr if r.get('n_reverse_steps', 0) > 0)
            row['fixed_fpcol'] = sum(1 for r in fr if r.get('path_fp_collide', 0) > 0)
            row['fixed_enderr>2cm'] = sum(1 for r in fr if (r.get('end_err_pos') or 0) > 0.02)
            row['fixed_yawerr>3'] = sum(1 for r in fr if (r.get('end_err_yaw_deg') or 0) > 3)
            for g, i in fixed:
                r = res[i]
                fx.write(f"{key}\t{v}\t{i}\t{g}\t{base[i].get('error_name')}\t{base[i].get('wall_time')}\t"
                         f"{r.get('wall_time')}\t{r.get('path_len')}\t{r.get('n_reverse_steps')}\t"
                         f"{r.get('path_fp_collide')}\t{r.get('end_err_pos')}\t{r.get('end_err_yaw_deg')}\t"
                         f"{idx[i]['area']}\t{idx[i]['dist']}\t{idx[i]['src']}\n")
            ratios = [res[i]['path_len'] / base[i]['path_len'] for i in okboth
                      if base[i].get('path_len')]
            okr = [res[i] for i in okboth]
            row['ok_len_ratio_med'] = med(ratios)
            row['ok_len_ratio_p95'] = p95(ratios)
            row['ok_rev_paths'] = sum(1 for r in okr if r.get('n_reverse_steps', 0) > 0)
            row['ok_fpcol_paths'] = sum(1 for r in okr if r.get('path_fp_collide', 0) > 0)
            row['ok_enderr>2cm'] = sum(1 for r in okr if (r.get('end_err_pos') or 0) > 0.02)
            okw = [r['wall_time'] for r in res.values() if ok(r)]
            fw = [r['wall_time'] for r in res.values() if not ok(r)]
            row['ok_wall_med'] = med(okw)
            row['ok_wall_p95'] = p95(okw)
            row['fail_wall_med'] = med(fw)
            row['all_wall_p95'] = p95([r['wall_time'] for r in res.values()])
            row['err_counts'] = json.dumps(errc, sort_keys=True)
            summ.write('\t'.join(str(row.get(c, '')) for c in cols) + '\n')
            print(f"{v:12s} " + ' '.join(f"{row[g + '_fixed']:>4}/{row[g + '_broke']:<4}" for g in GRPS) +
                  f"  {row['fixed_rev']:>5} {row['fixed_fpcol']:>5}  {row['ok_len_ratio_med']!s:>6}/{row['ok_len_ratio_p95']!s:<6}"
                  f" {row['ok_wall_med']!s:>6}/{row['ok_wall_p95']!s:<6} {row['fail_wall_med']!s:>6}")
    # DF(+IN) case 별: 어떤 변형이 고쳤나
    mx = open(os.path.join(OUT, 'rc_case_matrix.tsv'), 'w')
    mx.write('set\tidx\tgrp\tarea\tdist\tstart_clear_insc\tgoal_clear_insc\tbase_err\tbase_wall\tfixed_by\tsrc\n')
    for key in ('r003', 'r005', 'r005mm'):
        d = os.path.join(ROOT, key)
        if not os.path.exists(os.path.join(d, 'base.jsonl')):
            continue
        idx = index(key)
        base = load(os.path.join(d, 'base.jsonl'))
        allv = {f[:-6]: load(os.path.join(d, f)) for f in sorted(os.listdir(d))
                if f.endswith('.jsonl') and f[:-6] not in ('base',)}
        for i, b in sorted(base.items()):
            if idx[i]['grp'] not in ('DF', 'IN') or ok(b):
                continue
            fb = [v for v, rr in allv.items() if ok(rr.get(i))]
            x = idx[i]
            mx.write(f"{key}\t{i}\t{x['grp']}\t{x['area']}\t{x['dist']}\t{x['start_clear_insc']}\t"
                     f"{x['goal_clear_insc']}\t{b.get('error_name')}\t{b.get('wall_time')}\t{','.join(fb)}\t{x['src']}\n")
    print(f'\n-> {OUT}/rc_summary.tsv, rc_fixed_cases.tsv, rc_broken_cases.tsv, rc_case_matrix.tsv')


if __name__ == '__main__':
    main()
