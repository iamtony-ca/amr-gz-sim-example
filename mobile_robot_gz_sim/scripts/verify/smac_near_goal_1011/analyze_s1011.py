#!/usr/bin/env python3
"""10-11 staged sweep (runs/s1011/*) 분석.

입력: runs/s1011/<run>/{dyn,static,dyn_fail_oracle,dyn_dfeas_perturb,static_dfeas_perturb}.jsonl
출력 (runs/s1011/analysis/):
  summary_table.tsv        run x server 별 범주 수
  dfeas_cases.tsv          FAIL_DUBINS_FEASIBLE 전체 (+ 섭동 결과, bin class)
  examples.tsv             대표 사례 (start/goal pose, 재현 명령 인자)
  patterns.txt             FAIL_DUBINS_FEASIBLE 의 거리·방위·yaw·clearance·해상도·error code 분포 (분모 = 보낸 수)
  perturb.tsv              섭동 시험 case 별 성공 변형 수
  fail_oracle.tsv          곡선 판정 실패의 oracle 재질의 결과 (재분류)
사용: python3 analyze_s1011.py [runs/s1011]
"""
import collections
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'runs', 's1011')
OUT = os.path.join(ROOT, 'analysis')
os.makedirs(OUT, exist_ok=True)

BIN = 2.5   # 144 bins
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
import sweep_planner as sp  # noqa: E402

_GRIDS = {}


def grid_for(rd, server, extra_pad, point=False):
    key = (rd, server, extra_pad, point)
    if key not in _GRIDS:
        d = np.load(os.path.join(rd, server + '_costmap.npz'))
        c = d['cost']
        if point:   # 점 로봇: center cost < 253 만 (inscribed 반경 원판 로봇 = '회전 반경 곡선이 들어갈 공간' 직관)
            fp = [(0.0, 0.0)] * 4
        else:
            fp = sp.padded_footprint([(0.32, 0.315), (0.32, -0.315), (-0.315, -0.315), (-0.315, 0.315)],
                                     0.02 + extra_pad)
        _GRIDS[key] = sp.Grid(c.ravel(), c.shape[1], c.shape[0], float(d['res']), float(d['origin'][0]),
                              float(d['origin'][1]), fp)
    return _GRIDS[key]


def margin_cells(rd, server, r):
    """footprint 를 1 cell, 2 cell 더 키워도 충돌 없는 Dubins 곡선이 있는지 -> 여유(cell)"""
    res = r['res']
    s = (r['sx'], r['sy'], math.radians(r['syaw_deg']))
    g = (r['gx'], r['gy'], math.radians(r['gyaw_deg']))
    m = 0
    for k in (1, 2):
        gr = grid_for(rd, server, k * res)
        if sp.feasibility(gr, s, g, 0.3, res / 2.0, 'dubins')['any_free']:
            m = k
        else:
            break
    return m


def endpoint_tight(rd, server, r):
    """start/goal footprint 를 1 cell 키우면 충돌하는가 -> 'S','G','SG' 또는 ''"""
    gr = grid_for(rd, server, r['res'])
    out = ''
    if gr.in_collision(np.array([[r['sx'], r['sy'], math.radians(r['syaw_deg'])]]))[0]:
        out += 'S'
    if gr.in_collision(np.array([[r['gx'], r['gy'], math.radians(r['gyaw_deg'])]]))[0]:
        out += 'G'
    return out


def center_only_dubins(rd, server, r):
    res = r['res']
    s = (r['sx'], r['sy'], math.radians(r['syaw_deg']))
    g = (r['gx'], r['gy'], math.radians(r['gyaw_deg']))
    return sp.feasibility(grid_for(rd, server, 0.0, point=True), s, g, 0.3, res / 2.0, 'dubins')['any_free']


def load(path):
    if not os.path.exists(path):
        return None, []
    meta, recs = None, []
    for line in open(path):
        r = json.loads(line)
        if r.get('meta'):
            meta = r
        else:
            recs.append(r)
    return meta, recs


def run_tag(run):
    if 'resparam' in run:
        return 'res_mismatch(map0.05/param0.03)'
    return ''


def eff_R_cells(run, res):
    # smac configure 시 해상도: resparam 은 0.03, 나머지는 지도 해상도
    cres = 0.03 if 'resparam' in run else res
    return 0.3 / cres


def increments(Rc):
    return math.ceil(2.0 * math.asin(math.sqrt(2.0) / (2.0 * Rc)) / math.radians(BIN))


def ybin(deg):
    return int(round((deg % 360.0) / BIN)) % 144


def bin_class(r, run):
    inc = increments(eff_R_cells(run, r['res']))
    return (ybin(r['gyaw_deg']) - ybin(r['syaw_deg'])) % inc, inc


def sector(b):
    b = b % 360.0
    if b < 22.5 or b >= 337.5:
        return 'front'
    if b < 67.5:
        return 'front-left'
    if b < 112.5:
        return 'left'
    if b < 157.5:
        return 'back-left'
    if b < 202.5:
        return 'back'
    if b < 247.5:
        return 'back-right'
    if b < 292.5:
        return 'right'
    return 'front-right'


def relyaw_bin(g):
    g = (g + 180.0) % 360.0 - 180.0   # -180..180
    a = abs(g)
    for lim, name in ((15, '|dyaw|<15'), (45, '15-45'), (90, '45-90'), (135, '90-135'), (181, '135-180')):
        if a < lim:
            return name
    return '135-180'


def dist_bin(d):
    for lo, hi in ((0, 0.5), (0.5, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 2.5), (2.5, 3.01)):
        if lo <= d < hi:
            return f'{lo:.1f}-{hi:.1f}'
    return '>3'


def clr_bin(c):
    if c is None or c != c:
        return 'nan'
    for lim in (0.1, 0.2, 0.3, 0.5, 1.0):
        if c < lim:
            return f'<{lim}'
    return '>=1.0'


def main():
    runs = sorted(d for d in os.listdir(ROOT) if os.path.isdir(os.path.join(ROOT, d)) and d != 'analysis')
    table = []
    sent_all = []   # (run, rec)
    dfeas = []
    perturb_rows = []
    oracle_rows = []
    for run in runs:
        rd = os.path.join(ROOT, run)
        # oracle 재질의 결과로 재분류할 map: src idx -> category
        _m, orc = load(os.path.join(rd, 'dyn_fail_oracle.jsonl'))
        reclass = {}
        for r in orc:
            src_idx = int(r['case_src'].split('#')[1])
            reclass[src_idx] = r
            oracle_rows.append((run, r))
        for server in ('dyn', 'static'):
            meta, recs = load(os.path.join(rd, server + '.jsonl'))
            if meta is None:
                continue
            cnt = collections.Counter()
            for r in recs:
                cat = r['category']
                if server == 'dyn' and r['idx'] in reclass and cat != 'OK':
                    o = reclass[r['idx']]
                    r['oracle_recheck'] = o['category']
                    r['oracle_recheck_err'] = o.get('error_name')
                    # 재질의에서 planner 결과가 달라졌으면 표시 (재현성)
                    r['recheck_same_err'] = o.get('error_name') == r.get('error_name')
                    if o['category'] != cat and o['category'] != 'OK':
                        cat = o['category']
                        r['category_final'] = cat
                cnt[cat] += 1
                if not cat.startswith('SKIP'):
                    sent_all.append((run, server, r, cat))
                if cat == 'FAIL_DUBINS_FEASIBLE':
                    dfeas.append((run, server, r))
            sent = sum(v for k, v in cnt.items() if not k.startswith('SKIP'))
            row = {'run': run, 'server': server, 'res': meta['res'], 'note': run_tag(run),
                   'combos': len(recs), 'sent': sent}
            for k in ('OK', 'FAIL_DUBINS_FEASIBLE', 'FAIL_RS_ONLY_FEASIBLE', 'FAIL_NO_FEASIBLE_FOUND'):
                row[k] = cnt.get(k, 0)
            row['skips'] = sum(v for k, v in cnt.items() if k.startswith('SKIP'))
            row['fail_err'] = dict(collections.Counter(r.get('error_name') for (_ru, _s, r, c) in sent_all
                                                       if _ru == run and _s == server and c.startswith('FAIL')))
            table.append(row)
        for pserver in ('dyn', 'static'):
            _m, pr = load(os.path.join(rd, pserver + '_dfeas_perturb.jsonl'))
            byc = collections.defaultdict(list)
            for r in pr:
                byc[r['case_id']].append(r)
            for cid, rs in sorted(byc.items()):
                orig = [r for r in rs if r['case_variant'] == 0]
                var = [r for r in rs if r['case_variant'] != 0 and not r['category'].startswith('SKIP')]
                ok = [r['case_variant_name'] for r in var if r['category'] == 'OK']
                o = orig[0] if orig else rs[0]
                perturb_rows.append({
                    'run': run, 'server': pserver, 'case_id': cid, 'src': o['case_src'],
                    'orig_repro': (o['category'] != 'OK') if orig else None,
                    'n_var': len(var), 'n_var_ok': len(ok), 'ok_variants': ','.join(ok),
                    'start': f"{o['sx']:.3f},{o['sy']:.3f},{o['syaw_deg']:.2f}",
                    'goal': f"{o['gx']:.3f},{o['gy']:.3f},{o['gyaw_deg']:.2f}", 'dist': o['dist']})

    # ---------------- summary table
    cols = ['run', 'server', 'res', 'note', 'combos', 'sent', 'OK', 'FAIL_DUBINS_FEASIBLE', 'FAIL_RS_ONLY_FEASIBLE',
            'FAIL_NO_FEASIBLE_FOUND', 'skips', 'fail_err']
    with open(os.path.join(OUT, 'summary_table.tsv'), 'w') as f:
        f.write('\t'.join(cols) + '\n')
        for r in table:
            f.write('\t'.join(str(r[c]) for c in cols) + '\n')

    # ---------------- perturb
    pidx = {(p['run'], p['server'], p['src']): p for p in perturb_rows}
    pcols = ['run', 'server', 'case_id', 'src', 'orig_repro', 'n_var', 'n_var_ok', 'ok_variants', 'start', 'goal', 'dist']
    with open(os.path.join(OUT, 'perturb.tsv'), 'w') as f:
        f.write('\t'.join(pcols) + '\n')
        for p in perturb_rows:
            f.write('\t'.join(str(p[c]) for c in pcols) + '\n')

    # ---------------- dfeas cases
    dcols = ['run', 'server', 'res', 'idx', 'area', 'sx', 'sy', 'syaw_deg', 'gx', 'gy', 'gyaw_deg', 'dist', 'bearing_deg',
             'gyaw_rel_deg', 'error_name', 'wall_time', 'feasible_by', 'dubins_shortest_len', 'dubins_shortest_word',
             'dubins_shortest_free', 'dubins_free_len', 'dubins_free_word', 'rs_shortest_len', 'ae_len_ok',
             'start_clear', 'goal_clear', 'start_clear_insc', 'goal_clear_insc', 'bin_class', 'inc',
             'margin_cells', 'endpoint_tight', 'perturb_ok', 'perturb_n', 'perturb_ok_variants', 'or_dubin_ok', 'or_rs_ok']
    with open(os.path.join(OUT, 'dfeas_cases.tsv'), 'w') as f:
        f.write('\t'.join(dcols) + '\n')
        for run, server, r in dfeas:
            r['margin_cells'] = margin_cells(os.path.join(ROOT, run), server, r) if r.get('dubins_any_free') else 'oracle'
            r['endpoint_tight'] = endpoint_tight(os.path.join(ROOT, run), server, r)
            bc, inc = bin_class(r, run)
            r['bin_class'], r['inc'] = bc, inc
            p = pidx.get((run, server, f"{server}.jsonl#{r['idx']}"))
            r['perturb_ok'] = p['n_var_ok'] if p else ''
            r['perturb_n'] = p['n_var'] if p else ''
            r['perturb_ok_variants'] = p['ok_variants'] if p else ''
            f.write('\t'.join(str(r.get(c, '')) if c not in ('run', 'server') else (run if c == 'run' else server)
                              for c in dcols) + '\n')

    # ---------------- patterns
    lines = []
    P = lines.append
    P('# FAIL_DUBINS_FEASIBLE 분포 (값 = 해당 범주 수 / 같은 조건에서 보낸 수)\n')
    groups = collections.defaultdict(list)
    for run, server, r, cat in sent_all:
        groups[(run, server)].append((r, cat))
    keyfns = [
        ('dist[m]', lambda r, run: dist_bin(r['dist'])),
        ('bearing(start 기준)', lambda r, run: sector(r['bearing_deg'])),
        ('goal yaw - start yaw', lambda r, run: relyaw_bin(r['gyaw_rel_deg'])),
        ('area', lambda r, run: r['area']),
        ('goal_clear_insc[m]', lambda r, run: clr_bin(r.get('goal_clear_insc'))),
        ('start_clear_insc[m]', lambda r, run: clr_bin(r.get('start_clear_insc'))),
        ('bin_class((gbin-sbin)%inc)', lambda r, run: '%d/%d' % bin_class(r, run)),
        ('dubins_shortest_free', lambda r, run: str(r.get('dubins_shortest_free'))),
        ('ae_len_ok(Dubins최단<=1.5m)', lambda r, run: str(r.get('ae_len_ok'))),
        ('yaw_sampling', lambda r, run: r.get('yaw_sampling', '')),
    ]
    for (run, server), items in sorted(groups.items()):
        tot = len(items)
        nd = sum(1 for r, c in items if c == 'FAIL_DUBINS_FEASIBLE')
        P(f'\n## {run} / {server}: 보낸 {tot}, FAIL_DUBINS_FEASIBLE {nd}')
        if nd == 0:
            continue
        for name, fn in keyfns:
            tot_c = collections.Counter(fn(r, run) for r, c in items)
            sel_c = collections.Counter(fn(r, run) for r, c in items if c == 'FAIL_DUBINS_FEASIBLE')
            parts = [f'{k}:{sel_c[k]}/{tot_c[k]}' for k in sorted(tot_c, key=str) if sel_c[k] or tot_c[k]]
            P(f'  {name:28s} ' + ', '.join(parts))
        ec = collections.Counter((r.get('error_name'), round(r.get('wall_time') or 0, 1) >= 4.5)
                                 for r, c in items if c == 'FAIL_DUBINS_FEASIBLE')
        P('  error_name(wall>=4.5s)      ' + ', '.join(f'{k[0]}{"(slow)" if k[1] else ""}:{v}' for k, v in ec.items()))
        fb = collections.Counter(r.get('feasible_by') for r, c in items if c == 'FAIL_DUBINS_FEASIBLE')
        P('  feasible_by                 ' + ', '.join(f'{k}:{v}' for k, v in fb.items()))
    # 직관 검사: 실패 중 '점 로봇(inscribed 원판) Dubins r=0.3' 로는 갈 수 있는 비율
    P('\n# 실패 범주별: 점 로봇(center cost<253) Dubins r=0.3 곡선 존재 수 / 실패 수  '
      '(= 사람이 "회전 반경 곡선이 들어갈 공간이 있다" 고 볼 만한 경우)')
    intuit_rows = []
    for (run, server), items in sorted(groups.items()):
        parts = []
        for catname in ('FAIL_DUBINS_FEASIBLE', 'FAIL_RS_ONLY_FEASIBLE', 'FAIL_NO_FEASIBLE_FOUND'):
            fs = [r for r, c in items if c == catname]
            n = 0
            for r in fs:
                ok = center_only_dubins(os.path.join(ROOT, run), server, r)
                r['dubins_center_free'] = ok
                n += ok
                if ok and catname != 'FAIL_DUBINS_FEASIBLE':
                    intuit_rows.append((run, server, catname, r))
            parts.append(f'{catname.replace("FAIL_", "")}:{n}/{len(fs)}')
        P(f'  {run}/{server}: ' + ', '.join(parts))
    icols = ['run', 'server', 'category', 'area', 'sx', 'sy', 'syaw_deg', 'gx', 'gy', 'gyaw_deg', 'dist',
             'bearing_deg', 'gyaw_rel_deg', 'error_name', 'wall_time', 'dubins_shortest_len', 'dubins_shortest_word',
             'rs_free_word', 'rs_free_len', 'start_clear_insc', 'goal_clear_insc']
    with open(os.path.join(OUT, 'intuitive_fail.tsv'), 'w') as f:
        f.write('\t'.join(icols) + '\n')
        for run, server, cat, r in intuit_rows:
            r2 = dict(r, run=run, server=server, category=cat)
            f.write('\t'.join(str(r2.get(c, '')) for c in icols) + '\n')
    # 직관형 실패(INTUITIVE) 분포: footprint 로는 Dubins 불가, 점 로봇으로는 Dubins 가능
    P('\n# INTUITIVE 실패 분포 (RS_ONLY/NO_FEASIBLE 중 점 로봇 Dubins 곡선이 있는 것; 값 = 수/보낸 수)')
    for (run, server), items in sorted(groups.items()):
        sel = [r for r, c in items if c in ('FAIL_RS_ONLY_FEASIBLE', 'FAIL_NO_FEASIBLE_FOUND') and r.get('dubins_center_free')]
        P(f'\n## {run} / {server}: 보낸 {len(items)}, INTUITIVE {len(sel)}')
        ids = set(id(r) for r in sel)
        for name, fn in keyfns[:7]:
            tot_c = collections.Counter(fn(r, run) for r, c in items)
            sel_c = collections.Counter(fn(r, run) for r in sel)
            P(f'  {name:28s} ' + ', '.join(f'{k}:{sel_c[k]}/{tot_c[k]}' for k in sorted(tot_c, key=str)))
        ec = collections.Counter(r.get('error_name') for r in sel)
        P('  error_name                  ' + ', '.join(f'{k}:{v}' for k, v in ec.items()))
        del ids
    # 전체 실패 범주 error code
    P('\n# 전체 실패 범주별 error_name')
    for (run, server), items in sorted(groups.items()):
        c = collections.Counter((cat, r.get('error_name')) for r, cat in items if cat.startswith('FAIL'))
        P(f'  {run}/{server}: ' + ', '.join(f'{k[0].replace("FAIL_", "")}:{k[1]}={v}' for k, v in sorted(c.items())))
    open(os.path.join(OUT, 'patterns.txt'), 'w').write('\n'.join(lines) + '\n')

    # ---------------- oracle recheck
    ocols = ['run', 'src', 'src_category', 'category', 'error_name', 'or_dubin_ok', 'or_dubin_error_name',
             'or_dubin_wall_time', 'or_rs_ok', 'or_rs_error_name', 'or_rs_wall_time', 'or_rs_n_reverse_steps', 'dist',
             'bearing_deg', 'gyaw_rel_deg', 'area', 'sx', 'sy', 'syaw_deg', 'gx', 'gy', 'gyaw_deg']
    with open(os.path.join(OUT, 'fail_oracle.tsv'), 'w') as f:
        f.write('\t'.join(ocols) + '\n')
        for run, r in oracle_rows:
            r2 = dict(r, run=run, src=r['case_src'], src_category=r.get('case_src_category'))
            f.write('\t'.join(str(r2.get(c, '')) for c in ocols) + '\n')

    # ---------------- examples: run/server 별 대표 (Dubins 자유 곡선 짧은 순, 섭동 결과 포함)
    ex = []
    by = collections.defaultdict(list)
    for run, server, r in dfeas:
        by[(run, server)].append(r)
    for k, rs in sorted(by.items()):
        rs.sort(key=lambda r: (r.get('dubins_free_len') or 99, r['dist']))
        ex += [(k[0], k[1], r) for r in rs[:8]]
    ecols = ['run', 'server', 'res', 'area', 'start(x,y,yaw°)', 'goal(x,y,yaw°)', 'dist', 'bearing', 'dyaw',
             'error', 'wall_s', 'dubins_free', 'dubins_shortest(free?)', 'clear_insc s/g', 'margin_cells', 'endpoint_tight(+1cell)', 'bin_class',
             'perturb_ok/n', 'repro_args']
    with open(os.path.join(OUT, 'examples.tsv'), 'w') as f:
        f.write('\t'.join(ecols) + '\n')
        for run, server, r in ex:
            args = (f"--server {'static' if server == 'static' else 'dynamic'} "
                    f"--starts=\"{r['sx']},{r['sy']},{r['syaw_deg']}\" --dists {r['dist']} "
                    f"--bearings {r['bearing_deg']} --goal-yaws {r['gyaw_rel_deg']}")
            f.write('\t'.join(str(v) for v in [
                run, server, r['res'], r['area'], f"{r['sx']:.3f},{r['sy']:.3f},{r['syaw_deg']:.2f}",
                f"{r['gx']:.3f},{r['gy']:.3f},{r['gyaw_deg']:.2f}", f"{r['dist']:.2f}", f"{r['bearing_deg']:.0f}",
                f"{(r['gyaw_rel_deg'] + 180) % 360 - 180:.0f}", r.get('error_name'), r.get('wall_time'),
                f"{r.get('dubins_free_word')}:{r.get('dubins_free_len')}",
                f"{r.get('dubins_shortest_word')}:{r.get('dubins_shortest_len')}({r.get('dubins_shortest_free')})",
                f"{r.get('start_clear_insc')}/{r.get('goal_clear_insc')}", r['margin_cells'], r['endpoint_tight'] or '-', f"{r['bin_class']}/{r['inc']}",
                f"{r['perturb_ok']}/{r['perturb_n']}", args]) + '\n')

    # ---------------- flip 표본 (OK 포함 무작위 질의에 작은 섭동)
    fl = ['\n# flip 표본: 원래 질의 결과(OK/FAIL) 와 다른 결과가 나온 변형이 있는 case 수']
    for run in runs:
        _m, fr = load(os.path.join(ROOT, run, 'dyn_flip.jsonl'))
        if not fr:
            continue
        byc = collections.defaultdict(list)
        for r in fr:
            byc[r['case_id']].append(r)
        stat = collections.Counter()
        vstat = collections.Counter()
        flips = []
        for cid, rs in byc.items():
            o = [r for r in rs if r['case_variant'] == 0]
            if not o or o[0]['category'].startswith('SKIP'):
                continue
            o_ok = o[0]['category'] == 'OK'
            var = [r for r in rs if r['case_variant'] != 0 and not r['category'].startswith('SKIP')]
            diff = [r for r in var if (r['category'] == 'OK') != o_ok]
            stat[('OK' if o_ok else 'FAIL', bool(diff))] += 1
            vstat[('OK' if o_ok else 'FAIL')] += len(var)
            vstat[('OK' if o_ok else 'FAIL') + '_diff'] += len(diff)
            if diff:
                flips.append((o[0], diff))
        fl.append(f'  {run}: 원래 OK {stat[("OK", False)] + stat[("OK", True)]}건 중 섭동으로 실패가 나온 case '
                  f'{stat[("OK", True)]} (변형 {vstat["OK_diff"]}/{vstat["OK"]}); 원래 FAIL '
                  f'{stat[("FAIL", False)] + stat[("FAIL", True)]}건 중 섭동으로 성공이 나온 case {stat[("FAIL", True)]} '
                  f'(변형 {vstat["FAIL_diff"]}/{vstat["FAIL"]})')
        for o, diff in flips[:12]:
            fl.append(f"    {o['category']:24s} s=({o['sx']:.3f},{o['sy']:.3f},{o['syaw_deg']:.2f}) "
                      f"g=({o['gx']:.3f},{o['gy']:.3f},{o['gyaw_deg']:.2f}) d={o['dist']:.2f} err={o.get('error_name')} "
                      f"-> " + ', '.join(f"{d['case_variant_name']}:{d['category'].replace('FAIL_', '')}/{d.get('error_name')}"
                                         for d in diff))
    open(os.path.join(OUT, 'patterns.txt'), 'a').write('\n'.join(fl) + '\n')

    print(open(os.path.join(OUT, 'summary_table.tsv')).read())
    print(open(os.path.join(OUT, 'patterns.txt')).read())
    print('perturb cases', len(perturb_rows), 'dfeas', len(dfeas), '->', OUT)


if __name__ == '__main__':
    main()
