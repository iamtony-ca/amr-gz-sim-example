#!/usr/bin/env python3
"""재현된 케이스 목록 found_cases.tsv (클래스별, 실패 횟수 순).
열: cls src id sx sy yaw_s gx gy yaw_g dist fwd left dpsi err_r005 err_r003 err_rs err_r015 err_cfg003 n_ep n_fail example
  err_r005 : 하네스 0.05 지도(sim 과 같은 설정) 현장 GridBased/StaticGridBased
  err_r003 : 0.03 으로 다시 뽑은 지도 (현장 해상도) — static 만
  err_rs   : REEDS_SHEPP 로만 바꾼 것 (0.05)
  err_r015 : minimum_turning_radius 0.15 로만 바꾼 것 (0.05)
  err_cfg003: 0.05 지도에 0.03 으로 configure 된 경우 (실효 회전반경 0.5 m)  — cfg666 케이스만
  err 0=성공 205=Start occupied 207=exceeded max iterations 208=no valid path
"""
import csv
def load(f, key='id', col='err'):
    try:
        return {r[key]: r[col] for r in csv.DictReader(open(f), delimiter='\t')}
    except FileNotFoundError:
        return {}
r003 = load('replay/r03_base.tsv'); rs = load('replay/var_v_rs.tsv'); r015 = load('replay/var_v_r015.tsv')
c05 = load('replay/cfg666_r05.tsv'); c03 = load('replay/cfg666_r03.tsv')
cases = {r['id']: r for r in csv.DictReader(open('cases_net_grid34.tsv'), delimiter='\t')}
rows = []
for src, f in [('static', 'replay/static_cls.tsv'), ('dyn', 'replay/dyn_cls.tsv')]:
    for r in csv.DictReader(open(f), delimiter='\t'):
        if r['err'] == '0':
            continue
        i = r['id']
        rows.append([r['cls'], src, i] + [r[k] for k in ('sx', 'sy', 'yaw_s', 'gx', 'gy', 'yaw_g', 'dist', 'fwd', 'left', 'dpsi')] +
                    [r['err'], r003.get(i, '') if src == 'static' else '', rs.get(i, '') if src == 'static' else '',
                     r015.get(i, '') if src == 'static' else '', '', r['n_ep'], r['n_fail'], r['example']])
for i, e in c05.items():
    if e != '0' and c03.get(i) == '0':
        c = cases[i]
        rows.append(['R_EFF_0.5(configure 해상도)', 'static', i] + [c[k] for k in ('sx', 'sy', 'yaw_s', 'gx', 'gy', 'yaw_g', 'dist', 'fwd', 'left', 'dpsi')] +
                    [c03[i], '', '', '', e, c['n_ep'], c['n_fail'], c['example']])
rows.sort(key=lambda x: (x[0], -int(x[-2])))
cols = ['cls', 'src', 'id', 'sx', 'sy', 'yaw_s', 'gx', 'gy', 'yaw_g', 'dist', 'fwd', 'left', 'dpsi', 'err_r005', 'err_r003', 'err_rs',
        'err_r015', 'err_cfg003', 'n_ep', 'n_fail', 'example']
with open('found_cases.tsv', 'w') as o:
    o.write('\t'.join(cols) + '\n')
    for r in rows:
        o.write('\t'.join(str(v) for v in r) + '\n')
from collections import Counter
print(Counter((r[0], r[1]) for r in rows))
