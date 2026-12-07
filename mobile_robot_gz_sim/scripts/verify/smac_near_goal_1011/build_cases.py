#!/usr/bin/env python3
"""episodes_geo.tsv -> cases_<map>.tsv : 재현용 고유 (start, goal) 쌍.

cfg  : 그 로그의 Smac configure 해상도 (lookup 400 = 0.05 정상, 666 = 0.03 으로 configure -> 실효 회전반경 0.5 m)
reach: static costmap(inflation 0.7) 에서 center cost < 253 칸의 8-연결로 start-goal 이 이어지는가
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import csv, os, sys
from collections import defaultdict
import numpy as np
from scipy import ndimage
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geom import Costmap
HERE = os.path.dirname(os.path.abspath(__file__))
MAPS = _SP.PKG + '/maps'
mapname = sys.argv[1] if len(sys.argv) > 1 else 'net_grid34'
L = {}
for l in open(os.path.join(HERE, 'lookup_sizes.tsv')):
    f, s = l.rstrip('\n').split('\t')
    L[f] = ('666' if 'static_nav.static_planner_server=666' in s else '400',
            '666' if ' planner_server=666' in s else '400')
cm = Costmap(os.path.join(MAPS, mapname + '.yaml'), os.path.join(MAPS, mapname + '_keepout.yaml'), 0.7)
lab, _ = ndimage.label(cm.cost < 253, structure=np.ones((3, 3)))
def label_at(x, y):
    mx, my = cm.w2m(x, y)
    ix, iy = int(mx + 0.5), int(my + 0.5)
    if 0 <= ix < cm.w and 0 <= iy < cm.h:
        return lab[iy, ix]
    return 0
ok = lambda v: v.startswith('ok') or v == 'free'
g = defaultdict(list)
for r in csv.DictReader(open(os.path.join(HERE, 'episodes_geo.tsv')), delimiter='\t'):
    if r['map'] != mapname + '.yaml' or r['mask'] != mapname + '_keepout.yaml':
        continue
    if r['why'] not in ('no valid path found', 'Start occupied'):
        continue
    st, dy = L.get('%s/%s.log' % (r['run'], r['robot']), ('?', '?'))
    r['cfg'] = st if r['planner'] == 'StaticGridBased' else dy
    k = (r['sx'], r['sy'], r['yaw_s'], r['gx'], r['gy'], r['yaw_g'])
    g[k].append(r)
cols = ['id', 'sx', 'sy', 'yaw_s', 'gx', 'gy', 'yaw_g', 'n_ep', 'n_fail', 'planners', 'whys', 'cfgs', 'reach',
        's_start', 's_goal', 's_dub', 's_dub_len', 'dist', 'fwd', 'left', 'dpsi', 'start_kind', 'near_robot_goal', 'example']
with open(os.path.join(HERE, 'cases_%s.tsv' % mapname), 'w') as o:
    o.write('\t'.join(cols) + '\n')
    for i, (k, v) in enumerate(sorted(g.items(), key=lambda x: -len(x[1]))):
        r = v[0]
        ls, lg = label_at(float(k[0]), float(k[1])), label_at(float(k[3]), float(k[4]))
        reach = 'yes' if ls and ls == lg else ('start_blocked' if not ls else ('goal_blocked' if not lg else 'no'))
        vals = ['c%05d' % i, *k, len(v), sum(int(x['n']) for x in v),
                '+'.join(sorted(set(x['planner'] for x in v))), '+'.join(sorted(set(x['why'][:12] for x in v))),
                '+'.join(sorted(set(x['cfg'] for x in v))), reach, r['s_start'], r['s_goal'], r['s_dub'], r['s_dub_len'],
                r['dist'], r['fwd'], r['left'], r['dpsi'], r['start_kind'], min((x['near_robot_goal'] for x in v), key=lambda s: float(s) if s else 99),
                '%s/%s.log:%s' % (r['run'], r['robot'], r['line'])]
        o.write('\t'.join(str(x) for x in vals) + '\n')
print('cases', len(g))
