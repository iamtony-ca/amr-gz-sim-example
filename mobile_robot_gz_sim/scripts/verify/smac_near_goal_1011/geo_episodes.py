#!/usr/bin/env python3
"""episodes.tsv 의 GridBased / StaticGridBased episode 에 기하 판정을 붙인다 -> episodes_geo.tsv

static : 지도 + keepout + inflation 0.7 (static_nav 와 같은 구성)
dyn    : static 에 '그 시각 다른 로봇 footprint' 를 LETHAL 로 더하고 inflation 0.61 (global_costmap 근사)
          (agent_layer / obstacle_layer 실제 모양과 다를 수 있다 — 근사)
판정
  s_start / s_goal : start/goal 자세가 Smac 충돌 판정에 걸리는지
  s_dub            : 충돌 없는 전진 Dubins(r=0.3) 단어 (없으면 '-')
  d_*              : dyn 기준 같은 판정
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geom import Costmap, dubins_free  # noqa: E402
import mine_episodes as me  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
MAPS = _SP.PKG + '/maps'
PLANNERS = {'GridBased', 'StaticGridBased'}
OTHER_FP = [(0.32, 0.315), (0.32, -0.315), (-0.315, -0.315), (-0.315, 0.315)]

_cm = {}


def static_cm(mp, mk, infl):
    key = (mp, mk, infl)
    if key not in _cm:
        mky = os.path.join(MAPS, mk) if mk and mk != 'none' else None
        _cm[key] = Costmap(os.path.join(MAPS, mp), mky, infl)
    return _cm[key]


def robots_mask(cm, others):
    m = np.zeros(cm.cost.shape, dtype=bool)
    for x, y, ywd in others:
        th = math.radians(ywd)
        c, s = math.cos(th), math.sin(th)
        r = 0.46
        ix0, ix1 = int((x - r - cm.ox) / cm.res), int((x + r - cm.ox) / cm.res) + 1
        iy0, iy1 = int((y - r - cm.oy) / cm.res), int((y + r - cm.oy) / cm.res) + 1
        for iy in range(max(iy0, 0), min(iy1, cm.h)):
            for ix in range(max(ix0, 0), min(ix1, cm.w)):
                wx = cm.ox + (ix + 0.5) * cm.res - x
                wy = cm.oy + (iy + 0.5) * cm.res - y
                lx, ly = wx * c + wy * s, -wx * s + wy * c
                if -0.315 <= lx <= 0.32 and -0.315 <= ly <= 0.315:
                    m[iy, ix] = True
    return m


def main():
    rows = list(csv.DictReader(open(os.path.join(HERE, 'episodes.tsv')), delimiter='\t'))
    cols = list(rows[0].keys()) + ['s_start', 's_goal', 's_dub', 's_dub_len', 's_block',
                                   'd_start', 'd_goal', 'd_dub', 'd_dub_len', 'd_block', 'n_others']
    n = 0
    with open(os.path.join(HERE, 'episodes_geo.tsv'), 'w') as o:
        o.write('\t'.join(cols) + '\n')
        for r in rows:
            if r['planner'] not in PLANNERS:
                continue
            if r['yaw_s'] == '' or r['yaw_g'] == '':
                continue
            if not r['map'].endswith('.yaml') or not os.path.exists(os.path.join(MAPS, r['map'])):
                continue
            sx, sy, gx, gy = map(float, (r['sx'], r['sy'], r['gx'], r['gy']))
            q0 = (sx, sy, math.radians(float(r['yaw_s'])))
            q1 = (gx, gy, math.radians(float(r['yaw_g'])))
            cs = static_cm(r['map'], r['mask'], 0.7)
            ss = cs.in_collision(*q0)[1]
            sg = cs.in_collision(*q1)[1]
            dname, dlen, blk = dubins_free(cs, q0, q1, 0.3, skip_start=0.0)
            # dyn 근사
            poses = me.load_poses(r['run'])
            t = me.ts2epoch(r['ts']) % 86400
            others = []
            for rb in poses:
                if rb == r['robot']:
                    continue
                p = me.pose_at(poses, rb, t)
                if p:
                    others.append(p)
            base = static_cm(r['map'], r['mask'], 0.61)
            if others:
                from geom import Costmap as CM
                cd = CM.__new__(CM)
                cd.__dict__.update(base.__dict__)
                extra = robots_mask(base, others)
                # 재팽창
                import geom as G
                from scipy import ndimage
                cost = base.base.copy()
                cost[extra] = G.LETHAL
                lethal = cost >= G.LETHAL
                dist = ndimage.distance_transform_edt(~lethal) * base.res
                infl = np.zeros_like(cost)
                sel = dist <= 0.61
                infl[sel] = np.clip(np.rint(252.0 * np.exp(-10.0 * (dist[sel] - G.INSCRIBED_R))), 0, 252)
                infl[dist <= G.INSCRIBED_R] = G.INSCRIBED
                infl[lethal] = G.LETHAL
                cd.cost = np.maximum(cost, infl).astype(np.int16)
            else:
                cd = base
            ds = cd.in_collision(*q0)[1]
            dg = cd.in_collision(*q1)[1]
            dn, dl, dblk = dubins_free(cd, q0, q1, 0.3, skip_start=0.0)
            vals = list(r.values()) + [ss, sg, dname or '-', dlen, blk or '', ds, dg, dn or '-', dl, dblk or '', len(others)]
            o.write('\t'.join(str(v) for v in vals) + '\n')
            n += 1
            if n % 1000 == 0:
                print(n, file=sys.stderr)
    print('done', n, file=sys.stderr)


if __name__ == '__main__':
    main()
