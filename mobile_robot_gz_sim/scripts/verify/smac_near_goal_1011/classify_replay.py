#!/usr/bin/env python3
"""재현 결과(replay/*_res.tsv) + 기하 여유 -> 원인 분류 표 replay/<name>_cls.tsv
usage: classify_replay.py <cases.tsv> <res.tsv> <out.tsv> <inflation>
분류
  GOAL_IN_COLLISION: goal 자세 자체가 Smac 충돌 판정에 걸림 (tolerance>0 이라 'Goal occupied' 대신 탐색을 다 돌고 'no valid path')
  SAME_SPOT_TURN  : start-goal 0.15 m 미만, heading 차 20 도 이상 (제자리 yaw goal 이 몇 cm 어긋난 것. Q40 지름길은 0.5 cell 미만만)
  START_NO_EXIT   : start 에서 전진 3 primitive(직진/좌/우, r=0.3) 모두 0.10 m 안에 막힘 (Smac 'Start occupied')
  START_TRAPPED   : 전진 3 primitive 모두 0.30 m 안에 막힘 (벽/차선 끝을 보고 섬 — 전진만으로 빠져나갈 수 없음)
  GOAL_NO_ENTRY   : goal 에 '들어오는' 역방향 3 primitive 모두 0.30 m 안에 막힘 (진입 여유 부족)
  NEAR_TURN       : goal 이 1.0 m 안이고 heading 차이 45 도 이상 (전진만으로는 제자리 선회/고리 기동이 필요)
  OTHER           : 위에 해당 없음
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import csv, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geom import Costmap, primitive_clear
MAPS = _SP.PKG + '/maps'
cases_f, res_f, out_f, infl = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
cm = Costmap(MAPS + '/net_grid34.yaml', MAPS + '/net_grid34_keepout.yaml', infl)
C = {r['id']: r for r in csv.DictReader(open(cases_f), delimiter='\t')}
rows = list(csv.DictReader(open(res_f), delimiter='\t'))
with open(out_f, 'w') as o:
    cols = ['id', 'err', 'time_s', 'cls', 'dep_S', 'dep_L', 'dep_R', 'app_S', 'app_L', 'app_R'] + [k for k in C[rows[0]['id']].keys() if k != 'id']
    o.write('\t'.join(cols) + '\n')
    for r in rows:
        c = C[r['id']]
        s = (float(c['sx']), float(c['sy']), math.radians(float(c['yaw_s'])))
        g = (float(c['gx']), float(c['gy']), math.radians(float(c['yaw_g'])))
        dep = primitive_clear(cm, s, forward=True)
        app = primitive_clear(cm, g, forward=False)
        dpsi = abs((math.degrees(g[2] - s[2]) + 180) % 360 - 180)
        dist = math.hypot(g[0] - s[0], g[1] - s[1])
        if cm.in_collision(*g)[0]:
            cls = 'GOAL_IN_COLLISION'
        elif dist < 0.15 and dpsi >= 20:
            cls = 'SAME_SPOT_TURN'
        elif max(dep) < 0.10:
            cls = 'START_NO_EXIT'
        elif max(dep) < 0.30:
            cls = 'START_TRAPPED'
        elif max(app) < 0.30:
            cls = 'GOAL_NO_ENTRY'
        elif dist < 1.0 and dpsi >= 45:
            cls = 'NEAR_TURN'
        else:
            cls = 'OTHER'
        o.write('\t'.join(str(v) for v in [r['id'], r['err'], r['time_s'], cls] + dep + app + [c[k] for k in cols[10:]]) + '\n')
