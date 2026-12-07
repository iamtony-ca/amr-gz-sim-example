#!/usr/bin/env python3
"""[isaac_fleet_ws carto] cartographer 매핑 프레임 C (carto_map) → 지도 프레임 M (net_grid34, grid34 는 Isaac world = map) 의 2D 강체 변환 T 를 구한다.
입력: truth_route_driver.py 의 pairs.jsonl ({t, carto:[x,y,yaw], truth:[x,y,yaw]}), 둘 다 tracking frame(imu_link = base_footprint 원점).
T 는 p_M = R(yaw) p_C + (tx, ty). 필드 포크 LoadState(..., initial_pose) 가 pbstream 의 전역 자세에 곱하는 initial_pose 와 같은 뜻.
  python3 fit_frame.py pairs.jsonl --out T.json [--skip-sec 5] [--last-frac 1.0]
"""
import argparse, json, math
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('pairs'); ap.add_argument('--out', required=True)
ap.add_argument('--skip-sec', type=float, default=5.0, help='drop the first seconds (submap 0 still forming)')
ap.add_argument('--compose', default=None, help='T_corr json (compare_map.py) to left-multiply: T_new = T_corr * T')
a = ap.parse_args()

rows = [json.loads(l) for l in open(a.pairs) if l.strip()]
t0 = rows[0]['t']
rows = [r for r in rows if r['t'] - t0 >= a.skip_sec]
C = np.array([r['carto'] for r in rows]); M = np.array([r['truth'] for r in rows])
pc, pm = C[:, :2], M[:, :2]
mc, mm = pc.mean(0), pm.mean(0)
H = (pc - mc).T @ (pm - mm)
U, S, Vt = np.linalg.svd(H)
R = Vt.T @ U.T
if np.linalg.det(R) < 0:
    Vt[1] *= -1; R = Vt.T @ U.T
yaw = math.atan2(R[1, 0], R[0, 0])
t = mm - R @ mc
res = pm - (pc @ R.T + t)
rn = np.hypot(res[:, 0], res[:, 1])
dyaw = np.angle(np.exp(1j * (M[:, 2] - C[:, 2] - yaw)))
out = {'tx': float(t[0]), 'ty': float(t[1]), 'yaw': yaw, 'yaw_deg': math.degrees(yaw), 'n': int(len(rows)),
       'pos_resid_m': {'rms': float(np.sqrt((rn ** 2).mean())), 'median': float(np.median(rn)), 'p95': float(np.percentile(rn, 95)),
                       'max': float(rn.max())},
       'yaw_resid_deg': {'median_abs': float(np.degrees(np.median(np.abs(dyaw)))), 'mean': float(np.degrees(dyaw.mean()))},
       'carto_frame': rows[0].get('frame'), 'source': a.pairs}
if a.compose:
    c = json.load(open(a.compose))['T_corr']
    cy, sy = math.cos(c['yaw']), math.sin(c['yaw'])
    Rc = np.array([[cy, -sy], [sy, cy]])
    t2 = Rc @ np.array([out['tx'], out['ty']]) + np.array([c['tx'], c['ty']])
    out['before_compose'] = {k: out[k] for k in ('tx', 'ty', 'yaw')}
    out['tx'], out['ty'] = float(t2[0]), float(t2[1]); out['yaw'] = out['yaw'] + c['yaw']; out['yaw_deg'] = math.degrees(out['yaw'])
    out['composed_with'] = a.compose
json.dump(out, open(a.out, 'w'), indent=1)
print(json.dumps(out))
