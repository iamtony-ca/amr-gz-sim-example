#!/usr/bin/env python3
"""[SIM_LAYOUT S3 11-17] carto 판 하나의 hold 관련 수치 (컨테이너 isaac-sim 으로, 0600 파일 때문).
  python3 -I hold_stats.py <판 폴더 (RUN_INFO 있는 곳)> [--skip-sec 30] [--json out.json]
- 로그 (r*.log): 'Stationary hold enabled/engaged/released/blocked by IMU', 'process has died', Traceback
- 위치 오차 (loc_r*.jsonl, loc_logger.py 형식): 전체·주행·정지 중앙/p95/최대
- 정지 구간 drift: moving=false 이고 참값이 구간 시작에서 1 cm·0.5° 안에 있는 연속 행 (2 s 이상).
  drift = 구간 안 추정 위치가 구간 첫 추정에서 벗어난 최대 거리 (m), yaw 는 최대 각 차이 (deg).
  drift_core = 같은 값을 구간 [시작+1.5 s, 끝-1.0 s] 로만 (hold enter_delay 1 s 와 출발 직전 행을 뺌. 5 s 이상 구간만).
    끝 행은 참값이 1 cm 안이어도 추정은 이미 움직이기 시작한 경우가 있다 (moving 판정이 늦음).
"""
import argparse, glob, json, math, os, re, sys

ap = argparse.ArgumentParser()
ap.add_argument('run'); ap.add_argument('--skip-sec', type=float, default=30.0); ap.add_argument('--json')
a = ap.parse_args()
D = a.run.rstrip('/')


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(len(v) * q))] if v else None


def st(v, nd=4):
    return {'n': len(v), 'median': round(pct(v, .5), nd) if v else None, 'p95': round(pct(v, .95), nd) if v else None,
            'max': round(max(v), nd) if v else None}


def wrap(d):
    return (d + math.pi) % (2 * math.pi) - math.pi


out = {'run': D, 'logs': {}, 'loc': {}}
PAT = {'hold_enabled': r'Stationary hold enabled', 'hold_engaged': r'Stationary hold engaged',
       'hold_released': r'Stationary hold released', 'hold_blocked_imu': r'Stationary hold blocked by IMU',
       'process_died': r'process has died', 'traceback': r'Traceback'}
for f in sorted(g for g in glob.glob(os.path.join(D, 'r*.log')) if re.fullmatch(r'r\d+\.log', os.path.basename(g))):
    c = {k: 0 for k in PAT}
    first = {}
    for line in open(f, errors='replace'):
        for k, p in PAT.items():
            if re.search(p, line):
                c[k] += 1
                first.setdefault(k, line.strip()[:240])
    out['logs'][os.path.basename(f)] = {'count': c, 'first': first}

for f in sorted(glob.glob(os.path.join(D, 'loc_*.jsonl'))):
    rows = [json.loads(l) for l in open(f) if l.strip()]
    if not rows:
        continue
    t0 = rows[0]['t']
    rows = [r for r in rows if r['t'] - t0 >= a.skip_sec]
    e = [r['err_m'] for r in rows]
    mv = [r['err_m'] for r in rows if r.get('moving')]
    sv = [r['err_m'] for r in rows if not r.get('moving')]
    segs, cur = [], []
    for r in rows:
        if not r.get('moving'):
            if cur:
                tx, ty, tyaw = cur[0]['truth']
                if math.hypot(r['truth'][0] - tx, r['truth'][1] - ty) > 0.01 or abs(wrap(r['truth'][2] - tyaw)) > math.radians(0.5):
                    segs.append(cur); cur = []
            cur.append(r)
        else:
            if cur:
                segs.append(cur); cur = []
    if cur:
        segs.append(cur)
    segs = [s for s in segs if s[-1]['t'] - s[0]['t'] >= 2.0]
    drift, drift_yaw, dur, rate, core = [], [], [], [], []
    for s in segs:
        c = [r for r in s if s[0]['t'] + 1.5 <= r['t'] <= s[-1]['t'] - 1.0]
        if s[-1]['t'] - s[0]['t'] >= 5.0 and len(c) >= 2:
            core.append((round(max(math.hypot(r['est'][0] - c[0]['est'][0], r['est'][1] - c[0]['est'][1]) for r in c), 5),
                         round(c[-1]['t'] - c[0]['t'], 1), round(s[0]['t'] - t0, 1)))
        ex, ey, eyaw = s[0]['est']
        d = max(math.hypot(r['est'][0] - ex, r['est'][1] - ey) for r in s)
        dy = max(abs(math.degrees(wrap(r['est'][2] - eyaw))) for r in s)
        T = s[-1]['t'] - s[0]['t']
        drift.append(d); drift_yaw.append(dy); dur.append(T); rate.append(d / T * 60.0)
    out['loc'][os.path.basename(f)[:-6]] = {
        'n': len(rows), 'sim_span_s': round(rows[-1]['t'] - rows[0]['t'], 1) if rows else 0,
        'err_m': st(e), 'err_m_moving': st(mv), 'err_m_still': st(sv),
        'err_yaw_deg': st([abs(r['err_yaw_deg']) for r in rows], 3),
        'frac_gt_0p10': round(sum(1 for x in e if x > 0.10) / len(e), 4) if e else None,
        'still_segments': {'n': len(segs), 'total_s': round(sum(dur), 1), 'dur_s': st(dur, 1),
                           'drift_m': st(drift), 'drift_yaw_deg': st(drift_yaw, 3), 'drift_m_per_min': st(rate),
                           'drift_core_m': [{'drift_m': d, 'span_s': T, 't_rel': tr} for d, T, tr in core]},
    }
s = json.dumps(out, indent=1, ensure_ascii=False)
if a.json:
    open(a.json, 'w').write(s + '\n')
print(s)
