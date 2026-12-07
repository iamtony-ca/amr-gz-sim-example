#!/usr/bin/env python3
"""[S5b 11-18] rear_rec.py 기록 → 뒤쪽 점 버림 비율·odom 2D 지표 (numpy 만, rclpy 불필요).

  python3 -I rear_stats.py <rear_rec 폴더> [--skip-sec 60] [--json out.json]
  python3 -I rear_stats.py --selftest

지표 (옛 PRIV/history/ifw/results/block/hold/tools/local_rear.py:19-30 과 같은 정의):
  스냅샷마다 /scan 의 0.45 < r < 1.5 점을 스캔 프레임 (z = 0) 에 두고, 스캔 stamp 의 odom→base_footprint (TF 선형 보간)
  로 odom 에 투영한다 (스캔 프레임 = base_footprint 로 본다 — base_footprint→base_link 는 0, 프레임 이름은 결과에 남긴다).
  몸체 x > 0.35 = 앞, x < -0.35 = 뒤. 그 local costmap (odom) 안에 드는 점만 센다.
    zneg = z < 0 비율 (nav2 ObservationBuffer 가 min_obstacle_height 0 미만을 버린다), c254 = 같은 셀 값 >= 254 비율.
odom 2D: TF odom→base_footprint 의 |z|·|roll|·|pitch| (최대·중앙), /odom 의 |pose z|·|roll|·|pitch|·|twist linear.z|·
  |angular.x|·|angular.y| 최대.
odom 대 참값 일관성 ([F1 11-19] consistency): 참값 (model, world) 을 odom stamp 로 선형 보간해 짝짓는다.
  (a) 원점은 하나로 고정한다: yaw = 샘플 원점 yaw (T_truth ∘ T_odom^-1) 의 **원형 평균**, 위치 = 그 yaw 로 구한 원점의 중앙값.
      처음 움직이기 전 정지 샘플 (참값 |v| < 0.01 m/s, |w| < 0.01 rad/s) 이 10 개 이상이면 그것으로만 (회전 중 시각 차이·
      gz 드리프트가 원점에 안 섞임). 모자라면 모든 정지 샘플, 그것도 모자라면 모든 샘플 (origin_from 에 남긴다).
      --spawn x:y:yaw_deg (또는 --spawn plan = ../plan.txt 의 --robot) 을 주면 원점을 spawn 으로 두고 추정 원점과의 차를 남긴다.
  (b) 오차 = 참값 − (원점 ∘ odom) 을 참값 진행 방향으로 나눈다: along (진행), cross (옆), yaw. 지레 없음.
  (c) 시각 차이 lag_s 를 최소제곱으로 맞춘다: e_yaw ≈ −lag·w, e_along ≈ −lag·v (v·w 는 참값 중앙 차분).
      lag_s > 0 = 참값이 odom 보다 lag_s 만큼 옛 자세 (Q1: 끔 +0.010 s = 물리 한 스텝). lag_s = yaw 맞춤, lag_along_s 는 검산.
      맞춘 뒤 잔여 (resid) 와 날것 (raw) 의 p50·p95·max, 시간 4 등분 잔여 중앙값 (drift) 을 남긴다.
  gz DiffDrive odom 은 바퀴 적분이라 오차가 거리에 따라 자란다 (drift) — 그 판에서는 기록만 한다.
  옛 지표 (샘플마다 원점, np.median; 지레·±180° 문제, Q1 2.4절) 는 consistency_v0 로 그대로 남긴다 (옛 보고서 숫자 재현용).
--selftest: 가짜 기울기로 비율이 예상과 같은지 본다 (pitch −0.66° → 뒤 z<0 = 1, 앞 0; 평평 → 0; 1e-4 rad 롤 섞기),
  그리고 spawn yaw 180° 의 가짜 궤적에 참값 10 ms 늦음을 넣어 lag_s·원점·잔여를 본다 (늦음 0 도).
"""
import argparse, glob, json, math, os, sys

import numpy as np


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy(q):
    x, y, z, w = q
    r = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    p = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return r, p, yw


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def tf_at(tf, t):
    """tf (N,8) stamp x y z qx qy qz qw 에서 t 의 변환 (위치 선형, 사원수 nlerp). 범위 밖이면 None."""
    S = tf[:, 0]
    i = int(np.searchsorted(S, t))
    if i <= 0 or i >= len(S):
        if len(S) and abs(S[min(max(i, 0), len(S) - 1)] - t) < 0.05:
            r = tf[min(max(i, 0), len(S) - 1)]
            return r[1:4], r[4:8]
        return None
    a, b = tf[i - 1], tf[i]
    w = (t - a[0]) / max(1e-9, b[0] - a[0])
    p = a[1:4] + w * (b[1:4] - a[1:4])
    qa, qb = a[4:8], b[4:8] * (1 if np.dot(a[4:8], b[4:8]) >= 0 else -1)
    q = qa + w * (qb - qa); q = q / np.linalg.norm(q)
    return p, q


def load(d):
    tf, od, mo, snaps = [], [], [], []
    for f in sorted(glob.glob(os.path.join(d, 'rear_*.npz'))):
        z = np.load(f, allow_pickle=False)
        tf.append(z['tf']); od.append(z['odom']); mo.append(z['model'])
        for k, m in enumerate(z['snap_meta']):
            s = json.loads(str(m)); s['cm'] = z[f'cm_{k}']; s['r'] = z[f'r_{k}']; snaps.append(s)
    cat = lambda L, n: (np.concatenate(L) if L else np.zeros((0, n)))  # noqa: E731
    tf, od, mo = cat(tf, 8), cat(od, 14), cat(mo, 8)
    for A in (tf, od, mo):
        A[:] = A[np.argsort(A[:, 0], kind='stable')]
    return tf, od, mo, snaps


def rear_ratios(tf, snaps):
    acc = {'front': [0, 0, 0], 'rear': [0, 0, 0]}   # n, z<0, 254
    used = 0; frames = set(); zmin = {'front': 0.0, 'rear': 0.0}
    for s in snaps:
        T = tf_at(tf, s['sc_st'])
        if T is None:
            continue
        p, q = T; R = quat_R(q)
        r = s['r'].astype(float); ang = s['a0'] + s['da'] * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.45) & (r < 1.5)
        P = np.stack([r * np.cos(ang), r * np.sin(ang), np.zeros_like(r)], 0)[:, ok]
        Q = R @ P + p.reshape(3, 1)
        h = s['hdr']; a = s['cm']
        ii = np.floor((Q[0] - h['ox']) / h['res']).astype(int) - h['i0']
        jj = np.floor((Q[1] - h['oy']) / h['res']).astype(int) - h['j0']
        inside = (ii >= 0) & (jj >= 0) & (ii < a.shape[1]) & (jj < a.shape[0])
        mk = np.zeros(len(ii), bool); mk[inside] = a[jj[inside], ii[inside]] >= 254
        for key, sel in (('front', P[0] > 0.35), ('rear', P[0] < -0.35)):
            sel = sel & inside
            acc[key][0] += int(sel.sum()); acc[key][1] += int((sel & (Q[2] < 0)).sum()); acc[key][2] += int((sel & mk).sum())
            if sel.any():
                zmin[key] = min(zmin[key], float(Q[2][sel].min()))
        used += 1; frames.add(s.get('sc_fr', ''))
    out = {'snaps': len(snaps), 'snaps_used': used, 'scan_frames': sorted(frames)}
    for k, v in acc.items():
        out[k] = {'n': v[0], 'zneg': round(v[1] / max(1, v[0]), 6), 'c254': round(v[2] / max(1, v[0]), 6), 'zmin_m': zmin[k]}
    return out


def odom_flat(tf, od):
    o = {}
    if len(tf):
        R = np.array([rpy(q) for q in tf[:, 4:8]])
        for k, v in (('tf_abs_z_m', np.abs(tf[:, 3])), ('tf_abs_roll_deg', np.degrees(np.abs(R[:, 0]))),
                     ('tf_abs_pitch_deg', np.degrees(np.abs(R[:, 1])))):
            o[k] = {'max': float(v.max()), 'median': float(np.median(v))}
    if len(od):
        R = np.array([rpy(q) for q in od[:, 4:8]])
        for k, v in (('odom_abs_z_m', np.abs(od[:, 3])), ('odom_abs_roll_deg', np.degrees(np.abs(R[:, 0]))),
                     ('odom_abs_pitch_deg', np.degrees(np.abs(R[:, 1]))), ('twist_abs_lin_z', np.abs(od[:, 10])),
                     ('twist_abs_ang_x', np.abs(od[:, 11])), ('twist_abs_ang_y', np.abs(od[:, 12]))):
            o[k] = {'max': float(v.max()), 'median': float(np.median(v))}
    o['n_tf'], o['n_odom'] = int(len(tf)), int(len(od))
    return o


def consistency_v0(od, mo):
    """[옛 지표, S5b] odom 과 참값 (world) 사이 2D 원점의 흩어짐. 참값을 odom stamp 로 보간 (간격 > 0.1 s 이면 버림).
    샘플마다 원점을 구하고 np.median 에서의 차 — 회전 중 시각 차이가 지레로 커지고 ±180° 에서 중앙값이 틀린다 (Q1 2.4절)."""
    if len(od) < 10 or len(mo) < 10:
        return {'n': 0}
    S = mo[:, 0]
    myaw = np.array([rpy(q)[2] for q in mo[:, 4:8]])
    O = []; dts = []
    for row in od:
        t = row[0]; i = int(np.searchsorted(S, t))
        if i <= 0 or i >= len(S) or S[i] - S[i - 1] > 0.1:
            continue
        w = (t - S[i - 1]) / max(1e-9, S[i] - S[i - 1])
        tx = mo[i - 1, 1] + w * (mo[i, 1] - mo[i - 1, 1]); ty = mo[i - 1, 2] + w * (mo[i, 2] - mo[i - 1, 2])
        tyaw = myaw[i - 1] + w * wrap(myaw[i] - myaw[i - 1])
        oyaw = rpy(row[4:8])[2]; ox, oy = row[1], row[2]
        a = wrap(tyaw - oyaw); c, s = math.cos(a), math.sin(a)
        O.append((tx - (c * ox - s * oy), ty - (s * ox + c * oy), a)); dts.append(min(t - S[i - 1], S[i] - t))
    if not O:
        return {'n': 0}
    O = np.array(O); med = np.median(O, 0)
    dp = np.hypot(O[:, 0] - med[0], O[:, 1] - med[1]); dy = np.degrees(np.abs(wrap(O[:, 2] - med[2])))
    q = lambda v, p: float(np.percentile(v, p))  # noqa: E731
    return {'n': int(len(O)), 'origin_median': [float(med[0]), float(med[1]), float(math.degrees(med[2]))],
            'pos_m': {'p50': q(dp, 50), 'p95': q(dp, 95), 'max': float(dp.max())},
            'yaw_deg': {'p50': q(dy, 50), 'p95': q(dy, 95), 'max': float(dy.max())},
            'pair_dt_max_s': float(max(dts))}


def pair_truth(od, mo):
    """참값을 odom stamp 로 선형 보간 (간격 > 0.1 s 이면 버림). 돌려줌 (N,7): t tx ty tyaw ox oy oyaw."""
    S = mo[:, 0]
    myaw = np.array([rpy(q)[2] for q in mo[:, 4:8]])
    rows = []
    for row in od:
        t = row[0]; i = int(np.searchsorted(S, t))
        if i <= 0 or i >= len(S) or S[i] - S[i - 1] > 0.1:
            continue
        w = (t - S[i - 1]) / max(1e-9, S[i] - S[i - 1])
        tx = mo[i - 1, 1] + w * (mo[i, 1] - mo[i - 1, 1]); ty = mo[i - 1, 2] + w * (mo[i, 2] - mo[i - 1, 2])
        tyaw = wrap(myaw[i - 1] + w * wrap(myaw[i] - myaw[i - 1]))
        rows.append((t, tx, ty, tyaw, row[1], row[2], rpy(row[4:8])[2]))
    return np.array(rows).reshape(-1, 7)


def consistency(od, mo, spawn=None, still_v=0.01, still_w=0.01):
    """[F1 11-19] odom 대 참값: 원점 하나 고정 (원형 평균), along·cross·yaw 오차, 시각 차이 lag_s 최소제곱 (머리말)."""
    A = pair_truth(od, mo) if len(od) >= 10 and len(mo) >= 10 else np.zeros((0, 7))
    if len(A) < 10:
        return {'n': int(len(A))}
    t, tx, ty, tyaw, ox, oy, oyaw = A.T
    ok = np.concatenate([[True], np.diff(t) > 1e-6])        # 같은 stamp 두 번이면 하나만 (중앙 차분용)
    t, tx, ty, tyaw, ox, oy, oyaw = (c[ok] for c in (t, tx, ty, tyaw, ox, oy, oyaw))
    uy = np.unwrap(tyaw)
    vxw, vyw, wz = np.gradient(tx, t), np.gradient(ty, t), np.gradient(uy, t)
    ch, sh = np.cos(tyaw), np.sin(tyaw)
    v = ch * vxw + sh * vyw
    still = (np.abs(v) < still_v) & (np.abs(wz) < still_w)
    mv_i = np.flatnonzero(~still)
    start = still & (np.arange(len(t)) < (mv_i[0] if len(mv_i) else len(t)))   # 처음 움직이기 전 정지
    sel, src = (start, 'still_start') if start.sum() >= 10 else ((still, 'still') if still.sum() >= 10 else (np.ones(len(t), bool), 'all'))
    ak = wrap(tyaw - oyaw)                                    # 샘플 원점 yaw
    a_est = float(math.atan2(np.mean(np.sin(ak[sel])), np.mean(np.cos(ak[sel]))))
    c, s = math.cos(a_est), math.sin(a_est)
    x_est = float(np.median((tx - (c * ox - s * oy))[sel])); y_est = float(np.median((ty - (s * ox + c * oy))[sel]))
    out = {'n': int(len(t)), 'origin_from': src, 'n_origin': int(sel.sum()), 'n_still': int(still.sum()),
           'origin_est': [x_est, y_est, math.degrees(a_est)]}
    x0, y0, a0 = x_est, y_est, a_est
    if spawn is not None:
        x0, y0, a0 = float(spawn[0]), float(spawn[1]), math.radians(float(spawn[2]))
        out['spawn'] = [x0, y0, math.degrees(a0)]
        out['origin_est_minus_spawn'] = [x_est - x0, y_est - y0, math.degrees(float(wrap(a_est - a0)))]
    out['origin_used'] = 'spawn' if spawn is not None else 'est'
    c0, s0 = math.cos(a0), math.sin(a0)
    ex = tx - (x0 + c0 * ox - s0 * oy); ey = ty - (y0 + s0 * ox + c0 * oy)
    eyaw = wrap(tyaw - (a0 + oyaw))
    e_al, e_cr = ch * ex + sh * ey, -sh * ex + ch * ey
    lag = -float(np.sum(eyaw * wz) / max(1e-12, float(np.sum(wz ** 2))))
    lag_al = -float(np.sum(e_al * v) / max(1e-12, float(np.sum(v ** 2))))
    r_yaw, r_al = eyaw + lag * wz, e_al + lag * v
    q = lambda x: {'p50': float(np.percentile(np.abs(x), 50)), 'p95': float(np.percentile(np.abs(x), 95)),  # noqa: E731
                   'max': float(np.abs(x).max())}
    out.update({'lag_s': lag, 'lag_along_s': lag_al,
                'raw': {'along_m': q(e_al), 'cross_m': q(e_cr), 'pos_m': q(np.hypot(ex, ey)), 'yaw_deg': q(np.degrees(eyaw))},
                'resid': {'along_m': q(r_al), 'cross_m': q(e_cr), 'yaw_deg': q(np.degrees(r_yaw))}})
    dist = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(tx), np.diff(ty)))])
    dr = []
    for k, idx in enumerate(np.array_split(np.arange(len(t)), 4)):
        if len(idx):
            dr.append({'part': k, 't0': float(t[idx[0]]), 't1': float(t[idx[-1]]), 'dist_m': float(dist[idx[-1]]),
                       'along_mm_med': 1e3 * float(np.median(r_al[idx])), 'cross_mm_med': 1e3 * float(np.median(e_cr[idx])),
                       'yaw_deg_med': float(np.degrees(np.median(r_yaw[idx])))})
    out['drift'] = dr
    out['speed_max'] = {'v': float(np.abs(v).max()), 'w': float(np.abs(wz).max())}
    return out


def plan_spawn(d, robot):
    """../plan.txt 의 '--robot <id>:x:y:yaw_deg' (rear_rec.json robot 'r1' → id 1). 없으면 None."""
    try:
        txt = open(os.path.join(os.path.dirname(os.path.abspath(d)), 'plan.txt')).read()
    except OSError:
        return None
    rid = str(robot or 'r1').lstrip('r')
    for tok in txt.split('--robot ')[1:]:
        f = tok.split()[0].split(':')
        if len(f) >= 4 and f[0] == rid:
            return [float(f[1]), float(f[2]), float(f[3])]
    return None


def analyse(d, skip, spawn=None):
    tf, od, mo, snaps = load(d)
    t0 = min([A[0, 0] for A in (tf, od, mo) if len(A)] or [0.0]) + skip
    tf_s, od_s, mo_s = tf[tf[:, 0] >= t0], od[od[:, 0] >= t0], mo[mo[:, 0] >= t0]
    snaps = [s for s in snaps if s['sc_st'] >= t0]
    info = {}
    try:
        info = json.load(open(os.path.join(d, 'rear_rec.json')))
    except (OSError, ValueError):
        pass
    if spawn == 'plan':
        spawn = plan_spawn(d, info.get('robot'))
        if spawn is None:
            print('[rear_stats] --spawn plan: ../plan.txt 에 --robot 없음 → 추정 원점', file=sys.stderr)
    return {'dir': d, 'skip_sec': skip, 'rec': {k: info.get(k) for k in ('robot', 'domain', 'counts', 'frames', 'chunks')},
            'rear': rear_ratios(tf, snaps), 'odom': odom_flat(tf_s, od_s), 'consistency': consistency(od_s, mo_s, spawn),
            'consistency_v0': consistency_v0(od_s, mo_s)}


def selftest():
    rng = np.random.default_rng(1)
    def fake(pitch_deg, roll_rad=0.0, z=0.0):
        def q_of(r, p, y):
            cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                                      math.cos(y / 2), math.sin(y / 2))
            return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy]
        q = q_of(roll_rad, math.radians(pitch_deg), 0.3)
        tf = np.array([[t, 1.0, 2.0, z] + q for t in np.arange(0, 10, 1 / 30)])
        res = 0.02; W = 160
        snaps = []
        for t in np.arange(1, 9, 2.0):
            r = rng.uniform(0.5, 1.4, 541).astype(np.float32)
            a0, da = -2.31, 4.62 / 540
            cm = np.zeros((W, W), np.uint8)
            ang = a0 + da * np.arange(541)
            P = np.stack([r * np.cos(ang), r * np.sin(ang), np.zeros(541)])
            Q = quat_R(q) @ P + np.array([[1.0], [2.0], [z]])
            ox, oy = 1.0 - W * res / 2, 2.0 - W * res / 2
            ii = np.floor((Q[0] - ox) / res).astype(int); jj = np.floor((Q[1] - oy) / res).astype(int)
            front = P[0] > 0.35
            cm[jj[front], ii[front]] = 254    # 앞 점만 칠한다
            snaps.append({'sc_st': t, 'r': r, 'a0': a0, 'da': da, 'hdr': {'res': res, 'ox': ox, 'oy': oy, 'i0': 0, 'j0': 0}, 'cm': cm,
                          'sc_fr': 'base_link'})
        return rear_ratios(tf, snaps)
    bad = []
    up = fake(-0.66)          # 앞들림 (ROS pitch 음수 = 코가 위): 뒤 점이 아래로
    if not (up['rear']['zneg'] == 1.0 and up['front']['zneg'] == 0.0): bad.append(f'pitch -0.66: {up}')
    if not (up['front']['c254'] == 1.0 and up['rear']['c254'] == 0.0): bad.append(f'c254: {up}')
    flat = fake(0.0)
    if not (flat['rear']['zneg'] == 0.0 and flat['front']['zneg'] == 0.0): bad.append(f'flat: {flat}')
    low = fake(0.0, z=-1e-4)  # 몸 전체가 0.1 mm 아래 → 모두 z<0
    if not (low['rear']['zneg'] == 1.0 and low['front']['zneg'] == 1.0): bad.append(f'z -1e-4: {low}')
    rl = fake(0.0, roll_rad=1e-4)   # 롤만: 왼쪽 (y>0) 점이 위, 오른쪽이 아래 → 앞·뒤 모두 약 절반
    if not (0.3 < rl['rear']['zneg'] < 0.7): bad.append(f'roll 1e-4: {rl}')
    od = np.array([[t, t * 0.1, 0, 0, 0, 0, 0, 1, 0.1, 0, 0, 0, 0, 0] for t in np.arange(0, 10, 1 / 30)])
    mo = np.array([[t, 5 + t * 0.1, 3, 0.1, 0, 0, 0, 1] for t in np.arange(0, 10, 1 / 30)])
    c = consistency_v0(od, mo)
    if not (c['pos_m']['p95'] < 1e-9 and abs(c['origin_median'][0] - 5) < 1e-9): bad.append(f'consistency_v0: {c}')
    # [F1] spawn (-15.5, 0.4, 180°), 5 s 정지 → 직진·회전 섞인 궤적. 참값 = 상태 (stamp − lag).
    def traj(tt):
        tt = np.asarray(tt, float); m = np.clip(tt - 5, 0, None)
        w = 0.4 * np.sin(0.3 * m) * (m > 0); yaw = np.pi + np.concatenate([[0], np.cumsum(w[1:] * np.diff(tt))])
        v = 0.5 * (1 - np.exp(-m)) * (m > 0)
        x = -15.5 + np.concatenate([[0], np.cumsum((v * np.cos(yaw))[1:] * np.diff(tt))])
        y = 0.4 + np.concatenate([[0], np.cumsum((v * np.sin(yaw))[1:] * np.diff(tt))])
        return x, y, yaw
    tt = np.arange(0, 120, 0.001); X, Y, YW = traj(tt)
    st = np.arange(0, 120 - 0.1, 1 / 30) + 0.0005
    qz = lambda a: [0.0, 0.0, math.sin(a / 2), math.cos(a / 2)]  # noqa: E731
    for lag_true in (0.010, 0.0):
        mrow, orow = [], []
        for t in st:
            i = int(round(t / 0.001)); j = int(round((t - lag_true) / 0.001))
            mrow.append([t, X[j], Y[j], 0.0] + qz(YW[j]))
            dx, dy = X[i] + 15.5, Y[i] - 0.4; a = YW[i] - np.pi    # odom = 상태 (stamp), spawn 기준
            orow.append([t, math.cos(np.pi) * dx + math.sin(np.pi) * dy, -math.sin(np.pi) * dx + math.cos(np.pi) * dy, 0.0]
                        + qz(a) + [0.0] * 6)
        c = consistency(np.array(orow), np.array(mrow))
        cs = consistency(np.array(orow), np.array(mrow), spawn=(-15.5, 0.4, 180.0))
        if not (abs(c['lag_s'] - lag_true) < 5e-4 and abs(c['lag_along_s'] - lag_true) < 1e-3):
            bad.append(f'lag {lag_true}: {c["lag_s"]} {c["lag_along_s"]}')
        if not (abs(abs(c['origin_est'][2]) - 180) < 1e-6 and abs(c['origin_est'][0] + 15.5) < 1e-6 and c['origin_from'] == 'still_start'):
            bad.append(f'origin {lag_true}: {c["origin_est"]} {c["origin_from"]}')
        if not (c['resid']['yaw_deg']['p95'] < 0.01 and c['resid']['along_m']['p95'] < 2e-4 and c['resid']['cross_m']['p95'] < 2e-4):
            bad.append(f'resid {lag_true}: {c["resid"]}')
        if not (max(abs(e) for e in cs['origin_est_minus_spawn'][:2]) < 1e-6 and abs(cs['origin_est_minus_spawn'][2]) < 1e-6):
            bad.append(f'spawn {lag_true}: {cs["origin_est_minus_spawn"]}')
        if lag_true > 0 and not (c['raw']['yaw_deg']['max'] > 0.1):
            bad.append(f'raw yaw {c["raw"]["yaw_deg"]}')
    f = odom_flat(od[:, :8], od)
    if f['tf_abs_z_m']['max'] != 0.0 or f['odom_abs_pitch_deg']['max'] != 0.0: bad.append(f'flat odom: {f}')
    print('selftest', 'OK' if not bad else 'FAIL')
    for b in bad:
        print('  ', b)
    return 0 if not bad else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir', nargs='?'); ap.add_argument('--skip-sec', type=float, default=60.0); ap.add_argument('--json')
    ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--spawn', help="x:y:yaw_deg 또는 plan (../plan.txt 의 --robot). 없으면 정지 샘플로 추정한 원점")
    o = ap.parse_args()
    if o.selftest:
        sys.exit(selftest())
    if not o.dir:
        ap.error('폴더')
    sp = o.spawn if o.spawn in (None, 'plan') else [float(v) for v in o.spawn.split(':')]
    r = analyse(o.dir, o.skip_sec, sp)
    s = json.dumps(r, indent=1, ensure_ascii=False)
    if o.json:
        open(o.json, 'w').write(s + '\n')
    print(s)


if __name__ == '__main__':
    main()
