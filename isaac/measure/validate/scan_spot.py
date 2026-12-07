#!/usr/bin/env python3
"""[isaac_fleet_ws validate] 하네스 판에서 기록한 스캔 (scan_rec.py) 으로 "다른 로봇이 CAD 외형으로 보이는가" 를 오프라인 확인 (numpy 만).

  python3 scan_spot.py <판 폴더> [--obs r2 --tgt r1] [--near 2.5] [--svg out.svg] [--json out.json]

- 관측 로봇의 f_scan/b_scan 각 빔을 참값 자세 (30 Hz 보간, 빔별 시각 = stamp + t0 + i·(t1−t0)/(n−1); PhysX A 실측 t0 −0.065, t1 −0.005)
  에서 벽 (SDF 상자) + 대상 로봇의 CAD 스캔 밴드 단면 (z 0.190, scanband_gz_tris.npy) 으로 레이캐스트한다.
- 기대 첫 hit 가 대상 로봇인 빔만 모아 |측정 − 기대| 를 낸다. 같은 빔을 비교 모형 (0.63 상자 = CAD URDF chassis / 0.43 사각 = 레거시 skirt)
  으로 레이캐스트한 오차도 함께 → CAD 단면이 다른 모형보다 맞는지 (외형이 구별되는지).
- 두 로봇 중심거리 < --near 인 스캔만. 정지 (두 로봇 속력 < 0.02 m/s) 부분집합을 따로 집계 (빔 시각 모형 영향 없음).
- 몸체 간 최소 간격은 approach_stops.py (CAD 접촉 외곽) 가 낸다. 여기 값은 ±0.315 날카로운 사각 (보수적, 모서리 둥긂 무시).
"""
import argparse, glob, json, math, os, sys
import xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..'))
ap = argparse.ArgumentParser()
ap.add_argument('run'); ap.add_argument('--obs', default='r2'); ap.add_argument('--tgt', default='r1')
ap.add_argument('--near', type=float, default=2.5)
ap.add_argument('--world', default=os.path.join(WS, 'src/amr-gz-sim-example/mobile_robot_gz_sim/worlds/net_grid34.sdf'))
ap.add_argument('--tris', default=os.path.join(WS, 'isaac/assets/robot_cad/scanband_gz_tris.npy'))
ap.add_argument('--scan-z', type=float, default=0.190)
ap.add_argument('--t0', type=float, default=-0.065); ap.add_argument('--t1', type=float, default=-0.005)
ap.add_argument('--rmin', type=float, default=0.10); ap.add_argument('--rmax', type=float, default=19.9)
ap.add_argument('--svg', default=None); ap.add_argument('--json', default=None)
a = ap.parse_args()

LIDARS = {'f_scan': (0.218, -0.218, -0.25 * math.pi), 'b_scan': (-0.218, 0.218, 0.75 * math.pi)}


def walls(path):
    out = []
    for m in ET.parse(path).getroot().find('world').findall('model'):
        if m.get('name') == 'ground_plane':
            continue
        mp = [float(v) for v in (m.findtext('pose') or '0 0 0 0 0 0').split()]
        for c in m.iter('collision'):
            b = c.find('geometry/box/size')
            if b is not None:
                sx, sy, _ = (float(v) for v in b.text.split())
                out.append((mp[0], mp[1], mp[5], sx, sy))
    return out


def box_segs(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    P = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    P = [(cx + c * x - s * y, cy + s * x + c * y) for x, y in P]
    return [(*P[i], *P[(i + 1) % 4]) for i in range(4)]


WSEG = np.array([sg for w in walls(a.world) for sg in box_segs(*w)])


def cad_section(path, z0):
    T = np.load(path).astype(np.float64); zz = T[:, :, 2] - z0
    segs = []
    for tri, z in zip(T, zz):
        if z.min() > 0 or z.max() < 0:
            continue
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if (z[i] > 0) != (z[j] > 0):
                t = z[i] / (z[i] - z[j]); pts.append(tri[i, :2] + t * (tri[j, :2] - tri[i, :2]))
        if len(pts) == 2:
            segs.append((*pts[0], *pts[1]))
    return np.array(segs)


CAD = cad_section(a.tris, a.scan_z)
SQ = {'box063': np.array(box_segs(0, 0, 0, 0.63, 0.63)), 'skirt043': np.array(box_segs(0, 0, 0, 0.43, 0.43))}


def place(seg, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * seg[:, 0] - s * seg[:, 1], y + s * seg[:, 0] + c * seg[:, 1],
                     x + c * seg[:, 2] - s * seg[:, 3], y + s * seg[:, 2] + c * seg[:, 3]], 1)


def cast(ox, oy, th, seg):
    """ox,oy,th: (n,) arrays; seg (m,4) -> (n,) first-hit distance."""
    if len(seg) == 0:
        return np.full(len(th), np.inf)
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    ax, ay, bx, by = (seg[:, k][None, :] for k in range(4))
    ex, ey = bx - ax, by - ay
    den = dx * ey - dy * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((ax - ox[:, None]) * ey - (ay - oy[:, None]) * ex) / den
        u = ((ax - ox[:, None]) * dy - (ay - oy[:, None]) * dx) / den
    ok = (np.abs(den) > 1e-12) & (t > 1e-9) & (u >= 0) & (u <= 1)
    return np.where(ok, t, np.inf).min(1)


def load_pose(name):
    p = os.path.join(a.run, f'scanrec_{name}_pose.npy')
    P = np.load(p); P = P[np.argsort(P[:, 0])]
    _, k = np.unique(P[:, 0], return_index=True)
    return P[k]


def interp(P, t):
    x = np.interp(t, P[:, 0], P[:, 1]); y = np.interp(t, P[:, 0], P[:, 2])
    yw = np.interp(t, P[:, 0], np.unwrap(P[:, 3]))
    return x, y, yw


def speed(P, t):
    dt = 0.2
    x0, y0, _ = interp(P, t - dt); x1, y1, _ = interp(P, t + dt)
    return math.hypot(x1 - x0, y1 - y0) / (2 * dt)


PO, PT = load_pose(a.obs), load_pose(a.tgt)
res = {'run': a.run, 'obs': a.obs, 'tgt': a.tgt, 'cad_section_segments': int(len(CAD)), 'near_m': a.near, 'per_topic': {}}

# 몸체 간 최소 간격 (±0.315 사각)
tt = PO[:, 0][(PO[:, 0] >= max(PO[0, 0], PT[0, 0])) & (PO[:, 0] <= min(PO[-1, 0], PT[-1, 0]))]
best = (math.inf, None)
if len(tt):
    xo, yo, wo = interp(PO, tt); xt, yt, wt = interp(PT, tt)
    dc = np.hypot(xo - xt, yo - yt)
    res['min_center_dist_m'] = round(float(dc.min()), 3)
    for i in np.where(dc < 1.2)[0]:
        A = place(SQ['box063'], xo[i], yo[i], wo[i]); B = place(SQ['box063'], xt[i], yt[i], wt[i])
        # 꼭짓점-변 거리 최소 (교차하면 0)
        def pts(S): return S[:, :2]
        d = math.inf
        for P_, S in ((pts(A), B), (pts(B), A)):
            for px, py in P_:
                ax, ay, bx, by = S.T
                ex, ey = bx - ax, by - ay
                u = np.clip(((px - ax) * ex + (py - ay) * ey) / (ex * ex + ey * ey), 0, 1)
                d = min(d, float(np.hypot(ax + u * ex - px, ay + u * ey - py).min()))
        # 꼭짓점이 상대 사각 안이면 겹침
        for P_, (cx, cy, cw) in ((pts(A), (xt[i], yt[i], wt[i])), (pts(B), (xo[i], yo[i], wo[i]))):
            c, s = math.cos(-cw), math.sin(-cw)
            lx = c * (P_[:, 0] - cx) - s * (P_[:, 1] - cy); ly = s * (P_[:, 0] - cx) + c * (P_[:, 1] - cy)
            if np.any((np.abs(lx) < 0.315) & (np.abs(ly) < 0.315)):
                d = 0.0
        if d < best[0]:
            best = (d, float(tt[i]))
    res['min_body_gap_box063_m'] = round(best[0], 3) if math.isfinite(best[0]) else None
    res['min_body_gap_t'] = best[1]

pick = None  # SVG 용: 대상 빔이 가장 많은 가까운 정지 스캔
for tp, (mx, my, myaw) in LIDARS.items():
    files = sorted(glob.glob(os.path.join(a.run, f'scanrec_{a.obs}_{tp}_*.npz')))
    if not files:
        continue
    T_, AM, INC, R = [], [], [], []
    for f in files:
        z = np.load(f); T_.append(z['t']); AM.append(z['angle_min']); INC.append(z['inc']); R.append(z['ranges'])
    nmax = max(r.shape[1] for r in R)
    R = np.concatenate([np.pad(r, ((0, 0), (0, nmax - r.shape[1])), constant_values=np.nan) for r in R])
    T_, AM, INC = np.concatenate(T_), np.concatenate(AM), np.concatenate(INC)
    # 부호 (롤 π) 자동: 멀리 떨어진 스캔 30 개로 벽 대조
    far = [k for k in range(len(T_)) if PT[0, 0] <= T_[k] <= PT[-1, 0] and PO[0, 0] <= T_[k] <= PO[-1, 0]]
    sgn_err = {}
    for sgn in (-1, 1):
        e = []
        for k in far[:: max(1, len(far) // 30)][:30]:
            n = int(np.sum(~np.isnan(R[k]))); i = np.arange(n)
            tb = T_[k] + a.t0 + i * (a.t1 - a.t0) / max(1, n - 1)
            x, y, w = interp(PO, tb)
            ox, oy = x + np.cos(w) * mx - np.sin(w) * my, y + np.sin(w) * mx + np.cos(w) * my
            th = w + myaw + sgn * (AM[k] + i * INC[k])
            ex = cast(ox, oy, th, WSEG); m = R[k, :n]
            ok = np.isfinite(ex) & (m > a.rmin) & (m < a.rmax) & (ex < a.rmax)
            e += list(np.abs(m[ok] - ex[ok]))
        sgn_err[sgn] = float(np.median(e)) if e else math.inf
    sgn = min(sgn_err, key=sgn_err.get)
    st = {'scans_total': int(len(T_)), 'beams': int(nmax), 'sign': sgn, 'wall_median_err_by_sign': {str(k): round(v, 4) for k, v in sgn_err.items()},
          'near_scans': 0, 'robot_beams': 0}
    cfg = set()
    E = {'cad': [], 'box063': [], 'skirt043': []}; ES = {'cad': [], 'box063': [], 'skirt043': []}; miss = 0; nstill = 0
    for k in range(len(T_)):
        if not (PT[0, 0] <= T_[k] <= PT[-1, 0] and PO[0, 0] <= T_[k] <= PO[-1, 0]):
            continue
        xo_, yo_, _ = interp(PO, T_[k]); xt_, yt_, _ = interp(PT, T_[k])
        if math.hypot(xo_ - xt_, yo_ - yt_) > a.near:
            continue
        st['near_scans'] += 1
        n = int(np.sum(~np.isnan(R[k]))); i = np.arange(n)
        tb = T_[k] + a.t0 + i * (a.t1 - a.t0) / max(1, n - 1)
        x, y, w = interp(PO, tb); X, Y, W = interp(PT, tb)
        ox, oy = x + np.cos(w) * mx - np.sin(w) * my, y + np.sin(w) * mx + np.cos(w) * my
        th = w + myaw + sgn * (AM[k] + i * INC[k])
        ew = cast(ox, oy, th, WSEG)
        # 대상 로봇 CAD (빔마다 대상 자세가 다를 수 있다 → 빔 시각 평균 자세 사용, 스캔 65 ms 동안 대상 이동 ≤ 5 cm 은 정지 부분집합으로 따로)
        tm = float(np.mean(tb)); Xm, Ym, Wm = interp(PT, tm)
        # 빔마다 그 빔 시각의 대상 자세 → 광선을 대상 로봇 좌표로 옮겨 고정 단면에 레이캐스트
        cW, sW = np.cos(-W), np.sin(-W)
        lox, loy = cW * (ox - X) - sW * (oy - Y), sW * (ox - X) + cW * (oy - Y)
        er = {kk: cast(lox, loy, th - W, sg) for kk, sg in (('cad', CAD), *SQ.items())}
        m = R[k, :n]
        hit = (er['cad'] < ew) & np.isfinite(er['cad']) & (er['cad'] > a.rmin)
        if not hit.any():
            continue
        still = speed(PO, T_[k]) < 0.02 and speed(PT, T_[k]) < 0.02
        nstill += still
        valid = hit & (m > a.rmin) & (m < a.rmax)
        miss += int(np.sum(hit & ~((m > a.rmin) & (m < a.rmax))))
        st['robot_beams'] += int(hit.sum())
        for kk in E:
            ee = np.abs(m[valid] - np.minimum(er[kk][valid], ew[valid]))
            E[kk] += list(ee)
            if still:
                ES[kk] += list(ee)
        if still:
            cfg.add((round(float(Xm - x[0]), 1), round(float(Ym - y[0]), 1), round(math.degrees(float(Wm - w[0])) / 10)))
        if still and (pick is None or hit.sum() > pick['n']):
            pick = {'n': int(hit.sum()), 'topic': tp, 't': float(T_[k]), 'obs_pose': [float(x[0]), float(y[0]), float(w[0])],
                    'tgt_pose': [float(Xm), float(Ym), float(Wm)],
                    'pts': [(float(ox[j] + m[j] * math.cos(th[j])), float(oy[j] + m[j] * math.sin(th[j])), bool(hit[j]))
                            for j in range(n) if a.rmin < m[j] < 6.0],
                    'err_cad_mm': [round(1000 * float(v), 1) for v in np.abs(m[valid] - er['cad'][valid])]}

    def summ(v):
        if not v:
            return None
        v = np.sort(np.array(v))
        return {'n': int(len(v)), 'median_mm': round(1000 * float(np.median(v)), 1), 'p95_mm': round(1000 * float(v[int(0.95 * (len(v) - 1))]), 1),
                'max_mm': round(1000 * float(v[-1]), 1), 'within_1cm': round(float(np.mean(v < 0.01)), 3)}
    st['robot_beams_no_return'] = miss
    st['still_scans_with_robot_beams'] = int(nstill)
    st['still_distinct_rel_poses_0.1m_10deg'] = len(cfg)
    st['err_all'] = {kk: summ(v) for kk, v in E.items()}
    st['err_still'] = {kk: summ(v) for kk, v in ES.items()}
    res['per_topic'][tp] = st

if pick:
    res['spot'] = {k: v for k, v in pick.items() if k != 'pts'}
    if a.svg:
        cx, cy = pick['tgt_pose'][0], pick['tgt_pose'][1]
        S = 220.0  # px per m, 3 m 창
        def P(x, y): return (300 + S * (x - cx), 300 - S * (y - cy))
        out = ['<svg xmlns="http://www.w3.org/2000/svg" width="600" height="600" viewBox="0 0 600 600" style="background:#fff">',
               f'<text x="10" y="18" font-size="13" font-family="sans-serif">{a.obs} {pick["topic"]} t={pick["t"]:.2f}s: {a.tgt} CAD 단면(z {a.scan_z}, 검정) vs 스캔 점 (빨강=대상 빔, 회색=벽)</text>']
        for sx, sy, ex_, ey_ in place(CAD, *pick['tgt_pose']):
            (x1, y1), (x2, y2) = P(sx, sy), P(ex_, ey_)
            out.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#000" stroke-width="0.8"/>')
        for sx, sy, ex_, ey_ in place(SQ['box063'], *pick['tgt_pose']):
            (x1, y1), (x2, y2) = P(sx, sy), P(ex_, ey_)
            out.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#39f" stroke-width="0.8" stroke-dasharray="4 3"/>')
        for x, y, h in pick['pts']:
            px, py = P(x, y)
            if 0 <= px <= 600 and 0 <= py <= 600:
                out.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="{1.8 if h else 1.2}" fill="{"#d22" if h else "#999"}"/>')
        out.append('<text x="10" y="590" font-size="12" font-family="sans-serif">파랑 점선 = 0.63 상자 (비교용). 1 m = 220 px</text></svg>')
        open(a.svg, 'w').write('\n'.join(out))
print(json.dumps(res, indent=1))
if a.json:
    json.dump(res, open(a.json, 'w'), indent=1)
