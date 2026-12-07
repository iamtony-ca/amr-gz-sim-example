#!/usr/bin/env python3
"""[isaac_fleet_ws carto] cartographer 가 그린 지도 (pbstream_to_ros_map 결과) 를 기준 지도 (net_grid34.pgm, SDF 에서 만든 것) 와 겹쳐 본다.
- 점유 셀 (p > occupied_thresh) 을 world 좌표 점으로 바꾸고, 기준 점유 셀까지의 거리 변환(DT) 으로 점수.
- 시험 지도에 2D 보정 T_corr (p' = R p + t) 를 탐색 (yaw ±2°, t ±0.25 m, 거친→고운) 해서 최적값을 낸다. 재기준이 맞으면 (0,0,0) 근처.
- IoU: 시험 점유를 기준 격자에 래스터화 (보정 없음 / 최적 보정) 해서, 1 셀 팽창 허용으로.
  python3 compare_map.py --ref net_grid34.yaml --test render.yaml --out VALIDATION.json [--png overlay.png]
"""
import argparse, json, math, os
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

ap = argparse.ArgumentParser()
ap.add_argument('--ref', required=True); ap.add_argument('--test', required=True); ap.add_argument('--out', required=True)
ap.add_argument('--png', default=None)
a = ap.parse_args()


def load(yp):
    y = yaml.safe_load(open(yp))
    img = os.path.join(os.path.dirname(yp), y['image']) if not os.path.isabs(y['image']) else y['image']
    im = np.array(Image.open(img).convert('L')).astype(float)
    p = (255 - im) / 255.0 if not y.get('negate', 0) else im / 255.0
    occ = p > float(y.get('occupied_thresh', 0.65))
    free = p < float(y.get('free_thresh', 0.196))
    return y, occ, free


def cells_to_xy(y, mask):
    H = mask.shape[0]; r = float(y['resolution']); ox, oy = y['origin'][0], y['origin'][1]
    j, i = np.nonzero(mask)
    return np.stack([ox + (i + 0.5) * r, oy + (H - 1 - j + 0.5) * r], 1)


yr, occ_r, free_r = load(a.ref)
yt, occ_t, free_t = load(a.test)
res = float(yr['resolution']); Hr, Wr = occ_r.shape; oxr, oyr = yr['origin'][0], yr['origin'][1]
# 기준 벽 '면' 셀 (자유 공간에 닿은 점유 셀): cartographer 는 벽 표면을 맞히므로 면까지의 거리로 점수를 낸다
# (벽 두께 0.15 m = 3 셀 전체를 쓰면 1 셀 안쪽 어긋남이 점수에 안 나타난다).
face_r = occ_r & ndimage.binary_dilation(free_r)
dt = ndimage.distance_transform_edt(~face_r) * res      # m to nearest ref wall-face cell centre
P = cells_to_xy(yt, occ_t)


def to_ij(Q):
    fi = (Q[:, 0] - oxr) / res - 0.5
    fj = (Hr - 1) - ((Q[:, 1] - oyr) / res - 0.5)
    return fi, fj


def score(yaw, tx, ty, Q=P):
    c, s = math.cos(yaw), math.sin(yaw)
    X = np.stack([c * Q[:, 0] - s * Q[:, 1] + tx, s * Q[:, 0] + c * Q[:, 1] + ty], 1)
    fi, fj = to_ij(X)
    v = ndimage.map_coordinates(dt, [fj, fi], order=1, mode='constant', cval=1.0)
    return float(np.minimum(v, 0.5).mean()), v


def search(center, span, steps):
    best = None
    y0, x0, yy0 = center
    for dyaw in np.linspace(-span[0], span[0], steps[0]):
        for dx in np.linspace(-span[1], span[1], steps[1]):
            for dy in np.linspace(-span[1], span[1], steps[1]):
                sc, _ = score(y0 + dyaw, x0 + dx, yy0 + dy)
                if best is None or sc < best[0]:
                    best = (sc, y0 + dyaw, x0 + dx, yy0 + dy)
    return best


s0, v0 = score(0, 0, 0)
b = search((0, 0, 0), (math.radians(2.0), 0.25), (17, 21))
b = search(b[1:], (math.radians(0.25), 0.025), (11, 11))
b = search(b[1:], (math.radians(0.03), 0.004), (7, 9))
sb, vb = score(*b[1:])


def iou(yaw, tx, ty):
    c, s = math.cos(yaw), math.sin(yaw)
    X = np.stack([c * P[:, 0] - s * P[:, 1] + tx, s * P[:, 0] + c * P[:, 1] + ty], 1)
    fi, fj = to_ij(X); i = np.rint(fi).astype(int); j = np.rint(fj).astype(int)
    ok = (i >= 0) & (i < Wr) & (j >= 0) & (j < Hr)
    T = np.zeros_like(occ_r); T[j[ok], i[ok]] = True
    Rd = ndimage.binary_dilation(occ_r); Td = ndimage.binary_dilation(T)
    prec = float((T & Rd).sum() / max(1, T.sum()))          # test-occupied that lie on (dilated) ref walls
    rec = float((occ_r & Td).sum() / max(1, occ_r.sum()))   # ref walls covered by (dilated) test walls
    inter = (T & occ_r).sum(); uni = (T | occ_r).sum()
    return {'iou_strict': float(inter / max(1, uni)), 'precision_1cell': prec, 'recall_1cell': rec}, T


iou0, T0 = iou(0, 0, 0)
ioub, _ = iou(*b[1:])
out = {'ref': a.ref, 'test': a.test, 'n_test_occ': int(len(P)), 'n_ref_occ': int(occ_r.sum()), 'n_ref_face': int(face_r.sum()),
       'note': 'dt = distance to ref wall-face cells (occupied & touching free); iou on full occupied cells',
       'as_is': {'mean_dt_m': s0, 'median_dt_m': float(np.median(v0)), 'p95_dt_m': float(np.percentile(v0, 95)),
                 'frac_within_1cell': float((v0 <= res * 1.01).mean()), **iou0},
       'T_corr': {'yaw': b[1], 'yaw_deg': math.degrees(b[1]), 'tx': b[2], 'ty': b[3]},
       'best': {'mean_dt_m': sb, 'median_dt_m': float(np.median(vb)), 'p95_dt_m': float(np.percentile(vb, 95)),
                'frac_within_1cell': float((vb <= res * 1.01).mean()), **ioub}}
# 시험 지도 격자의 위상 (기준 격자 셀 경계 대비): 셀 중심끼리 비교하므로 T_corr 는 이 위상만큼 (셀 단위로) 끌려간다.
# T_corr − (−위상) 이 0 셀이면 '실제 어긋남 < 반 셀 (2.5 cm)' 이라는 뜻이다.
ph = [((yt['origin'][k] - yr['origin'][k]) / res) % 1.0 for k in (0, 1)]
ph = [(p - 1.0 if p > 0.5 else p) * res for p in ph]
out['test_grid_phase_m'] = ph
out['T_corr_minus_phase_cells'] = [round((b[2] + ph[0]) / res, 3), round((b[3] + ph[1]) / res, 3)]
json.dump(out, open(a.out, 'w'), indent=1)
print(json.dumps(out, indent=1))
if a.png:
    rgb = np.full((Hr, Wr, 3), 255, np.uint8)
    rgb[occ_r] = (0, 0, 0)
    rgb[T0 & ~occ_r] = (230, 0, 0)
    rgb[T0 & occ_r] = (0, 160, 0)
    Image.fromarray(rgb).resize((Wr * 3, Hr * 3), Image.NEAREST).save(a.png)
