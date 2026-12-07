"""[S6] B (simple) 로봇 스캔면 단면 기하 — 측정 도구·정적 검사·시험 도구가 같이 쓴다 (numpy 만).

좌표: base_link (= base_footprint, 바닥 중앙, x 앞), 단위 m, 각 rad.
단면 = 2D 선분 배열 (N, 4) = (ax, ay, bx, by). CAD 는 삼각형을 z 평면으로 자른 선분, B 는 spec 의 상자·원기둥 둘레
(원은 3600 변 다각형: 반지름 0.04 에서 처짐 1e-8 m).
  radial_profile(segs, th)   원점에서 방위 th 로 쏜 광선이 만나는 가장 먼 점의 거리 r(th) (CAD 측정·대조와 같은 정의)
  first_hit(segs, o, th, rmin)  점 o 에서 방위 th 로 쏜 광선이 rmin 보다 멀리서 처음 만나는 거리 (없으면 inf)
  self_visible_deg(segs, lidar)  자기 라이다에서 자기 몸이 rmin 밖에서 처음 보이는 조준선 각 (deg, 작은 쪽)
"""
import math

import numpy as np


def section_from_tris(tris, z0):
    """(n,3,3) 삼각형 → z = z0 평면과의 교선 선분 (m,4)."""
    T = np.asarray(tris, dtype=np.float64)
    z = T[:, :, 2] - z0
    keep = (z.min(1) <= 0) & (z.max(1) >= 0)
    segs = []
    for tri, zz in zip(T[keep], z[keep]):
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            if (zz[a] > 0) != (zz[b] > 0):
                t = zz[a] / (zz[a] - zz[b])
                pts.append(tri[a, :2] + t * (tri[b, :2] - tri[a, :2]))
        if len(pts) == 2:
            segs.append((pts[0][0], pts[0][1], pts[1][0], pts[1][1]))
    return np.array(segs, dtype=np.float64).reshape(-1, 4)


def box_segs(x0, x1, y0, y1):
    p = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [(*p[i], *p[(i + 1) % 4]) for i in range(4)]


def circle_segs(cx, cy, r, n=3600):
    a = np.linspace(0, 2 * math.pi, n + 1)
    x, y = cx + r * np.cos(a), cy + r * np.sin(a)
    return [(x[i], y[i], x[i + 1], y[i + 1]) for i in range(n)]


def b_shapes(spec, z=0.190):
    """spec (dict, spec/simple.yaml) 에서 z 높이 단면의 도형 목록 [('box', x0, x1, y0, y1) | ('circle', cx, cy, r)].
    다른 로봇 라이다가 보는 것 = scanband 의 상자·원기둥 (z 범위 안인 것만)."""
    out = []
    for p in spec["scanband"]["boxes"].values():
        if p["z"][0] <= z <= p["z"][1]:
            out.append(("box", p["x"][0], p["x"][1], p["y"][0], p["y"][1]))
    for p in spec["scanband"]["cylinders"].values():
        if p["z"][0] <= z <= p["z"][1]:
            out.append(("circle", p["xy"][0], p["xy"][1], p["radius"]))
    return out


def shapes_segs(shapes, n_circle=3600):
    segs = []
    for s in shapes:
        segs += box_segs(*s[1:]) if s[0] == "box" else circle_segs(*s[1:], n=n_circle)
    return np.array(segs, dtype=np.float64).reshape(-1, 4)


def _ray_t(segs, ox, oy, th):
    """(len(th), len(segs)) 광선 매개변수 t (맞지 않으면 nan)."""
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    ax, ay, bx, by = (segs[:, i][None, :] for i in range(4))
    ex, ey = bx - ax, by - ay
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
    ok = (np.abs(den) > 1e-12) & (t > 1e-9) & (u >= -1e-9) & (u <= 1 + 1e-9)
    return np.where(ok, t, np.nan)


def radial_profile(segs, th):
    t = _ray_t(segs, 0.0, 0.0, np.asarray(th, dtype=np.float64))
    with np.errstate(all="ignore"):
        r = np.nanmax(np.where(np.isnan(t), -np.inf, t), axis=1)
    r[~np.isfinite(r)] = np.nan
    return r


def first_hit(segs, ox, oy, th, rmin=0.0):
    t = _ray_t(segs, ox, oy, np.asarray(th, dtype=np.float64))
    t = np.where(t > rmin, t, np.nan)
    with np.errstate(all="ignore"):
        d = np.nanmin(np.where(np.isnan(t), np.inf, t), axis=1)
    return d


def self_visible_deg(segs, lidar_xy, boresight, rmin=0.10, step_deg=0.01):
    """자기 라이다 (lidar_xy, 조준 boresight rad) 에서 자기 단면이 rmin 밖에서 보이는 가장 작은 |조준선 각| (deg). 양쪽 각각."""
    rel = np.radians(np.arange(0.0, 180.0 + 1e-9, step_deg))
    out = {}
    for side, sg in (("ccw", 1.0), ("cw", -1.0)):
        d = first_hit(segs, lidar_xy[0], lidar_xy[1], boresight + sg * rel, rmin)
        k = np.where(np.isfinite(d))[0]
        out[side] = round(float(np.degrees(rel[k[0]])), 3) if len(k) else None
    vals = [v for v in out.values() if v is not None]
    out["min"] = min(vals) if vals else None
    return out


def profile_compare(r_a, r_b, th_deg, jump=0.02, guard_deg=0.5, housing_r=0.30):
    """r_a (CAD) 대 r_b (B) 방위별 |차| 통계. 'cont' = 두 프로파일 모두 연속인 방위만 (어느 쪽이든 이웃 방위와
    jump 보다 크게 뛰는 곳에서 guard_deg 안은 뺀다 — 하우징 가장자리 같은 계단은 각폭 차로 따로 본다)."""
    d = np.abs(r_a - r_b)
    ok = np.isfinite(d)
    step = float(th_deg[1] - th_deg[0])
    jmp = np.zeros(len(th_deg), bool)
    for r in (r_a, r_b):
        dj = np.abs(np.diff(np.r_[r, r[:1]]))
        j = np.where(dj > jump)[0]
        for k in j:
            g = int(math.ceil(guard_deg / step))
            for m in range(k - g + 1, k + g + 1):
                jmp[m % len(th_deg)] = True
    cont = ok & ~jmp

    def st(x):
        x = np.sort(x)
        return {"n": int(len(x)), "median_mm": round(float(np.median(x)) * 1e3, 3),
                "p95_mm": round(float(x[int(0.95 * (len(x) - 1))]) * 1e3, 3), "max_mm": round(float(x[-1]) * 1e3, 3)} if len(x) else {"n": 0}

    def housing(r):
        out = []
        h = np.where(np.nan_to_num(r) > housing_r)[0]
        if not len(h):
            return out
        # 이어진 구간 (원형)
        groups, cur = [], [h[0]]
        for a, b in zip(h[:-1], h[1:]):
            if b == a + 1:
                cur.append(b)
            else:
                groups.append(cur); cur = [b]
        groups.append(cur)
        if len(groups) > 1 and groups[0][0] == 0 and groups[-1][-1] == len(r) - 1:
            groups[0] = groups[-1] + groups[0]; groups.pop()
        for g in groups:
            out.append({"from_deg": float(th_deg[g[0]]), "to_deg": float(th_deg[g[-1]]), "width_deg": round(len(g) * step, 3)})
        return out

    ha, hb = housing(r_a), housing(r_b)
    wd = [round(abs(a["width_deg"] - b["width_deg"]), 3) for a, b in zip(ha, hb)] if len(ha) == len(hb) else None
    worst = int(np.nanargmax(np.where(cont, d, -1))) if cont.any() else None
    return {"all": st(d[ok]), "cont": st(d[cont]), "excluded_bins": int((ok & ~cont).sum()),
            "worst_cont_deg": float(th_deg[worst]) if worst is not None else None,
            "housing_a": ha, "housing_b": hb, "housing_width_diff_deg": wd}
