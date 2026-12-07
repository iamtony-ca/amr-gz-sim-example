"""[isaac_fleet_ws validate] CAD fleet 로봇의 접촉 외곽 (hull_lower / hull_upper 볼록 프리즘, 모서리 둥긂) 을 USD 에서 읽고
두 로봇 사이 몸체 간격 (볼록 다각형 거리, 겹치면 0) 을 계산한다. numpy 만."""
import math, os, re
import numpy as np

WS = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
USD = os.path.join(WS, 'isaac/assets/robot_cad/amr_cad_fleet_fixed.usda')


def hull_polys(path=USD):
    txt = open(path).read()
    out = {}
    for name in ('hull_lower', 'hull_upper'):
        k = txt.index(f'def Mesh "{name}"')
        m = re.search(r'point3f\[\] points = \[(.*?)\]', txt[k:], re.S)
        P = np.array([[float(v) for v in t.split(',')] for t in re.findall(r'\(([^)]*)\)', m.group(1))])
        z0 = P[:, 2].min()
        out[name] = P[np.abs(P[:, 2] - z0) < 1e-6][:, :2]
    return out


def union_outline(polys):
    """두 층의 외곽 중 각 방위에서 더 바깥 (볼록 껍질)."""
    P = np.concatenate(list(polys.values()))
    # 볼록 껍질 (monotone chain)
    P = P[np.lexsort((P[:, 1], P[:, 0]))]
    def cross(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(tuple(p))
    for p in P[::-1]:
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(tuple(p))
    return np.array(lo[:-1] + up[:-1])


OUTLINE = union_outline(hull_polys())


def place(poly, x, y, w):
    c, s = math.cos(w), math.sin(w)
    return np.stack([x + c * poly[:, 0] - s * poly[:, 1], y + s * poly[:, 0] + c * poly[:, 1]], 1)


def _sep(A, B):
    for P in (A, B):
        for i in range(len(P)):
            e = P[(i + 1) % len(P)] - P[i]; n = np.array([-e[1], e[0]])
            a, b = A @ n, B @ n
            if a.max() < b.min() or b.max() < a.min():
                return True
    return False


def _pt_seg(p, Q):
    a = Q; b = np.roll(Q, -1, 0); e = b - a
    u = np.clip(((p - a) * e).sum(1) / (e * e).sum(1), 0, 1)
    return float(np.hypot(*(a + u[:, None] * e - p).T).min())


def gap(pa, pb, poly=OUTLINE):
    """pa, pb = (x, y, yaw). 볼록 다각형 사이 최소 거리 (겹치면 0)."""
    A, B = place(poly, *pa), place(poly, *pb)
    if not _sep(A, B):
        return 0.0
    return min(min(_pt_seg(p, B) for p in A), min(_pt_seg(p, A) for p in B))
