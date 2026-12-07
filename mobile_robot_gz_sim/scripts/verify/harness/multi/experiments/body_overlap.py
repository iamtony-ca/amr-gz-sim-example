#!/usr/bin/env python3
"""[10-07 PREFIELD 준비 4] poses.log 로 로봇 차체 다각형 간 최소 간격(gap)과 겹침(접촉)을 잰다.

    python3 body_overlap.py <판 폴더> [--fp-x 0.63 --fp-y 0.63] [--align 0.3] [--near 0.05]
                            [--top 10] [--json out.json]

왜: mindist.py 는 중심거리만 본다. footprint 가 0.63 × 0.63 정사각형이라 중심거리 0.63 m 미만이면 무조건 겹치지만,
    0.63 ~ 0.891 m (대각선) 구간은 yaw 에 따라 모서리가 닿을 수도, 안 닿을 수도 있다. 그 구간을 다각형으로 판정한다.

footprint: amhs common_ammr_default.yaml 의 모든 로봇이
    [[0.315, 0.315], [0.315, -0.315], [-0.315, -0.315], [-0.315, 0.315]]  (pose 중심 정사각형)
    sim urdf (mobile_robot_gz.urdf.xacro) base_link collision 도 box 0.63 × 0.63, xy origin 0 — 같은 정사각형.
    pose_logger.py 는 gz 모델 pose (map 좌표 = gz - offset) 를 쓴다 → 다각형 중심 = pose.

입력: poses.log 줄 'HH:MM:SS.mmm rN x y yaw_deg' (0.5 s 표본, pose_logger 가 한 순간의 모든 로봇을 같은 시각 문자열로 씀).
정렬: 모든 표본 시각을 오름차순으로 모아 --align 이내를 한 순간(cluster)으로 묶고, 그 순간에 로봇마다
      가장 가까운 표본 (|dt| ≤ --align) 을 쓴다. 2대 이상 있는 순간만 계산한다. 자정 넘김은 +24 h 로 이어 붙인다.
gap: 두 회전 다각형 사이 최소 거리. 겹치면 0 (SAT 로 판정, 이때 침투 깊이 = 최소 분리 이동 거리도 따로 기록).
      shapely 는 쓰지 않는다 (이 PC 에 없음 — 환경마다 같은 코드 경로가 되도록 자체 SAT + 꼭짓점-변 거리만 쓴다).
      중심거리가 대각선 + 3 m 를 넘는 쌍은 다각형 계산을 생략하고 하한 (중심거리 - 대각선) 을 gap 으로 둔다
      (그 쌍의 최소 gap 이 3 m 이상일 때만 표에 하한값이 보인다 — 판정에 쓰는 근접 구간과 무관).
판정: 하지 않는다. 종료 코드는 항상 0 (측정 도구 — 관문은 chain 이 정한다).

출력 마지막 줄 (chain grep 용):
    body_overlap: min_gap=<m> m overlaps=<회> near(<0.05)=<회> min_center=<m> overlap_s=<s> near_samples=<표본> instants=<순간>
  overlaps = gap ≤ 0 인 구간(episode) 수, near = gap < --near 인 구간 수 (겹침 포함),
  구간 = 같은 로봇 쌍에서 조건이 연속된 표본 묶음 (표본이 빠지거나 1.5 s 넘게 끊기면 새 구간).
  0.5 s 표본이라 짧은 교행 (< 0.5 s) 은 놓칠 수 있다.
"""
import argparse
import bisect
import json
import math
import os
import sys

EPS = 1e-9


# ---------------------------------------------------------------- 기하
def body_polygon(x, y, yaw_deg, fp_x, fp_y):
    """pose 중심 fp_x × fp_y 사각형을 yaw 만큼 돌린 꼭짓점 4개 (반시계)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    hx, hy = fp_x / 2.0, fp_y / 2.0
    out = []
    for lx, ly in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)):
        out.append((x + c * lx - s * ly, y + s * lx + c * ly))
    return out


def _axes(poly):
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        ex, ey = x2 - x1, y2 - y1
        L = math.hypot(ex, ey)
        if L > EPS:
            yield (-ey / L, ex / L)


def _proj(poly, ax):
    vals = [p[0] * ax[0] + p[1] * ax[1] for p in poly]
    return min(vals), max(vals)


def sat_penetration(a, b):
    """볼록 다각형 a·b 가 겹치면 침투 깊이(≥ 0, 닿기만 하면 0), 떨어져 있으면 None (SAT)."""
    depth = math.inf
    for poly in (a, b):
        for ax in _axes(poly):
            amin, amax = _proj(a, ax)
            bmin, bmax = _proj(b, ax)
            ov = min(amax, bmax) - max(amin, bmin)
            if ov < -EPS:
                return None
            depth = min(depth, max(ov, 0.0))
    return depth


def _pt_seg(p, s1, s2):
    vx, vy = s2[0] - s1[0], s2[1] - s1[1]
    wx, wy = p[0] - s1[0], p[1] - s1[1]
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 < EPS else max(0.0, min(1.0, (wx * vx + wy * vy) / L2))
    return math.hypot(wx - t * vx, wy - t * vy)


def poly_gap(a, b):
    """(gap, penetration). 겹치면 (0, 침투 깊이), 떨어지면 (최소 거리, 0).
    떨어진 볼록 다각형의 최소 거리는 '한쪽 꼭짓점 ↔ 다른 쪽 변' 거리의 최솟값이다."""
    pen = sat_penetration(a, b)
    if pen is not None:
        return 0.0, pen
    best = math.inf
    for P, Q in ((a, b), (b, a)):
        n = len(Q)
        for p in P:
            for i in range(n):
                d = _pt_seg(p, Q[i], Q[(i + 1) % n])
                if d < best:
                    best = d
    return best, 0.0


# ---------------------------------------------------------------- 입력
def _tsec(s):
    h, m, rest = s.split(':')
    return int(h) * 3600 + int(m) * 60 + float(rest)


def load_poses(path):
    """robot -> 시각순 [(t, x, y, yaw, 'HH:MM:SS.mmm')]. 깨진 줄은 건너뛴다. 자정 넘김은 +86400."""
    per = {}
    day, last = 0.0, None
    bad = 0
    with open(path, errors='replace') as f:
        for line in f:
            p = line.split()
            if len(p) < 5:
                bad += 1
                continue
            try:
                t = _tsec(p[0])
                x, y, yaw = float(p[2]), float(p[3]), float(p[4])
            except ValueError:
                bad += 1
                continue
            if last is not None and t + day < last - 43200:
                day += 86400.0
            t += day
            last = t
            per.setdefault(p[1], []).append((t, x, y, yaw, p[0]))
    for r in per:
        per[r].sort(key=lambda s: s[0])
    return per, bad


def instants(per, align):
    """모든 표본 시각을 align 이내로 묶어 순간 목록을 만들고, 순간마다 로봇별 가장 가까운 표본을 고른다."""
    times = sorted(s[0] for v in per.values() for s in v)
    clusters = []
    for t in times:
        if clusters and t - clusters[-1][0] <= align:
            clusters[-1][1].append(t)
        else:
            clusters.append((t, [t]))
    keys = {r: [s[0] for s in v] for r, v in per.items()}
    out = []
    for t0, ts in clusters:
        tc = ts[len(ts) // 2]
        snap = {}
        for r, v in per.items():
            k = keys[r]
            i = bisect.bisect_left(k, tc)
            best = None
            for j in (i - 1, i):
                if 0 <= j < len(k) and abs(k[j] - tc) <= align:
                    if best is None or abs(k[j] - tc) < abs(k[best] - tc):
                        best = j
            if best is not None:
                snap[r] = v[best]
        if len(snap) >= 2:
            out.append((tc, snap))
    return out


def _rkey(r):
    d = ''.join(ch for ch in r if ch.isdigit())
    return (int(d) if d else 0, r)


# ---------------------------------------------------------------- 분석
def analyze(run_dir, fp_x=0.63, fp_y=0.63, align=0.3, near=0.05, gap_break=1.5):
    path = os.path.join(run_dir, 'poses.log')
    per, bad = load_poses(path)
    inst = instants(per, align)
    diag = math.hypot(fp_x, fp_y)
    pairs = {}
    episodes = []          # 겹침·근접 구간
    open_ep = {}           # (pair, kind) -> 진행 중 구간
    dts = [inst[i + 1][0] - inst[i][0] for i in range(len(inst) - 1)]
    period = sorted(dts)[len(dts) // 2] if dts else 0.5
    g = {'min_gap': math.inf, 'min_gap_at': None, 'min_center': math.inf, 'min_center_at': None,
         'overlap_samples': 0, 'near_samples': 0, 'max_penetration': 0.0}

    def close_ep(key):
        e = open_ep.pop(key, None)
        if e:
            e['duration_s'] = round(e['t_end'] - e['t_start'] + period, 3)
            episodes.append(e)

    for tc, snap in inst:
        rs = sorted(snap, key=_rkey)
        seen = set()
        for i in range(len(rs)):
            for j in range(i + 1, len(rs)):
                ra, rb = rs[i], rs[j]
                sa, sb = snap[ra], snap[rb]
                key = f'{ra}-{rb}'
                seen.add(key)
                dc = math.hypot(sa[1] - sb[1], sa[2] - sb[2])
                if dc > diag + 3.0:          # 멀리 떨어진 쌍: 다각형 계산 생략, 하한만 기록
                    gap, pen = dc - diag, 0.0
                else:
                    gap, pen = poly_gap(body_polygon(*sa[1:4], fp_x, fp_y), body_polygon(*sb[1:4], fp_x, fp_y))
                st = pairs.setdefault(key, {'pair': key, 'instants': 0, 'min_gap': math.inf, 'min_gap_at': None,
                                            'min_center': math.inf, 'min_center_at': None,
                                            'overlaps': 0, 'overlap_s': 0.0, 'overlap_samples': 0,
                                            'near': 0, 'near_samples': 0, 'max_penetration': 0.0})
                st['instants'] += 1
                rec = {'time': sa[4], 'gap': round(gap, 4), 'center': round(dc, 4), 'penetration': round(pen, 4),
                       ra: [sa[1], sa[2], sa[3]], rb: [sb[1], sb[2], sb[3]]}
                if gap < st['min_gap']:
                    st['min_gap'], st['min_gap_at'] = gap, rec
                if dc < st['min_center']:
                    st['min_center'], st['min_center_at'] = dc, rec
                if gap < g['min_gap']:
                    g['min_gap'], g['min_gap_at'] = gap, dict(rec, pair=key)
                if dc < g['min_center']:
                    g['min_center'], g['min_center_at'] = dc, dict(rec, pair=key)
                st['max_penetration'] = max(st['max_penetration'], pen)
                g['max_penetration'] = max(g['max_penetration'], pen)
                for kind, cond in (('overlap', gap <= 0.0), ('near', gap < near)):
                    k2 = (key, kind)
                    e = open_ep.get(k2)
                    if e and (not cond or tc - e['_t_last'] > gap_break):
                        close_ep(k2)
                        e = None
                    if cond:
                        st[kind + '_samples'] += 1
                        g[kind + '_samples'] += 1
                        if e is None:
                            e = open_ep[k2] = {'pair': key, 'kind': kind, 'start': sa[4], 't_start': tc,
                                               'end': sa[4], 't_end': tc, '_t_last': tc, 'samples': 0,
                                               'min_gap': math.inf, 'max_penetration': 0.0,
                                               'min_center': math.inf, 'at_min': None}
                            st['overlaps' if kind == 'overlap' else 'near'] += 1
                        e['end'], e['t_end'], e['_t_last'] = sa[4], tc, tc
                        e['samples'] += 1
                        e['max_penetration'] = max(e['max_penetration'], pen)
                        e['min_center'] = min(e['min_center'], dc)
                        if gap < e['min_gap'] or (gap == e['min_gap'] and gap <= 0 and pen >= e['max_penetration']):
                            e['min_gap'], e['at_min'] = gap, rec
        # 이 순간에 표본이 빠진 쌍은 구간을 끊는다
        for k2 in [k for k in open_ep if k[0] not in seen]:
            close_ep(k2)
    for k2 in list(open_ep):
        close_ep(k2)
    for e in episodes:
        e.pop('_t_last', None)
        e['min_gap'] = round(e['min_gap'], 4)
        e['min_center'] = round(e['min_center'], 4)
        e['max_penetration'] = round(e['max_penetration'], 4)
    for st in pairs.values():
        st['overlap_s'] = round(sum(e['duration_s'] for e in episodes
                                    if e['pair'] == st['pair'] and e['kind'] == 'overlap'), 3)
        st['min_gap'] = round(st['min_gap'], 4)
        st['min_center'] = round(st['min_center'], 4)
        st['max_penetration'] = round(st['max_penetration'], 4)
    ov = [e for e in episodes if e['kind'] == 'overlap']
    nr = [e for e in episodes if e['kind'] == 'near']
    return {
        'run_dir': run_dir, 'poses': path, 'footprint': [fp_x, fp_y], 'align_s': align, 'near_m': near,
        'robots': sorted(per, key=_rkey), 'samples': {r: len(v) for r, v in per.items()}, 'bad_lines': bad,
        'instants': len(inst), 'period_s': round(period, 3),
        'min_gap': None if g['min_gap'] == math.inf else round(g['min_gap'], 4), 'min_gap_at': g['min_gap_at'],
        'min_center': None if g['min_center'] == math.inf else round(g['min_center'], 4),
        'min_center_at': g['min_center_at'],
        'overlaps': len(ov), 'overlap_s': round(sum(e['duration_s'] for e in ov), 3),
        'overlap_samples': g['overlap_samples'], 'max_penetration': round(g['max_penetration'], 4),
        'near': len(nr), 'near_samples': g['near_samples'],
        'pairs': [pairs[k] for k in sorted(pairs, key=lambda s: tuple(_rkey(x) for x in s.split('-')))],
        'episodes': sorted(episodes, key=lambda e: (e['t_start'], e['pair'], e['kind'])),
    }


def _fmt_pose(rec, r):
    p = rec.get(r)
    return f'{r}({p[0]:.3f},{p[1]:.3f},{p[2]:.1f}°)' if p else r


def report(res, top=10):
    L = []
    L.append(f"# body_overlap  {res['run_dir']}")
    L.append(f"footprint {res['footprint'][0]:.3f} x {res['footprint'][1]:.3f} (pose 중심)  정렬 ±{res['align_s']} s  "
             f"순간 {res['instants']} (주기 {res['period_s']} s)  로봇 {' '.join(res['robots'])}  깨진 줄 {res['bad_lines']}")
    if res['min_gap'] is None:
        L.append('2대 이상 동시 표본 없음')
    else:
        a = res['min_gap_at']
        r1, r2 = a['pair'].split('-')
        L.append(f"최소 gap {res['min_gap']:.3f} m  @ {a['time']} {a['pair']}  중심 {a['center']:.3f} m  "
                 f"{_fmt_pose(a, r1)} {_fmt_pose(a, r2)}")
        c = res['min_center_at']
        r1, r2 = c['pair'].split('-')
        L.append(f"최소 중심거리 {res['min_center']:.3f} m  @ {c['time']} {c['pair']}  gap {c['gap']:.3f} m  "
                 f"{_fmt_pose(c, r1)} {_fmt_pose(c, r2)}")
        L.append(f"겹침(gap ≤ 0) {res['overlaps']}회 {res['overlap_s']:.1f} s ({res['overlap_samples']} 표본, 최대 침투 "
                 f"{res['max_penetration']:.3f} m)   gap < {res['near_m']} m {res['near']}회 ({res['near_samples']} 표본, 겹침 포함)")
        L.append('')
        L.append('| 쌍 | 순간 | 최소 gap m | 시각 | 그때 중심 m | 최소 중심 m | 겹침 회 | 겹침 s | 최대 침투 m | <near 회 |')
        L.append('| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |')
        for st in res['pairs']:
            a = st['min_gap_at'] or {}
            L.append(f"| {st['pair']} | {st['instants']} | {st['min_gap']:.3f} | {a.get('time', '-')} | "
                     f"{a.get('center', float('nan')):.3f} | {st['min_center']:.3f} | {st['overlaps']} | "
                     f"{st['overlap_s']:.1f} | {st['max_penetration']:.3f} | {st['near']} |")
        eps = [e for e in res['episodes'] if e['kind'] == 'near']
        if eps:
            L.append('')
            L.append(f'gap < {res["near_m"]} m 구간 (gap 작은 순 {min(top, len(eps))}/{len(eps)}):')
            for e in sorted(eps, key=lambda e: (e['min_gap'], -e['max_penetration']))[:top]:
                a = e['at_min']
                r1, r2 = e['pair'].split('-')
                L.append(f"  {e['start']}~{e['end']} ({e['duration_s']:.1f} s, {e['samples']} 표본) {e['pair']} "
                         f"최소 gap {e['min_gap']:.3f} 침투 {e['max_penetration']:.3f} 최소 중심 {e['min_center']:.3f}  "
                         f"@{a['time']} {_fmt_pose(a, r1)} {_fmt_pose(a, r2)}")
    mg = 'nan' if res['min_gap'] is None else f"{res['min_gap']:.3f}"
    mc = 'nan' if res['min_center'] is None else f"{res['min_center']:.3f}"
    L.append(f"body_overlap: min_gap={mg} m overlaps={res['overlaps']} near(<{res['near_m']:g})={res['near']} "
             f"min_center={mc} overlap_s={res['overlap_s']:.1f} near_samples={res['near_samples']} "
             f"instants={res['instants']}")
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description='poses.log 차체 다각형 간격·겹침 측정 (종료 코드 항상 0)')
    ap.add_argument('run_dir')
    ap.add_argument('--fp-x', type=float, default=0.63, help='footprint x 길이 m (pose 중심)')
    ap.add_argument('--fp-y', type=float, default=0.63, help='footprint y 길이 m (pose 중심)')
    ap.add_argument('--align', type=float, default=0.3, help='같은 순간으로 묶는 표본 시각 차 s')
    ap.add_argument('--near', type=float, default=0.05, help='근접 기준 gap m')
    ap.add_argument('--top', type=int, default=10, help='근접 구간 출력 개수')
    ap.add_argument('--json', help='결과 JSON 경로')
    a = ap.parse_args(argv)
    try:
        res = analyze(a.run_dir, a.fp_x, a.fp_y, a.align, a.near)
    except Exception as ex:  # 측정 도구: 실패해도 0 으로 끝내고 요약줄에 표시
        print(f'body_overlap: ERROR {type(ex).__name__}: {ex}  ({a.run_dir})')
        return 0
    print(report(res, a.top))
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(res, f, ensure_ascii=False, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
