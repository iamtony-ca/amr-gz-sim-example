#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[11-05 롱런] 프로세스별 RSS 추이 (메모리 누수 의심) — proc_watch.csv 의 기울기 (MB/h).

proc_watch.csv 는 run_ab.sh 가 PROC_WATCH=1 일 때 띄우는 verify/bigmap_1009/proc_watch.py 가 쓴다
(t,label,pid,cpu,rss_mb — HOST 줄의 rss_mb 는 MemAvailable MB, ALERT 줄은 메모리 안전장치 발동).

    python3 rss_trend.py <판 폴더 | proc_watch.csv> [--skip-min 10] [--top 15] [--warn-mb-h 20]

출력
  - 프로세스 (label, pid) 마다: 표본 수·기간 h·처음/끝/최대 RSS·기울기 MB/h (최소제곱)·평균 CPU %
    기울기 ≥ --warn-mb-h 이고 기간 ≥ 1 h 이면 앞에 '!!'. 같은 label 이 pid 를 바꿨으면 (respawn) 따로 줄이 생긴다.
  - label 합계 (로봇 여러 대의 같은 노드를 더한 것) 기울기 상위
  - 시간대별: ROS·gz 프로세스 RSS 합 평균, 호스트 MemAvailable 평균 (GB)
기동 직후 --skip-min 분은 뺀다 (지도·costmap 할당으로 RSS 가 원래 올라가는 구간).
"""
import argparse
import collections
import os
import sys


def load(path):
    rows = []
    with open(path, errors='replace') as f:
        for ln in f:
            p = ln.strip().split(',')
            if len(p) != 5 or p[0] == 't':
                continue
            try:
                rows.append((float(p[0]), p[1], int(p[2]), float(p[3]), float(p[4])))
            except ValueError:
                continue
    return rows


def slope(pts):
    """[(t s, v)] → v 의 기울기 (단위/h). 표본 2 개 미만이면 None."""
    n = len(pts)
    if n < 2:
        return None
    mt = sum(t for t, _ in pts) / n
    mv = sum(v for _, v in pts) / n
    sxx = sum((t - mt) ** 2 for t, _ in pts)
    if sxx <= 0:
        return None
    return sum((t - mt) * (v - mv) for t, v in pts) / sxx * 3600.0


def analyze(path, skip_min=10.0, top=15, warn=20.0, out=print):
    rows = load(path)
    if not rows:
        out(f'proc_watch 표본 없음: {path}')
        return 1
    t_first = min(r[0] for r in rows)
    t_cut = t_first + skip_min * 60
    alerts = [r for r in rows if r[1] == 'ALERT']
    host = [(t, v) for t, lab, _, _, v in rows if lab == 'HOST' and t >= t_cut]
    proc = collections.defaultdict(list)          # (label, pid) → [(t, rss, cpu)]
    for t, lab, pid, cpu, rss in rows:
        if lab in ('HOST', 'ALERT') or t < t_cut:
            continue
        proc[(lab, pid)].append((t, rss, cpu))
    span_h = (max(r[0] for r in rows) - t_first) / 3600
    out(f'== rss_trend {path}  기간 {span_h:.2f} h, 앞 {skip_min:.0f} 분 제외, 프로세스 {len(proc)}개'
        + (f', !! ALERT (메모리 안전장치) {len(alerts)}줄' if alerts else ''))
    res = []
    for (lab, pid), v in proc.items():
        s = slope([(t, r) for t, r, _ in v])
        dur = (v[-1][0] - v[0][0]) / 3600
        res.append((s if s is not None else 0.0, lab, pid, len(v), dur, v[0][1], v[-1][1], max(r for _, r, _ in v),
                    sum(c for _, _, c in v) / len(v)))
    res.sort(key=lambda x: -x[0])
    out(f'{"":2s} {"label":34s} {"pid":>8s} {"표본":>5s} {"기간h":>6s} {"처음MB":>7s} {"끝MB":>7s} {"최대MB":>7s} {"MB/h":>7s} {"CPU%":>6s}')
    for s, lab, pid, n, dur, r0, r1, rmax, cpu in res[:top]:
        mark = '!!' if (s >= warn and dur >= 1.0) else '  '
        out(f'{mark} {lab[:34]:34s} {pid:8d} {n:5d} {dur:6.2f} {r0:7.0f} {r1:7.0f} {rmax:7.0f} {s:7.1f} {cpu:6.1f}')
    nwarn = sum(1 for x in res if x[0] >= warn and x[4] >= 1.0)
    # label 합계 (같은 노드 여러 대): 표본 시각 (proc_watch 한 바퀴) 별로 더한다
    agg = collections.defaultdict(lambda: collections.defaultdict(float))
    for (lab, _), v in proc.items():
        for t, r, _ in v:
            agg[lab][round(t)] += r
    lres = []
    for lab, d in agg.items():
        pts = sorted(d.items())
        s = slope(pts)
        if s is not None:
            lres.append((s, lab, pts[0][1], pts[-1][1], len({p for (l2, p) in proc if l2 == lab})))
    lres.sort(key=lambda x: -x[0])
    out('-- label 합계 기울기 상위 (MB/h, 처음→끝 MB, pid 수)')
    out('   ' + '; '.join(f'{lab} {s:+.1f} ({a:.0f}→{b:.0f}, {npid})' for s, lab, a, b, npid in lres[:8]))
    hs = slope(host)
    if hs is not None:
        out(f'-- 호스트 MemAvailable 기울기 {hs:+.0f} MB/h (음수 = 메모리가 줄어든다), 처음 {host[0][1] / 1024:.1f} GB → 끝 {host[-1][1] / 1024:.1f} GB')
    # 시간대별
    tot = collections.defaultdict(float)
    for (lab, _), v in proc.items():
        for t, r, _ in v:
            tot[round(t)] += r
    by_h = collections.defaultdict(list)
    for t, s in tot.items():
        by_h[int((t - t_first) // 3600)].append(s)
    hv = collections.defaultdict(list)
    for t, v in host:
        hv[int((t - t_first) // 3600)].append(v)
    out('-- 시간대별 (판 기동 기준 h): ROS·gz RSS 합 평균 GB / MemAvailable 평균 GB')
    out('   ' + '  '.join(f'{h}h {sum(v) / len(v) / 1024:.2f}/{(sum(hv[h]) / len(hv[h]) / 1024) if hv.get(h) else float("nan"):.1f}'
                          for h, v in sorted(by_h.items())))
    out(f'판정 참고: 기울기 ≥ {warn:.0f} MB/h (1 h 이상 산 프로세스) {nwarn}개' + (' — 누수 의심, 원자료 확인' if nwarn else ''))
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src', help='판 폴더 또는 proc_watch.csv')
    ap.add_argument('--skip-min', type=float, default=10.0)
    ap.add_argument('--top', type=int, default=15)
    ap.add_argument('--warn-mb-h', type=float, default=20.0)
    a = ap.parse_args()
    p = os.path.join(a.src, 'proc_watch.csv') if os.path.isdir(a.src) else a.src
    if not os.path.exists(p):
        print(f'proc_watch.csv 없음: {p} (run_ab.sh 를 PROC_WATCH=1 로 돌려야 생긴다)')
        return 2
    return analyze(p, a.skip_min, a.top, a.warn_mb_h)


if __name__ == '__main__':
    sys.exit(main())
