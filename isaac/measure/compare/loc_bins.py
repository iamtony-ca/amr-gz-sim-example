#!/usr/bin/env python3
"""[dev30b 11-18] loc_<r>.jsonl 위치 오차의 5 분 구간 (앞 30 s 뺌, hold_stats.py 와 같음) + 연속 두 표본 사이 (추정−참값) 이 0.3 m 넘게 바뀐 점프 수·최대 빈틈.
  python3 -I loc_bins.py <판 폴더> [<판 폴더>...] [--robot r1] [--bin-min 5]     (컨테이너 isaac-sim 으로)"""
import argparse, json, os


def pct(v, q):
    v = sorted(v); return v[min(len(v) - 1, int(q * (len(v) - 1) + 0.5))] if v else None


ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--robot', default='r1'); ap.add_argument('--bin-min', type=float, default=5)
a = ap.parse_args()
for D in a.runs:
    rows = []
    for ln in open(os.path.join(D, f'loc_{a.robot}.jsonl'), errors='replace'):
        try: rows.append(json.loads(ln))
        except ValueError: pass
    t0 = rows[0]['t']; rows = [r for r in rows if r['t'] - t0 >= 30]
    # 점프 = 추정−참값 벡터가 연속 두 표본 사이에 0.3 m 넘게 바뀜 (주행 거리는 빼고 추정만의 튐을 본다)
    ex = [(r['est'][0] - r['truth'][0], r['est'][1] - r['truth'][1]) for r in rows]
    jumps = sum(1 for p, q in zip(ex, ex[1:]) if ((q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2) ** 0.5 > 0.3)
    gap = max((q['t'] - p['t'] for p, q in zip(rows, rows[1:])), default=0)
    print(f"{os.path.basename(os.path.dirname(D.rstrip('/')))}  표본 {len(rows)}, 점프(>0.3 m) {jumps}, 최대 빈틈 {gap:.2f} s")
    b = a.bin_min * 60; k = 0
    while True:
        v = [r['err_m'] * 100 for r in rows if k * b <= r['t'] - t0 < (k + 1) * b]
        if not v and k * b > rows[-1]['t'] - t0: break
        if v: print(f"   {k * a.bin_min:3.0f}-{(k + 1) * a.bin_min:3.0f}분 n {len(v):4d} 중앙 {pct(v, .5):.2f} p95 {pct(v, .95):.2f} 최대 {max(v):.2f} cm")
        k += 1
