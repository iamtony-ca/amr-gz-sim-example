#!/usr/bin/env python3
"""[S5 11-18] 동작만 비교: compare_runs.py 의 node_info·behaviour·judge·DEFAULT_TOL 을 그대로 불러 쓴다 (구조 비교 없음).
  python3 -I beh_only.py <A 판> <B 판> [--skip-sec 300] [--json out]
쓰는 곳: 구조 파일 (RUN_INFO·launch.log 등) 을 잃은 기준 판 (lay4on, s4r — 11-18 dry 사고, <판>/DRY_OVERWRITE_1118.txt) 의 동작 비교.
  behaviour() 가 읽는 relay.log·r*.log·watch.log·isaac_stats.json·res_monitor.log·poses.log 는 그 판들에서 온전하다.
  launch.log 가 없으면 cpu1m 은 릴레이 기동 거르기 없이 전체 평균 (참고값)."""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # [정리 11-18] compare_runs 는 같은 폴더
import compare_runs as CR  # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument('a'); ap.add_argument('b')
ap.add_argument('--skip-sec', type=float, default=300); ap.add_argument('--json')
o = ap.parse_args()
tols = {k: CR.parse_tol(v) for k, v in CR.DEFAULT_TOL.items()}
ma = CR.behaviour(o.a, CR.node_info(o.a), o.skip_sec); mb = CR.behaviour(o.b, CR.node_info(o.b), o.skip_sec)
rows, out = [], 0
for k in list(ma) + [k for k in mb if k not in ma]:
    t = CR.tol_for(k, tols); v, d = CR.judge(ma.get(k), mb.get(k), t)
    rows.append({'metric': k, 'a': ma.get(k), 'b': mb.get(k), 'tol': f'{t[0]}:{t[1]:g}' if t else '-', 'diff': d, 'verdict': v})
    out += v in ('OUT', 'MISSING')
print(f'A = {o.a}\nB = {o.b}')
for r in rows:
    d = '' if r['diff'] is None else f"{r['diff']:.3g}"
    print(f"  {r['metric']:28s} {str(r['a']):>12s} {str(r['b']):>12s} {r['tol']:>10s} {d:>8s}  {r['verdict']}")
print(f'RESULT 범위 밖 {out}')
if o.json:
    json.dump(rows, open(o.json, 'w'), indent=1, ensure_ascii=False)
sys.exit(2 if out else 0)
