#!/usr/bin/env python3
"""[dev30 11-18] proc_watch.csv 의 메모리 추세 요약 (rss_trend.py 보조: 판 전체 합과 큰 프로세스의 앞·뒤 반 기울기).
  python3 -I mem_trend.py <판 폴더> [--skip-min 5] [--json out]
- 표본 시각마다 HOST 아닌 줄의 rss_mb 합 (= 기록기가 잡은 ROS·gz·Kit 프로세스 RSS 합) 과 HOST 줄의 MemAvailable.
- 기울기 (최소제곱, MB/h): 전체 [skip, 끝], 앞 반, 뒤 반. 뒤 반 기울기가 앞 반보다 작으면 "포화" (할당이 끝나 가는 중).
- RSS 상위 8 프로세스 (label,pid) 마다 처음·끝·기울기 (앞/뒤 반).
"""
import argparse, collections, json, os, sys


def slope(pts):
    if len(pts) < 3: return None
    n = len(pts); mx = sum(p[0] for p in pts) / n; my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    return sum((p[0] - mx) * (p[1] - my) for p in pts) / sxx * 3600 if sxx else None


def r1(x):
    return None if x is None else round(x, 1)


ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--skip-min', type=float, default=5); ap.add_argument('--json')
a = ap.parse_args()
p = a.run if a.run.endswith('.csv') else os.path.join(a.run, 'proc_watch.csv')
rows = []
for ln in open(p, errors='replace'):
    q = ln.strip().split(',')
    if len(q) != 5 or q[0] == 't': continue
    try: rows.append((float(q[0]), q[1], int(q[2]), float(q[3]), float(q[4])))
    except ValueError: pass
if not rows:
    sys.exit('표본 없음')
t0 = rows[0][0]; t_skip = t0 + a.skip_min * 60; t_end = rows[-1][0]; mid = (t_skip + t_end) / 2
tot = collections.defaultdict(float); host = {}; proc = collections.defaultdict(list); cpu = collections.defaultdict(float)
for t, lab, pid, c, rss in rows:
    if lab == 'HOST': host[t] = rss; continue
    if lab == 'ALERT': continue
    tot[t] += rss; proc[(lab, pid)].append((t, rss)); cpu[t] += c
T = sorted(t for t in tot if t >= t_skip)
out = {'csv': p, 'samples': len(tot), 'hours': round((t_end - t0) / 3600, 3), 'skip_min': a.skip_min}
pts = [(t, tot[t]) for t in T]
out['rss_sum_mb_first'] = r1(pts[0][1]) if pts else None; out['rss_sum_mb_last'] = r1(pts[-1][1]) if pts else None
out['rss_sum_slope_mb_h'] = r1(slope(pts)); out['rss_sum_slope_first_half'] = r1(slope([x for x in pts if x[0] <= mid]))
out['rss_sum_slope_second_half'] = r1(slope([x for x in pts if x[0] >= mid]))
hp = [(t, v) for t, v in sorted(host.items()) if t >= t_skip]
out['host_avail_mb_first'] = r1(hp[0][1]) if hp else None; out['host_avail_mb_last'] = r1(hp[-1][1]) if hp else None
out['host_avail_slope_mb_h'] = r1(slope(hp))
out['proc_cpu_sum_mean'] = r1(sum(cpu[t] for t in T) / len(T)) if T else None
top = sorted(proc.items(), key=lambda kv: -max(v for _, v in kv[1]))[:8]
out['top'] = []
for (lab, pid), v in top:
    v = [x for x in v if x[0] >= t_skip]
    if len(v) < 3: continue
    out['top'].append({'label': lab, 'pid': pid, 'first_mb': r1(v[0][1]), 'last_mb': r1(v[-1][1]), 'max_mb': r1(max(x[1] for x in v)),
                       'slope_first_half': r1(slope([x for x in v if x[0] <= mid])), 'slope_second_half': r1(slope([x for x in v if x[0] >= mid]))})
print(f"{p}: 표본 {out['samples']}, {out['hours']} h, 앞 {a.skip_min:g} 분 제외")
print(f"  RSS 합 {out['rss_sum_mb_first']} → {out['rss_sum_mb_last']} MB, 기울기 {out['rss_sum_slope_mb_h']} MB/h "
      f"(앞 반 {out['rss_sum_slope_first_half']}, 뒤 반 {out['rss_sum_slope_second_half']})")
print(f"  호스트 MemAvailable {out['host_avail_mb_first']} → {out['host_avail_mb_last']} MB, 기울기 {out['host_avail_slope_mb_h']} MB/h")
print(f"  기록 프로세스 CPU 합 평균 {out['proc_cpu_sum_mean']} %")
for x in out['top']:
    print(f"  {x['label'][:30]:30s} {x['pid']:>8d} {x['first_mb']:>8} → {x['last_mb']:>8} (최대 {x['max_mb']}) MB/h 앞 {x['slope_first_half']} 뒤 {x['slope_second_half']}")
if a.json:
    json.dump(out, open(a.json, 'w'), indent=1, ensure_ascii=False)
