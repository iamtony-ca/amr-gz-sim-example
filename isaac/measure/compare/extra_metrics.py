#!/usr/bin/env python3
"""[S5 11-18] compare_runs.py 에 없는 지표 (설계 3.8절): 620 cgroup CPU (판정), sim RTF (판정), cpu1m (적기만).

  python3 -I extra_metrics.py <A 판> <B 판> [--skip-sec 300] [--json out.json] [--cg-rel 0.10] [--rtf-abs 0.02]

- cg620_mean: <results>/scale/<이름>/sampler/host.csv 의 cg_isaac-sim-620 평균 (릴레이 기동 + skip-sec ~ 릴레이 기동 + 계획 분, done − 10 s 를 넘지 않게).
  릴레이 기동 = launch.log '[HH:MM:SS] 릴레이 관제 기동' (컨테이너 UTC) 을 timeline.json launch 뒤 첫 같은 시각으로.
- sim_rtf / sim_rtf_steady: gz = sim_stats.json (gz_rtf_logger), isaac = isaac_stats.json 의 rtf / rtf_steady.
- cpu1m_mean: res_monitor.log (Isaac 만). 판정 안 함.
- 한쪽에 없는 지표는 NA (실패 아님). rc 0 = 범위 안, 2 = 범위 밖.
"""
import argparse, csv, json, os, re, statistics, sys


def scale_dir(run):
    run = os.path.abspath(run.rstrip('/'))
    name = os.path.basename(os.path.dirname(run))
    return os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(run))), 'scale', name)


def relay_epoch(run, launch):
    try:
        m = re.search(r'\[(\d\d):(\d\d):(\d\d)\] 릴레이 관제 기동', open(os.path.join(run, 'launch.log'), errors='replace').read())
    except OSError:
        return None
    if not m:
        return None
    sod = int(m[1]) * 3600 + int(m[2]) * 60 + int(m[3])
    e = (int(launch) // 86400) * 86400 + sod
    return e + 86400 if e < launch - 60 else e


def metrics(run, skip):
    out = {}
    sd = scale_dir(run)
    try:
        tl = json.load(open(os.path.join(sd, 'timeline.json')))
        rows = list(csv.DictReader(open(os.path.join(sd, 'sampler', 'host.csv'))))
        r0 = relay_epoch(run, tl['launch'])
        if r0 is None:   # launch.log 를 잃은 판 (11-18 dry 사고): 판 직후 드라이버가 원본 launch.log 로 쓴 check_run.json 의 relay_start
            hh, mm_, ss = map(int, json.load(open(os.path.join(sd, 'check_run.json')))['relay_start'].split(':'))
            r0 = (int(tl['launch']) // 86400) * 86400 + hh * 3600 + mm_ * 60 + ss
            r0 = r0 + 86400 if r0 < tl['launch'] - 60 else r0
            out['relay_from'] = 'scale/check_run.json'
        mins = tl.get('minutes')
        if mins is None:
            ln = [l for l in open(os.path.join(sd, 'plan.txt')) if l.strip() and not l.startswith('#')]
            mins = float(ln[0].split()[1])
        t0, t1 = r0 + skip, min(tl.get('done', 1e18) - 10, r0 + float(mins) * 60)   # 정리 구간은 뺀다
        v = [float(r['cg_isaac-sim-620']) for r in rows if t0 <= float(r[next(iter(r))]) <= t1 and r.get('cg_isaac-sim-620')]
        if v:
            out['cg620_mean'] = round(statistics.mean(v), 2); out['cg620_n'] = len(v)
        h = [float(r['host_cpu']) for r in rows if t0 <= float(r[next(iter(r))]) <= t1]
        if h:
            out['host_cpu_mean'] = round(statistics.mean(h), 2)
    except (OSError, KeyError, TypeError, ValueError):
        pass
    for f in ('sim_stats.json', 'isaac_stats.json'):
        try:
            j = json.load(open(os.path.join(run, f)))
        except (OSError, ValueError):
            continue
        if j.get('rtf') is not None:
            out['sim_rtf'] = j['rtf']
        if j.get('rtf_steady') is not None:
            out['sim_rtf_steady'] = j['rtf_steady']
        out['rtf_src'] = f
        break
    try:
        c = [float(m[1]) for m in re.finditer(r'\d\d:\d\d:\d\d cpu1m +([\d.]+)%', open(os.path.join(run, 'res_monitor.log')).read())]
        if c:
            out['cpu1m_mean_all'] = round(statistics.mean(c), 2)
    except OSError:
        pass
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('a'); ap.add_argument('b')
    ap.add_argument('--skip-sec', type=float, default=300); ap.add_argument('--json')
    ap.add_argument('--cg-rel', type=float, default=0.10); ap.add_argument('--rtf-abs', type=float, default=0.02)
    o = ap.parse_args()
    A, B = metrics(o.a, o.skip_sec), metrics(o.b, o.skip_sec)
    rows, bad = [], 0
    for k, kind, tol in (('cg620_mean', 'rel', o.cg_rel), ('sim_rtf', 'abs', o.rtf_abs), ('sim_rtf_steady', 'abs', o.rtf_abs),
                         ('host_cpu_mean', 'info', None), ('cpu1m_mean_all', 'info', None)):
        a, b = A.get(k), B.get(k)
        if a is None or b is None:
            v, d = 'NA', None
        elif kind == 'info':
            v, d = 'INFO', b - a
        else:
            d = abs(a - b) if kind == 'abs' else (abs(a - b) / max(abs(a), abs(b)) if max(abs(a), abs(b)) else 0)
            v = 'OK' if d <= tol + 1e-12 else 'OUT'
            bad += v == 'OUT'
        rows.append({'metric': k, 'a': a, 'b': b, 'tol': f'{kind}:{tol}' if tol is not None else kind, 'diff': d, 'verdict': v})
    print(f'A = {o.a}  ({A.get("rtf_src")}, cg n {A.get("cg620_n")})\nB = {o.b}  ({B.get("rtf_src")}, cg n {B.get("cg620_n")})')
    for r in rows:
        d = '' if r['diff'] is None else f"{r['diff']:.3g}"
        print(f"  {r['metric']:16s} {str(r['a']):>8s} {str(r['b']):>8s} {r['tol']:>9s} {d:>7s}  {r['verdict']}")
    print(f'RESULT {"OK" if not bad else "OUT"} (범위 밖 {bad})')
    if o.json:
        json.dump({'a': A, 'b': B, 'rows': rows}, open(o.json, 'w'), indent=1, ensure_ascii=False)
    return 2 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
