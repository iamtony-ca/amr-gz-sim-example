#!/usr/bin/env python3
"""[isaac_fleet_ws Measure] 측정 판 하나를 분석한다 (stdlib 만).

  python3 -I analyze_scale.py <scale 폴더 results/scale/<이름>> <판 폴더 results/runs/<이름>/n<N>> [--skip-sec 300]

정상 구간 = 릴레이 기동 + skip ~ 릴레이 기동 + <분> (계획 값). 판 폴더 시각은 컨테이너 시계 (UTC) 이다.
  - 주 지표: 판 폴더 res_monitor.log 의 cpu1m (gz 기준선과 같은 res_monitor.py, /proc/stat 60 s) — 평균 / p95 / 최대
  - 교차 확인: sampler/host.csv (10 s 표본 → 60 s 이동 평균), 컨테이너별 cgroup CPU, 비컨테이너 CPU, load1, 클럭
  - 유휴 배경: timeline.json 의 idle 구간 (판 시작 전, 우리 프로세스 없음) 의 host.csv 평균
  - 프로세스 범주별 CPU (sampler/proc.csv, 1 코어 = 100), GPU (gpu.csv), 오염 플래그 (flags.log)
  - check_run.json (RTF, missed rate, 노드 사망, 완주, 최소 거리, watch 요약) + 정상 구간 missed rate
결과: <scale 폴더>/analysis.json 과 표준출력 요약.
"""
import argparse, collections, datetime, json, os, re, statistics as st, sys


AMHS = ('fleet_decision_node', 'navigation_manager_node', 'robot_status_manager', 'nav_safety_manager_node',
        'roi_range_manager_node', 'nav_stuck_manager_node', 'path_validator_node', 'winros_bridge',
        'velocity_modifier', 'three_scan_merger_node', 'collision_detector', 'safety_plc_sim', 'tracked_pose_sim',
        'robot_status_manager_node', 'winros_bridge_node', 'velocity_modifier_node', 'safety_plc_sim.py', 'tracked_pose_sim.py',
        'collision_detector_node')


def sod(t):
    h, m, s = t.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)


def pct(v, q):
    if not v: return None
    v = sorted(v); k = (len(v) - 1) * q; f = int(k); c = min(f + 1, len(v) - 1)
    return v[f] + (v[c] - v[f]) * (k - f)


def r1(x, n=1):
    return None if x is None else round(x, n)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('run'); ap.add_argument('--skip-sec', type=float, default=300)
    a = ap.parse_args()
    OUT, RUN = a.out.rstrip('/'), a.run.rstrip('/')
    res = collections.OrderedDict(); res['scale_dir'] = OUT; res['run_dir'] = RUN
    tl = json.load(open(os.path.join(OUT, 'timeline.json'))) if os.path.exists(os.path.join(OUT, 'timeline.json')) else {}
    res['timeline'] = tl
    # 릴레이 기동 (UTC 시:분:초) → epoch
    launch = open(os.path.join(RUN, 'launch.log'), errors='replace').read() if os.path.exists(os.path.join(RUN, 'launch.log')) else ''
    m = re.search(r'\[(\d\d:\d\d:\d\d)\] 릴레이 관제 기동', launch)
    qlog = os.path.join(os.path.dirname(RUN), 'queue.log')
    q = open(qlog, errors='replace').read() if os.path.exists(qlog) else ''
    mm = re.search(r'relay at (\d\d:\d\d:\d\d), running (\d+) min', q)
    mins = int(mm.group(2)) if mm else None
    ref = tl.get('launch', tl.get('idle_start', 0))
    relay_ep = None
    if m and ref:
        d0 = datetime.datetime.fromtimestamp(ref, datetime.timezone.utc).replace(hour=0, minute=0, second=0, microsecond=0)
        relay_ep = d0.timestamp() + sod(m.group(1))
        if relay_ep < ref - 3600: relay_ep += 86400
    res['relay_start_utc'] = m.group(1) if m else None
    res['minutes'] = mins
    w0 = relay_ep + a.skip_sec if relay_ep else None
    w1 = relay_ep + mins * 60 if (relay_ep and mins) else None
    res['window'] = {'start': w0, 'end': w1, 'minutes': r1((w1 - w0) / 60) if (w0 and w1) else None}

    # res_monitor (주 지표)
    cpu = []; load = []; freq = []
    rm = os.path.join(RUN, 'res_monitor.log')
    rs = relay_ep and (sod(m.group(1)) + a.skip_sec)
    re_ = relay_ep and (sod(m.group(1)) + mins * 60 + 30)
    for line in (open(rm, errors='replace') if os.path.exists(rm) else []):
        x = re.match(r'(\d\d:\d\d:\d\d) cpu1m +([\d.]+)% load1 +([\d.]+).*freq avg (\d+)', line)
        if not x: continue
        t = sod(x.group(1))
        if rs is not None and t < rs - 43200: t += 86400
        if rs is None or (rs <= t <= re_):
            cpu.append(float(x.group(2))); load.append(float(x.group(3))); freq.append(float(x.group(4)))
    res['res_monitor_cpu1m'] = {'n': len(cpu), 'mean': r1(st.mean(cpu)) if cpu else None, 'p95': r1(pct(cpu, .95)),
                                'max': max(cpu) if cpu else None, 'min': min(cpu) if cpu else None,
                                'load1_mean': r1(st.mean(load), 2) if load else None, 'load1_max': max(load) if load else None,
                                'freq_avg_mean_mhz': round(st.mean(freq)) if freq else None}

    # host.csv
    hdr = None; rows = []
    hp = os.path.join(OUT, 'sampler', 'host.csv')
    for line in (open(hp) if os.path.exists(hp) else []):
        p = line.strip().split(',')
        if hdr is None: hdr = p; continue
        try: rows.append([float(x) for x in p])
        except ValueError: pass

    def hwin(t0, t1):
        return [r for r in rows if t0 <= r[0] <= t1]

    def summ(rr):
        if not rr: return None
        H = {k: i for i, k in enumerate(hdr)}
        hc = [r[H['host_cpu']] for r in rr]
        roll = [st.mean(hc[i:i + 6]) for i in range(0, max(1, len(hc) - 5))]
        o = {'n10s': len(rr), 'host_mean': r1(st.mean(hc)), 'roll60_p95': r1(pct(roll, .95)), 'roll60_max': r1(max(roll)),
             'load1_mean': r1(st.mean(r[H['load1']] for r in rr), 2), 'freq_avg_mean': round(st.mean(r[H['freq_avg']] for r in rr)),
             'freq_avg_min': round(min(r[H['freq_avg']] for r in rr)), 'mem_avail_min_mb': round(min(r[H['mem_avail_mb']] for r in rr))}
        for k in hdr:
            if k.startswith('cg_'):
                v = [r[H[k]] for r in rr if r[H[k]] >= -0.5 or k == 'cg_nonctr']
                o[k] = r1(st.mean(v), 2) if v else None
        return o

    if rows:
        if tl.get('idle_start') and tl.get('launch'):
            res['idle'] = summ(hwin(tl['idle_start'] + 15, tl['launch']))
        if w0 and w1:
            res['steady_host'] = summ(hwin(w0, w1))

    # proc.csv
    cats = collections.defaultdict(float); labs = collections.defaultdict(float); rss = collections.defaultdict(float)
    ts = set(); kit_rss = []
    pp = os.path.join(OUT, 'sampler', 'proc.csv')
    if w0 and w1 and os.path.exists(pp):
        for line in open(pp):
            p = line.strip().split(',')
            if p[0] == 't' or len(p) != 6: continue
            t = float(p[0])
            if not (w0 <= t <= w1): continue
            if p[2] in AMHS: p[1] = 'amhs/field nodes'      # 예전 표본의 범주 보정
            ts.add(t); cats[p[1]] += float(p[4]); labs[p[2]] += float(p[4]); rss[p[2]] += float(p[5])
            if p[1] == 'isaac_kit': kit_rss.append(float(p[5]))
    n = len(ts) or 1
    res['proc_core_pct'] = {k: r1(v / n) for k, v in sorted(cats.items(), key=lambda x: -x[1])}
    res['proc_core_pct_sum'] = r1(sum(cats.values()) / n)
    res['proc_top_labels'] = {k: r1(v / n) for k, v in sorted(labs.items(), key=lambda x: -x[1])[:30]}
    res['kit_rss_mb_max'] = max(kit_rss) if kit_rss else None

    # GPU
    g = []
    gp = os.path.join(OUT, 'sampler', 'gpu.csv')
    for line in (open(gp) if os.path.exists(gp) else []):
        p = line.strip().split(',')
        if p[0] == 't': continue
        try:
            t = float(p[0])
            if w0 and w1 and w0 <= t <= w1: g.append((float(p[1]), float(p[2]), float(p[3])))
        except (ValueError, IndexError): pass
    res['gpu'] = {'n': len(g), 'util_mean': r1(st.mean(x[0] for x in g)) if g else None, 'util_max': max(x[0] for x in g) if g else None,
                  'mem_used_max_mb': max(x[1] for x in g) if g else None, 'power_mean_w': r1(st.mean(x[2] for x in g)) if g else None}

    # 오염
    fl = []
    fp = os.path.join(OUT, 'sampler', 'flags.log')
    for line in (open(fp) if os.path.exists(fp) else []):
        if 'CONTAMINATED' not in line: continue
        t = float(line.split()[0])
        if w0 and w1 and w0 - 60 <= t <= w1: fl.append(line.strip())
    res['contamination_flags_in_window'] = fl

    # check_run.json + 정상 구간 missed rate
    cj = os.path.join(OUT, 'check_run.json')
    cr = json.load(open(cj)) if os.path.exists(cj) else {}
    res['isaac'] = cr.get('isaac')
    rob = collections.OrderedDict()
    for name, v in sorted((cr.get('robots') or {}).items(), key=lambda kv: int(kv[0][1:])):
        miss_w = 0
        if rs is not None:
            for line in open(os.path.join(RUN, name + '.log'), errors='replace'):
                if 'missed its desired rate' not in line: continue
                x = re.search(r' (\d\d:\d\d:\d\d)\.\d+ ', line)
                if x:
                    t = sod(x.group(1))
                    if t < rs - 43200: t += 86400
                    if rs <= t <= re_: miss_w += 1
        rel = cr.get('relay', {})
        rob[name] = {'missed_total': v['missed_rate_total'], 'missed_steady': miss_w, 'missed_by_node': v['missed_rate'],
                     'died': len(v['died']), 'tracebacks': sum(v['tracebacks'].values()),
                     'route_done': rel.get('per_robot', {}).get(name, {}).get('route_done'),
                     'route_done_per_10min': rel.get('route_done_per_robot_per_10min', {}).get(name),
                     'node_pass': rel.get('per_robot', {}).get(name, {}).get('node_pass'),
                     'dist_m': (cr.get('poses') or {}).get('dist_m', {}).get(name),
                     'aborting': v['events'].get('Aborting', 0)}
    res['robots'] = rob
    res['min_center_dist_m'] = (cr.get('poses') or {}).get('min_center_dist_m')
    res['watch'] = cr.get('watch')
    js = os.path.join(RUN, 'isaac_stats.json')
    if os.path.exists(js):
        try: res['isaac_stats'] = json.load(open(js))
        except ValueError: pass
    json.dump(res, open(os.path.join(OUT, 'analysis.json'), 'w'), indent=1, ensure_ascii=False)

    # 요약
    R = res['res_monitor_cpu1m']; I = res.get('idle') or {}; S = res.get('steady_host') or {}
    print(f"== {os.path.basename(OUT)}  robots={len(rob)}  relay {res['relay_start_utc']}Z +{mins} min, window {res['window']['minutes']} min")
    print(f"   idle 배경 (판 전): host {I.get('host_mean')} %  (620 {I.get('cg_isaac-sim-620')}, ros2-jazzy {I.get('cg_ros2-jazzy')}, 비컨테이너 {I.get('cg_nonctr')})")
    print(f"   res_monitor cpu1m: mean {R['mean']}  p95 {R['p95']}  max {R['max']}  (n={R['n']})  load1 {R['load1_mean']}  freq {R['freq_avg_mean_mhz']} MHz")
    print(f"   sampler host: mean {S.get('host_mean')}  roll60 p95 {S.get('roll60_p95')} max {S.get('roll60_max')}  "
          f"620 {S.get('cg_isaac-sim-620')}  jazzy {S.get('cg_ros2-jazzy')}  비컨테이너 {S.get('cg_nonctr')}")
    print(f"   프로세스 (1코어=100): {res['proc_core_pct']}  합 {res['proc_core_pct_sum']}")
    print(f"   GPU: {res['gpu']}")
    i = res['isaac'] or {}
    print(f"   Isaac: rtf {i.get('rtf_overall')} (10s 최저 {i.get('rtf_min_10s')}), late {i.get('late_frames_total')}, kit {i.get('kit_cpu_one_core_mean')} %")
    for k, v in rob.items():
        print(f"   {k}: done {v['route_done']} ({v['route_done_per_10min']}/10min) missed {v['missed_total']} (정상구간 {v['missed_steady']}) died {v['died']} tb {v['tracebacks']}")
    print(f"   최소 중심거리 {res['min_center_dist_m']}  오염 플래그 {len(fl)}")
    for w in (res['watch'] or [])[-2:]:
        print('   watch:', w[:200])


if __name__ == '__main__':
    sys.exit(main())
