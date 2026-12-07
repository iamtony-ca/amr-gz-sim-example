#!/usr/bin/env python3
"""[10-09 W1 큰 지도 시험] 판 폴더 하나를 요약한다 (측정 도구, 판정 없음).

  bigmap_report.py <판 폴더> [--json out.json]
- 노드별 CPU (코어 1개 = 100 %) 평균·p95·최대, RSS 최대 (proc_watch.csv, relay 시작 +60 s 부터 = 정상 주행 구간)
  + 기동 구간 (relay 전) 최대 CPU·RSS
- 호스트 CPU 평균·최대 (5 s 표본, 60 s 이동 평균 최대), MemAvailable 최소
- 기동: 노드 로그 시각 (logger 시각 — 줄 단위라 쪼개짐 영향 없음) map_server·planner_server·static_planner 활성, fleet '지도 수신' 등
- 'missed its desired rate' 줄 수와 최저 rate (노드별·종류별)
- probe (clear 응답·planner 별 계획 시간), 바퀴 수 (relay '[OPS] r1 loop')
"""
import argparse, collections, csv, json, os, re, statistics, sys
from datetime import datetime

TS = re.compile(r'\[(INFO|WARN|ERROR|DEBUG)\s+(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\s')


def ts(line):
    m = TS.search(line)
    return datetime.strptime(m.group(2), '%Y-%m-%d %H:%M:%S.%f').timestamp() if m else None


def pct(v, q):
    v = sorted(v); return v[min(len(v) - 1, int(q * (len(v) - 1) + 0.5))] if v else 0


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--json')
    a = ap.parse_args(); D = a.run.rstrip('/')
    out = {'run': os.path.basename(D)}
    log = os.path.join(D, 'r1.log')
    lines = open(log, errors='replace').read().splitlines() if os.path.exists(log) else []
    # relay 시작 시각 (queue.log 'relay at HH:MM:SS')
    relay_t = None
    q = os.path.join(os.path.dirname(D), 'queue.log')
    if os.path.exists(q):
        for l in open(q, errors='replace'):
            m = re.search(r'relay at (\d\d:\d\d:\d\d)', l)
            if m:
                day = open(os.path.join(D, 'START')).read().strip() if False else None
                relay_hms = m.group(1)
    t0_launch = None
    for l in lines:
        t = ts(l)
        if t:
            t0_launch = t; break
    if t0_launch and 'relay_hms' in dir():
        d = datetime.fromtimestamp(t0_launch)
        h, mi, s = map(int, relay_hms.split(':'))
        relay_t = d.replace(hour=h, minute=mi, second=s, microsecond=0).timestamp()
    out['relay_t'] = relay_t
    # 기동 이정표
    marks = collections.OrderedDict()
    pats = [('map_server_active', r'\[map_server\]: Activating'),
            ('filter_mask_active', r'\[filter_mask_server\]: Activating'),
            ('global_static_resize', r'global_costmap.*Resizing (static layer|costmap) to'),
            ('planner_active', r'\[planner_server\]: Activating$|\[planner_server\]: Activating\x1b|\[planner_server\]: Activating\b(?! plugin)'),
            ('static_planner_active', r'\[static_planner_server\]: Activating\b(?! plugin)'),
            ('nav_active', r'lifecycle_manager_navigation\]: .*Managed nodes are active'),
            ('fleet_map', r'지도 수신')]
    for k, p in pats:
        r = re.compile(p)
        for l in lines:
            if r.search(l):
                marks[k] = ts(l)
                if marks[k] is None:
                    continue
                if k == 'fleet_map':
                    m = re.search(r'지도 수신 (\d+)x(\d+)', l); marks['fleet_map_size'] = m.group(0) if m else ''
                break
    out['marks_rel_s'] = {k: (round(v - t0_launch, 1) if isinstance(v, float) and t0_launch else v) for k, v in marks.items()}
    # missed rate
    mr = collections.defaultdict(list)
    r = re.compile(r'\[([a-z_]+)\]: ([A-Za-z ]+?) missed its desired rate of ([\d.]+) ?Hz\. Current loop rate is ([\d.]+) ?Hz')
    for l in lines:
        m = r.search(l)
        if m:
            mr[f'{m.group(1)} {m.group(2)} @{float(m.group(3)):g}Hz'].append((ts(l), float(m.group(4))))
    out['missed_rate'] = {k: {'n': len(v), 'min_hz': min(x[1] for x in v),
                              'n_after_relay': sum(1 for x in v if relay_t and x[0] and x[0] > relay_t + 60)} for k, v in mr.items()}
    # 기타 경고 (clear 시간 초과·costmap 대기 등)
    keys = ['Timed out clearing', 'Costmap data size mismatch', 'Sensor origin', 'timed out', 'Failed to create plan',
            'Could not transform', 'map update loop', 'Planner loop missed']
    out['warn_counts'] = {k: sum(1 for l in lines if k.lower() in l.lower()) for k in keys}
    # proc_watch
    pw = os.path.join(D, 'proc_watch.csv')
    cpu, rss, host, avail = collections.defaultdict(list), collections.defaultdict(float), [], []
    cpu_boot, rss_boot = collections.defaultdict(float), collections.defaultdict(float)
    if os.path.exists(pw):
        for row in csv.DictReader(open(pw)):
            t = float(row['t']); lab = row['label']
            if lab == 'ALERT':
                out['ALERT'] = row; continue
            c, m = float(row['cpu']), float(row['rss_mb'])
            steady = relay_t is not None and t > relay_t + 60
            if lab == 'HOST':
                if steady: host.append(c)
                avail.append(m); continue
            if steady:
                cpu[lab].append(c); rss[lab] = max(rss[lab], m)
            else:
                cpu_boot[lab] = max(cpu_boot[lab], c); rss_boot[lab] = max(rss_boot[lab], m)
    procs = {}
    for lab in set(cpu) | set(cpu_boot):
        v = cpu.get(lab, [])
        procs[lab] = {'cpu_mean': round(statistics.mean(v), 1) if v else None, 'cpu_p95': round(pct(v, .95), 1) if v else None,
                      'cpu_max': round(max(v), 1) if v else None, 'rss_max_mb': round(max(rss.get(lab, 0), rss_boot.get(lab, 0))),
                      'boot_cpu_max': round(cpu_boot.get(lab, 0), 1)}
    out['procs'] = dict(sorted(procs.items(), key=lambda kv: -(kv[1]['cpu_mean'] or 0)))
    if host:
        mv = [statistics.mean(host[i:i + 12]) for i in range(max(1, len(host) - 11))]
        out['host'] = {'cpu_mean': round(statistics.mean(host), 1), 'cpu_1min_max': round(max(mv), 1)}
    if avail:
        out['host_mem_avail_min_mb'] = round(min(avail))
    out['rss_total_ws_mb'] = round(sum(p['rss_max_mb'] for p in procs.values()))
    # probe
    pr = os.path.join(D, 'bigmap_probe.jsonl')
    if os.path.exists(pr):
        P = [json.loads(l) for l in open(pr) if l.strip()]
        out['clear_wall_s'] = [p.get('wall_s') for p in P if p['kind'] == 'clear']
        pl = collections.defaultdict(list)
        for p in P:
            if p['kind'] == 'plan':
                pl[p['planner']].append({k: p.get(k) for k in ('planning_time_s', 'wall_s', 'error_code', 'poses', 'error')})
        out['plans'] = pl
    # 바퀴 수
    rl = os.path.join(D, 'relay.log')
    if os.path.exists(rl):
        it = [int(m.group(1)) for m in re.finditer(r'\[OPS\] r1 loop \S+ iter=(\d+)', open(rl, errors='replace').read())]
        out['laps'] = max(it) if it else 0
    s = json.dumps(out, ensure_ascii=False, indent=1)
    if a.json:
        open(a.json, 'w').write(s)
    print(s)


if __name__ == '__main__':
    main()
