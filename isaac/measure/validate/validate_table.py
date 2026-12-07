#!/usr/bin/env python3
"""[isaac_fleet_ws validate] 검증 판 (results/scale/isf_scale_n*_<접두사>*) 표 만들기 (호스트, 읽기만).
  python3 -I validate_table.py [접두사 v_] [--json out.json]
열: 모드, N, 판 길이, 유휴 배경, 호스트 cpu1m 평균 (p95), Isaac RTF (전체/10 s 최저), Kit CPU, 로봇별 완주/10분·missed·사망·Aborting,
loc 오차 (중앙/p95/최대 cm, yaw p95), 최소 중심거리, watch 충돌 의심, 노드 CPU 상위.
"""
import glob, json, os, re, sys

WS = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
pre = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('--') else 'v_'
jout = sys.argv[sys.argv.index('--json') + 1] if '--json' in sys.argv else None
rows = []
for d in sorted(glob.glob(f'{WS}/results/scale/isf_scale_n*_{pre}*'), key=os.path.getmtime):
    name = os.path.basename(d)
    try:
        an = json.load(open(f'{d}/analysis.json'))
    except Exception:
        rows.append({'name': name, 'error': 'analysis.json 없음'}); continue
    run = an['run_dir']
    modes = open(f'{d}/modes.txt').read().strip() if os.path.exists(f'{d}/modes.txt') else ''
    ex = {}
    try:
        ex = json.load(open(f'{run}/validate_extra.json'))
    except Exception:
        pass
    w = ' '.join(an.get('watch') or [])
    m = re.search(r'충돌 의심 (\d+)회 \(최소 ([0-9.]+) m\)', w)
    r = {'name': name, 'modes': modes, 'N': an['timeline']['N'], 'minutes': an['minutes'],
         'idle_host': an['idle'].get('host_mean'), 'idle_other': (an['timeline'].get('idle_other_name'), an['timeline'].get('idle_other_max')),
         'cpu1m': an['res_monitor_cpu1m'].get('mean'), 'cpu1m_p95': an['res_monitor_cpu1m'].get('p95'),
         'sampler_host': an['steady_host'].get('host_mean'), 'window_min': an['window']['minutes'],
         'rtf': (an['isaac'] or {}).get('rtf_overall'), 'rtf_min10': (an['isaac'] or {}).get('rtf_min_10s'),
         'kit': (an['isaac'] or {}).get('kit_cpu_one_core_mean'), 'proc': an.get('proc_core_pct'), 'top': an.get('proc_top_labels'),
         'robots': an['robots'], 'min_center': an.get('min_center_dist_m'),
         'watch_collision': (int(m.group(1)), float(m.group(2))) if m else None, 'watch': w,
         'deaths_watch': re.search(r'노드 사망 (\d+)대', w).group(1) if re.search(r'노드 사망 (\d+)대', w) else None,
         'contam': an.get('contamination_flags_in_window'), 'gpu': an.get('gpu'),
         'loc': {k[4:]: v for k, v in ex.items() if k.startswith('loc_')}, 'node_cpu': ex.get('node_cpu')}
    rows.append(r)

for r in rows:
    if 'error' in r:
        print(f"| {r['name']} | {r['error']} |"); continue
    rob = '; '.join(f"{k} {v['route_done']}개 ({v['route_done_per_10min']}/10분) miss {v['missed_total']}/{v['missed_steady']} 사망 {v['died']} abort {v['aborting']}"
                    for k, v in r['robots'].items())
    loc = '; '.join(f"{k} {100*v['err_m']['median']:.1f}/{100*v['err_m']['p95']:.1f}/{100*v['err_m']['max']:.1f} cm yaw p95 {v['err_yaw_deg']['p95']}°"
                    for k, v in r['loc'].items() if isinstance(v, dict) and v.get('n'))
    print(f"| {r['name']} | {r['modes'].replace('modes ', '')[:60]} | {r['minutes']} | {r['idle_host']} | {r['cpu1m']} ({r['cpu1m_p95']}) | "
          f"{r['rtf']}/{r['rtf_min10']} | {r['kit']} | {rob} | {loc} | {r['min_center']} | {r['watch_collision']} |")
if jout:
    json.dump(rows, open(jout, 'w'), indent=1, ensure_ascii=False)
