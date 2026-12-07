#!/usr/bin/env python3
"""[dev30 11-18] 30 분 판과 15 분 (gz 는 10 분) 판을 분당 값·같은 구간으로 비교한다 (설계 S4REST_S5_DESIGN.md 5장).
  python3 -I per_min.py <기준 판> <dev30 판> [--win 300:900] [--bin 300] [--json out.json]
  (컨테이너 isaac-sim 으로: r*.log 가 0600 일 수 있다)

판마다:
- 릴레이 기동 (launch.log '[HH:MM:SS] 릴레이 관제 기동') ~ 끝 (watch.log 마지막 '요약' 시각; 없으면 relay.log 마지막 줄) = span.
- 전체: relay [OK]·노선 완주·중간 노드 통과·[FAIL:abort]·그 밖 [FAIL], 거리 (poses.log). 분당 = 수 / span 분.
  abort_mid = 끝 5 s 전의 abort (끝 abort 는 END 가 남은 노선을 끊은 것).
- 같은 구간 (--win, 릴레이 기동 기준 초): 위 수, 거리, cg620 평균·host CPU·MemAvailable (scale/<이름>/sampler/host.csv).
- 구간별 (--bin 초): [OK]·완주·거리·cg620·MemAvailable — 시간에 따른 추세.
- 사망·재기동 (compare_runs.node_info), watch 요약 (충돌 의심·잼·노드 사망), RTF (isaac_stats.json / sim_stats.json; 10 s 표본의 최소와 앞·뒤 반 평균).
비교는 분당 값의 비 (dev30/기준) 와 같은 구간 값의 차이를 적기만 한다. 판정 (사망 0, [FAIL] 0, RTF, cg620 rel 0.10) 은 표 끝에 따로.
"""
import argparse, csv, collections, json, os, re, statistics, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)   # [정리 11-18] compare_runs·extra_metrics 는 같은 폴더
import compare_runs as CR  # noqa: E402
import extra_metrics as EM  # noqa: E402


def sod(t):
    h, m, s = t.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)


def rd(p):
    try:
        return open(p, errors='replace').read()
    except OSError:
        return ''


def unwrap(t, ref):
    return t + 86400 if t < ref - 43200 else t


def run_metrics(D, win, binsec):
    D = CR.resolve_run(D)
    m = collections.OrderedDict(run=D)
    launch = rd(os.path.join(D, 'launch.log'))
    mt = re.search(r'\[(\d\d:\d\d:\d\d)\] 릴레이 관제 기동', launch)
    if not mt:
        m['error'] = 'launch.log 에 릴레이 기동 없음'; return m
    r0 = sod(mt.group(1)); m['relay_start'] = mt.group(1)
    relay = rd(os.path.join(D, 'relay.log')).splitlines()
    wl = rd(os.path.join(D, 'watch.log'))
    summ = [l for l in wl.splitlines() if '요약' in l]
    end = None
    if summ:
        x = re.match(r'\[(\d\d:\d\d:\d\d)\]', summ[-1])
        if x: end = unwrap(sod(x.group(1)), r0)
    if end is None:
        ts = [sod(x.group(1)) for x in (re.match(r'\[(\d\d:\d\d:\d\d)\]', l) for l in relay) if x]
        end = unwrap(ts[-1], r0) if ts else r0
    span = (end - r0) / 60.0; m['span_min'] = round(span, 2)
    ev = []   # (t_rel, kind, robot)
    for l in relay:
        x = re.match(r'\[(\d\d:\d\d:\d\d)\] \[(r\d+)\] \[(OK|FAIL:[a-z_]+)\] (.*)', l)
        if not x: continue
        t = unwrap(sod(x.group(1)), r0) - r0
        k = x.group(3)
        if k == 'OK':
            k = 'route' if '노선 완주' in x.group(4) else ('npass' if '중간 노드 통과' in x.group(4) else 'ok_other')
        ev.append((t, k, x.group(2)))
    end_rel = end - r0

    def cnt(lo, hi):
        c = collections.Counter(k for t, k, _ in ev if lo <= t < hi)
        ok = c['route'] + c['npass'] + c['ok_other']
        fo = sum(v for k, v in c.items() if k.startswith('FAIL:') and k != 'FAIL:abort')
        return ok, c['route'], c['npass'], c['FAIL:abort'], fo
    ok, rt, npass, ab, fo = cnt(-1e9, 1e9)
    ab_mid = sum(1 for t, k, _ in ev if k == 'FAIL:abort' and t < end_rel - 5)
    m.update(relay_ok=ok, route_done=rt, node_pass=npass, abort=ab, abort_mid=ab_mid, fail_other=fo)
    m['fail_kinds'] = dict(collections.Counter(k for _, k, _ in ev if k.startswith('FAIL:')))
    # 거리
    poses = []
    for l in rd(os.path.join(D, 'poses.log')).splitlines():
        p = l.split()
        if len(p) < 5: continue
        try: poses.append((unwrap(sod(p[0]), r0) - r0, p[1], float(p[2]), float(p[3])))
        except ValueError: continue

    def dist(lo, hi):
        last, d = {}, 0.0
        for t, r, x, y in poses:
            if not (lo <= t < hi): continue
            if r in last: d += ((x - last[r][0]) ** 2 + (y - last[r][1]) ** 2) ** 0.5
            last[r] = (x, y)
        return d
    m['dist_m'] = round(dist(-1e9, 1e9), 1)
    for k in ('relay_ok', 'route_done', 'node_pass', 'dist_m'):
        m[k + '_per_min'] = round(m[k] / span, 3) if span > 0 else None
    # 표본기
    sd = EM.scale_dir(D); host = []
    try:
        tl = json.load(open(os.path.join(sd, 'timeline.json')))
        re0 = EM.relay_epoch(D, tl['launch'])
        for r in csv.DictReader(open(os.path.join(sd, 'sampler', 'host.csv'))):
            host.append((float(r['t']) - re0, float(r['cg_isaac-sim-620'] or 0), float(r['host_cpu']), float(r['mem_avail_mb'])))
    except (OSError, KeyError, ValueError, TypeError):
        pass

    def hs(lo, hi, i):
        v = [h[i] for h in host if lo <= h[0] < hi]
        return round(statistics.mean(v), 2) if v else None
    lo, hi = win
    wok, wrt, wnp, wab, wfo = cnt(lo, hi)
    m['win'] = {'sec': [lo, hi], 'relay_ok': wok, 'route_done': wrt, 'node_pass': wnp, 'abort': wab, 'fail_other': wfo,
                'dist_m': round(dist(lo, hi), 1), 'cg620': hs(lo, hi, 1), 'host_cpu': hs(lo, hi, 2), 'mem_avail_mb': hs(lo, hi, 3)}
    m['full_cg620'] = hs(300, end_rel - 10, 1)
    bins = []
    b = 0
    while b < end_rel - 30:
        e = min(b + binsec, end_rel)
        o, r_, n_, a_, f_ = cnt(b, e)
        bins.append({'from_s': b, 'to_s': round(e), 'relay_ok': o, 'route_done': r_, 'dist_m': round(dist(b, e), 1),
                     'cg620': hs(b, e, 1), 'mem_avail_mb': hs(b, e, 3)})
        b += binsec
    m['bins'] = bins
    # 사망·재기동·watch
    ni = CR.node_info(D)
    m['node_died'] = sum(len(v['died']) for v in ni.values())
    m['respawn'] = sum(c - 1 for v in ni.values() for c in v['started'].values() if c > 1)
    m['nodes_started'] = sum(len(v['started']) for v in ni.values())
    if summ:
        s = summ[-1]
        for k, rx in CR.WATCH_KEYS:
            x = re.search(rx, s)
            if x: m[k] = int(x.group(1))
        mn = re.search(r'최소 ([\d.]+) m', s)
        if mn: m['watch_min_dist_m'] = float(mn.group(1))
    m['watch_alerts'] = sum(1 for l in wl.splitlines() if '!!' in l)
    # RTF
    for f in ('isaac_stats.json', 'sim_stats.json'):
        try: j = json.load(open(os.path.join(D, f)))
        except (OSError, ValueError): continue
        m['rtf_src'] = f; m['rtf'] = j.get('rtf'); m['rtf_steady'] = j.get('rtf_steady')
        if j.get('maxrss_mb') is not None: m['kit_maxrss_mb'] = j['maxrss_mb']
        if j.get('cpu_pct_one_core_steady') is not None: m['kit_cpu_one_core'] = j['cpu_pct_one_core_steady']
        rep = [r for r in j.get('reports', []) if r.get('wall', 0) > 60 and r.get('rtf') is not None]
        if f == 'sim_stats.json':
            rep = []
            for l in rd(os.path.join(D, 'rtf.log')).splitlines():
                if l.startswith('[gz] RTF '):
                    try:
                        o = json.loads(l[9:])
                        if o.get('rtf') is not None and o['wall'] > 60: rep.append(o)
                    except ValueError: pass
        if rep:
            v = [r['rtf'] for r in rep]; h = len(v) // 2
            m['rtf_min10s'] = round(min(v), 4); m['rtf_n'] = len(v)
            m['rtf_first_half'] = round(statistics.mean(v[:h]), 4) if h else None
            m['rtf_second_half'] = round(statistics.mean(v[h:]), 4)
        break
    return m


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('a'); ap.add_argument('b')
    ap.add_argument('--win', default='300:900'); ap.add_argument('--bin', type=int, default=300); ap.add_argument('--json')
    o = ap.parse_args()
    win = tuple(float(x) for x in o.win.split(':'))
    A, B = run_metrics(o.a, win, o.bin), run_metrics(o.b, win, o.bin)
    print(f"A (기준) = {A['run']}  span {A.get('span_min')} 분\nB (dev30) = {B['run']}  span {B.get('span_min')} 분")
    print(f"{'지표':24s} {'A':>10s} {'B':>10s} {'B/A':>7s}")
    for k in ('relay_ok_per_min', 'route_done_per_min', 'node_pass_per_min', 'dist_m_per_min', 'abort', 'abort_mid', 'fail_other',
              'node_died', 'respawn', 'watch_collision_suspect', 'watch_jam_allstop', 'watch_jam_single', 'watch_jam_nofinish',
              'watch_node_died', 'watch_min_dist_m', 'rtf', 'rtf_steady', 'rtf_min10s', 'rtf_first_half', 'rtf_second_half',
              'kit_cpu_one_core', 'kit_maxrss_mb', 'full_cg620'):
        a, b = A.get(k), B.get(k)
        r = f'{b / a:.3f}' if isinstance(a, (int, float)) and isinstance(b, (int, float)) and a else ''
        print(f'{k:24s} {str(a):>10s} {str(b):>10s} {r:>7s}')
    print(f"같은 구간 {win[0]:.0f}–{win[1]:.0f} s (릴레이 기동 기준)")
    for k in ('relay_ok', 'route_done', 'node_pass', 'abort', 'fail_other', 'dist_m', 'cg620', 'host_cpu', 'mem_avail_mb'):
        a, b = A['win'].get(k), B['win'].get(k)
        r = f'{b / a:.3f}' if isinstance(a, (int, float)) and isinstance(b, (int, float)) and a else ''
        print(f'  {k:22s} {str(a):>10s} {str(b):>10s} {r:>7s}')
    for nm, M in (('A', A), ('B', B)):
        print(f'{nm} 구간별 ({o.bin} s): from  ok  route  dist_m  cg620  mem_avail_mb')
        for b in M['bins']:
            print(f"   {b['from_s']:5.0f}-{b['to_s']:<5d} {b['relay_ok']:4d} {b['route_done']:4d} {b['dist_m']:7.1f} {str(b['cg620']):>7s} {str(b['mem_avail_mb']):>9s}")
    # 판정 (B)
    cg = (A['win'].get('cg620'), B['win'].get('cg620'))
    cgd = abs(cg[0] - cg[1]) / max(cg) if None not in cg and max(cg) else None
    bad = []
    if B.get('node_died'): bad.append('node_died')
    if B.get('fail_other'): bad.append('fail_other')
    if B.get('watch_node_died'): bad.append('watch_node_died')
    if B.get('rtf') is not None and B['rtf'] < 0.97: bad.append('rtf<0.97')
    if cgd is not None and cgd > 0.10: bad.append(f'cg620 같은 구간 rel {cgd:.3f}>0.10')
    print(f"판정 B: 사망 {B.get('node_died')}, relay [FAIL] (abort 밖) {B.get('fail_other')}, RTF {B.get('rtf')}, "
          f"cg620 같은 구간 {cg[0]}→{cg[1]} (rel {cgd if cgd is None else round(cgd, 3)}) → {'OK' if not bad else 'OUT ' + ','.join(bad)}")
    if o.json:
        json.dump({'a': A, 'b': B, 'bad': bad}, open(o.json, 'w'), indent=1, ensure_ascii=False)
    return 2 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
