#!/usr/bin/env python3
"""[isaac_fleet_ws] Isaac 판 하나를 요약한다 (stdlib 만; python3 -I check_run.py <판 폴더> [--skip-sec 300] [--json out.json]).

  - Isaac RTF: world.log '[fleet] RTF {...}' (sim/wall, late_frames, kit CPU % of one core)
  - 로봇별 rN.log: 'missed its desired rate' 수 (노드별), 'process has died', Traceback, 'Failed to make progress' 등
  - relay.log: 로봇별 [OK] 수 (중간 노드 통과 / 노선 완주), 10 분당 노선 완주
  - poses.log: 로봇별 주행 거리, 최소 로봇 간 중심 거리
  - res_monitor.log: 호스트 cpu1m 평균·최대 (릴레이 기동 + skip 이후)
  - watch.log 요약 줄 (longrun_watch)
"""
import argparse, glob, collections, datetime, json, math, os, re, sys


def sod(t):
    h, m, s = t.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--skip-sec', type=float, default=300)
    ap.add_argument('--json', default=None)
    a = ap.parse_args(); D = a.run.rstrip('/')
    out = collections.OrderedDict(); out['run'] = D
    launch = open(os.path.join(D, 'launch.log'), errors='replace').read() if os.path.exists(os.path.join(D, 'launch.log')) else ''
    m = re.search(r'\[(\d\d:\d\d:\d\d)\] 릴레이 관제 기동', launch)
    relay_t = sod(m.group(1)) if m else None
    out['relay_start'] = m.group(1) if m else None
    # RTF
    rtf = []
    wlog = os.path.join(D, 'world.log')
    for line in (open(wlog, errors='replace') if os.path.exists(wlog) else []):
        if line.startswith('[fleet] RTF '):
            try: rtf.append(json.loads(line[len('[fleet] RTF '):]))
            except ValueError: pass
    if rtf:
        w = rtf[-1]['wall'] - rtf[0]['wall']; s = rtf[-1]['sim'] - rtf[0]['sim']
        out['isaac'] = {'reports': len(rtf), 'wall_s': round(rtf[-1]['wall'], 1), 'sim_s': round(rtf[-1]['sim'], 1),
                        'rtf_overall': round(s / w, 4) if w > 0 else None,
                        'rtf_min_10s': min(r['rtf'] for r in rtf), 'late_frames_total': sum(r.get('late_frames', 0) for r in rtf),
                        'kit_cpu_one_core_mean': round(sum(r['cpu_pct_one_core'] for r in rtf[1:]) / max(1, len(rtf) - 1), 1)}
    # 로봇 로그
    robots = {}
    for f in sorted(os.listdir(D)):
        if not re.fullmatch(r'r\d+\.log', f): continue
        name = f[:-4]; missed = collections.Counter(); died = []; tb = collections.Counter(); misc = collections.Counter()
        for line in open(os.path.join(D, f), errors='replace'):
            if 'missed its desired rate' in line:
                mm = re.match(r'\[([^\]]+)\]', line); missed[mm.group(1) if mm else '?'] += 1
            if 'process has died' in line: died.append(line.strip()[:200])
            mt = re.match(r'\[([a-z_0-9.-]+)\] Traceback', line)
            if mt: tb[mt.group(1)] += 1
            for k in ('Failed to make progress', 'Goal succeeded', 'Goal failed', 'Collision Ahead', 'Robot is out of bounds',
                      'Navigation failed', 'Aborting', 'Received a goal', 'Timed out', 'Message Filter dropping'):
                if k in line: misc[k] += 1
        robots[name] = {'missed_rate': dict(missed), 'missed_rate_total': sum(missed.values()), 'died': died,
                        'tracebacks': dict(tb), 'events': dict(misc)}
    out['robots'] = robots
    # relay
    okc = collections.defaultdict(lambda: {'node_pass': 0, 'route_done': 0, 'ok_other': 0, 'first': None, 'last': None})
    relay_lines = 0
    if os.path.exists(os.path.join(D, 'relay.log')):
        for line in open(os.path.join(D, 'relay.log'), errors='replace'):
            relay_lines += 1
            mm = re.search(r'\[(r\d+)\] \[OK\] (.*)', line)
            if not mm: continue
            c = okc[mm.group(1)]; rest = mm.group(2)
            if '노선 완주' in rest: c['route_done'] += 1
            elif '중간 노드 통과' in rest: c['node_pass'] += 1
            else: c['ok_other'] += 1
            mt = re.match(r'\[?(\d\d:\d\d:\d\d)', line)
            if mt: c['first'] = c['first'] or mt.group(1); c['last'] = mt.group(1)
    out['relay'] = {'lines': relay_lines, 'per_robot': dict(okc)}
    # poses
    dist = collections.defaultdict(float); last = {}; tlast = {}; mind = (9e9, None); first_t = last_t = None
    snap = {}
    if os.path.exists(os.path.join(D, 'poses.log')):
        for line in open(os.path.join(D, 'poses.log')):
            p = line.split()
            if len(p) < 5: continue
            t = sod(p[0]); r = p[1]; x, y = float(p[2]), float(p[3])
            if relay_t is not None and t < relay_t - 43200: t += 86400   # [Measure] UTC 자정 넘김
            first_t = first_t if first_t is not None else t; last_t = t
            if r in last: dist[r] += math.hypot(x - last[r][0], y - last[r][1])
            last[r] = (x, y); tlast[r] = t; snap[r] = (t, x, y)
            for q, (tq, xq, yq) in snap.items():
                if q != r and abs(tq - t) < 0.6:
                    d = math.hypot(x - xq, y - yq)
                    if d < mind[0]: mind = (d, f'{r}-{q}@{p[0]}')
    out['poses'] = {'span_s': round(last_t - first_t, 1) if first_t is not None else 0,
                    'dist_m': {k: round(v, 1) for k, v in sorted(dist.items())},
                    'min_center_dist_m': round(mind[0], 2) if mind[1] else None, 'min_at': mind[1]}
    # 완주율 (릴레이 기동 이후 시간 기준)
    if relay_t is not None and last_t is not None:
        span = (last_t - relay_t) / 60.0
        out['relay']['span_min_after_relay'] = round(span, 1)
        out['relay']['route_done_per_robot_per_10min'] = {r: round(c['route_done'] / span * 10, 2) for r, c in okc.items()} if span > 0 else {}
        out['relay']['node_pass_per_robot_per_10min'] = {r: round(c['node_pass'] / span * 10, 1) for r, c in okc.items()} if span > 0 else {}
    # res_monitor
    cpu = []
    rm = os.path.join(D, 'res_monitor.log')
    if os.path.exists(rm):
        for line in open(rm, errors='replace'):
            mm = re.match(r'(\d\d:\d\d:\d\d) cpu1m +([\d.]+)%', line)
            if mm:
                t = sod(mm.group(1))
                if relay_t is not None and t < relay_t - 43200: t += 86400   # [Measure] UTC 자정 넘김
                if relay_t is None or t >= relay_t + a.skip_sec: cpu.append(float(mm.group(2)))
    out['host_cpu1m'] = {'n': len(cpu), 'mean': round(sum(cpu) / len(cpu), 1) if cpu else None, 'max': max(cpu) if cpu else None,
                         'note': f'res_monitor 1분 평균, 릴레이 기동 + {a.skip_sec:.0f} s 이후'}
    wl = os.path.join(D, 'watch.log')
    out['watch'] = [l.strip() for l in open(wl, errors='replace') if '!!' in l or '요약' in l][-12:] if os.path.exists(wl) else []
    # [S5 e] winros shim 이 막은 명령 (sim_bin BLOCKED) — 하나라도 있으면 rc 1 (판 FAIL)
    blk = []
    for f in sorted(glob.glob(os.path.join(D, 'winros_shim_d*.log'))):
        blk += [f'{os.path.basename(f)}: {l.strip()[:120]}' for l in open(f, errors='replace') if 'BLOCKED' in l]
    out['winros_shim'] = {'logs': len(glob.glob(os.path.join(D, 'winros_shim_d*.log'))), 'blocked': len(blk), 'blocked_lines': blk[:5]}
    s = json.dumps(out, indent=1, ensure_ascii=False)
    print(s)
    if a.json:
        open(a.json, 'w').write(s + '\n')
    if blk:
        print(f'FAIL winros shim BLOCKED {len(blk)}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
