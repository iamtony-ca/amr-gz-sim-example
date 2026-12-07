#!/usr/bin/env python3
"""[isaac_fleet_ws Measure, CAD] CAD 로봇 모드 대수별 CPU 적합 + 기존 (gz 하네스 URDF, legacy) 적합과 비교 (stdlib 만).

  python3 -I fit_scale_cad.py [--cad 이름,...] [--legacy 이름,...]
  → 표준출력, results/scale/fit_cad.json   (fit.json / fit.txt (legacy) 는 건드리지 않는다)

계열: 호스트 cpu1m (res_monitor), 배경 보정 (원값 - (유휴 - 2.5)), 620 cgroup, 비컨테이너,
      프로세스 범주 (1 코어 = 100): isaac_kit, ROS 스택 (amhs/field nodes + nav2+loc), 기타.
판마다: 쌍별 증분, 잔차, 로봇별 최장 정지 (poses_isaac.jsonl, 정상구간), relay FAIL:abort.
"""
import json, math, os, re, sys
from datetime import datetime, timezone

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from fit_scale import lsq_se, quad, n_at, r2  # noqa: E402

WS = os.path.dirname(HERE)
SC = os.path.join(WS, 'results', 'scale')
CAD = ['isf_scale_n1_cad_a_amcl', 'isf_scale_n2_cad_a_amcl', 'isf_scale_n3_cad_a_amcl', 'isf_scale_n4_cad_a_amcl', 'isf_scale_n5_cad_a_amcl']
LEG = ['isf_scale_n1_a', 'isf_scale_n2_a', 'isf_scale_n3_a', 'isf_scale_n4_a', 'isf_scale_n4_long', 'isf_scale_n5_a']
BG0 = 2.5
ROS = ('amhs/field nodes', 'nav2+loc')


def standstill(run_dir, t0, t1, eps=0.10):
    """로봇별 최장 정지 (eps 반경 안에 머문 최장 구간, wall s) — 정상구간 [t0, t1] 만."""
    f = os.path.join(run_dir, 'poses_isaac.jsonl')
    if not os.path.exists(f):
        return {}
    anchor, start, last, best, over60 = {}, {}, {}, {}, {}
    for line in open(f):
        try:
            j = json.loads(line)
        except ValueError:
            continue
        w = j.get('wall')
        if w is None or w < t0 or w > t1:
            continue
        for r, p in (j.get('poses') or {}).items():
            x, y = p[0], p[1]
            if r not in anchor or math.hypot(x - anchor[r][0], y - anchor[r][1]) > eps:
                if r in start:
                    d = last[r] - start[r]
                    if d > best.get(r, (0,))[0]:
                        best[r] = (d, start[r], anchor[r])
                    if d >= 60:
                        over60[r] = over60.get(r, 0) + 1
                anchor[r], start[r] = (x, y), w
            last[r] = w
    for r in start:
        d = last[r] - start[r]
        if d > best.get(r, (0,))[0]:
            best[r] = (d, start[r], anchor[r])
        if d >= 60:
            over60[r] = over60.get(r, 0) + 1
    out = {}
    for r, (d, s, a) in sorted(best.items()):
        out[r] = {'max_s': round(d, 1), 'from_utc': datetime.fromtimestamp(s, timezone.utc).strftime('%H:%M:%S'),
                  'at': [round(a[0], 2), round(a[1], 2)], 'n_ge60s': over60.get(r, 0)}
    return out


def fail_abort(run_dir):
    f = os.path.join(run_dir, 'relay.log')
    if not os.path.exists(f):
        return None
    return sum(1 for l in open(f, errors='replace') if 'FAIL:abort' in l)


def row(name):
    sd = os.path.join(SC, name)
    j = json.load(open(os.path.join(sd, 'analysis.json')))
    R = j['res_monitor_cpu1m']; I = j.get('idle') or {}; S = j.get('steady_host') or {}
    P = j.get('proc_core_pct') or {}; rob = j['robots']; n = len(rob); bg = I.get('host_mean')
    W = j['window']
    rd = j.get('run_dir') or os.path.join(WS, 'results', 'runs', name, f'n{n}')
    if not os.path.isdir(rd):
        rd = os.path.join(WS, 'results', 'runs', name, f'n{n}')
    ros = sum(P.get(k, 0) for k in ROS)
    return {'name': name, 'n': n, 'win_min': W['minutes'], 'host': R['mean'], 'p95': R['p95'], 'max': R['max'],
            'bg_idle': bg, 'idle_nonctr': I.get('cg_nonctr'),
            'adj': round(R['mean'] - (bg - BG0), 2) if bg is not None else None,
            'ctr620': S.get('cg_isaac-sim-620'), 'nonctr': S.get('cg_nonctr'), 'jazzy': S.get('cg_ros2-jazzy'),
            'nonctr_jump': round(S.get('cg_nonctr') - I.get('cg_nonctr'), 2) if S.get('cg_nonctr') is not None and I.get('cg_nonctr') is not None else None,
            'load1': R['load1_mean'], 'freq': R['freq_avg_mean_mhz'],
            'kit': P.get('isaac_kit'), 'ros': round(ros, 1), 'amhs': P.get('amhs/field nodes'), 'nav2': P.get('nav2+loc'),
            'probes': P.get('harness_probes'), 'other': P.get('other'), 'vscode': P.get('user_vscode'),
            'launch': P.get('ros2_launch'), 'relay': P.get('fleet_relay'), 'proc_sum': j.get('proc_core_pct_sum'),
            'top': j.get('proc_top_labels'),
            'rtf': (j.get('isaac') or {}).get('rtf_overall'), 'rtf_min': (j.get('isaac') or {}).get('rtf_min_10s'),
            'late': (j.get('isaac') or {}).get('late_frames_total'),
            'gpu': (j.get('gpu') or {}).get('util_mean'), 'gpu_mem': (j.get('gpu') or {}).get('mem_used_max_mb'),
            'rss': j.get('kit_rss_mb_max'),
            'missed_steady': {k: v['missed_steady'] for k, v in rob.items()},
            'missed_total': {k: v['missed_total'] for k, v in rob.items()},
            'done10': {k: v['route_done_per_10min'] for k, v in rob.items()},
            'died': sum(v['died'] for v in rob.values()), 'tb': sum(v.get('tracebacks', 0) for v in rob.values()),
            'min_dist': j.get('min_center_dist_m'), 'flags': len(j.get('contamination_flags_in_window') or []),
            'watch': (j.get('watch') or [''])[-1][:200],
            'still': standstill(rd, W['start'], W['end']), 'fail_abort': fail_abort(rd)}


def fit(rows, key):
    xs = [r['n'] for r in rows if r[key] is not None]; ys = [r[key] for r in rows if r[key] is not None]
    if len(set(xs)) < 2:
        return None
    c, b, sec, seb, sres = lsq_se(xs, ys)
    f = {'fixed': round(c, 2), 'per_robot': round(b, 2), 'se_fixed': r2(sec), 'se_per_robot': r2(seb), 'resid_sd': r2(sres),
         'runs': [r['name'] for r in rows if r[key] is not None],
         'resid': {r['name']: round(r[key] - (c + b * r['n']), 2) for r in rows if r[key] is not None},
         'pred': {k: round(c + b * k, 1) for k in range(1, 8)},
         **{f'n_at_{t}': r2(n_at(c, b, t)) for t in (50, 55, 60)}}
    qq = quad(xs, ys) if len(set(xs)) >= 3 else None
    if qq:
        f['quad'] = {'c0': round(qq[0], 2), 'c1': round(qq[1], 2), 'c2': round(qq[2], 3),
                     **{f'n_at_{t}': r2(n_at(qq[0], qq[1], t, qq[2])) for t in (50, 55, 60)}}
    return f


def pairwise(rows, key):
    by = {}
    for r in rows:
        if r[key] is not None:
            by.setdefault(r['n'], []).append(r[key])
    ns = sorted(by); m = {k: sum(v) / len(v) for k, v in by.items()}
    return {f'{a}->{b}': round((m[b] - m[a]) / (b - a), 2) for a, b in zip(ns, ns[1:])}


def main():
    a = sys.argv[1:]
    cad = a[a.index('--cad') + 1].split(',') if '--cad' in a else CAD
    leg = a[a.index('--legacy') + 1].split(',') if '--legacy' in a else LEG
    cad = [x for x in cad if os.path.exists(os.path.join(SC, x, 'analysis.json'))]
    C = [row(x) for x in cad]; L = [row(x) for x in leg]
    out = {'cad_runs': cad, 'legacy_runs': leg, 'rows': {r['name']: r for r in C + L}, 'cad': {}, 'legacy': {}}
    print('== 판')
    for r in C + L:
        print(f"{r['name']:<26} N={r['n']} win {r['win_min']}m host {r['host']} (p95 {r['p95']} max {r['max']}) idle {r['bg_idle']} adj {r['adj']} "
              f"| 620 {r['ctr620']} nonctr {r['nonctr']} (idle {r['idle_nonctr']}, jump {r['nonctr_jump']}) | kit {r['kit']} ros {r['ros']} "
              f"(amhs {r['amhs']} nav2 {r['nav2']}) probes {r['probes']} other {r['other']} vsc {r['vscode']} | rtf {r['rtf']}/{r['rtf_min']} "
              f"late {r['late']} gpu {r['gpu']} | missed {r['missed_steady']} done10 {r['done10']} died {r['died']} mind {r['min_dist']} "
              f"abort {r['fail_abort']} flags {r['flags']}")
        if r['still']:
            print('     최장 정지: ' + ', '.join(f"{k} {v['max_s']} s @{v['at']} {v['from_utc']}Z (>=60 s {v['n_ge60s']})" for k, v in r['still'].items()))
    for lab, rows in (('cad', C), ('legacy', L)):
        print(f'== 적합 {lab} ({len(rows)} 판)')
        for key in ('host', 'adj', 'ctr620', 'nonctr', 'kit', 'ros', 'amhs', 'nav2', 'probes'):
            f = fit(rows, key)
            if not f:
                continue
            out[lab][key] = f; out[lab][key]['pairwise'] = pairwise(rows, key)
            q = f.get('quad')
            print(f"  {key:<7}: {f['fixed']:7.2f} (±{f['se_fixed'] or 0:.2f}) + {f['per_robot']:6.2f} (±{f['se_per_robot'] or 0:.2f})·N  sd {f['resid_sd']}  "
                  f"N@50 {f['n_at_50']} N@55 {f['n_at_55']} N@60 {f['n_at_60']}" + (f"  quad c2 {q['c2']}" if q else '')
                  + f"\n           쌍별 {f['pairwise']}  잔차 {f['resid']}")
        f = out[lab].get('ctr620')
        if f:
            for B in (2.5, 3.0, 4.0):
                out[lab].setdefault('ctr620_plus_B', {})[str(B)] = {f'n_at_{t}': round((t - B - f['fixed']) / f['per_robot'], 2) for t in (50, 55, 60)}
            print(f"  620+B → {out[lab]['ctr620_plus_B']}")
    # 같은 N 끼리 CAD - legacy
    print('== 같은 N: CAD - legacy')
    lb = {}
    for r in L:
        lb.setdefault(r['n'], []).append(r)
    out['diff'] = {}
    for r in C:
        if r['n'] not in lb:
            continue
        ref = [x for x in lb[r['n']] if x['name'] != 'isf_scale_n4_long'] or lb[r['n']]
        m = lambda k: sum(x[k] for x in ref) / len(ref)
        d = {k: round(r[k] - m(k), 2) for k in ('host', 'adj', 'ctr620', 'nonctr', 'kit', 'ros', 'amhs', 'nav2', 'probes', 'other')
             if r[k] is not None and all(x[k] is not None for x in ref)}
        d['ref'] = [x['name'] for x in ref]
        out['diff'][r['name']] = d
        print(f"  {r['name']}: {d}")
    json.dump(out, open(os.path.join(SC, 'fit_cad.json'), 'w'), indent=1, ensure_ascii=False)


if __name__ == '__main__':
    main()
