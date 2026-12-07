#!/usr/bin/env python3
"""[isaac_fleet_ws Measure] results/scale/*/analysis.json 을 모아 표와 대수별 CPU 적합 (고정비 + 로봇당) 을 낸다 (stdlib 만).

  python3 -I fit_scale.py [--include 이름,...] [--exclude 이름,...]  → 표준출력 (표 + 적합), results/scale/fit.json

gz 기준선 (probe/gz_baseline, sim_runs 기록): cpu1m N=1 10.4, N=2 16.8, N=5 48.4 %, 유휴 배경 2.5 %.
배경 보정 값 = Isaac 원값 - (그 판 직전 유휴 배경 - 2.5)   (gz 기준선과 같은 배경으로 맞춘 값)
"""
import glob, json, os, statistics as st, sys

HERE = os.path.dirname(os.path.abspath(__file__))
SC = os.path.join(os.path.dirname(HERE), 'results', 'scale')
GZ = {1: 10.4, 2: 16.8, 5: 48.4}
GZ_BG = 2.5


def lsq(xs, ys):
    n = len(xs); mx = sum(xs) / n; my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx else 0
    return my - b * mx, b


def main():
    inc = exc = None
    a = sys.argv[1:]
    if '--include' in a: inc = set(a[a.index('--include') + 1].split(','))
    if '--exclude' in a: exc = set(a[a.index('--exclude') + 1].split(','))
    rows = []
    for f in sorted(glob.glob(os.path.join(SC, 'isf_scale_n*', 'analysis.json'))):
        j = json.load(open(f)); name = os.path.basename(os.path.dirname(f))
        if 'tooltest' in name: continue
        if inc and name not in inc: continue
        if exc and name in exc: continue
        R = j['res_monitor_cpu1m']; I = j.get('idle') or {}; S = j.get('steady_host') or {}; i = j.get('isaac') or {}
        rob = j['robots']; n = len(rob)
        bg = I.get('host_mean')
        rows.append({'name': name, 'n': n, 'win_min': j['window']['minutes'], 'cpu_mean': R['mean'], 'cpu_p95': R['p95'], 'cpu_max': R['max'],
                     'bg': bg, 'adj': round(R['mean'] - (bg - GZ_BG), 1) if (bg is not None and R['mean'] is not None) else None,
                     'load1': R['load1_mean'], 'freq': R['freq_avg_mean_mhz'],
                     'ctr620': S.get('cg_isaac-sim-620'), 'jazzy': S.get('cg_ros2-jazzy'), 'nonctr': S.get('cg_nonctr'),
                     'rtf': i.get('rtf_overall'), 'rtf_min': i.get('rtf_min_10s'), 'late': i.get('late_frames_total'),
                     'kit': (j.get('proc_core_pct') or {}).get('isaac_kit'), 'proc': j.get('proc_core_pct'),
                     'missed_steady': sum(v['missed_steady'] for v in rob.values()), 'missed_total': sum(v['missed_total'] for v in rob.values()),
                     'died': sum(v['died'] for v in rob.values()),
                     'done': {k: v['route_done'] for k, v in rob.items()}, 'done10': {k: v['route_done_per_10min'] for k, v in rob.items()},
                     'gpu': j.get('gpu'), 'flags': len(j.get('contamination_flags_in_window') or []),
                     'min_dist': j.get('min_center_dist_m'), 'watch': (j.get('watch') or [''])[-1][:160]})
    for r in rows:
        print(f"{r['name']:<24} N={r['n']} win {r['win_min']}m cpu1m {r['cpu_mean']} (p95 {r['cpu_p95']}, max {r['cpu_max']}) bg {r['bg']} adj {r['adj']} "
              f"| 620 {r['ctr620']} nonctr {r['nonctr']} | rtf {r['rtf']}/{r['rtf_min']} late {r['late']} kit {r['kit']} "
              f"| missed {r['missed_steady']}/{r['missed_total']} died {r['died']} done10 {r['done10']} flags {r['flags']}")
    ok = [r for r in rows if r['cpu_mean'] is not None and r['flags'] == 0]
    out = {'rows': rows}
    if len({r['n'] for r in ok}) >= 2:
        for key in ('cpu_mean', 'adj', 'ctr620'):
            xs = [r['n'] for r in ok if r[key] is not None]; ys = [r[key] for r in ok if r[key] is not None]
            c, b = lsq(xs, ys)
            nmax = (60 - c) / b if b > 0 else None
            out['fit_' + key] = {'fixed': round(c, 2), 'per_robot': round(b, 2), 'n_at_60': round(nmax, 2) if nmax else None,
                                 'pred': {k: round(c + b * k, 1) for k in range(1, 9)}}
            print(f"fit {key:<9}: {c:.2f} + {b:.2f}·N  → 60 % 에서 N = {nmax:.2f}" if nmax else f"fit {key}: {c:.2f} + {b:.2f} N")
        # 프로세스 범주별 대수 적합 (1 코어 = 100)
        cats = sorted({k for r in ok for k in (r['proc'] or {})})
        out['fit_proc'] = {}
        for k in cats:
            xs = [r['n'] for r in ok]; ys = [(r['proc'] or {}).get(k, 0) for r in ok]
            c, b = lsq(xs, ys); out['fit_proc'][k] = {'fixed': round(c, 1), 'per_robot': round(b, 1)}
            print(f"   proc {k:<18}: {c:7.1f} + {b:6.1f}·N  core-%")
    c, b = lsq(list(GZ), list(GZ.values()))
    out['gz_fit'] = {'fixed': round(c, 2), 'per_robot': round(b, 2), 'n_at_60': round((60 - c) / b, 2)}
    print(f"gz fit      : {c:.2f} + {b:.2f}·N → 60 % 에서 N = {(60 - c) / b:.2f}   (gz 1/2/5대 {GZ})")
    json.dump(out, open(os.path.join(SC, 'fit.json'), 'w'), indent=1, ensure_ascii=False)


if __name__ == '__main__':
    main()
