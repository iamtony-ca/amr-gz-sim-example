#!/usr/bin/env python3
"""[dev30b 11-18, 정리 11-18: isaac/measure/compare, 짝은 --pairs] 같은 판 2 회째 흩어짐 표 (설계 S5H_D3_G2_DESIGN.md 4.4절).
  python3 -I scatter.py --pairs pairs.json --cmp-dir <B 쪽 cmp 폴더> [--json out.json]   (컨테이너 isaac-sim 으로: 판 파일이 0600 일 수 있다)
값마다 |B-A|/A.
--pairs: JSON 목록. 항목 {"tag": 짝, "a": A 판 이름, "b": B 판 이름, "backend": "isaac"|"gz", "a_mem": A mem JSON|null, "a_hold": A hold JSON|null}
  (상대경로는 pairs 파일 폴더 기준). 옛 dev30b 고정 목록은 history 의 dev30b/scatter.py 에 있다.
입력 (모두 이미 만든 파일, 읽기만):
- per_min.py JSON (<cmp-dir>/<짝>_permin.json): 분당 [OK]·완주·거리, abort, cg620 (판 전체·같은 구간), RTF 10 s 최소
- mem_trend.py JSON: A = a_mem, B = <cmp-dir>/<짝>_mem.json (RSS 합 뒤 반 기울기)
- hold_stats.py JSON (carto): A = a_hold, B = <cmp-dir>/hold_<짝>.json. engaged/분, IMU 막힘, 오차 중앙·p95·최대, drift_core
- 근접 최소 중심거리: Isaac = scale/<판>/check_run.json poses.min_center_dist_m, gz = 판 pf_gate.s5.txt '최소 중심거리'
판 결과 뿌리 = SW/results (measure_paths: SIM_SW·SIM_WORK).
"""
import argparse, json, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import measure_paths as MP  # noqa: E402

SW = MP.results()


def load_pairs(p):
    base = os.path.dirname(os.path.abspath(p))
    def ab(x):
        return None if not x else (x if os.path.isabs(x) else os.path.join(base, x))
    return [(e['tag'], e['a'], e['b'], e['backend'], ab(e.get('a_mem')), ab(e.get('a_hold'))) for e in json.load(open(p))]


def jl(p):
    try:
        return json.load(open(p))
    except (OSError, ValueError, TypeError):
        return None


def run_dir(name, bk):
    root = 'runs' if bk == 'isaac' else 'gz_runs'
    d = f'{SW}/{root}/{name}'
    sub = [x for x in sorted(os.listdir(d)) if re.fullmatch(r'n\d+', x)] if os.path.isdir(d) else []
    return f'{d}/{sub[0]}' if sub else d


def min_dist(name, bk):
    if bk == 'isaac':
        j = jl(f'{SW}/scale/{name}/check_run.json')
        return (j or {}).get('poses', {}).get('min_center_dist_m')
    try:
        t = open(f'{run_dir(name, bk)}/pf_gate.s5.txt', errors='replace').read()
    except OSError:
        return None
    m = re.search(r'최소 중심거리[^\n]*?— ([\d.]+)', t)
    return float(m.group(1)) if m else None


def hold_vals(j, span_min):
    if not j:
        return {}
    c = next(iter(j['logs'].values()))['count']
    loc = next(iter(j['loc'].values()))
    dc = loc.get('still_segments', {}).get('drift_core_m') or []
    return {'hold_engaged': c['hold_engaged'], 'hold_released': c['hold_released'],
            'hold_engaged_per_min': round(c['hold_engaged'] / span_min, 3) if span_min else None,
            'hold_blocked_imu': c['hold_blocked_imu'],
            'err_median_cm': round(loc['err_m']['median'] * 100, 2), 'err_p95_cm': round(loc['err_m']['p95'] * 100, 2),
            'err_max_cm': round(loc['err_m']['max'] * 100, 2),
            'drift_core_max_mm': round(max(x['drift_m'] for x in dc) * 1000, 1) if dc else None}


KEYS = ['relay_ok_per_min', 'route_done_per_min', 'dist_m_per_min', 'abort', 'abort_mid', 'full_cg620', 'win_cg620',
        'rtf_min10s', 'rss_second_half_mb_h', 'rss_slope_mb_h', 'min_center_dist_m',
        'hold_engaged_per_min', 'hold_blocked_imu', 'err_median_cm', 'err_p95_cm', 'err_max_cm', 'drift_core_max_mm']


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--json')
    ap.add_argument('--pairs', required=True); ap.add_argument('--cmp-dir', required=True)
    o = ap.parse_args()
    C = o.cmp_dir.rstrip('/')
    out = {}
    for tag, an, bn, bk, amem, ahold in load_pairs(o.pairs):
        pm = jl(f'{C}/{tag}_permin.json')
        if not pm:
            print(f'== {tag}: per_min JSON 없음 (판 전)'); continue
        rows = {}
        for side, M, mem, hold, nm in (('A', pm['a'], amem, ahold, an), ('B', pm['b'], f'{C}/{tag}_mem.json', f'{C}/hold_{tag}.json', bn)):
            v = {k: M.get(k) for k in ('relay_ok_per_min', 'route_done_per_min', 'dist_m_per_min', 'abort', 'abort_mid', 'full_cg620', 'rtf_min10s')}
            v['win_cg620'] = M.get('win', {}).get('cg620')
            mj = jl(mem) if mem else None
            v['rss_second_half_mb_h'] = (mj or {}).get('rss_sum_slope_second_half')
            v['rss_slope_mb_h'] = (mj or {}).get('rss_sum_slope_mb_h')
            v['min_center_dist_m'] = min_dist(nm, bk)
            v.update(hold_vals(jl(hold) if hold else None, M.get('span_min')))
            v['span_min'] = M.get('span_min')
            rows[side] = v
        print(f"== {tag}: A {an} ({rows['A']['span_min']} 분) → B {bn} ({rows['B']['span_min']} 분)")
        print(f"   {'지표':24s} {'A':>9s} {'B':>9s} {'|B-A|/A':>8s}")
        res = {}
        for k in KEYS:
            a, b = rows['A'].get(k), rows['B'].get(k)
            if a is None and b is None:
                continue
            r = abs(b - a) / abs(a) if isinstance(a, (int, float)) and isinstance(b, (int, float)) and a else None
            res[k] = {'a': a, 'b': b, 'rel': None if r is None else round(r, 3)}
            print(f"   {k:24s} {str(a):>9s} {str(b):>9s} {'' if r is None else f'{r:.3f}':>8s}")
        out[tag] = {'a': an, 'b': bn, 'rows': res}
    if o.json:
        json.dump(out, open(o.json, 'w'), indent=1, ensure_ascii=False)


if __name__ == '__main__':
    sys.exit(main())
