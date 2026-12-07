#!/usr/bin/env python3
"""fleet_decision 정지 통계: 로봇별로 TYPE_9/10/11 등 pause 시작 → RUN 복귀까지의 시간과 상대를 센다.
  python3 pause_stats.py <폴더> [--since HH:MM:SS] [--list]
[정책 v2] 상태가 "TYPE_x: SLOW 30s" / "MATCH" 로 시작하는 감속 대기 시퀀스도 센다. 감속 중 정지로
격상되면 ("PAUSE (escalated") 그 시점부터를 정지 시간으로 나눠 집계한다: 시퀀스마다 (감속 s, 정지 s).
"""
import argparse, collections, datetime, glob, json, os, re, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('folder'); ap.add_argument('--since', default='00:00:00'); ap.add_argument('--list', action='store_true')
    a = ap.parse_args()
    # [11-05] 예전: HH:MM:SS 문자열 비교 — 자정을 넘긴 판에서 자정 뒤 기록이 전부 빠졌다. --since 를 기준으로 편 초로 비교한다.
    #   기본값 00:00:00 은 '거르지 않음' (예전과 같다).
    #   [11-05 fix] 기준은 --since 가 아니라 판 기준 (C.since_window) — --since 보다 1 h 넘게 이른 기록이 다음 날로 넘어가 다시 세어지던 문제.
    t_ref, t_since = C.since_window(a.folder, a.since)
    for f in sorted(glob.glob(os.path.join(a.folder, 'r*.jsonl'))):
        r = re.search(r'(r\d+)\.jsonl', f).group(1)
        cur = None; target = None; done = []
        for line in open(f):
            try: d = json.loads(line)
            except Exception: continue
            tp = d['topic']; t = d['t']
            if t_since is not None and C.epoch_sod(t, t_ref) < t_since: continue
            v = d['value']; v = v if isinstance(v, str) else (v.get('msg', '') if isinstance(v, dict) else str(v))
            if tp == 'log:대상캐시':
                m = re.search(r'Target ID: (\d+)', v); target = m.group(1) if m else target
            if tp == 'decision_state':
                m = re.match(r'(TYPE_\d+): (PAUSE|SLOW|MATCH) ([\d.]+)s', v)
                if m:
                    if cur is None:
                        # [typ, t0, target, limit, mode, t_pause_start(None=감속만)]
                        cur = [m.group(1), t, target, float(m.group(3)), m.group(2), t if m.group(2) == 'PAUSE' else None]
                    continue
                m = re.match(r'(TYPE_\d+): PAUSE \(escalated', v)
                if m:
                    if cur is not None and cur[5] is None: cur[5] = t   # 감속 → 정지 격상
                    elif cur is None: cur = [m.group(1), t, target, 0.0, 'PAUSE', t]
                    continue
                if v.startswith('TYPE_10: PAUSE (aging'):
                    continue
                if 'STOP' in v or 'ABORT' in v:
                    if cur: done.append(cur + [t, v[:30]]); cur = None
                    continue
                if v.startswith('[check_collision_agent] RUN') or v.startswith('[check_collision_obstacle] RUN'):
                    if cur: done.append(cur + [t, v.split('RUN')[-1].strip(' ()')[:24]]); cur = None
        by = collections.defaultdict(list); paused = collections.defaultdict(float); slowed = collections.defaultdict(float)
        for typ, t0, tg, lim, mode, tp0, t1, how in done:
            by[typ].append(t1 - t0)
            if tp0 is None: slowed[typ] += t1 - t0
            else: paused[typ] += t1 - tp0; slowed[typ] += tp0 - t0
        total = sum(t1 - t0 for _, t0, _, _, _, _, t1, _ in done)
        tot_p = sum(paused.values()); tot_s = sum(slowed.values())
        n_p = sum(1 for d in done if d[5] is not None)
        print(f'-- {r}: 시퀀스 {len(done)}회 (정지 포함 {n_p}회), 합계 {total:.0f} s = 정지 {tot_p:.0f} s + 감속 {tot_s:.0f} s' + (f', 진행 중 {cur[0]}/{cur[4]}' if cur else ''))
        for typ, L in sorted(by.items()):
            print(f'   {typ:8s} {len(L):3d}회  중앙값 {statistics.median(L):5.1f} s  최대 {max(L):5.1f} s  합계 {sum(L):5.0f} s (정지 {paused[typ]:.0f} / 감속 {slowed[typ]:.0f})')
        tg = collections.Counter(d[2] for d in done)
        print('   상대별: ' + ', '.join(f'id{k} {n}회' for k, n in tg.most_common()))
        if a.list:
            for typ, t0, tgt, lim, mode, tp0, t1, how in done:
                esc = '' if tp0 is None or tp0 == t0 else f' (감속 {tp0-t0:.0f}s→정지)'
                print(f'   {datetime.datetime.fromtimestamp(t0).strftime("%H:%M:%S")} {typ} {mode:5s} 상대 {tgt} 한도 {lim:.0f}s 실제 {t1-t0:5.1f}s{esc} → {how}')

if __name__ == '__main__':
    main()
