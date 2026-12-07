#!/usr/bin/env python3
"""복수대 fleet_decision 타임라인: 로봇별 판정 이벤트에 그 순간의 모든 로봇 위치를 붙이고,
두 로봇이 가까워진(min_dist 안) 구간을 따로 센다.

  python3 multi_timeline.py <폴더> [--since HH:MM:SS] [--min-dist 1.2] [--events]
입력: <폴더>/r<N>.jsonl (sim_metrics_recorder), <폴더>/poses.log (pose_logger)
"""
import argparse, bisect, collections, datetime, glob, json, math, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

KEY = ('decision_state', 'log:agent_pause시작', 'log:agent_타임아웃', 'log:agent_replan시도', 'log:agent_상한보고',
       'log:agent_추적초기화', 'log:agent_이어받기', 'log:agent_조기재개', 'log:정적_타임아웃', 'log:정적_조기재개',
       'log:goal점유pause', 'log:goal점유타임아웃', 'log:격하', 'log:대상캐시', 'log:재평가', 'log:정지완료발행',
       'request_replan', 'request_reroute')

def sod(t):  # seconds of day
    h, m, s = t.split(':'); return int(h) * 3600 + int(m) * 60 + float(s)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder'); ap.add_argument('--since', default='00:00:00')
    ap.add_argument('--min-dist', type=float, default=1.2); ap.add_argument('--events', action='store_true', help='이벤트 전부 출력')
    a = ap.parse_args()
    # [11-05] 예전: HH:MM:SS 문자열 비교·하루 안의 초 — 자정을 넘긴 판에서 자정 뒤 표본이 빠지거나 순서가 뒤집혔다.
    #   --since (없으면 판 기준 C.run_t0) 에 맞춰 편 초를 쓴다. --since 기본값 00:00:00 은 '거르지 않음' (예전과 같다).
    #   [11-05 fix] 기준은 --since 가 아니라 판 기준 (C.since_window) — --since 보다 1 h 넘게 이른 표본이 다음 날로 넘어가 끝에 붙던 문제.
    t_ref, t_since = C.since_window(a.folder, a.since)
    P = collections.defaultdict(list)
    for line in open(os.path.join(a.folder, 'poses.log')):
        p = line.split()
        if len(p) < 4: continue
        t = C.unwrap(sod(p[0]), t_ref)
        if t_since is None or t >= t_since: P[p[1]].append((t, float(p[2]), float(p[3])))
    T = {r: [q[0] for q in L] for r, L in P.items()}
    def at(r, ts, max_dt=1.5):
        L = P.get(r)
        if not L: return None
        i = min(max(bisect.bisect_left(T[r], ts), 0), len(L) - 1)
        if i > 0 and abs(L[i - 1][0] - ts) < abs(L[i][0] - ts): i -= 1
        if abs(L[i][0] - ts) > max_dt: return None      # gz 폴링이 막혀 표본이 비면 비교하지 않는다 (S15 오경보)
        return L[i][1], L[i][2]
    robots = sorted(P)
    # 1. 근접 구간
    print(f'== 근접 (중심거리 < {a.min_dist} m) ==')
    for i in range(len(robots)):
        for j in range(i + 1, len(robots)):
            ra, rb = robots[i], robots[j]; cur = None; segs = []
            for ts, x, y in P[ra]:
                o = at(rb, ts)
                if o is None: continue
                d = math.hypot(x - o[0], y - o[1])
                if d < a.min_dist:
                    if cur is None: cur = [ts, ts, d, (x, y)]
                    cur[1] = ts; cur[2] = min(cur[2], d)
                elif cur:
                    segs.append(cur); cur = None
            if cur: segs.append(cur)
            for s in segs:
                t0 = datetime.timedelta(seconds=int(s[0]) % 86400); t1 = datetime.timedelta(seconds=int(s[1]) % 86400)
                print(f'  {ra}-{rb} {t0}~{t1} ({int(s[1]-s[0])} s) 최소 {s[2]:.2f} m @({s[3][0]:.1f},{s[3][1]:.1f})')
    # 2. 이벤트
    print('== 판정 이벤트 (로봇별) ==')
    cnt = collections.defaultdict(collections.Counter)
    for f in sorted(glob.glob(os.path.join(a.folder, 'r*.jsonl'))):
        r = re.search(r'(r\d+)\.jsonl', f).group(1); rows = []
        for line in open(f):
            try: d = json.loads(line)
            except Exception: continue
            tp = d['topic']
            if tp not in KEY: continue
            t = datetime.datetime.fromtimestamp(d['t']); ts = t.strftime('%H:%M:%S')
            s = C.epoch_sod(d['t'], t_ref)
            if t_since is not None and s < t_since: continue
            v = d['value']; v = v if isinstance(v, (str, int, bool)) else v.get('msg', '')
            key = ('state:' + str(v)[:28]) if tp == 'decision_state' else tp
            cnt[r][key] += 1
            if a.events:
                pos = ' '.join(f'{q}({at(q, s, 60)[0]:.1f},{at(q, s, 60)[1]:.1f})' if at(q, s, 60) else q for q in robots)
                rows.append(f'  {ts} {r} {tp:18s} {pos} | {str(v)[:80]}')
        print(f'-- {r}: ' + ', '.join(f'{k} {n}' for k, n in cnt[r].most_common(12)))
        for row in rows: print(row)

if __name__ == '__main__':
    main()
