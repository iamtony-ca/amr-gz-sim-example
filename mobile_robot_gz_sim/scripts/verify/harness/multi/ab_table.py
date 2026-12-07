#!/usr/bin/env python3
"""여러 실행 폴더를 한 표로: 한 줄 = 한 실행. ab_compare.py 의 지표 + 플래너 실패 종류 + goal 점유 STOP + [V2 cycle] 이벤트.
  python3 ab_table.py <폴더>... [--minutes 15] [--md]
"""
import argparse, collections, glob, json, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C


def _agg(fail):
    c = collections.Counter()
    for k, n in fail.items():
        c[k.split(':')[1]] += n
    return c


def planner_fail(d):
    c = collections.Counter()
    for f in glob.glob(os.path.join(d, 'r*.log')):
        for line in open(f, errors='replace'):
            if 'failed to plan' in line:
                m = re.search(r'"([^"]*)"', line)
                k = m.group(1) if m else '?'
                c['start' if 'Start occupied' in k else 'nopath' if 'no valid' in k else 'iter' if 'iterations' in k else 'other'] += 1
            elif 'Triggering recovery' in line:
                c['recovery'] += 1
    return c


def state_events(d, since):
    c = collections.Counter()
    for f in glob.glob(os.path.join(d, 'r*.jsonl')):
        for line in open(f, errors='replace'):
            try: e = json.loads(line)
            except Exception: continue
            if e.get('topic') != 'decision_state': continue
            v = e['value'] if isinstance(e['value'], str) else str(e['value'])
            if 'Goal Occupied' in v or 'last goal occupied' in v: c['goalSTOP'] += 1
            elif v.startswith('ABORT'): c['abort'] += 1
            if '[V2 cycle] detected' in v: c['cyc_det'] += 1
            if '[V2 cycle] BACKOFF' in v and 'failed' not in v: c['cyc_back'] += 1
            if 'BACKOFF' in v and 'cycle' not in v and 'failed' not in v: c['backoff'] += 1
    return c



def node_deaths(d, since):
    """[09-20 23:20] 정책 노드가 **실행 도중 죽은** 로봇 수와 최초 사망 시각(릴레이 기준 분).
    rclpy 는 한 호출 위치에서 심각도를 바꾸면 예외를 던지고, 타이머 콜백이면 executor 가 그대로 끝난다.
    이걸 못 보고 판정하면 "정책이 없는 로봇"이 섞인 판을 정책 비교로 읽게 된다."""
    import datetime
    t0 = C.sod(since)
    dead = []
    files = sorted(glob.glob(os.path.join(d, 'r[0-9].log'))) + sorted(glob.glob(os.path.join(d, 'r[0-9][0-9].log')))
    for f in files:            # rec_r*.log(기록기) 는 제외 — 로봇 스택 로그만
        lines = open(f, errors='replace').read().splitlines()
        for i, line in enumerate(lines):
            if 'Traceback (most recent call last)' not in line:
                continue
            node = re.match(r'\[([a-z_]+)-\d+\]', line)
            t = None
            for j in range(i, max(0, i - 400), -1):
                m = re.search(r'\d{4}-\d\d-\d\d (\d\d:\d\d:\d\d)', lines[j])
                if m:
                    t = C.unwrap(C.sod(m.group(1)), C._ref(t0)); break   # [11-05] 자정 넘김
            dead.append((os.path.basename(f)[:-4], node.group(1) if node else '?', t))
            break
    if not dead:
        return '0'
    mins = [f'+{(t - t0) / 60:.0f}m' for _, _, t in dead if t is not None]
    return f"{len(dead)}대 {','.join(sorted(set(n for _, n, _ in dead)))} {min(mins, key=lambda x: float(x[1:-1])) if mins else ''}"

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('dirs', nargs='+'); ap.add_argument('--minutes', type=float, default=0)
    ap.add_argument('--md', action='store_true')
    a = ap.parse_args()
    hdr = ['실행', '완주', '로봇별', '실패', '중앙값s', '잼경보', '정지s', '감속s', '403', 'recovery', 'start점유', 'no-path', 'goalSTOP', 'cycle검출/후진', '최소접근', '근접(교행)', '근접(대치)', '노드사망']
    rows = []
    for d in a.dirs:
        since = C.relay_start(d); t0 = C.sod(since); t1 = t0 + a.minutes * 60 if a.minutes else 1e9
        ok, fail, dur = C.relay_results(d, t0, t1)
        ps, _ = C.pause_stats(d, since); mr = C.multi_report(d, since); mind, contact, standoff = C.poses(d, t0, t1)
        pf = planner_fail(d); se = state_events(d, since)
        info = open(os.path.join(d, 'RUN_INFO')).read().strip() if os.path.exists(os.path.join(d, 'RUN_INFO')) else ''
        rows.append([os.path.basename(d.rstrip('/')), str(sum(ok.values())), '/'.join(str(ok[r]) for r in sorted(ok)),
                     ', '.join(f'{k} {n}' for k, n in sorted(_agg(fail).items())) or '0',
                     f'{sorted(dur)[len(dur)//2]:.0f}' if dur else '-', C.watch_alarms(d),
                     str(sum(v[3] for v in ps.values())), str(sum(v[4] for v in ps.values())),
                     str(sum(mr.get('경로검증 403(Detour)', []))), str(pf['recovery']), str(pf['start']), str(pf['nopath']),
                     str(se['goalSTOP']), f"{se['cyc_det']}/{se['cyc_back']}", f'{mind:.2f}' if mind is not None else '-', str(contact), str(standoff), node_deaths(d, since)])
    if a.md:
        print('| ' + ' | '.join(hdr) + ' |'); print('|' + ' --- |' * len(hdr))
        for r in rows: print('| ' + ' | '.join(r) + ' |')
    else:
        w = [max(len(h), *(len(r[i]) for r in rows)) for i, h in enumerate(hdr)]
        print('  '.join(h.ljust(w[i]) for i, h in enumerate(hdr)))
        for r in rows: print('  '.join(c.ljust(w[i]) for i, c in enumerate(r)))


if __name__ == '__main__':
    main()
