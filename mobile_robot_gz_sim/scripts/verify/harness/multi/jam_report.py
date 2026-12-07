#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-20 사용자 지시] 여러 대가 동시에 서 있을 때의 판정 절차를 그대로 자동화한다.

  "4대가 N분 안 움직인다. 3대는 데드락 비슷한데 1대는 fleet_decision 의 wait 가 길게 걸린 것이면,
   그 wait 를 끝까지 기다려 1대가 어떻게 하는지 보고, 그 다음 나머지 3대의 상태가 따라 바뀌는지 본다."

  python3 jam_report.py <실행 폴더> [--min-robots 2] [--min-sec 60] [--after 40]

출력: 동시 정지 구간마다
  · 로봇별 분류 — 조정대기(정책)이면 **어떤 타이머가 언제 만료되는지**, 아니면 회복루프·플래너실패·명령대기 등
  · 대기 만료 시점의 실제 거동 (타임아웃 → replan / 후퇴 / STOP 보고 / 조기재개)
  · 그 거동 뒤 --after 초 안에 **다른 로봇들의 상태가 바뀌었는지** (연쇄 해소 여부)
  · 구간 결론: 몇 대가 규정대로 대기 중이었고 몇 대가 진짜 교착이었는지
"""
import argparse, collections, json, math, os, re, datetime, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

_T0 = None   # [11-05] 판 기준 (하루 안의 초, C.run_t0). main 이 정한다 — 자정 뒤 시각은 +86400 으로 편다

WAIT_START = re.compile(r'Sequence Locked\. (\w+) for ([\d.]+)s|(TYPE_\d+): (PAUSE|SLOW|MATCH) ([\d.]+)s')
EXPIRY = [
    (re.compile(r'Agent Timeout reached! \(([\d.]+)s\)'), 'agent 대기 만료'),
    (re.compile(r'slow-wait timeout ([\d.]+)s'), '감속대기 만료'),
    (re.compile(r'Obstacle detected timeout for ([\d.]+)s'), '정적 대기 만료'),
    (re.compile(r'Goal Occupied detected timeout for ([\d.]+)s'), 'goal 점유 대기 만료'),
    (re.compile(r'\[V2 no-progress\] ([\d.]+)s'), '무진전 보고'),
]
ACTION = [
    (re.compile(r'agent replan 시도 (\d+)/'), 'replan 요청'),
    (re.compile(r'STOP \(Goal Occupied\)|STOP \(last goal occupied'), '관제에 STOP 보고'),
    (re.compile(r'ABORT \(no progress'), '관제에 ABORT 보고'),
    (re.compile(r'후퇴 완료'), '후퇴 완료'),
    (re.compile(r'후퇴 실패'), '후퇴 실패'),
    (re.compile(r'\[V2 unwedge\]'), '자기 구출'),
    (re.compile(r'\[V2 junction\] 교차로'), '교차로 비우기'),
    (re.compile(r'Early Resume|Early Exit'), '조기 재개'),
    (re.compile(r'RUN \('), 'RUN 복귀'),
]


def sod(s):
    h, m, x = s.split(':'); return C.unwrap(int(h) * 3600 + int(m) * 60 + float(x), _T0)


def hms(s):
    s = s % 86400     # [11-05] 편 초 (다음 날) 도 시계 시각으로
    return f'{int(s//3600):02d}:{int(s%3600//60):02d}:{int(s%60):02d}'


def load_poses(d):
    by = collections.defaultdict(list)
    for line in open(os.path.join(d, 'poses.log'), errors='replace'):
        f = line.split()
        if len(f) < 4:
            continue
        try:
            by[f[1]].append((sod(f[0]), float(f[2]), float(f[3])))
        except ValueError:
            pass
    return by


def stalls(pts, min_sec, move_m=0.3):
    out, i = [], 0
    while i < len(pts):
        t0, x0, y0 = pts[i]; j = i
        while j + 1 < len(pts) and math.hypot(pts[j + 1][1] - x0, pts[j + 1][2] - y0) <= move_m:
            j += 1
        if pts[j][0] - t0 >= min_sec:
            out.append((t0, pts[j][0]))
            i = j + 1
        else:
            i += 1
    return out


def log_events(d, robot):
    ev = []
    p = os.path.join(d, robot + '.log')
    if not os.path.exists(p):
        return ev
    for line in open(p, errors='replace'):
        m = re.search(r'(\d\d:\d\d:\d\d)\.\d+', line)
        if not m:
            continue
        t = sod(m.group(1)); txt = re.sub(r'\x1b\[[0-9;]*m', '', line)
        for rx, name in EXPIRY:
            mm = rx.search(txt)
            if mm:
                ev.append((t, 'expiry', f'{name} ({mm.group(1)}s)')); break
        else:
            for rx, name in ACTION:
                if rx.search(txt):
                    ev.append((t, 'action', name)); break
            else:
                mm = WAIT_START.search(txt)
                if mm:
                    if mm.group(1):
                        ev.append((t, 'wait', f'{mm.group(1)} {mm.group(2)}s'))
                    else:
                        ev.append((t, 'wait', f'{mm.group(3)} {mm.group(4)} {mm.group(5)}s'))
    return ev


def status_tl(d, robot):
    out = []
    p = os.path.join(d, robot + '.jsonl')
    if not os.path.exists(p):
        return out
    for line in open(p, errors='replace'):
        try:
            e = json.loads(line)
        except Exception:
            continue
        if e.get('topic') != 'robot_status':
            continue
        t = datetime.datetime.fromtimestamp(e['t'])
        out.append((C.unwrap(t.hour * 3600 + t.minute * 60 + t.second, _T0), e['value']))
    return out


def classify(ev, sts, t0, t1):
    """구간 안의 사건으로 로봇 상태를 분류하고, 정책 대기면 만료 시각을 돌려준다."""
    waits = [(t, v) for t, k, v in ev if k == 'wait' and t0 - 5 <= t <= t1]
    expiries = [(t, v) for t, k, v in ev if k == 'expiry' and t0 <= t <= t1 + 5]
    recov = sum(1 for t, v in sts if t0 <= t <= t1 and v.startswith('RECOVERY'))
    deadline = None
    if waits:
        wt, wv = waits[-1]
        m = re.search(r'([\d.]+)s', wv)
        if m:
            deadline = wt + float(m.group(1))
    if waits and (deadline is None or deadline <= t1 + 5 or expiries):
        return f'조정대기(정책) {waits[-1][1]}', deadline, expiries
    if waits:
        return f'조정대기(정책) {waits[-1][1]} — 만료 {hms(deadline)} (구간보다 뒤)', deadline, expiries
    if recov >= 10:
        return f'회복루프 (RECOVERY {recov}회) — 대기 로직 아님', None, expiries
    if recov:
        return f'회복/주행 시도 중 (RECOVERY {recov}회)', None, expiries
    return '대기 기록 없음 — 교착 의심', None, expiries


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder'); ap.add_argument('--min-robots', type=int, default=2)
    ap.add_argument('--min-sec', type=float, default=60.0); ap.add_argument('--after', type=float, default=40.0)
    ap.add_argument('--gap-sec', type=float, default=30.0, help='이 시간 이상 조건을 벗어나면 구간을 끊는다')
    a = ap.parse_args()
    global _T0
    _T0 = C.run_t0(a.folder)
    by = load_poses(a.folder)
    robots = sorted(by)
    ev = {r: log_events(a.folder, r) for r in robots}
    sts = {r: status_tl(a.folder, r) for r in robots}
    per = {r: stalls(by[r], a.min_sec) for r in robots}
    # 동시 정지 구간: 시간축을 5 s 격자로 훑어 정지 로봇 수가 min_robots 이상인 구간을 묶는다
    tmin = min(p[0][0] for p in by.values()); tmax = max(p[-1][0] for p in by.values())
    grid, t = [], tmin
    while t <= tmax:
        n = [r for r in robots if any(s <= t <= e for s, e in per[r])]
        grid.append((t, n)); t += 5
    # [09-20] 예전에는 5 s 격자 하나만 조건을 만족해도 구간이 계속 이어져 40분 전체가 한 덩어리가 됐다.
    # 조건을 벗어난 상태가 gap_sec 이상 이어져야 구간을 끊는다(짧은 흔들림은 같은 구간).
    wins, cur, gap = [], None, 0.0
    for t, n in grid:
        if len(n) >= a.min_robots:
            gap = 0.0
            cur = (cur[0], t, sorted(set(cur[2]) | set(n))) if cur else (t, t, n)
        elif cur:
            gap += 5.0
            if gap >= a.gap_sec:
                wins.append(cur); cur = None; gap = 0.0
    if cur:
        wins.append(cur)
    print(f'== 동시 정지 구간 ({a.min_robots}대 이상, 각 {a.min_sec:.0f}s 이상) — {os.path.basename(a.folder.rstrip("/"))}')
    for (t0, t1, rs) in wins:
        if t1 - t0 < a.min_sec:
            continue
        print(f'\n■ {hms(t0)} ~ {hms(t1)}  ({t1-t0:.0f}s)  정지 {len(rs)}대: {", ".join(rs)}')
        policy, stuck = [], []
        for r in rs:
            kind, deadline, expiries = classify(ev[r], sts[r], t0, t1)
            (policy if kind.startswith('조정대기') else stuck).append(r)
            line = f'   {r}: {kind}'
            if deadline:
                line += f'  → 만료 {hms(deadline)}'
            print(line)
            for et, ev_name in expiries[:3]:
                acts = [(t, v) for t, k, v in ev[r] if k == 'action' and et <= t <= et + 15]
                print(f'       만료 {hms(et)} {ev_name} → ' + (', '.join(f'{v}(+{t-et:.0f}s)' for t, v in acts[:4]) or '후속 동작 없음'))
                # 만료 뒤 다른 로봇 상태 변화
                chg = []
                for o in rs:
                    if o == r:
                        continue
                    moved = [p for p in by[o] if et <= p[0] <= et + a.after]
                    if moved and math.hypot(moved[-1][1] - moved[0][1], moved[-1][2] - moved[0][2]) > 0.3:
                        chg.append(f'{o} 이동')
                    else:
                        oacts = [(t, v) for t, k, v in ev[o] if k == 'action' and et <= t <= et + a.after]
                        if oacts:
                            chg.append(f'{o} {oacts[0][1]}')
                print(f'         +{a.after:.0f}s 내 다른 로봇: ' + (', '.join(chg) or '변화 없음'))
        print(f'   판정: 정책 대기 {len(policy)}대 ({", ".join(policy) or "-"}) / 교착 의심 {len(stuck)}대 ({", ".join(stuck) or "-"})')
    if not wins:
        print('동시 정지 구간 없음')


if __name__ == '__main__':
    main()
