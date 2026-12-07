#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-20 사용자 지시] "wait 가 N분인 로직들이 있으니 최대 wait 까지 기다려 어떻게 거동하는지 보자. 2분 만에 jam 이라고 하기는 섣부르다."
정체(stall) 구간을 대기 상한과 함께 본다: 로봇이 min_sec 이상 제자리면 한 구간으로 묶고, 그 구간 안에서 조정 계층이 무엇을 했는지
(대기 시작·타임아웃·replan·후퇴·보고) 와 **무엇으로 풀렸는지**, 그리고 풀리는 데 걸린 시간을 정리한다.

  python3 stall_report.py <실행 폴더> [--min-sec 60] [--move-m 0.3] [--events]

판정 기준(조정 로직의 대기 상한):
  30 s 감속 대기 상한 / 60 s 정지 상대 대기 / 100 s 마지막 goal 점유 → STOP 보고 / 150 s 양보(TYPE_9) / 300 s 무진전 → ABORT 보고 / 600 s 관제 goal timeout
"""
import argparse, collections, glob, math, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # noqa: E402  [11-05] 자정 넘김 공통 (unwrap)

_T0 = None   # [11-05] 판 기준 (하루 안의 초, C.run_t0). main 이 정한다 — 자정 뒤 시각은 +86400 으로 편다

# [09-20 사용자] 잼 판정은 **fleet_decision 최대 대기보다 크게**: 단일 최대 대기 150 s(TYPE_9) + 무진전 보고 300 s
# → 420 s 를 잼 기준으로 둔다(현장 nav_stuck_manager 300 s 는 사용자 확인 "실수, 더 크게 했어야 했다").
THRESH = [(30, '감속대기 상한'), (60, '정지상대 대기'), (100, 'last goal 점유 STOP'),
          (150, '양보 TYPE_9 상한'), (300, '무진전 ABORT'), (420, '★잼 판정'), (600, '관제 goal timeout')]

PATTERNS = [
    (r'\[V2 decide\] agent (\d+) → (\w+)/(\w+) mode=(\w+) timeout=(\d+)s \| ([^|]+)', 'decide'),
    (r'Sequence Locked\. (\w+) for ([\d.]+)s', 'lock'),
    (r'Agent Timeout reached! \(([\d.]+)s\)', 'timeout'),
    (r'agent replan 시도 (\d+)/', 'replan'),
    (r'Obstacle detected timeout', 'static_timeout'),
    (r'last Goal is occupied', 'goal_occ'),
    (r'STOP \(Goal Occupied\)|STOP \(last goal occupied', 'stop_report'),
    (r'ABORT \(no progress', 'abort_report'),
    (r'Early Resume|Early Exit', 'early_resume'),
    (r'\[V2 junction\] 교차로', 'junction_clear'),
    (r'\[V2 cycle\] 대기 순환 검출', 'cycle'),
    (r'\[V2 push\] 우선', 'push'),
    (r'후퇴 완료', 'retreat_ok'),
    (r'후퇴 실패', 'retreat_fail'),
    (r'failed to plan.*"([^"]+)"', 'plan_fail'),
    (r'\[YIELD\]', 'bt_yield'),
]


def sod(s):
    h, m, x = s.split(':'); return C.unwrap(int(h) * 3600 + int(m) * 60 + float(x), _T0)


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


def stalls(pts, min_sec, move_m):
    """제자리(앵커에서 move_m 안) 구간 [(시작, 끝, x, y)]."""
    out = []
    i = 0
    while i < len(pts):
        t0, x0, y0 = pts[i]
        j = i
        while j + 1 < len(pts) and math.hypot(pts[j + 1][1] - x0, pts[j + 1][2] - y0) <= move_m:
            j += 1
        if pts[j][0] - t0 >= min_sec:
            out.append((t0, pts[j][0], x0, y0))
            i = j + 1
        else:
            i += 1
    return out


def events_for(d, robot, t0, t1):
    ev = []
    p = os.path.join(d, robot + '.log')
    if not os.path.exists(p):
        return ev
    for line in open(p, errors='replace'):
        m = re.search(r'(\d\d:\d\d:\d\d)\.\d+', line)
        if not m:
            continue
        t = sod(m.group(1))
        if t < t0 - 2 or t > t1 + 20:
            continue
        for pat, kind in PATTERNS:
            mm = re.search(pat, line)
            if mm:
                ev.append((t, kind, mm.group(0)[:90]))
                break
    return ev


def load_jsonl(d, robot):
    """r*.jsonl 에서 상태 타임라인을 읽는다: (초, topic, value)."""
    import datetime, json
    out = []
    p = os.path.join(d, robot + '.jsonl')
    if not os.path.exists(p):
        return out
    for line in open(p, errors='replace'):
        try:
            e = json.loads(line)
        except Exception:
            continue
        if e.get('topic') not in ('robot_status', 'decision_state', 'controller_pause_flag'):
            continue
        t = datetime.datetime.fromtimestamp(e['t'])
        out.append((C.unwrap(t.hour * 3600 + t.minute * 60 + t.second + t.microsecond * 1e-6, _T0),
                    e['topic'], e['value'] if isinstance(e['value'], str) else str(e['value'])))
    return out


def relay_events(d, robot, t0, t1):
    out = []
    p = os.path.join(d, 'relay.log')
    if not os.path.exists(p):
        return out
    for line in open(p, errors='replace'):
        m = re.match(r'\[(\d\d:\d\d:\d\d)\] \[' + robot + r'\] (.*)', line)
        if not m:
            continue
        t = sod(m.group(1))
        if t0 - 5 <= t <= t1 + 10 and not m.group(2).startswith(('pos', 'path reply', '  pos')):
            out.append((t, m.group(2)[:70]))
    return out


def classify(d, robot, t0, t1, ev):
    """[사용자 09-20] 정체가 **fleet_decision 의 대기 로직** 안인지, 아니면 다른 상태(진짜 교착에 가까운지) 구분한다."""
    tl = [x for x in load_jsonl(d, robot) if t0 - 5 <= x[0] <= t1 + 5]
    states = collections.Counter(v for _, tp, v in tl if tp == 'robot_status')
    dec = [(t, v) for t, tp, v in tl if tp == 'decision_state']
    paused = [v for _, tp, v in tl if tp == 'controller_pause_flag' and v in ('True', 'true', '1')]
    rev = relay_events(d, robot, t0, t1)
    waiting = [v for _, v in dec if ('PAUSE' in v or 'SLOW' in v or 'MATCH' in v) and 'RUN' not in v]
    recov = sum(n for st, n in states.items() if st.startswith('RECOVERY'))
    start_to = sum(1 for _, v in rev if 'start_timeout' in v)
    cmds = sum(1 for _, v in rev if '명령' in v)
    kinds = collections.Counter(k for _, k, _ in ev)
    last_dec_t = dec[-1][0] if dec else None
    gap = (t1 - last_dec_t) if last_dec_t is not None else None
    if waiting and gap is not None and gap <= 120:
        return f'조정대기(정책, 살아 있음): {waiting[-1][:40]} (마지막 결정 -{gap:.0f}s)', rev
    if waiting:
        return (f'조정대기 상태로 굳음: {waiting[-1][:32]} — 결정 갱신 {gap:.0f}s 없음 (교착 의심)'
                if gap is not None else f'조정대기 상태로 굳음: {waiting[-1][:40]}'), rev
    if paused:
        return '정지 플래그 유지 (BT pause, 결정 갱신 없음)', rev
    if recov and start_to:
        return f'회복루프 끼임 (RECOVERY {recov}회, start_timeout {start_to}회)', rev
    if recov:
        return f'회복루프 (RECOVERY {recov}회)', rev
    if kinds.get('plan_fail'):
        return f"플래너 실패 반복 ({kinds['plan_fail']}회)", rev
    if states and all(st in ('READY', 'SUCCEEDED', 'CANCELED') for st in states) and cmds == 0:
        return '명령 대기 (관제가 새 명령을 안 줌)', rev
    if not tl:
        return '기록 없음 (노드 무응답?)', rev
    return f'원인 불명 — 교착 의심 (상태 {dict(states)})', rev


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder'); ap.add_argument('--min-sec', type=float, default=60.0)
    ap.add_argument('--move-m', type=float, default=0.3); ap.add_argument('--events', action='store_true')
    a = ap.parse_args()
    global _T0
    _T0 = C.run_t0(a.folder)
    by = load_poses(a.folder)
    print(f'== 정체 구간 (제자리 {a.move_m} m 안에서 {a.min_sec:.0f} s 이상) — {os.path.basename(a.folder.rstrip("/"))}')
    tot = collections.Counter(); dur_all = []
    for r in sorted(by):
        st = stalls(by[r], a.min_sec, a.move_m)
        if not st:
            continue
        print(f'\n-- {r}: {len(st)}구간')
        for (t0, t1, x, y) in st:
            dur = t1 - t0
            dur_all.append(dur)
            ev = events_for(a.folder, r, t0, t1)
            kinds = collections.Counter(k for _, k, _ in ev)
            # 무엇으로 풀렸나 = 구간 끝 10 s 안의 마지막 사건
            end_ev = [e for e in ev if e[0] >= t1 - 10]
            how = end_ev[-1][1] if end_ev else ('상한초과' if dur > 600 else '자연해소')
            over = [name for sec, name in THRESH if dur >= sec]
            hms = lambda s: f'{int(s%86400//3600):02d}:{int(s%3600//60):02d}:{int(s%60):02d}'   # [11-05] 편 초도 시계 시각으로
            print(f'   {hms(t0)}~{hms(t1)} {dur:5.0f}s @({x:6.2f},{y:6.2f})  넘긴 상한: {", ".join(over) or "-"}')
            why, rev = classify(a.folder, r, t0, t1, ev)
            print(f'      사건: {dict(kinds)}  → 해소: {how}')
            print(f'      상태: {why}')
            if a.events and rev:
                for t, v in rev[:6]:
                    print(f'        [관제] +{t-t0:5.0f}s {v}')
            tot[how] += 1
            if a.events:
                for t, k, txt in ev:
                    print(f'        +{t-t0:5.0f}s {k:14s} {txt}')
    if dur_all:
        dur_all.sort()
        print(f'\n합계 {len(dur_all)}구간, 중앙값 {dur_all[len(dur_all)//2]:.0f}s, 최대 {dur_all[-1]:.0f}s, '
              f'300 s 초과 {sum(1 for d in dur_all if d > 300)}건')
        print('해소 방식:', dict(tot))
    else:
        print('정체 구간 없음')


if __name__ == '__main__':
    main()
