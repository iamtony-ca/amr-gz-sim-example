#!/usr/bin/env python3
"""[09-27] 후진 시도별 분석 — fleet_decision 의 '곡선 후진한다' 부터 완료/실패까지를 한 건으로 묶어 원인을 가른다.

    python3 retreat_attempts.py <판 폴더> [...] [--csv out.csv]

건마다: 결과, 걸린 시간, BT 가지 시작 여부, A* 폴백, controller stuck, controller pause(/nav_pause_flag, 관제 정지) 중이었는지, 실제 이동(뒤쪽 +), 목표 거리,
가장 가까운 이웃 거리(시작 시·최소), 그 이웃이 내 뒤쪽 부채꼴(±60°)에 있었는지, cmd_vel(기록이 있으면) 후진 명령 비율.
"""
import argparse
import bisect
import collections
import glob
import math
import os
import re

TS = re.compile(r'(\d\d):(\d\d):(\d\d)\.(\d+)')


_T0 = None     # [09-28] 판 시작 시각(초). 자정을 넘긴 시각은 +86400


def _wrap(v):
    return v + 86400 if (_T0 is not None and v < _T0 - 3600) else v


def t_of(line):
    m = TS.search(line)
    return _wrap(int(m[1]) * 3600 + int(m[2]) * 60 + int(m[3]) + float('0.' + m[4])) if m else None


def load_poses(run):
    P = collections.defaultdict(list)          # r -> [(t, x, y, yaw_rad)]
    for l in open(os.path.join(run, 'poses.log')):
        p = l.split()
        if len(p) >= 5:
            P[p[1]].append((t_of(p[0] + ' '), float(p[2]), float(p[3]), math.radians(float(p[4]))))
    return P


def at(series, t):
    i = bisect.bisect_left([s[0] for s in series], t)
    i = min(max(i, 0), len(series) - 1)
    return series[i]


def load_status(run, r):
    import json, time
    S = []
    fn = os.path.join(run, r + '.jsonl')
    if not os.path.exists(fn):
        return S
    for l in open(fn):
        d = json.loads(l)
        if d.get('topic') == 'robot_status':
            lt = time.localtime(d['t'])
            S.append((_wrap(lt.tm_hour * 3600 + lt.tm_min * 60 + lt.tm_sec + d['t'] % 1), d['value']))
    return S


def analyse(run):
    global _T0
    _T0 = None
    with open(os.path.join(run, 'poses.log')) as _f:
        _T0 = t_of(_f.readline().split()[0] + ' ')
    P = load_poses(run)
    robots = sorted(P)
    out = []
    for r in robots:
        L = [(t_of(l), l) for l in open(os.path.join(run, r + '.log'), errors='ignore')]
        L = [x for x in L if x[0] is not None]
        cv = []
        if os.path.exists(os.path.join(run, r + '.cmdvel')):
            for l in open(os.path.join(run, r + '.cmdvel')):
                p = l.split()
                if len(p) >= 3:
                    cv.append((t_of(p[0] + ' '), float(p[1])))
        ST = load_status(run, r)
        starts = [(t, l) for t, l in L if 'fleet_decision' in l and '곡선 후진한다' in l]
        ends = [(t, l) for t, l in L if 'fleet_decision' in l and ('후퇴 완료' in l or '후퇴 실패' in l or '곡선 후진한다' in l)]
        for t0, l0 in starts:
            nxt = [e for e in ends if e[0] > t0 + 0.01]
            t1, l1 = nxt[0] if nxt else (t0 + 45, '')
            if '후퇴 완료' in l1:
                res = '완료'
            elif '후퇴 실패' in l1:
                m = re.search(r'후퇴 실패: (.*?)(\x1b|$)', l1)
                why = m.group(1) if m else '?'
                res = ('못움직임' if '못 움직였다' in why else '시한초과' if '시한' in why else
                       '재잠금' if '재잠금' in why else '새명령' if '새 명령' in why else '실패:' + why[:12])
            else:
                res = '후보교체'                          # 다음 후보로 바뀜
            m = re.search(r'후퇴 목표 \(([-\d.]+),([-\d.]+)\)', l0)
            gx, gy = float(m.group(1)), float(m.group(2))
            W = [l for t, l in L if t0 <= t <= t1]
            me0 = at(P[r], t0)
            me1 = at(P[r], t1)
            th = me0[3]
            back = -((me1[1] - me0[1]) * math.cos(th) + (me1[2] - me0[2]) * math.sin(th))
            d_goal0 = math.hypot(gx - me0[1], gy - me0[2])
            # 이웃
            nn0, nn_min, rear = 9.0, 9.0, False
            for o in robots:
                if o == r:
                    continue
                q = at(P[o], t0)
                d = math.hypot(q[1] - me0[1], q[2] - me0[2])
                ang = math.atan2(q[2] - me0[2], q[1] - me0[1]) - (th + math.pi)
                ang = math.atan2(math.sin(ang), math.cos(ang))
                if d < nn0:
                    nn0 = d
                    rear = abs(ang) <= math.radians(60)
                for tt in [s[0] for s in P[o] if t0 <= s[0] <= t1][::4]:
                    q2 = at(P[o], tt)
                    m2 = at(P[r], tt)
                    nn_min = min(nn_min, math.hypot(q2[1] - m2[1], q2[2] - m2[2]))
            win = [v for t, v in cv if t0 <= t <= t1]
            out.append(dict(run=os.path.basename(run), r=r, t0=t0, dur=t1 - t0, res=res,
                            bt=any('YIELD-TOP] 곡선 후진 주행 시작' in l for l in W),
                            astar=any('YIELD-TOP] A(' in l for l in W),
                            stuck=any('It is stuck' in l for l in W),
                            paused=any('Paused: Controller is holding position' in l for l in W),
                            optfail=any('Optimizer fail to compute path' in l for l in W),
                            status=([v for tt, v in ST if tt <= t0] or ['?'])[-1],
                            back=back, dgoal=d_goal0, nn0=nn0, nn_min=nn_min, rear=rear,
                            cv_n=len(win), cv_rev=sum(v < -0.02 for v in win), cv_zero=sum(abs(v) <= 0.02 for v in win)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+')
    a = ap.parse_args()
    rows = []
    for run in a.runs:
        rows += analyse(run)
    by = collections.defaultdict(list)
    for x in rows:
        by[x['res']].append(x)
    print(f"시도 {len(rows)}건")
    print(f"{'결과':8s} {'건':>4s} {'시간중앙':>7s} {'BT시작':>6s} {'A*':>4s} {'stuck':>5s} {'ctrl정지':>6s} {'뒤로이동중앙':>9s} {'목표거리':>7s} {'최근접(시작)':>10s} {'이웃이뒤쪽':>8s}")
    for k, v in sorted(by.items(), key=lambda kv: -len(kv[1])):
        med = lambda xs: sorted(xs)[len(xs) // 2] if xs else 0
        print(f"{k:8s} {len(v):4d} {med([x['dur'] for x in v]):6.1f}s {sum(x['bt'] for x in v):6d} {sum(x['astar'] for x in v):4d} "
              f"{sum(x['stuck'] for x in v):5d} {sum(x['paused'] for x in v):6d} {med([x['back'] for x in v]):+8.2f}m {med([x['dgoal'] for x in v]):6.2f}m "
              f"{med([x['nn0'] for x in v]):9.2f}m {sum(x['rear'] for x in v):5d}/{len(v)}")
    print("\n결과별 요청 시점 로봇 상태 / 시도 중 'Optimizer fail':")
    for k, v in sorted(by.items(), key=lambda kv: -len(kv[1])):
        c = collections.Counter(x['status'] for x in v)
        print(f"  {k:8s} {dict(c.most_common(4))}  optfail {sum(x['optfail'] for x in v)}/{len(v)}")
    print("\nBT 가지가 시작되지 않은 시도의 요청 시점 상태:", dict(collections.Counter(x['status'] for x in rows if not x['bt']).most_common()))
    cvr = [x for x in rows if x['cv_n'] > 0]
    if cvr:
        print("\ncmd_vel 기록이 있는 시도(첫 판):")
        for k in sorted(set(x['res'] for x in cvr)):
            v = [x for x in cvr if x['res'] == k]
            n = sum(x['cv_n'] for x in v)
            print(f"  {k:8s} {len(v):3d}건: 후진 명령 {sum(x['cv_rev'] for x in v) / max(1, n):.0%}, 정지(0) 명령 {sum(x['cv_zero'] for x in v) / max(1, n):.0%}")


if __name__ == '__main__':
    main()
