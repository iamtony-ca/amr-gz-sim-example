#!/usr/bin/env python3
"""planner 실패 로그 -> episode 표 (smac_near_goal_1011).

입력 : fail_all.tsv (parse_fail.py 결과), sim_runs 원자료
출력 : episodes.tsv (episode 1건당 1줄)

episode = 같은 run/robot/planner/start/goal 실패가 10 s 이내로 이어진 묶음.
붙이는 정보
  - start 종류 : robot(현재 자세에서 출발, poses.log 0.15 m 이내) / seg>0(앞 구간 끝)
  - start yaw  : robot 이면 poses.log yaw, seg>0 이면 앞 goal 의 yaw
  - goal yaw   : 직전 navigation_manager 'goal poses:' 목록에서 좌표 일치(0.02 m)
  - goal 목록 길이, goal index
  - 상대 기하 : goal 을 start 좌표계로 본 (fwd, left), bearing, heading 변화 dpsi
  - 다른 로봇 : start/goal 에서 가장 가까운 다른 로봇 거리 (poses.log)
  - 요청 BT 노드 : 첫 실패 뒤 25 줄 안 bt_navigator 첫 메시지
  - 다음 /plan 발행 (rN.jsonl 'plan') 까지 시간 = 재시도 성공 추정
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import bisect
import calendar
import csv
import json
import math
import os
import re
import sys
from collections import defaultdict
from datetime import datetime

ROOT = _SP.SIM_RUNS + ''
HERE = os.path.dirname(os.path.abspath(__file__))
MAXD = 3.5
GAP = 10.0
ANSI = re.compile(r'\x1b\[[0-9;]*m')


def ts2epoch(ts):
    d = datetime.strptime(ts, '%Y-%m-%d %H:%M:%S.%f')
    return calendar.timegm(d.timetuple()) + d.microsecond / 1e6


def yaw_q(z, w):
    return math.degrees(2 * math.atan2(z, w))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


_poses = {}


def load_poses(rundir):
    if rundir in _poses:
        return _poses[rundir]
    res = defaultdict(lambda: ([], []))
    p = os.path.join(ROOT, rundir, 'poses.log')
    if os.path.exists(p):
        day = 0
        last = None
        with open(p, errors='replace') as f:
            for l in f:
                s = l.split()
                if len(s) < 5:
                    continue
                try:
                    hh, mm, ss = s[0].split(':')
                    t = int(hh) * 3600 + int(mm) * 60 + float(ss)
                    x, y, yw = float(s[2]), float(s[3]), float(s[4])
                except ValueError:
                    continue
                if last is not None and t + day < last - 43200:
                    day += 86400
                t += day
                last = t
                ts, vs = res[s[1]]
                ts.append(t)
                vs.append((x, y, yw))
    _poses[rundir] = dict(res)
    return _poses[rundir]


def pose_at(poses, robot, sod):
    if robot not in poses:
        return None
    ts, vs = poses[robot]
    if not ts:
        return None
    if sod < ts[0] - 3600:
        sod += 86400
    i = bisect.bisect_left(ts, sod)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(ts):
            if best is None or abs(ts[j] - sod) < abs(ts[best] - sod):
                best = j
    if best is None or abs(ts[best] - sod) > 2.0:
        return None
    return vs[best]


GP = re.compile(r'Point\(x=([-\d.e]+), y=([-\d.e]+), z=[-\d.e]+\), orientation=geometry_msgs\.msg\.Quaternion\(x=[-\d.e]+, y=[-\d.e]+, z=([-\d.e]+), w=([-\d.e]+)\)')


def load_goal_lists(path):
    """[(line, [(x,y,yaw_deg),...]), ...] — navigation_manager 'goal poses:'"""
    out = []
    with open(path, 'rb') as f:
        for ln, raw in enumerate(f, 1):
            if b'goal poses: [' not in raw:
                continue
            l = raw.decode('utf-8', 'replace')
            gl = [(float(a), float(b), yaw_q(float(c), float(d))) for a, b, c, d in GP.findall(l)]
            if gl:
                out.append((ln, gl))
    return out


def plan_times(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path, errors='replace') as f:
        for l in f:
            if '"topic": "plan"' not in l:
                continue
            try:
                j = json.loads(l)
                out.append((j['t'], j['value'].get('end'), j['value'].get('len')))
            except Exception:
                pass
    return out


def contexts_after(path, lns, n=25):
    """각 첫 실패 줄 뒤 n 줄에서 bt_navigator 첫 메시지 (파일 1회 읽기)."""
    want = {}
    for ln in lns:
        for i in range(ln + 1, ln + n + 1):
            want.setdefault(i, []).append(ln)
    res = {ln: '' for ln in lns}
    if not want:
        return res
    last = max(want)
    with open(path, 'rb') as f:
        for i, raw in enumerate(f, 1):
            if i > last:
                break
            if i not in want or not raw.startswith(b'[bt_navigator'):
                continue
            l = ANSI.sub('', raw.decode('utf-8', 'replace'))
            m = re.search(r'\]: (.*)$', l)
            msg = (m.group(1) if m else l).strip()[:160]
            for ln in want[i]:
                if not res[ln]:
                    res[ln] = msg
    return res


def main():
    rows = []
    with open(os.path.join(HERE, 'fail_all.tsv')) as f:
        rd = csv.DictReader(f, delimiter='\t')
        for r in rd:
            if r['planner'] == '(empty)':
                continue
            if float(r['dist']) > MAXD:
                continue
            r['t'] = ts2epoch(r['ts'])
            rows.append(r)
    rows.sort(key=lambda r: (r['file'], r['t']))

    # episode 묶기
    eps = []
    open_ep = {}
    for r in rows:
        key = (r['file'], r['planner'], r['sx'], r['sy'], r['gx'], r['gy'], r['why'])
        e = open_ep.get(key)
        if e is not None and r['t'] - e['t_last'] <= GAP:
            e['n'] += 1
            e['t_last'] = r['t']
            continue
        e = dict(r)
        e['n'] = 1
        e['t_first'] = r['t']
        e['t_last'] = r['t']
        open_ep[key] = e
        eps.append(e)
    print('rows', len(rows), 'episodes', len(eps), file=sys.stderr)

    goal_cache = {}
    plan_cache = {}
    by_file = defaultdict(list)
    for e in eps:
        by_file[e['file']].append(int(e['line']))
    ctx = {}
    for fi, lns in by_file.items():
        for ln, msg in contexts_after(os.path.join(ROOT, fi), lns).items():
            ctx[(fi, ln)] = msg
    print('ctx done', file=sys.stderr)
    out_cols = ['run', 'robot', 'line', 'ts', 'planner', 'why', 'n', 'dur_s', 'sx', 'sy', 'gx', 'gy',
                'dist', 'start_kind', 'yaw_s', 'yaw_g', 'goal_idx', 'goal_cnt', 'fwd', 'left',
                'bearing', 'dpsi', 'robot_x', 'robot_y', 'near_robot_start', 'near_robot_goal',
                'next_plan_s', 'next_plan_end', 'requester', 'map', 'mask']
    with open(os.path.join(HERE, 'episodes.tsv'), 'w') as o:
        o.write('\t'.join(out_cols) + '\n')
        for k, e in enumerate(eps):
            f = e['file']
            rundir = os.path.dirname(f)
            robot = os.path.basename(f).split('.')[0]
            full = os.path.join(ROOT, f)
            poses = load_poses(rundir)
            sod = (e['t_first'] % 86400)
            me = pose_at(poses, robot, sod)
            sx, sy, gx, gy = map(float, (e['sx'], e['sy'], e['gx'], e['gy']))
            if full not in goal_cache:
                goal_cache[full] = load_goal_lists(full)
            gls = goal_cache[full]
            gl = None
            for ln, g in gls:
                if ln <= int(e['line']):
                    gl = g
                else:
                    break
            yaw_s = yaw_g = ''
            gidx = ''
            gcnt = ''
            kind = 'unknown'
            if me is not None and math.hypot(me[0] - sx, me[1] - sy) < 0.15:
                kind = 'robot'
                yaw_s = me[2]
            if gl:
                gcnt = len(gl)
                for i, (x, y, yw) in enumerate(gl):
                    if abs(x - gx) < 0.02 and abs(y - gy) < 0.02:
                        gidx = i
                        yaw_g = yw
                        break
                if kind != 'robot':
                    for i, (x, y, yw) in enumerate(gl):
                        if abs(x - sx) < 0.02 and abs(y - sy) < 0.02:
                            kind = 'seg>0'
                            yaw_s = yw
                            break
            fwd = left = bearing = dpsi = ''
            if yaw_s != '':
                th = math.radians(yaw_s)
                dx, dy = gx - sx, gy - sy
                fwd = dx * math.cos(th) + dy * math.sin(th)
                left = -dx * math.sin(th) + dy * math.cos(th)
                bearing = wrap(math.degrees(math.atan2(left, fwd))) if math.hypot(dx, dy) > 1e-3 else 0.0
                if yaw_g != '':
                    dpsi = wrap(yaw_g - yaw_s)
            nrs = nrg = ''
            others = []
            for rb in poses:
                if rb == robot:
                    continue
                p = pose_at(poses, rb, sod)
                if p:
                    others.append(p)
            if others:
                nrs = min(math.hypot(p[0] - sx, p[1] - sy) for p in others)
                nrg = min(math.hypot(p[0] - gx, p[1] - gy) for p in others)
            jl = os.path.join(ROOT, rundir, robot + '.jsonl')
            if jl not in plan_cache:
                plan_cache[jl] = plan_times(jl)
            nps = npe = ''
            for t, end, ln_ in plan_cache[jl]:
                if t > e['t_last']:
                    if t - e['t_last'] <= 120:
                        nps = round(t - e['t_last'], 2)
                        npe = '%s' % (end,)
                    break
            req = ctx.get((f, int(e['line'])), '')
            mp = mk = ''
            ri = os.path.join(ROOT, rundir, 'RUN_INFO')
            if os.path.exists(ri):
                s = open(ri, errors='replace').read()
                m1 = re.search(r'map=(\S+)', s)
                m2 = re.search(r'mask=(\S+)', s)
                mp = m1.group(1) if m1 else ''
                mk = m2.group(1) if m2 else ''

            def fm(v, nd=2):
                return ('%.*f' % (nd, v)) if isinstance(v, float) else str(v)
            vals = [rundir, robot, e['line'], e['ts'], e['planner'], e['why'], e['n'],
                    '%.1f' % (e['t_last'] - e['t_first']), e['sx'], e['sy'], e['gx'], e['gy'], e['dist'],
                    kind, fm(yaw_s, 1), fm(yaw_g, 1), gidx, gcnt, fm(fwd), fm(left), fm(bearing, 1),
                    fm(dpsi, 1), fm(me[0]) if me else '', fm(me[1]) if me else '', fm(nrs), fm(nrg),
                    nps, npe, req.replace('\t', ' '), os.path.basename(mp), os.path.basename(mk)]
            o.write('\t'.join(str(v) for v in vals) + '\n')
            if k % 500 == 0:
                print(k, file=sys.stderr)


if __name__ == '__main__':
    main()
