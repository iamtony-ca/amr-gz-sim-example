#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-06] 2대 goal 맞바꿈 판 (gen_swap_tests.py) 분석 — 판마다 한 줄 + 로봇별 세부.

    python3 analyze_swap.py <sim_runs 폴더> [판 이름 접두 (기본 op_swap_)]

판정 기준 (GOAL_SWAP_BY_STATE_1006.md):
  - 해소: 두 로봇 모두 시나리오 goal 노선의 route 결과 success 가 한 번이라도 있다 (서로의 자리에 도착)
    → 해소 시각 = 둘째 로봇의 첫 성공.
  - 기동 거리: 참값 자세 (poses.log) 에서 출발점 기준 최대 이탈, 그리고 비정상 기동 (fleet 후퇴·escape) 공지 거리.
  - fleet 사건: 순환 검출·순환 끊기 시도·gate 거부 사유·실제 후진, TYPE_12 STOP (관제 보고), P4 (나) 재확인.

[10-07 D26-A swap3] (원본은 analyze_swap_bk1007.py)
  - 성공은 노선 이름별로 센다. 시나리오 goal 노선 = 그 로봇의 마지막 mark 단계 뒤에 시작한 노선 (mark 가 없으면 모든 노선).
    예전에는 ② (c2) 에서 r2 의 준비용 GA2 성공을 첫 성공으로 셌다 (SWAP3_ANALYSIS_1007.md '지표 오류').
  - 해소까지 s = 맞바꿈 goal 송신 (relay.log '[rN] seq=K 노선 ... ->' 중 두 로봇의 첫 시나리오 노선 송신 가운데 늦은 쪽)
    → 둘째 로봇의 시나리오 노선 첫 성공. 예전에는 판 첫 seq=1 송신 (② 에서는 GA2) 부터 쟀다. 자정 넘김 처리.
  - 검출점 이탈: 로봇별 첫 순환·맞바꿈 검출 ([V2 cycle] detected / [V2 swap] detected·hold, jsonl decision_state) 자세에서
    그 로봇의 시나리오 첫 성공 전까지 최대 이탈 m, 괄호는 그중 자기 goal 반대쪽 최대 후퇴 m (goal 에서 멀어진 만큼).
    표 맨 오른쪽 열에 붙인다 (나머지 열은 예전 형식 그대로).
"""
import collections
import datetime
import glob
import json
import math
import os
import re
import sys

DAY = 86400.0


def hms(t):
    return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S')


def sod(s):
    """'HH:MM:SS' 또는 'HH:MM:SS.fff' → 자정부터 초."""
    h, m, x = s.split(':')
    return int(h) * 3600 + int(m) * 60 + float(x)


class Unwrap:
    """자정 넘김: 기준 (판 첫 시각) 보다 12 시간 넘게 이르면 다음 날로 본다."""

    def __init__(self, base):
        self.base = base

    def __call__(self, s):
        return s + DAY if (self.base is not None and s < self.base - DAY / 2) else s


def relay_parse(path):
    """route 시작·끝, seq 송신, mark, waypoint 좌표를 읽는다."""
    starts = collections.defaultdict(list)       # r -> [(t, step_id, names)]
    ends = collections.defaultdict(list)         # r -> [(t, names, result)]
    sends = collections.defaultdict(list)        # r -> [(t, seq, names)]
    marks = collections.defaultdict(list)        # r -> [t]
    wps = {}
    cur = {}                                     # (r, step_id) -> names (같은 id 가 되풀이되면 마지막 시작)
    first_t = None
    for line in open(path, errors='ignore'):
        m = re.match(r'\[(\d\d:\d\d:\d\d)\] ', line)
        if not m:
            continue
        t = sod(m.group(1))
        if first_t is None:
            first_t = t
        m2 = re.match(r'\[[\d:]+\] \[OPS\] (r\d+) step (\S+) route start (\{.*\})\s*$', line)
        if m2:
            try:
                names = tuple(json.loads(m2.group(3)).get('names', []))
            except ValueError:
                names = ()
            cur[(m2.group(1), m2.group(2))] = names
            starts[m2.group(1)].append((t, m2.group(2), names))
            continue
        m2 = re.match(r'\[[\d:]+\] \[OPS\] (r\d+) step (\S+) route end result=(\S+)', line)
        if m2:
            ends[m2.group(1)].append((t, cur.get((m2.group(1), m2.group(2)), ()), m2.group(3)))
            continue
        m2 = re.match(r'\[[\d:]+\] \[(r\d+)\] seq=(\d+) 노선 \d+개 -> (\S+)', line)
        if m2:
            sends[m2.group(1)].append((t, int(m2.group(2)), tuple(m2.group(3).split('>'))))
            continue
        m2 = re.match(r'\[[\d:]+\] \[OPS\] (r\d+) step \S+ mark start', line)
        if m2:
            marks[m2.group(1)].append(t)
            continue
        m2 = re.match(r'\[[\d:]+\] waypoint 추가 (\S+) = \(([-\d.]+), ([-\d.]+)', line)
        if m2:
            wps[m2.group(1)] = (float(m2.group(2)), float(m2.group(3)))
            continue
        m2 = re.search(r'pin_wp end result=ok (\S+)=\(([-\d.]+),([-\d.]+)', line)
        if m2:
            wps[m2.group(1)] = (float(m2.group(2)), float(m2.group(3)))
    uw = Unwrap(first_t)
    for dd in (starts, ends, sends):
        for r in dd:
            dd[r] = [(uw(x[0]),) + tuple(x[1:]) for x in dd[r]]
    for r in marks:
        marks[r] = [uw(x) for x in marks[r]]
    return starts, ends, sends, marks, wps, first_t


def scenario_names(r, starts, marks):
    """시나리오 goal 노선 이름들 (마지막 mark 뒤에 시작한 노선, mark 가 없으면 전부)."""
    tm = max(marks.get(r, []), default=None)
    return {n for t, _, n in starts.get(r, []) if tm is None or t >= tm}


def poses(path):
    p = collections.defaultdict(list)
    base = None
    for line in open(path, errors='ignore'):
        a = line.split()
        if len(a) >= 5:
            try:
                t = sod(a[0])
                x, y = float(a[2]), float(a[3])
            except ValueError:
                continue
            if base is None:
                base = t
            p[a[1]].append((Unwrap(base)(t), x, y))
    return p, base


def fleet_events(jsonl):
    ev = collections.Counter()
    gate = collections.Counter()
    dist = []
    first_det = None
    for line in open(jsonl, errors='ignore'):
        if '"decision_state"' not in line and '"log:' not in line:
            continue
        x = json.loads(line)
        v = x['value']
        m = v if isinstance(v, str) else v.get('msg', '')
        if 'detected' in m and '[V2 cycle]' in m:
            ev['순환검출'] += 1
        if x.get('topic') == 'decision_state' and first_det is None and (
                m.startswith('[V2 cycle] detected') or m.startswith('[V2 swap] detected') or m.startswith('[V2 swap] hold vs')):
            first_det = float(x['t'])
        if re.search(r'\[V2 cycle\] BACKOFF [\d.]+ m', m):
            ev['순환끊기시도'] += 1
        if 'BACKOFF failed' in m:
            r = re.search(r'BACKOFF failed \((.*)\)', m)
            gate[(r.group(1) if r else '?')[:40]] += 1
        if m.startswith('STOP (last goal occupied'):
            ev['TYPE12_STOP'] += 1
        if 'retreat gate 보류' in m:
            ev['P4_재확인보류'] += 1
        for k in ('RETREAT', 'BACKOFF'):
            r = re.search(k + r' ([\d.]+) m', m)
            if r and 'failed' not in m:
                dist.append(float(r.group(1)))
    return ev, gate, dist, first_det


def epoch_to_sod(t, base):
    d = datetime.datetime.fromtimestamp(t)
    s = d.hour * 3600 + d.minute * 60 + d.second + d.microsecond * 1e-6
    return Unwrap(base)(s)


def det_displacement(pp, t_det, t_end, goal):
    """검출 시각 자세에서 t_end 전까지 최대 이탈 m 와 goal 반대쪽 최대 후퇴 m. 자료가 없으면 None."""
    if not pp or t_det is None:
        return None
    i0 = next((i for i, q in enumerate(pp) if q[0] >= t_det), None)
    if i0 is None:
        return None
    x0, y0 = pp[i0][1], pp[i0][2]
    seg = [q for q in pp[i0:] if t_end is None or q[0] < t_end]
    dev = max((math.hypot(x - x0, y - y0) for _, x, y in seg), default=0.0)
    back = None
    if goal is not None:
        g0 = math.hypot(goal[0] - x0, goal[1] - y0)
        back = max((math.hypot(goal[0] - x, goal[1] - y) - g0 for _, x, y in seg), default=0.0)
        back = max(0.0, back)
    return round(dev, 2), (round(back, 2) if back is not None else None)


def analyze(run_dir):
    d = glob.glob(os.path.join(run_dir, '*/'))
    if not d:
        return None
    d = d[0]
    if not os.path.exists(d + 'relay.log'):
        return None
    starts, ends, sends, marks, wps, relay_t0 = relay_parse(d + 'relay.log')
    ps, pbase = poses(d + 'poses.log') if os.path.exists(d + 'poses.log') else ({}, None)
    out = {'run': os.path.basename(run_dir.rstrip('/')), 'robots': {}}
    succ_first, send_first = {}, {}
    for r in ('r1', 'r2'):
        sc = scenario_names(r, starts, marks)
        res_sc = collections.defaultdict(collections.Counter)
        res_prep = collections.defaultdict(collections.Counter)
        for _, names, x in ends.get(r, []):
            (res_sc if names in sc else res_prep)['>'.join(names) or '?'][x] += 1
        fs = next((t for t, names, x in ends.get(r, []) if names in sc and x in ('SUCCEEDED', 'success')), None)
        succ_first[r] = fs
        send_first[r] = next((t for t, _, names in sends.get(r, []) if names in sc), None)
        pp = ps.get(r, [])
        dev = max((math.hypot(x - pp[0][1], y - pp[0][2]) for _, x, y in pp), default=0.0) if pp else 0.0
        path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(pp, pp[1:])) if pp else 0.0
        ev, gate, dist, t_det = (fleet_events(d + r + '.jsonl') if os.path.exists(d + r + '.jsonl')
                                 else ({}, {}, [], None))
        goal_name = sorted(sc)[-1][-1] if sc and sorted(sc)[-1] else None
        goal = wps.get(goal_name) if goal_name else None
        t_det_s = epoch_to_sod(t_det, pbase) if (t_det is not None and pbase is not None) else None
        # 성공 시각 (relay 초 단위) 까지 — 성공 전 마지막 자세까지 보도록 성공 초는 포함하지 않는다
        dd = det_displacement(pp, t_det_s, fs, goal)
        out['robots'][r] = {'scenario_routes': ['>'.join(n) for n in sorted(sc)],
                            'results': {k: dict(v) for k, v in res_sc.items()},
                            'prep_results': {k: dict(v) for k, v in res_prep.items()},
                            'first_success': (str(datetime.timedelta(seconds=int(fs) % int(DAY))) if fs is not None else None),
                            'max_dev': round(dev, 2), 'path_m': round(path, 1),
                            'first_detect': hms(t_det) if t_det is not None else None,
                            'det_dev': dd[0] if dd else None, 'det_back': dd[1] if dd else None,
                            'events': dict(ev), 'fail_why': dict(gate), 'maneuver_max': max(dist) if dist else 0.0}
    both = all(succ_first.values())
    out['resolved'] = both
    if all(send_first.values()):
        out['swap_send'] = str(datetime.timedelta(seconds=int(max(send_first.values())) % int(DAY)))
    if both and all(send_first.values()):
        out['resolve_sec'] = int(max(succ_first.values()) - max(send_first.values()))
    return out


def fmt_results(res):
    return ', '.join(f"{k}:{v}" for k, v in sorted(res.items())) or '{}'


def fmt_det(rr):
    if rr['det_dev'] is None:
        return '-'
    return f"{rr['det_dev']}" + (f"({rr['det_back']})" if rr['det_back'] is not None else '')


def main():
    base = sys.argv[1]
    pre = sys.argv[2] if len(sys.argv) > 2 else 'op_swap_'
    rows = []
    for run in sorted(glob.glob(os.path.join(base, pre + '*'))):
        a = analyze(run)
        if a:
            rows.append(a)
    print('| 판 | 해소 | 해소까지 s | r1 결과 | r2 결과 | 최대 이탈 r1/r2 m | 순환 검출/끊기 시도 | 실패 사유 | TYPE_12 STOP | 기동 최대 m '
          '| 검출점 이탈(후퇴) r1/r2 m |')
    print('| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |')
    for a in rows:
        r1, r2 = a['robots']['r1'], a['robots']['r2']
        ev = collections.Counter(r1['events']) + collections.Counter(r2['events'])
        why = collections.Counter(r1['fail_why']) + collections.Counter(r2['fail_why'])
        print(f"| {a['run'].replace(pre, '')} | {'O' if a['resolved'] else 'X'} | {a.get('resolve_sec', '-')} "
              f"| {fmt_results(r1['results'])} | {fmt_results(r2['results'])} | {r1['max_dev']}/{r2['max_dev']} "
              f"| {ev.get('순환검출', 0)}/{ev.get('순환끊기시도', 0)} | {dict(why) or '-'} | {ev.get('TYPE12_STOP', 0)} "
              f"| {max(r1['maneuver_max'], r2['maneuver_max'])} | {fmt_det(r1)}/{fmt_det(r2)} |")
    json.dump(rows, open(os.path.join(base, 'swap_summary.json'), 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
