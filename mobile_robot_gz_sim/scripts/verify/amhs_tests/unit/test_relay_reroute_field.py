#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# [10-08 Q60] relay --reroute-policy field (현장 ACS 식 reroute) 단위 시험 — sim·ROS·소켓·프로세스 없음.
#   STAGED = verify/staged_1008/fleet_relay_server.py (Q60 수정본, 아직 적용 전)
#   LIVE   = verify/fleet_relay_server.py (2ccad38c, 지금 chain 이 돌리는 것 — import 만, 수정 없음)
#   PYTHONDONTWRITEBYTECODE=1 python3 test_relay_reroute_field.py
#   (1) lane graph: 노선 간선 방향 그대로, 같은 차선·같은 방향 노드 잇기, 역방향 간선 없음
#   (2) Dijkstra 는 단방향 차선을 거꾸로 안 쓴다
#   (3) 실패 간선 벌점은 그 한 번의 계산에만 (graph 불변, 다음 계산은 원래 경로 가능)
#   (4) 최종 goal 불변  (5) 다른 로봇 위치를 안 본다 (ALL_ROBOTS 를 읽으면 실패)
#   (6) relay policy 는 예전과 같다 (pick_detour 사용, live 와 같은 출력)  (7) field 에서 pick_detour 안 부름
#   (8) 시나리오 field 재전송 (Stop op=False, 같은 최종 goal, expect abort 는 재전송 안 함, loop 예산·until·on_timeout)
#   (9) [WATCHDOG:<kind>] 표시  (10) argparse 기본 relay
#   (D1~D7) 10-08 리뷰 수정: expect any 재전송 안 함·field_resend 키, yaw 로 뺀 hop 비교, 보고 스크립트 셈 불변,
#           재전송 때 부가 동작 닫기, Dijkstra 정확성 (노드·방향 상태), --lane-edge 검사, relay via 도 ok 에 셈
import copy
import math
import os
import sys
import threading

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_relay_g as T          # noqa: E402  (가짜 소켓·status·FakeClock·run_engine 재사용, import 만)

VERIFY = T.VERIFY
STAGED_PATH = os.environ.get('RELAY_STAGED', VERIFY + 'staged_1008/fleet_relay_server.py')
M = T.load(STAGED_PATH, 'relay_staged_q60')
LIVE = T.NEW                      # live relay (import 만)
FFS = T.FFS
PLAN = T.EXP + 'plans/op_pf_13_lane_dense_on.txt'

RES = []


def check(c, what):
    RES.append(bool(c))
    print(('PASS ' if c else 'FAIL ') + what)


def plan_args(path):
    line = [x for x in open(path).read().split('\n') if x.strip() and not x.startswith('#')][0]
    toks = line.split()
    wps, routes = {}, {}
    for i, t in enumerate(toks):
        if t == '--wp':
            n, x, y, yw = toks[i + 1].split(':')
            wps[n] = (float(x), float(y), float(yw))
        if t == '--route':
            m, ns = toks[i + 1].split(':')
            routes[int(m)] = ns.split(',')
    return wps, routes


class PoseBot:
    """field_reroute_names 가 쓰는 것은 snap() 의 자세뿐."""
    def __init__(self, pose, name='rX'):
        self.pose, self.name = pose, name

    def snap(self):
        return None, self.pose, []


class Boom(list):
    def __iter__(self):
        raise AssertionError('field 경로가 ALL_ROBOTS 를 읽었다')


def logs_into(mod):
    out = []
    mod.log = lambda m: out.append(m)
    return out


# ------------------------------------------------------------------ 합성 graph
# 가로 고리 두 줄 (위 y=1 서행, 아래 y=0 동행) + 세로 연결 (x=0 북행, x=4 남행), 가운데 x=2 에 위→아래 지름길 없음.
#   A0(0,0) → A2(2,0) → A4(4,0) 동행, B4(4,1) → B2(2,1) → B0(0,1) 서행, A4 → B4 (북), B0 → A0 (남)
SYN = {'A0': (0.0, 0.0, 0.0), 'A2': (2.0, 0.0, 0.0), 'A4': (4.0, 0.0, 90.0),
       'B4': (4.0, 1.0, 180.0), 'B2': (2.0, 1.0, 180.0), 'B0': (0.0, 1.0, -90.0)}
SYN_ROUTE = ['A0', 'A2', 'A4', 'B4', 'B2', 'B0']


def test_graph_synthetic():
    g, info = M.build_lane_graph([], SYN, wrap_seqs=[SYN_ROUTE])
    exp = {('A0', 'A2'), ('A2', 'A4'), ('A4', 'B4'), ('B4', 'B2'), ('B2', 'B0'), ('B0', 'A0')}
    got = {(a, b) for a in g for b in g[a]}
    check(got == exp, f'(1) 합성 고리: 간선 = 노선 방향 6개 그대로, 고리 마지막 → 처음 포함 ({sorted(got - exp)} 남음, {sorted(exp - got)} 빠짐)')
    check(all((b, a) not in got for a, b in exp), '(1) 합성 고리: 역방향 간선 없음')
    check(abs(g['A0']['A2'] - 2.0) < 1e-9 and abs(g['A4']['B4'] - 1.0) < 1e-9, '(1) 간선 cost = 직선 거리')
    # 같은 차선 (y=0 동행) 위 다른 노드 X1 (1,0) 이 노선에 없어도 차선 잇기로 들어온다
    wps = dict(SYN, X1=(1.0, 0.0, 0.0), Z9=(1.0, 5.0, 0.0))
    g2, _ = M.build_lane_graph([], wps, wrap_seqs=[SYN_ROUTE])
    check('X1' in g2.get('A0', {}) and 'A2' in g2.get('X1', {}) and 'A0' not in g2.get('X1', {}),
          '(1) 같은 차선·같은 방향 노드 잇기: A0 → X1 → A2 (거꾸로 X1 → A0 없음)')
    check('Z9' not in g2 and all('Z9' not in v for v in g2.values()), '(1) 노선 간선 구간 밖 노드 (Z9) 는 잇지 않는다')
    g3, info3 = M.build_lane_graph([], wps, wrap_seqs=[SYN_ROUTE], mode='routes')
    check({(a, b) for a in g3 for b in g3[a]} == exp, '(1) --lane-graph routes: 노선 간선만')
    g4, _ = M.build_lane_graph([], SYN, wrap_seqs=[SYN_ROUTE], extra_edges=[('A2', 'B2', 7.5)])
    check(g4['A2'].get('B2') == 7.5 and 'A2' not in g4.get('B2', {}), '(1) --lane-edge A2>B2:7.5 는 한 방향만, cost 그대로')


def test_graph_plan():
    wps, routes = plan_args(PLAN)
    g, info = M.build_lane_graph([], wps, wrap_seqs=list(routes.values()))
    miss = [(mid, a, b) for mid, rt in routes.items() for a, b in zip(rt, rt[1:]) if a != b and b not in g.get(a, {})]
    check(not miss, f'(1) pf_13: 로봇마다 자기 노선 간선 모두 graph 에 있음 (빠짐 {miss[:3]})')
    # 같은 자리 별명 (_S 등) 을 뺀 모든 간선은 한 방향뿐
    two = [(a, b) for a in g for b in g[a] if a in g.get(b, {}) and M.dist(wps[a], wps[b]) > M.LANE_TOL_M]
    check(not two, f'(1) pf_13: 길이 있는 양방향 간선 없음 (단방향 차선) {two[:3]}')
    # 차선 방향 = 그 차선의 노선 간선 방향
    bad = []
    for a in g:
        for b in g[a]:
            pa, pb = wps[a], wps[b]
            if M.dist(pa, pb) <= M.LANE_TOL_M:
                continue
            same_line = [(x, y) for rt in routes.values() for x, y in zip(rt, rt[1:])
                         if M._seg_overlap(wps[x], wps[y], pb, pa)]          # 노선 간선과 거꾸로 겹치나
            if same_line:
                bad.append((a, b))
    check(not bad, f'(1) pf_13: 어떤 간선도 노선 간선을 거꾸로 겹치지 않음 {bad[:3]}')
    # 각 로봇이 자기 goal 에 자기 노선 간선만으로 닿는다
    ok = True
    for mid, rt in routes.items():
        own = {}
        for a, b in zip(rt, rt[1:]):
            if a != b:
                own.setdefault(a, {})[b] = g[a][b]
        for j in M.split_loop_jobs(rt):
            ok &= M.lane_shortest_path(own, wps, j[0], j[-1]) == j
    check(ok, '(1) pf_13: 모든 로봇의 모든 작업이 자기 노선 간선만으로 끝까지 간다')
    check(info['lanes'] > 0 and info['lane_edges'] > 0, f'(1) pf_13 graph 요약 {info}')
    return wps, routes, g


def test_dijkstra_one_way(wps, routes, g):
    # 합성: A4 에서 A2 로 — A4 → A2 (거꾸로) 는 없으니 B4 → B2 → B0 → A0 → A2 로 돈다
    gs, _ = M.build_lane_graph([], SYN, wrap_seqs=[SYN_ROUTE])
    p = M.lane_shortest_path(gs, SYN, 'A4', 'A2')
    check(p == ['A4', 'B4', 'B2', 'B0', 'A0', 'A2'], f'(2) 합성: A4→A2 는 거꾸로 안 가고 고리를 돈다 {p}')
    # pf_13: 모든 노드 쌍 최단 경로의 모든 간선이 graph 의 정방향 간선
    n = bad = 0
    for s in g:
        for t in g:
            if s == t:
                continue
            p = M.lane_shortest_path(g, wps, s, t)
            if p is None:
                continue
            n += 1
            if any(b not in g[a] for a, b in zip(p, p[1:])):
                bad += 1
    check(n > 1000 and bad == 0, f'(2) pf_13: 노드 쌍 {n}개 최단 경로 모두 정방향 간선만 (위반 {bad})')


def test_penalty_once(wps, routes, g):
    M.WAYPOINTS.clear(); M.WAYPOINTS.update(wps)
    g0 = copy.deepcopy(g)
    job = ['r4_V3N4_S', 'r4_H2W6_J', 'r4_H2W6', 'r4_V2S4_J', 'r4_V2S4']
    P = 'r4_H2W6_J'
    bot = PoseBot((wps[P][0] - 0.1, wps[P][1], math.pi, 0.0))           # 교차로 노드 위 (막혀서 서쪽으로 못 감)
    n1, i1 = M.field_reroute_names(bot, job[2:], P, job[-1], graph=g, wps=wps)
    check(not i1['same'] and i1['fail_edge'] == (P, 'r4_H2W6') and n1[-1] == job[-1],
          f'(3) 교차로 노드 위 abort: 실패 간선 {i1["fail_edge"]} 벌점 → 대체 경로 {">".join(n1)}')
    check(g == g0, '(3) 계산 뒤 graph cost 그대로 (벌점을 기억하지 않음)')
    n2 = M.lane_shortest_path(g, wps, P, job[-1])
    check(n2 == job[1:], f'(3) 다음 계산 (벌점 없음) 은 원래 경로 {">".join(n2)}')
    bot2 = PoseBot(((wps[P][0] + wps['r4_H2W6'][0]) / 2, wps[P][1], math.pi, 0.0))   # 차선 한가운데
    n3, i3 = M.field_reroute_names(bot2, job[2:], P, job[-1], graph=g, wps=wps)
    check(i3['same'] and n3 == job[2:] and i3['start'] == 'r4_H2W6',
          f'(3) 같은 노선 다음 실패가 차선 한가운데면 원래 남은 노선 그대로 (Q17: 실패한 경로 다시) {">".join(n3)}')
    n4, i4 = M.field_reroute_names(bot, job[2:], P, job[-1], graph=g, wps=wps)
    check(n4 == n1, '(3) 같은 자리 같은 실패 → 같은 결과 (결정적)')
    # 대체가 벌점보다 길면 실패 간선을 그대로 다시 쓴다
    saved = M.FIELD_FAIL_PENALTY
    M.FIELD_FAIL_PENALTY = 1.0
    n5, i5 = M.field_reroute_names(bot, job[2:], P, job[-1], graph=g, wps=wps)
    M.FIELD_FAIL_PENALTY = saved
    check(i5['same'] and n5 == job[2:], f'(3) 벌점 1 m (대체가 더 김) → 실패한 간선을 다시 보냄 {">".join(n5)}')
    # 실패 구간을 잘게 나눈 다른 노드의 간선도 같은 구간으로 벌점 (r3 H2W 차선 위)
    j3 = ['r3_V4N2_S', 'r3_H2W3_J', 'r3_H2W3', 'r3_H2W4', 'r3_V1S2_J', 'r3_V1S2']
    b3 = PoseBot((wps['r3_H2W3'][0], wps['r3_H2W3'][1], math.pi, 0.0))
    n6, i6 = M.field_reroute_names(b3, j3[3:], 'r3_H2W3', j3[-1], graph=g, wps=wps)
    check(i6['same'], f'(3) 갈림 없는 차선 중간 노드: 같은 차선을 잘게 나눠 피하지 않는다 (남은 노선 그대로) {">".join(n6)}')


def test_goal_and_robot_blind(wps, routes, g):
    M.WAYPOINTS.clear(); M.WAYPOINTS.update(wps)
    saved = M.ALL_ROBOTS
    M.ALL_ROBOTS = Boom()                                  # 읽으면 AssertionError
    n = goal_ok = 0
    outs = {}
    try:
        for mid, rt in routes.items():
            for j in M.split_loop_jobs(rt):
                for idx in range(1, len(j)):
                    P = j[idx - 1]
                    for lab, pose in (('atP', (wps[P][0], wps[P][1], 0.0, 0.0)),
                                      ('mid', ((wps[P][0] + wps[j[idx]][0]) / 2, (wps[P][1] + wps[j[idx]][1]) / 2, 0.0, 0.0))):
                        names, info = M.field_reroute_names(PoseBot(pose), j[idx:], P, j[-1], graph=g, wps=wps)
                        n += 1
                        goal_ok += names[-1] == j[-1] and all(x in wps for x in names)
                        outs[(mid, tuple(j), idx, lab)] = names
        blind = True
    except AssertionError as e:
        blind = str(e)
    finally:
        M.ALL_ROBOTS = saved
    check(blind is True, f'(5) field 경로 계산이 ALL_ROBOTS 를 읽지 않는다 ({blind})')
    check(n > 50 and goal_ok == n, f'(4) 실패 지점 {n}곳 모두 최종 goal = 작업 마지막 노드 그대로 ({goal_ok}/{n})')
    # 다른 로봇을 대체 경로 위 노드에 세워도 결과가 같다
    others = [T.mk_robot(M, k) for k in (7, 8, 9)]
    for k, o in enumerate(others):
        o.pose = (wps['r5_V3N5'][0], wps['r5_V3N5'][1] + 0.1 * k, 0.0, 0.0)
    M.ALL_ROBOTS[:] = others
    same = all(M.field_reroute_names(PoseBot((wps[key[1][key[2] - 1]][0], wps[key[1][key[2] - 1]][1], 0.0, 0.0)
                                             if key[3] == 'atP' else
                                             ((wps[key[1][key[2] - 1]][0] + wps[key[1][key[2]]][0]) / 2,
                                              (wps[key[1][key[2] - 1]][1] + wps[key[1][key[2]]][1]) / 2, 0.0, 0.0)),
                                     list(key[1][key[2]:]), key[1][key[2] - 1], key[1][-1], graph=g, wps=wps)[0] == v
               for key, v in outs.items())
    for k, o in enumerate(others):
        o.pose = (wps['r2_H2E2'][0] - k, wps['r2_H2E2'][1], 0.0, 0.0)
    same2 = all(M.field_reroute_names(PoseBot((wps[key[1][key[2] - 1]][0], wps[key[1][key[2] - 1]][1], 0.0, 0.0)), list(key[1][key[2]:]),
                                      key[1][key[2] - 1], key[1][-1], graph=g, wps=wps)[0] == v
                for key, v in outs.items() if key[3] == 'atP')
    M.ALL_ROBOTS[:] = []
    check(same and same2, '(5) 다른 로봇을 대체 경로 위·앞 차선에 옮겨 세워도 field 결과 동일')


# ------------------------------------------------------------------ _drive_job (route-loop)
def drive_job_harness(mod, results, job, poses, policy, wps):
    """mod._drive_job 을 가짜 drive_route 로 돌린다. results = [(r, passed)], poses = 각 호출 뒤 로봇 자세."""
    mod.REROUTE_POLICY = policy
    mod.RESEND_DELAY = 0.0
    mod.WAYPOINTS.clear(); mod.WAYPOINTS.update(wps)
    r = T.mk_robot(mod, 1)
    r.stops = []
    orig_stop = r.send_stop

    def send_stop(seq, op=True):
        r.stops.append(op)
        return orig_stop(seq, op)
    r.send_stop = send_stop
    calls = []
    k = [0]
    saved = mod.drive_route, mod.pick_detour, mod.log
    picks = []

    def drive_route(robot, seq, names, st, gt, on_pass):
        calls.append((list(names), list(r.stops)))
        res, passed = results[min(k[0], len(results) - 1)]
        robot.pose = poses[min(k[0], len(poses) - 1)]
        if isinstance(res, tuple):          # ('abort', 'idle_abort') = relay 자체 감시가 abort 로 돌려줌
            res, robot._wd_kind = res
        else:
            robot._wd_kind = res if res in ('stuck_at_goal', 'start_timeout', 'goal_timeout') else None
        k[0] += 1
        return res, passed

    def pick(robot, *a, **kw):
        picks.append(a)
        return saved[1](robot, *a, **kw)
    mod.drive_route, mod.pick_detour = drive_route, pick
    out = logs_into(mod)
    mod.ALL_ROBOTS[:] = [r]
    r.pose = poses[0]
    try:
        mod._drive_job(r, list(job), 1, False, 160.0, 600.0, threading.Event())
    finally:
        mod.drive_route, mod.pick_detour, mod.log = saved
        mod.ALL_ROBOTS[:] = []
        mod.REROUTE_POLICY = 'relay'
    return calls, picks, out, r


def test_drive_job(wps, routes, g):
    M.LANE_GRAPH.clear(); M.LANE_GRAPH.update(g)
    job = ['r4_V3N4_S', 'r4_H2W6_J', 'r4_H2W6', 'r4_V2S4_J', 'r4_V2S4']
    at_j = (wps['r4_H2W6_J'][0] - 0.1, wps['r4_H2W6_J'][1], math.pi, 0.0)
    calls, picks, out, r = drive_job_harness(M, [('abort', 2), ('success', 5)], job, [at_j], 'field', wps)   # V3N4_S·H2W6_J 통과
    alt, _ = M.field_reroute_names(PoseBot(at_j), job[2:], 'r4_H2W6_J', job[-1], graph=g, wps=wps)
    check(not picks, '(7) field: pick_detour 를 부르지 않는다')
    check(len(calls) == 2 and calls[1][1] == [False], f'(8) field route-loop: abort → Stop(op=False) 1회 뒤 재전송 ({[c[1] for c in calls]})')
    check(calls[1][0][-1] == job[-1] and calls[1][0] == alt and alt != job[2:],
          f'(4) field route-loop: 같은 최종 goal, 교차로에서 대체 경로 {">".join(calls[1][0])}')
    check(any('[REROUTE:field]' in x for x in out) and any('[DETOUR] field graph' in x for x in out), '(8) field: [REROUTE:field]·[DETOUR] 로그')
    # 상한 없음: abort 20번 뒤 success
    calls, picks, out, r = drive_job_harness(M, [('abort', 0)] * 20 + [('success', 3)], job,
                                             [(wps['r4_H2W6'][0] + 1.0, wps['r4_H2W6'][1], math.pi, 0.0)], 'field', wps)
    check(len(calls) == 21 and all(c[0][-1] == job[-1] for c in calls) and not picks,
          f'(8) field: 상한 없이 21번 보냄, 모두 같은 최종 goal ({len(calls)})')
    # relay: pick_detour 쓰고 live 와 같은 노선
    poses = [(wps['r4_H2W6'][0] + 1.0, wps['r4_H2W6'][1], math.pi, 0.0)]
    cs, ps, _, _ = drive_job_harness(M, [('abort', 1), ('success', 4)], job, poses, 'relay', wps)
    LIVE.RESEND_DELAY = 0.0
    lsaved = LIVE.drive_route, LIVE.pick_detour, LIVE.log
    cl, pl, _, _ = drive_job_harness(LIVE, [('abort', 1), ('success', 4)], job, poses, 'relay', wps)
    check(ps and pl and cs == cl, f'(6) relay: pick_detour 사용, live 와 같은 재전송 노선 {">".join(cs[1][0]) if len(cs) > 1 else cs}')
    # pick_detour 자체도 live 와 같은 답
    o1, o2 = T.mk_robot(M, 2), T.mk_robot(LIVE, 2)
    me1, me2 = T.mk_robot(M, 1), T.mk_robot(LIVE, 1)
    M.WAYPOINTS.clear(); M.WAYPOINTS.update(wps)
    same = n = 0
    for k, (nm, p) in enumerate(sorted(wps.items())[:20]):
        for o, me in ((o1, me1), (o2, me2)):
            me.pose = (p[0] + 0.3, p[1], 0.0, 0.0)
            o.pose = (p[0] - 2.0, p[1] + 0.4, 0.0, 0.0)
        M.ALL_ROBOTS[:] = [me1, o1]
        LIVE.ALL_ROBOTS[:] = [me2, o2]
        M.log = LIVE.log = lambda m: None
        goal = sorted(wps)[(k * 7) % len(wps)]
        bseg = ((p[0], p[1]), wps[goal][:2])
        a = M.pick_detour(me1, goal, exclude=set(), blocked_seg=bseg)
        b = LIVE.pick_detour(me2, goal, exclude=set(), blocked_seg=bseg)
        n += 1
        same += a == b
    M.ALL_ROBOTS[:] = []; LIVE.ALL_ROBOTS[:] = []
    LIVE.drive_route, LIVE.pick_detour, LIVE.log = lsaved
    check(same == n, f'(6) pick_detour: staged·live 같은 답 {same}/{n}')


def test_watchdog_tags(wps, g):
    job = ['r4_V3N4_S', 'r4_H2W6_J', 'r4_H2W6', 'r4_V2S4_J', 'r4_V2S4']
    mid = (wps['r4_H2W6'][0] + 1.0, wps['r4_H2W6'][1], math.pi, 0.0)
    for pol in ('relay', 'field'):
        for res, kind in (('stuck_at_goal', 'stuck_at_goal'), (('abort', 'idle_abort'), 'idle_abort'),
                          ('goal_timeout', 'goal_timeout'), ('start_timeout', 'start_timeout')):
            _, _, out, _ = drive_job_harness(M, [(res, 0), ('success', 4)], job, [mid], pol, wps)
            hk = kind.replace('_', '-')
            check(any(f'[WATCHDOG:{hk}] 재전송' in x for x in out), f'(9) {pol}: {kind} 재전송에 [WATCHDOG:{hk}]')
        _, _, out, _ = drive_job_harness(M, [('abort', 0), ('success', 4)], job, [mid], pol, wps)
        check(not any('[WATCHDOG:' in x for x in out), f'(9) {pol}: 로봇 abort 비트 재명령에는 [WATCHDOG] 없음')
    # 감시가 끊는 자리 (실제 _drive_route_body) 의 표시
    r = T.mk_robot(M, 1)
    out = logs_into(M)
    seq = r.next_seq(); r.send_move(seq, [(-9.6, 0.4, 0)])
    r.status = T.status(seq=seq, activation=1)
    M.IDLE_ABORT_SEC = 0.2
    res = M._drive_route_body(r, seq, [(-9.6, 0.4, 0)], ['G'], 5.0, lambda n: None, lambda k: 0)
    check(res[0] == 'abort' and r._wd_kind == 'idle_abort' and any('[WATCHDOG:idle-abort]' in x for x in out),
          f'(9) _drive_route_body: idle 25 s 흉내 → abort + [WATCHDOG:idle-abort] ({res})')
    M.IDLE_ABORT_SEC = 0.0
    out.clear()
    r.status = T.status(seq=seq, activation=1, driving=1)
    res = M._drive_route_body(r, seq, [(-9.6, 0.4, 0)], ['G'], 0.3, lambda n: None, lambda k: 0)
    check(res[0] == 'goal_timeout' and any('[WATCHDOG:goal-timeout]' in x for x in out), '(9) _drive_route_body: goal_timeout 표시')
    out.clear()
    r.status = T.status(seq=seq, activation=1)
    r.pose = (-9.6, 0.4, 0.0, 0.0)
    M.STUCK_AT_GOAL_SEC = 0.2
    res = M._drive_route_body(r, seq, [(-9.6, 0.4, 0)], ['G'], 5.0, lambda n: None, lambda k: 0)
    M.STUCK_AT_GOAL_SEC = 0.0
    check(res[0] == 'stuck_at_goal' and any('[WATCHDOG:stuck-at-goal]' in x for x in out), '(9) _drive_route_body: stuck_at_goal 표시')
    M.IDLE_ABORT_SEC = 25.0
    M.log = T.NEW.log


# ------------------------------------------------------------------ 시나리오 (가짜 시계)
class SBot(T.FakeRobot):
    def __init__(self, mid, pose_fn):
        super().__init__(mid, None, pose_fn)
        self.stops = []
        self._wd_kind = None
        self._last_route = None

    def cur_seq(self):
        return self._seq

    def send_stop(self, seq, op=True):
        self.rec.append(('stop', self.mid, op, round(self.clock.t, 3)))


def scen(policy, steps, results, pose=(2.0, 0.0, 0.0), g=None, wps=None):
    M.REROUTE_POLICY = policy
    M.RESEND_DELAY = 1.0
    M.LANE_GRAPH.clear()
    if g:
        M.LANE_GRAPH.update(g)
    for k, v in (wps or {}).items():
        FFS.WAYPOINTS[k] = v
    me = SBot(1, lambda t: (pose[0], pose[1], pose[2], t))
    try:
        rec = T.run_engine(M, steps, me, [], results, set())
    finally:
        M.REROUTE_POLICY = 'relay'
        M.RESEND_DELAY = 2.0
        M.LANE_GRAPH.clear()
    return rec


def routes_of(rec):
    return [x for x in rec if x[0] == 'route']


def test_scenario():
    gs, _ = M.build_lane_graph([['A0', 'A2', 'A4', 'B4']], SYN)
    st = {'step': 'route', 'names': ['A0', 'A2', 'A4', 'B4']}          # expect 생략 = success (도착을 기대하는 단계)
    rec = scen('field', [st], ['abort', 'success'], pose=(1.0, 0.0, 0.0), g=gs, wps=SYN)
    rs = routes_of(rec)
    i_stop = next((i for i, x in enumerate(rec) if x[0] == 'stop'), None)
    i_r2 = rec.index(rs[1]) if len(rs) > 1 else None
    check(len(rs) == 2 and i_stop is not None and rec[i_stop][2] is False and i_stop < i_r2,
          f'(8) 시나리오 field: abort → Stop(op=False) → 재전송 ({len(rs)}회)')
    check(rs[1][3] == ('A0', 'A2', 'A4', 'B4'),
          f'(8) 시나리오 field: 같은 최종 goal B4 (통과 0 → 남은 노선 전체, 노드 위가 아니라 대체 없음) ({">".join(rs[1][3])})')
    t_gap = rs[1][6] - 7.0 - rec[i_stop][3]
    check(abs(t_gap - 1.0) < 1e-6, f'(8) 시나리오 field: Stop 뒤 RESEND_DELAY (1.0 s) 만에 재전송 ({t_gap:.3f})')
    end = [x for x in rec if x[0] == 'log' and 'step 0 route end' in x[1]]
    check(end and 'success' in end[0][1] and 'field_resend=1' in end[0][1], f'(8) 시나리오 field: 단계 결과 success field_resend=1 ({end[0][1][-60:] if end else None})')
    # 상한 없음
    rec = scen('field', [st], ['abort'] * 30 + ['success'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 31, f'(8) 시나리오 field: 상한 없이 31번 ({len(routes_of(rec))})')
    # stuck_at_goal 도 재전송, op_stop 은 멈춤
    rec = scen('field', [st], ['stuck_at_goal', 'op_stop'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 2 and any(x[0] == 'log' and 'op_stop' in x[1] and 'route end' in x[1] for x in rec),
          '(8) 시나리오 field: stuck_at_goal → 재전송, op_stop 이면 멈춤')
    # expect abort·stuck_at_goal 이면 재전송 안 함
    for ex in ('abort', 'stuck_at_goal'):
        rec = scen('field', [dict(st, expect=ex)], [ex, 'success'], g=gs, wps=SYN)
        check(len(routes_of(rec)) == 1 and not any(x[0] == 'stop' for x in rec), f'(8) 시나리오 field: expect {ex} 단계는 재전송 안 함')
    # expect op_stop 단계 (op_pf_l2_C) 는 op_stop 이면 그대로
    rec = scen('field', [dict(st, expect='op_stop')], ['op_stop'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 1 and not any('UNEXPECTED' in x[1] for x in rec if x[0] == 'log'), '(8) 시나리오 field: expect op_stop 그대로')
    # relay: 재전송 없음 (예전)
    rec = scen('relay', [st], ['abort', 'success'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 1 and not any(x[0] == 'stop' for x in rec) and any(x[0] == 'reset' for x in rec),
          '(6) 시나리오 relay: abort 뒤 reset 만, 재전송 없음 (예전)')
    # resend_sec 예산
    rec = scen('field', [dict(st, resend_sec=20)], ['abort'], g=gs, wps=SYN)
    n = len(routes_of(rec))
    check(2 <= n <= 4 and any('재전송 예산 끝' in x[1] for x in rec if x[0] == 'log'), f'(8) 시나리오 field: resend_sec 20 → 예산 안에서만 ({n}회)')
    # loop sec + until success: 안쪽 재전송이 loop 예산을 넘지 않고, success 면 loop 끝
    loop = {'step': 'loop', 'sec': 60, 'until': 'success', 'on_timeout': 'invalid',
            'steps': [st, {'step': 'sleep', 'sec': 0}]}
    rec = scen('field', [loop, {'step': 'mark', 'name': 'after'}], ['abort'] * 3 + ['success'], g=gs, wps=SYN)
    lend = [x[1] for x in rec if x[0] == 'log' and 'loop' in x[1] and 'end result' in x[1]]
    check(len(routes_of(rec)) == 4 and lend and 'until_success iter=1' in lend[-1], f'(8) loop until success: 안쪽 재전송 뒤 success → iter 1 에 끝 ({lend[-1][-40:] if lend else None})')
    rec = scen('field', [loop], ['abort'], g=gs, wps=SYN)
    rs = routes_of(rec)
    inval = [x[1] for x in rec if x[0] == 'log' and 'scenario_invalid' in x[1]]
    check(rs and rs[-1][6] <= 1000.0 + 60 + 7.0 + 1e-6 + 1.0 and inval, f'(8) loop sec 60 예산 안에서 재전송 멈춤 ({len(rs)}회, 마지막 t={rs[-1][6] - 1000:.0f}s) + on_timeout invalid')
    # graph 에 없는 goal (pin_wp 등) → 남은 노선 그대로
    rec = scen('field', [{'step': 'route', 'names': ['Q9']}], ['abort', 'success'], g=gs,
               wps=dict(SYN, Q9=(9.0, 9.0, 0.0)))
    rs = routes_of(rec)
    check(len(rs) == 2 and rs[1][3] == ('Q9',), '(8) graph 밖 goal (swap pin_wp) → 같은 goal 그대로 재전송')
    FFS.WAYPOINTS.pop('Q9', None)
    for k in SYN:
        FFS.WAYPOINTS.pop(k, None)


# ------------------------------------------------------------------ [10-08 리뷰 D1~D7] 수정 확인
def run_engine_cap(mod, steps, me, results):
    """T.run_engine 과 같되 _route_side_actions 호출 인자 (done_evt) 를 모은다 (D4)."""
    rec, caps = [], []
    clock = T.FakeClock()
    saved = {k: getattr(mod, k) for k in ('time', 'log', 'drive_route', '_route_side_actions', 'FLAG_DIR')}
    k_call = [0]

    def drive_route(robot, seq, names, st_to, g_to, on_pass):
        r = results[min(k_call[0], len(results) - 1)]
        k_call[0] += 1
        clock.t += 7.0
        rec.append(('route', robot.mid, seq, tuple(names), st_to, g_to, round(clock.t, 3), r))
        return r, 0

    mod.time, mod.log, mod.drive_route, mod.FLAG_DIR = clock, (lambda m: rec.append(('log', m))), drive_route, None
    mod._route_side_actions = lambda *a, **kw: caps.append((a[1], kw.get('done_evt')))
    me.rec, me.clock = rec, clock
    mod.ALL_ROBOTS[:] = [me]
    mod.SCENARIO_MARKS.clear()
    try:
        mod.scenario_runner(me, steps, threading.Event(), 160.0, 600.0)
    finally:
        for k, v in saved.items():
            setattr(mod, k, v)
        mod.ALL_ROBOTS[:] = []
    return rec, caps


def test_review_d1_expect_any():
    gs, _ = M.build_lane_graph([['A0', 'A2', 'A4', 'B4']], SYN)
    base = {'step': 'route', 'names': ['A0', 'A2', 'A4', 'B4']}
    mark = {'step': 'mark', 'name': 'm_after'}
    # expect any (82 단계) — 재전송 안 함, abort 결과가 단계 결과에 남고 뒤 mark 가 돈다
    rec = scen('field', [dict(base, expect='any'), mark], ['abort', 'success'], g=gs, wps=SYN)
    end = [x[1] for x in rec if x[0] == 'log' and 'step 0 route end' in x[1]]
    check(len(routes_of(rec)) == 1 and end and 'result=abort' in end[0] and 'field_resend' not in end[0]
          and any(x[0] == 'reset' for x in rec) and any(x[0] == 'log' and 'step 1 mark end' in x[1] for x in rec),
          f'(D1) field: expect any 단계는 재전송 안 함 — abort 결과 그대로, reset 뒤 다음 mark 단계 진행 ({end[0][-40:] if end else None})')
    # expect op_stop 단계가 abort 로 끝나도 재전송 안 함 (stop_after 를 보려는 단계)
    rec = scen('field', [dict(base, expect='op_stop')], ['abort', 'success'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 1, '(D1) field: expect op_stop 단계는 abort 여도 재전송 안 함')
    # field_resend true 로 켬 / success 단계를 false 로 끔
    rec = scen('field', [dict(base, expect='any', field_resend=True)], ['abort', 'success'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 2 and any(x[0] == 'stop' and x[2] is False for x in rec),
          '(D1) field: expect any + "field_resend": true → 재전송')
    rec = scen('field', [dict(base, field_resend=False)], ['abort', 'success'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 1 and not any(x[0] == 'stop' for x in rec), '(D1) field: success 단계 + "field_resend": false → 재전송 안 함')
    rec = scen('field', [dict(base, expect='abort', field_resend=True)], ['abort', 'success'], g=gs, wps=SYN)
    check(len(routes_of(rec)) == 1, '(D1) field: expect abort 는 field_resend true 여도 재전송 안 함')
    check(M._field_resend_wanted({}, 'success') and not M._field_resend_wanted({}, 'any')
          and not M._field_resend_wanted({}, 'op_stop') and not M._field_resend_wanted({}, 'stuck_at_goal'),
          '(D1) _field_resend_wanted 기본표: success 만')
    # 실제 시나리오 파일: field 에서 재전송 대상이 되는 단계는 expect success (생략) 뿐
    import glob
    import json
    n_any = n_res = 0
    for f in glob.glob(T.EXP + 'scenarios/*.json'):
        def walk(steps):
            nonlocal n_any, n_res
            for x in steps:
                if x.get('step') == 'route':
                    e = x.get('expect', 'success')
                    n_any += e == 'any'
                    n_res += M._field_resend_wanted(x, e)
                if x.get('step') == 'loop':
                    walk(x.get('steps', []))
        for v in json.load(open(f))['robots'].values():
            walk(v)
    print(f'     시나리오 파일 route 단계: expect any {n_any}개 (재전송 안 함), field 재전송 대상 {n_res}개')
    check(n_any > 0, '(D1) 시나리오 파일의 expect any 단계는 모두 재전송 대상 아님')


def test_review_d2_dropped_hops(wps, routes, g):
    M.WAYPOINTS.clear(); M.WAYPOINTS.update(wps)
    # r2 첫 작업 (…→r2_H2E2) 이 r2_H2E_J 위에서 실패해 받은 대체 경로 (yaw 때문에 뺀 노드 자리 = graph 간선 아닌 hop 포함)
    J = 'r2_H2E_J'
    job = None
    for rt in routes.values():
        for j in M.split_loop_jobs(rt):
            if J in j[:-1]:
                job = j
    k = job.index(J)
    alt, inf = M.field_reroute_names(PoseBot((wps[J][0], wps[J][1], 0.0, 0.0)), job[k + 1:], J, job[-1], graph=g, wps=wps)
    bad = [(x, y) for x, y in zip([J] + alt, alt) if y not in g.get(x, {})]
    check(not inf['same'] and bad, f'(D2) 전제: r2_H2E_J 대체 경로에 graph 간선 아닌 hop (yaw 로 뺀 노드) {bad}')
    check(all(a in g for a in alt) and M._expand_hops(g, wps, [J] + alt) is not None
          and M.lane_path_cost(g, wps, M._expand_hops(g, wps, [J] + alt)) is not None,
          '(D2) _expand_hops: 뺀 노드를 graph 경로로 되살려 cost 를 잴 수 있다')
    # pf_13 의 모든 대체 경로 (로봇이 노드 위에서 실패한 모든 자리) 를 따라가다 다시 실패 —
    #   차선 한가운데서는 '남은 노선 그대로' (예전: 뺀 hop 때문에 늘 대체 경로·[DETOUR]), 노드 위면 실패 간선이 graph 간선
    alts = []
    for rt in routes.values():
        for j in M.split_loop_jobs(rt):
            for i in range(len(j) - 1):
                P = j[i]
                nn, ii = M.field_reroute_names(PoseBot((wps[P][0], wps[P][1], 0.0, 0.0)), j[i + 1:], P, j[-1], graph=g, wps=wps)
                if not ii['same']:
                    alts.append((P, nn, j[-1]))
    n = same = n_hop = 0
    wrong_fail = []
    for P, alt_i, goal_i in alts:
        full = [P] + alt_i
        n_hop += any(y not in g.get(x, {}) for x, y in zip(full, full[1:]))
        for i in range(1, len(full) - 1):
            prev, rem = full[i], full[i + 1:]
            a, b = wps[prev], wps[rem[0]]
            if M.dist(a, b) <= M.LANE_TOL_M:
                continue
            new, inf2 = M.field_reroute_names(PoseBot(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.0, 0.0)), rem, prev, goal_i,
                                              graph=g, wps=wps)
            n += 1
            same += inf2['same']
            new, inf2 = M.field_reroute_names(PoseBot((a[0], a[1], 0.0, 0.0)), rem, prev, goal_i, graph=g, wps=wps)
            fe = inf2['fail_edge']
            if fe and fe[1] not in g.get(fe[0], {}):
                wrong_fail.append(fe)
    print(f'     pf_13 대체 경로 {len(alts)}개 (뺀 hop 포함 {n_hop}개), 그 위 차선 한가운데 재실패 {n}곳')
    check(len(alts) >= 4 and n_hop >= 3, f'(D2) 전제: pf_13 대체 경로 {len(alts)}개 중 yaw 로 뺀 hop 포함 {n_hop}개')
    check(n > 0 and same == n, f'(D2) 대체 경로 위 차선 한가운데 재실패 {n}곳 모두 남은 노선 그대로 (same {same}/{n})')
    check(not wrong_fail, f'(D2) 대체 경로 위 노드에서 재실패: 실패 간선이 늘 graph 간선 {wrong_fail[:3]}')
    full = None
    for P, alt_i, goal_i in alts:
        if 'r2_H1W' in alt_i and 'r2_V1S' in alt_i:
            full = [P] + alt_i
            goal_p = goal_i
    # 리뷰 probe 그대로: r2_H1W→r2_H1W2 차선 한가운데, r2_V1S 위
    check(full is not None, '(D2) 리뷰 probe 경로 (r3_H2W3_J 대체: r2_H1W·r2_V1S 경유) 있음')
    if full is not None:
        i = full.index('r2_H1W')
        new, inf3 = M.field_reroute_names(PoseBot((-9.0, 4.4, 0.0, 0.0)), full[i + 1:], 'r2_H1W', goal_p, graph=g, wps=wps)
        check(inf3['same'] and new == full[i + 1:], f'(D2) 리뷰 probe: r2_H1W→r2_H1W2 한가운데 → same=True ({inf3})')
        i = full.index('r2_V1S')
        new, inf4 = M.field_reroute_names(PoseBot(wps['r2_V1S']), full[i + 1:], 'r2_V1S', goal_p, graph=g, wps=wps)
        fe = inf4['fail_edge']
        check(fe is not None and fe[1] in g.get(fe[0], {}), f'(D2) 리뷰 probe: r2_V1S 위 실패 → 실패 간선 {fe} 은 graph 간선')
    # _drive_job: 대체 경로를 받은 뒤 차선 한가운데서 또 실패 → [DETOUR] 1번만 (예전 2번)
    M.LANE_GRAPH.clear(); M.LANE_GRAPH.update(g)
    seg = job[:k + 1] + [job[k + 1]] if k + 1 < len(job) else job
    at_j = (wps[J][0], wps[J][1], 0.0, 0.0)
    a, b = wps[alt[1]], wps[alt[2]]
    mid_alt = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.0, 0.0)
    calls, picks, out, r = drive_job_harness(M, [('abort', k + 1), ('abort', 2), ('success', 9)], job,
                                             [at_j, mid_alt, mid_alt], 'field', wps)
    det = [x for x in out if '[DETOUR]' in x]
    check(len(calls) == 3 and len(det) == 1 and r.result['detour'] == 1 and calls[2][0][-1] == job[-1],
          f'(D2) _drive_job: 대체 경로 뒤 차선 한가운데 재실패는 [DETOUR] 아님 (DETOUR {len(det)}회, detour {r.result["detour"]})')


def test_review_d3_report_counts(wps, g):
    """stall_report.py:137-138 ('start_timeout'·'명령' 이 든 줄 수) 와 multi_report ('명령 ->'·[FAIL:·[DETOUR]·[OK]) 가
    relay policy 에서 live 와 같은 수를 센다."""
    job = ['r4_V3N4_S', 'r4_H2W6_J', 'r4_H2W6', 'r4_V2S4_J', 'r4_V2S4']
    mid = (wps['r4_H2W6'][0] + 1.0, wps['r4_H2W6'][1], math.pi, 0.0)
    pats = ('start_timeout', '명령', '명령 ->', '[FAIL', '[DETOUR]', '[OK]')
    diffs = []
    for res in ('start_timeout', 'stuck_at_goal', ('abort', 'idle_abort'), 'goal_timeout', 'abort'):
        cnt = []
        for mod in (M, LIVE):
            mod.RESEND_DELAY = 0.0
            _, _, out, _ = drive_job_harness(mod, [(res, 0), (res, 0), ('success', 4)], job, [mid], 'relay', wps)
            cnt.append(tuple(sum(1 for x in out if p in x) for p in pats))
        if cnt[0] != cnt[1]:
            diffs.append((res, cnt))
    # drive_route 자체의 start_timeout 감지 줄
    for mod in (M, LIVE):
        r = T.mk_robot(mod, 1)
        out = logs_into(mod)
        mod.drive_route(r, r.next_seq(), ['r4_H2W6'], 0.2, 5.0, lambda n: None)
        cnt_st = sum(1 for x in out if 'start_timeout' in x or '명령' in x)
        if mod is M:
            st_m = cnt_st
        else:
            st_l = cnt_st
    M.log = LIVE.log = T.NEW.log
    check(not diffs and st_m == st_l, f'(D3) relay: 보고 스크립트가 세는 줄 수가 live 와 같다 {diffs[:2]} drive_route {st_m}/{st_l}')
    _, _, out, _ = drive_job_harness(M, [('start_timeout', 0), ('success', 4)], job, [mid], 'field', wps)
    wd = [x for x in out if '[WATCHDOG:' in x]
    check(wd and not any('start_timeout' in x or '명령' in x for x in wd),
          f'(D3) [WATCHDOG:*] 줄에는 start_timeout·명령 문자열이 없다 ({wd[:1]})')


def test_review_d4_side_actions():
    # (a) 단위: done_evt 가 서 있으면 시간 기준 부가 동작 (pause_after_send) 을 쏘지 않고 끝낸다
    fired = []
    saved = M.op_pause, M.log
    M.op_pause = lambda robot, dur, why, ev: fired.append(why)
    out = logs_into(M)
    try:
        r = T.mk_robot(M, 1)
        step = {'pause_after_send': 0.05, 'pause_dur': 1}
        ev, done = threading.Event(), threading.Event()
        done.set()
        import time as _t
        t0 = _t.time()
        M._route_side_actions(r, 1, step, ev, _t.time() - 1.0, done_evt=done)
        dt = _t.time() - t0
        check(not fired and dt < 1.0 and any('side_actions_not_fired' in x and 'field 재전송' in x for x in out),
              f'(D4) done_evt 선 뒤: pause_after_send 안 쏨, 곧바로 끝 ({dt:.2f}s) + not_fired 로그')
        out.clear()
        t_end = _t.time() + 2.0
        th = threading.Thread(target=M._route_side_actions, args=(r, 1, step, ev, _t.time() - 1.0), daemon=True)
        th.start()
        while _t.time() < t_end and not fired:
            _t.sleep(0.05)
        _t.sleep(0.2)
        ev.set()
        check(fired == ['after_send'], f'(D4) done_evt 없음 (relay·재전송 안 하는 단계) → 예전처럼 쏜다 {fired}')
    finally:
        M.op_pause, M.log = saved
    # (b) 시나리오: field 재전송 때만 done_evt 를 세운다
    gs, _ = M.build_lane_graph([['A0', 'A2', 'A4', 'B4']], SYN)
    for k, v in SYN.items():
        FFS.WAYPOINTS[k] = v
    M.LANE_GRAPH.clear(); M.LANE_GRAPH.update(gs)
    st = {'step': 'route', 'names': ['A0', 'A2', 'A4', 'B4'], 'pause_after_send': 30}
    res = {}
    for pol, steps, results in (('field', [st], ['abort', 'success']), ('field', [dict(st, expect='any')], ['abort'] * 3 + ['success']),
                                ('relay', [st], ['abort'] * 3 + ['success'])):
        M.REROUTE_POLICY, M.RESEND_DELAY = pol, 1.0
        me = SBot(1, lambda t: (1.0, 0.0, 0.0, t))
        try:
            rec, caps = run_engine_cap(M, steps, me, results)
        finally:
            M.REROUTE_POLICY, M.RESEND_DELAY = 'relay', 2.0
        res[(pol, steps[0].get('expect', 'success'))] = (len(caps), [c[1].is_set() for c in caps], len(routes_of(rec)))
    M.LANE_GRAPH.clear()
    for k in SYN:
        FFS.WAYPOINTS.pop(k, None)
    check(res[('field', 'success')] == (1, [True], 2), f'(D4) field 재전송: 부가 동작은 첫 전송에 1번, 재전송 시작 때 닫힘 {res[("field", "success")]}')
    check(res[('field', 'any')] == (1, [False], 1) and res[('relay', 'success')] == (1, [False], 1),
          f'(D4) 재전송 안 하는 단계·relay: done_evt 안 섬 (예전 그대로) {res[("field", "any")]} {res[("relay", "success")]}')


def test_review_d5_exact():
    # 0 m 별명 간선에서 방향이 갈리는 경우: 예전 상태 (노드, 직전 노드) 는 먼저 온 쪽만 남겨 꺾임 cost 를 더 냈다
    wps = {'S': (-1.0, -1.0, 0.0), 'W': (-1.0, 0.0, 0.0), 'Q': (0.0, -1.0, 0.0), 'A': (0.0, 0.0, 0.0),
           'A2': (0.0, 0.0, 0.0), 'G': (0.0, 1.0, 0.0)}
    g = {'S': {'W': 1.0, 'Q': 1.1}, 'W': {'A': 1.0}, 'Q': {'A': 1.0}, 'A': {'A2': 0.0}, 'A2': {'G': 1.0}}
    p = M.lane_shortest_path(g, wps, 'S', 'G')
    c = M.lane_path_cost(g, wps, p)
    c_alt = M.lane_path_cost(g, wps, ['S', 'W', 'A', 'A2', 'G'])
    check(p == ['S', 'Q', 'A', 'A2', 'G'] and c < c_alt,
          f'(D5) 0 m 별명 뒤 방향: S>Q>A>A2>G (꺾임 1번, {c:.3f}) 를 고른다 — S>W>A>A2>G ({c_alt:.3f}) 아님 ({p})')
    # 무작위 작은 graph: Dijkstra cost == 모든 단순 경로 최소 (전수)
    import random
    rnd = random.Random(1008)
    bad = n = 0
    for trial in range(150):
        pts = {f'N{i}': (float(rnd.randint(0, 3)), float(rnd.randint(0, 3)), 0.0) for i in range(7)}
        names = sorted(pts)
        gg = {a: {} for a in names}
        for a in names:
            for b in names:
                if a != b and rnd.random() < 0.3:
                    gg[a][b] = M.dist(pts[a], pts[b])
        for s0 in names[:3]:
            for t0 in names[-3:]:
                if s0 == t0:
                    continue
                best = [None]

                def dfs(path):
                    x = path[-1]
                    if x == t0:
                        cc = M.lane_path_cost(gg, pts, path)
                        if best[0] is None or cc < best[0]:
                            best[0] = cc
                        return
                    for y in gg[x]:
                        if y not in path:
                            dfs(path + [y])
                dfs([s0])
                pp = M.lane_shortest_path(gg, pts, s0, t0)
                n += 1
                cp = M.lane_path_cost(gg, pts, pp) if pp else None
                if (best[0] is None) != (pp is None) or (pp and cp > best[0] + 1e-9):
                    bad += 1
    check(n > 300 and bad == 0, f'(D5) 무작위 graph {n}쌍: Dijkstra cost ≤ 단순 경로 전수 최소 (어긋남 {bad})')


def test_review_d6_lane_edge():
    ok = M._parse_lane_edges(['A>B', 'C > D:2.5'])
    check(ok == [('A', 'B'), ('C', 'D', 2.5)], f'(D6) --lane-edge 해석 {ok}')
    errs = 0
    for bad in ('AB', 'A>B>C', 'A>B:x', '>B', 'A>A', 'A>B:-1', 'A>B:nan'):
        try:
            M._parse_lane_edges([bad])
        except ValueError:
            errs += 1
    check(errs == 7, f'(D6) 잘못된 --lane-edge 7가지 모두 ValueError ({errs}/7)')
    saved = sys.argv
    sys.argv = ['x', '--robots', '/nonexistent_q60/robots.json', '--reroute-policy', 'field', '--lane-edge', 'AB']
    M.log = lambda m: None
    try:
        M.main()
        got = 'ran'
    except SystemExit as e:
        got = f'exit {e.code}'
    except FileNotFoundError:
        got = 'robots 파일까지 감 (형식 검사 없음)'
    finally:
        sys.argv = saved
    check(got == 'exit 2', f'(D6) main: 형식 틀린 --lane-edge 는 robots·스레드 전에 argparse 오류 ({got})')
    M.WAYPOINTS.clear(); M.WAYPOINTS.update(SYN)
    try:
        M._build_field_graph({1: SYN_ROUTE}, None, ['A0>NOPE'])
        got = 'built'
    except ValueError as e:
        got = str(e)
    check('NOPE' in got, f'(D6) 모르는 waypoint 이름은 ValueError (예전: 조용히 버림) — {got}')
    src = open(STAGED_PATH, encoding='utf-8').read().split('def main():')[1]
    i_g, i_start = src.find('_build_field_graph(routes'), src.find('r.start()')
    check(0 < i_g < i_start, '(D6) main: field graph 는 로봇 start() 전에 만든다 (오류면 FATAL return 2)')
    M.REROUTE_POLICY = 'relay'
    M.log = T.NEW.log


def test_review_d7_via_counts():
    # 리뷰 D7 반박 근거: relay 의 우회 waypoint 도 이름 있는 노드라 drive_route 의 on_pass 를 부른다 (result['ok'] += 1)
    M.WAYPOINTS.clear(); M.WAYPOINTS.update(SYN)
    tags = [t for *_, t in M.refine_waypoints(['B2', 'A2', 'A4'])]
    check(tags[0] == 'B2', f'(D7) relay via 도 tag 가 있는 노드 → on_pass → ok 에 셈 (field 대체 경로 노드와 같은 규칙) {tags}')


def test_argparse():
    for argv, want in (([], 'relay'), (['--reroute-policy', 'field'], 'field'), (['--reroute-policy', 'relay'], 'relay')):
        saved = sys.argv
        sys.argv = ['fleet_relay_server.py', '--robots', '/nonexistent_q60/robots.json'] + argv
        M.REROUTE_POLICY = 'unset'
        M.log = lambda m: None
        try:
            M.main()
            got = 'ran'
        except FileNotFoundError:
            got = M.REROUTE_POLICY
        except SystemExit as e:
            got = f'exit {e.code}'
        finally:
            sys.argv = saved
        check(got == want, f'(10) argparse {argv or "(없음)"} → {got}')
    saved = sys.argv
    sys.argv = ['x', '--robots', '/nonexistent_q60/robots.json', '--reroute-policy', 'same']
    try:
        M.main()
        got = 'ran'
    except SystemExit as e:
        got = f'exit {e.code}'
    except FileNotFoundError:
        got = 'parsed'
    finally:
        sys.argv = saved
    check(got == 'exit 2', f'(10) argparse 모르는 policy 는 거부 ({got})')
    M.REROUTE_POLICY = 'relay'
    src = open(STAGED_PATH, encoding='utf-8').read()
    check("default='relay'" in src.split("'--reroute-policy'")[1][:200], '(10) --reroute-policy 기본 relay (소스)')


if __name__ == '__main__':
    test_graph_synthetic()
    wps, routes, g = test_graph_plan()
    test_dijkstra_one_way(wps, routes, g)
    test_penalty_once(wps, routes, g)
    test_goal_and_robot_blind(wps, routes, g)
    test_drive_job(wps, routes, g)
    test_watchdog_tags(wps, g)
    test_scenario()
    test_argparse()
    test_review_d1_expect_any()
    test_review_d2_dropped_hops(wps, routes, g)
    test_review_d3_report_counts(wps, g)
    test_review_d4_side_actions()
    test_review_d5_exact()
    test_review_d6_lane_edge()
    test_review_d7_via_counts()
    print(f'\n{sum(RES)}/{len(RES)} PASS  (staged {STAGED_PATH})')
    sys.exit(0 if all(RES) else 1)
