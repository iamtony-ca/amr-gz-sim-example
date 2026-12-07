#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-06] 2대 goal 맞바꿈 (서로가 서로의 goal 을 점유) 시험 — 시나리오 JSON + 계획 파일 생성.

사용자 (10-06): "5대 확인 판이 끝나면, 2대에 대해서 sim에서 돌려서 서로 가 서로의 goal을 점유할 경우 어떻게 처리할지 정하자."
분석: verify/GOAL_SWAP_BY_STATE_1006.md (경우 ① 둘 다 READY, ② 한 대만 주행, ③ 둘 다 주행).

장소: grid34 가운데 H2 통로 (x −12.1 ~ −8.9 사이 3.2 m 구간, 양쪽 교차로). 두 로봇은 같은 차선 (y = +0.4) 에서 마주 본다.
교차로 흐름제어 (ACS 흉내) 는 끈다 — fleet 처리만 본다. 대신 abort 뒤 ACS 가 같은 goal 을 다시 보내는 것 (Q4) 은
시나리오의 route 를 loop 로 되풀이해 흉내 낸다 (expect any → 실패해도 다음 회차에 같은 노선).

    python3 gen_swap_tests.py            # scenarios/swap_*.json, plans/op_swap_*.txt 생성, 목록 출력
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
Y = 0.4                   # 같은 차선
RESEND = 6                # ACS 같은 goal 재전송 흉내 (route 되풀이 횟수)
MIN = 8                   # 판 길이 (분)
V2OFF = '@REPO@/mobile_robot_gz_sim/scripts/verify/amhs_tests/fleet_decision_v2off_1006.yaml'
OLDSLOW = '@REPO@/mobile_robot_gz_sim/scripts/verify/amhs_tests/fleet_decision_oldslow.yaml'
HEAD = ('#env SIM_BT_THROUGH_POSES=moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml\n')
MAP = ('@REPO@/mobile_robot_gz_sim/maps/net_grid34.yaml+@REPO@/mobile_robot_gz_sim/maps/net_grid34_keepout.yaml world:grid34 -')
TAIL = ('--stuck-at-goal-sec 90 --map-yaml @REPO@/mobile_robot_gz_sim/maps/net_grid34.yaml --no-blocked-report')


def route_loop(names):
    return [{'step': 'loop', 'count': RESEND, 'steps': [
        {'step': 'route', 'names': names, 'expect': 'any', 'goal_timeout': 300},
        {'step': 'sleep', 'sec': 2}]}]


def case1(d, inter=False):
    """① 둘 다 READY: 서로의 자리를 마지막 goal (inter=True 면 첫 goal, 마지막은 그 너머 1.5 m) 로 동시에 받는다."""
    x1, x2 = -10.5 - d / 2, -10.5 + d / 2
    wps = {'P1': (x1, Y, 0), 'P2': (x2, Y, 180), 'P1b': (x1 - 1.5, Y, 180), 'P2b': (x2 + 1.5, Y, 0)}
    r1 = ['P2', 'P2b'] if inter else ['P2']
    r2 = ['P1', 'P1b'] if inter else ['P1']
    sc = {'1': [{'step': 'mark', 'name': 'r1_up'}, {'step': 'wait_ready', 'name': 'r2_up', 'timeout': 120}] + route_loop(r1),
          '2': [{'step': 'mark', 'name': 'r2_up'}, {'step': 'wait_ready', 'name': 'r1_up', 'timeout': 120}] + route_loop(r2)}
    robots = [(1, x1, Y, 0), (2, x2, Y, 180)]
    return robots, wps, sc


def case2(dgb):
    """② 한 대만 주행: r2 는 G_A 에 서 있다. r1 이 멀리서 G_A 로 오다가 G_B (G_A 에서 dgb 앞) 를 지날 때 r2 가 G_B 명령을 받는다."""
    ga = (-9.6, Y)
    gb = (ga[0] - dgb, Y)
    start = (-15.0, Y)
    wps = {'GA': (ga[0], Y, 0), 'GB': (gb[0], Y, 180)}
    sc = {'1': route_loop(['GA']),
          '2': [{'step': 'wait_pose', 'robot': '1', 'x': gb[0], 'y': gb[1], 'r': 0.3, 'timeout': 120}] + route_loop(['GB'])}
    robots = [(1, start[0], Y, 0), (2, ga[0], Y, 180)]
    return robots, wps, sc


def case3(d):
    """③ 둘 다 주행: 서로의 출발 자리를 마지막 goal 로 동시에 받고 둘 다 출발한다 (노선 길이 > READY 3 m)."""
    return case1(d)


CASES = []
for d in (1.2, 1.8, 2.6):
    CASES.append((f'c1_ready_d{int(d * 10):02d}', case1(d), 'v1', f'① 둘 다 READY, 마지막 goal 맞바꿈, 중심 간격 {d} m'))
CASES.append(('c1i_ready_d18', case1(1.8, inter=True), 'v1', '① 둘 다 READY, 중간 goal 맞바꿈 (마지막 goal 은 그 너머 1.5 m), 1.8 m'))
for g in (2.4, 3.0):
    CASES.append((f'c2_one_g{int(g * 10):02d}', case2(g), 'v1', f'② 한 대만 주행, r2 의 goal G_B 가 r2 앞 {g} m (r1 이 지날 때 명령)'))
for d in (3.2, 3.8, 4.5):
    CASES.append((f'c3_both_d{int(d * 10):02d}', case3(d), 'v1', f'③ 둘 다 주행, 마지막 goal 맞바꿈, 출발 간격 {d} m'))
# A/B: 예전 감속 대기 정지 (hit 0.9 / body 1.2, M-8 1.5) — sim 사본 설정
for name, spec, desc in (('ab_old_c1_d18', case1(1.8), '① 1.8 m'), ('ab_old_c2_g24', case2(2.4), '② 2.4 m'),
                         ('ab_old_c3_d38', case3(3.8), '③ 3.8 m')):
    CASES.append((name, spec, 'v1@' + OLDSLOW, f'[A/B 예전 감속 대기 0.9/1.2] {desc}'))
for name, spec, desc in (('v2off_c1_d18', case1(1.8), '① 1.8 m'), ('v2off_c3_d38', case3(3.8), '③ 3.8 m')):
    CASES.append((name, spec, 'v1@' + V2OFF, f'[v2 끔] {desc}'))


def main():
    os.makedirs(os.path.join(HERE, 'scenarios'), exist_ok=True)
    plans = []
    for name, (robots, wps, sc), pol, desc in CASES:
        js = {'_설명': f'[10-06 goal 맞바꿈] {desc}', 'robots': sc}
        jp = os.path.join(HERE, 'scenarios', f'swap_{name}.json')
        json.dump(js, open(jp, 'w'), ensure_ascii=False, indent=1)
        rob = ' '.join(f'--robot {m}:{x}:{y}:{yaw}' for m, x, y, yaw in robots)
        wpa = ' '.join(f'--wp {k}:{v[0]:.3f}:{v[1]:.3f}:{v[2]}' for k, v in wps.items())
        line = (f'@RUNS@/swap_{name} {MIN} {pol} {MAP} -- {rob} -- {wpa} '
                f'--scenario @REPO@/mobile_robot_gz_sim/scripts/verify/harness/multi/experiments/scenarios/swap_{name}.json {TAIL}')
        pp = os.path.join(HERE, 'plans', f'op_swap_{name}.txt')
        open(pp, 'w').write(f'# [10-06] 2대 goal 맞바꿈 시험 — {desc} (gen_swap_tests.py, 교차로 흐름제어 끔, ACS 같은 goal 재전송 {RESEND}회 흉내)\n'
                            + HEAD + line + '\n')
        plans.append(f'op_swap_{name}')
    print(' '.join(plans))


if __name__ == '__main__':
    main()
