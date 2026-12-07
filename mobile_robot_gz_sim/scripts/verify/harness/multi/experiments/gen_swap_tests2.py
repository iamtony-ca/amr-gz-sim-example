#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-06 D26-G] 2대 goal 맞바꿈 시험 2판 — 하네스를 현장에 맞춘 시나리오 JSON + 계획 파일 생성.

gen_swap_tests.py (1판) 와 장소·간격·로봇 배치는 같다. 바뀐 것 (GOAL_SWAP_RUNS_ANALYSIS_1006.md '하네스 문제'):
  G-1 ACS 같은 goal 재전송: RESEND=6 회 loop → **시간 기반 무한 재전송** (loop sec=판 길이, until=success).
      abort·start_timeout 뒤 relay 가 reset + 2 s, 시나리오 sleep 2 s 뒤 같은 노선을 다시 보낸다 (ACS 실제 간격은 미확인,
      사용자 답 Q4 "곧바로"). success 뒤에는 다시 보내지 않는다 (명령 단위 재시도 카운트가 리셋되지 않게).
      시나리오 끝에 판 길이만큼 sleep — 시나리오가 끝나도 relay 가 이웃 정보를 계속 보낸다 (1판은 3 분 만에 relay 종료).
  G-2 ② 한 대만 주행: r2 가 먼저 G_A 로 **주행해 와서** 선다 (현장에서 G_A 의 로봇은 주행해 온 로봇 → phase 4).
      r1 이 G_A 로 오다가 G_B 근처 (0.3 m) 에 오거나 1 m 이상 움직인 뒤 8 s 서 있으면, r2 는 **r1 이 서 있는 자리**
      (pin_wp) 를 goal 로 받는다 → 서로가 서로의 goal 을 점유. 240 s 안에 안 되면 scenario_invalid (판 무효).
  G-0 이웃 phase 는 relay 의 --phase-map field (READY = 3 MOVING, 현장 DrivingControl 과 같게) 로 보낸다.

[주의] 새 시나리오 키 (loop sec/until, wait_pose still_sec/on_timeout, pin_wp) 와 --phase-map 은
  verify/staged_1006/fleet_relay_server.py 에만 있다. launch_multi.sh 는 verify/fleet_relay_server.py 를 고정 경로로 띄우므로
  **staged relay 를 원본 자리에 적용한 뒤에만** 이 계획들을 돌린다 (옛 relay 면 --phase-map 인자 오류로 relay 가 안 뜬다).

    python3 gen_swap_tests2.py            # scenarios/swap2_*.json, plans/op_swap2_*.txt 생성 (이미 있고 내용이 다르면 덮어쓰지 않고 실패)
    python3 gen_swap_tests2.py --check    # 쓰지 않고 지도 점검·목록만
"""
import json
import os
import sys

sys.dont_write_bytecode = True    # gen_lane_corner import 때 experiments/__pycache__ 를 남기지 않는다

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '../../../../../..'))   # .../amr-gz-sim-example
Y = 0.4                   # 같은 차선
MIN = 8                   # 판 길이 (분)
BUDGET = MIN * 60         # 재전송 시간 예산 (s) — 판 끝까지
V2OFF = '@REPO@/mobile_robot_gz_sim/scripts/verify/amhs_tests/fleet_decision_v2off_1006.yaml'
HEAD = ('#env SIM_BT_THROUGH_POSES=moduler33_wo_agent_layer_replan_in_pause_timeout_pub_goals_rmv_goal_in_recovery_pause_hold_op_pause_gate.xml\n')
MAP_YAML = '@REPO@/mobile_robot_gz_sim/maps/net_grid34.yaml'
MASK_YAML = '@REPO@/mobile_robot_gz_sim/maps/net_grid34_keepout.yaml'
MAP = f'{MAP_YAML}+{MASK_YAML} world:grid34 -'
TAIL = f'--stuck-at-goal-sec 90 --map-yaml {MAP_YAML} --no-blocked-report --phase-map field --neighbor-info field --resend-delay 1.0'


def resend(names):
    """G-1: ACS 같은 goal 재전송 — 판 끝까지, success 면 멈춤."""
    return {'step': 'loop', 'sec': BUDGET, 'until': 'success', 'steps': [
        {'step': 'route', 'names': names, 'expect': 'any', 'goal_timeout': 300},
        {'step': 'sleep', 'sec': 0}]}     # [10-06 Q22] 재명령은 1 s 이내 — relay --resend-delay 1.0 (reset 뒤 대기) 만


HOLD = {'step': 'sleep', 'sec': BUDGET}      # relay 가 판 끝까지 살아 있게


def case1(d, inter=False):
    """① 둘 다 READY: 서로의 자리를 마지막 goal (inter=True 면 첫 goal, 마지막은 그 너머 1.5 m) 로 동시에 받는다."""
    x1, x2 = -10.5 - d / 2, -10.5 + d / 2
    wps = {'P1': (x1, Y, 0), 'P2': (x2, Y, 180), 'P1b': (x1 - 1.5, Y, 180), 'P2b': (x2 + 1.5, Y, 0)}
    r1 = ['P2', 'P2b'] if inter else ['P2']
    r2 = ['P1', 'P1b'] if inter else ['P1']
    sc = {'1': [{'step': 'mark', 'name': 'r1_up'}, {'step': 'wait_ready', 'name': 'r2_up', 'timeout': 120}, resend(r1), HOLD],
          '2': [{'step': 'mark', 'name': 'r2_up'}, {'step': 'wait_ready', 'name': 'r1_up', 'timeout': 120}, resend(r2), HOLD]}
    robots = [(1, x1, Y, 0), (2, x2, Y, 180)]
    return robots, wps, sc


def case2(dgb):
    """② 한 대만 주행 (G-2 수정): r2 는 0.8 m 뒤에서 G_A 로 주행해 와서 선다 (phase 4). 그 뒤 r1 이 멀리서 G_A 로 출발,
    G_B (G_A 에서 dgb 앞) 에 오거나 도중에 서 버리면, r2 가 r1 의 지금 자리를 goal 로 받는다."""
    ga = (-9.6, Y)
    gb = (ga[0] - dgb, Y)
    start1 = (-15.0, Y)
    start2 = (ga[0] + 0.8, Y)
    wps = {'GA': (ga[0], Y, 0), 'GA2': (ga[0], Y, 180), 'GB': (gb[0], Y, 180)}
    sc = {'1': [{'step': 'wait_ready', 'name': 'r2_at_GA', 'timeout': 180, 'on_timeout': 'invalid'},
                resend(['GA']), HOLD],
          '2': [{'step': 'loop', 'sec': 120, 'until': 'success', 'on_timeout': 'invalid', 'steps': [
                    {'step': 'route', 'names': ['GA2'], 'expect': 'any', 'goal_timeout': 120},
                    {'step': 'sleep', 'sec': 2}]},
                {'step': 'mark', 'name': 'r2_at_GA'},
                {'step': 'wait_pose', 'robot': '1', 'x': gb[0], 'y': gb[1], 'r': 0.3,
                 'still_sec': 8, 'still_m': 0.05, 'still_after_m': 0.4, 'timeout': 240, 'on_timeout': 'invalid'},
                {'step': 'pin_wp', 'name': 'SW1', 'robot': '1', 'yaw': 180},
                resend(['SW1']), HOLD]}
    robots = [(1, start1[0], Y, 0), (2, start2[0], Y, 180)]
    return robots, wps, sc


def case3(d):
    """③ 둘 다 주행: 서로의 출발 자리를 마지막 goal 로 동시에 받고 둘 다 출발한다 (노선 길이 > READY 3 m)."""
    return case1(d)


CASES = []
for d in (1.2, 1.8, 2.6):
    CASES.append((f'c1_ready_d{int(round(d * 10)):02d}', case1(d), 'v1', f'① 둘 다 READY, 마지막 goal 맞바꿈, 중심 간격 {d} m'))
CASES.append(('c1i_ready_d18', case1(1.8, inter=True), 'v1', '① 둘 다 READY, 중간 goal 맞바꿈 (마지막 goal 은 그 너머 1.5 m), 1.8 m'))
for g in (2.4, 3.0):
    CASES.append((f'c2_one_g{int(round(g * 10)):02d}', case2(g), 'v1',
                  f'② 한 대만 주행 (G-2 수정: r2 주행해 와서 G_A 정지, r1 이 G_B {g} m 앞 도달 또는 정지 때 r2 goal = r1 자리)'))
for d in (3.2, 3.8, 4.5):
    CASES.append((f'c3_both_d{int(round(d * 10)):02d}', case3(d), 'v1', f'③ 둘 다 주행, 마지막 goal 맞바꿈, 출발 간격 {d} m'))
for name, spec, desc in (('v2off_c1_d18', case1(1.8), '① 1.8 m'), ('v2off_c3_d38', case3(3.8), '③ 3.8 m')):
    CASES.append((name, spec, 'v1@' + V2OFF, f'[v2 끔] {desc}'))


def build():
    """[(이름, 시나리오 dict, 계획 문자열, 지점 dict)]"""
    out = []
    for name, (robots, wps, sc), pol, desc in CASES:
        js = {'_설명': f'[10-06 D26-G goal 맞바꿈 2판] {desc}', 'robots': sc}
        rob = ' '.join(f'--robot {m}:{x:g}:{y:g}:{yaw}' for m, x, y, yaw in robots)
        wpa = ' '.join(f'--wp {k}:{v[0]:.3f}:{v[1]:.3f}:{v[2]}' for k, v in wps.items())
        line = (f'@RUNS@/swap2_{name} {MIN} {pol} {MAP} -- {rob} -- {wpa} '
                f'--scenario @REPO@/mobile_robot_gz_sim/scripts/verify/harness/multi/experiments/scenarios/swap2_{name}.json {TAIL}')
        plan = (f'# [10-06 D26-G] 2대 goal 맞바꿈 시험 2판 — {desc} (gen_swap_tests2.py, 교차로 흐름제어 끔, '
                f'ACS 같은 goal 시간 기반 재전송 {BUDGET} s·success 까지, 이웃 phase 현장 매핑)\n'
                '# [주의] verify/staged_1006/fleet_relay_server.py 를 verify/fleet_relay_server.py 자리에 적용한 뒤에만 돌린다\n'
                + HEAD + line + '\n')
        pts = {f'wp:{k}': (v[0], v[1]) for k, v in wps.items()}
        pts.update({f'spawn:r{m}': (x, y) for m, x, y, _ in robots})
        out.append((name, js, plan, pts))
    return out


def _write_new(path, text):
    """새 파일만 쓴다. 이미 있으면 내용이 같을 때만 넘어가고, 다르면 실패 (기존 계획·시나리오를 덮어쓰지 않는다)."""
    if os.path.exists(path):
        if open(path, encoding='utf-8').read() == text:
            return 'same'
        raise SystemExit(f'이미 있고 내용이 다르다 — 덮어쓰지 않음: {path}')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return 'new'


def main():
    check_only = '--check' in sys.argv[1:]
    sys.path.insert(0, HERE)
    from gen_lane_corner import map_check          # noqa: E402  (지도 점검은 gen_lane_corner 것 그대로)
    items = build()
    bad_all = []
    for name, js, plan, pts in items:
        for y in (MAP_YAML, MASK_YAML):
            bad = map_check(pts, y.replace('@REPO@', REPO))
            if bad:
                bad_all.append((name, os.path.basename(y), bad))
    print('지도 점검 (반경 0.35 m 점유 칸, 지도+keepout):', bad_all if bad_all else '모두 빔')
    if bad_all:
        raise SystemExit(1)
    if check_only:
        print(' '.join(f'op_swap2_{n}' for n, *_ in items))
        return
    for name, js, plan, _ in items:
        a = _write_new(os.path.join(HERE, 'scenarios', f'swap2_{name}.json'), json.dumps(js, ensure_ascii=False, indent=1))
        b = _write_new(os.path.join(HERE, 'plans', f'op_swap2_{name}.txt'), plan)
        print(f'op_swap2_{name}: scenario {a}, plan {b}')
    print(' '.join(f'op_swap2_{n}' for n, *_ in items))


if __name__ == '__main__':
    main()
