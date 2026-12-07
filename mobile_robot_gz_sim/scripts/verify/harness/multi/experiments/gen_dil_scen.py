#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[sw68 dil E1 12-01] dilation A/B S1 (E1 강제 만남) 시나리오 JSON 생성기 — 설계 PRIV history/footprint_064/sw68/dil_ab/DESIGN_final.md 2장 S1 + M2·M3.

r2 가 V4N (-2.60, 3.10) 에 서 있고, r1 이 옆 차선 V4S_J 모퉁이를 도는 중 (yaw -10..-55, 표의 r1 자리) 에 r2 에 다음 노선을 준다.
r2 의 첫 planner 호출 (V4N_S, 4 cm 앞) 이 r1 경로 튜브 paint 에 시작 칸이 덮이면 "Start occupied" (E1, sw68f30 02:48:51).
  - 한 시행 = r1: mark r1_h1e2_k → wait_ready r2_v4n_k → 고리 두 작업 (H1E2_S..H2W2 | H2W2..H1E2),
              r2: mark r2_v4n_k → wait_ready r1_h1e2_k → wait_pose robot 1 (표 k) r → 고리 두 작업 (V4N_S..H1W2 | H1W2..V4N).
    relay 는 mark 를 지우지 않으므로 시행마다 이름이 다르다 (펼친 mark).
  - [sw68 dil E1 12-01] 고리를 두 route 단계로 나눈다 (사용자 D16 10-03: 현장 작업은 출발 = 끝 자리가 없다, relay split_loop_jobs).
    한 단계로 두면 마지막 goal 이 출발 자리 (V4N_S↔V4N, H1E2_S↔H1E2 0 m 별명) 라 E1 recovery 가 goal 을 지우거나 field 재전송·
    stuck_at_goal 이 나면 그 자리에서 곧바로 SUCCEEDED → 시행이 안 돈 채 다음 mark. 나눈 자리는 sw68f30 relay '[D16]' 줄과 같다:
    r2 E1 다리 = V4N_S>H1W_J>H1W>H1W2 (sw68f30 seq=84 와 바이트 같음), r1 = H1E2_S..H2W2 | H2W2..H1E2.
  - 표 자리 6 개를 두 번 돈다 (M2, 12 시행). r = 0.06 (M2). wait_pose 에 on_timeout 없음 — 못 맞추면 timeout 뒤 그냥 출발 (시행 하나 잃음).
  - 고리 노선에 expect 를 적지 않는다 (M3): expect success (생략) 라야 --reroute-policy field 의 재전송이 현장처럼 돈다.
    E1 은 r2.log 에서 읽으므로 expect 가 필요 없다.
  - 시행 단계에 "trial"·"table_yaw" 키를 붙인다 (relay 는 모르는 키를 무시하고 step start 줄에 JSON 그대로 찍는다 → e1_trials.py 가 읽는다).
  - 끝에 mark *_done + sleep (판 끝까지 relay 유지 — 시나리오가 끝나면 relay 가 종료돼 이웃 정보가 끊긴다, gen_swap_tests2 G-1 과 같은 이유).
[주의] relay 의 r1 자세는 ONLINE (약 1 Hz, 위치추정 값) 이다. r1 은 모퉁이에서 약 0.2 m/s 라 표본 사이 약 0.2 m 를 간다 →
  r = 0.06 이면 지나가도 원 안 표본이 없을 수 있다 (sw68f30 r1.log ROS_ONLINE 로 어림: 표 자리마다 20 번 중 8–14 번만 맞음,
  r 0.10 → 15–20, r 0.12 → 19–20). 놓친 시행은 wait_pose timeout (60 s) 뒤 r1 이 멀리 간 다음 출발한다. 판 전에 --r 를 정할 것 (README).

    python3 gen_dil_scen.py                         # Isaac 표 → scenarios/dil_e1_v4n12.json
    python3 gen_dil_scen.py --table gz              # gz shakedown 표 → scenarios/dil_e1_v4n12_gz.json
    python3 gen_dil_scen.py --table=-10:-3.79:3.63,-19:-3.72:3.62,... --out scenarios/dil_e1_v4n12.json --force   # 재보정 (e1_trials.py 가 줄을 찍는다)
    python3 gen_dil_scen.py --check [...]           # 쓰지 않고 단계 수·표만
이미 있는 파일과 내용이 다르면 --force 없이는 덮어쓰지 않는다.
"""
import argparse
import json
import os
import re
import sys

sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
TAG = '[sw68 dil E1 12-01]'
# 표 = (표 yaw, r1 x, r1 y). DESIGN_final 2장 S1 (r1 truth, sw68f30 Isaac / sw68f gz poses.log 모퉁이 궤적)
TABLES = {
    'isaac': [(-10, -3.784, 3.634), (-19, -3.724, 3.620), (-28, -3.663, 3.592),
              (-37, -3.602, 3.556), (-46, -3.545, 3.505), (-55, -3.496, 3.440)],
    'gz': [(-10, -3.812, 3.663), (-20, -3.731, 3.644), (-30, -3.649, 3.611),
           (-40, -3.599, 3.565), (-50, -3.558, 3.526), (-60, -3.500, 3.449)],
}
DEFAULT_OUT = {'isaac': 'scenarios/dil_e1_v4n12.json', 'gz': 'scenarios/dil_e1_v4n12_gz.json'}
R1_INIT = ['r1_H2W2', 'r1_V1N_J', 'r1_V1N', 'r1_H1E_J', 'r1_H1E', 'r1_H1E2']   # [sw68 dil E1 12-01] 출발 노드 r1_H2W2 앞에 (sw68f30 --route 와 같게)
# [sw68 dil E1 12-01] 고리 = 두 작업 (D16). 앞 작업 끝 = 뒤 작업 첫 이름 (sw68f30 [D16] 줄과 같은 모양: 뒤 작업은 지금 자리부터)
R1_LEGS = [['r1_H1E2_S', 'r1_V4S_J', 'r1_V4S', 'r1_H2W_J', 'r1_H2W', 'r1_H2W2'],
           ['r1_H2W2', 'r1_V1N_J', 'r1_V1N', 'r1_H1E_J', 'r1_H1E', 'r1_H1E2']]
R2_INIT = ['r2_H1W2', 'r2_V1S_J', 'r2_V1S', 'r2_H2E_J', 'r2_H2E', 'r2_H2E2', 'r2_V4N_J', 'r2_V4N']   # [sw68 dil E1 12-01] 출발 노드 r2_H1W2 앞에 — gz 점검 판 (dil_e1_gz_n2_A) 에서 빼면 첫 작업이 V1S_J→V1S static 'no valid path' 22 회 (3 분)
R2_LEGS = [['r2_V4N_S', 'r2_H1W_J', 'r2_H1W', 'r2_H1W2'],
           ['r2_H1W2', 'r2_V1S_J', 'r2_V1S', 'r2_H2E_J', 'r2_H2E', 'r2_H2E2', 'r2_V4N_J', 'r2_V4N']]
REF_PLAN = 'plans/isf_scale_n2_sw68f30_cad_a_carto.txt'   # waypoint 이름 확인용 (--wp 목록이 같은 계획)


def parse_table(s):
    if s in TABLES:
        return s, list(TABLES[s])
    out = []
    for item in s.split(','):
        f = item.strip().split(':')
        if len(f) != 3:
            raise ValueError(f'--table 항목 {item!r}: 표yaw:x:y 꼴이 아니다')
        out.append((float(f[0]), float(f[1]), float(f[2])))
    if not out:
        raise ValueError('--table 이 비었다')
    return 'custom', out


def plan_wps(path):
    try:
        txt = open(path, encoding='utf-8').read()
    except OSError:
        return None
    return {n: (float(x), float(y)) for n, x, y in re.findall(r'--wp\s+([A-Za-z0-9_]+):([-\d.]+):([-\d.]+):', txt)}


def build(table_name, table, r, trials, wp_timeout, ready_timeout, goal_timeout, tail_sleep, argv):
    pts = [table[(k - 1) % len(table)] for k in range(1, trials + 1)]
    r1 = [{'step': 'route', 'names': list(R1_INIT)}]
    r2 = [{'step': 'route', 'names': list(R2_INIT)}]
    for k, (ty, x, y) in enumerate(pts, 1):
        r1 += [{'step': 'mark', 'name': f'r1_h1e2_{k}', 'trial': k},
               {'step': 'wait_ready', 'name': f'r2_v4n_{k}', 'timeout': ready_timeout, 'trial': k}]
        r1 += [{'step': 'route', 'names': list(leg), 'goal_timeout': goal_timeout, 'trial': k, 'leg': j}
               for j, leg in enumerate(R1_LEGS, 1)]
        r2 += [{'step': 'mark', 'name': f'r2_v4n_{k}', 'trial': k},
               {'step': 'wait_ready', 'name': f'r1_h1e2_{k}', 'timeout': ready_timeout, 'trial': k},
               {'step': 'wait_pose', 'robot': 1, 'x': x, 'y': y, 'r': r, 'timeout': wp_timeout,
                'trial': k, 'table_yaw': ty}]
        r2 += [{'step': 'route', 'names': list(leg), 'goal_timeout': goal_timeout, 'trial': k, 'leg': j}
               for j, leg in enumerate(R2_LEGS, 1)]
    r1 += [{'step': 'mark', 'name': 'r1_done'}, {'step': 'sleep', 'sec': tail_sleep}]
    r2 += [{'step': 'mark', 'name': 'r2_done'}, {'step': 'sleep', 'sec': tail_sleep}]
    return {
        '_설명': (f'{TAG} dilation A/B S1 E1 강제 만남 {trials} 시행 (표 {table_name}, r {r}). '
                f'r2 V4N 정지 중 r1 이 V4S_J 모퉁이 표 자리에 오면 r2 출발 → 첫 planner 호출 Start occupied 여부. '
                f'설계 PRIV history/footprint_064/sw68/dil_ab/DESIGN_final.md S1·M2·M3. 생성: gen_dil_scen.py'),
        '_gen': {'table': table_name, 'points': [list(p) for p in table], 'r': r, 'trials': trials,
                 'wait_pose_timeout': wp_timeout, 'wait_ready_timeout': ready_timeout, 'goal_timeout': goal_timeout,
                 'tail_sleep': tail_sleep, 'argv': argv},
        'robots': {'1': r1, '2': r2},
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--table', default='isaac', help="isaac | gz | 표yaw:x:y,... (재보정 — 음수로 시작하므로 --table=... 꼴로 준다)")
    ap.add_argument('--r', type=float, default=0.06, help='wait_pose 반경 (M2 0.06 — 위 [주의])')
    ap.add_argument('--trials', type=int, default=12)
    ap.add_argument('--wp-timeout', type=float, default=60.0)
    ap.add_argument('--ready-timeout', type=float, default=600.0)
    ap.add_argument('--goal-timeout', type=float, default=300.0)
    ap.add_argument('--tail-sleep', type=float, default=2400.0, help='끝 sleep (판 34 분보다 길게 — relay 유지)')
    ap.add_argument('--out', default=None, help='experiments/ 기준 상대 또는 절대 경로 (기본: isaac/gz 표별 이름)')
    ap.add_argument('--plan', default=REF_PLAN, help='waypoint 이름 확인용 계획 (experiments/ 기준)')
    ap.add_argument('--check', action='store_true', help='쓰지 않고 요약만')
    ap.add_argument('--force', action='store_true', help='내용이 다른 기존 파일을 덮어씀')
    a = ap.parse_args()
    try:
        tname, table = parse_table(a.table)
    except ValueError as e:
        print(f'오류: {e}'); return 2
    if a.trials < 1 or a.r <= 0:
        print('오류: --trials ≥ 1, --r > 0'); return 2
    out = a.out or DEFAULT_OUT.get(tname) or ('scenarios/dil_e1_custom.json' if a.check else None)
    if not out:
        print('오류: 사용자 표 (--table "...") 는 --out 을 준다'); return 2
    out = out if os.path.isabs(out) else os.path.join(HERE, out)
    wps = plan_wps(a.plan if os.path.isabs(a.plan) else os.path.join(HERE, a.plan))
    need = set(R1_INIT + R2_INIT + sum(R1_LEGS + R2_LEGS, []))
    if wps is None:
        print(f'경고: 확인용 계획 없음 ({a.plan}) — waypoint 이름 확인 생략')
    elif need - set(wps):
        print(f'오류: 계획 {a.plan} 에 없는 waypoint {sorted(need - set(wps))}'); return 2
    else:
        # [sw68 dil E1 12-01] D16: 작업 끝 goal 이 출발 자리 (0.5 m 안 = relay FIELD_AT_NODE_M·stuck_at_goal 거리) 면 안 된다
        for legs in (R1_LEGS, R2_LEGS):
            for leg in legs:
                (x0, y0), (x1, y1) = wps[leg[0]], wps[leg[-1]]
                if (x1 - x0) ** 2 + (y1 - y0) ** 2 <= 0.5 ** 2:
                    print(f'오류: 작업 {leg[0]}..{leg[-1]} 의 끝이 출발 자리 (D16 위반)'); return 2
    argv = ' '.join(['gen_dil_scen.py'] + sys.argv[1:])
    data = build(tname, table, a.r, a.trials, a.wp_timeout, a.ready_timeout, a.goal_timeout, a.tail_sleep, argv)
    n1, n2 = len(data['robots']['1']), len(data['robots']['2'])
    print(f'{TAG} 표 {tname} ({len(table)} 자리) r={a.r} 시행 {a.trials} → 단계 r1 {n1}, r2 {n2}')
    for k in range(1, min(a.trials, len(table)) + 1):
        ty, x, y = table[k - 1]
        print(f'  자리 {k}: 표 yaw {ty:+.0f}  ({x:.3f}, {y:.3f})')
    text = json.dumps(data, ensure_ascii=False, indent=1) + '\n'
    json.loads(text)
    if a.check:
        print(f'(--check: {os.path.relpath(out, HERE)} 안 씀)')
        return 0
    if os.path.exists(out):
        old = open(out, encoding='utf-8').read()
        if old == text:
            print(f'같음: {os.path.relpath(out, HERE)}')
            return 0
        if not a.force:
            print(f'오류: {os.path.relpath(out, HERE)} 가 이미 있고 내용이 다르다 (--force 로 덮어씀)'); return 1
    with open(out, 'w', encoding='utf-8') as f:
        f.write(text)
    print(f'씀: {os.path.relpath(out, HERE)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
