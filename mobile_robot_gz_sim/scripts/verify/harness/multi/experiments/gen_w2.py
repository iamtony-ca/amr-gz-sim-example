#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-08 W2] 정적 장애물 늦은 pause 재현 세트 (시나리오 w2_*.json + 계획 op_w2_*.txt) 를 만든다.

사용자 W2 (10-08): "장애물이 경로에 있음에도 3,4 m 쯤에서 일시정지 안 하고, 멈춤 없이 1,2 m 까지 가깝게 접근한 후
pause 걸리는 경우" — 재현해서 원인 분석·개선.

    python3 gen_w2.py            # scenarios/w2_*.json, plans/op_w2_*.txt 를 (다시) 쓴다
    python3 gen_w2.py --check    # 쓰지 않고 표만 찍는다

한 판 = 1 대, 고리 2 바퀴, 바퀴마다 상자 사건 4 개 (H1 동행 2 + H2 서행 2, R6 은 모서리 3 + 차선 1) → 판마다 8 사건.
고리 (현장 차선 노드식, pff r1 과 같은 모서리): W_S(-17.6,1.4,90) → W_PRE(-17.6,1.9) → W_NW(-17.6,yH1,90)
  → W_NE(-3.4,yH1,0) → W_SE(-3.4,yH2,-90) → W_SW(-17.6,yH2,180) → W_S. 모서리는 모두 노선 안쪽 노드라
  relay refine_waypoints 가 회전 점을 끼운다. 첫 노드는 지금 자리가 아니다 (op_l2_D 처럼 첫 goal 이 0.5 m 앞).
상자 자리 (차선 위, 노드에서 1 m 넘게):
  N (교차로 아닌 벽 구간에서 HIT 가 나도록, 정상 HIT ≈ 중심 2.9 m 앞):  H1 x -11.8, -6.9 / H2 x -9.6, -14.6
  J (정상 HIT 자리가 fleet _in_junction 참인 구간 [-13.6,-12.4]·[-8.6,-7.4]): H1 x -10.0, -5.0 / H2 x -10.9, -15.9
나타나는 거리 (D): 로봇 중심이 상자 중심에서 D m 일 때 놓는다 (near_wp: 트리거 waypoint 0.6 m 안에 처음 든 순간,
  트리거 = 상자 − 진행방향·(D − 0.6)). pre = 그 바퀴 route 를 보내기 전에 놓는다 (멀리서·가려진 채로 보임).
치우기: 같은 트리거 (pre 는 D5 트리거) 뒤 rm 초 — 정상 정지 뒤 약 8~10 s 에 치워 fleet 15 s replan 전에 풀리게 한다.
  (늦게 잡으면 pause 가 짧아질 뿐이고, 15 s 를 넘기면 replan·우회로 그 사건만 흐트러진다.)
바퀴 끝마다 그 바퀴 상자를 모두 box_remove (이미 치운 것은 result=fail 로 남고 무해) — 다음 바퀴를 막지 않게.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SCEN = os.path.join(HERE, 'scenarios')
PLANS = os.path.join(HERE, 'plans')

X_V1, X_V4 = -17.6, -3.4
WALL_H1_SOUTH = 3.10           # wall_0/1/2 윗면 (y 2.95~3.10)
WALL_H2_NORTH = 0.90           # wall_9/10/11 아랫면 (y 0.90~1.05)
HALF_W = 0.315                 # 차체 반폭 (footprint ±0.315)

LANES = {'std': {'H1': 3.60, 'H2': 0.40}, 'tight': {'H1': 3.48, 'H2': 0.52}}
SLOT_X = {'H1N1': -11.8, 'H1N2': -6.9, 'H1J1': -10.0, 'H1J2': -5.0,
          'H2N1': -9.6, 'H2N2': -14.6, 'H2J1': -10.9, 'H2J2': -15.9}
DIR = {'H1': +1, 'H2': -1}     # H1 동행 (x 증가), H2 서행 (x 감소)
RM = {'N': {'D5': 14, 'D4': 12, 'D3': 10, 'pre': 14}, 'J': {'D5': 17, 'D4': 15, 'D3': 13, 'pre': 17}}

FIELD_TAIL = ('--no-blocked-report --phase-map field --neighbor-info field --resend-delay 1.0 --reroute-policy field')
MAPS = ('@REPO@/mobile_robot_gz_sim/maps/net_grid34.yaml+@REPO@/mobile_robot_gz_sim/maps/net_grid34_keepout.yaml')
V2OFF = '@REPO@/mobile_robot_gz_sim/scripts/verify/amhs_tests/fleet_decision_v2off_1008.yaml'
MD5 = ('amhs fleet fe840bfb/11621bd6 (v2_enable true), nav2_params 9c5f51fd (obstacle_max_range 3.0), '
       'navmgr f61fdd7e, path_validator f0187838/604f8d8e, BT moduler33 b14e209b, relay dd04d27a')


def corners(lane):
    y1, y2 = LANES[lane]['H1'], LANES[lane]['H2']
    return {'W_S': (X_V1, 1.4, 90), 'W_PRE': (X_V1, 1.9, 90), 'W_NW': (X_V1, y1, 90), 'W_NE': (X_V4, y1, 0),
            'W_SE': (X_V4, y2, -90), 'W_SW': (X_V1, y2, 180)}


ROUTE = ['W_PRE', 'W_NW', 'W_NE', 'W_SE', 'W_SW', 'W_S']


def box_y(lane, h, lat, size):
    """lat: c = 차선 가운데, w = 벽 쪽 가장자리 (벽에서 2 cm, 차체와 ~0.13 m 겹침), o = 열린 쪽 (keepout 쪽) 가장자리 (~0.1 m 겹침)."""
    y = LANES[lane][h]
    if lat == 'c':
        return y
    if lat == 'w':
        return round(WALL_H1_SOUTH + 0.02 + size / 2, 3) if h == 'H1' else round(WALL_H2_NORTH - 0.02 - size / 2, 3)
    ov = 0.10 if size <= 0.45 else 0.12
    off = HALF_W - ov + size / 2
    return round(y + off, 3) if h == 'H1' else round(y - off, 3)


class Gen:
    def __init__(self, tag, lane='std'):
        self.tag, self.lane = tag, lane
        self.wps = dict(corners(lane))
        self.table = []

    def trig(self, h, x, d):
        y = LANES[self.lane][h]
        tx = round(x - DIR[h] * (d - 0.6), 2)
        name = f'T_{h}_{"m" if tx < 0 else "p"}{abs(tx):.1f}'.replace('.', '_')
        self.wps[name] = (tx, y, 0 if DIR[h] > 0 else 180)
        return name

    def loop(self, li, events):
        """events: [(slot, size, lat, appear)] 또는 ('custom', dict)."""
        pre, side, names = [], [], []
        for ev in events:
            if ev[0] == 'custom':
                c = ev[1]
                names.append(c['name'])
                pre.append({'step': 'box_add', 'name': c['name'], 'x': c['x'], 'y': c['y'], 'size': c['size']})
                side.append(dict({'op': 'remove', 'name': c['name']}, **c['rm']))
                self.table.append((li, c['name'], c['x'], c['y'], c['size'], 'pre', c['note']))
                continue
            slot, size, lat, appear = ev
            h, kind = slot[:2], slot[2]
            x = SLOT_X[slot]
            y = box_y(self.lane, h, lat, size)
            nm = f'{self.tag}_L{li}_{slot}_{lat}{int(round(size * 10)):02d}_{appear}'
            names.append(nm)
            d = 5.0 if appear == 'pre' else float(appear[1:])
            t = self.trig(h, x, d)
            rm = RM[kind][appear]
            if appear == 'pre':
                pre.append({'step': 'box_add', 'name': nm, 'x': x, 'y': y, 'size': size})
            else:
                side.append({'op': 'add', 'name': nm, 'x': x, 'y': y, 'size': size, 'near_wp': t, 'delay': 0})
            side.append({'op': 'remove', 'name': nm, 'near_wp': t, 'delay': rm})
            self.table.append((li, nm, x, y, size, appear, f'trig {t} {self.wps[t][:2]} rm +{rm}s'))
        steps = pre + [{'step': 'route', 'names': list(ROUTE), 'expect': 'any', 'start_timeout': 120,
                        'goal_timeout': 420, 'box_after_send': side}]
        steps += [{'step': 'box_remove', 'name': n} for n in names]
        steps += [{'step': 'mark', 'name': f'L{li}_done'}]
        return steps

    def scenario(self, desc, loops):
        steps = [{'step': 'mark', 'name': 'r1_up'}, {'step': 'sleep', 'sec': 3}]
        for i, evs in enumerate(loops, 1):
            steps += self.loop(i, evs)
        steps += [{'step': 'sleep', 'sec': 20}, {'step': 'mark', 'name': 'done'}]
        return {'_설명': desc, 'robots': {'1': steps}}

    def wp_args(self):
        return ' '.join(f'--wp {n}:{x:.2f}:{y:.2f}:{yaw}' for n, (x, y, yaw) in self.wps.items())


def plan_text(name, scen_file, gen, minutes, policy, head):
    x, y, yaw = gen.wps['W_S']
    line = (f'@RUNS@/{name} {minutes} {policy} {MAPS} world:grid34 - -- --robot 1:{x}:{y}:{yaw} -- '
            f'{gen.wp_args()} --scenario @REPO@/mobile_robot_gz_sim/scripts/verify/harness/multi/experiments/scenarios/'
            f'{scen_file} --map-yaml @REPO@/mobile_robot_gz_sim/maps/net_grid34.yaml {FIELD_TAIL}')
    return '\n'.join(head) + '\n#env SIM_OPS=1\n' + line + '\n'


def build():
    out = []   # (scen_file, scen_dict, [(plan_name, minutes, policy, head)], gen)
    COMMON = ('1 대, net_grid34 + keepout, 고리 2 바퀴 × 상자 4 개. 분석: experiments/obstacle_stop_report.py <판 폴더> '
              '(상자 이름 = <판>_L<바퀴>_<자리>_<가로><크기>_<나타남>). 좋은 동작 = 상자가 센서 거리 (표면 3.0 m) 에 든 뒤 '
              '0.7 s 안 HIT·PAUSE, 정지 중심거리 ≥ 2.4 m (0.6 상자).')

    # R1 — 나타나는 거리 D5·D4·D3·pre, 0.6 가운데, N 자리 (교차로 비우기 없음 기대)
    g = Gen('d')
    sc = g.scenario('[10-08 W2-R1] 나타나는 거리: 0.6 m 상자 차선 가운데, N 자리 (정상 HIT 가 벽 구간 — 교차로 비우기 없음). '
                    'D5·D4 = 센서 밖에서 생김 (pre 와 같아야 함), D3 = 센서 경계에서 생김. 바퀴 1: H1N1 D5, H1N2 D4, '
                    'H2N1 D3, H2N2 pre / 바퀴 2: H1N1 D3, H1N2 pre, H2N1 D5, H2N2 D4. ' + COMMON,
                    [[('H1N1', 0.6, 'c', 'D5'), ('H1N2', 0.6, 'c', 'D4'), ('H2N1', 0.6, 'c', 'D3'), ('H2N2', 0.6, 'c', 'pre')],
                     [('H1N1', 0.6, 'c', 'D3'), ('H1N2', 0.6, 'c', 'pre'), ('H2N1', 0.6, 'c', 'D5'), ('H2N2', 0.6, 'c', 'D4')]])
    out.append(('w2_01_dist.json', sc, [('op_w2_01_dist', 8, 'v1', [
        '# [10-08 W2-R1] 나타나는 거리 5·4·3 m·출발 전 (0.6 m 상자, 차선 가운데, 교차로 아닌 벽 구간에서 HIT). amhs 그대로 (v2 켬).',
        f'# 원인 후보 1 (센서 3.0 m 상한)·7 (지연)·3 (M-6 masking, 벽 구간) 을 본다. 기준 코드: {MD5}',
        '# 기대: D5·D4·pre 는 HIT 중심 ≈ 2.9 m·정지 ≈ 2.5 m (같아야 함), D3 은 생긴 뒤 ≤ 1 s 안 HIT. LATE (중심 < 2.5 m 첫 HIT) 이면 ctx M6 확인.'])], g))

    # R2/R3 — J 자리: 정상 HIT 자리가 교차로 → v2 교차로 비우기 (원인 후보 2) — v2 켬/끔 짝
    g = Gen('j')
    sc = g.scenario('[10-08 W2-R2/R3] 교차로 비우기: 0.6 m 상자 가운데, J 자리 (정상 HIT 자리 = fleet _in_junction 참 — H1V2·H1V3·'
                    'H2V3·H2V2 교차로 출구, Q45 자리 포함). 바퀴 1 은 모두 D5, 바퀴 2 는 모두 pre. 같은 시나리오를 v2 켬 (op_w2_02) '
                    '과 v2 끔 (op_w2_03, amhs_tests/fleet_decision_v2off_1008.yaml = amhs yaml 에 v2_enable 만 false) 으로 돌린다. ' + COMMON,
                    [[('H1J1', 0.6, 'c', 'D5'), ('H1J2', 0.6, 'c', 'D5'), ('H2J1', 0.6, 'c', 'D5'), ('H2J2', 0.6, 'c', 'D5')],
                     [('H1J1', 0.6, 'c', 'pre'), ('H1J2', 0.6, 'c', 'pre'), ('H2J1', 0.6, 'c', 'pre'), ('H2J2', 0.6, 'c', 'pre')]])
    out.append(('w2_02_jx.json', sc, [
        ('op_w2_02_jx_on', 8, 'v1', [
            '# [10-08 W2-R2] 교차로 안에서 상자를 잡는 자리 (J) — v2 켬 (amhs 그대로). 원인 후보 2 (교차로 비우기 0.2 m/s, 최대 10 s) 와 3 (교차로 출구 M-6).',
            f'# 기준 코드: {MD5}',
            '# 기대 (설계상): HIT ≈ 2.9 m 뒤 [V2 junction] 비우기로 정지가 교차로 출구까지 밀림 (0.5~2.0 m 더). op_w2_03 과 짝으로 비교.']),
        ('op_w2_03_jx_off', 8, f'v1@{V2OFF}', [
            '# [10-08 W2-R3] op_w2_02 와 같은 시나리오, v2 끔 (fleet_decision_v2off_1008.yaml bf38fd37 = amhs 11621bd6 에 v2_enable 만 false). 교차로 비우기 없음.',
            f'# 기준 코드: {MD5}',
            '# 기대: HIT 즉시 PAUSE (정지 ≈ 2.5 m). 02 와 차이 = 교차로 비우기 몫, 남는 늦음 = M-6/센서.'])], g))

    # R4 — 가로 위치·크기 (모두 D5, N 자리)
    g = Gen('l')
    sc = g.scenario('[10-08 W2-R4] 가로 위치·크기: 모두 D5 (센서 밖에서 생김), N 자리. c04 = 0.4 가운데, w03 = 0.3 벽 쪽 가장자리 '
                    '(벽에서 2 cm, 차체와 ~0.13 m 겹침 — op_l2_D graze 와 같은 꼴), o04/o06 = 0.4/0.6 열린 쪽 (keepout 쪽) 가장자리 '
                    '(차체와 0.10/0.12 m 겹침). 바퀴 1: H1N1 c04, H1N2 w03, H2N1 o04, H2N2 o06 / 바퀴 2: H1N1 o06, H1N2 o04, '
                    'H2N1 w03, H2N2 c04. ' + COMMON,
                    [[('H1N1', 0.4, 'c', 'D5'), ('H1N2', 0.3, 'w', 'D5'), ('H2N1', 0.4, 'o', 'D5'), ('H2N2', 0.6, 'o', 'D5')],
                     [('H1N1', 0.6, 'o', 'D5'), ('H1N2', 0.4, 'o', 'D5'), ('H2N1', 0.3, 'w', 'D5'), ('H2N2', 0.4, 'c', 'D5')]])
    out.append(('w2_04_lateral.json', sc, [('op_w2_04_lateral', 8, 'v1', [
        '# [10-08 W2-R4] 상자 가로 위치 (가운데·벽 쪽 가장자리·열린 쪽 가장자리) 와 크기 (0.3·0.4·0.6). 모두 D5, N 자리, amhs 그대로.',
        f'# 원인 후보 3 (broad 가 경로 중심선 셀만 봄·가장자리 상자 첫 253 지점·M-6) 을 본다. 기준 코드: {MD5}',
        '# 기대: 가장자리도 차체와 겹치므로 HIT 해야 함 — 표면 기준 정지 거리가 가운데 상자와 같아야 함 (graze 3/3 LATE 재현 여부).'])], g))

    # R5 — 벽에 붙은 차선 (H1 y 3.48, H2 y 0.52 — 차체와 벽 6.5 cm)
    g = Gen('t', lane='tight')
    sc = g.scenario('[10-08 W2-R5] 벽에 붙은 차선: 차선을 벽 쪽으로 0.12 m 옮김 (H1 y 3.48, H2 y 0.52 — 차체~벽 6.5 cm, '
                    '경로 중심선~벽 0.38 m: inscribed 0.335 / M-6 자기 발자국 0.365 바로 바깥). 0.6 상자 그 차선 가운데, N 자리. '
                    '바퀴 1 모두 D5, 바퀴 2 모두 pre. 벽 셀이 로봇 옆 중심선에 253 을 만들면 broad 가 발밑에서 멈춰 앞 상자를 '
                    '못 보는지 (원인 후보 3 의 벽 붙음 꼴) 본다. ' + COMMON,
                    [[('H1N1', 0.6, 'c', 'D5'), ('H1N2', 0.6, 'c', 'D5'), ('H2N1', 0.6, 'c', 'D5'), ('H2N2', 0.6, 'c', 'D5')],
                     [('H1N1', 0.6, 'c', 'pre'), ('H1N2', 0.6, 'c', 'pre'), ('H2N1', 0.6, 'c', 'pre'), ('H2N2', 0.6, 'c', 'pre')]])
    out.append(('w2_05_tight.json', sc, [('op_w2_05_tight', 8, 'v1', [
        '# [10-08 W2-R5] 벽에 붙어 달리는 차선 (H1 3.48·H2 0.52, 차체~벽 6.5 cm) — op_w2_01 의 D5·pre 와 비교. amhs 그대로.',
        f'# 원인 후보 3 (벽 붙음 → broad 첫 253 이 로봇 옆 → narrow 1.0 m 뒤 break → SAFE). 기준 코드: {MD5}',
        '# 기대: 벽 영향이 없으면 01 과 같은 정지 거리. M-6 줄이 접근 중 쏟아지고 HIT 가 늦으면 이 꼴이 원인.'])], g))

    # R6 — 모서리 (회전 중·가려진 뒤)
    g = Gen('k')
    yH1, yH2 = LANES['std']['H1'], LANES['std']['H2']
    tk2 = 'T_K2'
    tk3 = 'T_K3'
    g.wps[tk2] = (-6.6, yH1, 0)
    g.wps[tk3] = (X_V4, 1.0, -90)
    # [10-08 리뷰] K1 치우기를 '보낸 뒤 15 s' 에서 '움직이기 시작한 뒤' 로 바꿈 — 출발 지연 (field 흐름·첫 goal 0.5 m)
    #   이 길면 로봇이 보기도 전에 치워져 사건이 사라진다. T_K1 = V1 (-17.6, 2.3): 출발 자리 (1.4) 에서 0.3 m 움직이면
    #   걸리고 (0.6 m 안), 로봇이 K1 을 보는 자리 (y≈2.9, 표면 2.48 m, 지도 ray-cast) 까지 ~1.2 m → +12 s 면 정지 뒤 ~8 s.
    tk1 = 'T_K1'
    g.wps[tk1] = (X_V1, 2.3, 90)

    def corner_loop(li):
        return [('custom', {'name': f'k_L{li}_K1_NW', 'x': -15.0, 'y': yH1, 'size': 0.6,
                            'rm': {'near_wp': tk1, 'delay': 12},
                            'note': 'H1, W_NW 모서리 2.6 m 뒤 — V1 북행 y≈2.9 (모서리 0.7 m 전, 감속 중) 부터 보임, '
                                    '표면 2.48 m (rm T_K1 +12 s)'}),
                ('H1N2', 0.6, 'c', 'D5'),
                ('custom', {'name': f'k_L{li}_K2_NE', 'x': X_V4, 'y': 1.8, 'size': 0.6,
                            'rm': {'near_wp': tk2, 'delay': 16},
                            'note': 'V4, W_NE 모서리 1.8 m 뒤 — H1 x≈-4.3 (모서리 0.9 m 전) 부터 보임, 표면 1.92 m (지도 ray-cast)'}),
                ('custom', {'name': f'k_L{li}_K3_SE', 'x': -5.8, 'y': yH2, 'size': 0.6,
                            'rm': {'near_wp': tk3, 'delay': 14},
                            'note': 'H2, W_SE 모서리 2.4 m 뒤 — V4 y≈1.1 (모서리 0.7 m 전) 부터 보임, 표면 2.27 m (지도 ray-cast)'})]
    sc = g.scenario('[10-08 W2-R6] 모서리: 감속·제자리 회전 중이거나 모서리에 가려졌다가 보이는 상자 (원인 후보: 가림·회전 중 '
                    'validator 경로·상태). K1 = H1 W_NW 뒤 2.6 m, K2 = V4 W_NE 뒤 1.8 m, K3 = H2 W_SE 뒤 2.4 m (모두 pre, 0.6 가운데), '
                    '그리고 대조로 H1N2 D5. 두 바퀴 같은 배치. ' + COMMON,
                    [corner_loop(1), corner_loop(2)])
    out.append(('w2_06_corner.json', sc, [('op_w2_06_corner', 8, 'v1', [
        '# [10-08 W2-R6] 모서리 뒤 상자 (감속·회전 중, 가려졌다가 보임) + 대조 H1N2 D5. amhs 그대로.',
        f'# 기준 코드: {MD5}',
        '# 기대: 보이는 순간 (모서리 도착·회전 중) PAUSE, 회전 뒤 상자 쪽으로 더 가지 않음. 정지 거리는 가림 때문에 1.8~2.6 m 가 상한.'])], g))
    return out


def main():
    check = '--check' in sys.argv
    for scen_file, sc, plans, g in build():
        print(f'== {scen_file}')
        for li, nm, x, y, s, ap, note in g.table:
            print(f'   L{li} {nm:28s} ({x:7.2f},{y:6.3f}) size {s}  {ap:4s}  {note}')
        if not check:
            with open(os.path.join(SCEN, scen_file), 'w', encoding='utf-8') as f:
                json.dump(sc, f, ensure_ascii=False, indent=1)
                f.write('\n')
        for pname, mins, pol, head in plans:
            txt = plan_text(pname, scen_file, g, mins, pol, head)
            if not check:
                with open(os.path.join(PLANS, pname + '.txt'), 'w', encoding='utf-8') as f:
                    f.write(txt)
            print(f'   -> plans/{pname}.txt ({pol.split("@")[0]}{" v2off" if "@" in pol else ""}, {mins} min)')


if __name__ == '__main__':
    main()
