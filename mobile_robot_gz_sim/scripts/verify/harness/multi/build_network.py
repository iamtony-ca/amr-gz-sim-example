#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[복수대] 현장형 **통로망**(1.7~2.0 m 폭, 교차로 포함) 을 gz 박스와 정적 지도에 같이 만든다 (S18).

현장 지도는 최대 2.0 m, 최소 1.7 m 통로들로만 되어 있어 개활지 교차(S8/S14) 보다 어렵다는 사용자 설명(09-19) 에 맞춘 것.
통로는 사각형 목록으로 정의하고, 통로 경계선을 따라 0.7 m 박스를 놓되 다른 통로 안에 들어가는 박스는 뺀다(교차로).

  python3 build_network.py --spec ring8 --bake depot_carto_net     # 지도에 굽기 (maps/depot_carto_net.pgm/.yaml)
  python3 build_network.py --spec ring8 --gz [--remove]            # 실행 중인 gz 월드에 박스 놓기/치우기
  python3 build_network.py --spec ring8 --print                    # 박스·통로·waypoint 목록만

spec 'ring8' (8자 통로망, 폭 1.8 m, 지도 좌표):
  H1 y 1.2..3.0 (x -12.0..-0.5), H2 y -1.3..0.5, 세로 V1 x -12.0..-10.2, V2 -7.0..-5.2, V3 -2.3..-0.5 (y -1.3..3.0)
  교차로 6개 (T 4 + 십자 2). 우측통행 차선 waypoint 는 WAYPOINTS 에.
"""
import argparse, os, subprocess, sys, yaml
HERE = os.path.dirname(os.path.abspath(__file__))
PLACE = os.path.join(HERE, "..", "..", "place_box.py")
MAPS = os.path.abspath(os.path.join(HERE, "..", "..", "..", "..", "maps"))
BOX = 0.7

SPECS = {
    # (x0, x1, y0, y1) 통로 내부 사각형 (자유 공간)
    'ring8': {
        'width_note': 'H 1.8 m, V 1.8 m',
        'corridors': [
            ('H1', -12.0, -0.5, 1.2, 3.0),
            ('H2', -12.0, -0.5, -1.3, 0.5),
            ('V1', -12.0, -10.2, -1.3, 3.0),
            ('V2', -7.0, -5.2, -1.3, 3.0),
            ('V3', -2.3, -0.5, -1.3, 3.0),
        ],
        # 우측통행 차선 waypoint: 이름:x:y:yaw(도). H 차선 중심 ±0.45, V 차선 중심 ±0.45
        'waypoints': [
            ('H1E_a', -8.6, 1.65, 0), ('H1E_b', -3.75, 1.65, 0),
            ('H1W_a', -8.6, 2.55, 180), ('H1W_b', -3.75, 2.55, 180),
            ('H2E_a', -8.6, -0.85, 0), ('H2E_b', -3.75, -0.85, 0),
            ('H2W_a', -8.6, 0.05, 180), ('H2W_b', -3.75, 0.05, 180),
            ('V1N', -10.65, 0.85, 90), ('V1S', -11.55, 0.85, -90),
            ('V2N', -5.65, 0.85, 90), ('V2S', -6.55, 0.85, -90),
            ('V3N', -0.95, 0.85, 90), ('V3S', -1.85, 0.85, -90),
        ],
        # 4대 기본 노선 (우측통행 순환). 스폰은 첫 waypoint 의 직전 waypoint 자리에.
        'routes': {
            1: ['H1E_a', 'H1E_b', 'V3S', 'H2W_b', 'H2W_a', 'V1N'],        # 큰 링 시계방향
            2: ['H2E_a', 'H2E_b', 'V3N', 'H1W_b', 'H1W_a', 'V1S'],        # 큰 링 반시계
            3: ['H1E_b', 'V3S', 'H2W_b', 'V2N'],                          # 오른쪽 링 시계
            4: ['V2N', 'H1W_a', 'V1S', 'H2E_a'],                          # 왼쪽 링 반시계
        },
        # [09-19] r4 를 H1W_a 에 두면 r1 의 첫 목표(H1E_a, 옆 차선 0.9 m) 옆에 아직 보고도 안 하는 로봇이 서 있어
        # r1 이 그것을 정적 장애물로 보고 replan 만 반복했다 (S18 v1 잼의 시작). 각자 자기 노선 위, 서로 떨어진 곳에.
        'spawn': {1: 'V1N', 2: 'V1S', 3: 'V2N', 4: 'H2E_a'},
    },
}


def _widen(spec, dw, lane_shift):
    """ring8 에서 통로 폭을 dw 만큼 넓히고(양쪽 dw/2) 차선을 lane_shift 만큼 바깥으로 옮긴 판을 만든다."""
    import copy
    out = copy.deepcopy(spec)
    h = dw / 2.0
    out['corridors'] = [(n, x0 - h if n.startswith('V') else x0, x1 + h if n.startswith('V') else x1,
                         y0 - h if n.startswith('H') else y0, y1 + h if n.startswith('H') else y1)
                        for n, x0, x1, y0, y1 in spec['corridors']]
    wps = []
    for n, x, y, yaw in spec['waypoints']:
        if n.startswith('H'):
            y = y + (lane_shift if n[2] == 'W' else -lane_shift)
        else:
            x = x + (lane_shift if n[2] == 'N' else -lane_shift)
        wps.append((n, round(x, 3), round(y, 3), yaw))
    out['waypoints'] = wps
    out['width_note'] = f"ring8 + {dw:.1f} m (차선 ±{0.45 + lane_shift:.2f})"
    return out



def _align_ends(cors):
    """폭을 바꾼 뒤 H 통로의 x 범위를 V 통로들의 바깥 변에, V 통로의 y 범위를 H 통로들의 바깥 변에 맞춘다."""
    hs = [c for c in cors if c[0].startswith('H')]; vs = [c for c in cors if c[0].startswith('V')]
    hx0 = min(c[1] for c in vs); hx1 = max(c[2] for c in vs)
    vy0 = min(c[3] for c in hs); vy1 = max(c[4] for c in hs)
    out = []
    for n, x0, x1, y0, y1 in cors:
        if n.startswith('H'):
            out.append((n, round(hx0, 3), round(hx1, 3), round(y0, 3), round(y1, 3)))
        else:
            out.append((n, round(x0, 3), round(x1, 3), round(vy0, 3), round(vy1, 3)))
    return out

# [09-19 16:40] ring8d: 같은 통로망(1.8 m), **로봇마다 다른 waypoint**(같은 차선에서도 x 를 달리함) 로 goal 공유를 없앤다.
# S18 1·2차의 잼은 공유 waypoint(V2N 등) 때문에 READY 상태에서 "목표 점유" 로 출발도 못 하는 것이 시작이었다.
# 다리(V) 안에는 waypoint 를 두지 않는다 (다리의 비교차 구간이 0.7 m 뿐).
def _ring8d():
    import copy
    out = copy.deepcopy(SPECS['ring8'])
    yE, yW, yE2, yW2 = 1.65, 2.55, -0.85, 0.05          # H1 동행/서행, H2 동행/서행 차선 y
    wps = [
        ('r1_H1E_a', -9.6, yE, 0), ('r1_H1E_b', -4.6, yE, 0), ('r1_H2W_b', -2.9, yW2, 180), ('r1_H2W_a', -7.6, yW2, 180),
        ('r2_H2E_a', -8.6, yE2, 0), ('r2_H2E_b', -3.75, yE2, 0), ('r2_H1W_b', -2.9, yW, 180), ('r2_H1W_a', -7.6, yW, 180),
        ('r3_H1E', -8.6, yE, 0), ('r3_H2W', -9.6, yW2, 180),
        ('r4_H2E', -2.9, yE2, 0), ('r4_H1W', -3.75, yW, 180),
    ]
    out['waypoints'] = wps
    out['routes'] = {
        1: ['r1_H1E_a', 'r1_H1E_b', 'r1_H2W_b', 'r1_H2W_a'],   # 큰 링 시계 (V3 내려가고 V1 올라온다)
        2: ['r2_H2E_a', 'r2_H2E_b', 'r2_H1W_b', 'r2_H1W_a'],   # 큰 링 반시계
        3: ['r3_H1E', 'r3_H2W'],                               # 왼쪽 링 시계 (V2 내려가고 V1 올라온다)
        4: ['r4_H2E', 'r4_H1W'],                               # 오른쪽 링 반시계 (V3 올라가고 V2 내려온다)
    }
    out['spawn'] = {1: 'r1_H2W_a', 2: 'r2_H1W_a', 3: 'r3_H2W', 4: 'r4_H1W'}
    out['width_note'] = 'ring8 1.8 m, 로봇별 전용 waypoint'
    return out
SPECS['ring8d'] = _ring8d()


# [09-20] ring8d17: ring8d 와 같은 8자 통로망을 현장 최소 폭 1.7 m 로 좁힌 판 (사용자: 현장 통로 최대 2.0, 최소 1.7 m).
# 차선 중심 ±0.425 (벽에서 0.11 m, 두 로봇 사이 0.22 m) — inscribed 0.315 기준 필요 폭 1.26 m 는 여전히 확보된다.
def _ring8d17():
    import copy, re
    out = copy.deepcopy(SPECS['ring8d'])
    dw, lane_shift = -0.1, -0.07      # [09-20 02:15] 차선 ±0.425(벽 여유 0.11) 는 스폰부터 Start occupied → ±0.38(여유 0.155)
    h = dw / 2.0
    out['corridors'] = [(n, x0 - h if n.startswith('V') else x0, x1 + h if n.startswith('V') else x1,
                         y0 - h if n.startswith('H') else y0, y1 + h if n.startswith('H') else y1)
                        for n, x0, x1, y0, y1 in out['corridors']]
    out['corridors'] = _align_ends(out['corridors'])
    wps = []
    for n, x, y, yaw in out['waypoints']:
        lane = re.search(r'([HV])\d([EWNS])', n).groups()       # 'r1_H1E_a' → ('H','E')
        if lane[0] == 'H':
            y = y + (lane_shift if lane[1] == 'W' else -lane_shift)
        else:
            x = x + (lane_shift if lane[1] == 'N' else -lane_shift)
        wps.append((n, round(x, 3), round(y, 3), yaw))
    out['waypoints'] = wps
    out['width_note'] = 'ring8 1.7 m (차선 ±0.38), 로봇별 전용 waypoint'
    return out
SPECS['ring8d17'] = _ring8d17()


# [09-20] ring8d5: ring8d + 5번 로봇 (오른쪽 링 시계방향, r4 와 반대 방향) — 4대 → 5대로 밀도를 올린 판.
def _ring8d5():
    import copy
    out = copy.deepcopy(SPECS['ring8d'])
    out['waypoints'] = out['waypoints'] + [('r5_H1E', -3.0, 1.65, 0), ('r5_H2W', -4.0, 0.05, 180)]
    out['routes'] = dict(out['routes']); out['routes'][5] = ['r5_H1E', 'r5_H2W']
    out['spawn'] = dict(out['spawn']); out['spawn'][5] = 'r5_H2W'
    out['width_note'] = 'ring8 1.8 m, 로봇별 전용 waypoint, 5대'
    return out
SPECS['ring8d5'] = _ring8d5()


# [09-20] ring8d_l40: ring8d 와 같은 월드/지도/마스크(1.8 m) 에서 **차선만 ±0.40** 으로 (벽 여유 0.105 → 0.185 m).
# 66완주 판의 r1 "Start occupied" 59회(goal 0.1 m 앞에서 발자국이 벽 lethal 에 닿음) 가 차선 위치 탓인지 보는 판.
def _ring8d_l40():
    import copy, re
    out = copy.deepcopy(SPECS['ring8d'])
    lane_shift = -0.05
    wps = []
    for n, x, y, yaw in out['waypoints']:
        lane = re.search(r'([HV])\d([EWNS])', n).groups()
        if lane[0] == 'H':
            y = y + (lane_shift if lane[1] == 'W' else -lane_shift)
        else:
            x = x + (lane_shift if lane[1] == 'N' else -lane_shift)
        wps.append((n, round(x, 3), round(y, 3), yaw))
    out['waypoints'] = wps
    out['width_note'] = 'ring8 1.8 m, 차선 ±0.40, 로봇별 전용 waypoint'
    return out
SPECS['ring8d_l40'] = _ring8d_l40()


# [09-20 04:40] ring8d5_l40: 5대 판도 차선 ±0.40 으로.
def _ring8d5_l40():
    import copy
    out = copy.deepcopy(SPECS['ring8d_l40'])
    out['waypoints'] = out['waypoints'] + [('r5_H1E', -3.0, 1.7, 0), ('r5_H2W', -4.0, 0.0, 180)]
    out['routes'] = dict(out['routes']); out['routes'][5] = ['r5_H1E', 'r5_H2W']
    out['spawn'] = dict(out['spawn']); out['spawn'][5] = 'r5_H2W'
    out['width_note'] = 'ring8 1.8 m, 차선 ±0.40, 5대'
    return out
SPECS['ring8d5_l40'] = _ring8d5_l40()



# [09-20] ring8d20: ring8d 를 현장 최대 폭 2.0 m 로 넓힌 판 (차선 ±0.55).
def _ring8d20():
    import copy, re
    out = copy.deepcopy(SPECS['ring8d'])
    dw, lane_shift = 0.2, 0.05     # [09-20 04:20] ±0.55(벽 여유 0.135) → ±0.50(여유 0.185): Start occupied 완화
    h = dw / 2.0
    out['corridors'] = [(n, x0 - h if n.startswith('V') else x0, x1 + h if n.startswith('V') else x1,
                         y0 - h if n.startswith('H') else y0, y1 + h if n.startswith('H') else y1)
                        for n, x0, x1, y0, y1 in out['corridors']]
    out['corridors'] = _align_ends(out['corridors'])
    wps = []
    for n, x, y, yaw in out['waypoints']:
        lane = re.search(r'([HV])\d([EWNS])', n).groups()
        if lane[0] == 'H':
            y = y + (lane_shift if lane[1] == 'W' else -lane_shift)
        else:
            x = x + (lane_shift if lane[1] == 'N' else -lane_shift)
        wps.append((n, round(x, 3), round(y, 3), yaw))
    out['waypoints'] = wps
    out['width_note'] = 'ring8 2.0 m (차선 ±0.50), 로봇별 전용 waypoint'
    return out
SPECS['ring8d20'] = _ring8d20()

# [09-19 16:50] ring8e: ring8d + 차선 waypoint 를 촘촘히 (구간마다 2점, 약 1.5~2 m 간격). 사용자 지적: 경로가 inflation 비용 때문에
# 통로 중앙으로 끌려 교행이 어려워진다 → waypoint 를 차선에 촘촘히 두면(현장의 차선별 node 와 같은 효과) 경로가 차선을 지킨다.
def _ring8e():
    import copy
    out = copy.deepcopy(SPECS['ring8d'])
    yE, yW, yE2, yW2 = 1.65, 2.55, -0.85, 0.05
    wps = [
        ('r1_a', -9.7, yE, 0), ('r1_b', -8.0, yE, 0), ('r1_c', -4.7, yE, 0), ('r1_d', -3.0, yE, 0),
        ('r1_e', -3.0, yW2, 180), ('r1_f', -4.7, yW2, 180), ('r1_g', -8.0, yW2, 180), ('r1_h', -9.7, yW2, 180),
        ('r2_a', -9.3, yE2, 0), ('r2_b', -7.6, yE2, 0), ('r2_c', -4.3, yE2, 0), ('r2_d', -2.6, yE2, 0),
        ('r2_e', -2.6, yW, 180), ('r2_f', -4.3, yW, 180), ('r2_g', -7.6, yW, 180), ('r2_h', -9.3, yW, 180),
        ('r3_a', -8.8, yE, 0), ('r3_b', -7.2, yE, 0), ('r3_c', -7.2, yW2, 180), ('r3_d', -8.8, yW2, 180),
        ('r4_a', -5.0, yE2, 0), ('r4_b', -3.4, yE2, 0), ('r4_c', -3.4, yW, 180), ('r4_d', -5.0, yW, 180),
    ]
    out['waypoints'] = wps
    out['routes'] = {
        1: ['r1_a', 'r1_b', 'r1_c', 'r1_d', 'r1_e', 'r1_f', 'r1_g', 'r1_h'],
        2: ['r2_a', 'r2_b', 'r2_c', 'r2_d', 'r2_e', 'r2_f', 'r2_g', 'r2_h'],
        3: ['r3_a', 'r3_b', 'r3_c', 'r3_d'],
        4: ['r4_a', 'r4_b', 'r4_c', 'r4_d'],
    }
    out['spawn'] = {1: 'r1_h', 2: 'r2_h', 3: 'r3_d', 4: 'r4_d'}
    out['width_note'] = 'ring8 1.8 m, 로봇별 전용 + 촘촘한 차선 waypoint'
    return out
SPECS['ring8e'] = _ring8e()

# 폭 2.0 m 판 (현장 최대 폭). 1.8 m 판에서는 정지한 상대 옆을 플래너가 못 지나갔다 (2.0-0.63-0.315 < 0.63+0.315 계산).
SPECS['ring8_20'] = _widen(SPECS['ring8'], 0.2, 0.05)

# [09-20 11:00 사용자 지시] "복수대가 많을수록 현장과 가까우니 5대를 기본으로" → 폭별 판에도 5번 로봇을 붙인다.
def _add_r5(base):
    """차선 y 를 기존 waypoint 에서 읽어 r5(오른쪽 링 시계방향) 를 더한다."""
    import copy
    out = copy.deepcopy(base)
    wp = dict((n, (x, y, yaw)) for n, x, y, yaw in out['waypoints'])
    yE = wp['r3_H1E'][1]          # H1 동행 차선
    yW2 = wp['r3_H2W'][1]         # H2 서행 차선
    out['waypoints'] = out['waypoints'] + [('r5_H1E', -3.0, yE, 0), ('r5_H2W', -4.0, yW2, 180)]
    out['routes'] = dict(out['routes']); out['routes'][5] = ['r5_H1E', 'r5_H2W']
    out['spawn'] = dict(out['spawn']); out['spawn'][5] = 'r5_H2W'
    out['width_note'] = out.get('width_note', '') + ', 5대'
    return out
SPECS['ring8d20_5'] = _add_r5(SPECS['ring8d20'])
SPECS['ring8d17_5'] = _add_r5(SPECS['ring8d17'])


# [09-20 11:10 사용자] "PC 리소스만 문제 없다면 6대까지" → r6 은 반대 방향(H2 동행 → H1 서행) 으로 붙여 역류를 늘린다.
def _add_r6(base):
    import copy
    out = copy.deepcopy(base)
    wp = dict((n, (x, y, yaw)) for n, x, y, yaw in out['waypoints'])
    yE2 = wp['r2_H2E_a'][1]       # H2 동행
    yW = wp['r2_H1W_a'][1]        # H1 서행
    out['waypoints'] = out['waypoints'] + [('r6_H2E', -6.0, yE2, 0), ('r6_H1W', -5.5, yW, 180)]
    out['routes'] = dict(out['routes']); out['routes'][6] = ['r6_H2E', 'r6_H1W']
    out['spawn'] = dict(out['spawn']); out['spawn'][6] = 'r6_H1W'
    out['width_note'] = out.get('width_note', '') + ', 6대'
    return out
SPECS['ring8d6_l40'] = _add_r6(SPECS['ring8d5_l40'])


# [09-20 3단계] grid34: 가로 3 x 세로 4 격자 (폭 1.8 m, 차선 ±0.40).
# 8자 망(교차로 2곳) 보다 **교차 기회**가 많다 — 4거리 2곳 + T 10곳. 로봇 수는 5대로 묶여 있으므로(사용자 CPU 상한)
# 밀도는 "대수" 가 아니라 **경로가 서로 만나는 횟수**로 올린다: 5대 노선이 전부 가운데 두 4거리를 지난다.
def _grid34():
    HY = (4.0, 0.0, -4.0)                  # 가로 통로 중심 y (위 → 아래), 간격 4.0 m
    VX = (-18.0, -13.0, -8.0, -3.0)        # 세로 통로 중심 x (왼 → 오른), 간격 5.0 m
    # [09-21] 간격을 2.5 m 에서 넓혔다: 교차로 사이 순수 통로가 0.7 m 뿐이라 waypoint 둘 자리도 없었고
    # 교차로 관제가 통로 전체를 덮었다. 이제 세로 사이 3.2 m, 가로 사이 2.2 m 의 통로가 남는다.
    HW = 0.9                               # 반폭 (통로 1.8 m)
    # [09-23] 차선 ±0.40 은 **비용 골짜기**다 — 중앙 filtered map(띠 0.63, cost 62) 바깥이고
    # 벽 inflation 안쪽이라 비용 19. nav2 SE2 충돌검사는 중심 비용이 possible_inscribed_cost(약 61)
    # 보다 낮으면 발자국 검사를 건너뛰므로 그대로 통과한다. 두 대가 ±0.40 이면 중심 간격 0.80 m,
    # 몸체 간격 0.17 m 로 벽에 붙어 일자 교행이 된다 (사용자: 현장에서 검증된 방식).
    # [주의] 앞서 이 값을 0.22/0.26 으로 낮췄던 것은 **오진**이었다. 진짜 원인은 keepout 마스크가
    # 중앙선이 아니라 차선 위에 구워져 그 자리 비용이 62(>61) 가 된 것이었다.
    LANE = 0.40                            # 차선 중심 = 비용 골짜기 (띠 0.63 바깥, 벽 inflation 안쪽)
    cors = [(f'H{i+1}', VX[0] - HW, VX[-1] + HW, c - HW, c + HW) for i, c in enumerate(HY)]
    cors += [(f'V{j+1}', c - HW, c + HW, HY[-1] - HW, HY[0] + HW) for j, c in enumerate(VX)]

    # 통로 중심 기준 차선. 통로 구간(교차로 사이) 의 중앙을 기준점으로 삼고, 로봇마다 통로 방향으로 조금씩 어긋나게 둔다.
    # [09-21] 어긋냄이 없으면 반대 차선 두 goal 이 0.8 m 마주 보게 되어 두 로봇이 서로 앞에서 멈춘다(q18: 19분).
    HSEG = (-15.5, -10.5, -5.5)            # 가로 통로에서 교차로 사이 구간 중앙 x (V1-V2, V2-V3, V3-V4)
    VSEG = (2.0, -2.0)                     # 세로 통로에서 교차로 사이 구간 중앙 y (H1-H2, H2-H3)
    OFF = {1: 0.0, 2: 1.1, 3: -1.4, 4: 0.6, 5: -0.45}

    def hE(mid, row, seg):  return (round(HSEG[seg] + OFF[mid], 3), round(HY[row] - LANE, 3), 0)
    def hW(mid, row, seg):  return (round(HSEG[seg] + OFF[mid], 3), round(HY[row] + LANE, 3), 180)
    def vN(mid, col, seg):  return (round(VX[col] + LANE, 3), round(VSEG[seg] + OFF[mid], 3), 90)
    def vS(mid, col, seg):  return (round(VX[col] - LANE, 3), round(VSEG[seg] + OFF[mid], 3), -90)

    wps, routes, spawn = [], {}, {}

    # [09-23] **교차로 노드.** 현장 노선은 ACS 의 노드 그래프이고 교차로에 노드가 있다.
    # 테스트망은 차선 위 점만 있어서, 차선(벽에서 0.5 m)에서 바로 꺾으면 발자국이 건물 모서리
    # inflation(비용 99)에 닿아 플래너가 경로를 못 만든다 — 실측: r1 의 V4 남행 → H2 서행 우회전이
    # 16회 연속 "no valid path found". 교차로 안쪽(비용 0)은 비어 있는데 그 공간을 안 쓴 것이다.
    # 그래서 **통로가 바뀌는 곳마다 교차로 중심 노드**를 끼워 넣어 회전이 교차로를 통과하게 한다.
    def _corner(a, b):
        """a(이전 점) 와 b(다음 점) 가 서로 다른 방향 통로면 그 교차로 중심 (x, y, yaw) 을 돌려준다."""
        ax, ay, _ = a
        bx, by, byaw = b
        # 세로 통로(x 가 거의 같음) → 가로 통로(y 가 거의 같음) 로 바뀌는가, 또는 그 반대
        va = min(abs(ax - c) for c in VX) < 0.5
        hb = min(abs(by - c) for c in HY) < 0.5
        vb = min(abs(bx - c) for c in VX) < 0.5
        ha = min(abs(ay - c) for c in HY) < 0.5
        if va and hb and not (vb and ha):
            cx = min(VX, key=lambda c: abs(ax - c))
            cy = min(HY, key=lambda c: abs(by - c))
        elif ha and vb and not (va and hb):
            cx = min(VX, key=lambda c: abs(bx - c))
            cy = min(HY, key=lambda c: abs(ay - c))
        else:
            return None
        return (round(cx, 3), round(cy, 3), byaw)

    def add(mid, seq):
        names = []
        prev_pt = None
        for tag, pt in seq:
            c = _corner(prev_pt, pt) if prev_pt is not None else None
            if c is not None:
                cn = f'r{mid}_{tag}_J'
                wps.append((cn, c[0], c[1], c[2]))
                names.append(cn)
            n = f'r{mid}_{tag}'
            wps.append((n, pt[0], pt[1], pt[2]))
            names.append(n)
            prev_pt = pt
        routes[mid] = names
        spawn[mid] = names[-1]

    # r1: 위 링 시계 (H1 동 → V4 남 → H2 서 → V1 북)
    add(1, [('V1N', vN(1, 0, 0)), ('H1E', hE(1, 0, 0)), ('H1E2', hE(1, 0, 2)),
            ('V4S', vS(1, 3, 0)), ('H2W', hW(1, 1, 2)), ('H2W2', hW(1, 1, 0))])
    # r2: 위 링 반시계 (H2 동 → V4 북 → H1 서 → V1 남)
    add(2, [('V1S', vS(2, 0, 0)), ('H2E', hE(2, 1, 0)), ('H2E2', hE(2, 1, 2)),
            ('V4N', vN(2, 3, 0)), ('H1W', hW(2, 0, 2)), ('H1W2', hW(2, 0, 0))])
    # r3: 아래 링 시계 (H3 동 → V4 북 → H2 서 → V1 남)
    add(3, [('H3E', hE(3, 2, 0)), ('H3E2', hE(3, 2, 2)), ('V4N2', vN(3, 3, 1)),
            ('H2W3', hW(3, 1, 2)), ('H2W4', hW(3, 1, 0)), ('V1S2', vS(3, 0, 1))])
    # r4: 가운데 작은 링 시계 — 4거리 2곳(H2V2·H2V3) 통과
    add(4, [('H3E4', hE(4, 2, 1)), ('V3N4', vN(4, 2, 1)), ('H2W6', hW(4, 1, 1)),
            ('V2S4', vS(4, 1, 1))])
    # r5: 가운데 작은 링 반시계 — 같은 4거리를 반대로
    add(5, [('H2E5', hE(5, 1, 1)), ('V3N5', vN(5, 2, 0)), ('H1W5', hW(5, 0, 1)),
            ('V2S5', vS(5, 1, 0))])
    return {
        'width_note': '격자 3x4, 폭 1.8 m, 차선 ±0.40 (벽 여유 0.185), 4거리 2 + T 10',
        'corridors': _align_ends(cors),
        'waypoints': wps,
        'routes': routes,
        'spawn': spawn,
    }
SPECS['grid34'] = _grid34()


def boxes_for(spec):
    cors = spec['corridors']
    boxes = []
    half = BOX / 2
    for name, x0, x1, y0, y1 in cors:
        # 아래/위 벽 (x 방향 박스 줄), 왼/오른 벽 (y 방향 박스 줄)
        nx = int(round((x1 - x0) / BOX)) + 2
        for i in range(nx):
            x = x0 - half + i * BOX
            if x > x1 + half: break
            boxes.append((x, y0 - half)); boxes.append((x, y1 + half))
        ny = int(round((y1 - y0) / BOX)) + 2
        for i in range(ny):
            y = y0 - half + i * BOX
            if y > y1 + half: break
            boxes.append((x0 - half, y)); boxes.append((x1 + half, y))
    # 다른 통로 내부(여유 0.05) 와 겹치는 박스는 뺀다 (교차로가 열린다)
    def inside_any(bx, by):
        for _, x0, x1, y0, y1 in cors:
            if bx + half > x0 + 0.05 and bx - half < x1 - 0.05 and by + half > y0 + 0.05 and by - half < y1 - 0.05:
                return True
        return False
    out = []
    seen = set()
    for bx, by in boxes:
        key = (round(bx, 2), round(by, 2))
        if key in seen or inside_any(bx, by):
            continue
        seen.add(key); out.append((bx, by))
    return out


def bake(spec, src, out):
    y = yaml.safe_load(open(os.path.join(MAPS, src + '.yaml')))
    res = y['resolution']; ox, oy = y['origin'][:2]
    with open(os.path.join(MAPS, y['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'): line = f.readline()
        w, h = map(int, line.split()); maxv = f.readline(); data = bytearray(f.read())
    cells = 0
    for bx, by in boxes_for(spec):
        for cx in range(int((bx - BOX / 2 - ox) / res), int((bx + BOX / 2 - ox) / res) + 1):
            for cy in range(int((by - BOX / 2 - oy) / res), int((by + BOX / 2 - oy) / res) + 1):
                r = h - 1 - cy
                if 0 <= r < h and 0 <= cx < w:
                    data[r * w + cx] = 0; cells += 1
    with open(os.path.join(MAPS, out + '.pgm'), 'wb') as f:
        f.write(b'P5\n%d %d\n' % (w, h)); f.write(maxv); f.write(bytes(data))
    y['image'] = out + '.pgm'
    with open(os.path.join(MAPS, out + '.yaml'), 'w') as f:
        yaml.safe_dump(y, f)
    print(f'{os.path.join(MAPS, out)}.pgm: 박스 {len(boxes_for(spec))}개, 셀 {cells}개')


def place_gz(spec, remove):
    boxes = boxes_for(spec)
    procs = []
    for i, (bx, by) in enumerate(boxes):
        name = f"net_{i}"
        if remove:
            cmd = [sys.executable, PLACE, "--remove", name]
        else:
            cmd = [sys.executable, PLACE, "--at", f"{bx:.3f}", f"{by:.3f}", "--name", name, "--size", str(BOX)]
        procs.append(subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE))
        if len(procs) >= 6:
            for p in procs: p.wait()
            procs = []
    for p in procs: p.wait()
    print(("제거" if remove else "설치") + f" {len(boxes)} 박스")


# ---------------------------------------------------------------------------------------------
# [사용자 지시 09-19 17:00] 박스 + 덧칠이 아니라 **통로망 전용 월드(SDF 벽) 와 그 월드의 지도** 를 한 벌로 만든다.
# 벽은 통로 경계선 위의 얇은 판(두께 WALL_T), 교차로에서는 다른 통로가 지나는 구간을 비운다. 지도는 같은 정의로 새로 그린다
# (통로 안 = free, 벽 = occupied, 그 밖 = unknown). map 좌표 = gz 월드 좌표 (오프셋 0).
# ---------------------------------------------------------------------------------------------
WALL_T = 0.15
WALL_H = 1.0


def wall_segments(spec):
    """(x0, x1, y0, y1) 벽 판 목록 (map 좌표, 축 정렬 사각형)."""
    cors = spec['corridors']
    segs = []
    t = WALL_T
    gx0 = min(c[1] for c in cors); gx1 = max(c[2] for c in cors); gy0 = min(c[3] for c in cors); gy1 = max(c[4] for c in cors)
    def ext(v, lo_edge):   # 바깥 경계에 닿는 끝만 두께만큼 늘려 모서리를 닫는다 (통로 쪽으로는 안 튀어나오게)
        return v - t if lo_edge else v + t
    for name, x0, x1, y0, y1 in cors:
        # 가로 변(아래 y0, 위 y1): x 구간에서 세로 통로가 지나는 부분을 뺀다
        for yy, out in ((y0, -1), (y1, +1)):
            cuts = [(x0, x1)]
            for n2, a0, a1, b0, b1 in cors:
                if n2 == name: continue
                if b0 < yy < b1 or (abs(yy - b0) < 1e-6 or abs(yy - b1) < 1e-6) and (b0 < yy + out * 0.01 < b1):
                    cuts = [(c0, c1) for (c0, c1) in cuts for (c0, c1) in [(c0, min(c1, a0)), (max(c0, a1), c1)] if c1 - c0 > 0.02]
            for c0, c1 in cuts:
                e0 = ext(c0, True) if abs(c0 - gx0) < 1e-6 else c0
                e1 = ext(c1, False) if abs(c1 - gx1) < 1e-6 else c1
                segs.append((e0, e1, yy - t if out < 0 else yy, yy if out < 0 else yy + t))
        # 세로 변(왼 x0, 오른 x1)
        for xx, out in ((x0, -1), (x1, +1)):
            cuts = [(y0, y1)]
            for n2, a0, a1, b0, b1 in cors:
                if n2 == name: continue
                if a0 < xx < a1 or (abs(xx - a0) < 1e-6 or abs(xx - a1) < 1e-6) and (a0 < xx + out * 0.01 < a1):
                    cuts = [(c0, c1) for (c0, c1) in cuts for (c0, c1) in [(c0, min(c1, b0)), (max(c0, b1), c1)] if c1 - c0 > 0.02]
            for c0, c1 in cuts:
                e0 = ext(c0, True) if abs(c0 - gy0) < 1e-6 else c0
                e1 = ext(c1, False) if abs(c1 - gy1) < 1e-6 else c1
                segs.append((xx - t if out < 0 else xx, xx if out < 0 else xx + t, e0, e1))
    # 다른 통로 내부와 겹치는 벽 조각은 버린다 (교차로가 열린다)
    def inside_any(x0, x1, y0, y1):
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        for _, a0, a1, b0, b1 in cors:
            if a0 + 0.02 < cx < a1 - 0.02 and b0 + 0.02 < cy < b1 - 0.02:
                return True
        return False
    return [sg for sg in segs if not inside_any(*sg)]


def write_world(spec, path):
    segs = wall_segments(spec)
    head = """<?xml version="1.0"?>
<sdf version="1.6" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="headless" default="true"/>
  <world name="corridor_net">
    <scene><grid>false</grid></scene>
    <physics name="1ms" type="ode">
      <max_step_size>0.01</max_step_size>
      <real_time_update_rate>1000.0</real_time_update_rate>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"></plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"></plugin>
  <xacro:unless value="$(arg headless)">
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"></plugin>
  </xacro:unless>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"></plugin>
    <light name='sun' type='directional'>
      <cast_shadows>0</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse><specular>0.8 0.8 0.8 1</specular>
      <attenuation><range>1000</range><constant>0.9</constant><linear>0.01</linear><quadratic>0.001</quadratic></attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name='ground_plane'><static>1</static><link name='link'>
      <collision name='collision'><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
      <visual name='visual'><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>
    </link></model>
"""
    body = []
    for i, (x0, x1, y0, y1) in enumerate(segs):
        cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
        body.append(f"""    <model name='wall_{i}'><static>1</static><pose>{cx:.3f} {cy:.3f} {WALL_H/2:.3f} 0 0 0</pose>
      <link name='link'>
        <collision name='c'><geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H:.2f}</size></box></geometry></collision>
        <visual name='v'><geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H:.2f}</size></box></geometry>
          <material><ambient>0.5 0.5 0.55 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material></visual>
      </link></model>""")
    with open(path, 'w') as f:
        f.write(head + "\n".join(body) + "\n  </world>\n</sdf>\n")
    print(f'{path}: 벽 판 {len(segs)}개 (두께 {WALL_T} m, 높이 {WALL_H} m)')


def bake_fresh(spec, out, res=0.05, margin=1.0):
    """통로망 정의만으로 지도를 새로 그린다: 통로 안 free(254), 벽 occupied(0), 밖 unknown(205). origin 은 (minx-margin, miny-margin)."""
    cors = spec['corridors']
    minx = min(c[1] for c in cors) - WALL_T - margin; maxx = max(c[2] for c in cors) + WALL_T + margin
    miny = min(c[3] for c in cors) - WALL_T - margin; maxy = max(c[4] for c in cors) + WALL_T + margin
    w = int((maxx - minx) / res) + 1; h = int((maxy - miny) / res) + 1
    data = bytearray([205]) * (w * h)
    def fill(x0, x1, y0, y1, v):
        for cx in range(int((x0 - minx) / res), int((x1 - minx) / res) + 1):
            for cy in range(int((y0 - miny) / res), int((y1 - miny) / res) + 1):
                r = h - 1 - cy
                if 0 <= r < h and 0 <= cx < w:
                    data[r * w + cx] = v
    # 벽을 먼저, 통로를 나중에 칠한다: 래스터 경계 셀(포함 범위) 이 통로 쪽으로 한 칸 튀어나오지 않게 (통로 정의가 우선)
    for x0, x1, y0, y1 in wall_segments(spec):
        fill(x0, x1, y0, y1, 0)
    for _, x0, x1, y0, y1 in cors:
        fill(x0 + 0.001, x1 - 0.001, y0 + 0.001, y1 - 0.001, 254)
    with open(os.path.join(MAPS, out + '.pgm'), 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h)); f.write(bytes(data))
    y = {'image': out + '.pgm', 'resolution': res, 'origin': [round(minx, 4), round(miny, 4), 0.0],
         'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}
    with open(os.path.join(MAPS, out + '.yaml'), 'w') as f:
        yaml.safe_dump(y, f)
    print(f'{os.path.join(MAPS, out)}.pgm: {w}x{h}, origin ({minx:.2f}, {miny:.2f}), 벽 판 {len(wall_segments(spec))}개')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--spec', default='ring8'); ap.add_argument('--bake', default=None)
    ap.add_argument('--src', default='depot_carto'); ap.add_argument('--gz', action='store_true')
    ap.add_argument('--remove', action='store_true'); ap.add_argument('--print', action='store_true')
    ap.add_argument('--relay-args', action='store_true', help='릴레이 --wp/--route 인자 출력')
    ap.add_argument('--junction-args', action='store_true', help='릴레이 --junction 인자 출력 (교차로 사각형)')
    ap.add_argument('--junction-all', action='store_true', help='모서리 회전 구간까지 교차로로 본다 (기본: 진짜 교차로만)')
    ap.add_argument('--robot-args', action='store_true', help='run_ab.sh --robot 인자 출력')
    ap.add_argument('--world', default=None, help='통로망 전용 월드 SDF 를 이 경로에 쓴다 (벽 = 실제 지오메트리)')
    ap.add_argument('--fresh-map', default=None, help='통로망 정의만으로 지도를 새로 그린다 (maps/<이름>.pgm/.yaml, 오프셋 0)')
    a = ap.parse_args()
    spec = SPECS[a.spec]
    if a.print:
        for c in spec['corridors']: print('통로', c)
        print('박스', len(boxes_for(spec)))
        for wp in spec['waypoints']: print('wp', wp)
    if a.junction_args:
        # [09-20] 교차로 = 가로 통로 ∩ 세로 통로 사각형. 현장 관제의 '한 번에 한 대' 규칙을 릴레이에 넘길 때 쓴다.
        cors = spec['corridors']
        hs = [c for c in cors if c[0].startswith('H')]
        vs = [c for c in cors if c[0].startswith('V')]
        out = []
        for h in hs:
            for v in vs:
                x0, x1 = max(h[1], v[1]), min(h[2], v[2])
                y0, y1 = max(h[3], v[3]), min(h[4], v[4])
                if x1 - x0 <= 0.2 or y1 - y0 <= 0.2:
                    continue
                # [09-20 사용자] 모서리 회전 구간은 빼고 **진짜 교차로(세 방향 이상 열림)** 만.
                # 이 통로망에서는 가운데 세로 통로가 만드는 2곳(H 자 형태) 뿐이다. --junction-all 이면 겹치는 곳 전부.
                cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
                opened = sum(1 for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))
                             if any(c[1] < cx + dx * 1.2 < c[2] and c[3] < cy + dy * 1.2 < c[4] for c in cors))
                if opened < 3 and not a.junction_all:
                    continue
                out.append(f'--junction {h[0]}{v[0]}:{x0:.2f}:{y0:.2f}:{x1:.2f}:{y1:.2f}')
        print(' '.join(out))
    if a.relay_args:
        wps = ' '.join(f'--wp {n}:{x}:{y}:{yaw}' for n, x, y, yaw in spec['waypoints'])
        rts = ' '.join(f'--route {m}:{",".join(r)}' for m, r in spec['routes'].items())
        print(wps + ' ' + rts)
    if a.robot_args:
        wpd = {n: (x, y, yaw) for n, x, y, yaw in spec['waypoints']}
        print(' '.join(f'--robot {m}:{wpd[n][0]}:{wpd[n][1]}:{wpd[n][2]}' for m, n in spec['spawn'].items()))
    if a.bake: bake(spec, a.src, a.bake)
    if a.gz: place_gz(spec, a.remove)
    if a.world: write_world(spec, a.world)
    if a.fresh_map: bake_fresh(spec, a.fresh_map)


# [09-23 버그] main() 호출이 여기 있어서, **이 아래에서 등록되는 spec(grid34s 등) 은
# 스크립트로 실행할 때 KeyError** 가 났다 (import 할 때는 전부 실행되니 보이고).
# 호출을 파일 맨 끝으로 옮긴다.

# [09-21] grid34s: 지금까지 쓰던 "다섯 대가 모두 H2 를 지나는" 판을 **스트레스 시나리오로 보존**한다.
# (기본 grid34 는 아래에서 노선을 분산시킨다. 두 조건에서 같은 정책을 재야 결론이 섞이지 않는다.)
import copy as _copy
SPECS['grid34s'] = _copy.deepcopy(SPECS['grid34'])
SPECS['grid34s']['width_note'] += ' / H2 공용 스트레스판'


def _grid34_spread():
    """기본 측정용: 가운데 통로(H2) 쏠림을 푼다.
    r3 는 아래 통로(H3) 를, r4 는 H3~H2, r5 는 H1~H2 로 돌려 **한 통로에 다섯 대가 겹치지 않게** 한다."""
    out = _copy.deepcopy(SPECS['grid34'])
    wp = {n: (x, y, yaw) for n, x, y, yaw in out['waypoints']}
    HY = (4.0, 0.0, -4.0)
    LANE = 0.40

    def move(name, row=None, x=None, y=None):
        n = f'{name}'
        old = wp[n]
        nx = old[0] if x is None else x
        ny = old[1] if y is None else y
        if row is not None:                      # 가로 통로만 옮긴다 (차선 방향은 유지)
            ny = round(HY[row] + (LANE if abs(old[2]) == 180 else -LANE), 3)
        wp[n] = (nx, ny, old[2])

    # r3 의 서행 구간을 H2 → H3 으로 (r3 는 아래 링만 돈다)
    move('r3_H2W3', row=2)
    move('r3_H2W4', row=2)
    # r4 의 서행 구간을 H2 → H3 으로 (r4 는 아래쪽 작은 링)
    move('r4_H2W6', row=2)
    # r5 의 동행 구간을 H2 → H1 으로 (r5 는 위쪽 작은 링)
    move('r5_H2E5', row=0)
    out['waypoints'] = [(n, v[0], v[1], v[2]) for n, v in wp.items()]
    out['width_note'] = out['width_note'].replace('4거리 2 + T 10', '4거리 2 + T 10, 노선 분산')
    return out
SPECS['grid34'] = _grid34_spread()


if __name__ == '__main__':
    main()
