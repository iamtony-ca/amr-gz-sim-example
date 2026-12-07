#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-06 D22 (가)] 밀집 노선의 모서리를 현장처럼 '방향별 차선 노드' 로 바꾼 계획 파일을 만든다.

사용자 (10-06 Q16 답): "현장 모서리에는 방향별로 차선 노드가 따로 있어."
예전 하네스 노선은
  ① 꺾는 노드 (_J) 를 교차로 **중심** (예: (-18, 4)) 에 두었다 — 서로 다른 방향의 로봇이 같은 점을 지난다.
  ② 고리의 끝 → 처음 구간이 모서리를 **대각선** 으로 잘랐다 (예: r2 (-14.4, 4.4) → (-18.4, 3.1)).
  → 서쪽 모서리에서 r1 (중심 경유) 과 r2 (대각선) 가 겹쳐 goal-swap 교착 (D5 ~ D8).
바꾸는 규칙 (우측 통행 차선은 그대로):
  - _J 노드 → 들어오는 차선과 나가는 차선의 교점. 들어오는 방향이 세로면 (앞 노드 x, 뒤 노드 y), 가로면 (뒤 노드 x, 앞 노드 y).
    [10-06 D12 수정] yaw 는 **들어오는 방향**. 현장 RefineWayPoint (현장 관제 PC 코드, PathPhi = 들어오는 방향
    현장 관제 PC 코드) 처럼 직진으로 들어와 모서리에서 제자리 회전하고, 나가는 방향 점은 relay refine_waypoints 가 끼워 넣는다.
    (1차 판은 나가는 방향이라 DUBIN static planner 가 벽 쪽 좌회전 모서리 8곳에서 경로를 못 만들었다 — D12 통과 173.)
  - 고리 끝 → 처음 구간에 모서리 노드 <첫노드>_J 를 넣는다.
  - 스폰 자리는 노선의 **마지막** 노드라 (원본 계획) 고리 모서리는 노선 **맨 앞** 에 둔다. 다만 맨 앞 점은 relay refine 이
    회전 점을 못 넣으므로 (앞 구간이 없음) 그 앞에 마지막 노드 (지금 자리, 들어오는 차선) 를 한 번 더 둔다:
      새 노선 = [원래 마지막, 고리 모서리] + 원래   (첫 goal = 지금 자리 → 즉시 통과, 작업 끝은 예전처럼 차선 중간 노드)
  - 완주 비교: 고리 모서리 노드 1개가 바퀴마다 늘어나므로 relay 통과 수는 '원래 노드만' 으로 다시 세서 비교한다 (lane_pass_count).

    python3 gen_lane_corner.py <원본 계획 이름> <새 계획 이름> <RUNS 이름> ["머리 설명"]
"""
import math
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PLANS = os.path.join(HERE, 'plans')
REPO = os.path.abspath(os.path.join(HERE, '../../../../../..'))   # .../amr-gz-sim-example


def parse_wps(line):
    wps = {}
    for m in re.finditer(r'--wp (\S+)', line):
        name, x, y, yaw = m.group(1).split(':')
        wps[name] = (float(x), float(y), float(yaw))
    return wps


def parse_routes(line):
    return [(m.group(1), m.group(2).split(',')) for m in re.finditer(r'--route (\d+):(\S+)', line)]


def relay_split(route, wps, body):
    """relay (verify/fleet_relay_server.py) 의 split_loop_jobs 를 그대로 불러 작업 나누기를 미리 본다."""
    src = open(os.path.join(REPO, 'mobile_robot_gz_sim/scripts/verify/fleet_relay_server.py'), encoding='utf-8').read()
    code = src[src.index('def split_loop_jobs'):src.index('def drive_loop_full')]
    J = [tuple(map(float, m.group(1).split(':')[1:])) for m in re.finditer(r'--junction (\S+)', body)]
    g = {'WAYPOINTS': {k: v for k, v in wps.items()}, 'SPLIT_LOOP': True, 'JUNCTIONS': J or [1], 'JUNCTION_APPROACH_M': 1.2,
         '_area_at': lambda x, y, m=0.0: any(a - m <= x <= c + m and b - m <= y <= d + m for a, b, c, d in J)}   # relay 기본 1.2
    exec(code, g)
    return g['split_loop_jobs'](route)


def corner(prev, center, nxt):
    """들어오는 방향 (prev → center) 이 세로면 (prev.x, nxt.y), 가로면 (nxt.x, prev.y)."""
    vertical = abs(center[1] - prev[1]) > abs(center[0] - prev[0])
    return (prev[0], nxt[1]) if vertical else (nxt[0], prev[1])


def heading(a, b):
    return round(math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])))


def map_check(pts, map_yaml, r=0.35):
    """노드 둘레 반경 r 안에 점유 칸이 있으면 보고 (pgm, trinary 가정)."""
    m = yaml.safe_load(open(map_yaml))
    img_path = os.path.join(os.path.dirname(map_yaml), m['image'])
    with open(img_path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        data = f.read()
    res, ox, oy = m['resolution'], m['origin'][0], m['origin'][1]
    occ_th = m.get('occupied_thresh', 0.65)
    neg = int(m.get('negate', 0))
    bad = []
    for name, (x, y) in pts.items():
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        k = int(r / res)
        hit = 0
        for dx in range(-k, k + 1):
            for dy in range(-k, k + 1):
                if dx * dx + dy * dy > k * k:
                    continue
                px, py = cx + dx, h - 1 - (cy + dy)
                if not (0 <= px < w and 0 <= py < h):
                    hit += 1
                    continue
                v = data[py * w + px]
                p = (v / 255.0) if neg else ((255 - v) / 255.0)
                if p > occ_th:
                    hit += 1
        if hit:
            bad.append((name, x, y, hit))
    return bad


def main():
    src, dst, runs = sys.argv[1], sys.argv[2], sys.argv[3]
    note = sys.argv[4] if len(sys.argv) > 4 else ''
    lines = open(os.path.join(PLANS, src + '.txt'), encoding='utf-8').read().rstrip('\n').split('\n')
    body = lines[-1]
    wps = parse_wps(body)
    routes = parse_routes(body)
    new_wps = dict(wps)
    new_routes = []
    table = []
    for rid, names in routes:
        n = len(names)
        for i, nm in enumerate(names):
            if not nm.endswith('_J'):
                continue
            prev, nxt = wps[names[i - 1]], wps[names[(i + 1) % n]]
            c = corner(prev, wps[nm], nxt)
            new_wps[nm] = (c[0], c[1], float(heading(prev, c)))     # [10-06 D12 수정] 들어오는 방향
            table.append((rid, nm, wps[nm][:2], c))
        # 고리 끝 → 처음 모서리
        last2, last, first = wps[names[-2]], wps[names[-1]], wps[names[0]]
        vertical_in = abs(last[1] - last2[1]) > abs(last[0] - last2[0])
        c = (last[0], first[1]) if vertical_in else (first[0], last[1])
        wn = names[0] + '_J'
        assert wn not in wps, wn
        new_wps[wn] = (c[0], c[1], float(heading(last, c)))        # [10-06 D12 수정] 들어오는 방향
        table.append((rid, wn + ' (새 고리 모서리)', None, c))
        route = [names[-1], wn] + names
        # [10-06 D12 수정] relay 가 고리를 두 작업으로 나눌 때 (split_loop_jobs) 둘째 작업이 모서리 노드로 시작하면 그 모서리에는
        #   회전 점이 안 들어간다 (앞 구간 없음). 현장 작업 경로는 지금 노드에서 시작하므로, 그 앞에 직전 차선 노드의 사본
        #   (<이름>_S, 같은 자리) 을 넣어 둘째 작업이 사본에서 시작하게 한다.
        for _ in range(3):
            jobs = relay_split(route, new_wps, body)
            if len(jobs) < 2 or not jobs[1][0].endswith('_J'):
                break
            k = len(jobs[0])
            prev = route[k - 1]
            dup = prev + '_S'
            new_wps[dup] = new_wps[prev]
            route = route[:k] + [dup] + route[k:]
        new_routes.append((rid, route))
    # 계획 줄 다시 쓰기: --wp·--route 만 바꾸고 나머지 인자는 그대로
    body2 = re.sub(r'--wp \S+ ?', '', body)
    body2 = re.sub(r'--route \S+ ?', '', body2)
    first_tok = body2.split(' ', 1)
    body2 = runs.join([first_tok[0].rsplit('/', 1)[0] + '/', '']) + ' ' + first_tok[1]
    wp_args = ' '.join(f'--wp {k}:{v[0]:.2f}:{v[1]:.2f}:{v[2]:g}' for k, v in new_wps.items())
    rt_args = ' '.join(f'--route {rid}:{",".join(ns)}' for rid, ns in new_routes)
    # 릴레이 인자 구간 (마지막 ' -- ' 뒤) 앞에 붙인다
    pre, post = body2.rsplit(' -- ', 1)
    body2 = f'{pre} -- {wp_args} {rt_args} {post.strip()}'
    body2 = re.sub(r' +', ' ', body2)
    hdr = [l for l in lines[:-1] if l.startswith('#env')]
    out = [f'# [10-06 D22 (가) 하네스 모서리 = 방향별 차선 노드 (gen_lane_corner.py, 원본 {src})] {note}'.rstrip()] + hdr + [body2]
    open(os.path.join(PLANS, dst + '.txt'), 'w', encoding='utf-8').write('\n'.join(out) + '\n')
    print(f'{dst}: wp {len(wps)} → {len(new_wps)}, routes {len(new_routes)}')
    for rid, nm, old, c in table:
        print(f'  r{rid} {nm:28s} {"(%.1f,%.1f)" % old if old else "":12s} → ({c[0]:.2f},{c[1]:.2f})')
    for rid, ns in new_routes:
        print(f'  route {rid}: {",".join(ns)}')
    my = re.search(r'--map-yaml (\S+)', body)
    if my:
        bad = map_check({k: v[:2] for k, v in new_wps.items()}, my.group(1).replace('@REPO@', REPO))
        print('  지도 점검 (반경 0.35 m 점유 칸):', bad if bad else '모두 빔')
        # [10-06 D12] 제자리 회전 반경 (footprint 0.63×0.63 + padding 0.02 → 0.465 m) 점검 — 정보용 (벽 쪽 모서리는 여유가 작다)
        rot = map_check({k: v[:2] for k, v in new_wps.items() if k.endswith('_J')}, my.group(1).replace('@REPO@', REPO), r=0.47)
        print('  회전 반경 0.47 m 안 점유 칸 (모서리 노드):', [(n, x, y, h) for n, x, y, h in rot] if rot else '없음')


if __name__ == '__main__':
    main()
