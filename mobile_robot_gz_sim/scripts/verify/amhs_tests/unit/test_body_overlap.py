#!/usr/bin/env python3
# [10-07 PREFIELD 준비 4] body_overlap.py 단위 시험 — sim·ROS 없음, 합성 pose 만 쓴다.
#   PYTHONDONTWRITEBYTECODE=1 python3 test_body_overlap.py      (또는 python3 -m pytest -p no:cacheprovider -q test_body_overlap.py)
#   (1) 기하: 나란히 중심 0.70 m → gap 0.07, 45° 회전 모서리 근접·접촉, 대각 배치 겹침, 겹침 침투 깊이
#   (2) 무작위 2000 쌍을 경계 조밀 표본 (brute force) 과 대조
#   (3) 파일 단위: 합성 poses.log 로 겹침·근접 구간 수·지속시간, 정렬 ±0.3 s, 자정 넘김, 요약줄 형식, 종료 코드 0
import importlib.util
import json
import math
import os
import random
import re
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
TOOL = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    '../../harness/multi/experiments/body_overlap.py')
TOOL = os.path.normpath(TOOL)
_spec = importlib.util.spec_from_file_location('body_overlap', TOOL)
bo = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bo)

FP = 0.63
H = FP / 2
HD = H * math.sqrt(2)          # 반대각선 0.4455


def gap(a, b):
    return bo.poly_gap(bo.body_polygon(*a, FP, FP), bo.body_polygon(*b, FP, FP))


def near(x, y, tol=1e-6):
    return abs(x - y) <= tol


# ---------------------------------------------------------------- (1) 기하
def test_side_by_side_070():
    for yaw in (0.0, 90.0, 180.0, -90.0):
        g, p = gap((0, 0, yaw), (0.70, 0, yaw))
        assert near(g, 0.07) and p == 0.0, (yaw, g, p)
    g, _ = gap((0, 0, 0), (0, 0.70, 0))
    assert near(g, 0.07), g
    g, _ = gap((0, 0, 0), (0.70, 0, 180))      # 마주 봄 (yaw 반대) 도 같은 사각형
    assert near(g, 0.07), g


def test_rotated_45_corner_to_edge():
    # B 를 45° 돌리면 모서리가 A 의 변을 향한다: gap = d - 0.315 - 0.4455
    for d in (0.80, 0.77, 0.7605):
        g, p = gap((0, 0, 0), (d, 0, 45))
        assert near(g, d - H - HD), (d, g)
    g, p = gap((0, 0, 0), (0.75, 0, 45))           # 0.75 < 0.7605 → 모서리가 박힘
    assert g == 0.0 and near(p, H + HD - 0.75, 1e-6), (g, p)


def test_rotated_45_corner_to_corner():
    # 둘 다 45°: 모서리끼리 마주 봄, gap = d - 2 * 0.4455. 중심 0.89 m 는 0.63 보다 멀어도 닿기 직전
    g, _ = gap((0, 0, 45), (0.95, 0, 45))
    assert near(g, 0.95 - 2 * HD), g
    g, _ = gap((0, 0, 45), (0.8915, 0, 45))
    assert 0.0 < g < 0.001, g
    g, p = gap((0, 0, 45), (0.85, 0, 45))
    assert g == 0.0 and p > 0.0, (g, p)


def test_diagonal_offset_yaw0():
    # 대각 배치 (0.70, 0.70): 모서리↔모서리 gap = √2 × 0.07
    g, _ = gap((0, 0, 0), (0.70, 0.70, 0))
    assert near(g, math.sqrt(2) * 0.07), g
    # 중심 0.80 m (> 0.63) 인데 대각 배치라 겹침 — mindist 중심 기준으로는 못 잡는 경우
    g, p = gap((0, 0, 0), (0.565, 0.565, 0))
    assert g == 0.0 and near(p, 0.065), (g, p)


def test_overlap_and_touch():
    g, p = gap((0, 0, 0), (0.60, 0, 0))
    assert g == 0.0 and near(p, 0.03), (g, p)
    g, p = gap((0, 0, 0), (0.63, 0, 0))            # 딱 맞닿음 = 겹침으로 셈 (gap ≤ 0)
    assert g == 0.0 and near(p, 0.0), (g, p)
    g, p = gap((1, 1, 30), (1, 1, 30))             # 같은 자리
    assert g == 0.0 and p > 0.6, (g, p)


def test_yaw_mixed_near_corner():
    # A 0°, B 30°: 해석해 = B 의 가장 왼쪽 꼭짓점 x - 0.315.  B 꼭짓점 x 최솟값 = d - 0.315(cos30 + sin30)
    d = 0.85
    g, _ = gap((0, 0, 0), (d, 0, 30))
    expect = d - H * (math.cos(math.radians(30)) + math.sin(math.radians(30))) - H
    assert near(g, expect), (g, expect)


# ---------------------------------------------------------------- (2) brute force 대조
def _inside(pt, poly):
    s = None
    for i in range(4):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % 4]
        c = (x2 - x1) * (pt[1] - y1) - (y2 - y1) * (pt[0] - x1)
        if abs(c) < 1e-12:
            continue
        if s is None:
            s = c > 0
        elif s != (c > 0):
            return False
    return True


def _boundary(poly, n=150):
    out = []
    for i in range(4):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % 4]
        for k in range(n):
            t = k / n
            out.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    return out


def test_random_vs_bruteforce():
    rnd = random.Random(1007)
    worst = 0.0
    n_ov = n_sep = 0
    for _ in range(2000):
        a = (0.0, 0.0, rnd.uniform(-180, 180))
        ang = rnd.uniform(0, 2 * math.pi)
        d = rnd.uniform(0.55, 1.0)
        b = (d * math.cos(ang), d * math.sin(ang), rnd.uniform(-180, 180))
        A, B = bo.body_polygon(*a, FP, FP), bo.body_polygon(*b, FP, FP)
        g, p = bo.poly_gap(A, B)
        ov = any(_inside(q, B) for q in A) or any(_inside(q, A) for q in B)
        if ov:
            n_ov += 1
            assert g == 0.0, (a, b, g)
        else:
            if g == 0.0:      # 경계 표본이 얕은 침투를 놓친 경우만 허용
                assert p < 0.01, (a, b, p)
                continue
            n_sep += 1
            bA, bB = _boundary(A), _boundary(B)
            bf = min(math.dist(u, v) for u in bA[::3] for v in bB)
            bf = min(bf, min(math.dist(u, v) for u in bA for v in bB[::3]))
            assert g <= bf + 1e-9 and bf - g < 0.006, (a, b, g, bf)
            worst = max(worst, bf - g)
    assert n_ov > 100 and n_sep > 100, (n_ov, n_sep)


# ---------------------------------------------------------------- (3) 파일 단위
def _fmt(t):
    t %= 86400
    h = int(t // 3600)
    m = int(t % 3600 // 60)
    s = t - h * 3600 - m * 60
    return f'{h:02d}:{m:02d}:{s:06.3f}'


def _write(dirpath, rows):
    with open(os.path.join(dirpath, 'poses.log'), 'w') as f:
        for t, r, x, y, yaw in rows:
            f.write(f'{_fmt(t)} {r} {x:.3f} {y:.3f} {yaw:.1f}\n')


def _scenario(t0):
    """r1 은 (0,0) 0° 정지. r2 는 x 를 따라 다가왔다 멀어진다 (0.5 s 표본):
    k=0..3 : 1.00 (gap 0.37)         k=4,5 : 0.66 (gap 0.03, near)   k=6..8 : 0.60 (겹침 3 표본)
    k=9    : 0.66 (near)             k=10..12: 1.00
    r3 는 멀리 (5,5) — 표본 시각이 +0.1 s 어긋나도 같은 순간으로 묶여야 한다.
    마지막에 r1 만 있는 순간 1개 (계산 제외)."""
    xs = [1.0] * 4 + [0.66, 0.66] + [0.60] * 3 + [0.66] + [1.0] * 3
    rows = []
    for k, x2 in enumerate(xs):
        t = t0 + 0.5 * k
        rows += [(t, 'r1', 0, 0, 0), (t, 'r2', x2, 0, 180), (t + 0.1, 'r3', 5, 5, 90)]
    rows.append((t0 + 0.5 * len(xs) + 2.0, 'r1', 0, 0, 0))
    return rows


def test_file_episodes():
    with tempfile.TemporaryDirectory() as d:
        _write(d, _scenario(36000.0))
        res = bo.analyze(d)
        assert res['instants'] == 13, res['instants']
        assert res['overlaps'] == 1 and near(res['overlap_s'], 1.5), (res['overlaps'], res['overlap_s'])
        assert res['overlap_samples'] == 3
        assert res['near'] == 1 and res['near_samples'] == 6, (res['near'], res['near_samples'])
        assert res['min_gap'] == 0.0 and near(res['min_center'], 0.60, 1e-4)
        assert near(res['max_penetration'], 0.03, 1e-4)
        p12 = [p for p in res['pairs'] if p['pair'] == 'r1-r2'][0]
        assert p12['instants'] == 13 and p12['overlaps'] == 1
        p13 = [p for p in res['pairs'] if p['pair'] == 'r1-r3'][0]
        assert p13['overlaps'] == 0 and p13['near'] == 0 and p13['instants'] == 13


def test_file_near_only_two_episodes():
    # 겹침 없이 근접 2회 (사이에 멀어짐) → near 2, overlaps 0, min_gap 0.03
    xs = [1.0, 0.66, 0.66, 1.0, 1.0, 0.67, 1.0]
    rows = []
    for k, x2 in enumerate(xs):
        rows += [(100.0 + 0.5 * k, 'r1', 0, 0, 0), (100.0 + 0.5 * k, 'r2', x2, 0, 0)]
    with tempfile.TemporaryDirectory() as d:
        _write(d, rows)
        res = bo.analyze(d)
        assert res['overlaps'] == 0 and res['near'] == 2, (res['overlaps'], res['near'])
        assert near(res['min_gap'], 0.03, 1e-4), res['min_gap']


def test_align_window():
    # r2 표본이 0.4 s 어긋나면 (> 0.3) 같은 순간이 아니다 → 쌍 계산 0
    rows = []
    for k in range(5):
        rows += [(200.0 + 1.0 * k, 'r1', 0, 0, 0), (200.4 + 1.0 * k, 'r2', 0.6, 0, 0)]
    with tempfile.TemporaryDirectory() as d:
        _write(d, rows)
        res = bo.analyze(d)
        assert res['instants'] == 0 and res['min_gap'] is None and res['overlaps'] == 0, res['instants']
        res = bo.analyze(d, align=0.45)
        assert res['instants'] == 5 and res['overlaps'] == 1, (res['instants'], res['overlaps'])


def test_midnight_wrap():
    # 23:59:59 → 00:00:01 로 넘어가도 한 구간으로 이어진다
    rows = []
    for k in range(5):
        t = 86399.0 + 0.5 * k
        rows += [(t, 'r1', 0, 0, 0), (t, 'r2', 0.6, 0, 0)]
    with tempfile.TemporaryDirectory() as d:
        _write(d, rows)
        res = bo.analyze(d)
        assert res['overlaps'] == 1 and near(res['overlap_s'], 2.5), (res['overlaps'], res['overlap_s'])


def test_cli_summary_and_exit0():
    with tempfile.TemporaryDirectory() as d:
        _write(d, _scenario(50000.0))
        with open(os.path.join(d, 'poses.log'), 'a') as f:
            f.write('garbage line\n13:')          # 깨진 줄·잘린 줄
        js = os.path.join(d, 'out.json')
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
        cp = subprocess.run([sys.executable, TOOL, d, '--json', js], capture_output=True, text=True, env=env)
        assert cp.returncode == 0, cp.stderr
        last = cp.stdout.strip().splitlines()[-1]
        m = re.match(r'body_overlap: min_gap=([\d.]+) m overlaps=(\d+) near\(<0\.05\)=(\d+) min_center=([\d.]+) ', last)
        assert m and m.group(1) == '0.000' and m.group(2) == '1' and m.group(3) == '1' and m.group(4) == '0.600', last
        j = json.load(open(js))
        assert j['bad_lines'] == 2 and j['overlaps'] == 1
        # 폴더가 없어도 종료 코드 0, 요약줄에 ERROR
        cp = subprocess.run([sys.executable, TOOL, os.path.join(d, 'nope')], capture_output=True, text=True, env=env)
        assert cp.returncode == 0 and cp.stdout.startswith('body_overlap: ERROR'), cp.stdout


def test_footprint_option():
    # --fp-x 0.8 --fp-y 0.5: x 방향 나란히 중심 0.85 → gap 0.05, y 방향 0.55 → gap 0.05
    a = bo.body_polygon(0, 0, 0, 0.8, 0.5)
    assert near(bo.poly_gap(a, bo.body_polygon(0.85, 0, 0, 0.8, 0.5))[0], 0.05)
    assert near(bo.poly_gap(a, bo.body_polygon(0, 0.55, 0, 0.8, 0.5))[0], 0.05)
    # 90° 돌리면 긴 변이 y 로: x 방향 중심 0.70 → 0.4 + 0.25 = 0.65 → gap 0.05
    assert near(bo.poly_gap(a, bo.body_polygon(0.70, 0, 90, 0.8, 0.5))[0], 0.05)


if __name__ == '__main__':
    fails = 0
    tests = [(k, v) for k, v in sorted(globals().items()) if k.startswith('test_') and callable(v)]
    for name, fn in tests:
        try:
            fn()
            print(f'PASS {name}')
        except AssertionError as ex:
            fails += 1
            print(f'FAIL {name}: {ex}')
    print(f'{len(tests) - fails}/{len(tests)} 통과')
    sys.exit(1 if fails else 0)
