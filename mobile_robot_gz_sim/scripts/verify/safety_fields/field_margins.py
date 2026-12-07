#!/usr/bin/env python3
"""[11-02 SAFE0] SICK nanoScan3 필드 윤곽 → base_link 기준 cm 여유 계산 (읽기 전용 분석).

입력 (현장 로봇에서 받은 텍스트 그대로):
  ros2 service call /<scanner>/field_data sick_safetyscanners2_interfaces/srv/FieldData > field_front.txt
  ros2 run tf2_ros tf2_echo base_link front_laser_link > tf_front.txt     (몇 초 뒤 Ctrl-C)
  (뒤 스캐너도 같은 방법)

usage:
  python3 field_margins.py --front field_front.txt tf_front.txt --rear field_rear.txt tf_rear.txt \
      [--half 0.315] [--out OUTDIR]

출력:
  - 필드별 각 변(앞/뒤/왼/오) 여유 cm (몸체 변 위 1 cm 간격 표본의 최소/중앙/최대)
  - monitoring case 별 (앞+뒤 스캐너 합집합) protective / warning 여유 표
  - 꼭짓점 대각 여유, 몸체 변이 필드에 안 덮이는 구간(빈틈)
  - OUTDIR 이 있으면 case 별 PNG
여유 = 몸체 변(footprint, 기본 ±0.315 정사각)에서 바깥 법선 방향으로 필드가 끝나는 거리.
음수 = 그 자리에서 필드가 몸체 안쪽에서 끝남 (= 몸체 변이 필드에 안 덮임).
"""
import argparse
import math
import os
import re
import sys

import numpy as np

FIELD_RX = re.compile(r'Field\(ranges=\[([^\]]*)\],\s*start_angle=([-0-9.eE]+),\s*'
                      r'angular_resolution=([-0-9.eE]+),\s*protective_field=(True|False)\)')
CASE_RX = re.compile(r'MonitoringCase\(monitoring_case_number=(\d+),\s*fields=\[([^\]]*)\],\s*'
                     r'fields_valid=\[([^\]]*)\]\)')
DEV_RX = re.compile(r"device_name='([^']*)'")


def parse_fields(path):
    txt = open(path, encoding='utf-8', errors='replace').read()
    fields = []
    for m in FIELD_RX.finditer(txt):
        r = np.array([float(v) for v in m.group(1).split(',') if v.strip()])
        fields.append(dict(r=r, a0=float(m.group(2)), da=float(m.group(3)), prot=m.group(4) == 'True'))
    cases = {}
    for m in CASE_RX.finditer(txt):
        ids = [int(v) for v in m.group(2).split(',')]
        valid = [v.strip() == 'True' for v in m.group(3).split(',')]
        cases[int(m.group(1))] = [i for i, ok in zip(ids, valid) if ok]
    dev = DEV_RX.search(txt)
    return fields, cases, (dev.group(1) if dev else os.path.basename(path))


def parse_tf(path):
    txt = open(path, encoding='utf-8', errors='replace').read()
    t = re.search(r'Translation:\s*\[([^\]]*)\]', txt)
    q = re.search(r'Quaternion \(xyzw\)\s*\[([^\]]*)\]', txt)
    if not (t and q):
        sys.exit(f'{path}: Translation / Quaternion 줄을 못 찾음')
    tx, ty, tz = (float(v) for v in t.group(1).split(','))
    x, y, z, w = (float(v) for v in q.group(1).split(','))
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return np.array([tx, ty, tz]), R


def field_polygon(f, tf):
    """스캐너 원점 + 0 이 아닌 빔 끝점 → base_link 2D 다각형 (부채꼴).
    0 인 빔 = 감시 안 함: 원점으로 접어 다각형에서 뺀다."""
    t, R = tf
    n = len(f['r'])
    ang = f['a0'] + f['da'] * np.arange(n)
    pts = [t[:2]]
    for a, r in zip(ang, f['r']):
        if r <= 0.0:
            pts.append(t[:2])
            continue
        p = R @ np.array([r * math.cos(a), r * math.sin(a), 0.0]) + t
        pts.append(p[:2])
    pts.append(t[:2])
    return np.array(pts)


def inside(poly, x, y):
    """even-odd ray casting, 다각형 여러 개(합집합) 지원."""
    for P in poly:
        xs, ys = P[:, 0], P[:, 1]
        x2, y2 = np.roll(xs, -1), np.roll(ys, -1)
        c = ((ys > y) != (y2 > y)) & (x < (x2 - xs) * (y - ys) / np.where(y2 - ys == 0, 1e-12, y2 - ys) + xs)
        if np.count_nonzero(c) % 2 == 1:
            return True
    return False


def outward_extent(polys, px, py, nx, ny, step=0.001, dmax=2.5):
    """몸체 변 위 점 (px,py) 에서 바깥 법선 (nx,ny) 으로: 필드가 끝나는 거리.
    점이 필드 밖이면 안쪽으로 찾아 음수 (몸체 안에서 끝남) 또는 None (몇 cm 안에도 없음)."""
    if inside(polys, px, py):
        d = 0.0
        while d < dmax and inside(polys, px + nx * (d + step), py + ny * (d + step)):
            d += step
        return d
    d = 0.0
    while d < 0.10:
        d += step
        if inside(polys, px - nx * d, py - ny * d):
            return -d
    return None


SIDES = {  # 이름: (변 위 점 생성, 법선)
    'front': (lambda h, s: (h, s), (1.0, 0.0)),
    'rear': (lambda h, s: (-h, s), (-1.0, 0.0)),
    'left': (lambda h, s: (s, h), (0.0, 1.0)),
    'right': (lambda h, s: (s, -h), (0.0, -1.0)),
}


def side_profile(polys, half, side, ds=0.01):
    gen, (nx, ny) = SIDES[side]
    vals = []
    for s in np.arange(-half, half + 1e-9, ds):
        px, py = gen(half, s)
        vals.append((s, outward_extent(polys, px, py, nx, ny)))
    return vals


def corner_extent(polys, half):
    out = {}
    for name, sx, sy in (('FL', 1, 1), ('FR', 1, -1), ('RL', -1, 1), ('RR', -1, -1)):
        k = 1 / math.sqrt(2)
        out[name] = outward_extent(polys, sx * half, sy * half, sx * k, sy * k)
    return out


def fmt_profile(vals):
    good = [v for _, v in vals if v is not None]
    gaps = [s for s, v in vals if v is None or v < 0]
    if not good:
        return '   (필드 없음)'
    a = np.array(good) * 100
    txt = f'min {a.min():6.1f}  med {np.median(a):6.1f}  max {a.max():6.1f}'
    if gaps:
        txt += f'  | 몸체 변 미피복 {len(gaps)} 점 ({min(gaps)*100:+.0f}~{max(gaps)*100:+.0f} cm)'
    return txt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--front', nargs=2, metavar=('FIELD', 'TF'), required=True)
    ap.add_argument('--rear', nargs=2, metavar=('FIELD', 'TF'), required=True)
    ap.add_argument('--half', type=float, default=0.315, help='몸체 반폭 m (common_ammr.yaml footprint)')
    ap.add_argument('--out', default=None, help='PNG 저장 폴더')
    a = ap.parse_args()

    scn = {}
    for key, (fp, tp) in (('front', a.front), ('rear', a.rear)):
        fields, cases, dev = parse_fields(fp)
        tf = parse_tf(tp)
        scn[key] = dict(fields=fields, cases=cases, dev=dev, tf=tf,
                        polys=[field_polygon(f, tf) for f in fields])
        t, R = tf
        print(f'== {key}: {dev}  필드 {len(fields)} 개  case {len(cases)} 개  '
              f'TF ({t[0]:+.3f}, {t[1]:+.3f}, {t[2]:.3f}) R00={R[0,0]:+.3f} R22={R[2,2]:+.3f}')

    print(f'\n== 필드별 각 변 여유 cm (몸체 ±{a.half} m 기준, 그 스캐너 하나만)')
    for key, s in scn.items():
        for i, (f, P) in enumerate(zip(s['fields'], s['polys']), 1):
            kind = 'P' if f['prot'] else 'W'
            nz = np.count_nonzero(f['r'])
            print(f'-- {key} F{i:02d} [{kind}] 빔 {nz}/{len(f["r"])}')
            for side in SIDES:
                print(f'   {side:5s} {fmt_profile(side_profile([P], a.half, side))}')

    print('\n== monitoring case 별 (앞+뒤 합집합) 여유 cm')
    all_cases = sorted(set(scn['front']['cases']) | set(scn['rear']['cases']))
    groups = {}
    for c in all_cases:
        fi = scn['front']['cases'].get(c, [])
        ri = scn['rear']['cases'].get(c, [])
        groups.setdefault((tuple(fi), tuple(ri)), []).append(c)
    for (fi, ri), cs in groups.items():
        print(f'-- case {",".join(map(str, cs))}: front 필드 {list(fi)}  rear 필드 {list(ri)}')
        for want in (True, False):
            polys = [scn['front']['polys'][i - 1] for i in fi if scn['front']['fields'][i - 1]['prot'] == want]
            polys += [scn['rear']['polys'][i - 1] for i in ri if scn['rear']['fields'][i - 1]['prot'] == want]
            label = 'protective' if want else 'warning   '
            print(f'   {label}')
            for side in SIDES:
                print(f'     {side:5s} {fmt_profile(side_profile(polys, a.half, side))}')
            ce = corner_extent(polys, a.half)
            print('     corner(대각) ' + '  '.join(
                f'{k} {"없음" if v is None else f"{v*100:5.1f}"}' for k, v in ce.items()))
        if a.out:
            plot_case(a.out, cs, fi, ri, scn, a.half)


def plot_case(out, cs, fi, ri, scn, half):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(out, exist_ok=True)
    fig, ax = plt.subplots(figsize=(7, 7))
    for key, idx in (('front', fi), ('rear', ri)):
        for i in idx:
            f, P = scn[key]['fields'][i - 1], scn[key]['polys'][i - 1]
            col = 'tab:red' if f['prot'] else 'tab:orange'
            ax.fill(P[:, 0], P[:, 1], color=col, alpha=0.18 if f['prot'] else 0.08)
            ax.plot(P[:, 0], P[:, 1], color=col, lw=0.8, label=f'{key} F{i} {"P" if f["prot"] else "W"}')
        t = scn[key]['tf'][0]
        ax.plot(t[0], t[1], 'k^')
    ax.plot([half, half, -half, -half, half], [half, -half, -half, half, half], 'k-', lw=1.5, label='body')
    ax.set_aspect('equal')
    ax.grid(True, lw=0.3)
    ax.set_xlim(-1.0, 1.8)
    ax.set_ylim(-1.2, 1.2)
    ax.legend(fontsize=7, loc='upper right')
    ax.set_title(f'monitoring case {",".join(map(str, cs))}  (base_link, m)')
    fn = os.path.join(out, f'case_{"_".join(map(str, cs))}.png')
    fig.savefig(fn, dpi=130)
    plt.close(fig)
    print(f'     PNG {fn}')


if __name__ == '__main__':
    main()
