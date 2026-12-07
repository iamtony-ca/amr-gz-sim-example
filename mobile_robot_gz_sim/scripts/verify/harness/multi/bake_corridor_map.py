#!/usr/bin/env python3
"""build_corridor.py 가 gz 에 놓는 박스 벽과 같은 사각형을 정적 지도(pgm)에 구워 넣는다.
AMCL 이 벽을 보고, Nav2 정적 레이어도 벽을 알게 되어 현장(벽이 지도에 있음) 조건에 가깝다.

  python3 bake_corridor_map.py [--x0 -9.5 --x1 -5.5 --y 2.0 --width 2.0] [--src depot_carto] [--out depot_carto_corridor]
결과: <maps>/<out>.pgm + .yaml (image 만 바꾼 사본). 박스 배치는 build_corridor.py 와 동일(BOX 0.7, 벽 중심 y ± (width/2 + BOX/2)).
"""
import argparse, os, shutil, yaml
BOX = 0.7

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--x0', type=float, default=-9.5); ap.add_argument('--x1', type=float, default=-5.5)
    ap.add_argument('--y', type=float, default=2.0); ap.add_argument('--width', type=float, default=2.0)
    ap.add_argument('--src', default='depot_carto'); ap.add_argument('--out', default='depot_carto_corridor')
    a = ap.parse_args()
    maps = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'maps')
    maps = os.path.abspath(maps)
    y = yaml.safe_load(open(os.path.join(maps, a.src + '.yaml')))
    res = y['resolution']; ox, oy = y['origin'][:2]
    with open(os.path.join(maps, y['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'): line = f.readline()
        w, h = map(int, line.split()); maxv = f.readline(); data = bytearray(f.read())
    n = int(round(abs(a.x1 - a.x0) / BOX)) + 1
    xs = [min(a.x0, a.x1) + i * BOX for i in range(n)]
    ys = (a.y - a.width / 2 - BOX / 2, a.y + a.width / 2 + BOX / 2)
    cells = 0
    for yy in ys:
        for x in xs:
            for cx in range(int((x - BOX / 2 - ox) / res), int((x + BOX / 2 - ox) / res) + 1):
                for cy in range(int((yy - BOX / 2 - oy) / res), int((yy + BOX / 2 - oy) / res) + 1):
                    r = h - 1 - cy
                    if 0 <= r < h and 0 <= cx < w:
                        data[r * w + cx] = 0; cells += 1
    out_pgm = os.path.join(maps, a.out + '.pgm')
    with open(out_pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n' % (w, h)); f.write(maxv); f.write(bytes(data))
    y['image'] = a.out + '.pgm'
    with open(os.path.join(maps, a.out + '.yaml'), 'w') as f:
        yaml.safe_dump(y, f)
    print(f'{out_pgm}: 박스 {2 * n}개, 셀 {cells}개 칠함 (x {min(xs):.1f}..{max(xs):.1f}, 벽 중심 y {ys[0]:.2f}/{ys[1]:.2f})')

if __name__ == '__main__':
    main()
