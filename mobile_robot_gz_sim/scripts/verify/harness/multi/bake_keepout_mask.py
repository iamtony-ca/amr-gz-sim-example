#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""통로망 지도용 filtered map(비용 가중 마스크) 굽기 — 현장 방식(사용자, 09-19) 재현.

[용어] editor.html 은 "keepout" 이라 부르지만 실제로는 완전 통행금지가 아니라 **cost 160 을 얹는 filtered map** 이다.
Nav2 KeepoutFilter 는 마스크 값을 그대로 costmap 에 얹으므로 플래너는 그 띠를 "가능하지만 비싼 길" 로 취급한다.

현장에서는 ROS-SLAM-Map-Editor 로 통로 **중앙선에 로봇 폭만큼** keepout 비용을 칠한 filtered map 을 만들고 map.cfg 의
map_nav2_filter 로 지정했다. 그러면 global path 가 중앙이 아니라 벽(차선) 쪽으로 생기고, 통로 중간에 waypoint 를 촘촘히
둘 필요가 없어진다. 여기서는 build_network.py 의 통로 사각형에서 중앙 띠를 계산해 같은 것을 만든다.

  python3 bake_keepout_mask.py --spec ring8d --src depot_carto_net --out depot_carto_net_keepout [--strip 0.63] [--value 95]

- 띠 폭 --strip: 로봇 폭(0.63). 교차로 사각형(통로끼리 겹치는 부분) 은 칠하지 않는다 (회전 경로가 지나야 하므로).
- --value: 마스크 픽셀값. 현장 editor.html 은 95 (점유 63 % → cost 160) 로 칠한다 (사용자 확인, 기본값). 0 = 완전 keepout.
  (editor.html 주석: 픽셀 94 → 확률 63.1 % → Cost 160. Cost = 1 + 확률×252, 픽셀 = 255 − (Cost−1)/252×255)
- yaml 은 mode: scale, occupied_thresh 0.99 / free_thresh 0.01 로 써서 중간값이 살아남게 한다.
"""
import argparse, os, sys, yaml
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from build_network import SPECS, MAPS


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--spec', default='ring8d'); ap.add_argument('--src', default='depot_carto_net')
    ap.add_argument('--out', default=None); ap.add_argument('--strip', type=float, default=0.63)
    ap.add_argument('--value', type=int, default=95)   # editor.html 과 동일: 픽셀 94~95 → 점유 63 % → cost 160
    a = ap.parse_args()
    out = a.out or (a.src + '_keepout')
    spec = SPECS[a.spec]
    y = yaml.safe_load(open(os.path.join(MAPS, a.src + '.yaml')))
    res = y['resolution']; ox, oy = y['origin'][:2]
    with open(os.path.join(MAPS, y['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'): line = f.readline()
        w, h = map(int, line.split()); f.readline(); f.read()
    mask = bytearray(b'\xff' * (w * h))          # 255 = keepout 없음
    cors = spec['corridors']

    def in_other(name, x, y_):
        for n, x0, x1, y0, y1 in cors:
            if n != name and x0 < x < x1 and y0 < y_ < y1:
                return True
        return False

    cells = 0
    hs = a.strip / 2.0
    for name, x0, x1, y0, y1 in cors:
        horizontal = (x1 - x0) >= (y1 - y0)
        if horizontal:
            yc = (y0 + y1) / 2.0
            rx = (x0, x1); ry = (yc - hs, yc + hs)
        else:
            xc = (x0 + x1) / 2.0
            rx = (xc - hs, xc + hs); ry = (y0, y1)
        for cx in range(int((rx[0] - ox) / res), int((rx[1] - ox) / res) + 1):
            for cy in range(int((ry[0] - oy) / res), int((ry[1] - oy) / res) + 1):
                wx, wy = ox + (cx + 0.5) * res, oy + (cy + 0.5) * res
                if in_other(name, wx, wy):
                    continue                   # 교차로 안은 비워 둔다
                r = h - 1 - cy
                if 0 <= r < h and 0 <= cx < w:
                    mask[r * w + cx] = a.value; cells += 1
    with open(os.path.join(MAPS, out + '.pgm'), 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h)); f.write(bytes(mask))
    my = {'image': out + '.pgm', 'resolution': res, 'origin': y['origin'], 'negate': 0,
          'mode': 'scale', 'occupied_thresh': 0.99, 'free_thresh': 0.01}
    with open(os.path.join(MAPS, out + '.yaml'), 'w') as f:
        yaml.safe_dump(my, f)
    print(f'{os.path.join(MAPS, out)}.pgm: 중앙 띠 {a.strip} m, 값 {a.value}, 셀 {cells}개')


if __name__ == '__main__':
    main()
