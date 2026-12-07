#!/usr/bin/env python3
"""sweep 용 지도를 maps/ 에 만든다.

1) open20_r005 / open20_r003 : 20x20 m 빈 공간 + 테두리 벽(0.2 m), 해상도 0.05 / 0.03
   + 같은 크기의 전부-free keepout mask (lane_filter 를 현장과 같은 설정으로 살려 두기 위해)
2) net_grid34_r003 (+ _keepout) : sim grid34 지도(0.05)를 nearest 로 0.03 으로 다시 뽑은 것
   (현장 해상도 0.03 에서의 primitive 크기 차이를 보기 위해). 원본은 건드리지 않는다.

사용: python3 make_maps.py
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'maps')
SIM_MAPS = _SP.PKG + '/maps'


def write_pgm(path, a):
    h, w = a.shape
    with open(path, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(a.astype(np.uint8).tobytes())


def read_pgm(path):
    d = open(path, 'rb').read()
    parts = d.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(parts[4], dtype=np.uint8)[:w * h].reshape(h, w).copy()


def write_yaml(path, image, res, origin, mask=False):
    with open(path, 'w') as f:
        f.write(f'image: {image}\n')
        if mask:
            f.write('mode: scale\n')
            f.write(f'resolution: {res}\norigin: [{origin[0]}, {origin[1]}, 0.0]\n')
            f.write('negate: 0\noccupied_thresh: 0.99\nfree_thresh: 0.01\n')
        else:
            f.write(f'resolution: {res}\norigin: [{origin[0]}, {origin[1]}, 0.0]\n')
            f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def open_map(size_m, res, wall_m=0.2):
    n = int(round(size_m / res))
    a = np.full((n, n), 254, np.uint8)
    k = max(1, int(round(wall_m / res)))
    a[:k, :] = 0
    a[-k:, :] = 0
    a[:, :k] = 0
    a[:, -k:] = 0
    return a


def main():
    os.makedirs(OUT, exist_ok=True)
    for res, tag in ((0.05, 'r005'), (0.03, 'r003')):
        a = open_map(20.0, res)
        name = f'open20_{tag}'
        origin = (-10.0, -10.0)
        write_pgm(os.path.join(OUT, name + '.pgm'), a)
        write_yaml(os.path.join(OUT, name + '.yaml'), name + '.pgm', res, origin)
        m = np.full_like(a, 255)
        write_pgm(os.path.join(OUT, name + '_keepout.pgm'), m)
        write_yaml(os.path.join(OUT, name + '_keepout.yaml'), name + '_keepout.pgm', res, origin, mask=True)
        print('wrote', name, a.shape)

    # grid34 0.05 -> 0.03 (nearest)
    src = read_pgm(os.path.join(SIM_MAPS, 'net_grid34.pgm'))
    srck = read_pgm(os.path.join(SIM_MAPS, 'net_grid34_keepout.pgm'))
    h, w = src.shape
    r0, r1 = 0.05, 0.03
    nh, nw = int(round(h * r0 / r1)), int(round(w * r0 / r1))
    # pgm 행 0 = 지도 위쪽. 셀 중심 기준 nearest.
    xx = np.minimum(((np.arange(nw) + 0.5) * r1 / r0).astype(int), w - 1)
    # 위쪽 정렬이 아니라 아래쪽(origin) 정렬이 맞으므로 행은 뒤집어서 계산
    ys = (h - 1) - np.minimum((((nh - 1 - np.arange(nh)) + 0.5) * r1 / r0).astype(int), h - 1)
    for arr, name, mask in ((src, 'net_grid34_r003', False), (srck, 'net_grid34_r003_keepout', True)):
        b = arr[np.ix_(ys, xx)]
        write_pgm(os.path.join(OUT, name + '.pgm'), b)
        write_yaml(os.path.join(OUT, name + '.yaml'), name + '.pgm', r1, (-20.05, -6.05), mask=mask)
        print('wrote', name, b.shape)


if __name__ == '__main__':
    main()
