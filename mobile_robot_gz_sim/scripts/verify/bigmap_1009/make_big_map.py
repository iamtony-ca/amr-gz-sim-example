#!/usr/bin/env python3
"""[10-09 W1 큰 지도 확장 시험] sim 지도를 해상도 0.03 으로 다시 뽑고, 같은 원점에서 +x·+y 쪽으로 원본을 타일로 반복해 크기만 키운다.
로봇은 원점 쪽 첫 타일 (= 원본 지도 자리) 에서 그대로 달린다. 지도 밖 타일은 장애물 밀도를 현장처럼 두려고 원본을 반복한다.

  make_big_map.py <원본.yaml> <출력 접두> --res 0.03 --size-m 600 300   (--size-m 생략 = 원본 넓이 그대로)
  → <접두>.pgm / <접두>.yaml (원점·임계값·mode 는 원본 그대로, image·resolution 만 바뀜)
"""
import argparse, math, os, sys
import numpy as np
import yaml


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    toks, i = [], 0
    while len(toks) < 4:                       # P5 W H MAX (주석 # 건너뜀)
        while data[i:i+1].isspace(): i += 1
        if data[i:i+1] == b'#':
            while data[i:i+1] not in (b'\n', b''): i += 1
            continue
        j = i
        while not data[j:j+1].isspace(): j += 1
        toks.append(data[i:j]); i = j
    i += 1
    assert toks[0] == b'P5' and int(toks[3]) == 255, toks
    w, h = int(toks[1]), int(toks[2])
    return np.frombuffer(data, dtype=np.uint8, count=w*h, offset=i).reshape(h, w)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src_yaml'); ap.add_argument('out_prefix')
    ap.add_argument('--res', type=float, default=0.03)
    ap.add_argument('--size-m', type=float, nargs=2, metavar=('W', 'H'))
    a = ap.parse_args()
    y = yaml.safe_load(open(a.src_yaml))
    src = read_pgm(os.path.join(os.path.dirname(os.path.abspath(a.src_yaml)), y['image']))
    h0, w0 = src.shape; r0 = float(y['resolution'])
    # 1) 같은 넓이를 새 해상도로 (최근접). 행 0 = 위쪽 (y 최대).
    w1, h1 = int(round(w0 * r0 / a.res)), int(round(h0 * r0 / a.res))
    cx = np.minimum(((np.arange(w1) + 0.5) * a.res / r0).astype(np.int64), w0 - 1)
    cy_b = np.minimum(((np.arange(h1) + 0.5) * a.res / r0).astype(np.int64), h0 - 1)   # 아래에서부터
    tile = src[(h0 - 1 - cy_b)[::-1]][:, cx]                                          # 행 0 = 위쪽
    # 2) +x·+y 로 반복 (원본은 왼쪽 아래 = 원점 자리)
    if a.size_m:
        W, H = int(math.ceil(a.size_m[0] / a.res)), int(math.ceil(a.size_m[1] / a.res))
    else:
        W, H = w1, h1
    ry = (np.arange(H)[::-1]) % h1          # 큰 지도 행 r (위=0) 의 아래로부터 거리 → 타일 아래로부터 행
    big = tile[(h1 - 1 - ry)][:, np.arange(W) % w1]
    out_pgm = a.out_prefix + '.pgm'
    with open(out_pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (W, H)); f.write(np.ascontiguousarray(big).tobytes())
    y2 = dict(y); y2['image'] = os.path.basename(out_pgm); y2['resolution'] = a.res
    yaml.safe_dump(y2, open(a.out_prefix + '.yaml', 'w'), default_flow_style=None)
    print(f"{a.out_prefix}: {W}x{H} @ {a.res} = {W*H/1e6:.1f} M셀 ({W*a.res:.0f} x {H*a.res:.0f} m), 원본 {w0}x{h0} @ {r0}")


if __name__ == '__main__':
    main()
