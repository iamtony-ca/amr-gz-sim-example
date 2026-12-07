#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[복수대] gz 월드에 박스로 **좁은 통로**를 만든다 (현장의 1.9 m 통로 재현).

지도(depot_carto)에는 없고 라이다로만 보이는 벽이라, 전역/지역 코스트맵의
obstacle_layer 가 잡는다 (롱런 P3 국면의 박스와 같은 경로). AMCL 은 벽을 모르지만
넓은 개활지에 놓으므로 위치추정에 영향은 작다.

  python3 build_corridor.py --x0 -9.5 --x1 -5.5 --y 2.0 --width 1.9 [--remove]

박스 한 변 0.7 m 를 벽 두께로 쓰고, 안쪽 면이 y ± width/2 가 되게 중심을 둔다.
좌표는 map 좌표 (place_box.py 가 gz 오프셋을 더한다).
"""
import argparse, os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
PLACE = os.path.join(HERE, "..", "..", "place_box.py")
BOX = 0.7

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--x0", type=float, default=-9.5); ap.add_argument("--x1", type=float, default=-5.5)
    ap.add_argument("--y", type=float, default=2.0); ap.add_argument("--width", type=float, default=1.9)
    ap.add_argument("--remove", action="store_true")
    a = ap.parse_args()
    n = int(round(abs(a.x1 - a.x0) / BOX)) + 1
    xs = [min(a.x0, a.x1) + i * BOX for i in range(n)]
    ys = (a.y - a.width / 2 - BOX / 2, a.y + a.width / 2 + BOX / 2)
    names = []
    for side, yy in enumerate(ys):
        for i, x in enumerate(xs):
            name = f"wall{side}_{i}"
            names.append(name)
            if a.remove:
                subprocess.run([sys.executable, PLACE, "--remove", name], check=False,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            else:
                r = subprocess.run([sys.executable, PLACE, "--at", f"{x:.3f}", f"{yy:.3f}", "--name", name,
                                    "--size", str(BOX)], capture_output=True, text=True)
                if r.returncode != 0:
                    print(f"  {name} 실패: {r.stderr.strip()[-120:]}")
    print(("제거" if a.remove else "설치") + f" {len(names)} 박스: x {min(xs):.1f}..{max(xs):.1f}, 벽 중심 y {ys[0]:.2f} / {ys[1]:.2f}"
          f" (안쪽 폭 {a.width} m)")
    return 0

if __name__ == "__main__": sys.exit(main())
