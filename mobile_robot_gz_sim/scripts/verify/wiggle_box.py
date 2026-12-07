#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""정적 상자를 검출 경계 안팎으로 미세하게 왕복시켜 '진동'을 만든다.

gz sim 의 costmap 은 안정적이라, 고정된 상자는 깜빡임이 아니라 끊김 없는
차단을 만든다. 현장 증상(경로가 lethal cost 에 아슬아슬하게 걸쳐 차단 판정이
깜빡임)을 만들려면 상자를 검출 경계 안팎으로 조금씩 움직여야 한다.

실측 경계 (footprint 반폭 0.315 + 박스 반폭 0.15 = 0.465):
    offset 0.40 / 0.43 / 0.46 -> 검출,  0.52 -> 경계,  0.55 -> 미검출

  python3 wiggle_box.py --name gzbox --near 0.44 --far 0.56 --period 4.0 --dur 120
"""
import argparse
import subprocess
import sys
import time

GZ = "gz"
WORLD = "depot"
OFF_X, OFF_Y = 5.8628, 0.1704      # place_box.py 와 동일한 실측 오프셋


def set_pose(name, mx, my, yaw_z=0.4):
    gx, gy = mx + OFF_X, my + OFF_Y
    r = subprocess.run(
        [GZ, "service", "-s", f"/world/{WORLD}/set_pose",
         "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
         "--timeout", "2000",
         "--req", f'name: "{name}" position: {{x: {gx} y: {gy} z: {yaw_z}}}'],
        capture_output=True, text=True)
    return "true" in (r.stdout or "").lower()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="gzbox")
    ap.add_argument("--leg-x", type=float, default=-1.0, help="경로 중심선 x")
    ap.add_argument("--y", type=float, required=True, help="상자 y (map)")
    ap.add_argument("--near", type=float, default=0.44, help="검출되는 offset")
    ap.add_argument("--far", type=float, default=0.56, help="검출 안 되는 offset")
    ap.add_argument("--period", type=float, default=4.0, help="한 쪽에 머무는 시간")
    ap.add_argument("--dur", type=float, default=120.0)
    a = ap.parse_args()

    end = time.time() + a.dur
    near = True
    n = 0
    while time.time() < end:
        off = a.near if near else a.far
        ok = set_pose(a.name, a.leg_x + off, a.y)
        n += 1
        print(f"[{time.strftime('%H:%M:%S')}] offset={off:.2f} "
              f"({'검출쪽' if near else '미검출쪽'}) -> {'ok' if ok else 'FAIL'}",
              flush=True)
        near = not near
        time.sleep(a.period)
    print(f"왕복 {n}회 완료")
    return 0


if __name__ == "__main__":
    sys.exit(main())
