#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gz 월드에 정적 상자를 놓거나 지운다 (map 좌표로 지정).

goal 점유(is_goal_occupied) 를 만들려면 **정적 장애물**이어야 한다.
이웃 AMR 로는 안 된다 - path_validator 가 agent 로 잡으면 static 토픽의
goal 플래그를 강제로 false 로 실어 보내기 때문이다(배타 발행). 그래서
fleet_decision 의 goal 점유 상태머신은 agent 점유에 반응하지 않는다(GOAL-1).

    python3 place_box.py --at -4.0 2.0 --name goalbox
    python3 place_box.py --remove goalbox
    [09-28] 전용 월드: python3 place_box.py --world corridor_net --offset 0 0 --at -10 0.8 --name graze
"""
import argparse
import subprocess
import sys
import tempfile

GZ = "gz"
WORLD = "depot"
# obstacle_manager.py 의 실측값: gz = map + (5.8628, 0.1704)
OFF_X, OFF_Y = 5.8628, 0.1704

SDF = """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="c">
        <geometry><box><size>{s} {s} 0.8</size></box></geometry>
      </collision>
      <visual name="v">
        <geometry><box><size>{s} {s} 0.8</size></box></geometry>
        <material><ambient>0.9 0.2 0.2 1</ambient>
                  <diffuse>0.9 0.2 0.2 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""


def spawn(name, mx, my, size):
    gx, gy = mx + OFF_X, my + OFF_Y
    f = tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False)
    f.write(SDF.format(name=name, s=size))
    f.close()
    r = subprocess.run(
        [GZ, "service", "-s", f"/world/{WORLD}/create",
         "--reqtype", "gz.msgs.EntityFactory",
         "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
         "--req", f'sdf_filename: "{f.name}" name: "{name}" '
                  f'pose: {{position: {{x: {gx} y: {gy} z: 0.4}}}}'],
        capture_output=True, text=True)
    print(f"spawn {name} map=({mx}, {my}) gz=({gx:.4f}, {gy:.4f}) "
          f"size={size} -> {r.stdout.strip() or r.stderr.strip()}")
    return 0 if "data: true" in r.stdout else 1      # [09-28] gz service 는 실패해도 0 으로 끝난다


def remove(name):
    r = subprocess.run(
        [GZ, "service", "-s", f"/world/{WORLD}/remove",
         "--reqtype", "gz.msgs.Entity",
         "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
         "--req", f'name: "{name}" type: MODEL'],
        capture_output=True, text=True)
    print(f"remove {name} -> {r.stdout.strip() or r.stderr.strip()}")
    return 0 if "data: true" in r.stdout else 1


def main():
    global WORLD, OFF_X, OFF_Y
    ap = argparse.ArgumentParser()
    ap.add_argument("--at", nargs=2, type=float, metavar=("MX", "MY"))
    ap.add_argument("--name", default="goalbox")
    ap.add_argument("--size", type=float, default=0.7)
    ap.add_argument("--remove", metavar="NAME")
    # [09-28] 전용 월드(grid34 = corridor_net, map=gz 오프셋 0) 용
    ap.add_argument("--world", default=WORLD)
    ap.add_argument("--offset", nargs=2, type=float, metavar=("OX", "OY"), default=(OFF_X, OFF_Y))
    a = ap.parse_args()
    WORLD, (OFF_X, OFF_Y) = a.world, a.offset
    if a.remove:
        return remove(a.remove)
    if not a.at:
        ap.error("--at 또는 --remove 중 하나가 필요하다")
    return spawn(a.name, a.at[0], a.at[1], a.size)


if __name__ == "__main__":
    sys.exit(main())
