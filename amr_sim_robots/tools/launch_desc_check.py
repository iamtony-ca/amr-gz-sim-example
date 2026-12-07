#!/usr/bin/env python3
"""[S6 c4] launch 파일의 robot_state_publisher robot_description 을 판 없이 펼쳐 sha256 을 낸다 (컨테이너, SW env.sh 뒤).

  python3 launch_desc_check.py <launch 파일> [KEY:=VAL ...]       예: .../simulation.launch.py sim_backend:=isaac robot_model:=simple
출력: 줄마다 'rsp <노드 이름> sha256=<64> bytes=<n> links=<n> meshes=<n> xacro=<경로>'. 노드는 LaunchDescription 맨 위 Node 만
(spawn_robot·simulation 의 RSP 가 그렇다). 조건 (IfCondition) 은 보지 않고 robot_description 만 펼친다.
기본값이 안 바뀌었는지: 바꾸기 전 파일 (git show <commit>:<경로> 를 같은 폴더에 사본) 과 새 파일의 sha 가 같은지 본다.
"""
import hashlib
import importlib.util
import os
import sys

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

path = sys.argv[1]
over = dict(a.split(":=", 1) for a in sys.argv[2:])
spec = importlib.util.spec_from_file_location("m_" + os.path.basename(path).replace(".", "_"), path)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
ld = mod.generate_launch_description()
ctx = LaunchContext()
for e in ld.entities:
    if isinstance(e, DeclareLaunchArgument) and e.default_value is not None:
        ctx.launch_configurations[e.name] = perform_substitutions(ctx, e.default_value)
ctx.launch_configurations.update(over)
n = 0
for e in ld.entities:
    if not isinstance(e, Node):
        continue
    params = evaluate_parameters(ctx, e._Node__parameters)
    for p in params:
        if isinstance(p, dict) and "robot_description" in p:
            d = p["robot_description"]
            d = d if isinstance(d, str) else str(d)
            nm = getattr(e, "_Node__node_name", None)
            nm = nm if nm is None or isinstance(nm, str) else perform_substitutions(ctx, nm)
            print(f"rsp {nm} sha256={hashlib.sha256(d.encode()).hexdigest()} bytes={len(d)} links={d.count('<link ')} "
                  f"meshes={d.count('<mesh')} args={' '.join(f'{k}:={v}' for k, v in sorted(over.items()))}")
            n += 1
if not n:
    sys.exit("robot_description 을 가진 Node 가 없다")
