#!/usr/bin/env python3
"""[S8] launch 파일을 프로세스를 띄우지 않고 따라가서, 조건이 참인 Node 마다 기록 한 줄을 낸다 (컨테이너, ROS env 뒤).

  python3 launch_walk.py <launch 파일> [KEY:=VAL ...] [--only PKG/EXE[,PKG/EXE]] [--dump-dir DIR] [--timers]
출력 (Node 마다 한 줄, 실행 순서):
  node <pkg>/<exe> name=<이름> ns=<ns> output=<output> args=[...] params={...} remap=[...] scope=<include 깊이>
  - 긴 값 (> 160 자: robot_description, gz create -string 의 URDF) 은 sha256:<16>/<bytes> 로 줄인다 (--dump-dir 면 파일로도).
  - params 는 dict 파라미터만 (파일 파라미터는 경로 이름만 file:<basename>).
따라가는 것: DeclareLaunchArgument, SetLaunchConfiguration, IncludeLaunchDescription (launch 인자 → 설정), GroupAction
(scoped push/pop 포함), OpaqueFunction, 환경 동작, condition. 따라가지 않는 것: RegisterEventHandler, (기본) TimerAction,
Node 아닌 ExecuteProcess (줄 'proc' 로 명령 첫 낱말만). 끝 줄: 'scope_leak <키>=<값>' — 맨 위 문맥에 남은 launch 설정 중
--watch 로 준 키 (기본 robot_model,rsp,robot_description,use_sim_time,namespace) 가 시작 값과 달라졌으면 적는다.
기본값 불변 확인: 바꾸기 전 트리 (git archive) 와 새 트리를 같은 인자로 걸어 줄을 diff 한다 (S8_DESIGN.md 5장).
"""
import hashlib
import importlib.util
import os
import sys

from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

LONG = 160


def short(v, dump, tag):
    s = v if isinstance(v, str) else repr(v)
    if len(s) <= LONG:
        return s
    h = hashlib.sha256(s.encode()).hexdigest()
    if dump:
        os.makedirs(dump, exist_ok=True)
        with open(os.path.join(dump, f"{tag}_{h[:16]}.txt"), "w") as f:
            f.write(s)
    return f"sha256:{h[:16]}/{len(s)}"


def subs(ctx, v):
    if v is None:
        return None
    return perform_substitutions(ctx, normalize_to_list_of_substitutions(v))


def node_line(n, ctx, depth, dump, idx):
    g = lambda a: getattr(n, a, None)   # noqa: E731
    pkg, exe = subs(ctx, g("_Node__package")), subs(ctx, g("_Node__node_executable"))
    name, ns = subs(ctx, g("_Node__node_name")), subs(ctx, g("_Node__node_namespace"))
    out = g("_ExecuteLocal__output")
    out = subs(ctx, out) if out is not None and not isinstance(out, (str, dict)) else out
    args = [short(subs(ctx, a), dump, f"n{idx}_arg") for a in (g("_Node__arguments") or [])]
    params = {}
    for p in evaluate_parameters(ctx, g("_Node__parameters") or []):
        if isinstance(p, dict):
            for k, v in p.items():
                params[k] = short(v, dump, f"n{idx}_{k}") if isinstance(v, str) else v
        else:
            params[f"file:{os.path.basename(str(p))}"] = True
    remap = [(subs(ctx, a), subs(ctx, b)) for a, b in (g("_Node__remappings") or [])]
    return (f"node {pkg}/{exe} name={name} ns={ns} output={out} args={args} "
            f"params={dict(sorted(params.items()))} remap={remap} scope={depth}")


def walk(ents, ctx, depth, st):
    for e in ents or []:
        if e is None:
            continue
        cond = getattr(e, "condition", None)
        if cond is not None and not cond.evaluate(ctx):
            continue
        if isinstance(e, Node):
            pe = (subs(ctx, getattr(e, "_Node__package", None)) or "") + "/" + (subs(ctx, getattr(e, "_Node__node_executable", None)) or "")
            if not st["only"] or pe in st["only"]:
                st["idx"] += 1
                print(node_line(e, ctx, depth, st["dump"], st["idx"]))
            continue
        if isinstance(e, ExecuteProcess):
            try:
                c = e.process_description.cmd if hasattr(e, "process_description") else []
                first = subs(ctx, c[0]) if c else "?"
            except Exception as x:   # noqa: BLE001
                first = f"?({x.__class__.__name__})"
            if not st["only"]:
                print(f"proc {os.path.basename(str(first))} scope={depth}")
            continue
        if isinstance(e, RegisterEventHandler):
            continue
        if isinstance(e, TimerAction):
            if st["timers"]:
                walk(e.actions, ctx, depth, st)
            continue
        if isinstance(e, LaunchDescription):
            walk(e.entities, ctx, depth, st)
            continue
        if isinstance(e, IncludeLaunchDescription):
            try:
                walk(e.execute(ctx), ctx, depth + 1, st)
            except Exception as x:   # noqa: BLE001
                print(f"include_error {e.launch_description_source.location} {x.__class__.__name__}: {x}")
                st["err"] += 1
            continue
        if isinstance(e, (GroupAction, OpaqueFunction, DeclareLaunchArgument)) or hasattr(e, "execute"):
            r = e.execute(ctx)
            walk(r, ctx, depth + (1 if isinstance(e, GroupAction) else 0), st)
            continue
        if isinstance(e, LaunchDescriptionEntity):
            walk(e.describe_sub_entities(), ctx, depth, st)


def main(argv):
    path, over, only, dump, timers = None, {}, set(), None, False
    watch = ["robot_model", "rsp", "robot_description", "use_sim_time", "namespace"]
    it = iter(argv)
    for a in it:
        if a == "--only":
            only = set(next(it).split(","))
        elif a == "--dump-dir":
            dump = next(it)
        elif a == "--timers":
            timers = True
        elif a == "--watch":
            watch = next(it).split(",")
        elif ":=" in a:
            k, v = a.split(":=", 1)
            over[k] = v
        elif path is None:
            path = a
        else:
            sys.exit(f"인자? {a}")
    if not path:
        sys.exit(__doc__)
    spec = importlib.util.spec_from_file_location("m_" + os.path.basename(path).replace(".", "_"), path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    ctx.extend_locals({"current_launch_file_path": os.path.abspath(path),
                       "current_launch_file_directory": os.path.dirname(os.path.abspath(path))})
    ctx.launch_configurations.update(over)
    st = {"only": only, "dump": dump, "timers": timers, "idx": 0, "err": 0}
    walk(ld.entities, ctx, 0, st)
    top = dict(ctx.launch_configurations)
    for k in watch:
        if k in over and top.get(k) != over[k]:
            print(f"scope_leak {k}={short(top.get(k), None, 'leak')} (준 값 {over[k]})")
        elif k not in over and k in top and k not in {getattr(e, 'name', None) for e in ld.entities if isinstance(e, DeclareLaunchArgument)}:
            print(f"scope_leak {k}={short(top.get(k), None, 'leak')} (맨 위에서 선언 안 함)")
    print(f"walk_done nodes={st['idx']} include_errors={st['err']} args={' '.join(f'{k}:={v}' for k, v in sorted(over.items()))}")
    return 1 if st["err"] else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
