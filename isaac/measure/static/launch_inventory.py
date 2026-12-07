#!/usr/bin/env python3
"""[S9 항목 3, 설계 7장 T5] launch 정적 목록 — 프로세스를 띄우지 않고 launch 를 따라가서 Node 마다 속성과 effective params 를 JSON 으로 낸다.
(컨테이너, ROS env 뒤. SR amr_sim_robots/tools/launch_walk.py 의 걸음 + 속성·전역 param·환경·effective 풀기)

  python3 -B launch_inventory.py <launch 파일> [KEY:=VAL ...] --out <json>          목록 (TimerAction 도 따라간다)
  python3 -B launch_inventory.py --diff <A json> <B json> [--expect-diff 노드:필드,...]  대조 (rc 0 = 같음, 1 = 다름)

Node 기록: pkg·exe·name·ns·output·emulate_tty·respawn·respawn_delay·arguments·ros_arguments·remap·additional_env·
  env_delta (그 노드가 받는 환경 중 걸음 시작과 다른 키 — SetEnvironmentVariable·AppendEnvironmentVariable·additional_env 합침)·
  param_sources (명령줄 순서: 전역 '-p' (SetParameter) → 전역 파일 → 노드 params 파일·dict)·
  effective (그 순서대로 합친 값. 파일은 '/**'·'**'·'/<이름>'·'<이름>' 최상위 키의 ros__parameters 를 점 이름으로 편다. '-p' 값은 yaml 로 읽는다 — rcl 과 같게)·
  scope (include·group 깊이), order (기동 순서).
대조는 param_sources 를 비교하지 않는다 (전달 방식만 다른 것은 같다고 본다 — 예: use_sim_time 을 dict 로 주나 SetParameter 로 주나). 임시 파일 경로는 정규화.
걸음이 OpaqueFunction 을 실행하므로 SIM_EFFECTIVE_DIR·TMPDIR 를 임시 폴더로 주고 부를 것 (파일을 쓴다).
"""
import importlib.util
import json
import os
import re
import sys

sys.dont_write_bytecode = True


def _launch_imports():
    global LaunchContext, LaunchDescription, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
    global RegisterEventHandler, TimerAction, DeclareLaunchArgument, LaunchDescriptionEntity, Node, evaluate_parameters
    global normalize_to_list_of_substitutions, perform_substitutions
    from launch import LaunchContext, LaunchDescription  # noqa: F401
    from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,  # noqa: F401
                                OpaqueFunction, RegisterEventHandler, TimerAction)
    from launch.launch_description_entity import LaunchDescriptionEntity  # noqa: F401
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions  # noqa: F401
    from launch_ros.actions import Node  # noqa: F401
    from launch_ros.utilities import evaluate_parameters  # noqa: F401


def subs(ctx, v):
    if v is None:
        return None
    if isinstance(v, (bool, int, float)):
        return v
    return perform_substitutions(ctx, normalize_to_list_of_substitutions(v))


def _plain(v):
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    return v


def flatten(d, pre=''):
    out = {}
    for k, v in (d or {}).items():
        if isinstance(v, dict):
            out.update(flatten(v, f'{pre}{k}.'))
        else:
            out[f'{pre}{k}'] = _plain(v)
    return out


def file_params(path, name, ns):
    import yaml
    full = (ns.rstrip('/') if ns and ns != '/' else '') + '/' + name
    try:
        d = yaml.safe_load(open(path)) or {}
    except Exception as e:   # noqa: BLE001
        return {'<읽기 실패>': f'{e.__class__.__name__}: {e}'}
    out = {}
    for key in ('/**', '**', full.lstrip('/'), full):     # 뒤가 이긴다 (rcl: 같은 파일에서 구체적 이름이 wildcard 뒤에 오면 덮음 — 여기서는 순서 고정)
        blk = d.get(key)
        if isinstance(blk, dict) and isinstance(blk.get('ros__parameters'), dict):
            out.update(flatten(blk['ros__parameters']))
    return out


def node_record(n, ctx, depth, env0, order):
    import yaml
    g = lambda a: getattr(n, a, None)   # noqa: E731
    pkg, exe = subs(ctx, g('_Node__package')), subs(ctx, g('_Node__node_executable'))
    name, ns = subs(ctx, g('_Node__node_name')), subs(ctx, g('_Node__node_namespace'))
    base_ns = ctx.launch_configurations.get('ros_namespace', None)
    out = g('_ExecuteLocal__output')
    out = subs(ctx, out) if out is not None and not isinstance(out, (str, dict)) else out
    pd = g('_ExecuteLocal__process_description')
    add_env = {}
    ae = getattr(pd, '_Executable__additional_env', None) or []
    for k, v in (ae.items() if isinstance(ae, dict) else ae):
        add_env[subs(ctx, k)] = subs(ctx, v)
    env_now = dict(ctx.environment)
    env_now.update(add_env)
    env_delta = {k: v for k, v in env_now.items() if env0.get(k) != v}
    env_delta.update({k: None for k in env0 if k not in env_now})
    srcs, eff = [], {}
    for p in ctx.launch_configurations.get('global_params', None) or []:
        if isinstance(p, tuple):
            k, v = p
            k = subs(ctx, k) if not isinstance(k, str) else k
            sv = f'{v}' if isinstance(v, (bool, int, float, str)) else subs(ctx, v)
            val = yaml.safe_load(str(sv)) if str(sv) != '' else ''
            srcs.append(['-p', k, str(sv)])
            eff[k] = _plain(val)
        else:
            srcs.append(['global_file', os.path.abspath(str(p))])
            eff.update(file_params(os.path.abspath(str(p)), name or '', ns or ''))
    for p in evaluate_parameters(ctx, g('_Node__parameters') or []):
        if isinstance(p, dict):
            dd = flatten({str(k): v for k, v in p.items()})
            srcs.append(['dict', dd])
            eff.update(dd)
        else:
            path = os.path.abspath(str(p))
            srcs.append(['file', path])
            eff.update(file_params(path, name or '', ns or ''))
    rd = g('_ExecuteLocal__respawn_delay')
    return {
        'order': order, 'pkg': pkg, 'exe': exe, 'name': name, 'ns': ns, 'base_ns': base_ns, 'output': out,
        'emulate_tty': g('_ExecuteLocal__emulate_tty'), 'respawn': subs(ctx, g('_ExecuteLocal__respawn')) if g('_ExecuteLocal__respawn') is not None else None,
        'respawn_delay': float(rd) if rd is not None else None,
        'arguments': [subs(ctx, a) for a in (g('_Node__arguments') or [])],
        'ros_arguments': [subs(ctx, a) for a in (g('_Node__ros_arguments') or [])],
        'remap': [[subs(ctx, a), subs(ctx, b)] for a, b in (g('_Node__remappings') or [])],
        'additional_env': add_env, 'env_delta': env_delta, 'param_sources': srcs, 'effective': dict(sorted(eff.items())),
        'scope': depth,
    }


def walk(ents, ctx, depth, st):
    for e in ents or []:
        if e is None:
            continue
        cond = getattr(e, 'condition', None)
        if cond is not None and not cond.evaluate(ctx):
            continue
        if isinstance(e, Node):
            st['order'] += 1
            st['nodes'].append(node_record(e, ctx, depth, st['env0'], st['order']))
            continue
        if isinstance(e, ExecuteProcess):
            try:
                c = e.process_description.cmd if hasattr(e, 'process_description') else []
                first = subs(ctx, c[0]) if c else '?'
            except Exception as x:   # noqa: BLE001
                first = f'?({x.__class__.__name__})'
            st['procs'].append([os.path.basename(str(first)), depth])
            continue
        if isinstance(e, RegisterEventHandler):
            continue
        if isinstance(e, TimerAction):
            walk(e.actions, ctx, depth, st)
            continue
        if isinstance(e, LaunchDescription):
            walk(e.entities, ctx, depth, st)
            continue
        if isinstance(e, IncludeLaunchDescription):
            try:
                walk(e.execute(ctx), ctx, depth + 1, st)
            except Exception as x:   # noqa: BLE001
                st['errors'].append(f'include {e.launch_description_source.location} {x.__class__.__name__}: {x}')
            continue
        if isinstance(e, (GroupAction, OpaqueFunction, DeclareLaunchArgument)) or hasattr(e, 'execute'):
            walk(e.execute(ctx), ctx, depth + (1 if isinstance(e, GroupAction) else 0), st)
            continue
        if isinstance(e, LaunchDescriptionEntity):
            walk(e.describe_sub_entities(), ctx, depth, st)


def inventory(path, over):
    _launch_imports()
    spec = importlib.util.spec_from_file_location('m_' + os.path.basename(path).replace('.', '_'), path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    ctx.extend_locals({'current_launch_file_path': os.path.abspath(path),
                       'current_launch_file_directory': os.path.dirname(os.path.abspath(path))})
    ctx.launch_configurations.update(over)
    st = {'nodes': [], 'procs': [], 'errors': [], 'order': 0, 'env0': dict(ctx.environment)}
    try:
        walk(ld.entities, ctx, 0, st)
    except Exception as x:   # noqa: BLE001
        st['errors'].append(f'walk {x.__class__.__name__}: {x}')
    top_global = ctx.launch_configurations.get('global_params', None)
    return {'launch': os.path.abspath(path), 'args': over, 'nodes': st['nodes'], 'procs': st['procs'], 'errors': st['errors'],
            'global_params_leak': [str(x) for x in (top_global or [])]}


# ---------- 대조 ----------
NORM = [
    (re.compile(r'/tmp/[^\s\'"]*?(launch_params_|tmp)[A-Za-z0-9_]+(\.yaml)?'), '<TMPFILE>'),
    (re.compile(r'(/tmp/)?[A-Za-z0-9_.]*inv_tmp\.[A-Za-z0-9]+/[^\s\'"]*'), '<TMPDIR>/X'),
    (re.compile(r'carto_lua_[A-Za-z0-9_]+'), 'carto_lua_X'),
    (re.compile(r'[^\s\'"]*/eff_[A-Za-z0-9_]+/'), '<OUT>/eff_X/'),      # 걸음마다 다른 SIM_EFFECTIVE_DIR (static_i3.sh 의 <출력>/eff_<태그>)
]
FIELDS = ('pkg', 'exe', 'ns', 'base_ns', 'output', 'emulate_tty', 'respawn', 'respawn_delay', 'arguments', 'ros_arguments',
          'remap', 'env_delta', 'effective')


def _n(v):
    s = json.dumps(v, sort_keys=True, ensure_ascii=False)
    for rx, rep in NORM:
        s = rx.sub(rep, s)
    return s


def diff(a_path, b_path, expect=()):
    A, B = json.load(open(a_path)), json.load(open(b_path))
    bad, lines = 0, []
    for nm, X in (('A', A), ('B', B)):
        if X['errors']:
            lines.append(f'FAIL {nm} 걸음 오류 {X["errors"]}'); bad += 1
        if X['global_params_leak']:
            lines.append(f'FAIL {nm} 맨 위에 전역 param 이 남음 (scoped 밖으로 샘) {X["global_params_leak"]}'); bad += 1
    an, bn = [x['name'] for x in A['nodes']], [x['name'] for x in B['nodes']]
    lines.append(f"{'SAME' if an == bn else 'DIFF'} 노드 순서 A {len(an)} B {len(bn)}")
    if an != bn:
        bad += 1
        lines.append(f'   A 만 {[x for x in an if x not in bn]} B 만 {[x for x in bn if x not in an]}')
        if sorted(an) == sorted(bn):
            lines.append(f'   (같은 집합, 순서만) A {an}\n   B {bn}')
    bi = {x['name']: x for x in B['nodes']}
    exp = {tuple(e.split(':', 1)) for e in expect}
    for x in A['nodes']:
        y = bi.get(x['name'])
        if y is None:
            continue
        for f in FIELDS:
            if _n(x.get(f)) != _n(y.get(f)):
                tag = 'EXPECT' if (x['name'], f) in exp or ('*', f) in exp else 'DIFF'
                bad += tag == 'DIFF'
                if f == 'effective':
                    ka, kb = x[f], y[f]
                    ks = sorted(k for k in set(ka) | set(kb) if _n(ka.get(k, '<없음>')) != _n(kb.get(k, '<없음>')))
                    lines.append(f"{tag} {x['name']} effective {len(ks)} 키: " + '; '.join(f'{k}: {ka.get(k, "<없음>")!r} → {kb.get(k, "<없음>")!r}' for k in ks[:8]))
                else:
                    lines.append(f"{tag} {x['name']} {f}: {_n(x.get(f))} → {_n(y.get(f))}")
        if _n(x['param_sources']) != _n(y['param_sources']):
            lines.append(f"INFO {x['name']} param_sources (전달 방식, 대조 밖): A {[s[0] for s in x['param_sources']]} B {[s[0] for s in y['param_sources']]}")
    same_eff = sum(1 for x in A['nodes'] if x['name'] in bi and _n(x['effective']) == _n(bi[x['name']]['effective']))
    lines.append(f'effective 같은 노드 {same_eff}/{len(A["nodes"])}')
    lines.append(f'RESULT {"PASS" if not bad else "FAIL"} (DIFF {bad})')
    print('\n'.join(lines))
    return 1 if bad else 0


def main(argv):
    if argv[:1] == ['--diff']:
        rest = argv[1:]
        expect = ()
        if '--expect-diff' in rest:
            i = rest.index('--expect-diff')
            expect = [e for e in rest[i + 1].split(',') if e]
            rest = rest[:i] + rest[i + 2:]
        return diff(rest[0], rest[1], expect)
    path, over, out = None, {}, None
    it = iter(argv)
    for a in it:
        if a == '--out':
            out = next(it)
        elif ':=' in a:
            k, v = a.split(':=', 1)
            over[k] = v
        elif path is None:
            path = a
        else:
            sys.exit(f'인자? {a}')
    if not path or not out:
        sys.exit(__doc__)
    inv = inventory(path, over)
    with open(out, 'w') as f:
        json.dump(inv, f, indent=1, sort_keys=True, ensure_ascii=False, default=str)
        f.write('\n')
    print(f"nodes={len(inv['nodes'])} errors={len(inv['errors'])} → {out}")
    return 1 if inv['errors'] else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
