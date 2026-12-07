#!/usr/bin/env python3
"""[S5h 11-18] launch 정적 검사 (컨테이너 isaac-sim, SW env.sh 뒤). 판을 띄우지 않는다.
  python3 launch_static_check.py <launch 폴더> [--backend isaac|gz] [--expect h|pre]
① field_stack.launch.py 의 _field_nodes 를 가짜 LaunchContext 로 펼쳐 Node 마다 (실행 파일, 이름, respawn, delay) 를 적는다.
② simulation.launch.py 의 three_scan_merger_ros2 Node 이름 (ast).
--expect h  : velocity_modifier·winros_bridge respawn 없음, merger 이름 scan_merger_node (설계 S5H_D3_G2_DESIGN 1.1·1.3절)
--expect pre: h 전 (둘 다 respawn 10 s, merger three_scan_merger_node)
rc 0 = 기대와 같음, 1 = 다름.
"""
import ast, os, sys, argparse, importlib.util
ap = argparse.ArgumentParser()
ap.add_argument('launch_dir'); ap.add_argument('--backend', default='isaac'); ap.add_argument('--expect', default='h')
a = ap.parse_args()
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch_ros.actions import Node
from launch.utilities import perform_substitutions

def load(path):
    spec = importlib.util.spec_from_file_location('m_' + os.path.basename(path).replace('.', '_'), path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m

fs = load(os.path.join(a.launch_dir, 'field_stack.launch.py'))
ld = fs.generate_launch_description()
ctx = LaunchContext()
for e in ld.entities:
    if isinstance(e, DeclareLaunchArgument) and e.default_value is not None:
        ctx.launch_configurations[e.name] = perform_substitutions(ctx, e.default_value)
ctx.launch_configurations['sim_backend'] = a.backend
ctx.launch_configurations['localization'] = 'amcl'

def flat(acts):
    for x in acts:
        if isinstance(x, TimerAction):
            yield from flat(x.actions)
        else:
            yield x

def sv(ctx, v):
    if v is None or isinstance(v, (bool, float, int, str)):
        return v
    try:
        return perform_substitutions(ctx, v)
    except Exception:
        return repr(v)

rows = []
for x in flat(fs._field_nodes(ctx)):
    if isinstance(x, Node):
        exe = sv(ctx, x._Node__node_executable)
        name = sv(ctx, x._Node__node_name)
        rs = sv(ctx, x._ExecuteLocal__respawn); rd = sv(ctx, x._ExecuteLocal__respawn_delay)
        rows.append((exe, name, rs, rd))
    else:
        rows.append((type(x).__name__, '-', '-', '-'))
print('# field_stack _field_nodes (backend %s, localization amcl, 인자 기본값)' % a.backend)
for r in rows:
    print('node exe=%s name=%s respawn=%s delay=%s' % r)

mer = []
for f in ('simulation.launch.py',):   # [12-07] simulation_static*.launch.py 지움
    t = ast.parse(open(os.path.join(a.launch_dir, f)).read())
    for n in ast.walk(t):
        if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'Node':
            kw = {k.arg: k.value for k in n.keywords}
            if isinstance(kw.get('package'), ast.Constant) and kw['package'].value == 'three_scan_merger_ros2':
                mer.append((f, n.lineno, kw['executable'].value, kw['name'].value))
print('# merger Node')
for m in mer:
    print('merger file=%s line=%d exe=%s name=%s' % m)

bad = []
want_rs = {'velocity_modifier_node': None if a.expect == 'h' else True,
           'winros_bridge_node': None if a.expect == 'h' else True}
ten = ['nav_safety_manager_node', 'robot_status_manager_node', 'roi_range_manager_node', 'fleet_decision_node',
       'navigation_manager_node', 'nav_stuck_manager_node']
by = {r[0]: r for r in rows}
for exe, w in want_rs.items():
    r = by.get(exe)
    if r is None: bad.append('없음 ' + exe); continue
    got = r[2] if r[2] else None
    if got != w: bad.append('%s respawn %s (기대 %s)' % (exe, r[2], w))
    if w is None and r[3] not in (None, 0.0): bad.append('%s delay %s (기대 없음)' % (exe, r[3]))
for exe in ten:
    r = by.get(exe)
    if r is None: bad.append('없음 ' + exe); continue
    if r[2] is not True or float(r[3]) != 10.0: bad.append('%s respawn %s delay %s (기대 True 10)' % (exe, r[2], r[3]))
wn = 'scan_merger_node' if a.expect == 'h' else 'three_scan_merger_node'
if len(mer) != 1: bad.append('merger Node 수 %d (기대 1 — [12-07] simulation_static*.launch.py 지움)' % len(mer))
for m in mer:
    if m[3] != wn or m[2] != 'three_scan_merger_node': bad.append('%s:%d merger exe %s name %s (기대 name %s)' % (m[0], m[1], m[2], m[3], wn))
print('RESULT', 'PASS' if not bad else 'FAIL', '(expect %s)' % a.expect)
for b in bad:
    print('  -', b)
sys.exit(1 if bad else 0)
