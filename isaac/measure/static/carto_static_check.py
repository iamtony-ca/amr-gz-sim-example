#!/usr/bin/env python3
"""[S5 d3 11-18] cartographer 인자 정적 검사 (컨테이너 isaac-sim, SW env.sh 뒤). 판을 띄우지 않는다.
  python3 carto_static_check.py <launch 폴더> --backend gz|isaac --loc amcl|cartographer [--pb <pbstream>] [--lua-dir <폴더>] [--expect ...]
① field_stack._nav2_params 를 가짜 LaunchContext 로 불러 simulation.launch.py 에 넘기는 인자 (carto_*) 를 적는다.
② simulation.launch.py 의 gz carto include (cartographer_localization_launch.py) 인자를 펼치고, 그 launch 의 _cartographer 를 불러
   cartographer_node 의 parameters·arguments 를 적는다 (gz·cartographer 일 때만).
--pb 를 주면 env ISF_CARTO_PBSTREAM 로 (하네스와 같음). --lua-dir 를 주면 env SIM_CARTO_LUA_DIR 로.
--expect: gz_standalone (init 없음, 파라미터 use_sim_time 하나, pbstream depot) | gz_harness (use_init_pose True, init = 스폰, pbstream = --pb)
          | isaac (carto_init_* 와 carto_pbstream 이 예전과 같은 키) | amcl (carto_* 키 없음)
rc 0 = 기대와 같음.
"""
import argparse, importlib.util, os, sys, tempfile
ap = argparse.ArgumentParser()
ap.add_argument('launch_dir'); ap.add_argument('--backend', default='gz'); ap.add_argument('--loc', default='cartographer')
ap.add_argument('--pb', default=''); ap.add_argument('--lua-dir', default=''); ap.add_argument('--expect', default='')
ap.add_argument('--x', default='-15.5'); ap.add_argument('--y', default='0.4'); ap.add_argument('--yaw', default='3.141592653589793')
a = ap.parse_args()
for k in ('ISF_CARTO_PBSTREAM', 'SIM_CARTO_PBSTREAM', 'SIM_CARTO_LUA_DIR', 'SIM_EFFECTIVE_DIR', 'SIM_LOCALIZATION'):
    os.environ.pop(k, None)
if a.pb:
    os.environ['ISF_CARTO_PBSTREAM'] = a.pb
if a.lua_dir:
    os.environ['SIM_CARTO_LUA_DIR'] = a.lua_dir
if a.loc == 'cartographer' and a.pb:
    os.environ['SIM_LOCALIZATION'] = 'cartographer'
tmp = tempfile.mkdtemp(prefix='carto_static_', dir=os.environ.get('CS_TMP') or None)
os.environ['SIM_RUNS'] = tmp      # 단독 경로가 lua 를 만들면 여기에 쓴다

from launch import LaunchContext  # noqa: E402
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription, OpaqueFunction, GroupAction  # noqa: E402
from launch_ros.actions import Node  # noqa: E402
from launch.utilities import perform_substitutions  # noqa: E402


def P(ctx, x):
    """문자열·Substitution·그 목록 → 문자열."""
    if isinstance(x, str):
        return x
    if hasattr(x, 'perform'):
        return x.perform(ctx)
    return perform_substitutions(ctx, list(x))


def load(path):
    spec = importlib.util.spec_from_file_location('m_' + os.path.basename(path).replace('.', '_'), path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


def defaults(ctx, ld):
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument) and e.default_value is not None and e.name not in ctx.launch_configurations:
            ctx.launch_configurations[e.name] = P(ctx, e.default_value)


def flat(acts):
    for x in acts:
        if isinstance(x, (TimerAction,)):
            yield from flat(x.actions)
        elif isinstance(x, GroupAction):
            yield from flat(x.get_sub_entities())
        else:
            yield x


fs = load(os.path.join(a.launch_dir, 'field_stack.launch.py'))
ctx = LaunchContext()
ctx.launch_configurations.update({'sim_backend': a.backend, 'localization': a.loc, 'x_pose': a.x, 'y_pose': a.y, 'yaw': a.yaw})
if a.pb:   # 하네스 grid34 판은 MAP_OFFSET 0 0 (ab_queue world:grid34)
    ctx.launch_configurations.update({'map_offset_x': '0.0', 'map_offset_y': '0.0'})
defaults(ctx, fs.generate_launch_description())
acts = fs._nav2_params(ctx)
inc = [x for x in acts if isinstance(x, IncludeLaunchDescription)][-1]
sim_args = {P(ctx, k): P(ctx, v) for k, v in inc.launch_arguments}
print(f'# field_stack → simulation.launch.py (backend {a.backend}, localization {a.loc}, pb {a.pb or "-"})')
for k in sorted(sim_args):
    if k.startswith('carto') or k in ('sim_backend', 'map', 'localization'):
        print(f'sim_arg {k}={sim_args[k]}')

bad = []
carto_keys = {k for k in sim_args if k.startswith('carto')}
node_params = None
if a.backend == 'gz' and a.loc == 'cartographer':
    sim = load(os.path.join(a.launch_dir, 'simulation.launch.py'))
    sctx = LaunchContext()
    sctx.launch_configurations.update(sim_args)
    sld = sim.generate_launch_description()
    defaults(sctx, sld)
    gz_inc = None
    for e in flat(sld.entities):
        if isinstance(e, IncludeLaunchDescription):
            loc = P(sctx, e.launch_description_source._LaunchDescriptionSource__location)
            if loc.endswith('/cartographer_localization_launch.py'):
                gz_inc = e
    if gz_inc is None:
        bad.append('simulation.launch.py 에 gz carto include 가 없다')
    else:
        cargs = {P(sctx, k): P(sctx, v) for k, v in gz_inc.launch_arguments}
        for k in ('load_state_filename', 'use_init_pose', 'init_x', 'init_y', 'init_yaw', 'map'):
            print(f'carto_arg {k}={cargs.get(k, "(없음)")}')
        cl = load(os.path.join(a.launch_dir, 'cartographer_localization_launch.py'))
        cctx = LaunchContext()
        cctx.launch_configurations.update(cargs)
        cld = cl.generate_launch_description()
        defaults(cctx, cld)
        opq = [e for e in cld.entities if isinstance(e, OpaqueFunction)]
        nodes = [n for n in opq[0]._OpaqueFunction__function(cctx) if isinstance(n, Node)]
        n = nodes[0]
        raw = n._Node__parameters
        node_params = {}
        for d in raw:
            for k, v in d.items():
                kk = P(cctx, k)
                vv = v
                if not isinstance(v, (bool, int, float, str)):
                    try:
                        vv = P(cctx, v)
                    except Exception:
                        vv = repr(v)
                node_params[kk] = vv
        argv = [P(cctx, x) for x in n._Node__arguments]
        print('node_params ' + ' '.join(f'{k}={node_params[k]!r}' for k in sorted(node_params)))
        print('node_args ' + ' '.join(argv))
        ex = a.expect
        if ex == 'gz_standalone':
            if set(node_params) != {'use_sim_time'}: bad.append(f'파라미터 {sorted(node_params)} (기대 use_sim_time 하나)')
            if not argv[argv.index('-load_state_filename') + 1].endswith('/maps/depot_carto.bag.pbstream'): bad.append('pbstream 이 depot 이 아니다')
        if ex == 'gz_harness':
            want = {'use_init_pose': True, 'init_x': float(a.x), 'init_y': float(a.y), 'init_yaw': float(a.yaw)}
            for k, v in want.items():
                if node_params.get(k) != v: bad.append(f'{k}={node_params.get(k)!r} (기대 {v!r})')
            if argv[argv.index('-load_state_filename') + 1] != a.pb: bad.append('pbstream 이 --pb 가 아니다')
            if a.lua_dir and argv[argv.index('-configuration_directory') + 1] != a.lua_dir: bad.append('lua 폴더가 SIM_CARTO_LUA_DIR 가 아니다')
if a.expect == 'gz_standalone' and carto_keys: bad.append(f'gz 단독인데 carto 키 {sorted(carto_keys)}')
if a.expect == 'amcl' and carto_keys: bad.append(f'amcl 인데 carto 키 {sorted(carto_keys)}')
if a.expect == 'isaac':
    want = {'carto_init_x', 'carto_init_y', 'carto_init_yaw'} | ({'carto_pbstream'} if a.pb else set())
    if carto_keys != want: bad.append(f'isaac carto 키 {sorted(carto_keys)} (기대 {sorted(want)})')
if a.expect == 'gz_harness' and carto_keys != {'carto_init_x', 'carto_init_y', 'carto_init_yaw', 'carto_gz_use_init_pose', 'carto_gz_pbstream'}:
    bad.append(f'gz 하네스 carto 키 {sorted(carto_keys)}')
print('RESULT', 'PASS' if not bad else 'FAIL', f'(expect {a.expect or "-"})')
for b in bad:
    print('  -', b)
sys.exit(1 if bad else 0)
