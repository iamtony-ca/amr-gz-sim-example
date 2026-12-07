"""
cartographer_localization_launch.py

현장과 동일하게 **cartographer** 로 localization 하는 sim 용 launch.
nav2_bringup/localization_launch.py (map_server + AMCL) 의 drop-in 대체이며,
같은 launch 인자를 받는다.

현장 구성 (scripts/amr_batch/mobile_robot_localization.sh) 과 동일한 역할 분담:
  - cartographer_node : .pbstream 을 로드해 pure localization -> map -> odom TF
  - nav2 map_server   : Nav2 costmap 의 static layer 용 /map (pgm + yaml)
현장에서는 occupancy_grid_node 가 주석 처리되어 있고 Nav2 지도는 map_server 가
공급하는데, 여기서도 동일하게 맞췄다.

sim 차이점은 lua 쪽에 있다: gz diff-drive 가 odom -> base_footprint 를 이미
발행하므로 cartographer 는 map -> odom 만 발행한다.

[S3 11-17] lua_base 인자 (기본 env SIM_CARTO_LUA_BASE, 없으면 amhs — D8):
  amhs         현장 $AMHS_DIR/mobile_robot/mobile_robot_bringup/config/cartographer_localization.lua
               + amhs_overrides/cartographer/localization_sim.delta.lua (sim 2 키) + lua_extra (절대경로 쉼표 목록,
               기본 env SIM_CARTO_LUA_EXTRA). 현장 stationary hold 가 켜진다. scripts/carto_lua.py 가 만들고 짝 검사
               (FAIL 이면 기동 거부). 생성 폴더: SIM_EFFECTIVE_DIR → SIM_RUNS/carto_lua → ${ROS_LOG_DIR:-~/.ros/log}/carto_lua
               아래 carto_lua_* (저장소·install 안에는 쓰지 않는다). SIM_EFFECTIVE_DIR 가 있으면 cartographer_effective.lua·
               .meta.json 도 남긴다. AMHS_DIR 가 없으면 이 파일 실제 위치의 ../../../amhs (v2_ws/src/amhs 배치) 를 본다.
  legacy_copy  예전과 글자 그대로: cartographer_config_dir (기본 configs) / configuration_basename
               (기본 cartographer_sim_localization.lua, amhs@0e13a9b 얼린 사본 — hold 꺼짐).

[d3 11-18] 하네스 gz carto 판 (launch_multi.sh SIM_LOCALIZATION=cartographer):
  use_init_pose (기본 false) 가 true 면 cartographer_node 에 use_init_pose·init_x·init_y·init_yaw (map 좌표, yaw rad) 를 더 준다
  — isaac_cartographer_localization.launch.py 와 같은 현장 포크 파라미터. false 면 노드 파라미터는 예전과 글자 그대로 (use_sim_time 하나).
  env SIM_CARTO_LUA_DIR (launch_multi 가 판마다 미리 만들고 짝 검사한 폴더) 가 있으면 그 폴더를 그대로 쓴다 (lua_base 가 다르면 거부,
  Isaac launch 와 같은 규칙). SIM_EFFECTIVE_DIR 가 있으면 cartographer_effective.lua·.meta.json 을 남긴다. 없으면 예전처럼 여기서 만든다.

[F29 11-23] env SIM_CARTO_TF=field (launch_multi.sh 가 검사하고 export): 시뮬레이터 odom TF 를 끄고 (spawn_robot.launch.py 가 /tf 브리지를
  빼고 /odom child base_link) cartographer 가 현장 lua 그대로 map -> odom -> base_link 를 낸다 (delta 없음). SIM_CARTO_LUA_DIR 의 meta
  delta_mode 가 none 이어야 하고 (끔이면 sim), SIM_CARTO_LUA_DIR 없이 여기서 만들지 않는다 (짝이 어긋난 반쪽 판을 막는다).

Usage:
  ros2 launch mobile_robot_gz_sim simulation.launch.py localization:=cartographer
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

from nav2_common.launch import RewrittenYaml


def _carto_tf_want():
    """[F29 11-23] SIM_CARTO_TF=field 면 'none' (delta 없음), 아니면 'sim' (예전 그대로)."""
    return 'none' if os.environ.get('SIM_CARTO_TF', '').split('#', 1)[0].strip().lower() == 'field' else 'sim'


def _generate_lua(context, pkg_gz_sim, lua_base, extras):
    """[S3] scripts/carto_lua.py 로 effective lua 폴더를 만들고 짝 검사한다 → (폴더, basename)."""
    if _carto_tf_want() == 'none':
        raise RuntimeError('[carto] SIM_CARTO_TF=field 는 하네스가 만든 SIM_CARTO_LUA_DIR 가 있어야 한다 (field mode needs SIM_CARTO_LUA_DIR from the harness)')
    import importlib.util
    import tempfile
    spec = importlib.util.spec_from_file_location('carto_lua', os.path.join(pkg_gz_sim, 'scripts', 'carto_lua.py'))
    carto_lua = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(carto_lua)
    amhs = os.environ.get('AMHS_DIR', '').strip()
    if not amhs and lua_base == 'amhs':
        guess = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'amhs'))
        amhs = guess if os.path.isdir(os.path.join(guess, carto_lua.FIELD_CONFIG_REL)) else ''
    eff = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
    root = eff or (os.path.join(os.environ['SIM_RUNS'], 'carto_lua') if os.environ.get('SIM_RUNS', '').strip() else
                   os.path.join(os.environ.get('ROS_LOG_DIR', '').strip() or os.path.expanduser('~/.ros/log'), 'carto_lua'))
    os.makedirs(root, exist_ok=True)
    out = tempfile.mkdtemp(prefix='carto_lua_', dir=root)
    meta = carto_lua.build(
        lua_base, out, amhs_dir=amhs or None, pkg_dir=pkg_gz_sim, extras=carto_lua.split_extras(extras),
        legacy_dir=LaunchConfiguration('cartographer_config_dir').perform(context),
        legacy_basename=LaunchConfiguration('configuration_basename').perform(context))
    res, _rec = carto_lua.check(meta)
    for g, t in res:
        print(f'[carto] {g} {t}', flush=True)
    if any(g == 'FAIL' for g, _ in res):
        raise RuntimeError('[carto] 짝 검사 FAIL — 기동 거부 (위 줄)')
    if eff:
        carto_lua.save_effective(out, eff)
    print(f"[carto] lua_base={meta['lua_base']} eff_sha={meta['effective_sha256'][:16]} hold={meta['hold']} "
          f"dir={out}/{meta['basename']}", flush=True)
    return out, meta['basename']


def _pre_lua(pkg_gz_sim, pre, lua_base):
    """[d3 11-18] SIM_CARTO_LUA_DIR (launch_multi.sh 가 판마다 만들고 짝 검사한 폴더) 를 그대로 쓴다 → (폴더, basename)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location('carto_lua', os.path.join(pkg_gz_sim, 'scripts', 'carto_lua.py'))
    carto_lua = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(carto_lua)
    meta = carto_lua.load_meta(pre)
    if meta['lua_base'] != lua_base:
        raise RuntimeError(f"SIM_CARTO_LUA_DIR={pre} 는 lua_base={meta['lua_base']} 인데 launch 인자는 {lua_base}")
    want = _carto_tf_want()      # [F29] 시뮬레이터 odom TF 와 lua delta 짝 (반쪽 판 거부)
    if meta.get('delta_mode', 'sim') != want:
        raise RuntimeError(f"SIM_CARTO_LUA_DIR={pre} 는 delta_mode={meta.get('delta_mode', 'sim')} 인데 SIM_CARTO_TF 로는 {want}")
    eff = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
    if eff:
        carto_lua.save_effective(pre, eff)
    print(f"[carto] lua_base={meta['lua_base']} eff_sha={meta['effective_sha256'][:16]} hold={meta['hold']} "
          f"extras={','.join(e['name'] for e in meta['extras']) or 'none'} dir={pre}/{meta['basename']} (SIM_CARTO_LUA_DIR)", flush=True)
    return pre, meta['basename']


def generate_launch_description():
    pkg_gz_sim = get_package_share_directory('mobile_robot_gz_sim')

    namespace = LaunchConfiguration('namespace')
    map_yaml_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')

    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir')
    configuration_basename = LaunchConfiguration('configuration_basename')
    load_state_filename = LaunchConfiguration('load_state_filename')

    lifecycle_nodes = ['map_server']

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={'autostart': autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )

    declare_cmds = [
        DeclareLaunchArgument('namespace', default_value='',
                              description='Top-level namespace'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_gz_sim, 'maps', 'depot_carto.yaml'),
            description='Nav2 static layer 용 지도 YAML. cartographer 로 만든 '
                        'pbstream 과 같은 좌표계여야 한다.'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation clock'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Autostart the map_server lifecycle node'),
        DeclareLaunchArgument(
            'params_file',
            # [12-07] 기본 params = 현장 원본 (옛 사본 nav2_params_gz.yaml 지움; 하네스는 늘 params_file 을 준다)
            default_value=os.path.join(get_package_share_directory('amr_bringup'), 'params', 'nav2_params.yaml'),
            description='Nav2 파라미터 파일'),
        DeclareLaunchArgument('log_level', default_value='info',
                              description='log level'),
        DeclareLaunchArgument(
            'cartographer_config_dir',
            default_value=os.path.join(pkg_gz_sim, 'configs'),
            description='cartographer lua 설정 디렉터리'),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='cartographer_sim_localization.lua',
            description='cartographer lua 파일명'),
        DeclareLaunchArgument(
            'load_state_filename',
            default_value=os.path.join(pkg_gz_sim, 'maps',
                                       'depot_carto.bag.pbstream'),
            description='로드할 pbstream 경로 (scripts/make_depot_carto_map.sh 로 생성)'),
        # [S3 11-17] cartographer lua 출처 (amhs = 현장 lua + delta, legacy_copy = 얼린 sim lua)
        DeclareLaunchArgument(
            'lua_base',
            default_value=os.environ.get('SIM_CARTO_LUA_BASE', '').split('#', 1)[0].strip() or 'amhs',
            description='amhs | legacy_copy'),
        DeclareLaunchArgument(
            'lua_extra',
            default_value=os.environ.get('SIM_CARTO_LUA_EXTRA', ''),
            description='(amhs·legacy_copy) return options 앞에 덧붙일 lua 절대경로 쉼표 목록, 비우면 없음'),
        # [d3 11-18] 현장 포크 init pose (기본 false = 예전과 같은 파라미터)
        DeclareLaunchArgument('use_init_pose', default_value='false'),
        DeclareLaunchArgument('init_x', default_value='0.0', description='map 좌표 [m]'),
        DeclareLaunchArgument('init_y', default_value='0.0', description='map 좌표 [m]'),
        DeclareLaunchArgument('init_yaw', default_value='0.0', description='[rad]'),
        # nav2_bringup/localization_launch.py 와 인자 호환을 위해 받아만 두고 쓰지 않는다.
        DeclareLaunchArgument('use_composition', default_value='False',
                              description='(unused) nav2_bringup 인자 호환용'),
        DeclareLaunchArgument('use_respawn', default_value='False',
                              description='(unused) nav2_bringup 인자 호환용'),
        DeclareLaunchArgument('container_name', default_value='nav2_container',
                              description='(unused) nav2_bringup 인자 호환용'),
    ]

    def _cartographer(context):
        # cartographer: pbstream 로드 -> map -> odom
        # remapping 은 현장과 동일 (scan_1 = 전방 라이다, scan_2 = 후방 라이다)
        lua_base = LaunchConfiguration('lua_base').perform(context).strip()
        extras = LaunchConfiguration('lua_extra').perform(context)
        cfg_dir, basename = cartographer_config_dir, configuration_basename
        pre = os.environ.get('SIM_CARTO_LUA_DIR', '').strip()
        if pre:
            # [d3 11-18] 하네스가 판마다 만든 폴더 (Isaac launch 와 같은 규칙)
            cfg_dir, basename = _pre_lua(pkg_gz_sim, pre, lua_base)
        elif _carto_tf_want() == 'none':
            raise RuntimeError('[carto] SIM_CARTO_TF=field 는 하네스가 만든 SIM_CARTO_LUA_DIR 가 있어야 한다 (field mode needs SIM_CARTO_LUA_DIR from the harness)')
        elif lua_base != 'legacy_copy' or extras.split('#', 1)[0].strip():
            cfg_dir, basename = _generate_lua(context, pkg_gz_sim, lua_base, extras)
        params = {'use_sim_time': use_sim_time}
        if LaunchConfiguration('use_init_pose').perform(context).strip().lower() in ('1', 'true', 'yes'):
            # [d3 11-18] 현장 포크 init pose (node.h initializeParameters 가 받는 키·타입)
            params.update({'use_init_pose': True,
                           'init_x': float(LaunchConfiguration('init_x').perform(context)),
                           'init_y': float(LaunchConfiguration('init_y').perform(context)),
                           'init_yaw': float(LaunchConfiguration('init_yaw').perform(context))})
            print(f"[carto] init pose ({params['init_x']}, {params['init_y']}, {params['init_yaw']} rad), "
                  f"pbstream {load_state_filename.perform(context)}", flush=True)
        return [Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            namespace=namespace,
            output='screen',
            remappings=[('scan_1', 'f_scan'), ('scan_2', 'b_scan')],
            parameters=[params],
            arguments=[
                '-configuration_directory', cfg_dir,
                '-configuration_basename', basename,
                '-load_state_filename', load_state_filename,
                '--ros-args', '--log-level', log_level,
            ],
        )]

    nodes = [
        OpaqueFunction(function=_cartographer),
        # Nav2 static layer 용 지도 공급
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            namespace=namespace,
            output='screen',
            respawn=False,
            parameters=[configured_params, {'yaml_filename': map_yaml_file}],
            arguments=['--ros-args', '--log-level', log_level],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            namespace=namespace,
            output='screen',
            parameters=[{'autostart': autostart}, {'node_names': lifecycle_nodes}],
            arguments=['--ros-args', '--log-level', log_level],
        ),
    ]

    return LaunchDescription(declare_cmds + nodes)
