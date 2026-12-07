"""
isaac_cartographer_localization.launch.py — [isaac_fleet_ws carto] gz 하네스
mobile_robot_gz_sim/launch/cartographer_localization_launch.py 의 사본 (원본은 그대로 둔다).

바뀐 것 (원본 대비, 이 다섯뿐 — [reconcile 11-06] 예전 문구 "이 셋뿐" 은 4·5 를 더한 뒤 안 고친 것):
  1. 노드 파라미터 use_init_pose / init_x / init_y / init_yaw 를 넘긴다 — 현장 cartographer_ros 포크
     (node.h initializeParameters) 가 받는 그대로이고, 현장 mobile_robot_localization_norviz.launch.py 와
     winros 8002 재로컬라이제이션 경로가 쓰는 방식이다. gz depot 는 스폰 = 지도 원점이라 필요 없었지만
     grid34 는 로봇마다 스폰이 다르고 통로망이 반복 구조라 전역 탐색으로는 못 잡는다.
     init_* 는 지도(map) 좌표 = grid34 에서는 Isaac world 좌표 (map_offset 0 0), yaw 는 rad.
  2. load_state_filename 기본값 = isaac_fleet_ws/maps/net_grid34_carto.bag.pbstream ([정리 11-18] 지금은 _WS/maps = SW/maps 배포본, 원본 SR/isaac/maps)
     (carto/make_grid34_pbstream.sh 로 만들고 지도 좌표로 재기준한 것, maps/README.md).
  3. map 기본값 = net_grid34.yaml (Nav2 static layer — AMCL 트랙과 같은 지도).
  4. scan_restamp (기본 true, env ISF_CARTO_SCAN_RESTAMP=0 이면 false): isaac_scan_restamp.py ([g2 11-18] SIM_SCRIPTS_DIR → 패키지 scripts, 예전 WS/harness) 가 f_scan/b_scan 의 stamp 를
     첫 광선 시각으로 옮긴 f_scan_carto/b_scan_carto 를 내고 cartographer 는 그것을 구독한다 (Isaac PhysX lidar 는 stamp = 마지막 광선 근처,
     cartographer 는 stamp = 첫 광선으로 해석 → 회전 중 약 65 ms 어긋남. 실측·근거는 그 스크립트 머리말). AMCL·costmap 은 원래 토픽.
  5. ISF_CARTO_LUA_EXTRA (기본 비움 = 현장 lua 그대로): sim 전용 lua 줄 덧붙임 (예: win1 = 탐색 창 1 m, carto/config/sim_window1.lua).
     [S3 11-17] 쉼표 목록 (win1,hold_off — hold_off = carto/config/sim_hold_off.lua).
  6. [S3 11-17] lua_base (기본 env SIM_CARTO_LUA_BASE, 없으면 amhs; D8):
     amhs        = 현장 AMHS_DIR/mobile_robot/mobile_robot_bringup/config/cartographer_localization.lua + delta
                   (mobile_robot_gz_sim/amhs_overrides/cartographer/localization_sim.delta.lua: published_frame odom,
                   provide_odom_frame false) + extra. 현장 stationary hold 가 켜진다. basename cartographer_localization.lua.
     legacy_copy = 아래 cartographer_config_dir/configuration_basename (기본 mobile_robot_gz_sim/configs/
                   cartographer_sim_localization.lua, amhs@0e13a9b 얼린 사본) + 예전 extra 표식 그대로 (hold 꺼짐).
     생성은 mobile_robot_gz_sim/scripts/carto_lua.py (gz launch 와 공용). env SIM_CARTO_LUA_DIR 가 있으면 (launch_multi.sh 가
     판마다 미리 만들고 짝 검사한 폴더) 그 폴더를 그대로 쓴다. 어느 쪽이든 SIM_EFFECTIVE_DIR 에 cartographer_effective.lua 와
     cartographer_effective.meta.json 을 늘 남긴다. 로그에 '[carto] lua_base=.. eff_sha=..' 한 줄.
cartographer 설정 (legacy_copy) 은 원본과 같은 mobile_robot_gz_sim/configs/cartographer_sim_localization.lua
(현장 cartographer_localization.lua + sim 2줄: published_frame odom, provide_odom_frame false).
토픽: 구독 f_scan(scan_1), b_scan(scan_2), /odom (use_odometry), /imu (use_imu_data), TF (RSP + Isaac odom->base_footprint);
발행 map->odom TF, /tracked_pose (nav_stuck_manager 가 씀), submap_list 등.
[F29 11-23] env SIM_CARTO_TF=field (launch_multi.sh 가 검사하고 export, run_fleet --no-odom-tf --odom-child-frame base_link 와 짝):
  Isaac odom TF 없음, /odom child base_link, lua 는 현장 그대로 (delta 없음) → cartographer 가 map->odom->base_link 를 낸다.
  SIM_CARTO_LUA_DIR 의 meta delta_mode 가 none 이어야 하고 (끔이면 sim), SIM_CARTO_LUA_DIR 없이 여기서 만들지 않는다.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue

from nav2_common.launch import RewrittenYaml

# [S5 d1] 이 파일은 SR/isaac/harness/launch 에서 패키지 launch/ 로 옮겼다 (내용 그대로, 이 줄만). 예전 _WS = 이 파일/../.. (= SW).
#   이제 워크스페이스는 env SIM_WS → MY_WS_DIR (SW/env.sh 가 정한다). 둘 다 없으면 기동을 막는다 (launch_setup 의 _ws()).
_WS = (os.environ.get('SIM_WS') or os.environ.get('MY_WS_DIR') or '').rstrip('/')


def _ws():
    if not _WS or not os.path.isdir(_WS):
        raise RuntimeError('isaac_cartographer_localization: SIM_WS / MY_WS_DIR 가 없다 (sim_ws/env.sh 를 source) — '
                           f'maps·carto/config·results/carto_lua 를 그 아래에서 찾는다 ({_WS!r})')
    return _WS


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
        DeclareLaunchArgument('namespace', default_value='', description='Top-level namespace'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg_gz_sim, 'maps', 'net_grid34.yaml'),
            description='Nav2 static layer 용 지도 YAML (pbstream 과 같은 좌표계: 재기준한 grid34 pbstream 은 net_grid34 좌표)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        # [12-07] 기본 params = 현장 원본 (옛 사본 nav2_params_gz.yaml 지움; 하네스는 늘 params_file 을 준다)
        DeclareLaunchArgument('params_file', default_value=os.path.join(get_package_share_directory('amr_bringup'), 'params', 'nav2_params.yaml')),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('cartographer_config_dir', default_value=os.path.join(pkg_gz_sim, 'configs')),
        DeclareLaunchArgument('configuration_basename', default_value='cartographer_sim_localization.lua'),
        DeclareLaunchArgument(
            'load_state_filename',
            default_value=os.path.join(_WS, 'maps', 'net_grid34_carto.bag.pbstream'),
            description='로드할 pbstream (frozen, pure localization)'),
        # [isaac_fleet_ws carto] 현장 포크 초기 자세 (map 좌표, yaw rad)
        DeclareLaunchArgument('scan_restamp', default_value=os.environ.get('ISF_CARTO_SCAN_RESTAMP', '1'),
                              description='1 = isaac_scan_restamp.py 경유 (첫 광선 stamp), 0 = Isaac 스캔 그대로'),
        # [S3 11-17] amhs = 현장 lua + delta (기본, D8), legacy_copy = 얼린 sim lua (옛 판 재현)
        DeclareLaunchArgument('lua_base', default_value=os.environ.get('SIM_CARTO_LUA_BASE', '').split('#', 1)[0].strip() or 'amhs',
                              description='amhs | legacy_copy'),
        DeclareLaunchArgument('use_init_pose', default_value='true'),
        DeclareLaunchArgument('init_x', default_value='0.0'),
        DeclareLaunchArgument('init_y', default_value='0.0'),
        DeclareLaunchArgument('init_yaw', default_value='0.0'),
        # nav2_bringup/localization_launch.py 와 인자 호환을 위해 받아만 두고 쓰지 않는다.
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('use_respawn', default_value='False'),
        DeclareLaunchArgument('container_name', default_value='nav2_container'),
    ]

    def _carto(context):
        restamp = LaunchConfiguration('scan_restamp').perform(context).strip().lower() in ('1', 'true', 'yes')
        acts = []
        # [S3 11-17] lua 는 mobile_robot_gz_sim/scripts/carto_lua.py 가 만든다 (lua_base amhs|legacy_copy, extra 쉼표 목록).
        #   SIM_CARTO_LUA_DIR (launch_multi.sh 가 판마다 미리 만들고 짝 검사한 폴더) 가 있으면 그대로 쓴다.
        #   없으면 여기서 만든다: SIM_EFFECTIVE_DIR/carto_lua_* (있으면), 아니면 WS/results/carto_lua/carto_lua_* (/tmp 아님).
        #   실제로 쓴 lua 는 SIM_EFFECTIVE_DIR (판 폴더 effective_<robot>/) 에 cartographer_effective.lua + .meta.json 으로 늘 남긴다.
        import importlib.util, tempfile
        lua_base = LaunchConfiguration('lua_base').perform(context).strip()
        _sd = os.environ.get('SIM_SCRIPTS_DIR', '').strip() or os.path.join(pkg_gz_sim, 'scripts')
        _spec = importlib.util.spec_from_file_location('carto_lua', os.path.join(_sd, 'carto_lua.py'))
        carto_lua = importlib.util.module_from_spec(_spec)
        _spec.loader.exec_module(carto_lua)
        eff = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
        pre = os.environ.get('SIM_CARTO_LUA_DIR', '').strip()
        want = 'none' if os.environ.get('SIM_CARTO_TF', '').split('#', 1)[0].strip().lower() == 'field' else 'sim'   # [F29]
        if pre:
            meta = carto_lua.load_meta(pre)
            if meta['lua_base'] != lua_base:
                raise RuntimeError(f"SIM_CARTO_LUA_DIR={pre} 는 lua_base={meta['lua_base']} 인데 launch 인자는 {lua_base}")
            if meta.get('delta_mode', 'sim') != want:   # [F29] Isaac odom TF 와 lua delta 짝 (반쪽 판 거부)
                raise RuntimeError(f"SIM_CARTO_LUA_DIR={pre} 는 delta_mode={meta.get('delta_mode', 'sim')} 인데 SIM_CARTO_TF 로는 {want}")
            cfg_dir = pre
        elif want == 'none':
            raise RuntimeError('[carto] SIM_CARTO_TF=field 는 하네스가 만든 SIM_CARTO_LUA_DIR 가 있어야 한다 (field mode needs SIM_CARTO_LUA_DIR from the harness)')
        else:
            root = eff or os.path.join(_ws(), 'results', 'carto_lua')     # 워크스페이스 안에만 쓴다 (/tmp 아님)
            os.makedirs(root, exist_ok=True)
            base = tempfile.mkdtemp(prefix='carto_lua_', dir=root)      # 재기동 (shim 8002) 때도 새 폴더
            meta = carto_lua.build(
                lua_base, base, amhs_dir=os.environ.get('AMHS_DIR', '').strip() or None, pkg_dir=pkg_gz_sim,
                extras=carto_lua.split_extras(os.environ.get('ISF_CARTO_LUA_EXTRA', '')),
                extra_dir=os.path.join(_ws(), 'carto', 'config'),
                legacy_dir=LaunchConfiguration('cartographer_config_dir').perform(context),
                legacy_basename=LaunchConfiguration('configuration_basename').perform(context))
            res, _rec = carto_lua.check(meta)
            for g, t in res:
                print(f'[carto] {g} {t}', flush=True)
            if any(g == 'FAIL' for g, _ in res):
                raise RuntimeError('[carto] 짝 검사 FAIL — 기동 거부 (위 줄)')
            cfg_dir = base
        if eff:
            carto_lua.save_effective(cfg_dir, eff)
        basename = meta['basename']
        print(f"[carto] lua_base={meta['lua_base']} eff_sha={meta['effective_sha256'][:16]} hold={meta['hold']} "
              f"extras={','.join(e['name'] for e in meta['extras']) or 'none'} dir={cfg_dir}/{basename}", flush=True)
        if restamp:
            acts.append(ExecuteProcess(
                cmd=['python3', os.path.join(_sd, 'isaac_scan_restamp.py')], output='screen', name='isf_scan_restamp'))   # [g2 11-18] 패키지 scripts (예전 WS/harness)
        sfx = '_carto' if restamp else ''
        acts.append(Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            namespace=namespace,
            output='screen',
            remappings=[('scan_1', 'f_scan' + sfx), ('scan_2', 'b_scan' + sfx)],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                         'use_init_pose': ParameterValue(LaunchConfiguration('use_init_pose'), value_type=bool),
                         'init_x': ParameterValue(LaunchConfiguration('init_x'), value_type=float),
                         'init_y': ParameterValue(LaunchConfiguration('init_y'), value_type=float),
                         'init_yaw': ParameterValue(LaunchConfiguration('init_yaw'), value_type=float)}],
            arguments=[
                '-configuration_directory', cfg_dir,
                '-configuration_basename', basename,
                '-load_state_filename', load_state_filename,
                '--ros-args', '--log-level', log_level,
            ],
        ))
        return acts

    nodes = [
        OpaqueFunction(function=_carto),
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
