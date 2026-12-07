"""
simulation.launch.py

Full navigation simulation for mobile robot (MiR 250 based) in gz sim.

Starts:
  1. gz sim world (tb3_sandbox world)
  2. robot_state_publisher + ros_gz_bridge + robot spawn (via spawn_robot.launch.py)
  3. Localization: cartographer (현장과 동일, 기본값) 또는 nav2_bringup AMCL
     - localization:=cartographer -> cartographer_localization_launch.py
                                     (pbstream 로드 + map_server)
     - localization:=amcl         -> nav2_bringup localization_launch.py
  4. Navigation: amr_bringup navigation_launch (full real-robot nav stack, use_composition=False)
  5. RViz2 (optional)

Usage:
  ros2 launch mobile_robot_gz_sim simulation.launch.py
  ros2 launch mobile_robot_gz_sim simulation.launch.py use_rviz:=False
  ros2 launch mobile_robot_gz_sim simulation.launch.py headless:=False
  ros2 launch mobile_robot_gz_sim simulation.launch.py localization:=amcl
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitution import Substitution
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class _RobotXacro(Substitution):
    """[S6] launch 인자 robot_model → 로봇 xacro 경로 (spawn_robot.launch.py 의 같은 이름 클래스와 같은 규칙).
    legacy (기본)·gz = mobile_robot_gz.urdf.xacro (예전과 글자 그대로), simple = amr_sim_robots/urdf/simple.urdf.xacro,
    [S7] cad = amr_sim_robots/urdf/cad.urdf.xacro + 캐시 인자 (_cad)."""

    def __init__(self, legacy_path):
        super().__init__()
        self._legacy = legacy_path

    def describe(self):
        return f'RobotXacro(robot_model, legacy={self._legacy})'

    def perform(self, context):
        m = context.launch_configurations.get('robot_model', 'legacy').strip().lower()
        if m in ('', 'legacy', 'gz'):
            return self._legacy
        if m == 'simple':
            return os.path.join(get_package_share_directory('amr_sim_robots'), 'urdf', 'simple.urdf.xacro')
        if m == 'cad':
            return self._cad(context)
        raise ValueError(f'robot_model={m} (legacy|simple|cad)')

    @staticmethod
    def _cad(context):
        """[S7] cad = A (amr_sim_robots/urdf/cad.urdf.xacro). CAD 파생 메시는 git 밖 캐시 — amr_sim_robots/gz/cad_gz_assets.py 가
        SIM_CAD_GZ_DIR (하네스가 미리 만든 것) 을 검사하거나 SIM_CAD_DIR (PRIV) 에서 만든다. CAD 가 없으면 여기서 멈춘다.
        돌려주는 문자열 = 'cad.urdf.xacro cad_gz_dir:=… cad_collision:=… cad_scanband:=…' (xacro 명령의 파일 칸)."""
        import importlib.util
        import sys
        share = get_package_share_directory('amr_sim_robots')
        spec = importlib.util.spec_from_file_location('amr_sim_robots_cad_gz_assets', os.path.join(share, 'gz', 'cad_gz_assets.py'))
        mod = importlib.util.module_from_spec(spec)
        dwb, sys.dont_write_bytecode = sys.dont_write_bytecode, True
        try:
            spec.loader.exec_module(mod)
        finally:
            sys.dont_write_bytecode = dwb
        return mod.launch_xacro(share)



# =====================================================================
# Nav2 params — 현장 원본을 그대로 쓴다
#
# sim 은 Nav2 params 사본을 두지 않는다. 현장
# `$(find-pkg-share amr_bringup)/params/nav2_params.yaml` 을 소스로 읽고,
# 오버레이(빌드 불가능한 nvblox_layer 제거, 없는 센서 토픽 치환)만 얹은
# 임시 파일을 만들어 넘긴다.
#   localization:=cartographer -> params/sim_overlay.yaml            (현장과 동일)
#   localization:=amcl         -> + params/sim_overlay_amcl.yaml     (sim 전용)
# params_file 을 명시하면 그 파일을 그대로 쓴다(오버레이 미적용).
# =====================================================================
def _sim_params_module():
    import importlib.util
    path = os.path.join(
        get_package_share_directory('mobile_robot_gz_sim'),
        'scripts', 'make_sim_params.py')
    spec = importlib.util.spec_from_file_location('make_sim_params', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _resolve_params_file(context, *args, **kwargs):
    if LaunchConfiguration('params_file').perform(context):
        return []
    localization = LaunchConfiguration('localization').perform(context)
    p2l = _carto_p2l().check(LaunchConfiguration('carto_p2l').perform(context), localization)   # [S9 항목 2] 빈값 = 예전 그대로
    return [SetLaunchConfiguration(
        'params_file',
        _sim_params_module().write_temp(localization=localization, p2l=p2l))]


def _carto_p2l():
    """[S9 항목 2] 같은 폴더의 carto_p2l.py (launch 인자 carto_p2l: 빈값 기본 | 1 | cm)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'carto_p2l', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'carto_p2l.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _field_include():
    """[S9 항목 3] 같은 폴더의 field_include.py (launch 인자 field_include: 빈값 = DEFAULT | 0 | ac | 1)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'field_include', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'field_include.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _scan_merger_choice(merger_node):
    """[S9 항목 3] field_include 가 ac·1 이면 amhs scan_merger.launch.py 를 그대로 include (use_sim_time 만 SetParameter), 0 이면 아래 재선언."""
    def _f(context, *args, **kwargs):
        fi = _field_include()
        mode = fi.check(fi.norm(LaunchConfiguration('field_include').perform(context)))
        inc, _red = fi.plan(mode, navmgr_ov={}, absent=())
        if 'scan_merger' not in inc:
            return [merger_node]
        ust = LaunchConfiguration('use_sim_time').perform(context).strip().lower() in ('true', '1', 'yes', 'on')
        return [fi.include_action('scan_merger', ust)]
    return OpaqueFunction(function=_f)


def _nav2_launch():
    """[S9 항목 4] 같은 폴더의 nav2_launch.py (launch 인자 nav2_launch: 빈값·copy 기본 | amhs)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'nav2_launch', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'nav2_launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _rsp_mode():
    """[S8] 같은 폴더의 rsp_mode.py (launch 인자 rsp: sim 기본 | v5). spawn_robot.launch.py 의 같은 이름 함수와 같다."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'rsp_mode', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'rsp_mode.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def generate_launch_description():
    pkg_gz_sim = get_package_share_directory('mobile_robot_gz_sim')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # ---------- Launch arguments ----------
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config_file = LaunchConfiguration('rviz_config_file')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')
    robot_name = LaunchConfiguration('robot_name')
    localization = LaunchConfiguration('localization')

    # Spawn at (5.86, 0.17): an open, well-clear spot on the depot warehouse
    # floor. Must be free in the depot map; AMCL initial_pose must match.
    pose = {
        'x': LaunchConfiguration('x_pose', default='5.86'),
        'y': LaunchConfiguration('y_pose', default='0.17'),
        'z': LaunchConfiguration('z_pose', default='0.12'),
        'yaw': LaunchConfiguration('yaw', default='0.0'),
    }

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation clock')

    declare_map = DeclareLaunchArgument(
        'map',
        # cartographer 모드에서는 pbstream 과 같은 좌표계에서 뽑은 지도를 써야 한다.
        # (scripts/make_depot_carto_map.sh 가 pbstream 과 pgm/yaml 을 함께 생성)
        # AMCL 모드는 기존 depot.yaml 을 그대로 쓴다.
        default_value=PythonExpression([
            '"', os.path.join(pkg_gz_sim, 'maps', 'depot_carto.yaml'), '"',
            ' if "', localization, '" == "cartographer" else ',
            '"', os.path.join(pkg_gz_sim, 'maps', 'depot.yaml'), '"',
        ]),
        description='Full path to map YAML (기본값은 localization 모드에 따라 결정)')

    declare_params_file = DeclareLaunchArgument(
        'params_file', default_value='',
        description='Nav2 파라미터. 비워두면 현장 amr_bringup/params/nav2_params.yaml 에 '
                    'localization 트랙에 맞는 오버레이를 얹어서 쓴다(권장). '
                    '경로를 주면 그 파일을 오버레이 없이 그대로 쓴다.')

    declare_autostart = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically start Nav2 lifecycle nodes')

    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='True',
        description='Launch RViz2')

    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config_file',
        default_value=os.path.join(pkg_nav2_bringup, 'rviz', 'nav2_default_view.rviz'),
        description='Full path to RViz config file')

    declare_headless = DeclareLaunchArgument(
        'headless', default_value='True',
        description='Run gz sim without GUI. Set False to show gz sim GUI.')

    # 현장은 cartographer 로 localization 하므로 sim 기본값도 cartographer.
    # AMCL 로 돌리려면 localization:=amcl.
    declare_localization = DeclareLaunchArgument(
        'localization', default_value='cartographer',
        choices=['cartographer', 'amcl'],
        description='Localization backend: cartographer (현장과 동일) 또는 amcl')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_gz_sim, 'worlds', 'depot.sdf'),
        description='Full path to gz sim world SDF (xacro)')

    declare_robot_name = DeclareLaunchArgument(
        'robot_name', default_value='mobile_robot',
        description='Name for the robot model in gz sim')

    # [복수대] 한 gz 월드에 로봇을 여러 대 띄울 때 쓴다.
    #   start_gz:=False  월드(gz 서버/GUI)는 이미 떠 있으니 스폰 + 스택만 띄운다
    #   gz_prefix:=/r1   이 로봇의 gz 토픽 접두사 (spawn_robot / xacro 로 전달)
    # 둘 다 기본값이면 1대 구성과 완전히 같다.
    declare_start_gz = DeclareLaunchArgument(
        'start_gz', default_value='True',
        description='False 면 gz 월드를 띄우지 않고 (gz_world.launch.py 로 이미 떠 있다고 보고) '
                    '로봇 스폰과 스택만 띄운다')
    declare_gz_prefix = DeclareLaunchArgument(
        'gz_prefix', default_value='',
        description='gz transport 토픽 접두사 (예: /r1). 복수대에서 모델마다 다르게')
    start_gz = LaunchConfiguration('start_gz')
    # [S5 d1] 시뮬레이터 백엔드. gz (기본) = 예전과 같음. isaac = 월드·모델·센서·구동·/clock 은 isaac/run_fleet.py 가 로봇마다
    #   자기 ROS_DOMAIN_ID 로 내므로 gz 월드·GZ_SIM_RESOURCE_PATH·spawn_robot (RSP + ros_gz_bridge + ros_gz_sim create) 대신
    #   robot_state_publisher 만 (같은 xacro·인자), cartographer 는 isaac_cartographer_localization.launch.py (init pose·pbstream).
    #   (예전 isaac/harness/launch/isaac_simulation.launch.py 사본을 흡수)
    declare_sim_backend = DeclareLaunchArgument(
        'sim_backend', default_value='gz', choices=['gz', 'isaac'],
        description='gz (기본) | isaac (월드는 isaac/run_fleet.py; 여기서는 RSP·스택만)')
    sim_backend = LaunchConfiguration('sim_backend')
    is_gz = IfCondition(PythonExpression(['"', sim_backend, '" == "gz"']))
    # [S5 d2] gui:=False 면 start_gz 여도 gz GUI (gz sim -g) 를 띄우지 않는다. 기본 True = 예전과 같음
    # [S6] 로봇 모델 (gz 스폰과 Isaac RSP 가 같은 xacro). legacy (기본) = 예전 그대로, simple = B (amr_sim_robots)
    #   [S7] cad = A (gz 백엔드용; 하네스는 Isaac 판에 robot_model:=cad 를 주지 않는다 — Isaac A 의 RSP 는 legacy xacro 그대로, S8)
    declare_robot_model = DeclareLaunchArgument(
        'robot_model', default_value='legacy', choices=['legacy', 'gz', 'simple', 'cad'],
        description='legacy (기본, = gz) | simple (S6 B 로봇, amr_sim_robots/urdf/simple.urdf.xacro) | cad (S7 A 로봇, cad.urdf.xacro, SIM_CAD_DIR 의 CAD 필요)')
    declare_gui = DeclareLaunchArgument(
        'gui', default_value='True',
        description='False 면 gz GUI 클라이언트를 띄우지 않는다 (서버·센서는 그대로). headless:=True 와 달리 라이다가 산다')

    # ---------- GZ_SIM_RESOURCE_PATH ----------
    # depot.sdf includes `models://map`; the `map` model lives in
    # mobile_robot_gz_sim/models, so that directory must be on the resource path.
    set_gz_resource_models = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(pkg_gz_sim, 'models'),
        condition=is_gz)

    # ---------- gz sim world ----------
    world_sdf = tempfile.mktemp(prefix='mobile_robot_nav_', suffix='.sdf')

    world_sdf_xacro = ExecuteProcess(
        cmd=['xacro', '-o', world_sdf, ['headless:=', headless], world],
        condition=IfCondition(PythonExpression(['(', start_gz, ') and "', sim_backend, '" == "gz"'])))

    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', world_sdf],
        output='screen',
    )

    gz_server_after_xacro = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=world_sdf_xacro,
            on_exit=[gz_server],
        ),
        condition=IfCondition(PythonExpression(['(', start_gz, ') and "', sim_backend, '" == "gz"'])),
    )

    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'),
                         'launch', 'gz_sim.launch.py')
        ),
        condition=IfCondition(PythonExpression(['(not ', headless, ') and (', start_gz, ') and (', LaunchConfiguration('gui'),
                                                ') and "', sim_backend, '" == "gz"'])),
        launch_arguments={'gz_args': '-v4 -g'}.items(),
    )

    remove_temp_sdf = RegisterEventHandler(
        event_handler=OnShutdown(
            on_shutdown=[OpaqueFunction(
                function=lambda _: os.path.exists(world_sdf) and os.remove(world_sdf))]
        )
    )

    # ---------- Robot spawn ----------
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz_sim, 'launch', 'spawn_robot.launch.py')),
        condition=is_gz,
        launch_arguments={
            'robot_name': robot_name,
            'gz_prefix': LaunchConfiguration('gz_prefix'),
            'robot_model': LaunchConfiguration('robot_model'),   # [S6]
            'x_pose': pose['x'],
            'y_pose': pose['y'],
            'z_pose': pose['z'],
            'yaw': pose['yaw'],
            'rsp': LaunchConfiguration('rsp'),   # [S8]
        }.items(),
    )

    # [S5 d1, isaac] robot_state_publisher 만 (spawn_robot.launch.py 의 RSP 와 같은 내용). robot_description 은 같은 xacro·인자
    #   (gz_prefix 는 gz 플러그인 토픽 이름에만 쓰여 프레임·관절에는 영향이 없다).
    rsp_mode = _rsp_mode()   # [S8]
    lidar_noise = os.environ.get('SIM_LIDAR_NOISE', '0.01')
    lidar_res = os.environ.get('SIM_LIDAR_RES', '0.01')
    robot_description = Command([FindExecutable(name='xacro'), ' ',
                                 _RobotXacro(os.path.join(pkg_gz_sim, 'urdf', 'mobile_robot_gz.urdf.xacro')),   # [S6] robot_model
                                 ' gz_prefix:=', LaunchConfiguration('gz_prefix'),
                                 ' lidar_noise:=', lidar_noise,
                                 ' lidar_res:=', lidar_res])
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'use_sim_time': True,
        }],
        condition=rsp_mode.when('sim', ['"', sim_backend, '" == "isaac"']),   # [S8] rsp:=sim (기본) 일 때만 = 예전과 같음
    )
    # [S8, isaac] rsp:=v5 면 위 RSP 대신 amhs description.launch.py (robot_model:=v5). 물리 모델 = run_fleet.py USD 그대로
    robot_state_publisher_v5 = rsp_mode.v5_rsp(rsp_mode.when('v5', ['"', sim_backend, '" == "isaac"']))

    # ---------- Scan merger (f_scan + b_scan -> /scan) ----------
    # The two corner lidars each cover only 270 deg; AMCL needs a single
    # full-coverage scan. three_scan_merger_ros2 fuses them into /scan,
    # exactly as on the real robot.
    scan_merger = Node(
        package='three_scan_merger_ros2',
        executable='three_scan_merger_node',
        # [S5 h2, D6] 이름은 amhs scan_merger.launch.py:39 와 같게 scan_merger_node. yaml 최상위 키
        #   (three_scan_merger_node) 와 안 맞아 yaml 이 통째로 안 먹는다 = 현장과 같음 (TODO_FIELD F35).
        #   실제로 다른 값은 min_height (yaml -1.0, 코드 기본 0.0) 하나. use_sim_time 은 아래 dict 로 따로 준다.
        name='scan_merger_node',
        output='screen',
        parameters=[
            os.path.join(
                get_package_share_directory('three_scan_merger_ros2'),
                'params', 'scan_merger_ros2_real.yaml'),
            {'use_sim_time': use_sim_time},
        ],
    )

    # ---------- Nav2 bringup (delayed 10s for gz sim + sensors to warm up) ----------
    #
    # Localization: cartographer(기본, 현장과 동일) 또는 nav2_bringup AMCL
    # Navigation:   amr_bringup's navigation_launch (real-robot nav stack)
    # use_composition=False: simpler, avoids component-container race conditions
    #
    localization_args = {
        'map': map_yaml_file,
        'use_sim_time': use_sim_time,
        'params_file': params_file,
        'autostart': autostart,
        'use_composition': 'False',
        'use_respawn': 'False',
        'namespace': '',
    }
    # [S5 d1, isaac] cartographer 는 Isaac 판 (현장 포크 init pose 파라미터 + grid34 재기준 pbstream, scan restamp).
    #   인자는 AMCL 과 같은 것 + carto_* 만 더한다. 같은 폴더의 파일 (realpath: share 심링크가 아니라 소스 옆)
    carto_args = dict(localization_args)
    carto_args.update({
        'load_state_filename': LaunchConfiguration('carto_pbstream'),
        'use_init_pose': LaunchConfiguration('carto_use_init_pose'),
        'init_x': LaunchConfiguration('carto_init_x'),
        'init_y': LaunchConfiguration('carto_init_y'),
        'init_yaw': LaunchConfiguration('carto_init_yaw'),
    })
    # [d3 11-18, gz] 하네스 gz carto 판 (field_stack 이 pbstream 을 받았을 때) 은 init pose + 그 pbstream. 기본 (false, depot) = 예전과 같은 노드
    carto_gz_args = dict(localization_args)
    carto_gz_args.update({
        'load_state_filename': LaunchConfiguration('carto_gz_pbstream'),
        'use_init_pose': LaunchConfiguration('carto_gz_use_init_pose'),
        'init_x': LaunchConfiguration('carto_init_x'),
        'init_y': LaunchConfiguration('carto_init_y'),
        'init_yaw': LaunchConfiguration('carto_init_yaw'),
    })
    localization_args = localization_args.items()

    # 현장과 동일한 cartographer pure localization (pbstream) + map_server
    nav2_localization_cartographer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz_sim, 'launch', 'cartographer_localization_launch.py')),
        condition=IfCondition(PythonExpression(['"', localization, '" == "cartographer" and "', sim_backend, '" == "gz"'])),
        launch_arguments=carto_gz_args.items(),
    )
    nav2_localization_cartographer_isaac = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(os.path.dirname(os.path.realpath(__file__)), 'isaac_cartographer_localization.launch.py')),
        condition=IfCondition(PythonExpression(['"', localization, '" == "cartographer" and "', sim_backend, '" == "isaac"'])),
        launch_arguments=carto_args.items(),
    )

    # 비교/디버깅용 AMCL 경로 (sim 전용, 현장에는 없는 구성)
    nav2_localization_amcl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'localization_launch.py')),
        condition=IfCondition(PythonExpression(['"', localization, '" == "amcl"'])),
        launch_arguments=localization_args,
    )

    nav2_navigation_args = {
        'use_sim_time': use_sim_time,
        'params_file': params_file,
        'autostart': autostart,
        'use_composition': 'False',
        'use_respawn': 'False',
        'namespace': '',
        'log_level': 'info',
    }
    nav2_navigation = None   # [12-07 공개 정리] 옛 사본 navigation_launch_gz.py 지움 — Nav2 는 늘 amhs navigation_launch.py (nav2_launch.py)

    # Localization first (t+10s), navigation 6s later (t+16s): AMCL must be
    # active and publishing map->odom before planner_server's global_costmap
    # activates, otherwise the costmap times out waiting for the 'map' frame.
    nav2_bringup_loc = TimerAction(
        period=10.0,
        actions=[nav2_localization_cartographer, nav2_localization_cartographer_isaac, nav2_localization_amcl],
    )
    nav2_bringup_nav = TimerAction(
        period=16.0,
        actions=[_nav2_launch().action(nav2_navigation, nav2_navigation_args)],   # [S9 항목 4] nav2_launch 빈값·copy = 위 사본 include 그대로, amhs = amhs navigation_launch.py
    )

    # ---------- RViz2 ----------
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'rviz_launch.py')),
        condition=IfCondition(use_rviz),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'rviz_config': rviz_config_file,
            'namespace': '',
            'use_namespace': 'false',
        }.items(),
    )

    return LaunchDescription([
        # Launch arguments
        declare_use_sim_time,
        # declare_map 의 기본값이 localization 값을 참조하므로 반드시 먼저 선언한다.
        declare_localization,
        declare_map,
        declare_params_file,
        declare_autostart,
        declare_use_rviz,
        declare_rviz_config,
        declare_headless,
        declare_world,
        declare_robot_name,
        declare_start_gz,
        declare_gz_prefix,
        declare_sim_backend,
        declare_gui,
        rsp_mode.declare(),        # [S8] rsp (sim 기본 | v5)
        _carto_p2l().declare(),    # [S9 항목 2] carto_p2l (빈값 기본 | 1 | cm)
        DeclareLaunchArgument('field_include', default_value='',
                              description='[S9 항목 3] 빈값 (= launch/field_include.py DEFAULT) | 0 | ac | 1 — ac·1 이면 scan_merger 를 amhs '
                                          'scan_merger.launch.py 그대로 include (use_sim_time 만 SetParameter). field_stack.launch.py 가 넘긴다'),
        _nav2_launch().declare(),  # [S9 항목 4] nav2_launch (빈값·copy 기본 | amhs)
        declare_robot_model,
        # [S5 d1] localization:=cartographer + sim_backend:=isaac 에서만 쓰인다 (gz·amcl 경로는 그대로). [d3] carto_init_* 는 gz carto 도
        DeclareLaunchArgument('carto_pbstream', default_value=os.path.join(
            os.environ.get('SIM_WS') or os.environ.get('MY_WS_DIR') or '/nonexistent-set-SIM_WS', 'maps', 'net_grid34_carto.bag.pbstream'),
            description='[isaac] cartographer pure localization 이 로드할 pbstream (지도 좌표로 재기준한 것)'),
        DeclareLaunchArgument('carto_use_init_pose', default_value='true'),
        DeclareLaunchArgument('carto_init_x', default_value='0.0', description='map 좌표 [m]'),
        DeclareLaunchArgument('carto_init_y', default_value='0.0', description='map 좌표 [m]'),
        DeclareLaunchArgument('carto_init_yaw', default_value='0.0', description='[rad]'),
        # [d3 11-18] gz carto (sim_backend:=gz). 기본 = 예전 (init pose 없음, depot pbstream). carto_init_x/y/yaw 는 Isaac 과 같이 쓴다
        DeclareLaunchArgument('carto_gz_use_init_pose', default_value='false',
                              description='[gz] true 면 cartographer_node 에 use_init_pose·init_x/y/yaw (현장 포크 파라미터)'),
        DeclareLaunchArgument('carto_gz_pbstream', default_value=os.path.join(pkg_gz_sim, 'maps', 'depot_carto.bag.pbstream'),
                              description='[gz] cartographer pure localization 이 로드할 pbstream (기본 depot = 예전)'),
        # Actions
        # params_file 을 가장 먼저 확정한다 (아래 Nav2 include 들이 참조).
        OpaqueFunction(function=_resolve_params_file),
        set_gz_resource_models,
        world_sdf_xacro,
        remove_temp_sdf,
        gz_server_after_xacro,
        gz_client,
        spawn_robot,
        robot_state_publisher,     # [S5 d1] isaac 만
        robot_state_publisher_v5,  # [S8] isaac + rsp:=v5 일 때만
        _scan_merger_choice(scan_merger),   # [S9 항목 3] field_include 0 = 위 Node 그대로, ac·1 = amhs scan_merger.launch.py include
        _carto_p2l().action(),     # [S9 항목 2] carto_p2l:=1|cm 일 때만 amhs pointcloud_to_laserscan_scan.launch.py (현장 순서: merger 다음, localization 앞)
        nav2_bringup_loc,
        nav2_bringup_nav,
        rviz,
    ])
