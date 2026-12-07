"""
spawn_robot.launch.py

Spawns the mobile robot in a running gz sim world.
Starts:
  - robot_state_publisher  (publishes TF from URDF; [S8] rsp:=v5 면 amhs description.launch.py robot_model:=v5 — rsp_mode.py)
  - ros_gz_bridge          (bridges gz ↔ ROS topics)
  - ros_gz_sim create      (spawns the URDF model into gz sim)

[F29 11-23] env SIM_CARTO_TF=field (launch_multi.sh 가 검사하고 export, carto 판만): 시뮬레이터 odom TF 끔 —
  브리지에서 /tf 항목 (DiffDrive Pose_V odom->child) 을 빼고 (/odom·/clock·/model pose 는 그대로; xacro <tf_topic> 은 지우지 않는다 —
  지우면 DiffDrive 가 /model/<n>/tf 로 낸다), 로봇 xacro 에 odom_child_frame:=base_link (/odom child = 현장 roboteq base_frame).
  cartographer 가 현장 lua 그대로 odom->base_link 를 낸다. 끔 (기본) 이면 xacro 명령·브리지 yaml 이 예전과 같다.
"""

import os
from pathlib import Path

import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, OpaqueFunction
from launch.substitution import Substitution
from launch.substitutions import Command, FindExecutable, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class _RobotXacro(Substitution):
    """[S6] launch 인자 robot_model → 로봇 xacro 경로. legacy (기본)·gz = mobile_robot_gz.urdf.xacro (예전과 글자 그대로),
    simple = amr_sim_robots/urdf/simple.urdf.xacro (B, D5 — 그 패키지는 simple·cad 일 때만 찾는다), [S7] cad = A (_cad). 그 밖은 기동 거부."""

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


class _BodyHalfArg(Substitution):
    """[O45 12-07] env SIM_BODY_HALF (빈값 = 끔) → xacro 명령 끝 조각 ' body_half:=<m>'. 끔이면 '' (= 예전 명령 그대로).
    simple·cad 만 (접촉 외형만 바뀐다 — 다른 로봇 라이다가 보는 scanband 는 그대로). legacy 는 visual 상자가 곧 라이다가 보는 몸체이고
    자기 라이다 최소 거리 (0.10 m) 와 가까워져 받지 않는다. 값 범위 검사 (0.30–0.34) 는 xacro 와 launch_multi.sh 가 한다."""

    def describe(self):
        return 'BodyHalfArg(SIM_BODY_HALF)'

    def perform(self, context):
        v = os.environ.get('SIM_BODY_HALF', '').split('#', 1)[0].strip()
        if not v:
            return ''
        m = context.launch_configurations.get('robot_model', 'legacy').strip().lower()
        if m not in ('simple', 'cad'):
            raise ValueError(f'SIM_BODY_HALF={v} 는 robot_model simple|cad 에서만 (지금 {m or "legacy"})')
        return f' body_half:={v}'


def _rsp_mode():
    """[S8] 같은 폴더의 rsp_mode.py (launch 인자 rsp: sim 기본 | v5). symlink 설치면 소스 폴더, 아니면 share/launch 사본."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'rsp_mode', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'rsp_mode.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _carto_tf_field():
    """[F29 11-23] env SIM_CARTO_TF=field 면 True (값 검사는 launch_multi.sh — 여기서는 field 만 켬)."""
    return os.environ.get('SIM_CARTO_TF', '').split('#', 1)[0].strip().lower() == 'field'


def _odom_child_args(ctf):
    """[F29] xacro 명령 끝에 붙일 조각 (끔이면 없음 = 예전 명령 그대로)."""
    return [' odom_child_frame:=base_link'] if ctf else []


def _drop_sim_odom_tf(entries, ctf):
    """[F29] 켬이면 브리지 템플릿의 /tf 항목 (DiffDrive odom TF) 을 뺀 새 목록. 끔이면 같은 항목 그대로."""
    return [e for e in entries if not (ctf and e.get('topic_name') == '/tf')]


def generate_launch_description():
    pkg_mobile_robot_gz_sim = get_package_share_directory('mobile_robot_gz_sim')
    ctf = _carto_tf_field()   # [F29]
    pkg_mobile_robot_desc = get_package_share_directory('mobile_robot_description')

    robot_urdf = os.path.join(
        pkg_mobile_robot_gz_sim, 'urdf', 'mobile_robot_gz.urdf.xacro')

    bridge_config = os.path.join(
        pkg_mobile_robot_gz_sim, 'configs', 'mobile_robot_bridge.yaml')

    # ---------- Launch arguments ----------
    declare_x = DeclareLaunchArgument('x_pose', default_value='0.0')
    declare_y = DeclareLaunchArgument('y_pose', default_value='0.0')
    declare_z = DeclareLaunchArgument('z_pose', default_value='0.12',
                                      description='Spawn height — 0.12 m so wheels clear ground')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')
    declare_robot_name = DeclareLaunchArgument(
        'robot_name', default_value='mobile_robot')
    # [복수대] gz 토픽 접두사 (xacro 의 gz_prefix 인자와 같은 값). "" 이면 1대 구성과 동일.
    declare_gz_prefix = DeclareLaunchArgument(
        'gz_prefix', default_value='',
        description='gz transport 토픽 접두사 (예: /r1). 여러 대를 한 월드에 띄울 때 '
                    '모델마다 다르게 준다. ROS 토픽 이름은 바뀌지 않는다.')
    # [S6] 로봇 모델. legacy (기본) = 예전 xacro 그대로. simple = B (amr_sim_robots, spec/simple.yaml). [S7] cad = A (CAD 메시는 git 밖 캐시)
    declare_robot_model = DeclareLaunchArgument(
        'robot_model', default_value='legacy', choices=['legacy', 'gz', 'simple', 'cad'],
        description='legacy (기본, = gz) | simple (S6 B 로봇, amr_sim_robots) | cad (S7 A 로봇, SIM_CAD_DIR 의 CAD 필요)')

    # ---------- Robot description (xacro → URDF string) ----------
    # [11-02] 라이다 거리 잡음·해상도 (m). 기본은 예전 값 0.01 / 0.01.
    lidar_noise = os.environ.get('SIM_LIDAR_NOISE', '0.01')
    lidar_res = os.environ.get('SIM_LIDAR_RES', '0.01')
    for _n, _v in (('SIM_LIDAR_NOISE', lidar_noise), ('SIM_LIDAR_RES', lidar_res)):
        if float(_v) < 0.0:
            raise ValueError(f'{_n}={_v} 는 0 이상이어야 한다')
    robot_description = Command([FindExecutable(name='xacro'), ' ', _RobotXacro(robot_urdf),
                                 ' gz_prefix:=', LaunchConfiguration('gz_prefix'),
                                 ' lidar_noise:=', lidar_noise,
                                 ' lidar_res:=', lidar_res, _BodyHalfArg()] + _odom_child_args(ctf))   # [O45] 끔이면 ''

    # ---------- Robot state publisher ----------
    # [S8] rsp:=sim (기본) 이 Node 그대로. rsp:=v5 면 이 Node 대신 amhs description.launch.py (rsp_mode.v5_rsp)
    rsp_mode = _rsp_mode()
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'use_sim_time': True,
        }],
        condition=rsp_mode.when('sim'),
    )
    robot_state_publisher_v5 = rsp_mode.v5_rsp(rsp_mode.when('v5'))

    # ---------- ros_gz_bridge ----------
    def _bridge(context, *args, **kwargs):
        """브리지 yaml 을 접두사에 맞춰 생성한다.

        템플릿(configs/mobile_robot_bridge.yaml)의 topic_name 은 ROS 이름이다.
        gz 쪽 이름(gz_topic_name)만 접두사를 붙이고, /clock 은 월드 공용이라
        그대로 둔다. /model/<name>/pose 는 스폰 이름을 따른다.
        접두사가 "" 이면 템플릿과 같은 내용이 된다.
        """
        prefix = LaunchConfiguration('gz_prefix').perform(context)
        name = LaunchConfiguration('robot_name').perform(context)
        with open(bridge_config) as f:
            entries = _drop_sim_odom_tf(yaml.safe_load(f), ctf)   # [F29] SIM_CARTO_TF=field 면 /tf 항목 뺌
        # [함정] ros_gz_bridge 의 yaml 은 `topic_name`(양쪽 같은 이름) **또는**
        # `ros_topic_name` + `gz_topic_name` 이다. 둘을 같이 쓰면 "mutually exclusive"
        # 로 항목 전체가 거부되어 브리지가 아무것도 안 만든다 (2대 첫 기동에서 당함).
        # [11-02 SAFE0] SIM_SAFETY_PLC=emu: 바퀴 명령은 PLC 에뮬레이터가 게이팅한 /cmd_vel_plc 에서 받는다
        #   (현장: velocity_modifier → /cmd_vel → roboteq 가 스캐너 필드로 게이팅). gz 쪽 이름은 그대로.
        plc_emu = os.environ.get('SIM_SAFETY_PLC', 'stub').strip().lower() == 'emu'
        # [N12 12-07] SIM_CMD_TIMEOUT 켬이면 바퀴 명령은 cmd_watchdog 출력 /cmd_vel_wd (emu 보다 뒤 — 현장 RWD 는 roboteq 안)
        cmd_wd = os.environ.get('SIM_CMD_TIMEOUT', '').split('#', 1)[0].strip().lower() not in ('', '0', 'off', 'false', 'no')
        for e in entries:
            if (plc_emu or cmd_wd) and e['topic_name'] == '/cmd_vel':
                e['ros_topic_name'] = '/cmd_vel_wd' if cmd_wd else '/cmd_vel_plc'
                e['gz_topic_name'] = prefix + '/cmd_vel'
                del e['topic_name']
                continue
            t = e['topic_name']
            if t.startswith('/model/mobile_robot/'):
                e['topic_name'] = t.replace('/model/mobile_robot/', f'/model/{name}/')
            elif t != '/clock' and prefix:
                del e['topic_name']
                e['ros_topic_name'] = t
                e['gz_topic_name'] = prefix + t
        tmp = tempfile.NamedTemporaryFile(
            mode='w', delete=False, prefix='gz_bridge_', suffix='.yaml')
        yaml.safe_dump(entries, tmp, default_flow_style=False)
        tmp.close()
        return [Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_bridge',
            parameters=[{
                'config_file': tmp.name,
                'use_sim_time': True,
            }],
            output='screen',
        )]

    bridge = OpaqueFunction(function=_bridge)

    # ---------- Spawn robot from robot_description topic ----------
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_mobile_robot',
        arguments=[
            '-name',  LaunchConfiguration('robot_name'),
            '-topic', '/robot_description',
            '-x',     LaunchConfiguration('x_pose'),
            '-y',     LaunchConfiguration('y_pose'),
            '-z',     LaunchConfiguration('z_pose'),
            '-Y',     LaunchConfiguration('yaw'),
        ],
        output='screen',
        condition=rsp_mode.when('sim'),   # [S8]
    )
    # [S8] rsp:=v5: /robot_description 은 v5 (TF 전용) 라서 물리 모델 (위 sim xacro, 같은 인자) 은 -string 으로 준다. 나머지 인자는 같다
    spawn_robot_v5 = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_mobile_robot',
        arguments=[
            '-name',   LaunchConfiguration('robot_name'),
            '-string', robot_description,
            '-x',      LaunchConfiguration('x_pose'),
            '-y',      LaunchConfiguration('y_pose'),
            '-z',      LaunchConfiguration('z_pose'),
            '-Y',      LaunchConfiguration('yaw'),
        ],
        output='screen',
        condition=rsp_mode.when('v5'),
    )

    # gz sim needs mobile_robot_description's share parent so it can resolve
    # model://mobile_robot_description/meshes/... URIs (converted from package://)
    set_gz_resource_desc = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        str(Path(pkg_mobile_robot_desc).parent))

    return LaunchDescription([
        declare_x,
        declare_y,
        declare_z,
        declare_yaw,
        declare_robot_name,
        declare_gz_prefix,
        declare_robot_model,
        rsp_mode.declare(),         # [S8] rsp (sim 기본 | v5)
        set_gz_resource_desc,
        robot_state_publisher,
        robot_state_publisher_v5,   # [S8] rsp:=v5 일 때만
        bridge,
        spawn_robot,
        spawn_robot_v5,             # [S8] rsp:=v5 일 때만
    ])
