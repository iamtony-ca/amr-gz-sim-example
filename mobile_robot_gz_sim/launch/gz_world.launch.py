"""
gz_world.launch.py — gz 월드만 띄운다 (로봇 없음). [복수대 전용]

한 월드에 로봇을 여러 대 띄울 때는 월드는 한 번만 띄우고, 로봇마다
  ROS_DOMAIN_ID=<다른 값> ros2 launch mobile_robot_gz_sim field_stack.launch.py \
      start_gz:=False robot_name:=r1 gz_prefix:=/r1 x_pose:=... y_pose:=...
로 스폰 + 스택을 붙인다. simulation.launch.py 의 월드 기동 부분과 같은 내용이다.

사용법:
  ros2 launch mobile_robot_gz_sim gz_world.launch.py            # GUI 포함
  ros2 launch mobile_robot_gz_sim gz_world.launch.py headless:=True   # (센서가 빠지므로 권장 안 함)
"""
import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    pkg_gz_sim = get_package_share_directory('mobile_robot_gz_sim')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')

    declare_headless = DeclareLaunchArgument(
        'headless', default_value='False',
        description='True 면 GUI 없이. depot.sdf 가 headless 일 때 gz Sensors 를 빼므로 '
                    '라이다가 필요한 구성에서는 False 로 둘 것')
    declare_world = DeclareLaunchArgument(
        'world', default_value=os.path.join(pkg_gz_sim, 'worlds', 'depot.sdf'))

    set_gz_resource_models = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(pkg_gz_sim, 'models'))
    # 로봇 메시(model://mobile_robot_description/...)도 서버·GUI 가 찾을 수 있게.
    # 1대 구성에서는 spawn_robot.launch.py 가 같은 launch 안에서 넣어 줬지만,
    # 월드를 따로 띄우면 이 프로세스가 직접 알아야 한다 (충돌은 프리미티브라 물리에는
    # 영향 없고 시각만 빠지지만, 로그가 오류로 가득 찬다).
    set_gz_resource_desc = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        str(Path(get_package_share_directory('mobile_robot_description')).parent))

    world_sdf = tempfile.mktemp(prefix='mobile_robot_world_', suffix='.sdf')
    world_sdf_xacro = ExecuteProcess(
        cmd=['xacro', '-o', world_sdf, ['headless:=', headless], world])
    gz_server = ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world_sdf], output='screen')
    gz_server_after_xacro = RegisterEventHandler(
        event_handler=OnProcessExit(target_action=world_sdf_xacro, on_exit=[gz_server]))
    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        # [09-20 CPU] gui:=False 면 GUI 클라이언트(gz sim -g, 실측 CPU 52 %) 만 끈다. headless 와 달리
        # 월드 SDF 는 그대로라 **센서(라이다)는 살아 있다**.
        condition=IfCondition(PythonExpression(['not ', headless, ' and ', LaunchConfiguration('gui')])),
        launch_arguments={'gz_args': '-v4 -g'}.items())
    remove_temp_sdf = RegisterEventHandler(
        event_handler=OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _: os.path.exists(world_sdf) and os.remove(world_sdf))]))

    return LaunchDescription([
        declare_headless, DeclareLaunchArgument('gui', default_value='True',
                                           description='[09-20] False 면 gz GUI 클라이언트만 끈다 (센서 유지, CPU 절약)'),
    declare_world,
        set_gz_resource_models, set_gz_resource_desc, world_sdf_xacro, remove_temp_sdf,
        gz_server_after_xacro, gz_client,
    ])
