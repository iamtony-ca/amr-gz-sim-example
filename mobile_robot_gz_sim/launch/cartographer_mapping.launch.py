"""
cartographer_mapping.launch.py

sim 월드(depot)의 cartographer 지도(.pbstream)를 만들기 위한 launch.

구성:
  - simulation.launch.py 를 localization:=amcl 로 포함 (기존 depot.yaml + AMCL 로
    로봇을 안전하게 주행시킨다)
  - 그 위에 cartographer_node 를 mapping 모드로 추가

cartographer 의 map_frame 은 configs/cartographer_sim_mapping.lua 에서 'carto_map'
으로 두었다. 맵을 만드는 동안에는 AMCL 이 map -> odom 을 발행하고 있으므로 TF 를
분리해야 충돌하지 않는다. pbstream 내부 좌표계는 프레임 이름과 무관하므로, 나중에
localization 모드에서 map_frame='map' 으로 로드해도 문제 없다.

사용법은 scripts/make_depot_carto_map.sh 참고. 직접 돌릴 때:
  ros2 launch mobile_robot_gz_sim cartographer_mapping.launch.py headless:=False use_rviz:=False
  # 로봇을 여기저기 주행시킨 뒤
  ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
  ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
      "{filename: '/tmp/depot_carto.bag.pbstream', include_unfinished_submaps: false}"
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    pkg_gz_sim = get_package_share_directory('mobile_robot_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir')
    configuration_basename = LaunchConfiguration('configuration_basename')

    declare_cmds = [
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation clock'),
        DeclareLaunchArgument(
            'headless', default_value='False',
            description='gz sim GUI. 센서(gpu_lidar)를 쓰려면 False 여야 한다 '
                        '- depot.sdf 가 headless 일 때 gz Sensors 시스템을 빼기 때문.'),
        DeclareLaunchArgument('use_rviz', default_value='False',
                              description='Launch RViz2'),
        DeclareLaunchArgument(
            'cartographer_config_dir',
            default_value=os.path.join(pkg_gz_sim, 'configs'),
            description='cartographer lua 설정 디렉터리'),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='cartographer_sim_mapping.lua',
            description='cartographer lua 파일명 (mapping 용)'),
    ]

    # 주행용 sim + Nav2 (AMCL 로 알려진 지도 위를 안전하게 돌아다닌다)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz_sim, 'launch', 'simulation.launch.py')),
        launch_arguments={
            'localization': 'amcl',
            'headless': headless,
            'use_rviz': use_rviz,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # mapping 모드 cartographer (-load_state_filename 없음)
    # remapping 은 현장과 동일 (scan_1 = 전방 라이다, scan_2 = 후방 라이다)
    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        remappings=[('scan_1', 'f_scan'), ('scan_2', 'b_scan')],
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', cartographer_config_dir,
                   '-configuration_basename', configuration_basename],
    )

    # gz sim 과 센서가 올라온 뒤에 cartographer 시작
    cartographer_delayed = TimerAction(period=12.0, actions=[cartographer])

    return LaunchDescription(declare_cmds + [sim, cartographer_delayed])
