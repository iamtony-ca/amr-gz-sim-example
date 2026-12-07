"""[isaac_fleet_ws] prev_sim 에서 가져온 선택 노드를 로봇 한 대(한 ROS 도메인)에 붙이는 launch. 모두 기본 꺼짐.

launch_multi.sh 가 로봇마다 ROS_DOMAIN_ID=150+i 로 띄우는 스택 안에서 include 하거나, 같은 도메인으로 따로 띄운다:
  ROS_DOMAIN_ID=150 ISF_RUN=<판> ros2 launch amr_sim_bridge adopted_robot_extras.launch.py \
      with_imu_filter:=true robot_name:=r1
인자:
  with_imu_filter  (false)  /imu_raw -> /imu 5 Hz 저역 (Isaac 이 /imu_raw 를 낼 때만 의미)
  with_odom_relay  (false)  /odom_raw -> /odom 필드 공분산 (Isaac 이 /odom_raw 를 낼 때만 의미)
  with_sim_monitor (false)  5 s 요약 로그 (판 중 상시 실행은 권장하지 않음 — CAD_PLAN 3.4)
  robot_name (r1), localization (SIM_LOCALIZATION 또는 amcl), scan (ISF_SCAN 또는 a)
  imu_filter_params / odom_relay_params: yaml 경로 (기본 패키지 config/)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_sim_bridge')
    loc = os.environ.get('SIM_LOCALIZATION', '').split('#', 1)[0].strip().lower() or 'amcl'
    scan = (os.environ.get('ISF_SCAN', '') or 'a').lower()
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('with_imu_filter', default_value='false'),
        DeclareLaunchArgument('with_odom_relay', default_value='false'),
        DeclareLaunchArgument('with_sim_monitor', default_value='false'),
        DeclareLaunchArgument('robot_name', default_value='r1'),
        DeclareLaunchArgument('localization', default_value=loc),
        DeclareLaunchArgument('scan', default_value=scan),
        DeclareLaunchArgument('imu_filter_params', default_value=os.path.join(share, 'config', 'imu_filter.yaml')),
        DeclareLaunchArgument('odom_relay_params', default_value=os.path.join(share, 'config', 'odom_relay.yaml')),
        Node(package='amr_sim_bridge', executable='imu_filter', name='imu_filter', output='screen',
             parameters=[lc('imu_filter_params')], condition=IfCondition(lc('with_imu_filter'))),
        Node(package='amr_sim_bridge', executable='odom_relay', name='odom_relay', output='screen',
             parameters=[lc('odom_relay_params')], condition=IfCondition(lc('with_odom_relay'))),
        Node(package='amr_sim_bridge', executable='sim_monitor', name='isf_sim_monitor', output='screen',
             arguments=['--robot', lc('robot_name'), '--mode', lc('localization'), '--scan', lc('scan'),
                        '--domain', os.environ.get('ROS_DOMAIN_ID', '150')],
             condition=IfCondition(lc('with_sim_monitor'))),
    ])
