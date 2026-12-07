"""[isaac_fleet_ws carto] grid34 cartographer 지도(pbstream) 만들기 — Isaac 1대 + RSP + cartographer mapping (Nav2·AMCL 없음).
gz 하네스 cartographer_mapping.launch.py 와 같은 cartographer 설정 (mobile_robot_gz_sim/configs/cartographer_sim_mapping.lua =
현장 mobile_robot_bringup/config/cartographer_mapping.lua + sim 4줄: map_frame carto_map, published_frame odom,
provide_odom_frame false, publish_to_tf false) 과 같은 리맵 (scan_1=f_scan, scan_2=b_scan).
gz 판은 AMCL+Nav2 로 주행했지만, 여기서는 truth_route_driver.py 가 Isaac 참값으로 주행한다 (map->odom 소유자 없음).
RSP 는 하네스(isaac_simulation.launch.py)와 같은 xacro·인자.
스캔은 localization 과 같게 isaac_scan_restamp.py (패키지 scripts, 첫 광선 stamp) 경유 — ISF_CARTO_SCAN_RESTAMP=0 이면 원래 토픽 (map_v1 은 그렇게 만들었다).
  ROS_DOMAIN_ID=191 ros2 launch <이 파일>
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('mobile_robot_gz_sim')
    desc = Command([FindExecutable(name='xacro'), ' ', os.path.join(pkg, 'urdf', 'mobile_robot_gz.urdf.xacro'),
                    ' gz_prefix:=/r1 lidar_noise:=0.01 lidar_res:=0.01'])
    restamp = os.environ.get('ISF_CARTO_SCAN_RESTAMP', '1').strip() not in ('0', 'false')
    ws = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
    sfx = '_carto' if restamp else ''
    # [g2 11-18] restamp 는 패키지 scripts (SIM_SCRIPTS_DIR → <share>/scripts; 예전 WS/harness — 은퇴)
    sd = os.environ.get('SIM_SCRIPTS_DIR', '').strip() or os.path.join(pkg, 'scripts')
    extra = [ExecuteProcess(cmd=['python3', os.path.join(sd, 'isaac_scan_restamp.py')], output='screen')] if restamp else []
    return LaunchDescription(extra + [
        DeclareLaunchArgument('cartographer_config_dir', default_value=os.path.join(pkg, 'configs')),
        DeclareLaunchArgument('configuration_basename', default_value='cartographer_sim_mapping.lua'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen', parameters=[{'robot_description': ParameterValue(desc, value_type=str), 'use_sim_time': True}]),
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node', output='screen',
             remappings=[('scan_1', 'f_scan' + sfx), ('scan_2', 'b_scan' + sfx)],
             parameters=[{'use_sim_time': True}],
             arguments=['-configuration_directory', LaunchConfiguration('cartographer_config_dir'),
                        '-configuration_basename', LaunchConfiguration('configuration_basename')]),
    ])
