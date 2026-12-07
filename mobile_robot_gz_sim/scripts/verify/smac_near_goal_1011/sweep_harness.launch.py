#!/usr/bin/env python3
"""gz sim 없이 planner_server 만 띄우는 sweep 하네스.

노드: map_server, (filter_mask_server, costmap_filter_info_server), static TF map->odom->base_link,
      planner_server (현장 GridBased 등), static_nav/static_planner_server (현장 StaticGridBased),
      oracle_dubin/planner_server, oracle_rs/planner_server (판정용, make_params.py 참고),
      lifecycle_manager 들.

ROS_DOMAIN_ID 등 환경변수는 호출하는 쪽(run_sweep.sh)이 정한다.

인자:
  map:=<map yaml 절대경로>        (기본 sim net_grid34.yaml)
  mask:=<keepout mask yaml | ''>  (기본 sim net_grid34_keepout.yaml, '' 이면 filter 서버를 안 띄움)
  params:=<params yaml>           (기본 params/sweep_params.yaml — make_params.py 산출물)
  static:=true|false              (static_planner_server 도 띄울지)
  costmap_res:=map|param|<m>      (global costmap resolution 파라미터. 기본 map = 지도 해상도와 같게.
                                   param = 현장 값 0.03 그대로 — 0.05 지도에서 gz sim 과 같은 불일치 재현.
                                   _resolve_costmap_res 설명 참고)
  oracles:=true|false             (oracle_dubin/planner_server, oracle_rs/planner_server — 판정용, 별도 프로세스)
  base_x:=, base_y:=              (base_link 위치. use_start=true 라 계획에는 영향 없음)
  log_level:=info
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_MAPS = _SP.PKG + '/maps'


def _resolve_costmap_res(params, map_yaml, mode):
    """global costmap 'resolution' 파라미터를 정한다.

    smac(SmacPlannerHybrid)은 configure 시점의 costmap 해상도로 minimum_turning_radius,
    analytic_expansion_max_length, lookup table 을 cell 단위로 바꿔 둔다. 그 시점은 static layer 가
    지도를 받아 costmap 을 지도 해상도로 바꾸기 *전* 이라, 파라미터 resolution(현장 0.03)과 지도 해상도가
    다르면 smac 이 틀린 cell 단위로 계속 탐색한다 (예: 0.05 지도면 반경 0.3 m -> 10 cell = 0.5 m).
    mode: 'map'   = 지도 해상도로 맞춤 (현장처럼 지도 0.03 + 파라미터 0.03 인 상태를 재현, 기본)
          'param' = 파라미터 값 그대로 (gz sim field_stack 처럼 0.05 지도 + 0.03 파라미터 상태 재현)
          숫자    = 그 값"""
    if mode == 'param':
        return params
    if mode == 'map':
        res = float(yaml.safe_load(open(map_yaml))['resolution'])
    else:
        res = float(mode)
    d = yaml.safe_load(open(params))
    blocks = [d.get('global_costmap', {}).get('global_costmap')]
    for ns in ('static_nav', 'oracle_dubin', 'oracle_rs'):
        blocks.append(d.get(ns, {}).get('global_costmap', {}).get('global_costmap'))
    for b in blocks:
        if b:
            b['ros__parameters']['resolution'] = res
    outd = os.path.join(HERE, 'params', '_resolved')
    os.makedirs(outd, exist_ok=True)
    out = os.path.join(outd, f'sweep_params_res{res:g}.yaml')
    with open(out, 'w') as f:
        yaml.safe_dump(d, f, sort_keys=False, allow_unicode=True)
    print(f'[sweep_harness] costmap resolution param = {res} (mode={mode}) -> {out}')
    return out


def _setup(context):
    map_yaml = LaunchConfiguration('map').perform(context)
    mask_yaml = LaunchConfiguration('mask').perform(context)
    params = LaunchConfiguration('params').perform(context)
    cres = LaunchConfiguration('costmap_res').perform(context)
    params = _resolve_costmap_res(params, map_yaml, cres)
    use_static = LaunchConfiguration('static').perform(context).lower() in ('1', 'true', 'yes')
    use_oracles = LaunchConfiguration('oracles').perform(context).lower() in ('1', 'true', 'yes')
    bx = LaunchConfiguration('base_x').perform(context)
    by = LaunchConfiguration('base_y').perform(context)
    ll = LaunchConfiguration('log_level').perform(context)
    args = ['--ros-args', '--log-level', ll]

    nodes = [
        Node(package='tf2_ros', executable='static_transform_publisher', name='sweep_tf_map_odom',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='sweep_tf_odom_base',
             arguments=['--x', bx, '--y', by, '--frame-id', 'odom', '--child-frame-id', 'base_link']),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, {'yaml_filename': map_yaml, 'use_sim_time': False}], arguments=args),
    ]
    managed = ['map_server']
    if mask_yaml:
        nodes += [
            Node(package='nav2_map_server', executable='map_server', name='filter_mask_server',
                 output='screen',
                 parameters=[params, {'yaml_filename': mask_yaml, 'use_sim_time': False}], arguments=args),
            Node(package='nav2_map_server', executable='costmap_filter_info_server',
                 name='costmap_filter_info_server', output='screen', parameters=[params], arguments=args),
        ]
        managed += ['filter_mask_server', 'costmap_filter_info_server']
    nodes.append(Node(package='nav2_planner', executable='planner_server', name='planner_server',
                      output='screen', parameters=[params], arguments=args))
    managed.append('planner_server')
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_sweep', output='screen',
                      parameters=[{'autostart': True, 'node_names': managed, 'bond_timeout': 0.0}]))
    if use_oracles:
        for ns in ('oracle_dubin', 'oracle_rs'):
            nodes += [
                Node(package='nav2_planner', executable='planner_server', name='planner_server',
                     namespace=ns, output='screen', parameters=[params],
                     remappings=[('map', '/map')], arguments=args),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_oracle', namespace=ns, output='screen',
                     parameters=[{'autostart': True, 'node_names': ['planner_server'], 'bond_timeout': 0.0}]),
            ]
    if use_static:
        nodes += [
            Node(package='nav2_planner', executable='planner_server', name='static_planner_server',
                 namespace='static_nav', output='screen', parameters=[params],
                 remappings=[('map', '/map')], arguments=args),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_static', namespace='static_nav', output='screen',
                 parameters=[{'autostart': True, 'node_names': ['static_planner_server'],
                              'bond_timeout': 0.0}]),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(SIM_MAPS, 'net_grid34.yaml')),
        DeclareLaunchArgument('mask', default_value=os.path.join(SIM_MAPS, 'net_grid34_keepout.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(HERE, 'params', 'sweep_params.yaml')),
        DeclareLaunchArgument('static', default_value='true'),
        DeclareLaunchArgument('oracles', default_value='true'),
        DeclareLaunchArgument('costmap_res', default_value='map'),
        DeclareLaunchArgument('base_x', default_value='0.0'),
        DeclareLaunchArgument('base_y', default_value='0.0'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_setup),
    ])
