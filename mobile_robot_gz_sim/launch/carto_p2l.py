"""[S9 항목 2] carto 판 pointcloud_to_laserscan (launch 인자 carto_p2l, 하네스 SIM_CARTO_P2L) — simulation.launch.py·field_stack.launch.py 가
importlib 로 불러 쓴다 (launch 파일 아님. rsp_mode.py 와 같은 꼴).

  carto_p2l:=  (빈값, 기본) 지금 그대로. 아무 노드도 더하지 않는다. Nav2 params 는 sim_overlay_scan·_cm 을 얹는다 (장애물 /scan, collision_monitor scan /scan)
  carto_p2l:=1   amhs hardware/sensors/pointcloud_to_laserscan/launch/pointcloud_to_laserscan_scan.launch.py 를 그대로 include 한다 (복사 0, override 0).
                 현장 mobile_robot_localization.sh:41 이 띄우는 것과 같은 노드 (/scan_matched_points2 → /scan_laserscan, base_link 0.1–0.3 m).
                 sim_overlay_scan.yaml 을 얹지 않는다 → 두 costmap obstacle_layer.scan_points2.topic = 현장 값 /scan_laserscan.
  carto_p2l:=cm  위 + sim_overlay_cm.yaml 도 뺀다 → collision_monitor laser_scan_source = 현장 값 (pointcloud /scan_matched_points2).
localization:=cartographer 에서만 (입력 /scan_matched_points2 는 cartographer_ros 가 낸다). 그 밖에 주면 기동 전에 멈춘다 (fail-closed).

include 는 GroupAction(scoped, forwarding=False) 안에 SetParameter('use_sim_time') 하나와 같이 둔다. 현장 launch 는 launch 인자·use_sim_time 이
없으므로 sim 에서 바꾸는 것은 use_sim_time 하나뿐이다 (전역 -p, 노드 params 보다 앞 — launch_ros node.py). 현장 launch 를 고치지 않는다.
기록: SIM_EFFECTIVE_DIR 가 있으면 <그 폴더>/carto_p2l.json (mode, launch 경로·sha256, 바뀐 nav2 키) — audit_effective.py 가 DECL 줄로 읽는다.
설계 docs/history/exec_s9/S9_DESIGN.md 2장.
[dflt2 11-20, 사용자 결정 2] 하네스 (launch_multi.sh) 빈값은 carto 판이면 1 (AMCL 판은 끔) 이다 — 하네스가 carto_p2l:=1 을 붙인다. 이 launch 인자의 기본 (인자 없음) 은 끔 그대로 둔다:
  하네스의 옛 판 재현 (SIM_CARTO_P2L=0) 은 '인자 없음 = 옛 동작' 에 기대어 옛 판과 명령 줄이 글자 그대로 같다. 기본을 바꾸면 그 길이 깨진다
  (docs/history/exec_dflt2/DEFAULTS.md 3장).
"""
import hashlib
import json
import os

from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

MODES = ('', '1', 'cm')
P2L_PKG = 'pointcloud_to_laserscan'
P2L_LAUNCH = 'pointcloud_to_laserscan_scan.launch.py'
# 모드마다 현장 값으로 돌아가는 nav2 키 (sim_overlay_scan.yaml / sim_overlay_cm.yaml 을 빼서)
SCAN_KEYS = ['global_costmap.global_costmap.ros__parameters.obstacle_layer.scan_points2.topic',
             'local_costmap.local_costmap.ros__parameters.obstacle_layer.scan_points2.topic']
CM_KEYS = ['collision_monitor.ros__parameters.laser_scan_source.type',
           'collision_monitor.ros__parameters.laser_scan_source.topic']


def norm(value):
    """'' | '1' | 'cm'. 그 밖은 ValueError. ('#' 뒤 설명·공백·대소문자는 하네스 _isf_norm 과 같게 무시)"""
    v = (value or '').split('#', 1)[0].strip().lower()
    if v not in MODES:
        raise ValueError(f'carto_p2l={value!r} ({"|".join(m or "빈값" for m in MODES)})')
    return v


def field_keys(mode):
    return SCAN_KEYS + (CM_KEYS if mode == 'cm' else []) if mode else []


def check(mode, localization):
    """mode 를 정규화하고 localization 과 맞는지 본다. 맞지 않으면 RuntimeError (기동 전)."""
    m = norm(mode)
    if m and localization != 'cartographer':
        raise RuntimeError(f'carto_p2l:={m} (SIM_CARTO_P2L) 는 localization:=cartographer 에서만 쓴다 '
                           f'(지금 localization:={localization}) — 입력 /scan_matched_points2 는 cartographer 가 낸다')
    return m


def declare():
    return DeclareLaunchArgument(
        'carto_p2l', default_value='',
        description='[S9] 빈값 (기본, 예전 그대로) | 1 (amhs pointcloud_to_laserscan_scan.launch.py include, costmap 장애물 = /scan_laserscan) '
                    '| cm (+ collision_monitor 소스 = 현장 pointcloud /scan_matched_points2). localization:=cartographer 에서만')


def launch_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory(P2L_PKG), 'launch', P2L_LAUNCH)


def _record(mode, path, use_sim_time):
    out = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
    if not out:
        return
    os.makedirs(out, exist_ok=True)
    with open(path, 'rb') as f:
        sha = hashlib.sha256(f.read()).hexdigest()
    rec = {'mode': mode, 'launch': path, 'launch_realpath': os.path.realpath(path), 'launch_sha256': sha,
           'set_parameter': {'use_sim_time': use_sim_time}, 'field_keys': field_keys(mode),
           'overlays_dropped': ['sim_overlay_scan.yaml'] + (['sim_overlay_cm.yaml'] if mode == 'cm' else [])}
    with open(os.path.join(out, 'carto_p2l.json'), 'w') as f:
        json.dump(rec, f, indent=1, sort_keys=True)
        f.write('\n')


def _actions(context):
    mode = check(LaunchConfiguration('carto_p2l').perform(context), LaunchConfiguration('localization').perform(context))
    if not mode:
        return []
    from launch_ros.actions import SetParameter
    ust = LaunchConfiguration('use_sim_time').perform(context).strip().lower() in ('true', '1', 'yes', 'on')
    path = launch_path()
    if not os.path.isfile(path):
        raise RuntimeError(f'carto_p2l:={mode}: {path} 가 없다 (build_ws.sh --packages-select {P2L_PKG})')
    _record(mode, path, ust)
    print(f'[carto_p2l] {mode}: {P2L_PKG} = amhs {P2L_LAUNCH} include (use_sim_time {ust} 만 SetParameter), '
          f'현장 값 키 {len(field_keys(mode))} 개', flush=True)
    return [GroupAction(scoped=True, forwarding=False, actions=[
        SetParameter(name='use_sim_time', value=ust),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path))])]


def action():
    """simulation.launch.py 의 LaunchDescription 에 넣는 것 하나. 빈값이면 아무것도 안 낸다."""
    return OpaqueFunction(function=_actions)
