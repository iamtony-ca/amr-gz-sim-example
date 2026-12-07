"""
field_stack.launch.py

현장 기동 스크립트 scripts/amr_batch/mobile_robot_localization.sh 와 **같은 노드
구성**으로 sim 을 띄운다. 실물 하드웨어에 붙는 노드만 gz sim / 스텁으로 대체한다.

현장 스크립트와의 대응 (순서도 동일):

  현장                                         sim
  ------------------------------------------   --------------------------------------
  docker zenoh_server                          (없음 - ZED 스트림용, sim 에 ZED 없음)
  mobile_robot_bringup (모터/라이다/IMU/QR)     gz sim + ros_gz_bridge
  three_scan_merger_ros2                       동일 (simulation.launch.py 안)
  pointcloud_to_laserscan (cartographer 클라우드) (없음 - costmap 은 /scan 을 직접 봄, 11-03 정정: ZED 아님)
                                               [S9] carto_p2l:=1|cm 이면 amhs launch 그대로 (simulation.launch.py)
  mobile_robot_localization_norviz             cartographer_localization_launch.py
                                               (pbstream pure localization, 현장과 동일)
  amr_bringup run_amr_bringup                  amhs navigation_launch.py 그대로 include (nav2_launch.py, 비조합, preload 없음)
  rviz_launch                                  use_rviz:=True
  velocity_modifier                            동일 (respawn 없음 = amhs, D1)
  winros_bridge / winros_bridge_to_dock        winros_bridge 만 (relay 가 관제 흉내, respawn 없음 = amhs, D1)
  monitoring                                   with_monitoring:=True 로 선택
  lidar_auto_docking / visp / marker_auto_dock (없음 - 도킹 하드웨어/ViSP)
  navigation_manager                           동일
  safety_plc (SICK PLC)                        safety_plc_sim.py (스텁)
  nav_safety_manager                           동일
  robot_status_manager                         동일
  replan_monitor (path_validator)              동일
  multi_agent_behavior (fleet_decision)        동일
  roi_range_manager                            동일
  zed_laser_filter / zed_box_to_laser / zed_monitoring   (없음 - ZED 없음)
  map_editor_server                            (없음 - 별도 웹 툴)

[S9 항목 3, 11-20] field_include:=ac (7f16537..b0e325d 에서는 빈값 = ac, [dflt2 11-20] 빈값 = 0 으로 되돌림 — 켜서 쓰는 모드) 는 노드 속성이 현장 launch 와 같은 일곱 (scan_merger·navigation_manager·nav_safety_manager·
robot_status_manager·roi_range_manager·nav_stuck_manager + fleet_decision 안쪽 launch) 을 amhs launch 그대로 include 한다
(launch/field_include.py — GroupAction scoped + SetParameter use_sim_time). 아래 두 이유는 남은 재선언 (velocity_modifier·winros_bridge,
시험 env·fleet_config 가 있을 때의 노드, path_validator 래퍼) 과 field_include:=0 길의 설명이다. 1 은 SetParameter 로 풀었다
(노드 yaml 에 use_sim_time 이 없을 때만 — S9_DESIGN.md 3.3절).

현장 launch 파일을 그대로 include 하지 않고 노드를 여기서 다시 선언하는 이유는 두 가지다.
  1. 대부분의 현장 launch 가 use_sim_time 인자를 받지 않는다. sim 에서 wall clock 을 쓰면
     TF lookup 이 sim 시각과 어긋나 path_validator 등이 동작하지 않는다.
  2. run_path_validator / run_fleet_decision 은 launch 인자를 받지 않고 자체적으로
     ammr_common_config 의 common_ammr.yaml 을 읽어 파라미터를 덮어쓴다. 여기서는
     같은 파일을 같은 방식으로 읽어 같은 덮어쓰기를 수행한다 (현장과 동일한 값).

사용법:
  ros2 launch mobile_robot_gz_sim field_stack.launch.py
  ros2 launch mobile_robot_gz_sim field_stack.launch.py use_rviz:=True
  ros2 launch mobile_robot_gz_sim field_stack.launch.py with_monitoring:=True
"""

import copy
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def _replace_keys_recursively(data, rewrites):
    """현장 run_path_validator.launch.py 의 동명 함수와 동일한 동작."""
    if isinstance(data, dict):
        for k, v in data.items():
            if k in rewrites and rewrites[k] is not None:
                data[k] = rewrites[k]
            elif isinstance(v, dict):
                _replace_keys_recursively(v, rewrites)
        # [FIX CFG-1] 위 루프는 params 에 **이미 있는** 키만 덮어쓴다. 그래서
        # common_ammr.yaml 에 로봇을 추가해도 params 에 자리(블록)가 없는 로봇은
        # 빠졌다 (22대 등록 → 6대만 반영, 나머지는 machine_id 0). robot_ids 를 가진
        # 노드 아래에는 목록의 모든 로봇 블록을 보장해서 common_ammr.yaml 이 실제로
        # 단일 소스가 되게 한다. params 파일의 기존 블록은 죽은 기본값으로 남는다.
        if 'robot_ids' in data:
            for bot_id in rewrites.get('robot_ids') or []:
                if bot_id in rewrites and rewrites[bot_id] is not None:
                    data[bot_id] = copy.deepcopy(rewrites[bot_id])


def _common_settings(path=None):
    """현장 run_path_validator / run_fleet_decision 처럼 로봇 등록 (common_settings) 을 읽는다.

    path: [복수대] 로봇별 common_ammr.yaml (하네스는 늘 준다). 비어 있으면 $SIM_COMMON_AMMR → 현장
    common_ammr_default.yaml + amhs_overrides/common_ammr/robots_sim.yaml (S9 항목 1, scripts/common_ammr_sim.py).
    예전의 sim 사본 (config/common_ammr_sim.yaml)·default 로 말없이 떨어지는 길은 없앴다 (파일이 없으면 기동 실패).
    """
    return _common_ammr_module().common_settings(path or None)


def _common_ammr_module():
    """[S9 항목 1] scripts/common_ammr_sim.py 를 로드한다 (현장 default + delta 합치기)."""
    import importlib.util
    path = os.path.join(
        get_package_share_directory('mobile_robot_gz_sim'),
        'scripts', 'common_ammr_sim.py')
    spec = importlib.util.spec_from_file_location('common_ammr_sim', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _sim_params_module():
    """scripts/make_sim_params.py 를 로드한다 (현장 params + sim_overlay 병합기)."""
    import importlib.util
    path = os.path.join(
        get_package_share_directory('mobile_robot_gz_sim'),
        'scripts', 'make_sim_params.py')
    spec = importlib.util.spec_from_file_location('make_sim_params', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _carto_p2l_module():
    """[S9 항목 2] 같은 폴더의 carto_p2l.py (launch 인자 carto_p2l 의 값 검사·기록)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'carto_p2l', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'carto_p2l.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _nav2_launch_module():
    """[S9 항목 4] 같은 폴더의 nav2_launch.py (launch 인자 nav2_launch 의 값 검사)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'nav2_launch', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'nav2_launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _field_include_module():
    """[S9 항목 3] 같은 폴더의 field_include.py (launch 인자 field_include: 빈값 = DEFAULT | 0 | ac | 1)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'field_include', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'field_include.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _save_effective(src, name):
    """[11-03 감사] $SIM_EFFECTIVE_DIR (launch_multi.sh 가 로봇마다 준다) 에 실제로 넘긴 설정 파일 사본을 남긴다."""
    out_dir = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
    if out_dir and src and os.path.isfile(src):
        import shutil
        os.makedirs(out_dir, exist_ok=True)
        # [U9 11-19] copyfile: 내용만 (src 가 NamedTemporaryFile 0600 이어도 사본은 폴더 기본 ACL 을 따른다). 예전 copy 는 mode 까지 복사했다
        shutil.copyfile(src, os.path.join(out_dir, name))


def _fleet_cfg_path(context, base_path):
    """[11-03 감사 B3] fleet_config 는 delta 만 받는다 — amhs 원본 + delta 를 합친 파일 경로를 돌려준다.
    인자가 없으면 amhs 원본 그대로. 합친 결과와 바뀐 키는 $SIM_EFFECTIVE_DIR (있으면) 에 남긴다."""
    delta_path = _arg(context, 'fleet_config')
    if not delta_path:
        _save_effective(base_path, 'fleet_decision_effective.yaml')   # amhs 원본 그대로
        return base_path
    import importlib.util
    path = os.path.join(get_package_share_directory('mobile_robot_gz_sim'), 'scripts', 'fleet_cfg_delta.py')
    spec = importlib.util.spec_from_file_location('fleet_cfg_delta', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    out_dir = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        out = os.path.join(out_dir, 'fleet_decision_effective.yaml')
    else:
        out = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='_fleet_decision.yaml').name
    info = mod.build(base_path, delta_path, out)      # 규칙 위반이면 ValueError → 기동 실패 (fail-closed)
    print(f"[field_stack] fleet_decision = amhs({info['base_md5']}) + delta {os.path.basename(delta_path)} "
          f"→ {info['merged_md5']} changed={info['changed']} why={info['why']!r}", flush=True)
    if out_dir:
        with open(os.path.join(out_dir, 'fleet_decision_delta_info.yaml'), 'w') as f:
            yaml.safe_dump(info, f, sort_keys=False, allow_unicode=True)
    return out


def _arg(context, name):
    return LaunchConfiguration(name).perform(context)


def _sim_localization(context):
    """[11-03 corner_stuck P3] SIM_LOCALIZATION=truth → 참값 위치추정 (scripts/truth_localizer.py).

    AMCL 은 그대로 돌되 tf_broadcast: false 로 map->odom 을 내지 않고, truth_localizer 가 gz 참값 자세로
    map->odom 을 낸다. sim AMCL 의 교차로 편향 5–15 cm 를 없애려는 sim 전용 대체 (현장에는 없음).
    localization:=amcl 에서만 뜻이 있다 — cartographer 트랙에서 주면 map->odom 이 둘이 되므로 기동을 막는다 (fail-closed).
    비우거나 amcl 이면 예전과 똑같다.
    """
    # [S5 d1 ← isaac_field_stack.launch.py, d3 11-18 gz 도] 하네스는 SIM_LOCALIZATION=cartographer 도 준다 — launch_multi.sh 가
    #   localization:=cartographer 로 띄우고, 여기서는 둘이 같은지만 확인한다 (어긋나면 fail-closed). 비우면 localization 인자 값 그대로.
    #   (예전 gz 분기는 cartographer 를 RuntimeError 로 막았다. 돌려준 값은 'truth' 인지만 쓰인다 → 비운 경우 gz 동작은 같다)
    # [F29 11-23] SIM_CARTO_TF=field (시뮬레이터 odom TF 끔) 는 cartographer 트랙에서만 — 아니면 odom->base TF 를 아무도 안 낸다 (단독 기동도 fail-closed)
    if (os.environ.get('SIM_CARTO_TF', '').split('#', 1)[0].strip().lower() == 'field'
            and _arg(context, 'localization') != 'cartographer'):
        raise RuntimeError('SIM_CARTO_TF=field 는 localization:=cartographer 에서만 쓴다 '
                           f"(지금 localization:={_arg(context, 'localization')})")
    mode = os.environ.get('SIM_LOCALIZATION', '').split('#', 1)[0].strip().lower()
    if not mode:
        return 'amcl' if _arg(context, 'localization') == 'amcl' else _arg(context, 'localization')
    if mode not in ('amcl', 'truth', 'cartographer'):
        raise RuntimeError(f'SIM_LOCALIZATION 은 amcl|truth|cartographer 중 하나: {mode!r}')
    if mode == 'truth' and _arg(context, 'localization') != 'amcl':
        raise RuntimeError(f'SIM_LOCALIZATION={mode} 는 localization:=amcl 에서만 쓴다 '
                           f"(지금 localization:={_arg(context, 'localization')})")
    if mode == 'cartographer' and _arg(context, 'localization') != 'cartographer':
        raise RuntimeError('SIM_LOCALIZATION=cartographer 는 localization:=cartographer 에서만 쓴다 '
                           f"(지금 localization:={_arg(context, 'localization')})")
    return mode


def _nav2_params(context, *args, **kwargs):
    """Nav2 params 를 확정해서 simulation.launch.py 에 넘긴다.

    기본(params_file 미지정)은 현장 amr_bringup/params/nav2_params.yaml 에
    localization 트랙에 맞는 오버레이를 얹은 것이다
    (cartographer -> sim_overlay.yaml, amcl -> + sim_overlay_amcl.yaml).
    현장 params 는 이미
      velocity_smoother --cmd_vel_smoothed--> collision_monitor
        --cmd_vel_adjusted--> velocity_modifier --cmd_vel--> 모터
    체인이라, 여기서 따로 손볼 게 없다.

    params_file 을 명시로 넘긴 경우(예전 sim 전용 params)에만, collision_monitor 가
    곧바로 cmd_vel 을 쏘지 않도록 한 번 더 막는다. 그대로 두면 velocity_modifier 와
    같은 /cmd_vel 에 동시에 publish 해서 로봇이 목표 근처에서 v=0.01 로 기어다닌다.

    [복수대] common_ammr_file 로 로봇별 신원을, amcl 이면 스폰 위치(x_pose/y_pose/yaw)
    로 initial_pose 를 덮는다. 둘 다 기본값이면 1대 구성과 같다.

    [주의] default_nav_to_pose_bt_xml 은 현장 값으로 맞추지 않는다.
    현장 nav2_params.yaml 에 값이 들어있긴 하지만 실제 운용에서는 쓰이지 않는
    죽은 설정이다(현장 동작은 navigation_manager -> NavigateThroughPoses 경로만 탄다).
    """
    params_file = _arg(context, 'params_file')
    localization = _arg(context, 'localization')
    truth_loc = _sim_localization(context) == 'truth'     # [11-03 corner_stuck P3]
    map_yaml = _arg(context, 'map')          # 비어 있으면 simulation.launch 기본값에 맡긴다
    # [S9 항목 2] carto_p2l:=1|cm (하네스 SIM_CARTO_P2L) — cartographer 트랙만. 오버레이 scan (cm) 을 빼고 simulation.launch.py 가
    #   amhs pointcloud_to_laserscan_scan.launch.py 를 include 한다 (launch/carto_p2l.py). 빈값 = 예전 그대로 (인자도 안 넘긴다)
    p2l = _carto_p2l_module().check(_arg(context, 'carto_p2l'), localization)
    if p2l and params_file:
        raise RuntimeError(f'carto_p2l:={p2l} 는 params_file 을 명시한 판과 같이 쓰지 않는다 (오버레이를 빼는 모드)')
    # [sw68 field 12-01 정리] SIM_FOOTPRINT 후보 길 (nav2·pv·roi 덮기) 지움 — 현장 = sw68 = 기본. 하네스가 빈값이 아니면 멈춘다 (paths.sh sim_footprint_norm)
    if params_file:
        with open(params_file) as f:
            data = yaml.safe_load(f)
        cm = data.get('collision_monitor', {}).get('ros__parameters', {})
        if cm.get('cmd_vel_out_topic') == 'cmd_vel':
            cm['cmd_vel_out_topic'] = 'cmd_vel_adjusted'
        if truth_loc:      # [11-03 corner_stuck P3] AMCL 은 돌되 map->odom 은 truth_localizer 가 낸다
            data.setdefault('amcl', {}).setdefault('ros__parameters', {})['tf_broadcast'] = False
        tmp = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.yaml')
        yaml.dump(data, tmp, default_flow_style=False)
        tmp.close()
        params_file = tmp.name
    else:
        pkg_gz_sim = get_package_share_directory('mobile_robot_gz_sim')
        # [함정] 현장 nav2_params.yaml 에는 `map_server: yaml_filename: ""` 이 노드 이름을
        # 명시해서 들어 있다. nav2_bringup/localization_launch.py 는 map 경로를 별도
        # 파라미터 dict(`/**` 와일드카드 파일)로 뒤에 넘기는데, rcl 은 **노드 이름이 명시된
        # 항목을 파일 순서와 무관하게 와일드카드보다 우선**하므로 그 경로가 묻혀 map_server 가
        # 빈 파일명으로 뜨고 AMCL 은 "Waiting for map" 에서 멈춘다 (2대 첫 기동에서 당함;
        # cartographer 트랙은 sim 자체 launch 가 map_server 를 따로 띄워 안 걸렸다).
        # 그래서 병합 params 의 map_server 블록에 경로를 직접 써 넣는다.
        # 지도는 두 트랙 모두 depot_carto.yaml. depot.yaml 은 원점이 달라(AMCL 전용으로
        # 만들어진 옛 지도) waypoint 좌표(depot_carto 기준)가 지도 밖으로 나가 플래너가
        # 303/304(START/GOAL_OUTSIDE_MAP)로 실패한다 (2대 첫 기동에서 당함).
        map_yaml = _arg(context, 'map') or os.path.join(pkg_gz_sim, 'maps', 'depot_carto.yaml')
        extra = {'map_server': {'ros__parameters': {'yaml_filename': map_yaml}}}
        if localization == 'amcl':
            # [함정] x_pose/y_pose 는 **gz 월드 좌표**이고 AMCL initial_pose 는 **map 좌표**다.
            # depot 월드와 depot_carto 지도는 원점이 달라 gz = map + (5.8628, 0.1704)
            # (place_box.py / obstacle_manager.py 의 실측값; 1대 기본 스폰 (5.86,0.17) 이
            # map (0,0) 인 것과 같은 말). 같은 값을 둘 다에 넣으면 5.86 m 어긋난 채 시작해
            # AMCL 이 엉뚱한 곳에 수렴한다 (2대 첫 기동에서 당함).
            extra['amcl'] = {'ros__parameters': {'initial_pose': {
                'x': float(_arg(context, 'x_pose')) - float(_arg(context, 'map_offset_x')),
                'y': float(_arg(context, 'y_pose')) - float(_arg(context, 'map_offset_y')),
                'yaw': float(_arg(context, 'yaw'))}}}
            if truth_loc:  # [11-03 corner_stuck P3] AMCL 은 돌되 map->odom 은 truth_localizer 가 낸다
                extra['amcl']['ros__parameters']['tf_broadcast'] = False
        # [S5 f] agent_layer:=v2 (multi_agent_nav2_v2 복제 플러그인) 는 10-30 에 지웠다 (SETUP.md:213). 분기도 지우고 거부만 남긴다
        if (_arg(context, 'agent_layer') or 'v1') == 'v2':
            raise RuntimeError('agent_layer:=v2 (LAYER=v2) 는 10-30 에 지웠다 — v1 만')
        # [정책 A/B, 09-20] bt_xml:=<파일> 이면 through_poses BT 를 sim 복제본으로 바꾸고
        # sim 전용 BT 노드 라이브러리를 plugin_lib_names 에 더한다 (현장 목록은 그대로 두고 append).
        bt_xml = _arg(context, 'bt_xml')
        if bt_xml:
            _mod = _sim_params_module()
            with open(_mod.default_source()) as _f:
                _libs = (yaml.safe_load(_f).get('bt_navigator', {})
                         .get('ros__parameters', {}).get('plugin_lib_names', []) or [])
            _add = [n for n in (_arg(context, 'bt_plugin_libs') or 'get_yield_goal_action').split(',') if n]
            # [09-20] BT 후퇴는 ReverseReedsShepp(후진 전용 Smac) 로 푼다. 현장 tolerance 0.01 은 '정확한 자세' 를 요구해
            # 양보 기동처럼 대략만 물러나면 되는 경우에 자주 실패한다 → sim 실험군에서만 0.25 로 완화하고 접근 반복을 늘린다.
            with open(_mod.default_source()) as _f:
                _base = yaml.safe_load(_f)
            _pl = (_base.get('planner_server', {}).get('ros__parameters', {}) or {})
            _names = list(_pl.get('planner_plugins', []) or [])
            _rrs = dict(_pl.get('ReverseReedsShepp', {}) or {})
            # [09-20 사용자] 후퇴 경로도 recovery 처럼 플래너 2개로 폴백한다.
            # A: 현장 ReverseReedsShepp 에 tolerance 만 완화. B: 같은 후진 전용 플러그인을 **성기게**(downsample 2,
            # 각도 bin 36, tolerance 0.5, 반복 상한 2배) 돌려 A 가 못 푸는 자리를 빠르게 푼다.
            # [09-20 사용자] 현장 recovery 는 1차 kinematic(amr_smac REEDS_SHEPP, tolerance 0.25) → 2차 **A\*** (ammr_navfn,
            # use_astar, 최종 방향 무시) → truncate 다. 후퇴 경로도 같은 구조로: A = 후진 전용 Hybrid, B = A\* (격자 최단경로라
            # 기구학 제약이 없어 경로 생성이 훨씬 쉽다). B 로 만든 경로는 BT 가 1.2 m 로 잘라 ReverseRPP(후진 허용) 가 따라간다.
            _recov_tol = _arg(context, 'recovery_planner_tolerance') or '0.2'
            _navfn = dict(_pl.get('RecoveryGridBased2', {}) or {})
            _navfn.update({'plugin': 'ammr_navfn_planner::NavfnPlanner', 'use_astar': True,
                           'allow_unknown': True, 'tolerance': 0.3, 'use_final_approach_orientation': False})
            # [09-22 사용자] 현장 recovery 의 A* 폴백(`RecoveryGridBased2`) 은 tolerance 가 **0.01** 이다.
            # 잼 구간 실측에서 이 플래너가 384회 실패했고 사유가 전부 "Failed to create plan with tolerance of: 0.010000"
            # — 경로 탐색이 아니라 **목표점 0.01 m 안의 빈 칸을 못 찾아서** 실패한 것이다(목표가 덮여 있거나 벽에 붙어 있음).
            # 회복용 폴백이라면 목표 근처에만 닿으면 되므로 sim 실험군에서 0.2 로 완화해 효과를 잰다. 현장 파일은 그대로 둔다.
            extra['planner_server'] = {'ros__parameters': {
                'planner_plugins': _names + (['ReverseAStar'] if 'ReverseAStar' not in _names else []),
                'ReverseReedsShepp': {'tolerance': 0.25, 'max_on_approach_iterations': 3000},
                'RecoveryGridBased2': {'tolerance': float(_recov_tol)},
                'ReverseAStar': _navfn}}
            # [09-22 사용자] "후퇴 전용일 필요는 없고 조금 가볍게만" — 그래서 별도 인스턴스를 만들지 않고
            # 현장 `RecoveryFollowPath1`(regulated MPPI) 의 **연산량만** 낮춰 recovery·후퇴가 같은 컨트롤러를 쓰게 둔다.
            # 근거: MPPI 판(M1~M3) 은 후퇴 성공률이 61 % 로 가장 높았지만 완주 99 / 로봇별 최소 2 로 무너졌다.
            # 5대가 batch 2000 x 56 steps 를 동시에 돌리면 제어 주기가 밀린다(CPU 총량은 60 % 미만이었다).
            _cs = (_base.get('controller_server', {}).get('ros__parameters', {}) or {})
            _mppi = copy.deepcopy(_cs.get('RecoveryFollowPath1', {}) or {})
            if _mppi:
                _mppi['batch_size'] = int(_arg(context, 'mppi_batch') or 800)
                _mppi['time_steps'] = int(_arg(context, 'mppi_steps') or 40)
                # [09-22] 경로 반전(K-turn) 관문 완화. 현장 값은 xy 0.05 m / yaw 0.06 rad 로,
                # **후진 경로는 시작부터 방향이 반대**라 이 관문을 5 cm·3.4도 안에 맞춰야 다음 구간으로 넘어간다.
                # 좁은 통로에서 그 정밀도를 못 맞추면 컨트롤러가 그 자리에 머문다.
                _mppi['inversion_xy_tolerance'] = float(_arg(context, 'mppi_inv_xy') or 0.15)
                _mppi['inversion_yaw_tolerance'] = float(_arg(context, 'mppi_inv_yaw') or 0.2)
                # [09-23] CostCritic 가설: `consider_footprint: true` + `collision_cost: 1e6` 이면
                # 옆에 로봇이 붙었을 때 **모든 후보 궤적이 충돌 비용을 받아 '정지' 가 최선**이 될 수 있다.
                # (실측: MPPI 후퇴 지시 뒤 20 s 동안 89 %가 0.2 m 미만 이동.)
                # 안전 검사는 behavior_server 기동 쪽에 그대로 남아 있으므로, 여기서는 후보 평가 비용만 낮춰 본다.
                _cc = dict(_mppi.get('CostCritic', {}) or {})
                _fp = _arg(context, 'mppi_cost_fp')
                if _fp:
                    _cc['consider_footprint'] = (_fp.lower() == 'true')
                _ccost = _arg(context, 'mppi_collision_cost')
                if _ccost:
                    _cc['collision_cost'] = float(_ccost)
                if _cc:
                    _mppi['CostCritic'] = _cc
                extra['controller_server'] = {'ros__parameters': {'RecoveryFollowPath1': _mppi}}
                # [V2.32 09-25 사용자] 후퇴 전용 MPPI 인스턴스 `YieldFollowPath` — 현장 recovery 용 RecoveryFollowPath1 은 그대로 둔다.
                # 위에서 가볍게 만든 sim 설정을 복사하고 critic 임계만 바꾼다. 선택된 컨트롤러만 계산하므로
                # 후진하지 않을 때 CPU 부담은 없고, 인스턴스 하나만큼 메모리만 는다.
                # YIELD_MPPI_THRESH: GoalCritic·PathFollowCritic 의 threshold_to_consider (현장 1.4).
                # 짧은 후퇴 경로(1 m 안팎)에서도 경로 추종 항목이 살아 있게 하려면 이 값을 경로 길이보다 작게 둔다.
                # fleet_decision 쪽은 yield_reverse_controller: "YieldFollowPath" 설정(v229y)과 함께 써야 한다.
                _yt = os.environ.get('YIELD_MPPI_THRESH', '').strip()
                if _yt:
                    _ymp = copy.deepcopy(_mppi)
                    for _cn in ('GoalCritic', 'PathFollowCritic'):
                        _c = dict(_ymp.get(_cn, {}) or {})
                        _c['threshold_to_consider'] = float(_yt)
                        _ymp[_cn] = _c
                    _cplug = list(_cs.get('controller_plugins', []) or [])
                    extra['controller_server']['ros__parameters']['YieldFollowPath'] = _ymp
                    extra['controller_server']['ros__parameters']['controller_plugins'] = \
                        _cplug + (['YieldFollowPath'] if 'YieldFollowPath' not in _cplug else [])
            # [V2.32 09-25] YIELD_TRUNC: BT 가 후퇴 경로를 잘라 컨트롤러에 넘기는 길이(sim BT 기본 2.0 m).
            # 원본 BT 는 그대로 두고 값만 바꾼 임시 사본을 쓴다.
            # [V2.36 09-26] YIELD_BT_TOP=1: 곡선 후진 가지를 최상단으로 올린 BT(같은 폴더의 *_yield_top2.xml)를 쓴다.
            # 기존 BT 는 후진 가지가 '주 경로가 유효할 때' 의 파이프라인 안쪽에 있어, 막혀서 회복 중일 때는 한 번도 실행되지 않았다.
            if os.environ.get('YIELD_BT_TOP', '').strip() == '1' and bt_xml.endswith('_yield_top.xml'):
                _top = bt_xml[:-len('_yield_top.xml')] + '_yield_top2.xml'
                if os.path.exists(_top):
                    bt_xml = _top
            _ytr = os.environ.get('YIELD_TRUNC', '').strip()
            if _ytr:
                with open(bt_xml) as _f:
                    _xml = _f.read()
                _key = 'output_key="cfg_yield_trunc" value="'
                _i = _xml.find(_key)
                if _i >= 0:
                    _j = _xml.find('"', _i + len(_key))
                    _xml = _xml[:_i + len(_key)] + str(float(_ytr)) + _xml[_j:]
                    _tf = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='_' + os.path.basename(bt_xml))
                    _tf.write(_xml)
                    _tf.close()
                    bt_xml = _tf.name
            extra['bt_navigator'] = {'ros__parameters': {
                'default_nav_through_poses_bt_xml': bt_xml,
                'plugin_lib_names': list(_libs) + [n for n in _add if n not in _libs]}}
        # [V2.38 09-27 사용자] behavior_server 주기(현장 nav2_params 2080행 cycle_frequency: 1.0 #10.0) 를 sim 에서만 덮어쓴다.
        # 1 Hz 면 BackUp·DriveOnHeading·Spin 이 1초에 한 번만 충돌 검사·명령·취소 확인을 한다
        # (충돌 시험 S5: 0.3 m/s 로 좁혀 오는 로봇과 접촉). 현장 BT 의 Wait(0.1~0.5 s)도 실제로는 약 1 s 가 된다.
        # [09-28 CPU 비교] SIM_MPPI_LIGHT=1 → recovery·후진 MPPI 를 sim 이전 값(800·40)으로. 기본은 amhs 값.
        if os.environ.get('SIM_MPPI_LIGHT', '').strip() == '1':
            _cs_ov = extra.setdefault('controller_server', {}).setdefault('ros__parameters', {})
            for _cn in ('RecoveryFollowPath1', 'YieldFollowPath'):
                _cs_ov.setdefault(_cn, {}).update({'batch_size': 800, 'time_steps': 40})
        # [10-03 recovery MPPI rig] SIM_RECOVERY_MPPI=sim → RecoveryFollowPath1 의 plugin 만 sim 복제본
        #   (src/amr-gz-sim-example/recovery_mppi_sim, 파라미터 값은 현장 그대로). 비우면 amhs 원본 — A/B 용.
        #   [S5 f] 복제본 패키지는 10-30 에 지웠다 — 분기도 지우고 거부만 남긴다
        if os.environ.get('SIM_RECOVERY_MPPI', '').strip() == 'sim' or os.environ.get('SIM_YIELD_MPPI', '').strip() == 'sim':
            raise RuntimeError('SIM_RECOVERY_MPPI=sim / SIM_YIELD_MPPI=sim 은 10-30 에 지웠다 (recovery_mppi_sim 없음)')
        # [10-03] SIM_NAV2_OVERLAY=<yaml 절대경로>[,<yaml2>] → 노드별 파라미터를 deep-merge (MPPI·planner 파라미터 A/B 용)
        def _deep_merge(a, b):
            for k, v in b.items():
                a[k] = _deep_merge(a.get(k, {}), v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v
            return a
        for _ovp in [x.strip() for x in os.environ.get('SIM_NAV2_OVERLAY', '').split(',') if x.strip()]:
            with open(_ovp) as _f:
                _deep_merge(extra, yaml.safe_load(_f) or {})
        _bhz = os.environ.get('BEHAVIOR_CYCLE_HZ', '').strip()
        if _bhz:
            extra.setdefault('behavior_server', {}).setdefault('ros__parameters', {})['cycle_frequency'] = float(_bhz)
        # [09-29 BT 관제 pause gate 검증] SIM_BT_THROUGH_POSES=<파일 이름 또는 절대 경로>
        #   → bt_navigator 의 default_nav_through_poses_bt_xml **만** 바꾼다 (plugin·planner·controller 등은 현장 값 그대로).
        #   bt_xml:= 경로는 sim 실험군 설정까지 바꾸므로 현장 BT 비교에는 이것을 쓴다. 파일 이름만 주면 amr_bringup share 에서 찾는다.
        _sim_bt = os.environ.get('SIM_BT_THROUGH_POSES', '').strip()
        if _sim_bt:
            if not os.path.isabs(_sim_bt):
                _sim_bt = os.path.join(get_package_share_directory('amr_bringup'), 'behavior_trees', _sim_bt)
            if not os.path.exists(_sim_bt):
                raise RuntimeError(f'SIM_BT_THROUGH_POSES 파일이 없다: {_sim_bt}')
            extra.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})['default_nav_through_poses_bt_xml'] = _sim_bt
        params_file = _sim_params_module().write_temp(
            localization=localization,
            common_file=_arg(context, 'common_ammr_file') or None,
            extra_overrides=extra, p2l=p2l)
        _save_effective(params_file, 'nav2_params_effective.yaml')     # [11-03 감사] 실제로 넘긴 params 를 판 폴더에

    pkg_gz_sim = get_package_share_directory('mobile_robot_gz_sim')
    extra_args = {'map': map_yaml} if map_yaml else {}   # '' 를 넘기면 기본값이 죽는다
    isaac = _arg(context, 'sim_backend') == 'isaac'
    if p2l:
        extra_args['carto_p2l'] = p2l           # [S9 항목 2] 켰을 때만 (끔이면 simulation.launch.py 인자 그대로)
    _n2l = _arg(context, 'nav2_launch')
    if _n2l:
        extra_args['nav2_launch'] = _nav2_launch_module().norm(_n2l)   # [S9 항목 4] 줬을 때만 (빈값이면 simulation.launch.py 인자 그대로 = copy)
    # [S9 항목 3] scan_merger (simulation.launch.py) 도 같은 모드 — 정규화한 값을 늘 넘긴다 (빈값이면 field_include.DEFAULT)
    extra_args['field_include'] = _field_include_module().check(_field_include_module().norm(_arg(context, 'field_include')))
    if isaac:
        extra_args['sim_backend'] = 'isaac'     # [S5 d1] simulation.launch.py 가 gz 월드·스폰 대신 RSP 만, carto 는 Isaac 판
    _pb = ''
    if localization == 'cartographer':
        _pb = _arg(context, 'carto_pbstream') or os.environ.get('ISF_CARTO_PBSTREAM', '').strip()
    # [d3 11-18] gz 는 pbstream 을 따로 줬을 때만 (carto_pbstream:= 또는 env ISF_CARTO_PBSTREAM — 하네스 gz carto 판은 늘 export).
    #   그때 init pose·pbstream 을 carto_gz_* 로 넘긴다. 단독 depot 판 (둘 다 없음) 은 예전과 같다 (init pose 없음, depot pbstream).
    if localization == 'cartographer' and (isaac or _pb):
        # [S5 d1 ← isaac_field_stack] 현장 포크 init pose = 스폰 (map 좌표 = gz/world − map_offset, yaw rad) — AMCL initial_pose 와 같은 값
        extra_args.update({
            'carto_init_x': str(float(_arg(context, 'x_pose')) - float(_arg(context, 'map_offset_x'))),
            'carto_init_y': str(float(_arg(context, 'y_pose')) - float(_arg(context, 'map_offset_y'))),
            'carto_init_yaw': str(float(_arg(context, 'yaw'))),
        })
        if isaac and _pb:
            extra_args['carto_pbstream'] = _pb
        elif not isaac:
            extra_args.update({'carto_gz_use_init_pose': 'true', 'carto_gz_pbstream': _pb})
        print(f"[field_stack] localization:=cartographer — init pose ({extra_args['carto_init_x']}, {extra_args['carto_init_y']}, "
              f"{extra_args['carto_init_yaw']} rad), pbstream {_pb or '(simulation 기본값)'}", flush=True)
    # [현장 방식] filter_mask:=<keepout yaml> 이면 현장 amr_bringup/costmap_filter.launch.py 를 그대로 포함해
    # filter_mask_server + costmap_filter_info_server 를 띄운다 (nav2_params 의 keepout_filter 가 마스크를 받는다).
    # 통로 중앙에 로봇 폭만큼 비용을 칠하면 global path 가 벽(차선) 쪽으로 붙는다 — 현장에서 map.cfg map_nav2_filter 로 쓰던 것.
    actions = []
    if truth_loc:
        # [11-03 corner_stuck P3] t=0 에 띄운다 — costmap 이 activation 때 map->base_link 를 기다리므로 field 노드(t+32 s) 보다 먼저.
        print(f"[field_stack] SIM_LOCALIZATION=truth — map->odom 은 gz 참값 (/model/{_arg(context, 'robot_name')}/pose, "
              f"map_offset ({_arg(context, 'map_offset_x')}, {_arg(context, 'map_offset_y')})) 에서, "
              "AMCL 은 tf_broadcast: false (sim 전용 대체)", flush=True)
        actions.append(Node(
            package='mobile_robot_gz_sim', executable='truth_localizer.py', name='truth_localizer',
            output='screen', emulate_tty=True,
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'),
                         'robot_name': _arg(context, 'robot_name'),
                         'map_offset_x': float(_arg(context, 'map_offset_x')),
                         'map_offset_y': float(_arg(context, 'map_offset_y'))}],
            respawn=True, respawn_delay=2.0))
    mask_yaml = _arg(context, 'filter_mask')
    if mask_yaml:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('amr_bringup'), 'launch', 'costmap_filter.launch.py')),
            launch_arguments={'namespace': '', 'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'autostart': 'true', 'params_file': params_file, 'mask': mask_yaml,
                              'use_composition': 'False', 'container_name': 'nav2_container'}.items()))
    return actions + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz_sim, 'launch', 'simulation.launch.py')),
        launch_arguments={
            **extra_args,
            'params_file': params_file,
            'headless': LaunchConfiguration('headless'),
            'gui': LaunchConfiguration('gui'),          # [S5 d2]
            'rsp': LaunchConfiguration('rsp'),          # [S8]
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'localization': LaunchConfiguration('localization'),
            # [복수대]
            'start_gz': LaunchConfiguration('start_gz'),
            'robot_name': LaunchConfiguration('robot_name'),
            'gz_prefix': LaunchConfiguration('gz_prefix'),
            'robot_model': LaunchConfiguration('robot_model'),   # [S6]
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )]


# [정책 A/B] policy:=v1 은 현장 amhs 패키지(대조군), v2 는 sim 저장소의 실험 복제본
# (fleet_policy_v2/{multi_agent_behavior_v2, replan_monitor_v2}). 노드·토픽 이름은 같다.
#   [S5 f] v2 (fleet_policy_v2 = README 뿐, 패키지 없음) 는 지웠다. policy:=v2 는 거부 (preflight_amhs 도 POLICY=v2 를 거부한다)
_POLICY_PKGS = {
    'v1': {'fleet': 'multi_agent_behavior', 'validator': 'replan_monitor'},
}


def _policy_pkgs(context):
    policy = _arg(context, 'policy') or 'v1'
    if policy not in _POLICY_PKGS:
        raise ValueError(f'policy 는 v1 만 (v2 는 S5 f 에서 지웠다): {policy!r}')
    return _POLICY_PKGS[policy]


def _path_validator(context, *args, **kwargs):
    """현장 run_path_validator.launch.py 와 동일한 파라미터 덮어쓰기."""
    replan_dir = get_package_share_directory(_policy_pkgs(context)['validator'])
    common = _common_settings(_arg(context, 'common_ammr_file') or None)

    rewrites = {
        'self_machine_id': common['my_machine_id'],
        'robot_ids': common['robot_ids'],
    }
    for bot_id in common['robot_ids']:
        if bot_id in common:
            rewrites[bot_id] = common[bot_id]

    with open(os.path.join(replan_dir, 'config', 'path_validator.params.yaml')) as f:
        data = yaml.safe_load(f)
    _replace_keys_recursively(data, rewrites)
    # [V2.30 09-24] 실험군 전용: READY 목표 점유 검사의 노선 거리 상한을 환경변수로 덮어쓴다.
    # 비어 있으면 params 파일 그대로(= 현장 원본 동작, 상한 없음).
    # [V2.31 09-24] READY 교착 탈출(막힌 지 N 초 뒤에만 상한 적용)도 같은 방식으로 덮어쓴다.
    for _env, _key in (('PV_READY_GOAL_HORIZON_M', 'ready_goal_horizon_m'),
                       ('PV_READY_ESCAPE_AFTER_SEC', 'ready_escape_after_sec'),
                       ('PV_READY_ESCAPE_HORIZON_M', 'ready_escape_horizon_m')):
        _val = os.environ.get(_env, '').strip()
        if not _val:
            continue
        for _node in data.values():
            if isinstance(_node, dict) and 'ros__parameters' in _node:
                _node['ros__parameters'][_key] = float(_val)

    tmp = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.yaml')
    yaml.dump(data, tmp, default_flow_style=False)
    tmp.close()
    _save_effective(tmp.name, 'path_validator_effective.yaml')        # [11-03 감사]

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(replan_dir, 'launch', 'path_validator.launch.py')),
        launch_arguments={
            'params_file': tmp.name,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )]


def _path_validator_action():
    """[10-10 W1-3] PV_START_DELAY_SEC=<초> 이면 path_validator 만 field 노드보다 그만큼 늦게 띄운다.

    현장 순서 재현용: 현장은 Nav2 (planner_server + global costmap + AgentLayer) 가 먼저 activation 되고
    path_validator 는 60~100 s 뒤에 뜬다 (run_all_auto / mobile_robot_localization.sh). sim 은 field 노드를
    t+32 s 에 한꺼번에 띄워 PV 가 activation 전에 구독하므로, AgentLayer 의 첫 mask full 을 받는 (topic) 경로만
    탔다. 현장은 첫 full 이 구독자 없이 지나가 (fork Costmap2DPublisher 는 구독자 수를 먼저 본다) latch 되지
    않는다 — W1-3 의 global geometry seed 경로를 보려면 이 지연이 필요하다.
    비어 있거나 0 이면 예전과 같다 (OpaqueFunction 그대로). 지연은 field 노드 TimerAction(32 s) 안에서 센다
    (PV 기동 = t + 32 + PV_START_DELAY_SEC).
    """
    pv = OpaqueFunction(function=_path_validator)
    # [10-10 W1-3][리뷰] 계획의 '#env PV_START_DELAY_SEC=90   # 설명' 처럼 줄 끝 주석이 붙어 와도 숫자만 쓴다
    #   (예전에는 float() 가 실패해 그 로봇의 field_stack 전체가 RuntimeError 로 내려갔다).
    _d = os.environ.get('PV_START_DELAY_SEC', '').split('#', 1)[0].strip()
    try:
        delay = float(_d) if _d else 0.0
    except ValueError:
        raise RuntimeError(f'PV_START_DELAY_SEC 는 초(숫자)여야 한다: {_d!r}')
    if delay <= 0.0:
        return pv
    return TimerAction(period=delay, actions=[pv])


def _winros_shim_env(context):
    """[integ 2026-11-05, S5 d1 ← isaac_field_stack] winros_bridge 노드 **하나에만** 줄 env (amr_sim_bridge launch_helpers.winros_shim_env).

    ISF_WINROS_SHIM=1 → PATH=<amr_sim_bridge share>/sim_bin:$PATH (gnome-terminal·sudo shim: 8002 재기동 해석, 8282 sudo reboot 차단),
    MY_AMR_BATCH=<share>/amr_batch (이 판·이 도메인의 cartographer_node 만 죽이는 kill_cartographer.sh), ISF_CARTO_RELOC_LAUNCH/ARGS.
    값이 없으면 SIM_LOCALIZATION=cartographer 일 때만 켠다 (launch_multi.sh 는 정한 값을 export 한다). 꺼져 있으면 {} — 예전과 같은 Node.
    켜졌는데 amr_sim_bridge 가 없으면 기동을 막는다 (fail-closed). [S5 e] gz 도 같다 (d1 에서는 gz 늘 {} 였다)."""
    v = os.environ.get('ISF_WINROS_SHIM', '').split('#', 1)[0].strip().lower()
    if v:
        on = v in ('1', 'true', 'yes', 'on')
    else:
        on = os.environ.get('SIM_LOCALIZATION', '').split('#', 1)[0].strip().lower() == 'cartographer'
    if not on or not _arg(context, 'with_winros_bridge').lower() in ('true', '1'):
        return {}
    try:
        from amr_sim_bridge.launch_helpers import winros_shim_env
    except ImportError as e:
        raise RuntimeError(f'ISF_WINROS_SHIM 이 켜졌는데 amr_sim_bridge 를 import 하지 못했다 ({e}) — '
                           'build_ws.sh --packages-select amr_sim_bridge') from e
    env = winros_shim_env()
    print(f"[field_stack] winros shim: PATH 앞 {env['PATH'].split(os.pathsep)[0]}, MY_AMR_BATCH {env['MY_AMR_BATCH']}, "
          f"carto_reloc {env.get('ISF_CARTO_RELOC_LAUNCH', 'none')}", flush=True)
    return env


def _cmd_timeout():
    """[N12 12-07] env SIM_CMD_TIMEOUT (하네스 공통 모드, 기본 끔): 빈값·0·off → None, 0.1–5.0 (s) → float. 그 밖은 기동 거부.
    켜면 바퀴 명령 사슬 끝에 amr_sim_bridge cmd_watchdog (현장 Roboteq RWD 1000 ms 흉내) — spawn_robot (gz 브리지)·run_fleet (Isaac
    --cmd-topic) 이 /cmd_vel_wd 를 바퀴 명령으로 받는다."""
    v = os.environ.get('SIM_CMD_TIMEOUT', '').split('#', 1)[0].strip().lower()
    if v in ('', '0', 'off', 'false', 'no'):
        return None
    t = float(v)
    if not 0.1 <= t <= 5.0:
        raise ValueError(f'SIM_CMD_TIMEOUT={v} (빈값|0|0.1–5.0 s)')
    return t


def _field_nodes(context, *args, **kwargs):
    """현장 스크립트가 띄우는 노드들 (하드웨어 전용 제외).

    OpaqueFunction 인 이유: [복수대] common_ammr_file / winros_config 인자를 읽어야
    해서 launch 시점에 만든다. 인자가 비어 있으면 예전과 같은 파일을 쓴다.
    """
    use_sim_time = LaunchConfiguration('use_sim_time')
    common = _common_settings(_arg(context, 'common_ammr_file') or None)
    # [S9 항목 3] field_include: 노드마다 amhs launch 를 그대로 include 할지 (field_include.py). 0 = 아래 재선언 그대로 (S9 전)
    fi = _field_include_module()
    fi_mode = fi.check(fi.norm(_arg(context, 'field_include')))
    fi_ust = _arg(context, 'use_sim_time').strip().lower() in ('true', '1', 'yes', 'on')

    # [S5 h1, D1] respawn 은 amhs launch 를 따른다. 기본 True 10 s 는 amhs 에서 respawn 10 s 인 노드용
    #   (nav_safety·robot_status·roi·fleet_decision·nav_stuck). amhs 에 respawn 이 없는 노드는 respawn=False.
    def node(pkg, exe, name, params=None, extra=None, respawn=True):
        p = [{'use_sim_time': use_sim_time}]
        if params:
            p.insert(0, params)
        if extra:
            p.append(extra)
        return Node(package=pkg, executable=exe, name=name, output='screen',
                    emulate_tty=True, parameters=p,
                    **({'respawn': True, 'respawn_delay': 10.0} if respawn else {}))

    def cfg(pkg, fname):
        return os.path.join(get_package_share_directory(pkg), 'config', fname)

    # 현장 진입점. 기본은 winros_bridge 패키지 config (amhs 의 현장 server_ip / my_ip
    # / 포트 5001~5004). [복수대] 로봇마다 포트가 겹치면 안 되므로
    # (winros_bridge 는 INADDR_ANY:포트 에 bind 한다) winros_config 로 로봇별 파일을 준다.
    # launch 파일이 참조하는 monitoring/config/winros_bridge.yaml 은 존재하지 않으므로
    # winros_bridge 패키지 자신의 config 를 직접 넘긴다.
    winros_cfg = _arg(context, 'winros_config') or cfg('winros_bridge', 'winros_bridge.yaml')
    _shim_env = _winros_shim_env(context)      # [integ] 기본 {} (ISF_WINROS_SHIM 꺼짐) → Node 인자가 예전과 같다

    # [10-10 W1-5] SIM_NAV2_OVERLAY 파일들 안의 navigation_manager_node.ros__parameters 를 navigation_manager 에 넘긴다
    #   (예: global_costmap_fast_clear.yaml 의 global_costmap_clear_service). 그 키가 없으면 예전과 같다.
    #   (같은 키가 Nav2 params 임시 파일에도 deep-merge 되지만 그 이름의 Nav2 노드가 없어 쓰이지 않는다.)
    _navmgr_ov = fi.navmgr_overlay()   # [S9 항목 3] 같은 읽기를 field_include.py 로 옮김 (include 를 못 하는 조건이기도 하다)
    _absent = (tuple(fi.absent_nodes())
               + (() if _arg(context, 'with_navigation_manager').lower() in ('true', '1') else ('navigation_manager',))
               + (() if _arg(context, 'with_winros_bridge').lower() in ('true', '1') else ('winros_bridge',)))
    fi_inc, fi_red = fi.plan(fi_mode, fleet_config=_arg(context, 'fleet_config'), navmgr_ov=_navmgr_ov, absent=_absent)
    #   scan_merger 는 simulation.launch.py 가 같은 모드·같은 규칙 (조건 없음) 으로 띄운다 — 여기서는 기록에만 들어간다
    fi.record(fi_mode, fi_inc, fi_red, fi_ust,
              {'fleet_decision': {'my_id': str(common['my_machine_id'])}, 'winros_bridge': {'config': winros_cfg}})
    if fi_mode != '0':
        print(f"[field_stack] field_include={fi_mode}: amhs launch include {fi_inc}, 재선언 {fi_red}", flush=True)
    if 'fleet_decision' in fi_inc:      # include 길도 effective 사본 (amhs 원본 그대로) 을 남긴다 — 재선언 길은 node() 인자에서
        _fleet_cfg_path(context, cfg(_policy_pkgs(context)['fleet'], 'fleet_decision.yaml'))

    def inc(key, **kw):
        """[S9 항목 3] amhs launch 그대로 (GroupAction scoped + SetParameter use_sim_time)."""
        return fi.include_action(key, fi_ust, **kw)

    field_nodes = [
        # SICK safety PLC 대체 스텁. BT 의 CheckSafetyPlcCondition 과
        # nav_safety_manager 의 set_area 검증이 이걸 필요로 한다.
        # [11-02 SAFE0] SIM_SAFETY_PLC=emu → 현장 PLC 로직·필드·roboteq 게이팅 에뮬레이터
        #   (/cmd_vel → /cmd_vel_plc, 브리지가 /cmd_vel_plc 를 바퀴로; spawn_robot.launch.py 같은 변수).
        #   기본 (미설정·stub) 은 예전 스텁 — 기존 계획·기준선과 같은 조건.
        (Node(package='mobile_robot_gz_sim', executable='safety_plc_emu.py',
              name='safety_plc_emu', output='screen', emulate_tty=True,
              parameters=[{'use_sim_time': use_sim_time}])
         if os.environ.get('SIM_SAFETY_PLC', 'stub').strip().lower() == 'emu' else
         Node(package='mobile_robot_gz_sim', executable='safety_plc_sim.py',
              name='safety_plc_sim', output='screen', emulate_tty=True,
              parameters=[{'use_sim_time': use_sim_time}])),

        # [S5 h1, D1] amhs velocity_modifier.launch.py:6-16 에 respawn 이 없다 → sim 도 없음 (죽으면 정지, TODO_FIELD F36)
        (inc('velocity_modifier') if 'velocity_modifier' in fi_inc else
         node('velocity_modifier', 'velocity_modifier_node', 'velocity_modifier', respawn=False)),
        # [09-27] 현장 navigation_manager.launch.py 처럼 패키지 yaml 을 넘긴다 — use_command_services(토픽/action 방식)를
        # 여기서 고른다. winros_bridge.yaml 의 같은 이름 값과 짝이 맞아야 명령이 전달된다.
        (inc('navigation_manager', condition=IfCondition(LaunchConfiguration('with_navigation_manager')))
         if 'navigation_manager' in fi_inc else
         Node(package='navigation_manager', executable='navigation_manager_node',
             name='navigation_manager_node', output='screen', emulate_tty=True,
             parameters=[cfg('navigation_manager', 'navigation_manager.yaml'), {'use_sim_time': use_sim_time}]
                        + ([{'use_command_services': os.environ['SIM_CMD_SERVICES'].strip().lower() == 'true'}]
                           if os.environ.get('SIM_CMD_SERVICES', '').strip() else [])   # [09-28 CPU 비교]
                        + ([_navmgr_ov] if _navmgr_ov else []),   # [10-10 W1-5]
             respawn=True, respawn_delay=10.0,
             condition=IfCondition(LaunchConfiguration('with_navigation_manager')))),
        (inc('nav_safety_manager') if 'nav_safety_manager' in fi_inc else
         node('nav_safety_manager', 'nav_safety_manager_node', 'nav_safety_manager_node',
              cfg('nav_safety_manager', 'nav_safety_manager.yaml'))),
        # robot_status_manager: 현장 원본을 그대로 쓴다.
        # (예전에는 use_sim_time 에서 기동 즉시 ValueError 로 죽어 sim 사본을 뒀지만,
        #  현장 원본에 음수 시각 가드가 들어가면서 사본이 필요 없어졌다.)
        (inc('robot_status_manager') if 'robot_status_manager' in fi_inc else
         node('robot_status_manager', 'robot_status_manager_node', 'robot_status_manager',
              cfg('robot_status_manager', 'robot_status_manager.yaml'))),
        # robot_status 에 따라 agent_layer.roi_range_m / local footprint_padding 을
        # 동적으로 바꾼다 — 조정 로직의 입력이라 복수대에서도 뺄 수 없다.
        (inc('roi_range_manager') if 'roi_range_manager' in fi_inc else
         node('navigation_manager', 'roi_range_manager_node', 'roi_range_manager_node',
              cfg('navigation_manager', 'roi_range_manager.yaml'))),   # [sw68 field 12-01 정리] SIM_FOOTPRINT roi padding extra 지움 (끔 = None 이던 것과 같은 인자)
        # 현장 run_fleet_decision.launch.py 와 동일하게 common 설정의 machine id 를 넘긴다
        #   [S9 항목 3] include 면 현장 안쪽 fleet_decision.launch.py my_id:=<로봇별> (래퍼 run_fleet_decision 은 share common_ammr 고정).
        #   fleet_config (delta) 가 있으면 재선언 (안쪽 launch 는 share yaml 고정). 둘 다 _fleet_cfg_path 가 effective 사본을 남긴다
        (inc('fleet_decision', launch_arguments={'my_id': str(common['my_machine_id'])})
         if 'fleet_decision' in fi_inc else
         node(_policy_pkgs(context)['fleet'], 'fleet_decision_node', 'fleet_decision_node',
              _fleet_cfg_path(context, cfg(_policy_pkgs(context)['fleet'], 'fleet_decision.yaml')),   # [11-03] delta 만
              {'my_machine_id': common['my_machine_id']})),
        _path_validator_action(),
        # [11-05 롱런] SIM_LONGRUN_QUIET=1 이면 winros_bridge 로그를 WARN 이상만 (amhs 코드는 그대로, ROS 로그 수준 인자만).
        #   하네스 r<N>.log 의 약 60 % 가 이 노드 INFO ('Path Callback'·'ROS_ONLINE'·'Packet over' …, 5 대 2 h 판 로봇당 18 만 줄) 이고
        #   분석 도구는 이 줄을 읽지 않는다. 기본 (env 없음) 은 예전과 같다.
        #   [S9 항목 3] field_include:=1 이면 amhs winros_bridge_launch.py config:=<로봇별>, shim env 는 같은 그룹 SetEnvironmentVariable
        (inc('winros_bridge', launch_arguments={'config': winros_cfg}, env=_shim_env,
             condition=IfCondition(LaunchConfiguration('with_winros_bridge')))
         if 'winros_bridge' in fi_inc else
         Node(package='winros_bridge', executable='winros_bridge_node',
             name='winros_bridge', output='screen', emulate_tty=True,
             parameters=[winros_cfg, {'use_sim_time': use_sim_time}],
             ros_arguments=(['--log-level', 'winros_bridge:=warn']
                            if os.environ.get('SIM_LONGRUN_QUIET', '').split('#', 1)[0].strip() == '1' else []),
             # [S5 h1, D1] amhs winros_bridge_launch.py:27-36 에 respawn 이 없다 → sim 도 없음 (TODO_FIELD F36)
             condition=IfCondition(LaunchConfiguration('with_winros_bridge')),
             **({'additional_env': _shim_env} if _shim_env else {}))),
    ]

    # [09-28 OP 검증 H3] 현장 배치 스크립트처럼 nav_stuck_manager 를 띄운다 (amhs 설정 480 s).
    # fleet 무진전 보고를 끈 뒤로 긴 무진전은 이 노드만 처리한다. SIM_NAV_STUCK=0 이면 끈다.
    # SIM_NAV_STUCK_TIMEOUT=<초> 는 시험 전용 덮어쓰기 (S9).
    if os.environ.get('SIM_NAV_STUCK', '1').strip() != '0':
        _to = os.environ.get('SIM_NAV_STUCK_TIMEOUT', '').strip()
        field_nodes.append(inc('nav_stuck_manager') if 'nav_stuck_manager' in fi_inc else
                           node('navigation_manager', 'nav_stuck_manager_node', 'nav_stuck_manager_node',
                                cfg('navigation_manager', 'nav_stuck_manager.yaml'),
                                {'timeout_sec': float(_to)} if _to else None))
        # nav_stuck_manager 는 /tracked_pose(cartographer 발행)를 본다. amcl 트랙에는 없으므로 TF 로 채운다.
        if _arg(context, 'localization') == 'amcl':
            field_nodes.append(node('mobile_robot_gz_sim', 'tracked_pose_sim.py', 'tracked_pose_sim'))
    # [09-28 OP 검증 H2] 도킹 흉내: 하네스 relay 가 dwell 의 도킹 구간에 <판 폴더>/dock_<mid> 를 만든다.
    _dock_dir = os.environ.get('SIM_DOCK_FLAG_DIR', '').strip()
    if _dock_dir:
        field_nodes.append(node('mobile_robot_gz_sim', 'dock_monitoring_sim.py', 'dock_monitoring_sim',
                                {'flag_file': os.path.join(_dock_dir, f"dock_{common['my_machine_id']}")}))

    monitoring = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('monitoring'), 'launch', 'monitoring_launch.py')),
        condition=IfCondition(LaunchConfiguration('with_monitoring')),
    )

    # Nav2 lifecycle 이 active 된 뒤에 붙인다 (현장 스크립트의 sleep 과 같은 역할).
    # simulation.launch.py 는 t+10s 에 localization, t+16s 에 navigation 을 띄운다.
    # [N12 12-07] SIM_CMD_TIMEOUT 켬: 바퀴로 가던 토픽 (emu 면 cmd_vel_plc, 아니면 cmd_vel) → cmd_watchdog → cmd_vel_wd
    _cto = _cmd_timeout()
    if _cto:
        _plc = os.environ.get('SIM_SAFETY_PLC', 'stub').strip().lower() == 'emu'
        field_nodes.append(Node(package='amr_sim_bridge', executable='cmd_watchdog', name='cmd_watchdog',
                                output='screen', emulate_tty=True,
                                parameters=[{'use_sim_time': use_sim_time, 'input_topic': 'cmd_vel_plc' if _plc else 'cmd_vel',
                                             'output_topic': 'cmd_vel_wd', 'timeout': _cto}]))
    return [TimerAction(period=32.0, actions=field_nodes + [monitoring])]


def generate_launch_description():
    declare_cmds = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('policy', default_value='v1',
                              description='[정책 A/B] v1=현장 amhs(대조군), v2=fleet_policy_v2 실험군'),
        DeclareLaunchArgument('fleet_config', default_value='',
                              description='[정책 A/B] fleet_decision 파라미터 yaml 을 바꿔 끼운다 (비면 패키지 기본)'),
        DeclareLaunchArgument('filter_mask', default_value='',
                              description='[현장 방식] keepout 필터 마스크 yaml (통로 중앙 띠). 비면 필터 서버를 띄우지 않는다'),
        DeclareLaunchArgument('bt_xml', default_value='',
                              description='[정책 A/B] through_poses BT XML 경로 (sim 복제본). 비우면 현장 params 의 값'),
        DeclareLaunchArgument('bt_plugin_libs', default_value='get_yield_goal_action',
                              description='[정책 A/B] bt_xml 과 함께 plugin_lib_names 에 더할 라이브러리 (쉼표 구분)'),
        DeclareLaunchArgument('agent_dilation', default_value='0.05', description='[정책 A/B] v2 agent_layer dilation_m (몸체 paint 여유, m)'),
        DeclareLaunchArgument('mppi_cost_fp', default_value='',
                              description="[09-23] MPPI CostCritic.consider_footprint ('true'/'false', 빈 값이면 현장 값 유지)"),
        DeclareLaunchArgument('mppi_collision_cost', default_value='',
                              description='[09-23] MPPI CostCritic.collision_cost (현장 1000000, 빈 값이면 유지)'),
        DeclareLaunchArgument('mppi_inv_xy', default_value='0.15',
                              description='[09-22] MPPI 경로 반전 위치 허용오차 (현장 0.05 m)'),
        DeclareLaunchArgument('mppi_inv_yaw', default_value='0.2',
                              description='[09-22] MPPI 경로 반전 각도 허용오차 (현장 0.06 rad)'),
        DeclareLaunchArgument('mppi_batch', default_value='800',
                              description='[09-22] MPPI batch_size (현장 2000). 5대 동시 구동에서 제어 주기가 밀린다'),
        DeclareLaunchArgument('mppi_steps', default_value='40',
                              description='[09-22] MPPI time_steps (현장 56 = 2.8 s 예측)'),
        DeclareLaunchArgument('recovery_planner_tolerance', default_value='0.2',
                              description='[09-22] BT recovery 의 A* 폴백(RecoveryGridBased2) tolerance. 현장 값 0.01 은 너무 빡빡해 잼 구간에서 384회 실패했다'),
        DeclareLaunchArgument('agent_layer', default_value='v1',
                              description='[정책 A/B] v1=amhs multi_agent_nav2, v2=multi_agent_nav2_v2 (시간 인지형 튜브)'),
        DeclareLaunchArgument(
            'headless', default_value='False',
            description='gz sim GUI. 센서(gpu_lidar)가 필요하므로 False 로 둘 것 '
                        '- depot.sdf 가 headless 일 때 gz Sensors 시스템을 뺀다.'),
        DeclareLaunchArgument('use_rviz', default_value='False'),
        DeclareLaunchArgument(
            'localization', default_value='cartographer',
            choices=['cartographer', 'amcl'],
            description='현장은 cartographer'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='지도 yaml. 비우면 depot_carto.yaml (두 트랙 공통 — waypoint 좌표계)'),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='Nav2 파라미터. 비워두면 현장 '
                        'amr_bringup/params/nav2_params.yaml + '
                        'localization 트랙에 맞는 오버레이를 쓴다(권장).'),
        DeclareLaunchArgument(
            'with_navigation_manager', default_value='True',
            description='navigation_manager 를 스택에 포함할지. False 로 두면 이 노드만 '
                        '수동으로(예: 변경 전 버전으로) 띄워 A/B 비교를 할 수 있다.'),
        DeclareLaunchArgument(
            'with_winros_bridge', default_value='False',
            description='winros_bridge 를 스택에 포함한다. 현장 진입점(관제 서버 UDP)까지 '
                        '태워서 검증하고 싶을 때 쓴다. scripts/verify/fake_fleet_server.py 를 '
                        'network namespace 에서 함께 띄워야 한다 (README 참고).'),
        DeclareLaunchArgument(
            'with_monitoring', default_value='False',
            description='monitoring 노드도 같이 띄운다. 현장에서는 winros_bridge 로 '
                        '상태를 올리는 용도라 sim 에서는 기본 off.'),
        # ---------- [복수대] 로봇별 인자. 전부 기본값이면 1대 구성과 동일 ----------
        DeclareLaunchArgument(
            'start_gz', default_value='True',
            description='False 면 gz 월드는 gz_world.launch.py 로 이미 떠 있다고 보고 '
                        '스폰 + 스택만 띄운다 (로봇 2대째부터)'),
        DeclareLaunchArgument('robot_name', default_value='mobile_robot',
                              description='gz 모델 이름. 복수대에서는 로봇마다 다르게'),
        DeclareLaunchArgument('gz_prefix', default_value='',
                              description='gz 토픽 접두사 (예: /r1). 복수대에서는 로봇마다 다르게'),
        DeclareLaunchArgument('robot_model', default_value='legacy', choices=['legacy', 'gz', 'simple', 'cad'],
                              description='[S6] legacy (기본, 예전 그대로) | simple (B 로봇, amr_sim_robots) | [S7] cad (A 로봇, gz 용, SIM_CAD_DIR 의 CAD). gz 스폰·Isaac RSP 가 같은 xacro'),
        DeclareLaunchArgument('x_pose', default_value='5.86',
                              description='스폰 x [gz 월드 좌표]. map 좌표 + map_offset_x'),
        DeclareLaunchArgument('y_pose', default_value='0.17',
                              description='스폰 y [gz 월드 좌표]. map 좌표 + map_offset_y'),
        DeclareLaunchArgument('map_offset_x', default_value='5.8628',
                              description='gz 월드 - map 원점 차이 (depot / depot_carto 실측)'),
        DeclareLaunchArgument('map_offset_y', default_value='0.1704'),
        DeclareLaunchArgument('yaw', default_value='0.0',
                              description='스폰 yaw [rad]. amcl 이면 initial_pose 도 이 값'),
        DeclareLaunchArgument(
            'common_ammr_file', default_value='',
            description='로봇별 common_ammr.yaml (my_machine_id 가 다른 사본). '
                        '비어 있으면 ammr_common_config 의 파일'),
        DeclareLaunchArgument(
            'winros_config', default_value='',
            description='로봇별 winros_bridge.yaml (포트가 다른 사본). '
                        '비어 있으면 winros_bridge 패키지의 파일'),
        # ---------- [S5 d1] 시뮬레이터 백엔드 (예전 isaac/harness/launch/isaac_field_stack.launch.py 사본을 흡수) ----------
        DeclareLaunchArgument(
            'carto_p2l', default_value='',
            description='[S9 항목 2] 빈값 (기본, 예전 그대로) | 1 | cm — localization:=cartographer 에서만. '
                        '1 = amhs pointcloud_to_laserscan_scan.launch.py include + 오버레이 scan 뺌 (costmap 장애물 = 현장 /scan_laserscan), '
                        'cm = + 오버레이 cm 뺌 (collision_monitor 소스 = 현장 pointcloud /scan_matched_points2). simulation.launch.py 로 넘긴다'),
        DeclareLaunchArgument(
            'field_include', default_value='',
            description='[S9 항목 3] 빈값 (= launch/field_include.py DEFAULT) | 0 (현장 노드 재선언, S9 전) | ac (속성이 같은 A 여섯 + fleet_decision '
                        '안쪽 launch 를 amhs launch 그대로 include, use_sim_time 만 SetParameter) | 1 (ac + velocity_modifier·winros_bridge, '
                        'emulate_tty 가 현장처럼 없어짐). 시험 env·fleet_config 가 있으면 그 노드만 재선언. simulation.launch.py (merger) 로 넘긴다'),
        DeclareLaunchArgument(
            'nav2_launch', default_value='',
            description='[12-07] amhs 만 (옛 copy 사본은 지움) — '
                        '(amhs amr_bringup/launch/navigation_launch.py 그대로 include, use_composition False, preload 없음). simulation.launch.py 로 넘긴다'),
        DeclareLaunchArgument(
            'rsp', default_value='sim', choices=['sim', 'v5'],
            description='[S8] TF (robot_state_publisher) 기술. sim (기본, 예전 그대로) = 물리 모델과 같은 sim xacro, '
                        'v5 = amhs description.launch.py robot_model:=v5 (물리 모델은 그대로). simulation.launch.py 로 넘긴다'),
        DeclareLaunchArgument(
            'gui', default_value='True',
            description='[S5 d2] False 면 start_gz 단독 실행에서도 gz GUI 를 띄우지 않는다 (기본 True = 예전과 같음)'),
        DeclareLaunchArgument(
            'sim_backend', default_value='gz', choices=['gz', 'isaac'],
            description='gz = gz 월드·스폰 (기본, 예전과 같음). isaac = 월드·센서·구동은 isaac/run_fleet.py, '
                        '여기서는 RSP·스택만 (cartographer 도, winros shim 도)'),
        DeclareLaunchArgument(
            'carto_pbstream', default_value='',
            description='localization:=cartographer 의 pbstream. 비면 ISF_CARTO_PBSTREAM. [isaac] 그것도 없으면 '
                        '<SIM_WS|MY_WS_DIR>/maps/net_grid34_carto.bag.pbstream. [gz, d3] 둘 다 없으면 depot pbstream·init pose 없음 '
                        '(예전과 같음), 있으면 그 pbstream + init pose = 스폰'),
    ]

    return LaunchDescription(declare_cmds + [
        OpaqueFunction(function=_nav2_params),     # sim + localization + Nav2
        OpaqueFunction(function=_field_nodes),     # 현장 노드들 (t+32s)
    ])
