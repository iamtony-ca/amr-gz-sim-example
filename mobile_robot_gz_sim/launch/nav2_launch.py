"""Nav2 launch 고르기 (launch 인자 nav2_launch, 하네스 SIM_NAV2_LAUNCH) — simulation.launch.py·field_stack.launch.py 가
importlib 로 불러 쓴다 (launch 파일 아님. carto_p2l.py 와 같은 꼴).

  nav2_launch:=      (빈값, 기본) = amhs.
  nav2_launch:=amhs  현장 amr_bringup/launch/navigation_launch.py 를 **그대로** include 한다
                     (같은 launch 인자: use_sim_time·params_file·autostart·use_composition False·use_respawn False·namespace ''·log_level info).
[12-07] 예전 copy 모드 (이 패키지 안의 사본 launch) 는 지웠다. 기록 json 의 copy·copy_sha256 ('missing')·copy_only 키는 감사 도구 꼴을 지키려고 남긴다.
preload 를 빼도 되는 전제: libcontroller_server_core.so 가 install/nav2_controller/lib 로 풀린다 (LD_LIBRARY_PATH 에서 nav2_controller 가
amr_controller 보다 앞). launch_multi.sh 가 기동 전에 ldd 로 보고 아니면 멈춘다 (fail-closed). 이 파일은 amhs launch 가 있는지만 본다.
기록: SIM_EFFECTIVE_DIR 가 있으면 <그 폴더>/nav2_launch.json (mode, launch 경로·sha256, preload none, 현장 값 키 0) — audit_effective.py 가 읽는다.
env SIM_NAV2_COMPOSITION=1 (하네스 공통 모드, 기본 끔) 이면 현장처럼 조합: component_container_isolated 'nav2_container'
  (현장 bringup_launch.py 와 같은 이름·실행 파일, parameters = params_file + autostart + use_sim_time) 를 띄우고
  amhs navigation_launch.py 에 use_composition True·container_name nav2_container 를 준다. localization·costmap_filter 는
  sim 에서 따로 뜨는 그대로 (조합은 navigation 노드만). 끔이면 예전과 같다.
"""
import hashlib
import json
import os

COMPOSITION_ENV = 'SIM_NAV2_COMPOSITION'

MODES = ('amhs',)
DEFAULT = 'amhs'   # [12-07 공개 정리] copy (옛 사본 navigation_launch_gz.py) 지움 — 빈값 = amhs
AMHS_PKG = 'amr_bringup'
AMHS_LAUNCH = 'navigation_launch.py'
COPY_LAUNCH = 'navigation_launch_gz.py'
# 사본에만 있는 것 (amhs include 에서 빠지는 것). 노드·params·remap·arguments 는 같다
COPY_ONLY = ['controller_server additional_env LD_PRELOAD=<nav2_controller>/lib/libcontroller_server_core.so:libposition_goal_checker.so']


def norm(value):
    """'' | copy → 'copy', amhs → 'amhs'. 그 밖은 ValueError. ('#' 뒤 설명·공백·대소문자는 하네스 _isf_norm 과 같게 무시)"""
    v = (value or '').split('#', 1)[0].strip().lower()
    if v == '':
        return DEFAULT
    if v not in MODES:
        raise ValueError(f'nav2_launch={value!r} (빈값|{"|".join(MODES)})')
    return v


def composition():
    """[N18] env SIM_NAV2_COMPOSITION: 빈값·0·off → False, 1·on·true → True. 그 밖은 ValueError (하네스 _isf_norm 과 같은 정리)."""
    v = os.environ.get(COMPOSITION_ENV, '').split('#', 1)[0].strip().lower()
    if v in ('', '0', 'off', 'false', 'no'):
        return False
    if v in ('1', 'on', 'true', 'yes'):
        return True
    raise ValueError(f'{COMPOSITION_ENV}={v!r} (빈값|0|1)')


def declare():
    from launch.actions import DeclareLaunchArgument
    return DeclareLaunchArgument(
        'nav2_launch', default_value='',
        description='빈값·amhs (기본) = 현장 amr_bringup/launch/navigation_launch.py 그대로 include (use_composition False, preload 없음)')


def amhs_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory(AMHS_PKG), 'launch', AMHS_LAUNCH)


def copy_path():
    return os.path.join(os.path.dirname(os.path.realpath(__file__)), COPY_LAUNCH)


def _sha(p):
    with open(p, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def _record(mode, path, launch_args, composed=False):
    out = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
    if not out:
        return
    os.makedirs(out, exist_ok=True)
    cp = copy_path()
    rec = {'mode': mode, 'launch': path, 'launch_realpath': os.path.realpath(path), 'launch_sha256': _sha(path),
           'copy': cp, 'copy_sha256': 'missing',   # [12-07] 사본 지움 (키는 감사 도구 꼴 유지)
           'launch_args': launch_args, 'preload': 'none', 'copy_only': COPY_ONLY, 'changed_keys': []}
    if composed:   # [N18] 켰을 때만 키를 더한다 (끔이면 예전 기록과 글자 같음)
        rec['composition'] = {'container': 'nav2_container', 'executable': 'rclcpp_components/component_container_isolated'}
    with open(os.path.join(out, 'nav2_launch.json'), 'w') as f:
        json.dump(rec, f, indent=1, sort_keys=True)
        f.write('\n')


def action(copy_include, launch_args):
    """simulation.launch.py 의 Nav2 TimerAction 안에 넣는 것 하나. copy 면 copy_include (예전 IncludeLaunchDescription 그대로) 를 낸다.
    launch_args = copy_include 에 준 것과 같은 dict (값은 문자열 또는 substitution). launch 는 여기서 부른다 (norm 은 ROS 없이 시험)."""
    from launch.actions import IncludeLaunchDescription, OpaqueFunction
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import LaunchConfiguration

    def _f(context, *args, **kwargs):
        mode = norm(LaunchConfiguration('nav2_launch').perform(context))
        composed = composition()   # [N18]
        if copy_include is not None:   # [12-07] 옛 호출 꼴 보호 (사본 include 를 넘기면 안 된다)
            raise RuntimeError('nav2_launch: 사본 include 는 지웠다 (amhs 만)')
        path = amhs_path()
        if not os.path.isfile(path):
            raise RuntimeError(f'nav2_launch:=amhs: {path} 가 없다 (build_ws.sh --packages-select {AMHS_PKG})')
        from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
        vals = {k: (v if isinstance(v, str) else perform_substitutions(context, normalize_to_list_of_substitutions(v)))
                for k, v in launch_args.items()}
        out = []
        if composed:   # [N18] 현장 bringup_launch.py 의 컨테이너 Node 와 같은 이름·실행 파일
            from launch_ros.actions import Node
            vals = dict(vals, use_composition='True', container_name='nav2_container')
            out.append(Node(name='nav2_container', package='rclcpp_components', executable='component_container_isolated',
                            parameters=[vals['params_file'], {'autostart': vals.get('autostart', 'true') in ('true', 'True', True),
                                                              'use_sim_time': vals.get('use_sim_time', 'true') in ('true', 'True', True)}],
                            arguments=['--ros-args', '--log-level', vals.get('log_level', 'info')], output='screen'))
        _record(mode, path, vals, composed)
        print(f'[nav2_launch] amhs: {AMHS_PKG}/launch/{AMHS_LAUNCH} include (sha {_sha(path)[:12]}, use_composition {vals.get("use_composition")}), '
              f'controller_server LD_PRELOAD 없음 (사본 {COPY_LAUNCH} 대신)' + (' [N18] 조합: nav2_container' if composed else ''), flush=True)
        return out + [IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=vals.items())]
    return OpaqueFunction(function=_f)
