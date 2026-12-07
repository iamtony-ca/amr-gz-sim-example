"""[S8] RSP 모드 (launch 인자 rsp) — spawn_robot.launch.py·simulation.launch.py 가 importlib 로 불러 쓴다 (launch 파일 아님).

  rsp:=sim (기본) 지금 그대로. RSP 는 부른 쪽 Node (물리 모델과 같은 sim xacro: legacy | simple). 이 모듈은 아무것도 더하지 않는다.
  rsp:=v5         RSP 만 amhs mobile_robot_description/launch/description.launch.py 를 그대로 include 한다 (복사 0, override 0).
                  인자는 현장 mobile_robot_bringup.launch.py:100-103 과 같은 둘 (robot_model:=v5, use_sim_time) — sim 은 use_sim_time True.
                  물리 모델은 바꾸지 않는다: gz 스폰은 부른 쪽 sim xacro 를 -string 으로 (토픽 /robot_description 은 이제 v5 라서),
                  Isaac 은 run_fleet.py 의 USD 그대로.
include 는 GroupAction(scoped, forwarding=False) 안에 둔다: description.launch.py 가 선언·설정하는 launch 설정
(robot_model=v5, robot_description, namespace, prefix, use_sim_time) 이 sim launch 의 같은 이름 설정 (robot_model=legacy|simple 등) 과
섞이지 않게, 그리고 sim 쪽 설정이 현장 launch 에 새어 들어가지 않게 (현장처럼 두 인자만 보인다). 설계 docs/history/exec_s7_s8/S8_DESIGN.md.
[dflt2 11-20, 사용자 결정 2] 하네스 (launch_multi.sh) 빈값은 v5 이다 — 하네스가 rsp:=v5 을 붙인다. 이 launch 인자의 기본 (인자 없음) 은 sim 그대로 둔다:
  하네스의 옛 판 재현 (SIM_RSP=sim) 은 '인자 없음 = 옛 동작' 에 기대어 옛 판과 명령 줄이 글자 그대로 같다. 기본을 바꾸면 그 길이 깨진다
  (docs/history/exec_dflt2/DEFAULTS.md 3장). 센서 자세 대조 (rsp_tf_check.py) 도 하네스에만 있다.
"""
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare

RSP_CHOICES = ['sim', 'v5']
V5_ARGS = {'robot_model': 'v5', 'use_sim_time': 'True'}


def declare():
    return DeclareLaunchArgument(
        'rsp', default_value='sim', choices=RSP_CHOICES,
        description='[S8] sim (기본, 예전 그대로: RSP = 물리 모델 sim xacro) | v5 (RSP 만 amhs description.launch.py robot_model:=v5)')


def when(value, extra=None):
    """IfCondition: rsp == value [and (extra)]. extra = PythonExpression 조각 리스트 (예: ['"', sim_backend, '" == "isaac"'])."""
    expr = ['"', LaunchConfiguration('rsp'), f'" == "{value}"']
    if extra:
        expr += [' and ('] + list(extra) + [')']
    return IfCondition(PythonExpression(expr))


def v5_rsp(condition):
    """amhs description.launch.py (robot_model:=v5) 를 그대로 include. 패키지 경로는 실행 때 찾는다 (기본 모드에서는 찾지 않는다)."""
    return GroupAction(
        scoped=True, forwarding=False, condition=condition,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('mobile_robot_description'), 'launch', 'description.launch.py'])),
            launch_arguments=V5_ARGS.items())])
