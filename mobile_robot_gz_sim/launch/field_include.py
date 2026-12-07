"""[S9 항목 3] 현장 launch include (launch 인자 field_include, 하네스 SIM_FIELD_INCLUDE) — field_stack.launch.py·simulation.launch.py 가
importlib 로 불러 쓴다 (launch 파일 아님. carto_p2l.py·rsp_mode.py 와 같은 꼴). launch_multi.sh 는 --runinfo 로 RUN_INFO 한 줄을 얻는다.

  field_include:=0   현장 노드를 sim launch 에서 다시 선언한다 (S9 전 그대로).
  field_include:=ac  묶음 A (노드 속성이 현장 launch 와 같은 여섯) + C (fleet_decision, 래퍼 대신 안쪽 launch) 를 amhs launch 그대로 include.
  field_include:=1   ac + 묶음 B (velocity_modifier, winros_bridge — sim 재선언은 emulate_tty=True, 현장 launch 는 없음 → 로그 줄 모양이 바뀐다).
  빈값               DEFAULT (아래 상수 하나).

include 는 노드마다 GroupAction(scoped=True, forwarding=True)[SetParameter use_sim_time, (B winros 는 shim env), IncludeLaunchDescription] 이다.
  - scoped: SetParameter·환경변수가 그 그룹 밖 (sim 전용 노드) 으로 새지 않는다 (launch group_action.py — 설정·환경 push/pop).
  - forwarding=True: 그룹 안 노드가 재선언 노드와 같은 환경 (simulation.launch.py 의 AppendEnvironmentVariable 등) 을 받는다.
    현장 launch 가 읽는 launch 설정 (scan_merger_param_dir·config·my_id) 은 바깥에 없다 (field_stack·simulation 이 선언하지 않음).
  - SetParameter 는 노드 자기 params 보다 앞 (-p) 에 붙는다 (launch_ros node.py). 그래서 노드 yaml 에 use_sim_time 이 있으면 yaml 이 이긴다.
    지금 여덟 yaml 에는 없다 (merger yaml 의 use_sim_time: False 는 최상위 키가 노드 이름과 달라 안 먹는다 — F35). S9_DESIGN.md 3.3절.
재선언이 남는 경우 (노드마다, 기록에 이유): 시험 env (SIM_CMD_SERVICES, SIM_NAV2_OVERLAY 의 navigation_manager_node 키, SIM_NAV_STUCK_TIMEOUT),
  ([sw68 field 12-01 정리] 옛 SIM_FOOTPRINT 켬 (roi_range_manager) 이유는 지움 — 모드가 없다),
  fleet_config (FLEET_CFG delta — 현장 안쪽 launch 는 share yaml 고정), 모드 밖 묶음. SIM_LONGRUN_QUIET=1 + field_include:=1 은 기동 전 실패
  (winros_bridge 로그 수준 인자를 include 로 줄 수 없다).
현장 sh 가 부르는 래퍼 둘 (run_fleet_decision·run_path_validator) 은 share common_ammr.yaml 을 직접 읽어 로봇별 신원을 못 준다 → 안쪽 launch 만
  (path_validator 는 S9 전부터 안쪽 include). 현장 값으로 바뀌는 파라미터 키는 없다 (changed_keys=0).
기록: SIM_EFFECTIVE_DIR 가 있으면 <그 폴더>/field_include.json (field_stack 이 씀) — audit_effective.py audit_field_include 가 DECL 줄로 읽는다.
설계 docs/history/exec_s9/S9_DESIGN.md 3장, 보고 docs/history/exec_s9/ITEM3.md.
"""
import hashlib
import json
import os
import sys

MODES = ('0', 'ac', '1')
DEFAULT = '0'   # 빈값의 뜻. [S9 c3-2] 0 → ac 로 바꿨다가 [dflt2 11-20, 사용자 결정 U-S9-1] 0 으로 되돌림: ac 에서는 use_sim_time 이 전역 -p 라
#   현장 yaml 에 같은 키가 생기면 yaml 이 이긴다. ac·1 은 켜서 쓰는 모드 (SIM_FIELD_INCLUDE=ac). 7f16537 뒤 판 (s9i3d·s9base·s9nav) 재현 = SIM_FIELD_INCLUDE=ac
GROUPS = {'0': (), 'ac': ('A', 'C'), '1': ('A', 'B', 'C')}
# (노드 키, 묶음, 패키지, share 안 launch 후보 (앞부터), 현장 mobile_robot_localization.sh 줄) — 순서 = sim 기동 순서
NODES = (
    ('scan_merger', 'A', 'three_scan_merger_ros2', ('launch/scan_merger.launch.py',), ':38'),
    ('velocity_modifier', 'B', 'velocity_modifier', ('launch/velocity_modifier.launch.py',), ':53'),
    ('navigation_manager', 'A', 'navigation_manager', ('launch/navigation_manager.launch.py',), ':71'),
    ('nav_safety_manager', 'A', 'nav_safety_manager', ('launch/nav_safety_manager.launch.py',), ':80'),
    ('robot_status_manager', 'A', 'robot_status_manager', ('launch/robot_status_manager.launch.py',), ':83'),
    ('roi_range_manager', 'A', 'navigation_manager', ('launch/roi_range_manager.launch.py',), ':92'),
    # 현장 run_fleet_decision.launch.py:21-24 와 같은 찾기 (launch/ 없으면 share 뿌리) — 이 패키지는 share 뿌리에 설치된다
    ('fleet_decision', 'C', 'multi_agent_behavior', ('launch/fleet_decision.launch.py', 'fleet_decision.launch.py'), ':89'),
    ('winros_bridge', 'B', 'winros_bridge', ('launch/winros_bridge_launch.py',), ':56'),
    ('nav_stuck_manager', 'A', 'navigation_manager', ('launch/nav_stuck_manager.launch.py',), ':95'),
)
NODE_INFO = {n[0]: n for n in NODES}


def norm(value):
    """'0' | 'ac' | '1'. 빈값은 DEFAULT. ('#' 뒤 설명·공백·대소문자는 하네스 _isf_norm 과 같게 무시). 그 밖은 ValueError."""
    v = (value or '').split('#', 1)[0].strip().lower()
    if v == '':
        return DEFAULT
    if v in ('0', 'off', 'false', 'no'):
        return '0'
    if v in ('1', 'on', 'true', 'yes'):
        return '1'
    if v == 'ac':
        return 'ac'
    raise ValueError(f'field_include={value!r} (빈값|0|ac|1)')


def _env(env, k):
    return (env.get(k) or '').split('#', 1)[0].strip()


def navmgr_overlay(env=None):
    """[10-10 W1-5] SIM_NAV2_OVERLAY 파일들 안의 navigation_manager_node.ros__parameters (field_stack 이 navigation_manager 에 넘기는 것)."""
    import yaml
    env = os.environ if env is None else env
    out = {}
    for p in [x.strip() for x in (env.get('SIM_NAV2_OVERLAY') or '').split(',') if x.strip()]:
        with open(p) as f:
            d = yaml.safe_load(f) or {}
        out.update(((d.get('navigation_manager_node') or {}).get('ros__parameters') or {}))
    return out


def check(mode, env=None):
    """기동 전 실패 조합. 맞으면 mode 를 돌려준다."""
    env = os.environ if env is None else env
    if mode == '1' and _env(env, 'SIM_LONGRUN_QUIET') == '1':
        raise RuntimeError('field_include:=1 (SIM_FIELD_INCLUDE=1) 과 SIM_LONGRUN_QUIET=1 은 같이 못 쓴다 — '
                           'amhs winros_bridge_launch.py 는 로그 수준 인자를 받지 않는다 (include 로 --log-level 을 줄 수 없음)')
    return mode


def plan(mode, env=None, fleet_config='', navmgr_ov=None, absent=()):
    """→ (include 할 노드 키 목록, {재선언 노드 키: 이유}). absent = 이 판에 아예 안 뜨는 노드 (조건 끔)."""
    env = os.environ if env is None else env
    if navmgr_ov is None:
        navmgr_ov = navmgr_overlay(env)
    groups = GROUPS[mode]
    inc, red = [], {}
    for key, grp, _pkg, _cands, _sh in NODES:
        if key in absent:
            continue
        why = ''
        if mode == '0':
            why = 'mode0'
        elif grp not in groups:
            why = f'group{grp}'
        elif key == 'navigation_manager' and _env(env, 'SIM_CMD_SERVICES'):
            why = 'SIM_CMD_SERVICES'
        elif key == 'navigation_manager' and navmgr_ov:
            why = 'SIM_NAV2_OVERLAY'
        elif key == 'nav_stuck_manager' and _env(env, 'SIM_NAV_STUCK_TIMEOUT'):
            why = 'SIM_NAV_STUCK_TIMEOUT'
        elif key == 'fleet_decision' and (fleet_config or '').strip():
            why = 'fleet_config'
        if why:
            red[key] = why
        else:
            inc.append(key)
    return inc, red


def absent_nodes(env=None):
    """하네스 판에서 늘 안 뜨는 노드 (field_stack 조건과 같음). with_navigation_manager 는 하네스가 바꾸지 않는다."""
    env = os.environ if env is None else env
    return ('nav_stuck_manager',) if (env.get('SIM_NAV_STUCK', '1') or '1').strip() == '0' else ()


def launch_path(key):
    from ament_index_python.packages import get_package_share_directory
    _k, _g, pkg, cands, _sh = NODE_INFO[key]
    share = get_package_share_directory(pkg)
    for c in cands:
        p = os.path.join(share, c)
        if os.path.isfile(p):
            return p
    raise RuntimeError(f'field_include: {key} 의 amhs launch 가 없다 ({pkg} share 의 {" | ".join(cands)})')


def _sha(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def include_action(key, use_sim_time, launch_arguments=None, env=None, condition=None):
    """노드 하나 = GroupAction(scoped, forwarding)[SetEnvironmentVariable…, SetParameter use_sim_time, amhs launch include]."""
    from launch.actions import GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import SetParameter
    acts = [SetEnvironmentVariable(k, v) for k, v in (env or {}).items()]
    acts.append(SetParameter(name='use_sim_time', value=bool(use_sim_time)))
    acts.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_path(key)),
                                         launch_arguments=list((launch_arguments or {}).items())))
    kw = {'condition': condition} if condition is not None else {}
    return GroupAction(actions=acts, scoped=True, forwarding=True, **kw)


def describe(mode, inc, red):
    rec = {'mode': mode, 'default': DEFAULT, 'set_parameter': ['use_sim_time'], 'changed_keys': [],
           'included': {}, 'redeclared': dict(red)}
    for k in inc:
        p = launch_path(k)
        rec['included'][k] = {'group': NODE_INFO[k][1], 'field_sh': 'mobile_robot_localization.sh' + NODE_INFO[k][4],
                              'launch': p, 'launch_realpath': os.path.realpath(p), 'launch_sha256': _sha(p)}
    return rec


def record(mode, inc, red, use_sim_time, args=None):
    """SIM_EFFECTIVE_DIR/field_include.json (field_stack 이 로봇마다 한 번). mode 0 (재선언만) 이면 쓰지 않는다 — S9 전 판과 파일 목록이 같게."""
    out = os.environ.get('SIM_EFFECTIVE_DIR', '').strip()
    if not out or mode == '0':
        return None
    rec = describe(mode, inc, red)
    rec['use_sim_time'] = bool(use_sim_time)
    rec['launch_arguments'] = args or {}
    os.makedirs(out, exist_ok=True)
    p = os.path.join(out, 'field_include.json')
    with open(p, 'w') as f:
        json.dump(rec, f, indent=1, sort_keys=True)
        f.write('\n')
    return p


def runinfo(mode, inc, red):
    """RUN_INFO 한 줄 (compare_runs 가 key=value 토큰으로 쪼갠다 — 값에 공백 없음)."""
    shas = ','.join(f'{k}:{_sha(launch_path(k))[:12]}' for k in inc) or 'none'
    return (f"field_include={mode} include={','.join(inc) or 'none'} "
            f"redeclare={','.join(f'{k}:{v}' for k, v in red.items()) or 'none'} shas={shas} "
            f"set_parameter=use_sim_time changed_keys=0")


def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description='[S9 항목 3] field_include 값 정규화·RUN_INFO 줄 (하네스용)')
    ap.add_argument('--mode', default=None, help='없으면 $SIM_FIELD_INCLUDE')
    ap.add_argument('--fleet-config', default='')
    ap.add_argument('--runinfo', action='store_true', help='RUN_INFO 한 줄 (ROS env 필요 — launch sha)')
    a = ap.parse_args(argv)
    try:
        mode = check(norm(a.mode if a.mode is not None else os.environ.get('SIM_FIELD_INCLUDE', '')))
        if not a.runinfo:
            print(mode)
            return 0
        inc, red = plan(mode, fleet_config=a.fleet_config, absent=absent_nodes())
        print(runinfo(mode, inc, red))
    except (ValueError, RuntimeError, OSError) as e:
        print(f'{e.__class__.__name__}: {e}')
        return 2
    return 0


if __name__ == '__main__':
    sys.dont_write_bytecode = True
    sys.exit(main(sys.argv[1:]))
