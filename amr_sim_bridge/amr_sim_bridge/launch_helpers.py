"""[isaac_fleet_ws] 하네스 launch 에서 쓰는 도우미 (launch·rclpy import 없음 → pytest 로 시험).

winros_shim_env(): winros_bridge 노드 **하나에만** 줄 환경.
  PATH         = <share>/sim_bin:$PATH   → gnome-terminal / sudo shim (8002 재기동 해석, 8282 reboot 차단)
  MY_AMR_BATCH = <share>/amr_batch       → 이 판·이 도메인의 cartographer_node 만 죽이는 kill_cartographer.sh
  (SIM_LOCALIZATION, ISF_RUN, ROS_DOMAIN_ID 는 launch_multi.sh 가 이미 export 한 값을 그대로 물려받는다.)
  cartographer 모드면 ISF_CARTO_RELOC_LAUNCH(재기동할 우리 localization launch 경로)와 선택 ISF_CARTO_RELOC_ARGS 도.

isaac_field_stack.launch.py 에서 (integ 담당):
    from amr_sim_bridge.launch_helpers import winros_shim_env, shim_enabled
    Node(package='winros_bridge', executable='winros_bridge_node', ...,
         additional_env=winros_shim_env() if shim_enabled() else {})
"""
import os

TRUE = ('1', 'true', 'yes', 'on')


def _mode(env):
    return env.get('SIM_LOCALIZATION', '').split('#', 1)[0].strip().lower() or 'amcl'


def shim_enabled(env=None):
    """ISF_WINROS_SHIM: 명시값 우선. 없으면 CAD_PLAN 2장 기본 = cartographer 모드에서만 1.
    (8282 reboot 차단은 모든 모드에서 의미가 있으므로 integ 가 기본 1 을 검토 — 이전 sim 메모 (비공개).md 참고)"""
    env = os.environ if env is None else env
    v = env.get('ISF_WINROS_SHIM', '').strip().lower()
    if v:
        return v in TRUE
    return _mode(env) == 'cartographer'


def share_dir():
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory('amr_sim_bridge')


def winros_shim_env(share=None, env=None, carto_reloc_launch=None, carto_reloc_args=None):
    env = os.environ if env is None else env
    share = share or share_dir()
    out = {'PATH': os.path.join(share, 'sim_bin') + os.pathsep + env.get('PATH', '/usr/bin:/bin'),
           'MY_AMR_BATCH': os.path.join(share, 'amr_batch')}
    reloc = carto_reloc_launch if carto_reloc_launch is not None else env.get('ISF_CARTO_RELOC_LAUNCH', '')
    if reloc:
        out['ISF_CARTO_RELOC_LAUNCH'] = reloc
    args = carto_reloc_args if carto_reloc_args is not None else env.get('ISF_CARTO_RELOC_ARGS', '')
    if args:
        out['ISF_CARTO_RELOC_ARGS'] = args
    return out
