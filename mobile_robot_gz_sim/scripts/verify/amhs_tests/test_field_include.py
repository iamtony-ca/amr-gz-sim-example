"""[S9 항목 3, 11-20] launch/field_include.py: 값 정규화·실패 조합·노드별 include/재선언 계획 (ROS 없이 도는 부분만).

    python3 -B -m pytest -p no:cacheprovider -q mobile_robot_gz_sim/scripts/verify/amhs_tests/test_field_include.py
launch 걸음 (노드 속성·effective params 대조) 은 SR isaac/measure/static/launch_inventory.py (컨테이너, ROS env) 로 한다.
"""
import importlib.util
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
_p = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'launch', 'field_include.py'))
_s = importlib.util.spec_from_file_location('field_include', _p)
FI = importlib.util.module_from_spec(_s)
_s.loader.exec_module(FI)
ALL = [n[0] for n in FI.NODES]


def test_norm():
    assert FI.norm('') == FI.DEFAULT and FI.norm(None) == FI.DEFAULT
    for v in ('0', 'off', 'False', ' no '):
        assert FI.norm(v) == '0'
    for v in ('1', 'on', 'TRUE', 'yes', '1  # 설명'):
        assert FI.norm(v) == '1'
    assert FI.norm('AC') == 'ac'
    for v in ('2', 'a', 'cm', 'b'):
        with pytest.raises(ValueError):
            FI.norm(v)


def test_check_quiet():
    assert FI.check('ac', {'SIM_LONGRUN_QUIET': '1'}) == 'ac'
    assert FI.check('1', {'SIM_LONGRUN_QUIET': '0'}) == '1'
    with pytest.raises(RuntimeError):
        FI.check('1', {'SIM_LONGRUN_QUIET': '1 # 롱런'})


def test_plan_modes():
    inc, red = FI.plan('0', {}, navmgr_ov={})
    assert inc == [] and list(red) == ALL and set(red.values()) == {'mode0'}
    inc, red = FI.plan('ac', {}, navmgr_ov={})
    assert red == {'velocity_modifier': 'groupB', 'winros_bridge': 'groupB'}
    assert inc == [k for k in ALL if k not in red]          # 순서 = 기동 순서
    inc, red = FI.plan('1', {}, navmgr_ov={})
    assert inc == ALL and red == {}


def test_plan_test_envs():
    env = {'SIM_CMD_SERVICES': 'true', 'SIM_NAV_STUCK_TIMEOUT': '30'}
    inc, red = FI.plan('1', env, fleet_config='/x/delta.yaml', navmgr_ov={})
    assert red == {'navigation_manager': 'SIM_CMD_SERVICES', 'fleet_decision': 'fleet_config', 'nav_stuck_manager': 'SIM_NAV_STUCK_TIMEOUT'}
    inc, red = FI.plan('ac', {}, navmgr_ov={'global_costmap_clear_service': 'x'})
    assert red['navigation_manager'] == 'SIM_NAV2_OVERLAY'
    inc, red = FI.plan('1', {}, navmgr_ov={}, absent=('nav_stuck_manager',))
    assert 'nav_stuck_manager' not in inc and 'nav_stuck_manager' not in red
    assert FI.absent_nodes({'SIM_NAV_STUCK': '0'}) == ('nav_stuck_manager',) and FI.absent_nodes({}) == ()


def test_groups_cover_design():
    """설계 S9_DESIGN.md 3.1절: A 여섯·B 둘·C 하나, 현장 sh 줄이 있다."""
    g = {}
    for k, grp, pkg, cands, sh in FI.NODES:
        g.setdefault(grp, []).append(k)
        assert sh.startswith(':') and cands
    assert sorted(g['A']) == sorted(['scan_merger', 'navigation_manager', 'nav_safety_manager', 'robot_status_manager',
                                     'roi_range_manager', 'nav_stuck_manager'])
    assert sorted(g['B']) == ['velocity_modifier', 'winros_bridge'] and g['C'] == ['fleet_decision']
