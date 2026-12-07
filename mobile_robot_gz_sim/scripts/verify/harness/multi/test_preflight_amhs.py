"""[11-03] preflight_amhs 단위 시험 — 현장 지도 해상도 (0.05) 와 다른 지도·빈 mask·옛 fleet 전체 사본·해상도 overlay 는 막는다."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import preflight_amhs as P  # noqa: E402

_d = os.path.dirname(os.path.abspath(__file__))   # [11-05 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 기본값)
while not os.path.isfile(os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = os.path.dirname(_d)
sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
AMHS = _SP.AMHS   # $AMHS_DIR 또는 <WS>/src/amhs
PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
M03 = os.path.join(PKG, 'scripts/verify/smac_near_goal_1011/maps')
OK = {'MAP': f'{PKG}/maps/net_grid34.yaml', 'MASK': f'{PKG}/maps/net_grid34_keepout.yaml'}
R003 = {'MAP': f'{M03}/net_grid34_r003.yaml', 'MASK': f'{M03}/net_grid34_r003_keepout.yaml'}
T = os.path.join(PKG, 'scripts/verify/amhs_tests')


def run(env):
    f, w, i = P.check(env, AMHS)
    return f, w


def test_field_res_005_passes():
    assert run(dict(OK))[0] == []


def test_map_003_fails():
    f, _ = run(dict(R003))
    assert any('해상도' in x for x in f)


def test_map_003_allowed_only_explicitly():
    f, w = run({**R003, 'SIM_ALLOW_RES_MISMATCH': '1'})
    assert f == [] and any('허용' in x for x in w)


def test_field_map_res_override():
    assert run({**R003, 'FIELD_MAP_RES': '0.03'})[0] == []


def test_empty_mask_fails():
    f, _ = run({'MAP': OK['MAP']})
    assert any('MASK' in x for x in f)


def test_full_fleet_copy_fails_delta_passes():
    f, _ = run({**OK, 'FLEET_CFG': f'{T}/fleet_decision_v2off_bk261103.yaml'})
    assert any('FLEET_CFG' in x for x in f)
    assert run({**OK, 'FLEET_CFG': f'{T}/fleet_decision_v2off.yaml'})[0] == []


def test_overlay_resolution_needs_declaration(tmp_path):
    ov = tmp_path / 'ov.yaml'
    ov.write_text('local_costmap:\n  local_costmap:\n    ros__parameters:\n      resolution: 0.01\n')
    f, _ = run({**OK, 'SIM_NAV2_OVERLAY': str(ov)})
    assert any('resolution' in x for x in f)
    f, _ = run({**OK, 'SIM_NAV2_OVERLAY': str(ov), 'SIM_DECLARED_KEYS': 'local_costmap.local_costmap.ros__parameters.resolution'})
    assert f == []


def test_bt_xml_needs_declaration():
    assert any('BT_XML' in x for x in run({**OK, 'BT_XML': '/x.xml'})[0])
