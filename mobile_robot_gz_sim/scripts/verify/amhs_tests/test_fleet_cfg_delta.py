"""[11-03 감사 B3] fleet_cfg_delta: delta 규칙과 변환된 시험 파일 확인."""
import glob
import importlib.util
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('fcd', os.path.join(HERE, '..', '..', 'fleet_cfg_delta.py'))
fcd = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fcd)
_d = os.path.dirname(os.path.abspath(__file__))   # [11-05 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 기본값)
while not os.path.isfile(os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = os.path.dirname(_d)
sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
AMHS = os.path.join(_SP.AMHS,   # $AMHS_DIR 또는 <WS>/src/amhs
                    'software/multi_agent_behavior/config/fleet_decision.yaml')
BASE = yaml.safe_load(open(AMHS))


def test_full_copy_rejected():
    with pytest.raises(ValueError):
        fcd.merge(BASE, dict(BASE))   # [12-07] 전체 사본 (__delta__ 없음). 예전 bk 파일은 비공개로 옮김


def test_unknown_key_rejected():
    with pytest.raises(ValueError):
        fcd.merge(BASE, {'__delta__': True, 'fleet_decision_node': {'ros__parameters': {'retreat_max_mm': 1.0}}})


def test_v2off_equals_amhs():
    m, ch = fcd.merge(BASE, yaml.safe_load(open(os.path.join(HERE, 'fleet_decision_v2off.yaml'))))
    assert m == BASE and ch == []


@pytest.mark.parametrize('f', sorted(glob.glob(os.path.join(HERE, 'fleet_decision_*.yaml'))))
def test_every_test_file_is_valid_delta(f):
    if '_bk' in os.path.basename(f):
        pytest.skip('backup')
    d = yaml.safe_load(open(f))
    m, ch = fcd.merge(BASE, d)
    dp = d['fleet_decision_node']['ros__parameters']
    for k in BASE['fleet_decision_node']['ros__parameters']:
        if k not in dp:
            assert m['fleet_decision_node']['ros__parameters'][k] == BASE['fleet_decision_node']['ros__parameters'][k]


def test_ab7_keeps_agent_path_ended():
    m, _ = fcd.merge(BASE, yaml.safe_load(open(os.path.join(HERE, 'fleet_decision_ab7_on.yaml'))))
    assert m['fleet_decision_node']['ros__parameters']['agent_path_ended_m'] == \
        BASE['fleet_decision_node']['ros__parameters']['agent_path_ended_m']
