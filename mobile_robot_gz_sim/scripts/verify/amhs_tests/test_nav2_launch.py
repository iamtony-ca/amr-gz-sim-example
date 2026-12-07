"""[S9 항목 4, 11-20] launch/nav2_launch.py: 값 정규화·기록 꼴 (ROS 없이 도는 부분만).

    python3 -B -m pytest -p no:cacheprovider -q mobile_robot_gz_sim/scripts/verify/amhs_tests/test_nav2_launch.py
launch 걸음 (노드 속성 대조) 은 isaac/measure/static/launch_inventory.py (컨테이너) 로 한다.
"""
import importlib.util
import json
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
_p = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'launch', 'nav2_launch.py'))
_s = importlib.util.spec_from_file_location('nav2_launch', _p)
N2 = importlib.util.module_from_spec(_s)
_s.loader.exec_module(N2)


def test_norm():
    assert N2.DEFAULT == 'amhs'
    for v in ('', None, 'amhs', 'AMHS', ' amhs  # 현장 launch'):
        assert N2.norm(v) == 'amhs'
    for v in ('copy', '0', '1', 'on', 'field', 'x'):   # [12-07] copy 사본 지움 → 거부
        with pytest.raises(ValueError):
            N2.norm(v)


def test_record(tmp_path, monkeypatch):
    fake = tmp_path / 'navigation_launch.py'
    fake.write_text('# amhs\n')
    monkeypatch.setenv('SIM_EFFECTIVE_DIR', str(tmp_path / 'eff'))
    N2._record('amhs', str(fake), {'use_composition': 'False'})
    rec = json.load(open(tmp_path / 'eff' / 'nav2_launch.json'))
    assert rec['mode'] == 'amhs' and rec['preload'] == 'none' and rec['changed_keys'] == []
    assert len(rec['launch_sha256']) == 64 and rec['copy_sha256'] == 'missing'
    monkeypatch.setenv('SIM_EFFECTIVE_DIR', '')
    N2._record('amhs', str(fake), {})     # 비면 쓰지 않는다 (예외 없음)
