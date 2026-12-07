"""[S9 항목 1, 11-20] common_ammr_sim: 현장 default + robots delta 합치기·검사·resolve 순서.

    python3 -B -m pytest -p no:cacheprovider -q mobile_robot_gz_sim/scripts/verify/amhs_tests/test_common_ammr_sim.py
"""
import os
import subprocess
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.normpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, SCRIPTS)
import common_ammr_sim as C  # noqa: E402
_d = HERE   # 경로는 verify/simpaths.py (test_fleet_cfg_delta.py 와 같게)
while not os.path.isfile(os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = os.path.dirname(_d)
sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
CFG = os.path.join(_SP.AMHS, 'software/ammr_common_config/config')
OLD_COPY = 'mobile_robot_gz_sim/config/common_ammr_sim.yaml'   # S9 전 사본 (520e848 에 있음)
REPO = os.path.normpath(os.path.join(SCRIPTS, '..', '..'))
SW68_FP = '[[0.34, 0.335], [0.34, -0.335], [-0.34, -0.335], [-0.34, 0.335]]'   # [sw68 field 12-01] 현장 common_ammr.yaml 22 대 footprint (robots_sim template)


def _old_copy():
    env = dict(os.environ, GIT_OPTIONAL_LOCKS='0')
    r = subprocess.run(['git', '-C', REPO, '--no-optional-locks', 'show', f'520e848:{OLD_COPY}'],
                       capture_output=True, env=env)
    if r.returncode:
        pytest.skip('git 사본 없음 (SW 스냅샷은 git 이 아니다)')
    return yaml.safe_load(r.stdout)


def _sw68_copy():
    """[sw68 field 12-01] S9 전 사본 + 22 대 footprint 만 현장 sw68 값 (현장이 gitignore common_ammr.yaml 을 손으로 고친 것과 같다)."""
    d = _old_copy()
    cs = d['common_settings']
    for k in cs['robot_ids']:   # [sw68 field 12-01]
        cs[k]['footprint'] = SW68_FP
    return d


def _delta(tmp_path, **over):
    d = yaml.safe_load(open(C.DEFAULT_DELTA))
    d.update(over)
    p = tmp_path / 'delta.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return str(p)


def test_compose_equals_old_copy_data():
    data, info = C.compose(CFG)
    assert data == _sw68_copy()   # [sw68 field 12-01] 옛: data == _old_copy()
    assert info['keys'] == 18     # [sw68 field 12-01 p03] base 도 sw68 (patch 03) → base 블록 ~ 없음 (a109261~0ec2905 동안 26)
    assert info['summary'] == 'robot_ids 11→22, +AMMR_2P_TRAY7..20, -robot_001,robot_002,warehouse_bot_A'   # [sw68 field 12-01 p03]
    assert list(data['common_settings'])[:3] == ['my_machine_id', 'my_type_id', 'robot_ids']


def test_compose_sha_matches_prototype():
    # [sw68 field 12-01] template = 현장 sw68 footprint → cfaefec4… (= 옛 SIM_FOOTPRINT=sw68 fp_out_sha, 옛 allow 파일 5 행 — [sw68 field 12-01 정리] 지움, git a109261).
    #   옛 값: PRIV/history/measure_layout/s9/design/compose_proto.out 'compose sha256 43ce4e59…' (template 0.315)
    _data, info = C.compose(CFG)
    if info['base_changed']:
        pytest.skip('현장 default 가 바뀌었다 (시제품 sha 는 그때 값)')
    assert info['out_sha'].startswith('cfaefec4b6ec5e4a')   # [sw68 field 12-01] 옛 43ce4e591688269d


def test_site_check():
    data, _ = C.compose(CFG)
    s = C.site_check(data, CFG)
    assert s == 'absent' or s == 'same' or s.startswith('diff:')
    assert C.site_check(data, '/nonexistent') == 'absent'


def test_duplicate_machine_id_fails():
    cs = {'my_machine_id': 1, 'my_type_id': 't', 'robot_ids': ['a', 'b'],
          'a': {'machine_id': 1}, 'b': {'machine_id': 1}}
    with pytest.raises(C.ComposeError, match='중복'):
        C.check(cs)


def test_my_machine_id_outside_list_fails():
    cs = {'my_machine_id': 9, 'my_type_id': 't', 'robot_ids': ['a'], 'a': {'machine_id': 1}}
    with pytest.raises(C.ComposeError, match='my_machine_id'):
        C.check(cs)


def test_leftover_keys_fail(tmp_path):
    with pytest.raises(C.ComposeError, match='남는 키'):
        C.compose(CFG, _delta(tmp_path, remove=[]))


def test_missing_remove_target_warns(tmp_path, capsys):
    data, _ = C.compose(CFG, _delta(tmp_path, remove=['robot_001', 'robot_002', 'warehouse_bot_A', 'no_such_bot']))
    assert 'WARN remove 대상이 base 에 없다: no_such_bot' in capsys.readouterr().err
    assert data == C.compose(CFG)[0]


def test_template_overlap_with_range_shrink_keeps_base_blocks_out(tmp_path):
    # 1..6 만 만들면 base 의 TRAY21·22 가 robot_ids 밖에 남는다 → 남는 키 FAIL (fail-closed)
    d = yaml.safe_load(open(C.DEFAULT_DELTA))
    d['robots']['machine_ids'] = [1, 6]
    p = tmp_path / 'd.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    with pytest.raises(C.ComposeError, match='남는 키'):
        C.compose(CFG, str(p))


def test_resolve_order(tmp_path, monkeypatch):
    f = tmp_path / 'c.yaml'
    f.write_text(yaml.safe_dump({'common_settings': {'my_machine_id': 1}}))
    g = tmp_path / 'g.yaml'
    g.write_text(yaml.safe_dump({'common_settings': {'my_machine_id': 7}}))
    monkeypatch.setenv('SIM_COMMON_AMMR', str(g))
    assert C.resolve(str(f), CFG)[1]['src'] == 'file'
    data, info = C.resolve(None, CFG)
    assert info['src'] == 'env' and data['common_settings']['my_machine_id'] == 7
    monkeypatch.setenv('SIM_COMMON_AMMR', '')
    assert C.resolve(None, CFG)[1]['src'] == 'compose'


def test_resolve_missing_file_fails(monkeypatch):
    monkeypatch.delenv('SIM_COMMON_AMMR', raising=False)
    with pytest.raises(C.ComposeError, match='파일 없음'):
        C.resolve('/nonexistent/common_ammr.yaml', CFG)
    monkeypatch.setenv('SIM_COMMON_AMMR', '/nonexistent/x.yaml')
    with pytest.raises(C.ComposeError, match='파일 없음'):
        C.resolve(None, CFG)


def test_runinfo_tokens():
    data, info = C.compose(CFG)
    line = C.runinfo(info, 'same')
    assert line.startswith('common_ammr src=compose ')
    toks = line.split()[1:]
    assert all('=' in t for t in toks)
    assert {t.split('=')[0] for t in toks} == {'src', 'base', 'base_sha', 'base_at_write', 'delta', 'delta_sha',
                                                 'out_sha', 'site', 'keys'}
