"""[F29 11-23] SIM_CARTO_TF=field (시뮬레이터 odom TF 끔 + /odom child base_link + 현장 carto lua 그대로) 단위 시험.

    python3 -B -m pytest -p no:cacheprovider -q mobile_robot_gz_sim/scripts/verify/amhs_tests/test_carto_tf_field.py
  carto_lua (sim = 예전 바이트, none = 현장 lua + 표식·extra 블록), audit_effective (DECL 길), paths.sh sim_carto_tf_norm 은 ROS 없이.
  spawn_robot.launch.py 조각 (launch 모듈 필요)·xacro 출력 (xacro 필요) 은 ROS env 가 없으면 skip (컨테이너에서 env.sh 를 source 하고 돌린다).
  현장 lua 는 AMHS_DIR, 없으면 저장소 옆 ../amhs (v2_ws/src 배치) 를 읽기만 한다.
"""
import importlib.util
import json
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..', '..', '..'))            # mobile_robot_gz_sim
SR = os.path.dirname(PKG)
MULTI = os.path.join(PKG, 'scripts', 'verify', 'harness', 'multi')
EXTRA_DIR = os.path.join(SR, 'isaac', 'carto', 'config')
AMHS = os.environ.get('AMHS_DIR', '').strip() or os.path.normpath(os.path.join(SR, '..', 'amhs'))

sys.dont_write_bytecode = True


def _load(name, path):
    s = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(s)
    s.loader.exec_module(m)
    return m


CL = _load('carto_lua', os.path.join(PKG, 'scripts', 'carto_lua.py'))
FIELD_LUA = os.path.join(AMHS, CL.FIELD_CONFIG_REL, CL.FIELD_BASENAME)
need_amhs = pytest.mark.skipif(not os.path.isfile(FIELD_LUA), reason=f'현장 lua 없음: {FIELD_LUA}')
# dflt2g base3 (isf_scale_n2_d2base3_cad_a_carto) RUN_INFO: lua_base=amhs lua_sha=a11df84b76ec4210 delta_sha=6006ec60e72fa185 (extra win1)
BASE3_LUA_SHA = 'a11df84b76ec4210'
BASE3_DELTA_SHA = '6006ec60e72fa185'
OLD_META_KEYS = {'schema', 'lua_base', 'basename', 'config_dir', 'base', 'delta', 'extras', 'copied', 'effective_sha256', 'hold', 'written'}


def _build(tmp_path, sub, mode='sim', extras=('win1',), **kw):
    return CL.build('amhs', str(tmp_path / sub), amhs_dir=AMHS, pkg_dir=PKG, extras=list(extras), extra_dir=EXTRA_DIR,
                    delta_mode=mode, **kw)


@need_amhs
def test_sim_mode_bytes_unchanged(tmp_path):
    m = _build(tmp_path, 'sim')
    assert m['effective_sha256'][:16] == BASE3_LUA_SHA
    assert m['delta']['sha256'][:16] == BASE3_DELTA_SHA
    assert set(m) == OLD_META_KEYS                      # 기본 meta.json 에 새 키가 없다
    assert 'delta_sha=' + BASE3_DELTA_SHA in CL.runinfo(m, {})
    m2 = CL.build('amhs', str(tmp_path / 'sim2'), amhs_dir=AMHS, pkg_dir=PKG, extras=['win1'], extra_dir=EXTRA_DIR)   # delta_mode 생략 = sim
    assert m2['effective_sha256'] == m['effective_sha256']


@need_amhs
def test_none_mode_field_lua(tmp_path):
    m = _build(tmp_path, 'none', 'none')
    base = open(FIELD_LUA).read()
    eff = open(os.path.join(m['config_dir'], m['basename'])).read()
    assert m['delta'] is None and m['delta_mode'] == 'none'
    assert m['field_tf'] == {'published_frame': '"base_link"', 'provide_odom_frame': 'true'}
    assert set(m) == OLD_META_KEYS | {'delta_mode', 'field_tf'}
    stripped, blk = CL.strip_block(eff)
    assert stripped == base                              # 블록을 빼면 현장 lua 와 바이트 같다
    assert blk.startswith(CL.MARK_BEGIN + CL.NONE_BLOCK_HEAD) and blk.endswith(CL.MARK_END)
    code = CL._code_lines(blk)                           # 블록 = 표식 + extra 만 (두 키 대입 없음)
    assert not any(c.startswith(('options.published_frame', 'options.provide_odom_frame')) for c in code), code
    assert '[sim extra] win1' in blk
    assert CL.table_value(eff, 'published_frame') == '"base_link"'
    assert CL.compose('amhs', base, None, [(e['name'], e['path'], open(e['path']).read()) for e in m['extras']]) == eff
    assert m['effective_sha256'][:16] != BASE3_LUA_SHA
    assert 'delta_sha=-' in CL.runinfo(m, {})
    # extra 가 없어도 블록은 쓴다 (strip_block 규칙 그대로)
    m0 = _build(tmp_path, 'none0', 'none', extras=())
    eff0 = open(os.path.join(m0['config_dir'], m0['basename'])).read()
    s0, b0 = CL.strip_block(eff0)
    assert s0 == base and b0 == CL.MARK_BEGIN + CL.NONE_BLOCK_HEAD + CL.MARK_END


@need_amhs
def test_none_mode_refusals(tmp_path):
    with pytest.raises(CL.CartoLuaError):
        CL.build('legacy_copy', str(tmp_path / 'lc'), pkg_dir=PKG, delta_mode='none')
    with pytest.raises(CL.CartoLuaError):
        _build(tmp_path, 'bad', 'bogus')
    # 현장 lua 가 바뀌어 published_frame 이 base_link 가 아니면 거부 (/odom child base_link 와 짝이 깨진다)
    fake = tmp_path / 'amhs'
    cfg = fake / CL.FIELD_CONFIG_REL
    cfg.mkdir(parents=True)
    for f in os.listdir(os.path.dirname(FIELD_LUA)):
        if f.endswith('.lua'):
            shutil.copyfile(os.path.join(os.path.dirname(FIELD_LUA), f), cfg / f)
    t = (cfg / CL.FIELD_BASENAME).read_text()
    (cfg / CL.FIELD_BASENAME).write_text(t.replace('published_frame = "base_link"', 'published_frame = "base_footprint"', 1))
    with pytest.raises(CL.CartoLuaError, match='짝이 안 맞는다'):
        CL.build('amhs', str(tmp_path / 'chg'), amhs_dir=str(fake), pkg_dir=PKG, delta_mode='none')
    CL.build('amhs', str(tmp_path / 'chg_sim'), amhs_dir=str(fake), pkg_dir=PKG)   # sim 모드는 그대로 만든다


@need_amhs
def test_none_mode_extra_tf_guard(tmp_path):
    # none 모드에서 extra 가 TF·odom 키를 바꾸면 거부 (현장 트리 짝이 조용히 깨지지 않게). 지금 extra (win1, hold_off) 는 통과.
    _build(tmp_path, 'ok2', 'none', extras=('win1', 'hold_off'))
    for i, line in enumerate(('options.published_frame = "odom"', 'options.provide_odom_frame=false',
                              'options.tracking_frame = "base_link"  -- x', 'options.odom_frame = "odom2"',
                              'options["use_odometry"] = false', "options [ 'published_frame' ] = 'odom'")):
        x = tmp_path / f'x{i}.lua'
        x.write_text('-- extra\n' + line + '\n')
        with pytest.raises(CL.CartoLuaError, match='TF·odom 키'):
            _build(tmp_path, f'bad{i}', 'none', extras=(str(x),))
        _build(tmp_path, f'sim{i}', 'sim', extras=(str(x),))          # sim 모드는 예전처럼 검사 없음
    for i, line in enumerate(('-- options.published_frame = "odom"', 'local a = options.published_frame == "x"',
                              'options.published_frame_x = 1', 'TRAJECTORY_BUILDER_2D.use_odometry = false')):
        x = tmp_path / f'y{i}.lua'
        x.write_text(line + '\n')
        _build(tmp_path, f'okx{i}', 'none', extras=(str(x),))
    # audit_effective none 길도 같은 검사 (손으로 바꾼 extra)
    pytest.importorskip('yaml')
    AE = _load('audit_effective', os.path.join(MULTI, 'audit_effective.py'))
    x = tmp_path / 'z.lua'
    x.write_text('-- extra\n')
    m = _build(tmp_path, 'z', 'none', extras=(str(x),))
    d = tmp_path / 'z_eff' / 'effective_r1'
    CL.save_effective(m['config_dir'], str(d))
    out, bad = AE.audit_lua(str(d), AMHS)
    assert bad == 0, out
    # extra 를 TF 키 대입으로 바꾸고 meta/effective 를 맞춰 다시 쓰면 (sha 는 맞아도) TF 키 검사가 OTHER
    x.write_text('options.published_frame = "odom"\n')
    base = open(FIELD_LUA).read()
    eff = CL.compose('amhs', base, None, [(m['extras'][0]['name'], str(x), x.read_text())])
    (d / 'cartographer_effective.lua').write_text(eff)
    mf = d / 'cartographer_effective.meta.json'
    j = json.loads(mf.read_text())
    j['effective_sha256'] = CL.sha(eff)
    j['extras'][0]['sha256'] = CL.sha(x.read_text())
    mf.write_text(json.dumps(j))
    out, bad = AE.audit_lua(str(d), AMHS)
    assert bad == 1 and any('TF·odom 키' in l for l in out), out


@need_amhs
def test_cli_report(tmp_path):
    rep = tmp_path / 'CARTO_LUA'
    rc = CL.main(['--lua-base', 'amhs', '--amhs', AMHS, '--pkg-dir', PKG, '--extra', 'win1', '--extra-dir', EXTRA_DIR,
                  '--out', str(tmp_path / 'o'), '--delta', 'none', '--report', str(rep)])
    assert rc == 0
    lines = rep.read_text().splitlines()
    assert 'delta=none (SIM_CARTO_TF=field) field_published_frame=base_link field_provide_odom_frame=true' in lines
    assert not any(l.startswith('delta=/') for l in lines)
    rep2 = tmp_path / 'CARTO_LUA2'
    assert CL.main(['--lua-base', 'amhs', '--amhs', AMHS, '--pkg-dir', PKG, '--extra', 'win1', '--extra-dir', EXTRA_DIR,
                    '--out', str(tmp_path / 'o2'), '--report', str(rep2)]) == 0
    l2 = rep2.read_text().splitlines()
    assert not any('SIM_CARTO_TF' in l for l in l2) and any(l.startswith('delta=') for l in l2)
    with pytest.raises(SystemExit):
        CL.main(['--out', str(tmp_path / 'o3'), '--delta', 'bf'])


@need_amhs
def test_audit_effective_decl(tmp_path):
    pytest.importorskip('yaml')
    AE = _load('audit_effective', os.path.join(MULTI, 'audit_effective.py'))
    for mode in ('sim', 'none'):
        m = _build(tmp_path, 'lua_' + mode, mode)
        d = tmp_path / mode / 'effective_r1'
        CL.save_effective(m['config_dir'], str(d))
        out, bad = AE.audit_lua(str(d), AMHS)
        assert bad == 0, out
        delta = [l for l in out if l.startswith('DELTA ')]
        decl = [l for l in out if 'delta=none (SIM_CARTO_TF=field)' in l]
        if mode == 'sim':
            assert len(delta) == 2 and not decl
            assert {l.split()[2] for l in delta} == {'options.published_frame:', 'options.provide_odom_frame:'}
        else:
            assert not delta and len(decl) == 1 and decl[0].startswith('DECL  effective_r1/cartographer_effective.lua delta=none')
            assert 'published_frame="base_link" provide_odom_frame=true = 현장 값' in decl[0]
    # delta 없이 delta_mode 도 없는 meta (손으로 지운 것) 는 OTHER 그대로
    d = tmp_path / 'none' / 'effective_r1'
    mf = d / 'cartographer_effective.meta.json'
    j = json.loads(mf.read_text())
    j.pop('delta_mode')
    mf.write_text(json.dumps(j))
    out, bad = AE.audit_lua(str(d), AMHS)
    assert bad >= 1 and any(l.startswith('OTHER') for l in out)


def test_paths_norm():
    for v, want in (('', ''), ('0', ''), ('off', ''), ('OFF', ''), ('false', ''), ('no', ''), ('sim', ''), ('sim # 설명', ''),
                    ('field', 'field'), ('FIELD  # 현장', 'field')):
        r = subprocess.run(['bash', '-c', 'source ./paths.sh >/dev/null 2>&1; sim_carto_tf_norm "$1"', '_', v],
                           cwd=MULTI, capture_output=True, text=True)
        assert r.returncode == 0 and r.stdout.strip() == want, (v, r)
    for v in ('1', 'on', 'bf', 'footprint', 'x'):
        r = subprocess.run(['bash', '-c', 'source ./paths.sh >/dev/null 2>&1; sim_carto_tf_norm "$1"', '_', v],
                           cwd=MULTI, capture_output=True, text=True)
        assert r.returncode == 1, (v, r)


def _spawn():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    return _load('spawn_robot_launch', os.path.join(PKG, 'launch', 'spawn_robot.launch.py'))


def test_spawn_robot_bridge_and_xacro_args(monkeypatch):
    yaml = pytest.importorskip('yaml')
    SP = _spawn()
    entries = yaml.safe_load(open(os.path.join(PKG, 'configs', 'mobile_robot_bridge.yaml')))
    off = SP._drop_sim_odom_tf(entries, False)
    assert off == entries and yaml.safe_dump(off, default_flow_style=False) == yaml.safe_dump(entries, default_flow_style=False)
    on = SP._drop_sim_odom_tf(entries, True)
    assert [e['topic_name'] for e in on] == [e['topic_name'] for e in entries if e['topic_name'] != '/tf']
    assert {'/odom', '/clock', '/model/mobile_robot/pose', '/cmd_vel'} <= {e['topic_name'] for e in on}
    assert len(on) == len(entries) - 1
    assert SP._odom_child_args(False) == [] and SP._odom_child_args(True) == [' odom_child_frame:=base_link']
    for v, want in (('', False), ('0', False), ('sim', False), ('field', True), (' FIELD # x', True)):
        monkeypatch.setenv('SIM_CARTO_TF', v)
        assert SP._carto_tf_field() is want, v
    monkeypatch.delenv('SIM_CARTO_TF')
    assert SP._carto_tf_field() is False


def _xacro(path, *args):
    r = subprocess.run(['xacro', path] + list(args), capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r.stdout


def test_xacro_odom_child_frame():
    if not shutil.which('xacro'):
        pytest.skip('xacro 없음 (ROS env)')
    files = [(os.path.join(PKG, 'urdf', 'mobile_robot_gz.urdf.xacro'), [])]
    try:
        import ament_index_python.packages as aip
        aip.get_package_share_directory('amr_sim_robots')
        files.append((os.path.join(SR, 'amr_sim_robots', 'urdf', 'simple.urdf.xacro'), []))
        cad = os.environ.get('SIM_CAD_GZ_DIR', '').strip()
        if cad and os.path.isfile(os.path.join(cad, 'cad_gz.yaml')):
            files.append((os.path.join(SR, 'amr_sim_robots', 'urdf', 'cad.urdf.xacro'), ['cad_gz_dir:=' + cad]))
    except Exception:
        pass
    for f, extra in files:
        d = _xacro(f, *extra)
        assert d == _xacro(f, *extra, 'odom_child_frame:=base_footprint'), f       # 기본 = 예전 값
        assert d.count('<child_frame_id>base_footprint</child_frame_id>') == 1, f
        on = _xacro(f, *extra, 'odom_child_frame:=base_link')
        dl = [(a, b) for a, b in zip(d.splitlines(), on.splitlines()) if a != b]
        assert len(d.splitlines()) == len(on.splitlines()) and len(dl) == 1, (f, dl)
        assert 'base_footprint' in dl[0][0] and dl[0][1].strip() == '<child_frame_id>base_link</child_frame_id>', (f, dl)


GEN_PLAN = os.path.join(SR, 'isaac', 'measure', 'gen_plan.py')


def _gen(tmp_path, name, env, *args):
    e = {'PATH': os.environ.get('PATH', '/usr/bin:/bin')}
    e.update(env)
    r = subprocess.run([sys.executable, '-B', '-I', GEN_PLAN, '2', '30', 't', '--name', name,
                        '--plans-dir', str(tmp_path), *args], env=e, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return [ln for ln in open(os.path.join(tmp_path, name + '.txt')) if ln.startswith('#env ')]


def test_gen_plan_field_default(tmp_path):
    """[F29 기본 11-24, 사용자 결정 (b)] 새 carto·amhs 계획에만 '#env SIM_CARTO_TF=field' 가 붙는다 (하네스 빈값은 그대로 끔)."""
    tf = lambda lines: [ln.strip() for ln in lines if ln.startswith('#env SIM_CARTO_TF=')]
    assert tf(_gen(tmp_path, 'a', {})) == []                                                        # AMCL (하네스 기본)
    assert tf(_gen(tmp_path, 'b', {'SIM_LOCALIZATION': 'amcl'})) == []
    assert tf(_gen(tmp_path, 'c', {'SIM_LOCALIZATION': 'cartographer'})) == ['#env SIM_CARTO_TF=field']
    assert tf(_gen(tmp_path, 'd', {'SIM_LOCALIZATION': 'cartographer', 'SIM_CARTO_LUA_BASE': 'amhs'})) == ['#env SIM_CARTO_TF=field']
    assert tf(_gen(tmp_path, 'e', {'SIM_LOCALIZATION': 'cartographer'}, '--backend', 'gz')) == ['#env SIM_CARTO_TF=field']
    assert tf(_gen(tmp_path, 'f', {'SIM_LOCALIZATION': 'cartographer', 'SIM_CARTO_LUA_BASE': 'legacy_copy'})) == []
    assert tf(_gen(tmp_path, 'g', {'SIM_LOCALIZATION': 'cartographer', 'SIM_CARTO_TF': 'off'})) == ['#env SIM_CARTO_TF=off']
    assert tf(_gen(tmp_path, 'h', {'SIM_LOCALIZATION': 'cartographer', 'SIM_CARTO_TF': 'field'})) == ['#env SIM_CARTO_TF=field']
    # 하네스 쪽 빈값 = 끔 그대로 (옛 계획 재현)
    r = subprocess.run(['bash', '-c', 'source ./paths.sh >/dev/null 2>&1; sim_carto_tf_norm ""'],
                       cwd=MULTI, capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout.strip() == ''


def test_gen_plan_pbstream_default(tmp_path):
    """[지도 고침 11-24] 새 carto 계획에만 '#env SIM_CARTO_PBSTREAM=@WS@/maps/net_grid34_carto_fixA.bag.pbstream' (하네스 기본은 옛 지도)."""
    A = '#env SIM_CARTO_PBSTREAM=@WS@/maps/net_grid34_carto_fixA.bag.pbstream'
    pb = lambda lines: [ln.strip() for ln in lines if ln.startswith('#env SIM_CARTO_PBSTREAM=')]
    assert pb(_gen(tmp_path, 'a', {})) == []
    assert pb(_gen(tmp_path, 'b', {'SIM_LOCALIZATION': 'amcl'})) == []
    assert pb(_gen(tmp_path, 'c', {'SIM_LOCALIZATION': 'cartographer'})) == [A]
    assert pb(_gen(tmp_path, 'd', {'SIM_LOCALIZATION': 'cartographer'}, '--backend', 'gz')) == [A]
    assert pb(_gen(tmp_path, 'e', {'SIM_LOCALIZATION': 'cartographer', 'SIM_CARTO_LUA_BASE': 'legacy_copy'})) == [A]
    old = '@WS@/maps/net_grid34_carto.bag.pbstream'
    assert pb(_gen(tmp_path, 'f', {'SIM_LOCALIZATION': 'cartographer', 'SIM_CARTO_PBSTREAM': old})) == ['#env SIM_CARTO_PBSTREAM=' + old]
    # 지도 파일이 SR isaac/maps 에 있고, SHA256SUMS 에 적힌 값과 같다 (41eaf6e7…)
    import hashlib
    m = os.path.join(SR, 'isaac', 'maps')
    sums = dict(ln.split()[::-1] for ln in open(os.path.join(m, 'SHA256SUMS')) if ln.strip())
    f = 'net_grid34_carto_fixA.bag.pbstream'
    assert hashlib.sha256(open(os.path.join(m, f), 'rb').read()).hexdigest() == sums[f]
    assert sums[f].startswith('41eaf6e78d9c3623')
    # 하네스 기본 지도는 옛 것 그대로 (launch_multi)
    assert 'ISF_CARTO_PBSTREAM=${ISF_CARTO_PBSTREAM:-$WS/maps/net_grid34_carto.bag.pbstream}' in open(os.path.join(MULTI, 'launch_multi.sh')).read()


def test_gen_plan_field_start_default(tmp_path):
    """[field-start 기본 12-03, 사용자 결정] 새 계획의 relay 실행 줄 끝에 '--field-start both' (relay 기본은 off 그대로 — 옛 계획 재현).
    --field-start off 는 인자를 붙이지 않아 12-03 전 계획과 같은 줄."""
    def exe(name, env, *args):     # _gen 은 '#env' 줄만 돌려준다 — 실행 줄은 파일에서 직접
        _gen(tmp_path, name, env, *args)
        return [ln for ln in open(os.path.join(tmp_path, name + '.txt')) if ln.strip() and not ln.startswith('#')][0].split()
    for tag, env, extra in (('a', {}, ()), ('b', {'SIM_LOCALIZATION': 'cartographer'}, ()), ('c', {}, ('--backend', 'gz'))):
        e = exe(tag, env, *extra)
        assert e[-2:] == ['--field-start', 'both'] and e.count('--field-start') == 1
    assert '--field-start' not in exe('d', {}, '--field-start', 'off')
    assert exe('e', {}, '--field-start', 'skip')[-2:] == ['--field-start', 'skip']
    # off 계획 = both 계획에서 끝 두 토큰만 뺀 것 (다른 칸은 그대로)
    assert exe('f', {}, '--field-start', 'off') == exe('g', {})[:-2]
    # relay 기본은 off 그대로 (하네스·옛 계획 재현)
    assert "FIELD_START = 'off'" in open(os.path.join(PKG, 'scripts', 'verify', 'fleet_relay_server.py'), encoding='utf-8').read()
