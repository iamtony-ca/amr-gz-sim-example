"""[sw68 field 12-01 정리] SIM_FOOTPRINT 후보 (sw70·sw70d3·sw68 + sw70 코드 overlay) 코드를 지웠다 — 현장 = sw68 = sim 기본 (빈값).
남은 것은 막기뿐: 빈값·0·off 만 받고, 그 밖 값 (옛 sw70 계획 '#env SIM_FOOTPRINT=sw70' 포함) 은 까닭을 보이며 멈춘다
(기본 판이 옛 후보 이름으로 말없이 돌지 않게). 지운 파일은 git a109261 에 마지막으로 있다 (git show a109261:<path>).

    python3 -B -m pytest -p no:cacheprovider -q mobile_robot_gz_sim/scripts/verify/amhs_tests/test_footprint_removed.py
  ROS 없이: paths.sh sim_footprint_norm, gen_plan, launch_multi·run_scale 막기 줄 (실행하지 않고 글자만), 지운 파일 없음, 남긴 옛 sw70 계획.
  (옛 test_footprint_retired.py 를 줄인 것 — 지운 모듈·spec·MANIFEST 항목을 보던 시험은 뺐다. template 값은 test_common_ammr_sim.py 가 본다)
"""
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..', '..', '..'))            # mobile_robot_gz_sim
SR = os.path.dirname(PKG)
MULTI = os.path.join(PKG, 'scripts', 'verify', 'harness', 'multi')
GEN_PLAN = os.path.join(SR, 'isaac', 'measure', 'gen_plan.py')
OLD = ('sw70', 'sw70d3', 'sw68')
OFF = ('', '0', 'off', 'OFF', 'false', 'no', 'off # 설명')
REMOVED = ('mobile_robot_gz_sim/scripts/footprint_mode.py', 'mobile_robot_gz_sim/amhs_overrides/footprint',
           'mobile_robot_gz_sim/amhs_overrides/patches', 'isaac/ws/build_overlay.sh',
           'isaac/measure/compare/allow/fp_sw70.txt', 'isaac/measure/compare/allow/fp_sw70d3.txt',
           'isaac/measure/compare/allow/fp_sw70d3_vs_sw70.txt', 'isaac/measure/compare/allow/fp_sw68.txt',
           'isaac/measure/compare/allow/fp_sw68_vs_sw70.txt',
           'mobile_robot_gz_sim/scripts/verify/amhs_tests/test_footprint_sw70.py',
           'mobile_robot_gz_sim/scripts/verify/amhs_tests/test_footprint_sw70d3.py',
           'mobile_robot_gz_sim/scripts/verify/amhs_tests/test_footprint_sw68.py')
OLD_PLANS = ('isf_scale_n2_d2fsw70_30_cad_a_carto.txt', 'isf_scale_n2_d2fsw70b_30_cad_a_carto.txt')   # 옛 판 기록 — 지우지 않는다

sys.dont_write_bytecode = True


def _sh(fn, v):
    return subprocess.run(['bash', '-c', f'source ./paths.sh >/dev/null 2>&1; {fn} "$1"', '_', v], cwd=MULTI, capture_output=True, text=True)


def _read(*rel):
    with open(os.path.join(SR, *rel), encoding='utf-8') as f:
        return f.read()


def test_paths_norm():
    for v in OFF:
        r = _sh('sim_footprint_norm', v)
        assert r.returncode == 0 and r.stdout.strip() == '', (v, r)
    for v in OLD + ('SW68  # x', '1', 'on', 'field', 'x'):
        r = _sh('sim_footprint_norm', v)
        assert r.returncode == 1 and r.stdout.strip() == '' and 'removed 12-01' in r.stderr, (v, r)


def _gen(tmp_path, name, env):
    e = {'PATH': os.environ.get('PATH', '/usr/bin:/bin'), 'SIM_ROBOT': 'cad', 'SIM_LOCALIZATION': 'cartographer', 'SIM_CARTO_LUA_BASE': 'amhs'}
    e.update(env)
    return subprocess.run([sys.executable, '-B', '-I', GEN_PLAN, '2', '30', 't', '--name', name, '--plans-dir', str(tmp_path)],
                          env=e, capture_output=True, text=True)


def test_gen_plan(tmp_path):
    a = _gen(tmp_path, 'a', {})
    assert a.returncode == 0, a.stderr
    assert not [ln for ln in open(tmp_path / 'a.txt') if ln.startswith('#env SIM_FOOTPRINT=')]   # 기본 = 줄 없음
    b = _gen(tmp_path, 'b', {'SIM_FOOTPRINT': 'off'})
    assert b.returncode == 0, b.stderr
    for v in OLD + ('SW68', 'sw7', '1'):
        r = _gen(tmp_path, f'r_{v}', {'SIM_FOOTPRINT': v})
        assert r.returncode != 0 and 'removed 12-01' in r.stderr, (v, r.stderr)
        assert not os.path.exists(tmp_path / f'r_{v}.txt')


def test_shell_guards():
    """launch_multi·run_scale 은 실행하지 않는다 (판·잠금을 건드린다) — 막기 줄이 하나씩 있고 옛 켬 길이 없는지만."""
    lm = _read('mobile_robot_gz_sim', 'scripts', 'verify', 'harness', 'multi', 'launch_multi.sh')
    rs = _read('isaac', 'measure', 'run', 'run_scale.sh')
    for s in (lm, rs):
        ln = [x for x in s.splitlines() if 'sim_footprint_norm "${SIM_FOOTPRINT:-}"' in x]
        assert len(ln) == 1 and 'removed 12-01' in ln[0] and 'exit 2' in ln[0], ln
        assert 'footprint_mode' not in s and 'OVERLAY_INFO' not in s
    lml = lm.splitlines()
    i = next(k for k, x in enumerate(lml) if 'sim_footprint_norm "${SIM_FOOTPRINT:-}"' in x)
    assert lml[i + 1] == 'unset SIM_FOOTPRINT'          # launch 로 env 가 안 넘어간다
    assert '_FP' not in lm.replace('_FP_', '') and 'FOOTPRINT_EXE' not in lm and 'FOOTPRINT_CHECK' not in lm
    assert 'SIM_FOOTPRINT' in rs.split('for _v in ', 1)[1].split(';', 1)[0]   # 호스트 env 거부 목록에 남는다


def test_removed_paths_absent():
    for p in REMOVED:
        assert not os.path.exists(os.path.join(SR, p)), p


def test_no_live_code_refs():
    if not shutil.which('git') or not os.path.isdir(os.path.join(SR, '.git')):
        pytest.skip('git 저장소 아님')
    r = subprocess.run(['git', 'grep', '-n', '-E', r'footprint_mode\.py|build_overlay|amhs_overrides/(footprint|patches)|fp_sw(70|68)',
                        '--', '*.py', '*.sh', '*.launch.py', ':!docs', ':!' + os.path.relpath(__file__, SR)],
                       cwd=SR, capture_output=True, text=True)
    assert r.returncode in (0, 1), r.stderr
    assert r.stdout == '', r.stdout


def test_old_sw70_plans_kept_and_refused():
    pd = os.path.join(MULTI, 'experiments', 'plans')
    for n in OLD_PLANS:
        s = open(os.path.join(pd, n), encoding='utf-8').read()
        vals = [ln.split('=', 1)[1].split('#', 1)[0].strip() for ln in s.splitlines() if ln.startswith('#env SIM_FOOTPRINT=')]
        assert vals == ['sw70'], (n, vals)
        r = _sh('sim_footprint_norm', vals[0])
        assert r.returncode == 1 and 'removed 12-01' in r.stderr, (n, r)
