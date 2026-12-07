#!/usr/bin/env python3
"""[SIM_LAYOUT S3 11-17] cartographer localization lua 생성기 + 짝 검사 (gz·Isaac 공용).

lua_base (D8: gz·Isaac 기본 amhs)
  amhs         현장 lua (AMHS_DIR/mobile_robot/mobile_robot_bringup/config/cartographer_localization.lua) 에
               amhs_overrides/cartographer/localization_sim.delta.lua (sim TF 2 키) + extra 를
               마지막 `return options` 앞에 넣는다. 현장 config 폴더의 *.lua (states.lua 포함) 를 같이 복사한다.
               basename = cartographer_localization.lua (현장과 같은 이름). 현장 stationary hold 가 켜진다.
  legacy_copy  configs/cartographer_sim_localization.lua (amhs@0e13a9b 를 얼린 사본, hold 블록 없음) 그대로.
               extra 표식은 예전 Isaac launch 와 글자 그대로 (lay2 effective 재현).

delta (--delta, 기본 sim; [F29 11-23])
  sim          위 delta 2 키 (published_frame odom, provide_odom_frame false — 시뮬레이터가 odom TF 를 낸다). 예전과 바이트 같다.
  none         SIM_CARTO_TF=field (launch_multi.sh 만 준다): delta 없음 = 현장 published_frame/provide_odom_frame 그대로.
               amhs 만. 현장 값이 published_frame "base_link"·provide_odom_frame true 가 아니면 거부 (시뮬레이터 /odom child
               base_link 와 짝이 안 맞는다). 블록은 표식 + extra 만 (블록을 빼면 현장 lua 와 바이트 같다). meta 에 delta_mode·field_tf.

  python3 carto_lua.py --lua-base amhs --amhs $AMHS --out <폴더> [--extra win1,hold_off --extra-dir <WS>/carto/config]
                       [--delta sim|none] [--check] [--report <파일>]
  → <폴더>/ 에 lua 들 + cartographer_effective.meta.json. 마지막 줄 'RUNINFO lua_base=.. lua_sha=.. ...' (launch_multi 가 RUN_INFO 에).
  rc 0 = PASS/WARN, 5 = FAIL (짝 검사), 2 = 생성 거부 (base 구조가 바뀜 등).

짝 검사 (--check):
  bin   readlink -f <cartographer_ros prefix>/lib/cartographer_ros/cartographer_node 안 'stationary_hold' 유무
  cfg   <cartographer share>/configuration_files/trajectory_builder_2d.lua 안 유무.  bin != cfg → FAIL (rc 134 원인)
  eff   effective 에 stationary_hold 가 있는데 bin 에 없다 → FAIL
  C3    build/cartographer_ros/cartographer_node mtime >= build/cartographer/libcartographer.a mtime, 아니면 FAIL
  hold  effective 의 hold 상태 (on|off|default_off). legacy_copy 인데 bin 에 hold 가 있으면 WARN (현장과 다름)
  protobuf  ldd 의 libprotobuf 경로 (기록만)
"""
import argparse
import datetime
import glob
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.dirname(HERE)                       # mobile_robot_gz_sim (소스 또는 install share)
LUA_BASES = ('amhs', 'legacy_copy')
FIELD_CONFIG_REL = 'mobile_robot/mobile_robot_bringup/config'
FIELD_BASENAME = 'cartographer_localization.lua'
LEGACY_BASENAME = 'cartographer_sim_localization.lua'
DELTA_REL = 'amhs_overrides/cartographer/localization_sim.delta.lua'
DELTA_MODES = ('sim', 'none')      # [F29 11-23] none = SIM_CARTO_TF=field (현장 lua 그대로, delta 없음)
FIELD_TF_WANT = {'published_frame': '"base_link"', 'provide_odom_frame': 'true'}   # none 모드가 요구하는 현장 값 (/odom child base_link 와 짝)
NONE_BLOCK_HEAD = 'delta none (SIM_CARTO_TF=field: 현장 published_frame/provide_odom_frame) =====\n'
FIELD_TF_GUARD_KEYS = ('published_frame', 'provide_odom_frame', 'tracking_frame', 'odom_frame', 'use_odometry')   # none 모드 extra 가 못 바꾸는 TF·odom 키
EXTRA_NAMES = {'win1': 'sim_window1.lua', 'hold_off': 'sim_hold_off.lua'}
META = 'cartographer_effective.meta.json'
MARK_BEGIN = '-- ===== [sim delta] '
MARK_END = '-- ===== [sim delta end] =====\n'
LEGACY_MARK = '-- ===== [isaac_fleet_ws carto] ISF_CARTO_LUA_EXTRA='   # 예전 Isaac launch 표식 (바꾸지 않는다)


class CartoLuaError(RuntimeError):
    pass


def sha(text_or_bytes):
    b = text_or_bytes.encode() if isinstance(text_or_bytes, str) else text_or_bytes
    return hashlib.sha256(b).hexdigest()


def _read(p):
    with open(p) as f:
        return f.read()


def _code_lines(text):
    """주석·빈 줄을 뺀 lua 문장 줄 (줄 끝 -- 주석도 뺀다; 문자열 안 -- 은 이 파일들에 없다)."""
    out = []
    for ln in text.splitlines():
        s = ln.split('--', 1)[0].strip()
        if s:
            out.append(s)
    return out


def return_index(text):
    k = text.rstrip().rfind('return options')
    if k < 0:
        raise CartoLuaError('base 에 `return options` 가 없다')
    return k


def split_extras(spec):
    """'win1,hold_off' / 'none' / '' / '/abs/x.lua' → 이름 목록 ('#' 뒤 설명은 버린다)."""
    spec = (spec or '').split('#', 1)[0].strip()
    if not spec or spec.lower() == 'none':
        return []
    return [x.strip() for x in spec.split(',') if x.strip()]


def resolve_extra(name, extra_dir):
    if os.path.isabs(name):
        return name
    if not extra_dir:
        raise CartoLuaError(f'extra {name!r}: 이름은 extra_dir 이 있을 때만 (gz 는 절대경로)')
    return os.path.join(extra_dir, EXTRA_NAMES.get(name, name))


def check_delta(text):
    st = _code_lines(text)
    if len(st) != 2:
        raise CartoLuaError(f'delta 문장이 2 개가 아니다 ({len(st)}): {st}')
    keys = sorted(s.split('=', 1)[0].strip() for s in st)
    if keys != ['options.provide_odom_frame', 'options.published_frame']:
        raise CartoLuaError(f'delta 키가 options.published_frame / options.provide_odom_frame 가 아니다: {keys}')
    return st


def tf_overrides(text):
    """[F29 11-23] extra 안 options.<TF·odom 키> 대입 문장 (FIELD_TF_GUARD_KEYS; options.k = / options["k"] = / options['k'] =)."""
    pat = re.compile(r'\boptions\s*(?:\.\s*(' + '|'.join(FIELD_TF_GUARD_KEYS) + r')\b|\[\s*["\'](' +
                     '|'.join(FIELD_TF_GUARD_KEYS) + r')["\']\s*\])\s*=(?!=)')
    return [c for c in _code_lines(text) if pat.search(c)]


def table_value(text, key):
    """options = { ... key = v, ... } 의 v (첫 대입). 없으면 None."""
    m = re.search(r'^\s*' + re.escape(key) + r'\s*=\s*([^,\n]+?)\s*,?\s*(--.*)?$', text, re.M)
    return m.group(1).strip() if m else None


def compose(lua_base, base_text, delta=None, extras=()):
    """effective lua 텍스트. delta = (상대 이름, 텍스트) 또는 None, extras = [(이름, 경로, 텍스트)].
    amhs: base[:k] + [sim delta] 블록 + base[k:] (블록을 빼면 base 와 바이트 단위로 같다).
    legacy_copy: 예전 Isaac launch 와 같은 표식으로 extra 마다 덧붙인다 (delta 없음)."""
    k = return_index(base_text)
    if lua_base == 'legacy_copy':
        if delta:
            raise CartoLuaError('legacy_copy 에는 delta 가 없다 (2 키가 이미 들어 있다)')
        out = base_text
        for _name, path, text in extras:
            k = return_index(out)
            out = out[:k] + LEGACY_MARK + path + ' =====\n' + text + '\n' + out[k:]
        return out
    if lua_base != 'amhs':
        raise CartoLuaError(f'lua_base={lua_base!r} ({"|".join(LUA_BASES)})')
    if delta is None:
        # [F29 11-23] delta none (SIM_CARTO_TF=field): 표식 + extra 만 (extra 가 없어도 블록은 쓴다 — strip_block 이 같은 규칙으로 뺀다)
        blk = MARK_BEGIN + NONE_BLOCK_HEAD
    else:
        rel, dtext = delta
        blk = f'{MARK_BEGIN}{rel} sha256={sha(dtext)[:16]} =====\n' + dtext + ('' if dtext.endswith('\n') else '\n')
    for name, path, text in extras:
        blk += f'-- ===== [sim extra] {name} ({os.path.basename(path)}) sha256={sha(text)[:16]} =====\n'
        blk += text + ('' if text.endswith('\n') else '\n')
    blk += MARK_END
    return base_text[:k] + blk + base_text[k:]


def strip_block(eff_text):
    """amhs effective 에서 [sim delta] 블록을 뺀 텍스트와 블록. 블록이 없거나 둘 이상이면 예외."""
    i = eff_text.find(MARK_BEGIN)
    if i < 0 or eff_text.find(MARK_BEGIN, i + 1) >= 0:
        raise CartoLuaError('[sim delta] 블록이 없거나 둘 이상')
    j = eff_text.find(MARK_END, i)
    if j < 0:
        raise CartoLuaError('[sim delta end] 표식이 없다')
    j += len(MARK_END)
    return eff_text[:i] + eff_text[j:], eff_text[i:j]


def hold_state(eff_text):
    """마지막 대입이 이긴다: stationary_hold = { enabled = true|false ... } 또는 ...stationary_hold.enabled = true|false."""
    code = '\n'.join(_code_lines(eff_text))
    last = None
    for m in re.finditer(r'stationary_hold\s*=\s*\{[^}]*?enabled\s*=\s*(true|false)|stationary_hold\.enabled\s*=\s*(true|false)', code, re.S):
        last = m.group(1) or m.group(2)
    return {'true': 'on', 'false': 'off', None: 'default_off'}[last]


def build(lua_base, out_dir, amhs_dir=None, pkg_dir=None, extras=(), extra_dir=None, delta_path=None,
          legacy_dir=None, legacy_basename=LEGACY_BASENAME, delta_mode='sim'):
    """out_dir 에 lua 들 + meta 를 쓰고 meta(dict) 를 돌려준다. out_dir 은 새로 만들거나 비어 있어야 한다.
    delta_mode: sim (기본, 예전과 같음) | none ([F29] SIM_CARTO_TF=field — amhs 만, 현장 값 검사, meta 에 delta_mode·field_tf)."""
    pkg_dir = pkg_dir or PKG_DIR
    if lua_base not in LUA_BASES:
        raise CartoLuaError(f'lua_base={lua_base!r} ({"|".join(LUA_BASES)})')
    if delta_mode not in DELTA_MODES:
        raise CartoLuaError(f'delta={delta_mode!r} ({"|".join(DELTA_MODES)})')
    if delta_mode == 'none' and lua_base != 'amhs':
        raise CartoLuaError(f'delta=none (SIM_CARTO_TF=field) 는 lua_base=amhs 에서만 (지금 {lua_base})')
    if lua_base == 'amhs':
        amhs_dir = amhs_dir or os.environ.get('AMHS_DIR', '').strip()
        if not amhs_dir:
            raise CartoLuaError('lua_base=amhs 인데 AMHS_DIR 가 없다 (조용히 legacy_copy 로 가지 않는다)')
        cfg_dir = os.path.join(amhs_dir, FIELD_CONFIG_REL)
        basename = FIELD_BASENAME
    else:
        cfg_dir = legacy_dir or os.path.join(pkg_dir, 'configs')
        basename = legacy_basename
    base_path = os.path.join(cfg_dir, basename)
    if not os.path.isfile(base_path):
        raise CartoLuaError(f'base lua 없음: {base_path}')
    base_text = _read(base_path)
    return_index(base_text)
    delta = None
    delta_meta = None
    field_tf = None
    if lua_base == 'amhs':
        for key in ('published_frame', 'provide_odom_frame'):
            if table_value(base_text, key) is None:
                raise CartoLuaError(f'현장 lua 에 {key} 키가 없다 (현장 구조가 바뀜): {base_path}')
    if delta_mode == 'none':
        field_tf = {k: table_value(base_text, k) for k in FIELD_TF_WANT}
        if field_tf != FIELD_TF_WANT:
            raise CartoLuaError(f'delta=none: 현장 lua 의 {field_tf} 가 {FIELD_TF_WANT} 가 아니다 — 현장이 바뀌어 '
                                f'시뮬레이터 /odom child base_link 와 짝이 안 맞는다 (SIM_CARTO_TF=field 거부): {base_path}')
    elif lua_base == 'amhs':
        delta_path = delta_path or os.path.join(pkg_dir, DELTA_REL)
        dtext = _read(delta_path)
        check_delta(dtext)
        delta = (DELTA_REL, dtext)
        delta_meta = {'path': delta_path, 'rel': DELTA_REL, 'sha256': sha(dtext)}
    ex = []
    for name in extras:
        p = resolve_extra(name, extra_dir)
        if not os.path.isfile(p):
            raise CartoLuaError(f'extra 없음: {name} → {p}')
        t = _read(p)
        if delta_mode == 'none' and tf_overrides(t):
            raise CartoLuaError(f'delta=none (SIM_CARTO_TF=field): extra {name} ({p}) 가 TF·odom 키를 바꾼다 '
                                f'{tf_overrides(t)} — 현장 TF 트리 (/odom child base_link 짝) 가 깨진다')
        ex.append((name, p, t))
    eff = compose(lua_base, base_text, delta, ex)
    os.makedirs(out_dir, exist_ok=True)
    try:
        os.chmod(out_dir, 0o775)
    except OSError:
        pass
    if glob.glob(os.path.join(out_dir, '*.lua')):
        raise CartoLuaError(f'out_dir 에 이미 lua 가 있다 (판마다 새 폴더): {out_dir}')
    files = sorted(f for f in os.listdir(cfg_dir) if f.endswith('.lua'))
    for f in files:
        shutil.copyfile(os.path.join(cfg_dir, f), os.path.join(out_dir, f))   # [U9 11-19] 내용만 (mode 는 폴더 기본 ACL)
    with open(os.path.join(out_dir, basename), 'w') as fo:
        fo.write(eff)
    meta = {
        'schema': 1, 'lua_base': lua_base, 'basename': basename, 'config_dir': out_dir,
        'base': {'path': base_path, 'sha256': sha(base_text)},
        'delta': delta_meta,
        'extras': [{'name': n, 'path': p, 'sha256': sha(t)} for n, p, t in ex],
        'copied': files,
        'effective_sha256': sha(eff),
        'hold': hold_state(eff),
        'written': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
    }
    if delta_mode == 'none':      # [F29] none 모드에만 (기본 meta.json 은 예전과 같은 키)
        meta['delta_mode'] = 'none'
        meta['field_tf'] = field_tf
    with open(os.path.join(out_dir, META), 'w') as fo:
        json.dump(meta, fo, indent=1, ensure_ascii=False)
    return meta


def load_meta(cfg_dir):
    with open(os.path.join(cfg_dir, META)) as f:
        return json.load(f)


def save_effective(cfg_dir, eff_dir):
    """cfg_dir 의 effective lua + meta 를 eff_dir 에 cartographer_effective.lua / .meta.json 으로 남긴다."""
    meta = load_meta(cfg_dir)
    os.makedirs(eff_dir, exist_ok=True)
    # [U9 11-19] copyfile: 내용만 (원본 mode 를 판 폴더로 옮기지 않는다)
    shutil.copyfile(os.path.join(cfg_dir, meta['basename']), os.path.join(eff_dir, 'cartographer_effective.lua'))
    shutil.copyfile(os.path.join(cfg_dir, META), os.path.join(eff_dir, META))
    return meta


def _prefix(pkg, rel=None):
    """ament 색인 → 없으면 AMENT_PREFIX_PATH·CMAKE_PREFIX_PATH 에서 <prefix>/<rel> 이 있는 곳 (cartographer 는 순수 cmake 라 색인에 없다)."""
    try:
        from ament_index_python.packages import get_package_prefix
        return get_package_prefix(pkg)
    except Exception:
        pass
    for var in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH'):
        for p in os.environ.get(var, '').split(os.pathsep):
            if p and rel and os.path.exists(os.path.join(p, rel)):
                return p
    return None


def check(meta):
    """짝 검사. [(등급, 문장)] 과 기록용 dict. 등급 PASS|WARN|FAIL|INFO."""
    res, rec = [], {}
    eff_text = _read(os.path.join(meta['config_dir'], meta['basename']))
    eff_hold = 'stationary_hold' in '\n'.join(_code_lines(eff_text))
    pre = _prefix('cartographer_ros')
    binp = os.path.join(pre, 'lib', 'cartographer_ros', 'cartographer_node') if pre else None
    if not binp or not os.path.exists(binp):
        res.append(('FAIL', f'cartographer_node 를 못 찾음 (cartographer_ros prefix {pre})'))
        return res, rec
    real = os.path.realpath(binp)
    with open(real, 'rb') as f:
        data = f.read()
    n_bin = data.count(b'stationary_hold')
    rec.update(carto_bin=real, carto_bin_md5=hashlib.md5(data).hexdigest()[:12], stationary_hold_in_bin=n_bin)
    del data
    cpre = _prefix('cartographer', os.path.join('share', 'cartographer', 'configuration_files', 'trajectory_builder_2d.lua'))
    cfg = os.path.join(cpre, 'share', 'cartographer', 'configuration_files', 'trajectory_builder_2d.lua') if cpre else None
    if not cfg or not os.path.isfile(cfg):
        res.append(('FAIL', f'trajectory_builder_2d.lua 를 못 찾음 (cartographer prefix {cpre})'))
        return res, rec
    n_cfg = _read(cfg).count('stationary_hold')
    rec['stationary_hold_in_cfg'] = n_cfg
    if (n_bin > 0) != (n_cfg > 0):
        res.append(('FAIL', f'bin·cfg 짝이 안 맞다: bin {real} stationary_hold {n_bin}, cfg {cfg} {n_cfg} '
                            '(cartographer 와 cartographer_ros 를 같이 빌드)'))
    else:
        res.append(('PASS', f'bin·cfg 짝: bin {n_bin}, cfg {n_cfg}'))
    if eff_hold and n_bin == 0:
        res.append(('FAIL', 'effective lua 에 stationary_hold 가 있는데 cartographer_node 에 없다 (11-16 전 빌드)'))
    elif eff_hold:
        res.append(('PASS', 'effective 의 stationary_hold 를 bin 이 안다'))
    bdir = os.path.dirname(os.path.dirname(real))           # <WS>/build (symlink-install)
    lib = os.path.join(bdir, 'cartographer', 'libcartographer.a')
    if os.path.basename(os.path.dirname(real)) == 'cartographer_ros' and os.path.isfile(lib):
        tb, tl = os.path.getmtime(real), os.path.getmtime(lib)
        rec.update(bin_mtime=int(tb), lib_mtime=int(tl))
        if tb >= tl:
            res.append(('PASS', f'C3 링크 순서: cartographer_node {int(tb)} >= libcartographer.a {int(tl)}'))
        else:
            res.append(('FAIL', f'C3: cartographer_node ({int(tb)}) 가 libcartographer.a ({int(tl)}) 보다 오래됐다 — cartographer_ros 를 다시 빌드'))
    else:
        res.append(('INFO', f'C3 링크 순서: build 쪽 파일 없음 ({real}) — 검사 안 함'))
    rec['hold'] = meta['hold']
    if meta['lua_base'] == 'legacy_copy' and n_bin > 0:
        res.append(('WARN', 'lua_base=legacy_copy: hold 꺼짐 — 현장 (hold 켜짐) 과 다름'))
    try:
        ldd = subprocess.run(['ldd', real], capture_output=True, text=True, timeout=20).stdout
        rec['libprotobuf'] = ' '.join(l.split()[2] for l in ldd.splitlines() if 'libprotobuf' in l and len(l.split()) > 2) or '-'
    except Exception as e:  # 기록만
        rec['libprotobuf'] = f'ldd 실패 {e}'
    return res, rec


def runinfo(meta, rec):
    d = meta.get('delta') or {}
    return ' '.join([
        f"lua_base={meta['lua_base']}", f"lua_sha={meta['effective_sha256'][:16]}", f"base_sha={meta['base']['sha256'][:16]}",
        f"delta_sha={d.get('sha256', '-')[:16]}", f"hold={meta['hold']}",
        f"carto_bin={rec.get('carto_bin', '-')}", f"carto_bin_md5={rec.get('carto_bin_md5', '-')}",
        f"stationary_hold_in_bin={rec.get('stationary_hold_in_bin', '-')}"])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--lua-base', default=os.environ.get('SIM_CARTO_LUA_BASE', '').split('#', 1)[0].strip() or 'amhs')
    ap.add_argument('--amhs', default=None, help='amhs 저장소 (기본 env AMHS_DIR)')
    ap.add_argument('--pkg-dir', default=None, help='mobile_robot_gz_sim 폴더 (기본 이 파일의 ..)')
    ap.add_argument('--extra', default='', help="쉼표 목록 (win1,hold_off) 또는 절대경로, none = 없음")
    ap.add_argument('--extra-dir', default=None, help='extra 이름을 찾을 폴더 (Isaac: <WS>/carto/config)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--delta', default='sim', choices=DELTA_MODES,
                    help='sim = sim delta 2 키 (기본), none = SIM_CARTO_TF=field (현장 lua 그대로, amhs 만; env 로 정하지 않는다)')
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--report', default=None, help='결과 파일 (기본 <out>/CARTO_LUA)')
    a = ap.parse_args(argv)
    report = a.report or os.path.join(a.out, 'CARTO_LUA')
    lines = []
    try:
        meta = build(a.lua_base, a.out, amhs_dir=a.amhs, pkg_dir=a.pkg_dir, extras=split_extras(a.extra), extra_dir=a.extra_dir,
                     delta_mode=a.delta)
    except (CartoLuaError, OSError) as e:
        os.makedirs(os.path.dirname(os.path.abspath(report)), exist_ok=True)
        with open(report, 'w') as f:
            f.write(f'FAIL 생성 거부: {e}\nRESULT FAIL\n')
        print(f'FAIL 생성 거부: {e}')
        return 2
    lines.append(f"lua_base={meta['lua_base']} basename={meta['basename']} base={meta['base']['path']} base_sha256={meta['base']['sha256']}")
    if meta['delta']:
        lines.append(f"delta={meta['delta']['path']} sha256={meta['delta']['sha256']}")
    if meta.get('delta_mode') == 'none':   # [F29] launch_multi.sh 가 이 줄의 field_* 를 RUN_INFO carto_tf 줄에 (따옴표 뺀 값)
        ft = meta['field_tf']
        lines.append('delta=none (SIM_CARTO_TF=field) ' + ' '.join(f'field_{k}={ft[k].strip(chr(34))}' for k in FIELD_TF_WANT))
    for e in meta['extras']:
        lines.append(f"extra {e['name']}={e['path']} sha256={e['sha256']}")
    lines.append(f"effective_sha256={meta['effective_sha256']} hold={meta['hold']} copied={','.join(meta['copied'])}")
    rc, rec = 0, {}
    if a.check:
        res, rec = check(meta)
        lines += [f'{g} {t}' for g, t in res]
        lines.append(f"libprotobuf={rec.get('libprotobuf', '-')}")
        bad = any(g == 'FAIL' for g, _ in res)
        lines.append('RESULT ' + ('FAIL' if bad else ('WARN' if any(g == 'WARN' for g, _ in res) else 'PASS')))
        rc = 5 if bad else 0
    lines.append('RUNINFO ' + runinfo(meta, rec))
    with open(report, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return rc


if __name__ == '__main__':
    sys.exit(main())
