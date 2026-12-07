#!/usr/bin/env python3
"""[S9 항목 1, 11-20] sim 로봇 등록 (common_ammr) = 현장 common_ammr_default.yaml + amhs_overrides/common_ammr/robots_sim.yaml.

예전에는 현장 gitignore 파일 (common_ammr.yaml) 의 사본 config/common_ammr_sim.yaml 을 먼저 읽었다.
이제 사본을 두지 않고 현장 default (git 추적) 에 delta (22 대 목록, 예시 블록 셋 제거) 를 판마다 합친다.
설계: docs/history/exec_s9/S9_DESIGN.md 1장. MANIFEST 항목 common_ammr_robots (kind delta).

    compose(cfg_dir, delta_path)     -> (data, info)   base + delta. 검사가 FAIL 이면 ComposeError
    resolve(common_file=None)        -> (data, info)   common_file → $SIM_COMMON_AMMR → compose. default 로 말없이 떨어지지 않는다
    site_check(data, cfg_dir)        -> 'same' | 'diff:<키 수>' | 'absent'   현장 common_ammr.yaml 과 데이터 대조 (기록만)
    runinfo(info)                    -> 'common_ammr src=… …'  RUN_INFO 한 줄
    describe(base_cs, cs)            -> (키 수, 요약)  base 대 결과의 최상위 키 차이 (my_machine_id·my_type_id 는 뺀다)

쉘:
    python3 -B common_ammr_sim.py                      # RUN_INFO 줄만
    python3 -B common_ammr_sim.py --out F.yaml         # 합친 결과를 F 로 (머리 '# RUNINFO …' 줄 + yaml)
    python3 -B common_ammr_sim.py --cfg-dir <amhs>/software/ammr_common_config/config --delta <yaml>
"""
import argparse
import copy
import hashlib
import os
import re
import sys

import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
# 소스 트리에서도 share/mobile_robot_gz_sim 설치본에서도 scripts/ 와 amhs_overrides/ 는 형제다
DELTA_REL = 'amhs_overrides/common_ammr/robots_sim.yaml'
DEFAULT_DELTA = os.path.join(os.path.dirname(_HERE), DELTA_REL)
BASE_NAME = 'common_ammr_default.yaml'
SITE_NAME = 'common_ammr.yaml'
IDENTITY = ('my_machine_id', 'my_type_id')   # gen_robot_cfg.py 가 로봇마다 바꾸는 키 (현장도 로봇마다 다름)


class ComposeError(ValueError):
    pass


def sha256_bytes(b):
    return hashlib.sha256(b).hexdigest()


def sha256_file(p):
    with open(p, 'rb') as f:
        return sha256_bytes(f.read())


def dump(data):
    """판·sha 에 쓰는 글자꼴 하나 (gen_robot_cfg 와 같은 safe_dump 인자)."""
    return yaml.safe_dump(data, default_flow_style=False, allow_unicode=True, sort_keys=False)


def default_cfg_dir():
    """ammr_common_config/config (ament). ament 가 없으면 ros2 pkg prefix."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('ammr_common_config'), 'config')
    except Exception:   # noqa: BLE001 — ament 없는 셸
        import subprocess
        r = subprocess.run(['ros2', 'pkg', 'prefix', '--share', 'ammr_common_config'],
                           capture_output=True, text=True)
        if r.returncode or not r.stdout.strip():
            raise ComposeError('ammr_common_config share 를 못 찾는다 (ROS 환경? --cfg-dir 를 준다)')
        return os.path.join(r.stdout.strip(), 'config')


def _warn(msg):
    print(f'[common_ammr_sim] {msg}', file=sys.stderr)


def compose(cfg_dir=None, delta_path=None):
    """base (현장 default) + delta → ({'common_settings': …}, info). 검사 FAIL 이면 ComposeError."""
    cfg_dir = cfg_dir or default_cfg_dir()
    delta_path = delta_path or DEFAULT_DELTA
    with open(delta_path, 'rb') as f:
        dbytes = f.read()
    d = yaml.safe_load(dbytes)
    if not isinstance(d, dict) or d.get('schema') != 1:
        raise ComposeError(f'delta schema 1 이 아니다: {delta_path}')
    base_rel = str(d.get('base', ''))
    if os.path.basename(base_rel) != BASE_NAME:
        raise ComposeError(f'delta base 가 {BASE_NAME} 가 아니다: {base_rel!r}')
    base_p = os.path.join(cfg_dir, BASE_NAME)
    if not os.path.isfile(base_p):
        raise ComposeError(f'base 없음: {base_p}')
    base_sha = sha256_file(base_p)
    base_changed = bool(d.get('base_sha256_at_write')) and d['base_sha256_at_write'] != base_sha
    if base_changed:   # MANIFEST on_upstream_change: WARN (delta 가 따라간다 — 이 설계의 목적)
        _warn(f'WARN base sha 가 delta 를 쓸 때와 다르다: {base_sha[:16]} (적힌 값 {str(d["base_sha256_at_write"])[:16]})')
    with open(base_p) as f:
        base = yaml.safe_load(f)
    if not isinstance(base, dict) or not isinstance(base.get('common_settings'), dict):
        raise ComposeError(f'base 에 common_settings 가 없다: {base_p}')
    bcs = base['common_settings']
    cs = copy.deepcopy(bcs)
    for k in d.get('remove') or []:
        if k not in cs:
            _warn(f'WARN remove 대상이 base 에 없다: {k}')
            continue
        cs.pop(k)
    rb = d.get('robots') or {}
    try:
        lo, hi = (int(x) for x in rb['machine_ids'])
        tmpl = dict(rb['template'])
        name_fmt = str(rb['name'])
    except (KeyError, TypeError, ValueError) as e:
        raise ComposeError(f'delta robots 형식 오류 ({e}): {delta_path}')
    if 'type_id' not in tmpl or 'machine_id' in tmpl or lo < 1 or hi < lo:
        raise ComposeError(f'delta robots: template 에 type_id 필요·machine_id 금지, 1 <= lo <= hi ({lo}, {hi})')
    names = []
    for n in range(lo, hi + 1):
        nm = name_fmt.format(n=n)
        blk = {'type_id': tmpl['type_id'], 'machine_id': n}
        blk.update({k: v for k, v in tmpl.items() if k != 'type_id'})
        if nm in cs and cs[nm] != blk:
            _warn(f'INFO base 블록을 덮어씀 {nm}: {cs[nm]} → {blk}')
        cs[nm] = blk
        names.append(nm)
    for k in IDENTITY:
        if k not in cs:
            raise ComposeError(f'base 에 {k} 가 없다')
    # 순서: my_* → robot_ids → 블록 (robot_ids 순서). 현장 파일 순서와 같다
    out = {'my_machine_id': cs['my_machine_id'], 'my_type_id': cs['my_type_id'], 'robot_ids': names}
    for nm in names:
        out[nm] = cs[nm]
    check(out, extra=[k for k in cs if k not in out])
    data = {'common_settings': out}
    n_keys, summary = describe(bcs, out)
    info = {'src': 'compose', 'base_path': base_p, 'base_sha': base_sha, 'base_changed': base_changed,
            'delta_path': delta_path, 'delta_sha': sha256_bytes(dbytes),
            'out_sha': sha256_bytes(dump(data).encode()), 'keys': n_keys, 'summary': summary}
    return data, info


def check(cs, extra=()):
    """fail-closed 검사: machine_id 중복 0, robot_ids 의 모든 이름에 블록, 남는 키 0, my_machine_id 가 목록 안."""
    if extra:
        raise ComposeError(f'남는 키 (robot_ids 밖 블록): {list(extra)}')
    ids = cs.get('robot_ids')
    if not isinstance(ids, list) or not ids:
        raise ComposeError('robot_ids 가 비었다')
    missing = [n for n in ids if not isinstance(cs.get(n), dict)]
    if missing:
        raise ComposeError(f'robot_ids 의 블록 없음: {missing}')
    seen = {}
    for n in ids:
        mid = cs[n].get('machine_id')
        if mid in seen:
            raise ComposeError(f'machine_id {mid} 중복: {seen[mid]}, {n}')
        seen[mid] = n
    if cs.get('my_machine_id') not in seen:
        raise ComposeError(f'my_machine_id {cs.get("my_machine_id")} 가 robot_ids 의 machine_id 에 없다')


def _ranges(names):
    """['P7','P8','P9','x'] → 'P7..9,x' (같은 접두 + 연속 숫자 셋 이상만 묶는다)."""
    out, run = [], []

    def flush():
        if len(run) >= 3:
            out.append(f'{run[0][0]}{run[0][2]}..{run[-1][2]}')
        else:
            out.extend(f'{p}{raw}' for p, _n, raw in run)
        run.clear()
    for nm in names:
        m = re.fullmatch(r'(.*?)(\d+)', nm)
        if m and run and run[-1][0] == m.group(1) and run[-1][1] + 1 == int(m.group(2)):
            run.append((m.group(1), int(m.group(2)), m.group(2)))
            continue
        flush()
        if m:
            run.append((m.group(1), int(m.group(2)), m.group(2)))
        else:
            out.append(nm)
    flush()
    return ','.join(out)


def describe(base_cs, cs):
    """base 대 결과의 최상위 키 차이 (IDENTITY 는 뺀다) → (키 수, 'robot_ids 11→22, +…, -…, ~…')."""
    keys = [k for k in list(base_cs) + [k for k in cs if k not in base_cs]
            if k not in IDENTITY and base_cs.get(k) != cs.get(k)]
    add = [k for k in keys if k not in base_cs and k != 'robot_ids']
    rem = [k for k in keys if k not in cs and k != 'robot_ids']
    chg = [k for k in keys if k in base_cs and k in cs and k != 'robot_ids']
    parts = []
    if 'robot_ids' in keys:
        parts.append(f"robot_ids {len(base_cs.get('robot_ids') or [])}→{len(cs.get('robot_ids') or [])}")
    if add:
        parts.append(f'+{_ranges(sorted(add, key=_natkey))}')
    if rem:
        parts.append(f'-{_ranges(sorted(rem, key=_natkey))}')
    if chg:
        parts.append(f'~{_ranges(sorted(chg, key=_natkey))}')
    return len(keys), ', '.join(parts) or 'none'


def _natkey(s):
    return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', s)]


def site_check(data, cfg_dir=None):
    """현장 common_ammr.yaml (gitignore, PC 마다 다름) 과 데이터 대조 — 기록만."""
    try:
        cfg_dir = cfg_dir or default_cfg_dir()
    except ComposeError:
        return 'absent'
    p = os.path.join(cfg_dir, SITE_NAME)
    if not os.path.isfile(p):
        return 'absent'
    try:
        with open(p) as f:
            site = (yaml.safe_load(f) or {}).get('common_settings') or {}
    except yaml.YAMLError:
        return 'diff:unreadable'
    cs = data['common_settings']
    n = sum(1 for k in set(site) | set(cs) if site.get(k) != cs.get(k))
    return 'same' if n == 0 else f'diff:{n}'


def resolve(common_file=None, cfg_dir=None, delta_path=None):
    """common_file → $SIM_COMMON_AMMR → compose. 주어진 파일이 없으면 ComposeError (예전: default 로 말없이 떨어짐)."""
    for src, p in (('file', common_file), ('env', os.environ.get('SIM_COMMON_AMMR', '').strip())):
        if not p:
            continue
        if not os.path.isfile(p):
            raise ComposeError(f'common_ammr 파일 없음 ({src}): {p}')
        with open(p, 'rb') as f:
            b = f.read()
        data = yaml.safe_load(b)
        if not isinstance(data, dict) or not isinstance(data.get('common_settings'), dict):
            raise ComposeError(f'common_settings 가 없다 ({src}): {p}')
        return data, {'src': src, 'path': p, 'sha': sha256_bytes(b),
                      'out_sha': sha256_bytes(dump(data).encode())}
    return compose(cfg_dir, delta_path)


def common_settings(common_file=None, **kw):
    """field_stack._common_settings·make_sim_params._identity_rewrites 가 쓰는 dict."""
    return resolve(common_file, **kw)[0]['common_settings']


def runinfo(info, site):
    """RUN_INFO 한 줄 (S9 기준 '현장 값으로 바뀐 것이 명시됨'). 값에 공백 없음 (compare_runs 가 key=value 로 쪼갠다)."""
    if info['src'] == 'compose':
        return (f"common_ammr src=compose base={os.path.basename(info['base_path'])} base_sha={info['base_sha'][:16]}"
                f" base_at_write={'changed' if info['base_changed'] else 'same'}"
                f" delta={DELTA_REL} delta_sha={info['delta_sha'][:16]} out_sha={info['out_sha'][:16]}"
                f" site={site} keys={info['keys']}")
    return (f"common_ammr src={info['src']} path={info['path']} sha={info['sha'][:16]}"
            f" out_sha={info['out_sha'][:16]} site={site}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--cfg-dir', help='ammr_common_config/config (기본: ament share)')
    ap.add_argument('--delta', help=f'delta yaml (기본: {DELTA_REL})')
    ap.add_argument('--common-file', help='이 파일을 쓴다 (resolve 첫째)')
    ap.add_argument('--out', help='합친 결과 yaml (머리 # RUNINFO 줄)')
    a = ap.parse_args(argv)
    try:
        data, info = resolve(a.common_file, a.cfg_dir, a.delta)
    except ComposeError as e:
        print(f'[common_ammr_sim] FAIL {e}', file=sys.stderr)
        return 2
    line = runinfo(info, site_check(data, a.cfg_dir))
    if a.out:
        with open(a.out, 'w') as f:
            f.write(f'# RUNINFO {line}\n')
            if info['src'] == 'compose':
                f.write(f"# summary {info['summary']}\n")
            f.write(dump(data))
    print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
