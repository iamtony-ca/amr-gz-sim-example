#!/usr/bin/env python3
"""[11-03 sim-amhs 감사] 판 폴더의 effective_<robot>/ (field_stack 이 실제로 넘긴 설정 사본) 을 amhs 원본과 키 단위로 비교한다.

    python3 audit_effective.py --amhs <amhs> --run <판 폴더 (run_ab 의 D)>  → <D>/AMHS_DEVIATION.txt
분류:
  SIM   = sim 에서 피할 수 없는 대체 (ALLOWED_SIM: nvblox 제거, 장애물 토픽 /scan, amcl.*, map_server 경로, use_sim_time, 로봇 정체성)
  DECL  = SIM_DECLARED_KEYS 에 적힌 의도된 A/B
  OTHER = 그 밖 — amhs 기준 위반 후보. 하나라도 있으면 반환 5.
[S3 11-17] cartographer lua (effective_<robot>/cartographer_effective.lua + .meta.json, carto 판만. AMCL 판은 줄 없음):
  DELTA  = amhs_overrides delta 가 바꾼 현장 키 (lua_base=amhs)
  FROZEN = lua_base=legacy_copy (얼린 sim lua, hold 꺼짐)
  DECL   = extra (win1·hold_off …) 와 hold 의 sim 대표성 주석
  OTHER  = meta 의 base sha ≠ 지금 현장 lua, 삽입 블록을 빼면 현장 lua 와 다름, 블록 ≠ delta + extras
[S9 항목 1] 로봇 등록 (robots.env 의 r<mid>/common_ammr.yaml, my_machine_id·my_type_id 는 뺌) 대 현장 common_ammr_default.yaml, 로봇마다 한 줄:
  DELTA  = default + amhs_overrides/common_ammr/robots_sim.yaml (scripts/common_ammr_sim.py compose) 와 같음. 바뀐 최상위 키 수·요약·site
  DECL   = $SIM_COMMON_AMMR 로 준 파일 (compose 와 다름)
  OTHER  = 둘 다 아님, 또는 compose 실패
[S9 항목 2] carto 판 pointcloud_to_laserscan (SIM_CARTO_P2L, effective_<robot>/carto_p2l.json — launch/carto_p2l.py 가 씀), 로봇마다:
  DECL   = amhs pointcloud_to_laserscan_scan.launch.py include (sha, use_sim_time 만 SetParameter). 그 판의 장애물 토픽 (cm 이면 collision_monitor 소스) 은
           현장 값이라 위 SIM 줄이 저절로 빠진다
  OTHER  = 기록의 launch sha ≠ 지금 amhs launch, 기록의 field_keys 가 effective 에서 현장 값이 아님, 또는 기록 없이 장애물 토픽이 현장 /scan_laserscan
           (만드는 노드가 없다)
[S9 항목 4] Nav2 launch (SIM_NAV2_LAUNCH=amhs, effective_<robot>/nav2_launch.json — launch/nav2_launch.py 가 씀), 로봇마다:
  DECL   = amhs amr_bringup/launch/navigation_launch.py include (sha, use_composition False). 사본만의 controller_server LD_PRELOAD 가 빠진다. 현장 값 키 0
  OTHER  = 기록의 launch sha ≠ 지금 amhs launch, changed_keys 있음, preload ≠ none
[sw68 field 12-01 정리] 옛 SIM_FOOTPRINT 감사 (effective_<robot>/footprint_mode.json·audit_footprint) 는 지움 — 모드가 없다 (마지막 git a109261).
  옛 sw70 판 폴더의 AMHS_DEVIATION 은 그때 쓴 기록 그대로 둔다.
"""
import argparse
import fnmatch
import glob
import os
import sys

import importlib.util
import re

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
def _scripts_dir():
    """[S5 b1] mobile_robot_gz_sim/scripts: SIM_SCRIPTS_DIR → gz 하네스 위치 (verify/harness/multi/../../..) → Isaac 배포본 (WS/harness/multi → WS/src/...)."""
    for c in (os.environ.get('SIM_SCRIPTS_DIR'), os.path.join(HERE, '..', '..', '..'),
              os.path.join(HERE, '..', '..', 'src', 'amr-gz-sim-example', 'mobile_robot_gz_sim', 'scripts')):
        if c and os.path.isfile(os.path.join(c, 'make_sim_params.py')):
            return os.path.normpath(c)
    return os.environ.get('SIM_SCRIPTS_DIR') or os.path.normpath(os.path.join(HERE, '..', '..', '..'))


ALLOWED_SIM = [
    'amcl.*', 'map_server.ros__parameters.yaml_filename',
    '*.use_sim_time',
    '*.nvblox_layer*', 'local_costmap.local_costmap.ros__parameters.plugins',
    'global_costmap.global_costmap.ros__parameters.plugins',
    '*.obstacle_layer.scan_points2.topic', 'collision_monitor.ros__parameters.laser_scan_source.*',
    # 로봇 정체성 (common_ammr 로 다시 씀 — 현장 run_amr_bringup 도 같은 일을 한다)
    '*my_machine_id*', '*my_type_id*', '*robot_ids*', '*self_machine_id*', '*machine_id', '*type_id',
    '*.ROBOT_*',
]


def _msp():
    spec = importlib.util.spec_from_file_location('make_sim_params', os.path.join(_scripts_dir(), 'make_sim_params.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def field_equivalent(src, common_file):
    """현장 launch 와 같은 신원 덮어쓰기 (run_amr_bringup / run_path_validator 의 재귀 치환) 만 적용한 amhs 원본."""
    data = yaml.safe_load(open(src))
    m = _msp()
    m._replace_keys_recursively(data, m._identity_rewrites(common_file))
    return data


def _norm(v):
    """'$(find-pkg-share pkg)/x' 와 설치 절대경로를 같은 것으로 본다."""
    if isinstance(v, str):
        v = re.sub(r'\$\(find-pkg-share ([\w_]+)\)', r'<share:\1>', v)
        v = re.sub(r'/[^ ]*/install/([\w_]+)/share/\1', r'<share:\1>', v)
    return v


def leaves(d, path=()):
    if isinstance(d, dict):
        for k, v in d.items():
            yield from leaves(v, path + (str(k),))
    else:
        yield '.'.join(path), d


def diff(a, b):
    la, lb = dict(leaves(a)), dict(leaves(b))
    out = []
    for k in sorted(set(la) | set(lb)):
        if _norm(la.get(k, '<없음>')) != _norm(lb.get(k, '<없음>')):
            out.append((k, la.get(k, '<없음>'), lb.get(k, '<없음>')))
    return out


def classify(key, declared):
    if any(fnmatch.fnmatch(key, p) for p in ALLOWED_SIM):
        return 'SIM'
    if any(key == d or key.endswith('.' + d) or fnmatch.fnmatch(key, d) for d in declared):
        return 'DECL'
    return 'OTHER'


def _carto_lua():
    sd = _scripts_dir()
    spec = importlib.util.spec_from_file_location('carto_lua', os.path.join(sd, 'carto_lua.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


LUA_EXTRA_WHY = {'win1': 'linear_search_window 1.0 (grid34 주기 구조 오매칭 방지)', 'hold_off': 'stationary_hold.enabled = false (hold 대조 판)'}


def audit_lua(d, amhs):
    """[S3] 한 로봇의 cartographer effective lua 감사 → (줄, OTHER 수). effective 가 없으면 (AMCL 판) 아무것도 안 쓴다."""
    eff_f = os.path.join(d, 'cartographer_effective.lua')
    if not os.path.isfile(eff_f):
        return [], 0
    r = os.path.basename(d)
    meta_f = os.path.join(d, 'cartographer_effective.meta.json')
    if not os.path.isfile(meta_f):
        return [f'OTHER {r}/cartographer_effective.lua: meta 없음 (carto_lua.py 를 거치지 않은 lua)'], 1
    import json
    cl = _carto_lua()
    meta = json.load(open(meta_f))
    eff = open(eff_f).read()
    out, bad = [], 0
    if cl.sha(eff) != meta['effective_sha256']:
        out.append(f"OTHER {r}/cartographer_effective.lua: sha {cl.sha(eff)[:16]} ≠ meta {meta['effective_sha256'][:16]}"); bad += 1
    extras = []
    for e in meta.get('extras') or []:
        t = open(e['path']).read() if os.path.isfile(e['path']) else None
        if t is None or cl.sha(t) != e['sha256']:
            out.append(f"OTHER {r} cartographer extra {e['name']} ({e['path']}) 가 meta sha 와 다르다"); bad += 1
        extras.append((e['name'], e['path'], t or ''))
    lb = meta['lua_base']
    if lb == 'amhs':
        base_f = os.path.join(amhs, cl.FIELD_CONFIG_REL, cl.FIELD_BASENAME)
        base = open(base_f).read() if os.path.isfile(base_f) else ''
        if cl.sha(base) != meta['base']['sha256']:
            out.append(f"OTHER {r} cartographer base sha (meta {meta['base']['sha256'][:16]}) ≠ 지금 현장 lua {cl.sha(base)[:16]} ({base_f})"); bad += 1
        try:
            stripped, _blk = cl.strip_block(eff)
            if stripped != base:
                out.append(f'OTHER {r} cartographer: 삽입 블록을 빼면 현장 lua 와 다르다'); bad += 1
            if meta.get('delta') is None and meta.get('delta_mode') == 'none':
                # [F29 11-23] SIM_CARTO_TF=field: delta 없음 (현장 published_frame/provide_odom_frame 그대로) → DELTA 줄 없이 DECL 한 줄
                if cl.compose('amhs', base, None, extras) != eff:
                    out.append(f'OTHER {r} cartographer: delta=none 인데 삽입 블록 ≠ 표식 + extras'); bad += 1
                for _n, _p, _t in extras:
                    if cl.tf_overrides(_t):
                        out.append(f'OTHER {r} cartographer: delta=none 인데 extra {_n} 가 TF·odom 키를 바꾼다 {cl.tf_overrides(_t)}'); bad += 1
                pf, po = cl.table_value(base, 'published_frame'), cl.table_value(base, 'provide_odom_frame')
                out.append(f"DECL  {r}/cartographer_effective.lua delta=none (SIM_CARTO_TF=field): published_frame={pf} "
                           f"provide_odom_frame={po} = 현장 값; 시뮬레이터 odom TF 끔, /odom child base_link")
            else:
                dm = meta.get('delta') or {}
                dt = open(dm['path']).read() if dm.get('path') and os.path.isfile(dm['path']) else ''
                if cl.sha(dt) != dm.get('sha256'):
                    out.append(f"OTHER {r} cartographer delta ({dm.get('path')}) 가 meta sha 와 다르다"); bad += 1
                if cl.compose('amhs', base, (dm.get('rel', cl.DELTA_REL), dt), extras) != eff:
                    out.append(f'OTHER {r} cartographer: 삽입 블록 ≠ delta + extras'); bad += 1
                for st in cl.check_delta(dt):
                    k, v = [x.strip() for x in st.split('=', 1)]
                    out.append(f"DELTA {r}/cartographer_effective.lua {k}: amhs={cl.table_value(base, k.split('.', 1)[1])} sim={v}")
        except cl.CartoLuaError as e:
            out.append(f'OTHER {r} cartographer: {e}'); bad += 1
    elif lb == 'legacy_copy':
        base = open(meta['base']['path']).read() if os.path.isfile(meta['base']['path']) else ''
        if cl.sha(base) != meta['base']['sha256'] or cl.compose('legacy_copy', base, None, extras) != eff:
            out.append(f"OTHER {r} cartographer legacy_copy: effective ≠ {meta['base']['path']} + extras"); bad += 1
        out.append(f"FROZEN {r}/cartographer_effective.lua lua_base=legacy_copy ({os.path.basename(meta['base']['path'])}, amhs@0e13a9b 사본, hold 꺼짐)")
    else:
        out.append(f'OTHER {r} cartographer lua_base={lb!r}'); bad += 1
    for n, p, _t in extras:
        out.append(f"DECL  {r}/cartographer_effective.lua lua_extra {n} ({LUA_EXTRA_WHY.get(n, os.path.basename(p))})")
    if meta.get('hold') == 'on':
        out.append(f'DECL  {r}/cartographer_effective.lua hold=on: sim odom=truth 라서 정지 속도가 정확히 0 → 현장보다 hold 가 쉽게 걸림')
    return out, bad


def _common_ammr_sim():
    spec = importlib.util.spec_from_file_location('common_ammr_sim', os.path.join(_scripts_dir(), 'common_ammr_sim.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _natkey(s):
    return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', s)]


def audit_common(amhs, commons):
    """[S9 항목 1] 로봇마다 r<mid>/common_ammr.yaml 대 현장 default → (줄, OTHER 수). robots.env 가 없으면 아무것도 안 쓴다."""
    if not commons:
        return [], 0
    cas = _common_ammr_sim()
    cfg = os.path.join(amhs, 'software/ammr_common_config/config')
    base_p = os.path.join(cfg, cas.BASE_NAME)
    if not os.path.isfile(base_p):
        return [f'WARN amhs 원본 없음: {base_p}'], 0
    base_cs = yaml.safe_load(open(base_p))['common_settings']
    try:
        exp, info = cas.compose(cfg)
    except cas.ComposeError as e:
        return [f'OTHER common_ammr compose 실패: {e}'], 1
    site = cas.site_check(exp, cfg)
    env = os.environ.get('SIM_COMMON_AMMR', '').strip()

    def strip(cs):
        return {k: v for k, v in cs.items() if k not in cas.IDENTITY}
    out, bad = [], 0
    for r in sorted(commons, key=_natkey):
        p = commons[r]
        if not os.path.isfile(p):
            out.append(f'FAIL {r}/common_ammr.yaml 없음 ({p})'); bad += 1
            continue
        cs = (yaml.safe_load(open(p)) or {}).get('common_settings') or {}
        n, summ = cas.describe(base_cs, cs)
        if strip(cs) == strip(exp['common_settings']):
            out.append(f"DELTA {r}/common_ammr.yaml robots_sim: base={cas.BASE_NAME} keys={n} ({summ})"
                       f" delta_sha={info['delta_sha'][:16]} base_at_write={'changed' if info['base_changed'] else 'same'} site={site}")
        elif env:
            out.append(f'DECL  {r}/common_ammr.yaml SIM_COMMON_AMMR={env}: base={cas.BASE_NAME} keys={n} ({summ})')
        else:
            out.append(f'OTHER {r}/common_ammr.yaml ≠ default + robots_sim (base 대 keys={n}: {summ})'); bad += 1
    return out, bad


P2L_LAUNCH_REL = 'hardware/sensors/pointcloud_to_laserscan/launch/pointcloud_to_laserscan_scan.launch.py'
SCAN_TOPIC_KEYS = ('global_costmap.global_costmap.ros__parameters.obstacle_layer.scan_points2.topic',
                   'local_costmap.local_costmap.ros__parameters.obstacle_layer.scan_points2.topic')


def audit_p2l(d, amhs, nav_src, common):
    """[S9 항목 2] 한 로봇의 carto_p2l 기록 감사 → (줄, OTHER 수). 기록도 현장 토픽도 없으면 (기본 판) 아무것도 안 쓴다."""
    import hashlib
    import json
    r = os.path.basename(d)
    rec_f = os.path.join(d, 'carto_p2l.json')
    eff_f = os.path.join(d, 'nav2_params_effective.yaml')
    if not os.path.isfile(eff_f) or not os.path.isfile(nav_src):
        return [], 0
    eff = dict(leaves(yaml.safe_load(open(eff_f))))
    if not os.path.isfile(rec_f):
        bad = [k for k in SCAN_TOPIC_KEYS if eff.get(k) == '/scan_laserscan']
        if bad:
            return [f'OTHER {r}/nav2_params_effective.yaml {bad[0]} = /scan_laserscan 인데 carto_p2l.json 이 없다 (pointcloud_to_laserscan 을 띄운 기록 없음)'], 1
        return [], 0
    rec = json.load(open(rec_f))
    out, n = [], 0
    lp = os.path.join(amhs, P2L_LAUNCH_REL)
    now = hashlib.sha256(open(lp, 'rb').read()).hexdigest() if os.path.isfile(lp) else 'missing'
    if rec.get('launch_sha256') != now:
        out.append(f"OTHER {r}/carto_p2l.json launch sha {str(rec.get('launch_sha256'))[:12]} ≠ 지금 amhs {now[:12]} ({lp})"); n += 1
    base = dict(leaves(field_equivalent(nav_src, common)))
    for k in rec.get('field_keys') or []:
        if _norm(eff.get(k, '<없음>')) != _norm(base.get(k, '<없음>')):
            out.append(f"OTHER {r}/carto_p2l.json {k}: 현장 값이어야 하는데 sim={eff.get(k, '<없음>')!r} amhs={base.get(k, '<없음>')!r}"); n += 1
    out.append(f"DECL  {r}/carto_p2l.json pointcloud_to_laserscan = amhs launch include (sha {str(rec.get('launch_sha256'))[:12]}, "
               f"use_sim_time 만 SetParameter) mode={rec.get('mode')} 현장 값 키 {len(rec.get('field_keys') or [])}: {','.join(rec.get('field_keys') or [])}")
    return out, n


def audit_field_include(d):
    """[S9 항목 3] 한 로봇의 field_include 기록 감사 → (줄, OTHER 수). 기록이 없으면 (모드 0, S9 전 판) 아무것도 안 쓴다.
    include 한 amhs launch 의 기록 sha 가 지금 파일과 다르면 OTHER (판 뒤에 현장 launch 가 바뀐 것). 현장 값으로 바뀌는 키는 0 이어야 한다."""
    import hashlib
    import json
    r = os.path.basename(d)
    rec_f = os.path.join(d, 'field_include.json')
    if not os.path.isfile(rec_f):
        return [], 0
    rec = json.load(open(rec_f))
    out, n = [], 0
    inc = rec.get('included') or {}
    for k, v in inc.items():
        p = v.get('launch_realpath') or v.get('launch') or ''
        now = hashlib.sha256(open(p, 'rb').read()).hexdigest() if os.path.isfile(p) else 'missing'
        if v.get('launch_sha256') != now:
            out.append(f"OTHER {r}/field_include.json {k} launch sha {str(v.get('launch_sha256'))[:12]} ≠ 지금 {now[:12]} ({p})"); n += 1
    if rec.get('changed_keys'):
        out.append(f"OTHER {r}/field_include.json changed_keys {rec.get('changed_keys')} (include 는 현장 값 키를 바꾸지 않아야 한다)"); n += 1
    red = rec.get('redeclared') or {}
    out.append(f"DECL  {r}/field_include.json field_include={rec.get('mode')} amhs launch include {len(inc)} ({','.join(inc) or 'none'}), "
               f"use_sim_time 만 SetParameter, 재선언 {len(red)} ({','.join(f'{k}:{v}' for k, v in red.items()) or 'none'}), 현장 값 키 0")
    return out, n


def audit_nav2(d):
    """[S9 항목 4] 한 로봇의 nav2_launch 기록 감사 → (줄, OTHER 수). 기록이 없으면 (copy, 기본) 아무것도 안 쓴다.
    include 한 amhs navigation_launch.py 의 기록 sha 가 지금 파일과 다르면 OTHER. 현장 값으로 바뀌는 params 키는 0 이어야 한다."""
    import hashlib
    import json
    r = os.path.basename(d)
    rec_f = os.path.join(d, 'nav2_launch.json')
    if not os.path.isfile(rec_f):
        return [], 0
    rec = json.load(open(rec_f))
    out, n = [], 0
    p = rec.get('launch_realpath') or rec.get('launch') or ''
    now = hashlib.sha256(open(p, 'rb').read()).hexdigest() if os.path.isfile(p) else 'missing'
    if rec.get('launch_sha256') != now:
        out.append(f"OTHER {r}/nav2_launch.json launch sha {str(rec.get('launch_sha256'))[:12]} ≠ 지금 {now[:12]} ({p})"); n += 1
    if rec.get('changed_keys'):
        out.append(f"OTHER {r}/nav2_launch.json changed_keys {rec.get('changed_keys')} (include 는 현장 값 키를 바꾸지 않아야 한다)"); n += 1
    if rec.get('preload') != 'none':
        out.append(f"OTHER {r}/nav2_launch.json preload={rec.get('preload')!r} (amhs 는 none)"); n += 1
    out.append(f"DECL  {r}/nav2_launch.json nav2_launch={rec.get('mode')} amhs navigation_launch.py include (sha {str(rec.get('launch_sha256'))[:12]}, "
               f"use_composition {(rec.get('launch_args') or {}).get('use_composition')}), 사본만의 것 빠짐: {'; '.join(rec.get('copy_only') or [])}, 현장 값 키 0")
    return out, n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--amhs', required=True)
    ap.add_argument('--run', required=True)
    a = ap.parse_args()
    declared = [x.strip() for x in os.environ.get('SIM_DECLARED_KEYS', '').split(',') if x.strip()]
    sources = {
        'nav2_params_effective.yaml': os.path.join(a.amhs, 'software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml'),
        'fleet_decision_effective.yaml': os.path.join(a.amhs, 'software/multi_agent_behavior/config/fleet_decision.yaml'),
        'path_validator_effective.yaml': os.path.join(a.amhs, 'software/replan_monitor/config/path_validator.params.yaml'),
    }
    lines, n_other = [], 0
    dirs = sorted(glob.glob(os.path.join(a.run, 'effective_*')))
    if not dirs:
        lines.append('FAIL effective_* 폴더가 없다 (SIM_EFFECTIVE_DIR 가 안 넘어감?)')
        n_other += 1
    commons = {}
    env_f = os.path.join(a.run, 'robots.env')
    if os.path.isfile(env_f):
        for ln in open(env_f):
            f = ln.split()
            if len(f) >= 8:
                commons[f[1]] = f[7]
    for d in dirs:
        common = commons.get(os.path.basename(d).replace('effective_', ''))
        dl = list(declared)
        di = os.path.join(d, 'fleet_decision_delta_info.yaml')
        if os.path.isfile(di):      # fleet delta 가 바꾼 키는 의도된 것 (delta 파일 __why__ 에 이유)
            dl += [f'fleet_decision_node.ros__parameters.{k}' for k in (yaml.safe_load(open(di)).get('changed') or {})]
        for name, src in sources.items():
            eff = os.path.join(d, name)
            if not os.path.isfile(eff):
                lines.append(f'FAIL {os.path.basename(d)}/{name} 없음')
                n_other += 1
                continue
            if not os.path.isfile(src):
                lines.append(f'WARN amhs 원본 없음: {src}')
                continue
            base = field_equivalent(src, common) if name != 'fleet_decision_effective.yaml' else yaml.safe_load(open(src))
            for k, va, vb in diff(base, yaml.safe_load(open(eff))):
                c = classify(k, dl)
                n_other += c == 'OTHER'
                lines.append(f'{c:5s} {os.path.basename(d)}/{name} {k}: amhs={va!r} sim={vb!r}')
    for d in dirs:
        ln, no = audit_lua(d, a.amhs)
        lines += ln
        n_other += no
    for d in dirs:   # [S9 항목 2]
        ln, no = audit_p2l(d, a.amhs, sources['nav2_params_effective.yaml'], commons.get(os.path.basename(d).replace('effective_', '')))
        lines += ln
        n_other += no
    for d in dirs:   # [S9 항목 3]
        ln, no = audit_field_include(d)
        lines += ln
        n_other += no
    for d in dirs:   # [S9 항목 4]
        ln, no = audit_nav2(d)
        lines += ln
        n_other += no
    ln, no = audit_common(a.amhs, commons)   # [S9 항목 1]
    lines += ln
    n_other += no
    lines.append(f'RESULT {"FAIL" if n_other else "PASS"} (OTHER {n_other})')
    with open(os.path.join(a.run, 'AMHS_DEVIATION.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(lines[-1])
    sys.exit(5 if n_other else 0)


if __name__ == '__main__':
    main()
