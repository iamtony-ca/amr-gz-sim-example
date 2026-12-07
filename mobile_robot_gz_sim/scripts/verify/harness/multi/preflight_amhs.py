#!/usr/bin/env python3
"""[11-03 sim-amhs 감사] 기동 전 점검 — sim 설정이 amhs 값을 몰래 바꾸면 판을 시작하지 않는다 (fail-closed).

사용자 규칙 (11-03): "테스트를 할때는 항상 amhs 의 코드 기준으로 테스트를 해야돼. 아까처럼 global costmap의
resolution을 0.05로 한다던지 하면 안돼." — grid34 sim 지도가 0.05 라 StaticLayer 가 global costmap (amhs 0.03) 을
0.05 로 바꿨다.

    python3 preflight_amhs.py --amhs <amhs 저장소> --out <판 폴더>/PREFLIGHT   (env 의 MAP, MASK, FLEET_CFG, ... 를 본다)
반환: 0 = 통과, 5 = 실패 (이유는 표준출력과 --out 파일).

점검 (실패):
  1. amhs nav2_params global_costmap · static_nav 해상도가 같은지 (기록용 — 현장에서도 지도가 덮어쓴다)
  2. MAP · MASK 가 비어 있지 않은지, 둘의 해상도 = FIELD_MAP_RES (현장 지도 해상도, 기본 0.05), origin 이 같은지
     [11-03 사용자 확인] 현장 지도 yaml 은 cartographer SLAM 그대로 0.05 다. StaticLayer 가 rolling 아닌 global costmap 을
     지도 해상도로 바꾸므로 (nav2_costmap_2d static_layer.cpp:195-213) 현장 global costmap 은 실제로 0.05 로 돈다.
     sim 도 0.05 지도를 써야 현장과 같다. local costmap (rolling, 0.02) 은 영향 없음.
     (예외: SIM_ALLOW_RES_MISMATCH=1 — 기록된다)
  3. SIM_NAV2_OVERLAY 가 resolution · plugin · plugins 키를 바꾸면 SIM_DECLARED_KEYS 에 적혀 있어야 한다
  4. FLEET_CFG 는 delta 여야 한다 (scripts/fleet_cfg_delta.py 규칙)
  5. BT_XML · POLICY=v2 · LAYER=v2 · SIM_RECOVERY_MPPI/SIM_YIELD_MPPI=sim 은 SIM_DECLARED_KEYS 에 적혀 있어야 한다
  6. ([sw68 field 12-01 정리] 옛 SIM_FOOTPRINT spec 대조는 지움 — 모드가 없다. 번호는 비워 둔다)
경고만:
  - SIM_BT_THROUGH_POSES 가 amhs default_nav_through_poses_bt_xml 과 다름
  - SIM_SAFETY_PLC, SIM_LIDAR_* 등 sim 대체·스위치 (기록)
"""
import argparse
import importlib.util
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
def _scripts_dir():
    """[S5 b1] mobile_robot_gz_sim/scripts: SIM_SCRIPTS_DIR → gz 하네스 위치 (verify/harness/multi/../../..) → Isaac 배포본 (WS/harness/multi → WS/src/...)."""
    for c in (os.environ.get('SIM_SCRIPTS_DIR'), os.path.join(HERE, '..', '..', '..'),
              os.path.join(HERE, '..', '..', 'src', 'amr-gz-sim-example', 'mobile_robot_gz_sim', 'scripts')):
        if c and os.path.isfile(os.path.join(c, 'make_sim_params.py')):
            return os.path.normpath(c)
    return os.environ.get('SIM_SCRIPTS_DIR') or os.path.normpath(os.path.join(HERE, '..', '..', '..'))

FIELD_MAP_RES_DEFAULT = 0.05     # [11-03 사용자] 현장 지도 yaml (cartographer SLAM) 해상도
SWITCH_ENV = ('SIM_', 'PV_', 'YIELD_', 'BEHAVIOR_', 'BT_XML', 'POLICY', 'LAYER', 'DILATION', 'FLEET_CFG', 'MAP',
              'MASK', 'AMCL_MAP', 'WORLD', 'FIELD_MAP_RES')


def _np_path(amhs):
    return os.path.join(amhs, 'software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml')


def _walk(d, path=()):
    if isinstance(d, dict):
        for k, v in d.items():
            yield from _walk(v, path + (str(k),))
    else:
        yield path, d


def check(env, amhs):
    fails, warns, info = [], [], []
    np_ = yaml.safe_load(open(_np_path(amhs)))
    g_res = np_['global_costmap']['global_costmap']['ros__parameters']['resolution']
    s_res = np_['static_nav']['global_costmap']['global_costmap']['ros__parameters']['resolution']
    info.append(f'amhs global_costmap.resolution={g_res} static_nav={s_res}')
    if abs(g_res - s_res) > 1e-9:
        fails.append(f'amhs 안에서 global ({g_res}) 과 static_nav ({s_res}) 해상도가 다르다')
    field_res = float(env.get('FIELD_MAP_RES') or FIELD_MAP_RES_DEFAULT)
    if abs(field_res - g_res) > 1e-9:
        info.append(f'amhs params 의 global_costmap {g_res} 는 현장에서도 지도 해상도 {field_res} 로 바뀐다 (StaticLayer) — 실제 {field_res}')
    allow_res = env.get('SIM_ALLOW_RES_MISMATCH', '') == '1'
    declared = set(x.strip() for x in env.get('SIM_DECLARED_KEYS', '').split(',') if x.strip())

    # 2. 지도
    meta = {}
    for k in ('MAP', 'MASK'):
        p = env.get(k, '').strip()
        if not p:
            fails.append(f'{k} 가 비어 있다 (현장은 keepout filter 를 늘 켠다 — 지도·mask 를 꼭 줄 것)')
            continue
        if not os.path.isfile(p):
            fails.append(f'{k} 파일 없음: {p}')
            continue
        m = yaml.safe_load(open(p))
        meta[k] = m
        info.append(f'{k} {os.path.basename(p)} res={m.get("resolution")} origin={m.get("origin")}')
        if abs(float(m.get('resolution', -1)) - field_res) > 1e-9:
            msg = (f'{k} 해상도 {m.get("resolution")} ≠ 현장 지도 {field_res} — StaticLayer 가 global costmap 을 지도 해상도로 '
                   f'바꾸므로 현장과 다른 costmap 이 된다 (amhs·현장 기준 위반)')
            (warns if allow_res else fails).append(msg + (' [SIM_ALLOW_RES_MISMATCH=1 로 허용됨]' if allow_res else ''))
    if 'MAP' in meta and 'MASK' in meta and meta['MAP'].get('origin') != meta['MASK'].get('origin'):
        fails.append(f'MAP origin {meta["MAP"].get("origin")} ≠ MASK origin {meta["MASK"].get("origin")}')

    # 3. Nav2 overlay
    for ov in [x.strip() for x in env.get('SIM_NAV2_OVERLAY', '').split(',') if x.strip()]:
        if not os.path.isfile(ov):
            fails.append(f'SIM_NAV2_OVERLAY 파일 없음: {ov}')
            continue
        for path, _v in _walk(yaml.safe_load(open(ov)) or {}):
            leaf = path[-1]
            if re.fullmatch(r'resolution|plugin|plugins|footprint|footprint_padding|robot_radius', leaf):
                key = '.'.join(path)
                if key not in declared and leaf not in declared:
                    fails.append(f'overlay {os.path.basename(ov)} 가 {key} 를 바꾼다 — 의도면 SIM_DECLARED_KEYS 에 적을 것')
        info.append(f'overlay {ov}')

    # 4. fleet
    fc = env.get('FLEET_CFG', '').strip()
    if fc:
        spec = importlib.util.spec_from_file_location(
            'fleet_cfg_delta', os.path.join(_scripts_dir(), 'fleet_cfg_delta.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        base = yaml.safe_load(open(os.path.join(amhs, 'software/multi_agent_behavior/config/fleet_decision.yaml')))
        try:
            _m, ch = mod.merge(base, yaml.safe_load(open(fc)))
            info.append(f'FLEET_CFG delta {os.path.basename(fc)} changes={ch}')
        except Exception as e:  # noqa: BLE001
            fails.append(f'FLEET_CFG {fc}: {e}')

    # 5. 숨은 묶음 스위치
    for k, bad in (('BT_XML', None), ('POLICY', 'v2'), ('LAYER', 'v2'), ('SIM_RECOVERY_MPPI', 'sim'), ('SIM_YIELD_MPPI', 'sim')):
        v = env.get(k, '').strip()
        if v and (bad is None or v.lower() == bad) and k not in declared:
            fails.append(f'{k}={v} 는 amhs 와 다른 코드·파라미터 묶음이다 — 의도면 SIM_DECLARED_KEYS 에 {k} 를 적을 것')

    # 경고·기록
    bt = env.get('SIM_BT_THROUGH_POSES', '').strip()
    np_bt = os.path.basename(str(np_['bt_navigator']['ros__parameters'].get('default_nav_through_poses_bt_xml', '')))
    if bt and os.path.basename(bt) != np_bt:
        warns.append(f'SIM_BT_THROUGH_POSES={bt} ≠ amhs 기본 {np_bt}')
    for k in sorted(env):
        if k.startswith(SWITCH_ENV) and env[k] != '':
            info.append(f'env {k}={env[k]}')
    return fails, warns, info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--amhs', required=True)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    fails, warns, info = check(dict(os.environ), a.amhs)
    lines = [f'FAIL {x}' for x in fails] + [f'WARN {x}' for x in warns] + [f'INFO {x}' for x in info]
    lines.append('RESULT ' + ('FAIL' if fails else 'PASS'))
    txt = '\n'.join(lines) + '\n'
    print(txt, end='')
    if a.out:
        with open(a.out, 'w') as f:
            f.write(txt)
    sys.exit(5 if fails else 0)


if __name__ == '__main__':
    main()
