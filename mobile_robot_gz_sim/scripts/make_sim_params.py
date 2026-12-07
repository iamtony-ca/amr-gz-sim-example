#!/usr/bin/env python3
"""make_sim_params.py — 현장 Nav2 params + 신원 덮어쓰기 + sim 오버레이 -> 임시 params 파일.

sim 은 Nav2 params 사본을 두지 않는다. 언제나 현장 원본
(`$(find-pkg-share amr_bringup)/params/nav2_params.yaml`) 을 읽고,
오버레이에 적힌 차이만 메모리에서 덮어쓴 임시 파일을 만들어 launch 에 넘긴다.
현장 params 가 바뀌면 sim 은 자동으로 따라간다.

[중요] 현장은 `amr_bringup/launch/run_amr_bringup.launch.py` 가 nav2_params.yaml 을
그대로 쓰지 않는다. `ammr_common_config/config/common_ammr.yaml` 을 읽어
`self_machine_id` / `self_type_id` / `robot_ids` / 로봇별 블록을 **재귀적으로 덮어쓴 뒤**
임시 파일을 만들어 bringup 에 넘긴다. sim 도 같은 덮어쓰기를 해야 한다.

이걸 빠뜨리면 nav2_params.yaml 에 적힌 값(`self_machine_id: 1`)이 그대로 남아,
common_ammr.yaml 의 `my_machine_id: 2` 와 어긋난다. 그 상태에서는 agent_layer 의
`isSelf()` 가 1번 로봇을 자기 자신으로 판정해 **통째로 건너뛰므로**, 다중로봇 조정이
sim 에서 아예 동작하지 않는다 (costmap 에 이웃이 하나도 칠해지지 않는다).

sim 은 두 트랙으로 돌린다:
    cartographer  현장과 동일한 pure-localization
                  현장 nav2_params.yaml + params/sim_overlay.yaml (+ _scan + _cm, S9 항목 2 에서 뗀 것)
    amcl          sim 전용 비교/디버깅용
                  위에 params/sim_overlay_amcl.yaml 을 하나 더 얹는다

launch 파일에서:
    mod = ...  # importlib 로 이 파일 로드
    tmp = mod.write_temp(localization='cartographer')

쉘에서:
    python3 make_sim_params.py                        # cartographer 트랙
    python3 make_sim_params.py --localization amcl
    python3 make_sim_params.py --source A.yaml --out B.yaml
"""

import argparse
import copy
import os
import sys
import tempfile

import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
# 소스 트리에서도, share/mobile_robot_gz_sim 아래 설치본에서도 scripts/ 와 params/ 는
# 형제 디렉터리다.
_PARAMS_DIR = os.path.join(os.path.dirname(_HERE), 'params')
DEFAULT_OVERLAY = os.path.join(_PARAMS_DIR, 'sim_overlay.yaml')
# [S9 항목 2] sim_overlay.yaml [2] (센서 토픽 치환) 를 둘로 뗐다 (값 그대로). 순서 sim_overlay → scan → cm (→ amcl) 의
#   병합 결과는 예전 한 파일일 때와 바이트 같다 (키가 겹치지 않는다).
SCAN_OVERLAY = os.path.join(_PARAMS_DIR, 'sim_overlay_scan.yaml')   # 두 costmap obstacle_layer.scan_points2.topic → /scan
CM_OVERLAY = os.path.join(_PARAMS_DIR, 'sim_overlay_cm.yaml')       # collision_monitor laser_scan_source → scan /scan
AMCL_OVERLAY = os.path.join(_PARAMS_DIR, 'sim_overlay_amcl.yaml')
LOCALIZATIONS = ('cartographer', 'amcl')
P2L_MODES = ('', '1', 'cm')   # [S9 항목 2] SIM_CARTO_P2L / launch carto_p2l (launch/carto_p2l.py 와 같은 값)


def overlays_for(localization='cartographer', p2l=''):
    """트랙에 맞는 오버레이 파일 목록 (적용 순서대로).

    p2l: [S9 항목 2] '' (기본, 예전 그대로) | '1' (scan 오버레이를 뺀다 — 장애물 토픽 = 현장 /scan_laserscan) |
         'cm' (scan·cm 둘 다 뺀다 — collision_monitor 소스도 현장 값). cartographer 트랙에서만 (그 밖은 ValueError).
    """
    if localization not in LOCALIZATIONS:
        raise ValueError(
            f'localization 은 {LOCALIZATIONS} 중 하나여야 한다: {localization!r}')
    p2l = (p2l or '').strip().lower()
    if p2l not in P2L_MODES:
        raise ValueError(f'p2l 은 {P2L_MODES} 중 하나여야 한다: {p2l!r}')
    if p2l and localization != 'cartographer':
        raise ValueError(f'p2l={p2l!r} 는 cartographer 트랙에서만 (지금 {localization!r})')
    overlays = [DEFAULT_OVERLAY]
    if not p2l:
        overlays.append(SCAN_OVERLAY)
    if p2l != 'cm':
        overlays.append(CM_OVERLAY)
    if localization == 'amcl':
        overlays.append(AMCL_OVERLAY)
    return overlays


def default_source():
    """현장 nav2_params.yaml 의 경로 (ament 경유 - 디렉터리 구조에 무관)."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(
        get_package_share_directory('amr_bringup'), 'params', 'nav2_params.yaml')


def _identity_rewrites(common_file=None):
    """현장 run_amr_bringup.launch.py 의 fleet_rewrites 와 같은 내용.

    common_file: [복수대] 로봇별 common_ammr.yaml 경로. None 이면 $SIM_COMMON_AMMR → 현장 default + delta (S9).
    """
    # [S9 항목 1] common_file → $SIM_COMMON_AMMR → 현장 common_ammr_default.yaml + amhs_overrides/common_ammr/robots_sim.yaml
    #   (scripts/common_ammr_sim.py). 예전 sim 사본 config/common_ammr_sim.yaml·default 로 말없이 떨어지는 길은 없앴다.
    import importlib.util
    spec = importlib.util.spec_from_file_location('common_ammr_sim', os.path.join(_HERE, 'common_ammr_sim.py'))
    cas = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cas)
    common = cas.common_settings(common_file or None)

    rewrites = {
        'self_machine_id': common['my_machine_id'],
        'self_type_id': common['my_type_id'],
        'robot_ids': common['robot_ids'],
    }
    for bot_id in common.get('robot_ids', []):
        if bot_id in common:
            rewrites[bot_id] = common[bot_id]
    return rewrites


def _replace_keys_recursively(data, rewrites):
    """현장 run_amr_bringup.launch.py 의 동명 함수와 동일한 동작."""
    if isinstance(data, dict):
        for k, v in data.items():
            if k in rewrites and rewrites[k] is not None:
                data[k] = copy.deepcopy(rewrites[k])
            elif isinstance(v, dict):
                _replace_keys_recursively(v, rewrites)
        # [FIX CFG-1] 위 루프는 params 에 **이미 있는** 키만 덮어쓴다. 그래서
        # common_ammr.yaml 에 로봇을 추가해도 params 에 자리(블록)가 없는 로봇은
        # 빠졌다 (22대 등록 → 6대만 반영, 나머지는 machine_id 0). robot_ids 를 가진
        # 노드 아래에는 목록의 모든 로봇 블록을 보장해서 common_ammr.yaml 이 실제로
        # 단일 소스가 되게 한다. params 파일의 기존 블록은 죽은 기본값으로 남는다.
        if 'robot_ids' in data:
            for bot_id in rewrites.get('robot_ids') or []:
                if bot_id in rewrites and rewrites[bot_id] is not None:
                    data[bot_id] = copy.deepcopy(rewrites[bot_id])


def _deep_merge(base, over):
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_merge(base[key], value)
        else:
            base[key] = value


def _strip_plugins(node, names):
    """plugins 리스트에서 name 을 빼고 그 레이어의 설정 블록도 지운다 (재귀)."""
    if not isinstance(node, dict):
        return
    plugins = node.get('plugins')
    if isinstance(plugins, list):
        dropped = [n for n in names if n in plugins]
        if dropped:
            node['plugins'] = [p for p in plugins if p not in names]
            for name in dropped:
                node.pop(name, None)
    for value in list(node.values()):
        _strip_plugins(value, names)


def build(source=None, overlays=None, localization='cartographer',
          common_file=None, extra_overrides=None, p2l=''):
    """병합 결과를 dict 로 돌려준다.

    common_file    : [복수대] 로봇별 common_ammr.yaml (None 이면 현장 기본)
    extra_overrides: [복수대] 오버레이 뒤에 한 번 더 deep-merge 할 dict
                     (예: amcl 초기 자세를 스폰 위치에 맞출 때)
    """
    source = source or default_source()
    overlays = overlays or overlays_for(localization, p2l)

    with open(source) as f:
        data = yaml.safe_load(f)
    if data is None:
        raise ValueError(f'params 파일이 비어있다: {source}')

    # 현장 bringup 과 동일한 신원 덮어쓰기를 먼저 적용한다 (오버레이보다 앞).
    # 오버레이가 이 값을 다시 바꾸고 싶으면 그럴 수 있게 순서를 이렇게 둔다.
    try:
        _replace_keys_recursively(data, _identity_rewrites(common_file))
    except Exception as exc:                                   # noqa: BLE001
        print(f'[make_sim_params] 경고: 신원 덮어쓰기 실패 ({exc}). '
              f'nav2_params.yaml 의 값이 그대로 쓰인다.', file=sys.stderr)

    for overlay in overlays:
        with open(overlay) as f:
            ov = yaml.safe_load(f) or {}
        removed = ov.get('remove_costmap_plugins') or []
        if removed:
            _strip_plugins(data, removed)
        _deep_merge(data, ov.get('overrides') or {})
    if extra_overrides:
        _deep_merge(data, extra_overrides)
    return data


def write_temp(source=None, overlays=None, localization='cartographer',
               common_file=None, extra_overrides=None, p2l=''):
    """병합 결과를 임시 파일에 쓰고 그 경로를 돌려준다."""
    data = build(source, overlays, localization, common_file, extra_overrides, p2l)
    tmp = tempfile.NamedTemporaryFile(
        mode='w', delete=False, prefix='nav2_params_sim_', suffix='.yaml')
    yaml.dump(data, tmp, default_flow_style=False)
    tmp.close()
    return tmp.name


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source', default=None,
                    help='소스 params (기본: 현장 amr_bringup/params/nav2_params.yaml)')
    ap.add_argument('--localization', default='cartographer',
                    choices=list(LOCALIZATIONS),
                    help='sim 트랙 선택 (기본: cartographer = 현장과 동일)')
    ap.add_argument('--overlay', action='append', default=None,
                    help='오버레이를 직접 지정 (반복 가능). 주면 --localization 무시.')
    ap.add_argument('--carto-p2l', default='', choices=list(P2L_MODES),
                    help='[S9 항목 2] 1 = scan 오버레이 뺌, cm = scan·cm 뺌 (cartographer 만)')
    ap.add_argument('--out', default=None,
                    help='출력 파일 (기본: 임시 파일)')
    args = ap.parse_args(argv)

    try:
        data = build(args.source, args.overlay, args.localization, p2l=args.carto_p2l)
    except Exception as exc:                                   # noqa: BLE001
        print(f'[make_sim_params] 실패: {exc}', file=sys.stderr)
        return 1

    if args.out:
        with open(args.out, 'w') as f:
            yaml.dump(data, f, default_flow_style=False)
        out = args.out
    else:
        tmp = tempfile.NamedTemporaryFile(
            mode='w', delete=False, prefix='nav2_params_sim_', suffix='.yaml')
        yaml.dump(data, tmp, default_flow_style=False)
        tmp.close()
        out = tmp.name

    print(out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
