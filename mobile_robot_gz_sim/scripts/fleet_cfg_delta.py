#!/usr/bin/env python3
"""[11-03 sim-amhs 감사 B3] fleet_decision 설정은 amhs 원본 + 시험용 차이(delta) 로만 만든다.

예전에는 시험용 fleet_decision yaml 이 amhs 전체를 복사한 것이었다. amhs 값이 바뀐 뒤에도 옛 값이 남아
(retreat_max_m 1.0 vs 0.45 등 13 개 값, 25 개 키 누락) 시험이 amhs 기준이 아니게 됐다.

delta 파일 형식 (최상위에 __delta__: true 가 꼭 있어야 한다 — 없으면 옛 전체 사본으로 보고 거부):
    __delta__: true
    __why__: "무엇을 시험하려고 바꾸나"
    __allow_new__: [test_hooks_enable]      # amhs yaml 에 없지만 노드가 선언하는 키 (선택)
    fleet_decision_node:
      ros__parameters:
        v2_enable: true

규칙 (fail-closed, 어기면 ValueError):
  - delta 의 키는 amhs yaml 에 있거나 __allow_new__ 에 있어야 한다 (오타·옛 키 방지).
  - 결과는 amhs yaml 에서 delta 키만 바뀐 것이어야 한다.
"""
import copy
import hashlib
import json

import yaml

NODE = 'fleet_decision_node'


def _params(d):
    return d[NODE]['ros__parameters']


def merge(base, delta):
    """base (amhs yaml dict) + delta → (merged dict, 바뀐 키 목록)."""
    if not isinstance(delta, dict) or delta.get('__delta__') is not True:
        raise ValueError('fleet_config 는 delta 파일이어야 한다 (__delta__: true). '
                         'amhs 전체 사본은 옛 값이 남으므로 받지 않는다 — scripts/fleet_cfg_delta.py 머리말 참고')
    if NODE not in delta or 'ros__parameters' not in delta[NODE]:
        raise ValueError(f'delta 에 {NODE}.ros__parameters 가 없다')
    allow_new = set(delta.get('__allow_new__', []) or [])
    bp = _params(base)
    dp = _params(delta)
    unknown = [k for k in dp if k not in bp and k not in allow_new]
    if unknown:
        raise ValueError(f'amhs fleet_decision.yaml 에 없는 키: {unknown} (오타·옛 키? 새 키면 __allow_new__ 에 적을 것)')
    out = copy.deepcopy(base)
    op = _params(out)
    changed = []
    for k, v in dp.items():
        if isinstance(v, (dict, list)):
            raise ValueError(f'{k}: dict/list 값은 통째로 바뀌므로 받지 않는다')
        if op.get(k, object()) != v:
            changed.append(k)
        op[k] = v
    # 결과 검사: delta 키 밖은 그대로여야 한다
    for k in set(bp) | set(op):
        if k not in dp and bp.get(k) != op.get(k):
            raise ValueError(f'delta 밖 키가 바뀜: {k}')
    return out, changed


def md5_params(d):
    return hashlib.md5(json.dumps(_params(d), sort_keys=True).encode()).hexdigest()[:8]


def build(base_path, delta_path, out_path):
    with open(base_path) as f:
        base = yaml.safe_load(f)
    with open(delta_path) as f:
        delta = yaml.safe_load(f)
    merged, changed = merge(base, delta)
    with open(out_path, 'w') as f:
        yaml.safe_dump(merged, f, sort_keys=False)
    return {'base': base_path, 'base_md5': md5_params(base), 'delta': delta_path, 'why': delta.get('__why__', ''),
            'changed': {k: _params(merged)[k] for k in changed}, 'merged_md5': md5_params(merged), 'out': out_path}
