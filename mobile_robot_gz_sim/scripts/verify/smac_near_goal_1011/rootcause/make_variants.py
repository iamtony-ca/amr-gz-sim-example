#!/usr/bin/env python3
"""GridBased 파라미터를 하나씩 바꾼 params yaml 들을 만든다 (원본: ../params/sweep_params.yaml, amhs 불변).

- planner_server.planner_plugins 는 [GridBased] 하나만 남긴다 (기동 시간 단축. 다른 plugin 은 다른 .so 라
  GridBased 의 static 상태와 무관 — README 3절 (2) 참고).
- global_costmap resolution 은 인자로 (지도 해상도와 맞춤 = 현장 상태, 0.03 고정 = sim 불일치 상태).
- 변형마다 별도 planner_server 프로세스로 띄운다 (ros2 param set 은 A* 재생성 효과가 섞여 쓰지 않음).
사용: python3 make_variants.py <res> [<res> ...]  -> params/v_<name>_res<res>.yaml
"""
import copy
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', 'params', 'sweep_params.yaml')

# name: {param: value}  (한 번에 한 가지만; maxit 은 iteration·시간 상한 한 묶음)
VARIANTS = {
    'base': {},
    'tol0.1': {'tolerance': 0.1},
    'tol0.25': {'tolerance': 0.25},
    'bins72': {'angle_quantization_bins': 72},
    'interp': {'allow_primitive_interpolation': True},
    'rs': {'motion_model_for_search': 'REEDS_SHEPP'},
    'approach10k': {'max_on_approach_iterations': 10000},
    'aeratio3.5': {'analytic_expansion_ratio': 3.5},
    'aelen3': {'analytic_expansion_max_length': 3.0},
    'costpen2.0': {'cost_penalty': 2.0},
    'nsp1.2': {'non_straight_penalty': 1.2},
    'r0.25': {'minimum_turning_radius': 0.25},
    'r0.2': {'minimum_turning_radius': 0.2},
    'r0.18': {'minimum_turning_radius': 0.18},
    'unknownF': {'allow_unknown': False},
    'maxit3e6': {'max_iterations': 3000000, 'max_planning_time': 10.0},
    'dsheurF': {'downsample_obstacle_heuristic': False},
    # 후속(10-11): RS 부작용(후진 경로) 을 reverse_penalty 로 줄일 수 있는지 — 두 값 변경
    'rs_rp5': {'motion_model_for_search': 'REEDS_SHEPP', 'reverse_penalty': 5.0},
    'rs_rp10': {'motion_model_for_search': 'REEDS_SHEPP', 'reverse_penalty': 10.0},
    'stock': {'plugin': 'nav2_smac_planner::SmacPlannerHybrid'},
}


def main():
    src = yaml.safe_load(open(SRC))
    outd = os.path.join(HERE, 'params')
    os.makedirs(outd, exist_ok=True)
    for res in sys.argv[1:] or ['0.03']:
        for name, ch in VARIANTS.items():
            d = copy.deepcopy(src)
            ps = d['planner_server']['ros__parameters']
            ps['planner_plugins'] = ['GridBased']
            for k in list(ps.keys()):
                if isinstance(ps[k], dict) and 'plugin' in ps[k] and k != 'GridBased':
                    del ps[k]
            for k, v in ch.items():
                assert k in ps['GridBased'], k
                ps['GridBased'][k] = v
            d['global_costmap']['global_costmap']['ros__parameters']['resolution'] = float(res)
            for ns in ('static_nav', 'oracle_dubin', 'oracle_rs'):
                d.pop(ns, None)
            out = os.path.join(outd, f'v_{name}_res{res}.yaml')
            with open(out, 'w') as f:
                yaml.safe_dump(d, f, sort_keys=False, allow_unicode=True)
    print('variants:', ' '.join(VARIANTS))


if __name__ == '__main__':
    main()
