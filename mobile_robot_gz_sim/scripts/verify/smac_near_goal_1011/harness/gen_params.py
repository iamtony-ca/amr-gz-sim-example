#!/usr/bin/env python3
"""현장 nav2_params.yaml 에서 정적 planner 재현용 params 를 뽑는다 (amhs 파일은 읽기만).

static_nav/static_planner_server : 현장 static_nav 설정 그대로 + GridBased(현장 planner_server 의 것) 를 같은
                                   server 에 추가 -> 같은 static costmap 위에서 두 plugin 을 같이 시험
static_nav/global_costmap        : 현장 static_nav global_costmap 그대로 (static + lane_filter + inflation 0.7)
dyn/planner_server               : 현장 planner_server(GridBased, RecoveryGridBased1, ReverseReedsShepp) +
                                   static/lane_filter/inflation(0.61) 만 남긴 global_costmap (다른 로봇 없음)
usage: gen_params.py <map.yaml> <mask.yaml> <out.yaml>
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import copy
import sys

import yaml

FIELD = _SP.AMHS + '/software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml'


def main():
    map_yaml, mask_yaml, out = sys.argv[1:4]
    # costmap resolution 을 지도 resolution 으로 맞춘다. Smac 은 configure 시점 costmap resolution 으로
    # 회전 반경/analytic 길이를 cell 로 환산하므로, 지도(0.05) 와 param(0.03) 이 다르면
    # (지도가 configure 뒤에 오는 경우) 실효 회전 반경이 0.3 -> 0.5 m 가 된다. 원래 sim 판 대부분은 0.05 로 configure 됐다.
    # 4번째 인자로 강제 가능 (예: 0.03 -> 0.03 configure 상황 재현)
    f = yaml.safe_load(open(FIELD))
    map_res = float(yaml.safe_load(open(map_yaml))['resolution'])
    cres = float(sys.argv[4]) if len(sys.argv) > 4 else map_res
    sp = copy.deepcopy(f['static_nav']['static_planner_server']['ros__parameters'])
    ps = f['planner_server']['ros__parameters']
    sp['planner_plugins'] = ['StaticGridBased', 'GridBased']
    sp['GridBased'] = copy.deepcopy(ps['GridBased'])
    sp['use_sim_time'] = False
    sgc = copy.deepcopy(f['static_nav']['global_costmap']['global_costmap']['ros__parameters'])
    sgc['use_sim_time'] = False
    sgc['resolution'] = cres

    dps = copy.deepcopy(ps)
    keep = ['GridBased', 'RecoveryGridBased1', 'ReverseReedsShepp']
    dps['planner_plugins'] = keep
    for k in list(dps.keys()):
        if isinstance(dps[k], dict) and 'plugin' in dps[k] and k not in keep:
            del dps[k]
    dps['use_sim_time'] = False
    dgc = copy.deepcopy(f['global_costmap']['global_costmap']['ros__parameters'])
    dgc['plugins'] = ['static_layer', 'lane_filter', 'inflation_layer']
    for k in list(dgc.keys()):
        if isinstance(dgc[k], dict) and 'plugin' in dgc[k] and k not in dgc['plugins']:
            del dgc[k]
    dgc['use_sim_time'] = False
    dgc['resolution'] = cres
    dgc['static_layer']['map_topic'] = '/map'  # dyn 네임스페이스에서 /dyn/map 으로 풀리지 않게

    cfi = copy.deepcopy(f['costmap_filter_info_server']['ros__parameters'])
    fms = copy.deepcopy(f['filter_mask_server']['ros__parameters'])
    fms['yaml_filename'] = mask_yaml
    doc = {
        'map_server': {'ros__parameters': {'yaml_filename': map_yaml, 'topic_name': 'map', 'frame_id': 'map',
                                           'use_sim_time': False}},
        'filter_mask_server': {'ros__parameters': fms},
        'costmap_filter_info_server': {'ros__parameters': cfi},
        'lifecycle_manager_maps': {'ros__parameters': {
            'autostart': True, 'use_sim_time': False, 'bond_timeout': 0.0,
            'node_names': ['map_server', 'filter_mask_server', 'costmap_filter_info_server']}},
        'static_nav': {
            'static_planner_server': {'ros__parameters': sp},
            'global_costmap': {'global_costmap': {'ros__parameters': sgc}},
            'lifecycle_manager_static': {'ros__parameters': {
                'autostart': True, 'use_sim_time': False, 'bond_timeout': 0.0,
                'node_names': ['static_planner_server']}},
        },
        'dyn': {
            'planner_server': {'ros__parameters': dps},
            'global_costmap': {'global_costmap': {'ros__parameters': dgc}},
            'lifecycle_manager_dyn': {'ros__parameters': {
                'autostart': True, 'use_sim_time': False, 'bond_timeout': 0.0,
                'node_names': ['planner_server']}},
        },
    }
    yaml.safe_dump(doc, open(out, 'w'), sort_keys=False, allow_unicode=True)
    print('wrote', out)


if __name__ == '__main__':
    main()
