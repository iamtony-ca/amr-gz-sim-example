#!/usr/bin/env python3
"""현장 GridBased 설정의 변형들을 각각 별도 planner_server 로 띄우는 params (원인 확인용).

같은 클래스 plugin 을 한 프로세스에 여러 개 올리면 NodeHybrid 의 static motion_table 을 공유하므로
변형마다 프로세스를 따로 쓴다. costmap 은 현장 static_nav 것(static + lane_filter + inflation 0.7) 또는
현장 global costmap 의 static/lane_filter/inflation(0.61) 중 선택.
usage: gen_variants.py <map.yaml> <mask.yaml> <out.yaml> <static|dyn>
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import copy, sys, yaml
FIELD = _SP.AMHS + '/software/navigation/amr_navigation2/amr_bringup/params/nav2_params.yaml'
VARIANTS = {
    'v_base': {},
    'v_rs': {'motion_model_for_search': 'REEDS_SHEPP'},
    'v_bidir': {'goal_heading_mode': 'BIDIRECTIONAL'},
    'v_alldir': {'goal_heading_mode': 'ALL_DIRECTION'},
    'v_r015': {'minimum_turning_radius': 0.15},
    'v_interp': {'allow_primitive_interpolation': True},
}
def main():
    map_yaml, mask_yaml, out, cm = sys.argv[1:5]
    f = yaml.safe_load(open(FIELD))
    res = float(yaml.safe_load(open(map_yaml))['resolution'])
    gb = f['planner_server']['ros__parameters']['GridBased']
    if cm == 'static':
        gc = copy.deepcopy(f['static_nav']['global_costmap']['global_costmap']['ros__parameters'])
    else:
        gc = copy.deepcopy(f['global_costmap']['global_costmap']['ros__parameters'])
        gc['plugins'] = ['static_layer', 'lane_filter', 'inflation_layer']
        for k in list(gc.keys()):
            if isinstance(gc[k], dict) and 'plugin' in gc[k] and k not in gc['plugins']:
                del gc[k]
    gc['resolution'] = res
    gc['use_sim_time'] = False
    gc['static_layer']['map_topic'] = '/map'
    fms = copy.deepcopy(f['filter_mask_server']['ros__parameters']); fms['yaml_filename'] = mask_yaml
    doc = {
        'map_server': {'ros__parameters': {'yaml_filename': map_yaml, 'topic_name': 'map', 'frame_id': 'map', 'use_sim_time': False}},
        'filter_mask_server': {'ros__parameters': fms},
        'costmap_filter_info_server': {'ros__parameters': copy.deepcopy(f['costmap_filter_info_server']['ros__parameters'])},
        'lifecycle_manager_maps': {'ros__parameters': {'autostart': True, 'use_sim_time': False, 'bond_timeout': 0.0,
                                   'node_names': ['map_server', 'filter_mask_server', 'costmap_filter_info_server']}},
    }
    for ns, mod in VARIANTS.items():
        p = copy.deepcopy(gb); p.update(mod)
        doc[ns] = {
            'planner_server': {'ros__parameters': {'use_sim_time': False, 'expected_planner_frequency': 20.0,
                                                    'costmap_update_timeout': 3.0,
                                                    'planner_plugins': ['GridBased'], 'GridBased': p}},
            'global_costmap': {'global_costmap': {'ros__parameters': copy.deepcopy(gc)}},
            'lifecycle_manager_v': {'ros__parameters': {'autostart': True, 'use_sim_time': False, 'bond_timeout': 0.0,
                                                        'node_names': ['planner_server']}},
        }
    yaml.safe_dump(doc, open(out, 'w'), sort_keys=False, allow_unicode=True)
    print(' '.join(VARIANTS))
if __name__ == '__main__':
    main()
