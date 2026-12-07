#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[복수대] 로봇별 설정 파일을 만든다.

로봇 i 마다
  <out>/r<mid>/common_ammr.yaml   로봇 등록 (S9: 현장 default + delta, common_ammr_sim.py) 에서 my_machine_id 만 바꾼 사본
  <out>/common_ammr_composed.yaml 합친 로봇 등록 (머리 # RUNINFO 줄)
  <out>/r<mid>/winros_bridge.yaml 포트만 바꾼 사본 (winros_bridge 는 INADDR_ANY:포트 에
                                  bind 하므로 같은 호스트에서 로봇마다 포트가 달라야 한다)
  <out>/robots.json               기동 스크립트와 릴레이 관제가 읽는 목록

사용법:
  python3 gen_robot_cfg.py --out <dir> \
      --robot 2:-4.0:2.0:3.14159 --robot 1:-11.0:2.0:0.0
  (--robot MID:X:Y:YAW,  포트는 5001 + 10*(순번), 도메인은 43 + 순번, gz 접두사 /r<mid>)
"""
import argparse
import json
import os
import subprocess
import sys

import yaml


def share(pkg):
    return subprocess.run(['ros2', 'pkg', 'prefix', '--share', pkg],
                          capture_output=True, text=True, check=True).stdout.strip()


def _common_ammr_sim():
    """[S9 항목 1] mobile_robot_gz_sim/scripts/common_ammr_sim.py: SIM_SCRIPTS_DIR → 이 하네스 위치 (verify/harness/multi/../../..) → share."""
    import importlib.util
    here = os.path.dirname(os.path.abspath(__file__))
    for c in (os.environ.get('SIM_SCRIPTS_DIR'), os.path.join(here, '..', '..', '..'),
              os.path.join(share('mobile_robot_gz_sim'), 'scripts')):
        p = os.path.join(c, 'common_ammr_sim.py') if c else ''
        if p and os.path.isfile(p):
            spec = importlib.util.spec_from_file_location('common_ammr_sim', p)
            m = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(m)
            return m
    raise SystemExit('[gen_robot_cfg] common_ammr_sim.py 를 못 찾는다')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--robot', action='append', required=True, metavar='MID:X:Y:YAW',
                    help='X,Y 는 **map 좌표**(waypoint 와 같은 좌표계). gz 스폰 좌표는 여기서 '
                         'map_offset 을 더해 만든다')
    ap.add_argument('--map-offset', nargs=2, type=float, default=(5.8628, 0.1704),
                    help='gz 월드 = map + 오프셋 (place_box.py 실측값)')
    ap.add_argument('--base-port', type=int, default=5001)
    ap.add_argument('--base-domain', type=int, default=43)
    ap.add_argument('--robot-ip', default='10.249.0.15')   # sim 가상 주소 (백엔드 파일이 늘 덮어쓴다)
    ap.add_argument('--server-ip', default='10.249.0.14')
    a = ap.parse_args()

    # [S9 항목 1] 로봇 등록: $SIM_COMMON_AMMR → 현장 common_ammr_default.yaml + amhs_overrides/common_ammr/robots_sim.yaml (compose).
    #   예전 순서 ($SIM_COMMON_AMMR → sim 사본 config/common_ammr_sim.yaml → amhs common_ammr.yaml → default) 의 사본·말없는 폴백을 없앴다.
    #   합친 결과는 <out>/common_ammr_composed.yaml (머리 '# RUNINFO common_ammr …' 줄을 run_ab.sh 가 RUN_INFO 에 붙인다)
    #   [sw68 field 12-01 정리] SIM_FOOTPRINT 이웃 footprint 덮기 지움 (현장 = sw68 = robots_sim.yaml template)
    cas = _common_ammr_sim()
    try:
        common, cinfo = cas.resolve()
    except cas.ComposeError as e:
        print(f'[gen_robot_cfg] common_ammr FAIL: {e}', file=sys.stderr)
        return 2
    common_path = os.path.join(a.out, 'common_ammr_composed.yaml')
    os.makedirs(a.out, exist_ok=True)
    cline = cas.runinfo(cinfo, cas.site_check(common))
    with open(common_path, 'w') as f:
        f.write(f'# RUNINFO {cline}\n')
        if cinfo['src'] == 'compose':
            f.write(f"# summary {cinfo['summary']}\n")
        f.write(cas.dump(common))
    _src = (f"compose delta_sha={cinfo['delta_sha'][:16]}" if cinfo['src'] == 'compose'
            else f"{cinfo['src']} {cinfo['path']} sha={cinfo['sha'][:16]}")
    print(f'[gen_robot_cfg] 로봇 등록: {cline}', file=sys.stderr)
    with open(os.path.join(share('winros_bridge'), 'config', 'winros_bridge.yaml')) as f:
        winros = yaml.safe_load(f)

    robots = []
    for idx, spec in enumerate(a.robot):
        mid, x, y, yaw = spec.split(':')
        mid = int(mid)
        names = [n for n in common['common_settings']['robot_ids']
                 if common['common_settings'][n]['machine_id'] == mid]
        if not names:
            print(f'machine_id {mid} 가 {common_path} 에 없다', file=sys.stderr)
            return 2
        d = os.path.join(a.out, f'r{mid}')
        os.makedirs(d, exist_ok=True)

        c = yaml.safe_load(yaml.safe_dump(common))
        c['common_settings']['my_machine_id'] = mid
        c['common_settings']['my_type_id'] = common['common_settings'][names[0]]['type_id']
        with open(os.path.join(d, 'common_ammr.yaml'), 'w') as f:
            f.write(f'# [복수대] r{mid} 용. 원본 {common_path} ({_src}) 에서 my_machine_id 만 바꿈\n')
            yaml.safe_dump(c, f, default_flow_style=False, allow_unicode=True, sort_keys=False)

        base = a.base_port + 10 * idx
        w = yaml.safe_load(yaml.safe_dump(winros))
        p = w['winros_bridge']['ros__parameters']
        p['server_ip'] = a.server_ip
        p['my_ip'] = a.robot_ip
        p['ros_online_port'], p['ros_general_port'] = base, base + 1
        p['ros_stcon_port'], p['ros_tcp_port'] = base + 2, base + 3
        if os.environ.get('SIM_CMD_SERVICES', '').strip():      # [09-28 CPU 비교] bridge 명령 경로 덮어쓰기
            p['use_command_services'] = os.environ['SIM_CMD_SERVICES'].strip().lower() == 'true'
        with open(os.path.join(d, 'winros_bridge.yaml'), 'w') as f:
            f.write(f'# [복수대] r{mid} 용. 포트 {base}~{base+3}\n')
            yaml.safe_dump(w, f, default_flow_style=False, sort_keys=False)

        robots.append({'mid': mid, 'name': f'r{mid}', 'gz_prefix': f'/r{mid}',
                       'domain': a.base_domain + idx, 'base_port': base,
                       # x,y 는 gz 스폰 좌표(launch 로 감), map_x/map_y 는 기록용
                       'x': float(x) + a.map_offset[0], 'y': float(y) + a.map_offset[1], 'yaw': float(yaw),
                       'map_x': float(x), 'map_y': float(y),
                       'common_ammr': os.path.join(d, 'common_ammr.yaml'),
                       'winros_config': os.path.join(d, 'winros_bridge.yaml')})
    with open(os.path.join(a.out, 'robots.json'), 'w') as f:
        json.dump({'robot_ip': a.robot_ip, 'server_ip': a.server_ip, 'robots': robots},
                  f, indent=2, ensure_ascii=False)
    for r in robots:
        print(f"r{r['mid']}: domain {r['domain']}  ports {r['base_port']}~{r['base_port']+3}  "
              f"map ({r['map_x']}, {r['map_y']}) → gz spawn ({r['x']:.3f}, {r['y']:.3f}, {r['yaw']})  {r['gz_prefix']}")
    print(f"→ {os.path.join(a.out, 'robots.json')}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
