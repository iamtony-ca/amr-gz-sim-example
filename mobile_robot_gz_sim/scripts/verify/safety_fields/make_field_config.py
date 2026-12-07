#!/usr/bin/env python3
"""[11-02 SAFE0] 현장 nanoScan3 field_data (ros2 service 출력 텍스트) → sim PLC 에뮬레이터용 JSON.

usage:
  python3 make_field_config.py --front field_data_1.txt --rear field_data_2.txt \
      --out ../../../config/safety_plc/nanoscan3_fields_1102.json [--note "..."]

JSON 형식 (스캐너 자기 좌표계 = front_laser_link / back_laser_link, sick 드라이버와 같은 각도):
  {"source": {...md5...}, "scanners": {"front": {"device_name", "start_angle", "angular_resolution",
     "fields": [{"index": 1, "protective": true, "ranges_mm": [...]}, ...],
     "cases": {"1": [1, 2], ...}}, "rear": {...}}}
ranges_mm 0 = 그 빔은 감시 안 함.
"""
import argparse
import hashlib
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from field_margins import parse_fields  # noqa: E402


def md5(path):
    return hashlib.md5(open(path, 'rb').read()).hexdigest()


def scanner_entry(path):
    fields, cases, dev = parse_fields(path)
    if len(fields) != 16 or len(cases) != 16:
        sys.exit(f'{path}: 필드 {len(fields)} / case {len(cases)} — 16/16 이 아니다')
    a0 = {f['a0'] for f in fields}
    da = {f['da'] for f in fields}
    n = {len(f['r']) for f in fields}
    if len(a0) != 1 or len(da) != 1 or len(n) != 1:
        sys.exit(f'{path}: 필드마다 각도 설정이 다르다 {a0} {da} {n}')
    return {
        'device_name': dev,
        'start_angle': a0.pop(),
        'angular_resolution': da.pop(),
        'beams': n.pop(),
        'fields': [{'index': i, 'protective': f['prot'],
                    'ranges_mm': [int(round(r * 1000)) for r in f['r']]}
                   for i, f in enumerate(fields, 1)],
        'cases': {str(k): v for k, v in sorted(cases.items())},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--front', required=True)
    ap.add_argument('--rear', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--note', default='')
    a = ap.parse_args()
    data = {
        'source': {
            'front_file': os.path.basename(a.front), 'front_md5': md5(a.front),
            'rear_file': os.path.basename(a.rear), 'rear_md5': md5(a.rear),
            'note': a.note,
        },
        'scanners': {'front': scanner_entry(a.front), 'rear': scanner_entry(a.rear)},
    }
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, 'w') as f:
        json.dump(data, f, separators=(',', ':'))
    print(f'{a.out}: {os.path.getsize(a.out)} bytes, md5 {md5(a.out)}')


if __name__ == '__main__':
    main()
