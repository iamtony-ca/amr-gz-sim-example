#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 H6] 상자 요청 처리기 — relay(netns fleet)는 gz 에 닿지 못하므로 파일로 요청하고, 이 도우미(root netns)가 처리한다.

relay 시나리오 단계 box_add / box_remove 가 <판 폴더>/box_req_<id>.json 을 만들면
place_box.py 로 놓거나 치우고 <요청>.done 에 ok / fail 을 적는다.

    python3 box_helper.py --dir <판 폴더> --world corridor_net --offset 0 0
"""
import argparse
import glob
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
import place_box  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--world', default='corridor_net')
    ap.add_argument('--offset', nargs=2, type=float, default=(0.0, 0.0))
    a = ap.parse_args()
    place_box.WORLD = a.world
    place_box.OFF_X, place_box.OFF_Y = a.offset
    print(f'[box_helper] {a.dir} world={a.world} offset={a.offset}', flush=True)
    while True:
        for req in sorted(glob.glob(os.path.join(a.dir, 'box_req_*.json'))):
            done = req + '.done'
            if os.path.exists(done):
                continue
            try:
                r = json.load(open(req))
                if r['op'] == 'add':
                    rc = place_box.spawn(r['name'], float(r['x']), float(r['y']), float(r.get('size') or 0.7))
                else:
                    rc = place_box.remove(r['name'])
                res = 'ok' if rc == 0 else 'fail'
            except Exception as e:     # 요청 하나가 망가져도 도우미는 계속 돈다
                res = f'error {e}'
            with open(done, 'w') as fh:
                fh.write(res + '\n')
            print(f'[box_helper] {time.strftime("%H:%M:%S")} {os.path.basename(req)} -> {res}', flush=True)
        time.sleep(0.2)


if __name__ == '__main__':
    main()
