#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-30 시나리오 발굴 C] relay 기동 뒤 정해진 시각에 상자를 놓았다가 치운다 (box_helper.py 요청 파일 방식, SIM_OPS=1 필요).

    --event T:X:Y:SIZE:HOLD[:NAME]   relay 기동 T 초 뒤 (X,Y) 에 한 변 SIZE m 상자, HOLD 초 뒤 치움. 여러 번 줄 수 있다.
놓기 전에 상자 중심 SIZE/2 + 0.6 m 안에 로봇이 없을 때까지 최대 --clear-wait 초(기본 600) 기다린다.
[10-02] 그래도 비지 않으면 **놓지 않고 건너뛴다** (result skipped_not_clear). 예전에는 120 s 뒤 그냥 놓아
로봇 몸체와 겹쳤다 — A1_block_cor c1 이 r1 과 겹쳐 gz 가 r1 을 0.16 m 밀어냈다 (op_check 관제pause 변위로 잡힘).
기록: <판>/timed_box.jsonl

    python3 timed_box.py --dir <판> --event 480:-10.5:0.0:1.1:300:c1 --event 1500:-5.5:4.0:1.1:240:c2
"""
import argparse
import json
import math
import os
import threading
import time


def poses_now(d):
    last = {}
    try:
        with open(os.path.join(d, 'poses.log')) as fh:
            lines = fh.readlines()[-40:]
    except OSError:
        return last
    for line in lines:
        p = line.split()
        if len(p) >= 4:
            last[p[1]] = (float(p[2]), float(p[3]))
    return last


def request(d, op, name, x=None, y=None, size=None, timeout=30.0):
    rid = f'{int(time.time() * 1000)}_{name}_{op}'
    req = os.path.join(d, f'box_req_{rid}.json')
    with open(req + '.tmp', 'w') as fh:
        json.dump({'op': op, 'name': name, 'x': x, 'y': y, 'size': size}, fh)
    os.chmod(req + '.tmp', 0o666)
    os.rename(req + '.tmp', req)
    t_end = time.time() + timeout
    while time.time() < t_end:
        if os.path.exists(req + '.done'):
            return open(req + '.done').read().strip()
        time.sleep(0.2)
    return 'timeout'


def run_event(d, t0, ev, log, lock, clear_wait=600.0):
    t, x, y, size, hold = (float(v) for v in ev[:5])
    name = ev[5] if len(ev) > 5 else f'tb{int(t)}'
    while time.time() < t0 + t:
        time.sleep(0.5)
    clear = size / 2 + 0.6
    waited = 0.0
    near = []
    while waited < clear_wait:
        near = [k for k, (px, py) in poses_now(d).items() if math.hypot(px - x, py - y) < clear]
        if not near:
            break
        time.sleep(0.5)
        waited += 0.5
    if near:
        with lock:
            log.write(json.dumps({'t': time.time(), 'hms': time.strftime('%T'), 'op': 'add', 'name': name, 'x': x, 'y': y,
                                  'size': size, 'result': 'skipped_not_clear', 'waited_clear': waited, 'near': near},
                                 ensure_ascii=False) + '\n')
            log.flush()
        return
    r1 = request(d, 'add', name, x, y, size)
    t_add = time.time()
    with lock:
        log.write(json.dumps({'t': t_add, 'hms': time.strftime('%T'), 'op': 'add', 'name': name, 'x': x, 'y': y,
                              'size': size, 'result': r1, 'waited_clear': waited}, ensure_ascii=False) + '\n')
        log.flush()
    while time.time() < t_add + hold:
        time.sleep(0.5)
    r2 = request(d, 'remove', name)
    with lock:
        log.write(json.dumps({'t': time.time(), 'hms': time.strftime('%T'), 'op': 'remove', 'name': name,
                              'result': r2}, ensure_ascii=False) + '\n')
        log.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--event', action='append', required=True)
    ap.add_argument('--clear-wait', type=float, default=600.0, help='[10-02] 상자 자리가 빌 때까지 최대 기다림, 넘으면 놓지 않음')
    a = ap.parse_args()
    relay = os.path.join(a.dir, 'relay.log')
    while not os.path.exists(relay):
        time.sleep(2)
    t0 = time.time()
    log = open(os.path.join(a.dir, 'timed_box.jsonl'), 'a')
    lock = threading.Lock()
    th = [threading.Thread(target=run_event, args=(a.dir, t0, e.split(':'), log, lock, a.clear_wait)) for e in a.event]
    for x in th:
        x.start()
    for x in th:
        x.join()


if __name__ == '__main__':
    main()
