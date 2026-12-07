#!/usr/bin/env python3
"""[10-11 BT1] 로봇 위치에 맞춰 상자를 놓고 정해진 시간 뒤 반드시 치운다 (relay 시나리오와 독립).

relay 의 box_after_send 는 field 재전송이 시작되면 남은 동작 (치우기) 을 버린다 (fleet_relay_server.py
_route_side_actions, done_evt). 막힘 → 405 → 재전송이 곧바로 오는 recovery 유발 판에서는 상자가 판 내내 남는다
(op_bt1_s3_rec 첫 판). 그래서 판 폴더의 poses.log 를 읽어, 로봇이 trigger 구역에 들면 상자를 놓고 on_sec 뒤 치운다.
요청은 relay 와 같은 방식 (판 폴더의 box_req_*.json → box_helper.py 가 처리하고 .done 을 남김).

re-arm: 로봇이 rearm 구역 (기본 y < 1.5, 즉 H2 쪽으로 내려감) 에 들어가야 다음 바퀴에 다시 놓는다.
사용: box_cycler.py --run-dir <판> [--x -11.0 --y 4.0 --size 1.2 --on-sec 60 --duration 1500]
"""
import argparse
import json
import os
import sys
import time


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] [box_cycler] {msg}', flush=True)


def request(run_dir, op, name, x=None, y=None, size=None, timeout=15.0):
    rid = f'{int(time.time() * 1000)}_cyc'
    req = os.path.join(run_dir, f'box_req_{rid}.json')
    tmp = req + '.tmp'
    with open(tmp, 'w') as fh:
        json.dump({'op': op, 'name': name, 'x': x, 'y': y, 'size': size}, fh)
    os.chmod(tmp, 0o666)
    os.rename(tmp, req)
    t_end = time.time() + timeout
    while time.time() < t_end:
        if os.path.exists(req + '.done'):
            ok = open(req + '.done').read().strip()
            log(f'{op} name={name} at=({x},{y}) size={size} result={ok}')
            return ok == 'ok'
        time.sleep(0.2)
    log(f'{op} name={name} result=timeout (box_helper.py 가 돌고 있나?)')
    return False


def last_pose(path, robot):
    """poses.log 끝에서 robot 의 마지막 (x, y). 형식: 'HH:MM:SS.mmm r1 x y yaw'."""
    try:
        with open(path, 'rb') as fh:
            fh.seek(0, 2)
            fh.seek(max(0, fh.tell() - 4096))
            lines = fh.read().decode(errors='ignore').splitlines()
    except OSError:
        return None
    for ln in reversed(lines):
        p = ln.split()
        if len(p) >= 4 and p[1] == robot:
            try:
                return float(p[2]), float(p[3])
            except ValueError:
                continue
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run-dir', required=True)
    ap.add_argument('--robot', default='r1')
    ap.add_argument('--name', default='bt1_cyc')
    ap.add_argument('--x', type=float, default=-11.0)
    ap.add_argument('--y', type=float, default=4.0)
    ap.add_argument('--size', type=float, default=1.2)
    ap.add_argument('--on-sec', type=float, default=60.0)
    # trigger: H1 동쪽 방향 입구 (S 에서 출발해 W_NE3 로 가는 길), 상자보다 3.5 m 이상 앞
    ap.add_argument('--trig', default='-17.2,-14.5,3.2,4.3', help='xmin,xmax,ymin,ymax')
    ap.add_argument('--rearm-ymax', type=float, default=1.5)
    ap.add_argument('--duration', type=float, default=1500.0)
    a = ap.parse_args()
    tx0, tx1, ty0, ty1 = (float(v) for v in a.trig.split(','))
    poses = os.path.join(a.run_dir, 'poses.log')
    t_end = time.time() + a.duration
    armed, placed_t, n = True, None, 0
    log(f'시작 run={a.run_dir} box=({a.x},{a.y}) size={a.size} on={a.on_sec}s trig={a.trig} rearm y<{a.rearm_ymax}')
    try:
        while time.time() < t_end:
            time.sleep(0.5)
            if placed_t is not None:
                if time.time() - placed_t >= a.on_sec:
                    request(a.run_dir, 'remove', a.name)
                    placed_t = None
                continue
            p = last_pose(poses, a.robot)
            if p is None:
                continue
            x, y = p
            if not armed and y < a.rearm_ymax:
                armed = True
                log(f're-arm at ({x:.2f},{y:.2f})')
            if armed and tx0 <= x <= tx1 and ty0 <= y <= ty1:
                n += 1
                log(f'#{n} trigger robot=({x:.2f},{y:.2f})')
                if request(a.run_dir, 'add', a.name, a.x, a.y, a.size):
                    placed_t = time.time()
                armed = False
    finally:
        if placed_t is not None:
            request(a.run_dir, 'remove', a.name)
        log(f'끝 (놓은 횟수 {n})')


if __name__ == '__main__':
    sys.exit(main())
