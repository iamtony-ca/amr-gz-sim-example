#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-30 시나리오 발굴 B] 고장 로봇 흉내: 조건이 맞는 순간 로봇 한 대의 스택(프로세스 그룹)을 죽인다.

gz 월드의 몸체는 그대로 남는다 (다른 로봇 lidar 에 보이는 정지 장애물). winros_bridge 도 같이 죽어 relay 연결이 끊긴다.
    --where junction : 교차로 칸 안 + DRIVING 일 때
    --where corridor : 모든 교차로의 접근 구간(1.2 m) 밖 + DRIVING + 1 s 에 0.1 m 넘게 움직이는 중
기록: <판>/fault_<mid>.json
[09-30] --stop-after S (기본 1.0): 죽인 뒤 S 초에 gz 에 속도 0 을 보낸다 = 현장 Roboteq 제어기 watchdog(^RWD 1000 ms) 흉내.
    gz DiffDrive 는 명령 끊김 시간제한이 없어, 안 보내면 마지막 속도로 계속 달린다 (DB_fault_jx 에서 r3 가 0.5 m/s 로 6 m 더 달려 벽에 닿았다).
    현장 제어기에 watchdog 이 켜져 있는지는 확인 목록 Q9 (driver 의 cmdvel_setup() 이 250403 에 주석 처리돼 설정 저장값에 달림). 음수면 보내지 않는다.

    python3 robot_fault.py --dir <판 폴더> --mid 3 --where junction --after 600
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from op_edge_driver import Robot, junctions, in_rect  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--mid', type=int, required=True)
    ap.add_argument('--where', choices=('junction', 'corridor'), required=True)
    ap.add_argument('--after', type=float, default=600.0)
    ap.add_argument('--spec', default='grid34')
    ap.add_argument('--stop-after', type=float, default=1.0)
    a = ap.parse_args()

    import op_edge_driver as oe
    args = argparse.Namespace(dir=a.dir, mids=[a.mid], spec=a.spec, cooldown=0, max_hold=0, start_after=0, replay=True)
    drv = oe.Driver(args)          # 입력 읽기만 쓴다 (replay=True 라 opcmd 를 쓰지 않는다)
    drv.day = __import__('datetime').date.today()
    rb = drv.r[a.mid]
    relay = os.path.join(a.dir, 'relay.log')
    while not os.path.exists(relay):
        time.sleep(2)
    t0 = time.time() + a.after
    print(f'[fault] r{a.mid} {a.where} — {a.after:.0f} s 뒤부터 조건을 본다', flush=True)
    while True:
        drv.read_poses()
        for e in drv.read_jsonl(rb):
            drv.apply(rb, e)
        now = time.time()
        if now >= t0 and rb.pose is not None and rb.status == 'DRIVING':
            _, x, y = rb.pose
            inside = next((j[0] for j in drv.js if in_rect(x, y, j)), None)
            near = next((j[0] for j in drv.js if in_rect(x, y, j, 1.2)), None)
            ok = inside if a.where == 'junction' else (near is None and drv.moved_1s(rb) > 0.1)
            if ok:
                pid = int(open(os.path.join(a.dir, f'r{a.mid}.pid')).read().strip())
                rec = {'t': now, 'hms': time.strftime('%T'), 'mid': a.mid, 'where': a.where, 'pose': [x, y],
                       'junction': inside, 'near': near, 'status': rb.status, 'pid': pid}
                try:
                    os.killpg(pid, signal.SIGKILL)
                    rec['killed'] = True
                except OSError as exc:
                    rec['killed'] = False
                    rec['error'] = repr(exc)
                if a.stop_after >= 0 and rec['killed']:
                    time.sleep(a.stop_after)
                    for _ in range(3):
                        subprocess.run(['gz', 'topic', '-t', f'/r{a.mid}/cmd_vel', '-m', 'gz.msgs.Twist',
                                        '-p', 'linear: {x: 0.0}, angular: {z: 0.0}'], capture_output=True, timeout=10)
                        time.sleep(0.2)
                    rec['zero_cmd_after'] = a.stop_after
                json.dump(rec, open(os.path.join(a.dir, f'fault_{a.mid}.json'), 'w'), ensure_ascii=False)
                print(json.dumps(rec, ensure_ascii=False), flush=True)
                return
        time.sleep(0.2)


if __name__ == '__main__':
    main()
