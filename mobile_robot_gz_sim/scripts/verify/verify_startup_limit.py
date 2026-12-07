#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""주행 초기 각속도 제한(startup_angular_limit)을 실주행에서 확인한다.

합성 지령이 아니라 **실제 컨트롤러가 내는 cmd_vel** 에 대해 본다.
구간마다 IDLE -> DRIVING 전환이 있으므로 초기 제한 구간(0~2.5s)이 매번 지나간다.
읽기 전용이다 - 아무것도 발행하지 않으므로 롱런과 같이 돌려도 된다.

  S1. 초기 구간에서 각속도 출력이 상한(0.5)을 넘지 않는다
  S2. 제한이 걸린 샘플에서 곡률(v/w)이 보존된다
  S3. 초기 구간이 지나면 제한이 풀린다 (입력 그대로 통과)

`--expect-capped` 를 주면, 관측 기간 안에 "입력이 상한을 넘었는데 출력이 잘린"
샘플이 실제로 있었는지도 확인한다 (제한이 그냥 안 걸린 것과 구분하기 위함).
"""
import argparse
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

STARTUP_ANGULAR_LIMIT = 0.5
PHASE1_LIN, PHASE2_LIN = 0.1, 0.3
PHASE1_END, PHASE2_END = 1.0, 2.5
EDGE_GUARD = 0.15          # 구간 경계 ±0.15s 는 시계 어긋남 때문에 판정에서 뺀다


def common_scale(v, w, lin_max, ang_max):
    s = 1.0
    if lin_max > 0 and abs(v) > lin_max:
        s = min(s, lin_max / abs(v))
    if ang_max > 0 and abs(w) > ang_max:
        s = min(s, ang_max / abs(w))
    return s


class Probe(Node):
    def __init__(self):
        super().__init__('verify_startup_limit')
        self.lock = threading.Lock()
        self.status = ''
        self.drive_t0 = None
        self.inp = []
        self.out = []
        self.create_subscription(String, '/robot_status', self._st, 20)
        self.create_subscription(Twist, '/cmd_vel_adjusted', self._i, 500)
        self.create_subscription(Twist, '/cmd_vel', self._o, 500)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _st(self, m):
        with self.lock:
            if m.data == 'DRIVING' and self.status != 'DRIVING':
                self.drive_t0 = self.now()
            elif m.data != 'DRIVING':
                self.drive_t0 = None
            self.status = m.data

    def _i(self, m):
        with self.lock:
            self.inp.append((self.now(), m.linear.x, m.angular.z, self.drive_t0))

    def _o(self, m):
        with self.lock:
            self.out.append((self.now(), m.linear.x, m.angular.z))

    def take(self):
        with self.lock:
            i, o = list(self.inp), list(self.out)
            self.inp.clear()
            self.out.clear()
            return i, o


res = []


def check(name, ok, detail=''):
    res.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=180.0)
    ap.add_argument('--expect-capped', action='store_true')
    args = ap.parse_args()

    rclpy.init()
    n = Probe()
    n.set_parameters([rclpy.parameter.Parameter(
        'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(3.0)
    n.take()

    print(f'  {args.seconds:.0f}초 관측 중...')
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        time.sleep(1.0)
    inp, out = n.take()

    k = min(len(inp), len(out))
    off = len(out) - k
    over_limit = []       # 상한 초과 출력
    curv_bad = []         # 곡률 깨진 샘플
    capped = 0            # 실제로 잘린 샘플
    ang_capped = 0        # 각속도 상한이 구속력을 가진 샘플
    passthru = 0          # 초기 구간 밖에서 그대로 통과한 샘플
    in_window = 0
    max_in_ang = 0.0
    max_out_ang = 0.0

    for j in range(k):
        ts, v, w, dt0 = inp[j]
        _, ov, ow = out[j + off]
        elapsed = None if dt0 is None else ts - dt0

        if elapsed is not None and 0.0 <= elapsed < PHASE2_END:
            # 구간 경계 근처는 제외
            if abs(elapsed - PHASE1_END) < EDGE_GUARD or elapsed > PHASE2_END - EDGE_GUARD:
                continue
            in_window += 1
            lin_max = PHASE1_LIN if elapsed < PHASE1_END else PHASE2_LIN
            max_in_ang = max(max_in_ang, abs(w))
            max_out_ang = max(max_out_ang, abs(ow))
            if abs(ow) > STARTUP_ANGULAR_LIMIT + 2e-3:
                over_limit.append((elapsed, v, w, ov, ow))
            s = common_scale(v, w, lin_max, STARTUP_ANGULAR_LIMIT)
            if s < 1.0:
                capped += 1
                if abs(w) > 1e-6 and abs(STARTUP_ANGULAR_LIMIT / abs(w) - s) < 1e-9:
                    ang_capped += 1
                if abs(v * ow - w * ov) > 2e-3 * max(1.0, abs(v), abs(w)):
                    curv_bad.append((elapsed, v, w, ov, ow))
        elif elapsed is not None and elapsed > PHASE2_END + 1.0:
            if abs(ov - v) < 1e-6 and abs(ow - w) < 1e-6:
                passthru += 1

    print(f'  샘플 {k}개 | 초기 구간 {in_window} | 제한 적용 {capped} '
          f'(그중 각속도가 구속 {ang_capped}) | 구간 밖 통과 {passthru}')
    print(f'  초기 구간 각속도 최대: 입력 {max_in_ang:.3f} -> 출력 {max_out_ang:.3f} rad/s')

    check(f'S1: 초기 구간 각속도가 {STARTUP_ANGULAR_LIMIT} 이하',
          len(over_limit) == 0 and in_window > 50,
          f'초과 {len(over_limit)}건' + (f' 예: {over_limit[0]}' if over_limit else ''))
    check('S2: 제한 적용 시 곡률 보존', len(curv_bad) == 0,
          f'깨진 샘플 {len(curv_bad)}건' + (f' 예: {curv_bad[0]}' if curv_bad else ''))
    check('S3: 초기 구간이 지나면 제한 없음', passthru > 20, f'통과 샘플 {passthru}')
    if args.expect_capped:
        check('S4: 관측 중 실제로 각속도가 잘린 사례가 있었다', ang_capped > 0,
              f'{ang_capped}건')

    ex.shutdown()
    n.destroy_node()
    rclpy.shutdown()
    nf = sum(1 for _, ok, _ in res if not ok)
    print('\n' + '=' * 60)
    print(f'주행 초기 제한 (실주행): {len(res)-nf}/{len(res)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
