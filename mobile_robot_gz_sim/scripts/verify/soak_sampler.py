#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""롱런(soak) 중 스택 건강도를 주기적으로 기록한다.

롱런 로그만 봐서는 놓치는 것들을 잡는다.
  - respawn=True 인 노드가 죽었다 살아난 것 (PID 가 바뀐다)
  - 메모리 누수 (RSS 추세)
  - robot_status 전이 (DRIVING/RECOVERY_*/IDLE)
  - velocity_modifier 의 데드밴드 보정이 주행 중에 잘못 개입하는지

CSV 를 표준출력으로 흘리고, 이상은 stderr 로 즉시 찍는다.
"""
import argparse
import os
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

WATCH = [
    ('bt_navigator', 'bt_navigator'),
    ('controller_server', 'controller_server'),
    ('planner_server', 'planner_server'),
    ('velocity_modifier', 'lib/velocity_modifier/velocity_modifier_node'),
    ('navigation_manager', 'lib/navigation_manager/navigation_manager_node'),
    ('robot_status_manager', 'robot_status_manager_node'),
    ('cartographer', 'cartographer_node'),
    ('path_validator', 'path_validator_node'),
    ('fleet_decision', 'fleet_decision_node'),
]


def procs():
    out = {}
    ps = subprocess.run(['ps', '-eo', 'pid,rss,args', '--no-headers'],
                        capture_output=True, text=True).stdout
    for line in ps.split('\n'):
        line = line.strip()
        if not line:
            continue
        parts = line.split(None, 2)
        if len(parts) < 3:
            continue
        pid, rss, args = parts
        for name, pat in WATCH:
            if pat in args and 'soak_sampler' not in args:
                out.setdefault(name, (int(pid), int(rss)))
    return out


class S(Node):
    def __init__(self):
        super().__init__('soak_sampler')
        self.lock = threading.Lock()
        self.status = ''
        self.status_counts = {}
        self.cmd_n = 0
        self.cmd_nz = 0
        self.create_subscription(String, '/robot_status', self._st, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cv, 50)

    def _st(self, m):
        with self.lock:
            self.status = m.data
            self.status_counts[m.data] = self.status_counts.get(m.data, 0) + 1

    def _cv(self, m):
        with self.lock:
            self.cmd_n += 1
            if abs(m.linear.x) > 1e-4 or abs(m.angular.z) > 1e-4:
                self.cmd_nz += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--interval', type=float, default=30.0)
    args = ap.parse_args()

    rclpy.init()
    n = S()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    base = procs()
    first_rss = {k: v[1] for k, v in base.items()}
    print('elapsed_s,' + ','.join(f'{k}_rss_kb' for k, _ in WATCH)
          + ',status,cmd_total,cmd_moving', flush=True)
    t0 = time.time()
    try:
        while True:
            time.sleep(args.interval)
            cur = procs()
            for name, _ in WATCH:
                if name not in cur:
                    print(f'!! {name} 프로세스 없음 (t+{time.time()-t0:.0f}s)',
                          file=sys.stderr, flush=True)
                elif name in base and cur[name][0] != base[name][0]:
                    print(f'!! {name} PID 변경 {base[name][0]} -> {cur[name][0]} '
                          f'(재기동/크래시, t+{time.time()-t0:.0f}s)',
                          file=sys.stderr, flush=True)
                    base[name] = cur[name]
            with n.lock:
                st, cn, cz = n.status, n.cmd_n, n.cmd_nz
            row = [f'{time.time()-t0:.0f}']
            for name, _ in WATCH:
                row.append(str(cur.get(name, (0, 0))[1]))
            row += [st, str(cn), str(cz)]
            print(','.join(row), flush=True)
            for name, _ in WATCH:
                if name in cur and name in first_rss and first_rss[name] > 0:
                    growth = cur[name][1] / first_rss[name]
                    if growth > 2.0:
                        print(f'!! {name} RSS {first_rss[name]}kB -> {cur[name][1]}kB '
                              f'({growth:.1f}배, t+{time.time()-t0:.0f}s)',
                              file=sys.stderr, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
