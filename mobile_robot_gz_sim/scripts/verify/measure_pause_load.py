#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pause 상태에서 controller_server 의 부하를 실측한다.

`nav2_controller/src/controller_server.cpp` 의 computeControl() 주 루프는

    while (rclcpp::ok()) {
      ...
      if (pause_flag_) { ... publishVelocity(zero); continue; }   // <- 여기서 continue
      ...
      loop_rate.sleep();          // 루프 "끝" 에 있다
    }

이라 pause 중에는 `loop_rate.sleep()` 에 도달하지 못한다. 즉 제어 주파수
(controller_frequency, 현장 20Hz)를 지키지 않고 CPU 가 허용하는 만큼 돈다.
그 결과로 cmd_vel 도 같은 속도로 쏟아진다.

여기서는 주행 중 / pause 중 각각
  - controller_server 의 CPU 사용률 (/proc/<pid>/stat)
  - /cmd_vel_adjusted (컨트롤러 출력) 과 /cmd_vel (모터로 가는 최종 지령) 의 발행 주기
를 재서 비교한다.

[참고] winros_bridge 로 들어오는 DRIVING_PAUSE 도 결국
navigation_manager._pause_callback -> nav_pause_flag 로 같은 경로를 탄다.
여기서는 UDP 홉만 생략하고 /pause_command 를 직접 발행한다.
"""
import argparse
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import UInt8
from geometry_msgs.msg import Pose, Twist
from navigation_command_msgs.msg import NavigationCommand
from navigation_monitoring_msgs.msg import NavigationMonitoring

HZ = os.sysconf('SC_CLK_TCK')


def controller_pid():
    out = subprocess.run(['ps', '-eo', 'pid,args', '--no-headers'],
                         capture_output=True, text=True).stdout
    for line in out.split('\n'):
        if 'nav2_controller/controller_server' in line:
            return int(line.split()[0])
    return None


def cpu_ticks(pid):
    with open(f'/proc/{pid}/stat') as f:
        p = f.read().rsplit(')', 1)[1].split()
    return int(p[11]) + int(p[12])          # utime + stime


def rss_kb(pid):
    with open(f'/proc/{pid}/status') as f:
        for line in f:
            if line.startswith('VmRSS:'):
                return int(line.split()[1])
    return 0


def pose(x, y, yaw_deg):
    p = Pose()
    p.position.x = float(x); p.position.y = float(y)
    h = math.radians(yaw_deg) * 0.5
    p.orientation.z = math.sin(h); p.orientation.w = math.cos(h)
    return p


class M(Node):
    def __init__(self):
        super().__init__('measure_pause_load')
        self.lock = threading.Lock()
        self.n_adj = 0
        self.n_cmd = 0
        self.mon = None
        self.pub_move = self.create_publisher(NavigationCommand, '/move_command', 10)
        self.pub_pause = self.create_publisher(UInt8, '/pause_command', 10)
        self.pub_resume = self.create_publisher(UInt8, '/resume_command', 10)
        self.pub_stop = self.create_publisher(UInt8, '/stop_command', 10)
        self.create_subscription(Twist, '/cmd_vel_adjusted', self._a, 3000)
        self.create_subscription(Twist, '/cmd_vel', self._c, 3000)
        self.create_subscription(NavigationMonitoring, '/ros2_nav2_monitoring_data',
                                 self._m, 10)

    def _a(self, _):
        with self.lock:
            self.n_adj += 1

    def _c(self, _):
        with self.lock:
            self.n_cmd += 1

    def _m(self, m):
        with self.lock:
            self.mon = m

    def reset(self):
        with self.lock:
            self.n_adj = self.n_cmd = 0

    def counts(self):
        with self.lock:
            return self.n_adj, self.n_cmd

    def wait_for(self, pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                m = self.mon
            if m is not None and pred(m):
                return True
            time.sleep(0.05)
        return False

    def move(self, seq, pts):
        c = NavigationCommand()
        c.goal_cnt = len(pts); c.cmd_seq_num = seq
        c.goal_poses = [pose(*p) for p in pts]
        c.from_node_id = [i + 1 for i in range(len(pts))]
        c.to_node_id = [i + 2 for i in range(len(pts))]
        self.pub_move.publish(c)

    def send(self, pub, v=1):
        m = UInt8(); m.data = v
        pub.publish(m)


def phase(n, pid, label, seconds):
    n.reset()
    t0 = time.time(); c0 = cpu_ticks(pid); r0 = rss_kb(pid)
    time.sleep(seconds)
    dt = time.time() - t0
    dc = cpu_ticks(pid) - c0
    adj, cmd = n.counts()
    cpu = 100.0 * (dc / HZ) / dt
    print(f'  {label:<12} CPU {cpu:6.1f}%   '
          f'cmd_vel_adjusted {adj/dt:7.1f} Hz   cmd_vel {cmd/dt:7.1f} Hz   '
          f'RSS {rss_kb(pid)/1024:6.1f} MB (Δ{(rss_kb(pid)-r0)/1024:+.2f})')
    return cpu, adj / dt, cmd / dt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--pause-seconds', type=float, default=20.0)
    args = ap.parse_args()

    pid = controller_pid()
    if pid is None:
        print('FATAL: controller_server 프로세스를 못 찾음')
        return 2
    print(f'  controller_server pid={pid}, controller_frequency 는 현장 설정 20 Hz')

    rclpy.init()
    n = M()
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(2.0)

    for _ in range(3):
        n.send(n.pub_stop, 250); time.sleep(0.6)
    time.sleep(4.0)

    print('\n=== 유휴 (goal 없음) ===')
    idle = phase(n, pid, '유휴', 6.0)

    n.move(140, [(*args.goal, 180.0)])
    if not n.wait_for(lambda m: m.ros_nav_driving, 60.0):
        print('FATAL: 주행 시작 실패')
        return 1
    time.sleep(3.0)
    print('\n=== 주행 중 ===')
    drive = phase(n, pid, '주행', 8.0)

    n.send(n.pub_pause)
    time.sleep(2.0)
    print(f'\n=== pause 중 ({args.pause_seconds:.0f}초) ===')
    paused = phase(n, pid, 'pause', args.pause_seconds)

    n.send(n.pub_resume)
    time.sleep(2.0)
    print('\n=== resume 후 ===')
    resumed = phase(n, pid, 'resume', 8.0)

    n.send(n.pub_stop, 140)
    time.sleep(2.0)

    print('\n' + '=' * 68)
    print(f'  주행 대비 pause 시  CPU {paused[0]/max(drive[0],1e-9):5.1f} 배, '
          f'cmd_vel 발행 {paused[2]/max(drive[2],1e-9):5.1f} 배')
    print(f'  설정 제어 주파수 20 Hz 대비 pause 중 발행 {paused[2]/20.0:5.1f} 배')
    ex.shutdown(); n.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
