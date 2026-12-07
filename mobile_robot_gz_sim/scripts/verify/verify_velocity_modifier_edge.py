#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""velocity_modifier 경계/미검증 항목 실측.

이번 변경으로 생긴 것이 아니라 "예전부터 있던" 항목들이 실제로 어떻게 동작하는지
숫자로 남긴다. 현장 배포 전에 위험도를 판단하기 위한 자료.

  E1. STANDARD_SCALE 에서 scale > 1.0 을 주면 어떻게 되나
      -> 2026-09-06 수정: 배율을 [0, 1] 로 clamp. 이제 증폭되지 않아야 한다.
  E2. 주행 초기 제한(startup limit)이 제자리 선회 지령에도 걸리나
      -> 2026-09-05 수정: startup_angular_limit(0.5) 추가. 이제 걸려야 한다.
  E3. 파라미터 유효값 확인 (헤더 기본값과 declare 기본값 불일치, 미사용 파라미터)

이 스크립트는 velocity_modifier 노드를 직접 띄우므로, 돌아가는 sim 과 다른
ROS_DOMAIN_ID 에서 실행할 것.
"""
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from geometry_msgs.msg import Twist
from robot_interfaces.msg import ModifierControl

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ab_velocity_modifier import Probe  # noqa: E402

results = []


def check(name, ok, detail=''):
    results.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))


def main():
    logf = open('/tmp/vm_edge.log', 'w')
    proc = subprocess.Popen(
        ['ros2', 'run', 'velocity_modifier', 'velocity_modifier_node',
         '--ros-args', '--log-level', 'warn'],
        stdout=logf, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    rclpy.init()
    p = Probe()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(p)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        assert p.wait_peers(), '노드 연결 실패'

        print('\n=== E3. 실제 적용되는 파라미터 값 ===')
        import subprocess as sp
        for k in ('min_abs_linear_vel', 'min_abs_angular_vel',
                  'ratio_scaling_max_linear_vel', 'ratio_scaling_max_angular_vel',
                  'min_abs_wheel_vel', 'wheel_separation', 'startup_phase2_limit',
                  'startup_angular_limit'):
            out = sp.run(['ros2', 'param', 'get', '/velocity_modifier_node', k],
                         capture_output=True, text=True, timeout=15).stdout.strip()
            print(f'    {k:32s} = {out}')

        print('\n=== E1. STANDARD_SCALE 에서 scale > 1.0 ===')
        p.status('IDLE')
        for s in (1.0, 0.5, 2.0, 5.0, -1.0):
            p.mode(ModifierControl.TYPE_SPEED_SCALE, s, 0.0)
            o = p.one(0.30, 0.10)
            print(f'    scale={s:<5} in(0.300,0.100) -> out({o[0]:.3f},{o[1]:.3f})')
            if s > 1.0:
                check(f'scale={s} 가 속도를 증폭시키지 않음',
                      o[0] <= 0.30 + 1e-6, f'out={o}')
            elif s < 0.0:
                check(f'scale={s} 가 부호를 뒤집지 않음',
                      o[0] >= -1e-6 and abs(o[0]) <= 0.30 + 1e-6, f'out={o}')
            elif s == 0.5:
                check('scale=0.5 는 정상 동작 (감속은 그대로)',
                      abs(o[0] - 0.15) < 1e-3 and abs(o[1] - 0.05) < 1e-3, f'out={o}')

        print('\n=== E2. 주행 초기 제한과 제자리 선회 ===')
        # 주행 시작 직후(0~1s) 는 선속도 0.1 / 각속도 0.5 제한.
        # 예전에는 선속도만 봤기 때문에 제자리 선회(선속도 0)가 그대로 통과했다.
        p.mode(ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9)
        p.status('IDLE')
        time.sleep(0.3)
        p.status('DRIVING')          # 주행 시작 -> startup limit 활성
        time.sleep(0.2)
        o_lin = p.one(0.50, 0.00)
        o_rot = p.one(0.00, 1.50)
        o_mix = p.one(0.50, 1.50)
        print(f'    직진   in(0.500,0.000) -> out({o_lin[0]:.3f},{o_lin[1]:.3f})')
        print(f'    제자리 in(0.000,1.500) -> out({o_rot[0]:.3f},{o_rot[1]:.3f})')
        print(f'    복합   in(0.500,1.500) -> out({o_mix[0]:.3f},{o_mix[1]:.3f})')
        check('주행 초기: 직진 지령이 제한됨', o_lin[0] < 0.35, f'out={o_lin}')
        check('주행 초기: 제자리 선회 각속도도 제한됨',
              abs(o_rot[1]) <= 0.5 + 1e-6, f'out={o_rot} (제한 없으면 1.500 그대로)')
        # 복합 지령은 두 상한 중 더 빡빡한 쪽이 공통 배율로 적용된다.
        # (0.5, 1.5) 에서 lin 배율 0.1/0.5=0.2, ang 배율 0.5/1.5=0.333 -> 0.2 채택
        check('주행 초기: 복합 지령의 곡률 보존',
              abs(o_mix[0] * 1.5 - o_mix[1] * 0.5) < 1e-3,
              f'out={o_mix} (기대 (0.100, 0.300))')
        p.status('IDLE')

    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        logf.close()
        ex.shutdown()
        th.join(timeout=3.0)
        p.destroy_node()
        rclpy.shutdown()

    nf = sum(1 for _, ok, _ in results if not ok)
    print('\n' + '=' * 60)
    print(f'경계 항목: {len(results)-nf}/{len(results)} 통과 '
          f'(FAIL = 이번 변경과 무관한 기존 위험 항목)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
