#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""velocity_modifier 변경점 블랙박스 검증.

현장(amhs) `software/velocity_modifier` 의 수정 내용을, 실제 노드를 띄워
`/cmd_vel_adjusted` -> `/cmd_vel` 입출력만으로 확인한다. 소스는 건드리지 않는다.

검증 대상 (2026-08-31 / 09-01 커밋):
  C1  세 모드(STANDARD_LIMIT / STANDARD_SCALE / RATIO_LIMIT_SCALE) 모두
      상한을 "공통 배율" 로 적용 -> 곡률(v/w) 보존.
      (예전: 축별 std::clamp -> 한쪽 축만 잘려 궤적이 뒤틀림)
  C2  회복 구간 저속 보정의 판단 기준이 몸체 속도가 아니라 "바퀴 속도".
      - 제자리 선회처럼 바퀴는 충분히 도는 지령에는 개입하지 않는다.
      - 개입할 때도 공통 배율이라 곡률이 보존된다.
      - 거의 직진인 미소 지령에서 배율이 폭주하지 않는다(예전 26배).
  C3  cmd_vel 콜백 MutuallyExclusive -> 메시지 순서 역전/유실 없음.
      (예전: Reentrant + MultiThreadedExecutor 로 정지 지령이 덮일 수 있었음)
  C4  /robot_status 정상 상태에서 "unknown command" 로그가 나오지 않는다.

사용법:
  source /opt/ros/jazzy/setup.bash && source "$MY_WS_DIR"/install/setup.bash
  python3 verify_velocity_modifier.py
종료코드 0 = 전원 통과.
"""

import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import Twist
from std_msgs.msg import String
from robot_interfaces.msg import ModifierControl


# 노드 기본 파라미터 (헤더/declare 기본값과 같아야 한다)
WHEEL_SEP = 0.526
HALF_B = WHEEL_SEP / 2.0
MIN_WHEEL = 0.02
RATIO_MAX_LIN = 0.35
RATIO_MAX_ANG = 0.25

EPS = 1e-6


def max_wheel(v, w):
    return max(abs(v - w * HALF_B), abs(v + w * HALF_B))


class Harness(Node):
    def __init__(self):
        super().__init__('vm_verify_harness')
        self.rx = []
        self.rx_lock = threading.Lock()

        # [주의] 큐를 얕게 잡으면 부하가 걸릴 때 하네스 쪽에서 먼저 유실이 난다.
        # 그러면 "노드가 메시지를 흘렸다" 가 아니라 "내 큐가 넘쳤다" 를 측정하게 된다.
        # (실제로 sim 스택과 같이 돌릴 때 depth 50/200 으로는 400Hz 에서도 유실이 났다.)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_adjusted', 2000)
        tl = QoSProfile(
            depth=10,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_ctrl = self.create_publisher(ModifierControl, '/velocity_modifier/control', tl)
        self.pub_status = self.create_publisher(String, '/robot_status', 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 2000)

    def _on_cmd(self, msg):
        with self.rx_lock:
            self.rx.append((msg.linear.x, msg.angular.z))

    # --- helpers -------------------------------------------------------
    def clear(self):
        with self.rx_lock:
            self.rx.clear()

    def got(self):
        with self.rx_lock:
            return list(self.rx)

    def wait_peers(self, timeout=15.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if (self.pub_cmd.get_subscription_count() > 0
                    and self.pub_ctrl.get_subscription_count() > 0
                    and self.pub_status.get_subscription_count() > 0
                    and self.count_publishers('/cmd_vel') > 0):
                time.sleep(0.5)   # 매칭 직후 안정화
                return True
            time.sleep(0.1)
        return False

    def set_mode(self, ctype, lin, ang):
        m = ModifierControl()
        m.command_type = ctype
        m.linear_value = float(lin)
        m.angular_value = float(ang)
        self.pub_ctrl.publish(m)
        time.sleep(0.3)

    def set_status(self, s, n=1):
        for _ in range(n):
            msg = String()
            msg.data = s
            self.pub_status.publish(msg)
            time.sleep(0.05)
        time.sleep(0.2)

    def send(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_cmd.publish(t)

    def roundtrip(self, v, w, timeout=3.0):
        """cmd 하나 보내고 결과 하나 받는다."""
        self.clear()
        self.send(v, w)
        t0 = time.time()
        while time.time() - t0 < timeout:
            g = self.got()
            if g:
                return g[0]
            time.sleep(0.01)
        raise AssertionError(f'no /cmd_vel output for input ({v}, {w})')


results = []


def check(name, cond, detail=''):
    results.append((name, bool(cond), detail))
    mark = 'PASS' if cond else 'FAIL'
    print(f'  [{mark}] {name}' + (f'   {detail}' if detail else ''))
    return bool(cond)


def close(a, b, tol=1e-4):
    return abs(a - b) <= tol


def curvature_same(vin, win, vout, wout, tol=1e-3):
    """v/w 비 보존 확인. 외적으로 판정 (0 나눗셈 회피)."""
    return abs(vin * wout - win * vout) <= tol * max(1.0, abs(vin), abs(win))


def main():
    log_path = '/tmp/vm_verify_node.log'
    logf = open(log_path, 'w')
    env = dict(os.environ)
    env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
    proc = subprocess.Popen(
        ['ros2', 'run', 'velocity_modifier', 'velocity_modifier_node'],
        stdout=logf, stderr=subprocess.STDOUT, env=env, preexec_fn=os.setsid)

    rclpy.init()
    h = Harness()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(h)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    try:
        if not h.wait_peers():
            print('FATAL: velocity_modifier 노드와 연결되지 않음')
            return 2

        print('\n=== C1. 상한 적용 시 곡률(v/w) 보존 ===')
        # 기본 모드(STANDARD_LIMIT, 상한 무한) -> 통과
        o = h.roundtrip(0.5, 0.3)
        check('기본 상태 passthrough', close(o[0], 0.5) and close(o[1], 0.3), f'out={o}')

        # STANDARD_LIMIT, linear 가 구속
        h.set_mode(ModifierControl.TYPE_SPEED_LIMIT, 0.2, 0.3)
        o = h.roundtrip(0.5, 0.3)
        check('STANDARD_LIMIT linear 구속: (0.5,0.3)->(0.2,0.12)',
              close(o[0], 0.2) and close(o[1], 0.12), f'out={o}')
        check('STANDARD_LIMIT 곡률 보존', curvature_same(0.5, 0.3, *o), f'out={o}')

        # STANDARD_LIMIT, angular 가 구속
        h.set_mode(ModifierControl.TYPE_SPEED_LIMIT, 0.6, 0.1)
        o = h.roundtrip(0.5, 0.3)
        check('STANDARD_LIMIT angular 구속: (0.5,0.3)->(0.1667,0.1)',
              close(o[0], 0.5 / 3.0) and close(o[1], 0.1), f'out={o}')
        check('STANDARD_LIMIT 곡률 보존 (angular 구속)',
              curvature_same(0.5, 0.3, *o), f'out={o}')

        # 상한 이하면 손대지 않는다
        o = h.roundtrip(0.3, 0.05)
        check('상한 이하 지령은 그대로', close(o[0], 0.3) and close(o[1], 0.05), f'out={o}')

        # STANDARD_SCALE
        h.set_mode(ModifierControl.TYPE_SPEED_SCALE, 0.5, 0.0)
        o = h.roundtrip(0.5, 0.3)
        check('STANDARD_SCALE 0.5: (0.5,0.3)->(0.25,0.15)',
              close(o[0], 0.25) and close(o[1], 0.15), f'out={o}')
        check('STANDARD_SCALE 곡률 보존', curvature_same(0.5, 0.3, *o), f'out={o}')

        # RATIO_LIMIT_SCALE
        h.set_mode(ModifierControl.TYPE_SPEED_LIMIT_SCALE, 0.2, 0.3)
        o = h.roundtrip(0.5, 0.3)
        check('RATIO_LIMIT_SCALE: (0.5,0.3)->(0.2,0.12)',
              close(o[0], 0.2) and close(o[1], 0.12), f'out={o}')
        o = h.roundtrip(0.1, 0.5)
        check('RATIO_LIMIT_SCALE angular 구속: (0.1,0.5)->(0.06,0.3)',
              close(o[0], 0.06) and close(o[1], 0.3), f'out={o}')
        check('RATIO_LIMIT_SCALE 곡률 보존', curvature_same(0.1, 0.5, *o), f'out={o}')

        # 정지 지령은 어떤 모드에서도 0
        for name, ct, a, b in [
                ('STANDARD_LIMIT', ModifierControl.TYPE_SPEED_LIMIT, 0.2, 0.3),
                ('STANDARD_SCALE', ModifierControl.TYPE_SPEED_SCALE, 0.5, 0.0),
                ('RATIO_LIMIT_SCALE', ModifierControl.TYPE_SPEED_LIMIT_SCALE, 0.2, 0.3)]:
            h.set_mode(ct, a, b)
            o = h.roundtrip(0.0, 0.0)
            check(f'정지 지령 보존 ({name})', close(o[0], 0.0) and close(o[1], 0.0), f'out={o}')

        print('\n=== C2. 회복 구간 데드밴드 보정 (바퀴 속도 기준) ===')
        # 상한을 무한대로 되돌려 C2 를 순수하게 본다
        h.set_mode(ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9)
        h.set_status('RECOVERY_RUNNING', 3)

        # (a) 현장 회귀 케이스: 제자리 선회. 바퀴는 충분히 돌고 있으므로 개입 금지
        vin, win = -0.0132, -0.2736
        o = h.roundtrip(vin, win)
        mw = max_wheel(vin, win)
        check(f'제자리 선회 지령에 개입 안 함 (max_wheel={mw:.4f} > {MIN_WHEEL})',
              close(o[0], vin, 1e-6) and close(o[1], win, 1e-6), f'out={o}')

        # (b) 거의 직진인 미소 지령: 배율 폭주 없어야 함 (예전 0.30 = 26배)
        vin, win = 0.0116, 0.00015
        o = h.roundtrip(vin, win)
        mw = max_wheel(vin, win)
        exp = MIN_WHEEL / mw
        check(f'미소 직진 지령 배율 폭주 없음 (기대 배율 {exp:.3f})',
              close(o[0], vin * exp, 1e-5) and o[0] < 0.03, f'out={o}')
        check('미소 직진 지령 곡률 보존', curvature_same(vin, win, *o, tol=1e-5), f'out={o}')

        # (c) 순수 직진 미소 지령 -> 빠른 쪽 바퀴가 딱 데드밴드
        vin, win = 0.005, 0.0
        o = h.roundtrip(vin, win)
        check('순수 직진 0.005 -> 0.02 (바퀴=데드밴드)',
              close(o[0], MIN_WHEEL, 1e-5) and close(o[1], 0.0, 1e-9), f'out={o}')

        # (d) 곡선 미소 지령 -> 곡률 보존 + 빠른 바퀴 = 데드밴드
        vin, win = 0.004, 0.01
        o = h.roundtrip(vin, win)
        check('곡선 미소 지령 곡률 보존', curvature_same(vin, win, *o, tol=1e-5), f'out={o}')
        check(f'보정 후 빠른 바퀴 = {MIN_WHEEL}',
              close(max_wheel(*o), MIN_WHEEL, 1e-5), f'max_wheel={max_wheel(*o):.5f}')

        # (e) 충분히 빠른 지령엔 개입 금지
        vin, win = 0.3, 0.1
        o = h.roundtrip(vin, win)
        check('충분히 빠른 지령에 개입 안 함',
              close(o[0], vin, 1e-6) and close(o[1], win, 1e-6), f'out={o}')

        # (f) 정지 지령을 억지로 움직이지 않는다
        o = h.roundtrip(0.0, 0.0)
        check('회복 중 정지 지령 보존', close(o[0], 0.0) and close(o[1], 0.0), f'out={o}')

        # (g) 보정은 절대 감속시키지 않는다 (net > 1.0 가드)
        slow_ok = True
        detail = ''
        for vin, win in [(0.001, 0.0), (0.0, 0.01), (0.003, -0.02), (0.008, 0.004),
                         (-0.002, 0.005), (0.0001, 0.0001)]:
            o = h.roundtrip(vin, win)
            if max_wheel(*o) + 1e-9 < max_wheel(vin, win):
                slow_ok = False
                detail = f'in=({vin},{win}) out={o}'
                break
        check('보정이 감속을 유발하지 않음', slow_ok, detail)

        # (h) 회복 해제 후에는 보정 안 함
        h.set_status('RECOVERY_SUCCESS', 3)
        vin, win = 0.005, 0.0
        o = h.roundtrip(vin, win)
        check('회복 해제 후 미소 지령 그대로',
              close(o[0], vin, 1e-6) and close(o[1], win, 1e-6), f'out={o}')

        print('\n=== C3. 콜백 직렬화: 순서/유실 ===')
        # 실제 컨트롤러(FollowPath)는 20Hz 로 cmd_vel 을 낸다. 여기서는 그 20배(400Hz)와
        # 100배(2000Hz)로 밀어넣어 직렬화가 큐를 밀리게 하지 않는지 본다.
        # (페이싱 없이 무한 속도로 쏘면 구독 큐 KEEP_LAST(10) 가 넘쳐 유실되는데,
        #  그건 콜백 그룹이 아니라 QoS 의 성질이라 이 검증의 대상이 아니다.)
        h.set_mode(ModifierControl.TYPE_SPEED_LIMIT, 1e9, 1e9)
        h.set_status('IDLE', 2)

        for hz in (400.0, 2000.0):
            N = 1000
            period = 1.0 / hz
            h.clear()
            t0 = time.perf_counter()
            for i in range(N):
                h.send(0.0001 * (i + 1), 0.0)
                nxt = t0 + (i + 1) * period
                while time.perf_counter() < nxt:
                    pass
            send_dt = time.perf_counter() - t0
            t1 = time.time()
            while time.time() - t1 < 10.0:
                if len(h.got()) >= N:
                    break
                time.sleep(0.02)
            g = h.got()
            check(f'{int(hz)}Hz x {N}개 유실 없음 (수신 {len(g)}, {send_dt*1000:.0f}ms)',
                  len(g) == N)
            mono = all(g[i][0] < g[i + 1][0] + 1e-12 for i in range(len(g) - 1))
            first_bad = next(
                (i for i in range(len(g) - 1) if g[i][0] >= g[i + 1][0] + 1e-12), None)
            check(f'{int(hz)}Hz 순서 역전 없음', mono,
                  '' if mono else f'idx {first_bad}: {g[first_bad]} -> {g[first_bad+1]}')

        # 정지 지령이 이전 지령에 덮이지 않는지 (주행/정지 교대, 400Hz)
        pairs = 300
        period = 1.0 / 400.0
        h.clear()
        t0 = time.perf_counter()
        for k in range(pairs * 2):
            h.send(0.30 if k % 2 == 0 else 0.0, 0.0)
            nxt = t0 + (k + 1) * period
            while time.perf_counter() < nxt:
                pass
        t1 = time.time()
        while time.time() - t1 < 10.0:
            if len(h.got()) >= pairs * 2:
                break
            time.sleep(0.02)
        g = h.got()
        exact = (len(g) == pairs * 2
                 and all(close(g[i][0], 0.30 if i % 2 == 0 else 0.0) for i in range(len(g))))
        bad = next((i for i in range(len(g))
                    if not close(g[i][0], 0.30 if i % 2 == 0 else 0.0)), None)
        check(f'주행/정지 교대 {pairs}쌍 순서 그대로 (수신 {len(g)})', exact,
              '' if exact else f'첫 불일치 idx={bad}')
        check('마지막 출력이 정지', len(g) > 0 and close(g[-1][0], 0.0),
              f'last={g[-1] if g else None}')

        print('\n=== C4. 로그 위생 ===')
        h.set_status('DRIVING', 10)
        h.set_status('IDLE', 10)
        time.sleep(1.0)
        logf.flush()
        with open(log_path) as f:
            log = f.read()
        check('정상 상태에서 "unknown command" 로그 없음',
              'unknown command' not in log)
        check('cmd_vel 마다 INFO 로그를 쏟지 않음 (1▶/2▶ 없음)',
              '1▶' not in log and '2▶' not in log)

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
        executor.shutdown()
        spin.join(timeout=3.0)
        h.destroy_node()
        rclpy.shutdown()

    n_fail = sum(1 for _, ok, _ in results if not ok)
    print('\n' + '=' * 60)
    print(f'velocity_modifier: {len(results) - n_fail}/{len(results)} 통과')
    if n_fail:
        print('실패 항목:')
        for name, ok, detail in results:
            if not ok:
                print(f'  - {name}  {detail}')
    print(f'노드 로그: {log_path}')
    return 1 if n_fail else 0


if __name__ == '__main__':
    sys.exit(main())
