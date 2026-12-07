#!/usr/bin/env python3
"""[11-02 SAFE0] sim 용 Safety PLC 에뮬레이터 — 현장 Flexi Soft 로직 + nanoScan3 ×2 필드 + roboteq 게이팅.

현장 구성                                         이 노드
------------------------------------------------  ----------------------------------------------
nanoScan3 앞/뒤 (16 필드, case 표)                 /f_scan /b_scan 을 현장 필드 (JSON) 와 비교
                                                   → OSSD (protective) / UO3 (warning), multiple sampling 2x
Flexi Soft CPU 로직 + MOC1 속도 감시                case 선택 (Narrow/Docking/Trans 비트, 방향, 속도 ID),
                                                   Driving STO = Off-delay 3 s (EMS ∧ bumper ∧ 앞 OSSD ∧ 뒤 OSSD)
safety_plc_node (TCP 9100 ↔ ROS)                   /ros2_safety_plc_status_data (10 Hz), set_area 서비스
                                                   (입력 0–6 대응·verify 로그 현장 코드 그대로)
sick_safetyscanners2 드라이버                       /safety_field_data (front/rear), /output_paths
roboteq 드라이버 cmdvel_callback 게이팅             /cmd_vel → (protective 0, warning 0.20 m/s, STO 0) → /cmd_vel_plc
                                                   (SIM_SAFETY_PLC=emu 일 때 gz 브리지가 /cmd_vel_plc 를 바퀴로 보낸다)

필드 데이터: config/safety_plc/nanoscan3_fields_1102.json (scripts/verify/safety_fields/make_field_config.py 로 생성).
로직 근거·한계: scripts/verify/safety_fields/SAFETY_FIELDS_1102.md, SAFETY_PLC_EMU.md.

런타임 시험용 파라미터 (ros2 param set /safety_plc_emu ...):
  ems_ok / bumper_ok (False → Reset enable 끊김 → STO 3 s 뒤), docking (게이트웨이 bit5, ROS 현장 코드는 안 씀),
  force_protective_front / force_protective_rear (True → 그 스캐너 OSSD 강제 끊김)
"""
import os
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from safety_plc_interfaces.srv import SetArea
from safety_plc_monitoring_msgs.msg import SafetyPlcMonitoring

try:
    from sick_msgs.msg import SafetyFieldData
except ImportError:  # 드라이버 메시지가 없으면 안 낸다
    SafetyFieldData = None
try:
    from sick_safetyscanners2_interfaces.msg import OutputPaths
except ImportError:
    OutputPaths = None

import safety_plc_emu_core as C


class SafetyPlcEmu(Node):
    def __init__(self):
        super().__init__('safety_plc_emu')
        dflt_cfg = os.path.join(get_package_share_directory('mobile_robot_gz_sim'),
                                'config', 'safety_plc', 'nanoscan3_fields_1102.json')
        P = self.declare_parameter
        self.cfg_path = P('field_config', dflt_cfg).value
        self.samples = int(P('multiple_sampling', 2).value)
        self.min_points = int(P('min_points', 1).value)
        self.track = float(P('track_width', 0.526).value)      # roboteq config/*.yaml track_width
        self.warn_speed = float(P('warning_speed', 0.20).value)
        self.gate = bool(P('gate_cmd_vel', True).value)
        cmd_in = P('cmd_vel_in', 'cmd_vel').value
        cmd_out = P('cmd_vel_out', 'cmd_vel_plc').value
        self.stale_timeout = float(P('scan_stale_timeout', 1.0).value)
        rate = float(P('status_rate_hz', 10.0).value)
        self.plc = C.PlcLogic(sto_delay=float(P('sto_off_delay', 3.0).value),
                              es_delay=float(P('es_off_delay', 3.0).value),
                              standstill=float(P('standstill_speed', 0.1).value),
                              mid=float(P('speed_limit_2', 0.55).value),
                              dir_eps=float(P('direction_eps', 0.005).value))
        for name in ('ems_ok', 'bumper_ok', 'docking', 'force_protective_front', 'force_protective_rear'):
            P(name, name in ('ems_ok', 'bumper_ok'))
        self._apply_runtime_params()
        self.add_on_set_parameters_callback(self._on_params)

        self.scanners, src = C.load_fields(self.cfg_path)
        self.state = {k: C.ScannerState(self.samples) for k in self.scanners}
        self.last_scan_t = {k: None for k in self.scanners}
        self.active_fields = {k: (None, None) for k in self.scanners}
        self.get_logger().info(f'필드 {self.cfg_path} ({src.get("note", "")}) — '
                               f'multiple_sampling {self.samples}, min_points {self.min_points}, '
                               f'gate {self.gate} {cmd_in}→{cmd_out}')

        self.create_subscription(LaserScan, 'f_scan', lambda m: self._on_scan('front', m),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'b_scan', lambda m: self._on_scan('rear', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self._on_odom, 20)
        self.status_pub = self.create_publisher(SafetyPlcMonitoring, '/ros2_safety_plc_status_data', 10)
        self.sfd_pub = self.create_publisher(SafetyFieldData, 'safety_field_data', 10) if SafetyFieldData else None
        self.op_pub = self.create_publisher(OutputPaths, 'output_paths', 1) if OutputPaths else None
        self.cmd_pub = None
        if self.gate:
            self.cmd_pub = self.create_publisher(Twist, cmd_out, 10)
            self.create_subscription(Twist, cmd_in, self._on_cmd, 10)
        self.create_service(SetArea, 'set_area', self._on_set_area)
        self.create_timer(1.0 / rate, self._tick)

        self._pending = None          # (code, deadline_sec) — safety_plc_node 의 verify 흉내
        self._last = {}               # 전이 로그용
        self._now = lambda: self.get_clock().now().nanoseconds * 1e-9
        self.plc.update_motion(0.0)
        self.plc.select_case()
        self._update_active_fields()

    # ---------- 파라미터 ----------
    def _apply_runtime_params(self):
        g = lambda n: bool(self.get_parameter(n).value)  # noqa: E731
        self.plc.ems_front = self.plc.ems_rear = g('ems_ok')
        self.plc.bumper = g('bumper_ok')
        self.plc.bits[C.BIT_DOCKING] = g('docking')
        self.force = {'front': g('force_protective_front'), 'rear': g('force_protective_rear')}

    def _on_params(self, params):
        for p in params:
            if p.name in ('ems_ok', 'bumper_ok', 'docking', 'force_protective_front', 'force_protective_rear'):
                self.get_logger().warn(f'[시험] {p.name} = {p.value}')
        # 콜백 뒤에 값이 들어가므로 다음 tick 에서 반영
        self._params_dirty = True
        return SetParametersResult(successful=True)

    # ---------- 입력 ----------
    def _on_odom(self, m):
        self.plc.update_motion(float(m.twist.twist.linear.x))   # MOC1: 두 바퀴 평균 속도
        if self.plc.select_case() != self._last.get('case'):
            self._update_active_fields()

    def _update_active_fields(self):
        c = self.plc.case
        for k, s in self.scanners.items():
            self.active_fields[k] = s.fields_for_case(c)
        if self._last.get('case') is not None:
            self.get_logger().info(f'[case] {self._last["case"]} → {c} (B,C,D,E={tuple(int(x) for x in self.plc.inputs)}, '
                                   f'v={self.plc.v:+.3f}, bits N{int(self.plc.bits[0])} T{int(self.plc.bits[2])} '
                                   f'Dk{int(self.plc.bits[5])}) fields F{self.active_fields["front"]} R{self.active_fields["rear"]}')
        self._last['case'] = c

    def _on_scan(self, key, m):
        n = len(m.ranges)
        ang = m.angle_min + m.angle_increment * np.arange(n)
        rng = np.asarray(m.ranges, float)
        rng = np.where((rng >= m.range_min) & (rng <= m.range_max), rng, np.inf)
        pf, wf = self.active_fields[key]
        s = self.scanners[key]
        ph = s.intrusions(pf, ang, rng)
        wh = s.intrusions(wf, ang, rng)
        st = self.state[key]
        st.update(ph, wh, self.min_points)
        self.last_scan_t[key] = time.monotonic()
        if self.sfd_pub:
            d = SafetyFieldData()
            d.sensor_name = key
            d.protective_active = not self._prot_free(key)
            d.warning_active = not st.warn_free
            self.sfd_pub.publish(d)
        if self.op_pub:
            o = OutputPaths()
            o.status = [self._prot_free(key), st.warn_free] + [False] * 18
            o.is_safe = [True] + [False] * 19
            o.is_valid = [True, True] + [False] * 18
            o.active_monitoring_case = self.plc.case
            self.op_pub.publish(o)
        if not self._prot_free(key) and self._last.get(f'pf_{key}', True):
            self._zero_now()      # roboteq: 다음 cmd 부터 0 — sim 은 즉시 0 한 번
        self._log_edge(f'pf_{key}', self._prot_free(key), f'{key} protective', f'hits {ph} field {pf}')
        self._log_edge(f'wf_{key}', st.warn_free, f'{key} warning', f'hits {wh} field {wf}')

    def _stale(self, key):
        t = self.last_scan_t[key]
        return t is not None and time.monotonic() - t > self.stale_timeout

    def _prot_free(self, key):
        return self.state[key].prot_free and not self.force[key] and not self._stale(key)

    # ---------- cmd_vel 게이팅 ----------
    def _gated(self, v, w):
        prot = not (self._prot_free('front') and self._prot_free('rear'))
        warn = not (self.state['front'].warn_free and self.state['rear'].warn_free)
        if not self.plc.sto:
            return 0.0, 0.0
        return C.gate_wheels(v, w, self.track, prot, warn, self.warn_speed)

    def _on_cmd(self, m):
        v, w = self._gated(m.linear.x, m.angular.z)
        out = Twist()
        out.linear.x, out.angular.z = v, w
        self.cmd_pub.publish(out)

    def _zero_now(self):
        if self.cmd_pub:
            self.cmd_pub.publish(Twist())

    # ---------- set_area (safety_plc_node 흉내) ----------
    def _on_set_area(self, req, resp):
        code = int(req.input)
        ok = self.plc.set_area(code)
        self.get_logger().info(f'[set_area] input {code} → bits N{int(self.plc.bits[0])} T{int(self.plc.bits[2])} '
                               f'TL{int(self.plc.bits[4])} R{int(self.plc.bits[1])}' + ('' if ok else ' (모르는 값)'))
        self.plc.select_case()
        self._update_active_fields()
        if code in C.VERIFY_MASK:
            self._pending = (code, self._now() + 1.0)
        resp.output = req.input      # 현장 코드도 PLC 응답을 기다리지 않고 바로 돌려준다
        return resp

    # ---------- 주기 ----------
    def _tick(self):
        if getattr(self, '_params_dirty', False):
            self._params_dirty = False
            self._apply_runtime_params()
            if self.plc.select_case() != self._last.get('case'):
                self._update_active_fields()
        t = self._now()
        ff, rf = self._prot_free('front'), self._prot_free('rear')
        sto = self.plc.step(t, ff, rf)
        self._log_edge('sto', sto, 'Driving STO (True=구동 가능)', f'front {ff} rear {rf} reset {self.plc.reset_enable}')
        if self.cmd_pub and (not sto or not (ff and rf)):
            self._zero_now()
        if self._pending:
            code, dl = self._pending
            if self.plc.verify(code):
                self._pending = None
            elif t > dl:
                self.get_logger().error(f'[Retry] set_area({code}) expected bits NOT received (B,C,D,E='
                                        f'{tuple(int(x) for x in self.plc.inputs)}, case {self.plc.case}) — 현장 safety_plc_node 와 같은 거짓 실패일 수 있음')
                self._pending = None
        self.status_pub.publish(self._status(ff, rf, sto))

    def _status(self, ff, rf, sto):
        p = self.plc
        m = SafetyPlcMonitoring()
        m.ems_front, m.ems_rear, m.bumper, m.reset_press = p.ems_front, p.ems_rear, p.bumper, False
        m.protective_front, m.protective_rear = ff, rf                      # True = 정상 (OSSD ON)
        m.warning_front = not self.state['front'].warn_free                 # True = 감지 (UO3 ON) — 현장 실측 의미
        m.warning_rear = not self.state['rear'].warn_free
        m.lidar_err_front, m.lidar_err_rear = self._stale('front'), self._stale('rear')
        m.speed_level1, m.speed_level2, m.speed_level3 = bool(p.speed_id & 1), bool(p.speed_id & 2), bool(p.speed_id & 4)
        m.encoder_status = True
        m.stand_still = p.speed_id == 1
        m.monitor_status = True
        m.sto = m.driving_sto2 = sto
        m.manipulator_sto1 = m.manipulator_sto2 = p.es                      # 실제로는 TM ES 릴레이
        (m.range1, m.range2, m.range3, m.range4,
         m.range5, m.range6, m.range7, m.range8) = p.range_bits()
        m.lidar_restart_input = p.bits[C.BIT_LIDAR_RESTART]
        trans = p.bits[C.BIT_TRANS]
        sfg = (ff and rf) or not trans                                      # OR 3 (입력 2 반전)
        si4 = (self.state['front'].warn_free and self.state['rear'].warn_free) or not trans   # OR 10
        m.extra_range1 = m.extra_range2 = sfg                               # 실제로는 TM SFG 릴레이
        m.extra_range3 = m.extra_range4 = si4                               # 실제로는 TM SI4 릴레이
        # side/top/tp/teach/repeat/foup: 현장 게이트웨이에 없는 바이트 → 0
        return m

    def _log_edge(self, key, val, what, detail=''):
        prev = self._last.get(key)
        self._last[key] = val
        if prev is not None and prev != val:
            msg = f'[{what}] {prev} → {val} (case {self.plc.case}) {detail}'
            # [함정] 한 호출 지점에서 info/warn 을 번갈아 쓰면 rclpy 가 ValueError 로 노드를 죽인다 → 호출 지점을 나눈다
            if val:
                self.get_logger().info(msg)
            else:
                self.get_logger().warning(msg)


def main():
    rclpy.init()
    node = SafetyPlcEmu()
    try:
        rclpy.spin(node)   # 단일 스레드 — 콜백끼리 상태 경합 없음, CPU 도 적다 (CPU1: MultiThreaded wait-set 비용)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
