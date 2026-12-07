"""[N12 12-07] 바퀴 명령 시한 (현장 Roboteq 시리얼 watchdog RWD 1000 ms 흉내) — sim 전용, 기본 꺼짐 (하네스 SIM_CMD_TIMEOUT).

현장: roboteq 드라이버 EEPROM RWD 1000 ms (11-03 확인, TODO_FIELD F37). 새 시리얼 명령이 1 s 안 오면 드라이버가 모터를 세운다.
sim: gz DiffDrive·Isaac run_fleet 은 마지막 cmd_vel 을 계속 따른다 → 명령이 끊기면 (노드 사망·멈춤) 그 속도로 계속 간다.
이 노드: 입력 (바퀴로 가던 토픽 — /cmd_vel, emu 면 /cmd_vel_plc) 을 그대로 출력 (/cmd_vel_wd) 으로 넘기고,
마지막 입력 뒤 timeout (sim 시간, use_sim_time) 이 지나면 0 을 한 번 + 그동안 10 Hz 로 낸다. 새 입력이 오면 다시 그대로 넘긴다.
시뮬레이터 쪽은 출력 토픽을 바퀴 명령으로 받는다 (gz: spawn_robot 브리지 ros_topic_name, Isaac: run_fleet --cmd-topic).
"""
import rclpy
import rclpy.executors
from rclpy.node import Node
from geometry_msgs.msg import Twist

from amr_sim_bridge.common import qos


class WatchdogLogic:
    """ROS 없이 시험할 수 있는 판정. t 는 초 (sim 시간)."""

    def __init__(self, timeout):
        if not timeout > 0:
            raise ValueError(f'timeout={timeout} (> 0)')
        self.timeout = float(timeout)
        self.last = None          # 마지막 입력 시각
        self.tripped = False

    def on_input(self, t):
        """입력이 왔다 → 그대로 넘긴다. 반환: 시한이 풀렸으면 True (로그용)."""
        was = self.tripped
        self.last = t; self.tripped = False
        return was

    def on_tick(self, t):
        """주기 점검. 반환: (0 을 낼지, 이번에 막 걸렸는지)."""
        if self.last is None:
            return False, False       # 아직 입력이 한 번도 없으면 아무것도 안 낸다 (시뮬레이터 기본 0)
        if t - self.last > self.timeout:
            new = not self.tripped
            self.tripped = True
            return True, new
        return False, False


class CmdWatchdog(Node):
    def __init__(self):
        super().__init__('cmd_watchdog')
        self.declare_parameter('input_topic', 'cmd_vel')
        self.declare_parameter('output_topic', 'cmd_vel_wd')
        self.declare_parameter('timeout', 1.0)
        self.declare_parameter('check_rate_hz', 20.0)
        self.declare_parameter('zero_rate_hz', 10.0)
        self.logic = WatchdogLogic(float(self.get_parameter('timeout').value))
        self.pub = self.create_publisher(Twist, self.get_parameter('output_topic').value, qos('reliable', 10))
        self.create_subscription(Twist, self.get_parameter('input_topic').value, self._cb, qos('reliable', 10))
        self.zero_period = 1.0 / float(self.get_parameter('zero_rate_hz').value)
        self.last_zero = None
        self.trips = 0
        self.create_timer(1.0 / float(self.get_parameter('check_rate_hz').value), self._tick)
        self.get_logger().info('[cmd_watchdog] %s -> %s, timeout %.2f s (sim time %s)' % (
            self.get_parameter('input_topic').value, self.get_parameter('output_topic').value, self.logic.timeout,
            self.get_parameter('use_sim_time').value))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb(self, msg):
        if self.logic.on_input(self._now()):
            self.get_logger().info('[cmd_watchdog] 명령 다시 옴 — 시한 풂')
        self.pub.publish(msg)

    def _tick(self):
        t = self._now()
        zero, new = self.logic.on_tick(t)
        if not zero:
            self.last_zero = None
            return
        if new:
            self.trips += 1
            self.get_logger().warn('[cmd_watchdog] %.2f s 동안 명령 없음 — 바퀴 명령 0 (시한 걸림 %d 번째)' % (self.logic.timeout, self.trips))
        if new or self.last_zero is None or t - self.last_zero >= self.zero_period:
            self.pub.publish(Twist()); self.last_zero = t


def main(args=None):
    rclpy.init(args=args)
    node = CmdWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
