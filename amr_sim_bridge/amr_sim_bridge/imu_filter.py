"""[isaac_fleet_ws] 선택 노드 (기본 꺼짐). 원본 prev_sim imu_filter.py (sha256 1a972364…).
바꾼 점: Biquad 를 filters.py 로 분리(ROS 없이 시험), 기본 입력 /imu_raw · sample_hz 50 (Isaac run_fleet --imu-hz 50).
Isaac 판에서 쓰려면 Isaac 이 /imu 대신 /imu_raw 로 내야 한다 (run_fleet.py 에는 아직 그런 인자가 없다 — CAD_PLAN 3.2:
먼저 Isaac IMU 필터 폭 --imu-acc-filter 로 해결하고, 안 될 때만 이 노드).

원문: imu_filter: gz IMU (/sim/imu_raw) -> /imu with a low-pass on linear_acceleration (integrator G10, sim-only).

Why: with rigid wheel/caster contacts (DART, 2 ms step) the gz IMU acceleration carries contact chatter:
std 1.0-1.2 m/s^2, peaks 6-10 m/s^2 while driving 0.3 m/s or turning 0.5 rad/s (at rest 0.005).
Touching casters or sphere wheels did not help (experiment in docs/sim_architecture.md G10).  The real
WT901C filters on the device and its acceleration is smooth; cartographer uses it (use_imu_data=true).

Filter: 2nd-order Butterworth low-pass (bilinear, `cutoff_hz`, default 5 Hz) per axis on
linear_acceleration only.  angular_velocity, orientation, covariances, header (stamp, frame imu_frame)
are passed unchanged.  cutoff_hz <= 0: pass-through.  Offline on recorded sim data: 0.3 m/s straight
std 1.00/1.11/0.97 -> 0.35/0.31/0.37 m/s^2 (x/y/z), 0.5 rad/s turn y 1.23 -> 0.40.
"""
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from amr_sim_bridge.filters import Biquad


class ImuFilter(Node):
    def __init__(self):
        super().__init__('imu_filter')
        self.declare_parameter('input_topic', '/imu_raw')
        self.declare_parameter('output_topic', '/imu')
        self.declare_parameter('cutoff_hz', 5.0)
        self.declare_parameter('sample_hz', 50.0)      # Isaac run_fleet --imu-hz (prev_sim gz: 100)
        fc = float(self.get_parameter('cutoff_hz').value)
        fs = float(self.get_parameter('sample_hz').value)
        self.filters = [Biquad(fc, fs) for _ in range(3)] if 0.0 < fc < fs / 2.0 else None
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(Imu, self.get_parameter('output_topic').value, q)
        self.create_subscription(Imu, self.get_parameter('input_topic').value, self._cb, q)
        self.get_logger().info('imu_filter: %s -> %s, accel low-pass %s' % (
            self.get_parameter('input_topic').value, self.get_parameter('output_topic').value,
            ('Butterworth-2 %.1f Hz @ %.0f Hz' % (fc, fs)) if self.filters else 'OFF (pass-through)'))

    def _cb(self, m):
        if self.filters is not None:
            a = m.linear_acceleration
            a.x = self.filters[0](a.x)
            a.y = self.filters[1](a.y)
            a.z = self.filters[2](a.z)
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ImuFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
