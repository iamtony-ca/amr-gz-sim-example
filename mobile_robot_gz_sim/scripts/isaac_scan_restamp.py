#!/usr/bin/env python3
"""[isaac_fleet_ws carto] Isaac PhysX lidar LaserScan 의 header.stamp 를 '첫 광선 시각' 으로 옮겨 다시 낸다 (cartographer 입력 전용, sim 전용 어댑터).

왜: Isaac PhysX lidar (회전형 12.5 Hz) 는 광선을 색인 순서대로 여러 물리 스텝에 걸쳐 쏘고, 한 바퀴가 차면 **그때의 sim 시각** 을 stamp 로 낸다
(= 마지막 광선 시각 근처). time_increment 는 1.089e-4 s (541 빔 → 0.0589 s 스윕). cartographer (msg_conversion.cpp) 는 ROS 규약대로
stamp = 첫 광선, 광선 i = stamp + i·time_increment 로 해석하므로, 실제보다 약 65 ms 늦은 자세로 점을 펼친다 → 회전 0.6 rad/s 에서 약 2°,
grid34 교차로 회전 뒤 0.3–0.9 m 잘못된 매칭 (carto/runs/smoke_b). carto/scan_timing_probe.py 실측 (runs/scantiming):
  광선 묶음 중심 45/135/225/315/405/495 → stamp 대비 −0.060/−0.048/−0.040/−0.032/−0.024/−0.012 s (f_scan; b_scan 같음, 4 ms 격자)
  → 첫 광선 ≈ stamp − (N−1)·time_increment − 0.005 s.
gz (gpu_lidar) 는 한 순간에 렌더하므로 이 문제가 없었다. AMCL·costmap·merger 는 원래 토픽을 그대로 본다 (이 노드는 carto 판에서만 뜬다).
Isaac 쪽 (run_fleet.py ROS2PublishLaserScan.timeStamp) 이 첫 광선 시각을 내게 되면 이 노드는 필요 없다 (ISF_CARTO_SCAN_RESTAMP=0).

  python3 isaac_scan_restamp.py [--pair f_scan:f_scan_carto --pair b_scan:b_scan_carto] [--extra 0.005]
"""
import argparse
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Duration, Time
from sensor_msgs.msg import LaserScan

ap = argparse.ArgumentParser()
ap.add_argument('--pair', action='append', default=[], metavar='IN:OUT', help='기본 f_scan:f_scan_carto, b_scan:b_scan_carto')
ap.add_argument('--extra', type=float, default=0.005, help='마지막 광선과 stamp 사이 (s, 실측 ~5 ms)')
a, _ = ap.parse_known_args()
pairs = [p.split(':', 1) for p in (a.pair or ['f_scan:f_scan_carto', 'b_scan:b_scan_carto'])]


class R(Node):
    def __init__(self):
        super().__init__('isf_scan_restamp')
        self.pubs = []
        for i, (src, dst) in enumerate(pairs):
            pub = self.create_publisher(LaserScan, dst, qos_profile_sensor_data)
            self.create_subscription(LaserScan, src, self._mk(pub), qos_profile_sensor_data)
            self.get_logger().info(f'{src} -> {dst}: stamp -= (N-1)*time_increment + {a.extra:.4f} s')

    def _mk(self, pub):
        def cb(m):
            shift = max(0, len(m.ranges) - 1) * float(m.time_increment) + a.extra
            t = Time.from_msg(m.header.stamp) - Duration(nanoseconds=int(round(shift * 1e9)))
            m.header.stamp = t.to_msg()
            pub.publish(m)
        return cb


rclpy.init()
n = R()
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
