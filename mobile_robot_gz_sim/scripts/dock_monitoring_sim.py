#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 OP 검증 H2] 도킹 모니터링 흉내 — 현장 winros_bridge_to_dock 처럼 ros2_dock_monitoring_data 를 0.1 s 마다 발행한다.

플래그 파일(파라미터 flag_file)이 있으면 ros_dock_docking=1, 없으면 0. 파일은 하네스 relay 가
dwell(이적재 흉내)의 도킹 구간 동안 만들고 지운다. 도킹이 끝나면 ros_dock_docking_complete=1 로 둔다.
field_stack.launch.py 가 SIM_DOCK_FLAG_DIR 환경변수가 있을 때만 띄운다.
"""
import os

import rclpy
from docking_monitoring_msgs.msg import DockingMonitoring
from rclpy.node import Node


class DockMonitoringSim(Node):
    def __init__(self):
        super().__init__('dock_monitoring_sim')
        self.flag_file = self.declare_parameter('flag_file', '').value
        self.pub = self.create_publisher(DockingMonitoring, 'ros2_dock_monitoring_data', 10)
        self.docking = False
        self.complete = False
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'도킹 흉내: 플래그 파일 {self.flag_file}')

    def tick(self):
        d = bool(self.flag_file) and os.path.exists(self.flag_file)
        if d != self.docking:
            self.get_logger().info(f"[dock_sim] 도킹 {'시작' if d else '끝'}")
            if not d:
                self.complete = True
            else:
                self.complete = False
            self.docking = d
        m = DockingMonitoring()
        m.ros_dock_cmd_seq_num = 0
        m.ros_dock_error_code = 0
        m.ros_dock_docking = d
        m.ros_dock_docking_complete = self.complete
        self.pub.publish(m)


def main():
    rclpy.init()
    n = DockMonitoringSim()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
