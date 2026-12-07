#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-03 sim 개선안 2] RECOVERY 중 global costmap footprint_padding 도 낮춘다 (roi_range_manager 의 local 토글과 같은 방식).

현장 roi_range_manager_node(amhs navigation_manager)는 /robot_status 가 RECOVERY_RUNNING/SUCCESS/FAILURE 이면
/local_costmap/local_costmap footprint_padding 을 0.0, 그 밖에는 0.001 로 바꾼다. global(0.02)은 그대로라
옆 벽 5~8 cm 에서 RecoveryGridBased1(Smac)이 'Start occupied' 로 시작을 거부한다 (S3b).
이 노드는 같은 규칙을 global 에 적용한다 — sim 시험용 (amhs 불변).

    ROS_DOMAIN_ID=43 python3 recovery_global_padding.py [--recovery 0.0] [--normal 0.02]
"""
import argparse

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from std_msgs.msg import String

RECOVERY_STATES = {'RECOVERY_RUNNING', 'RECOVERY_SUCCESS', 'RECOVERY_FAILURE'}


class Toggle(Node):
    def __init__(self, rec, normal, target):
        super().__init__('recovery_global_padding_sim')
        self.rec, self.normal = rec, normal
        self.cur = None
        self.cli = self.create_client(SetParameters, f'{target}/set_parameters')
        self.create_subscription(String, '/robot_status', self.on_status, 10)

    def on_status(self, m):
        want = self.rec if m.data in RECOVERY_STATES else self.normal
        if want == self.cur or not self.cli.service_is_ready():
            return
        req = SetParameters.Request()
        req.parameters = [Parameter(name='footprint_padding',
                                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=want))]
        self.cli.call_async(req)
        self.get_logger().info(f'[{m.data}] global footprint_padding -> {want:.3f}')
        self.cur = want


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--recovery', type=float, default=0.0)
    ap.add_argument('--normal', type=float, default=0.02)
    ap.add_argument('--target', default='/global_costmap/global_costmap')
    a = ap.parse_args()
    rclpy.init()
    n = Toggle(a.recovery, a.normal, a.target)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
