#!/usr/bin/env python3
"""SICK safety PLC 대체 노드 (sim 전용).

현장 스택에서 `safety_plc` 노드가 하는 일 중, 나머지 노드들이 실제로 의존하는
부분만 흉내낸다. 실물 PLC/안전 스캐너가 없는 sim 에서 이게 없으면:

  - BT 의 CheckSafetyPlcCondition 이 protective_front/rear 를 못 받아 통과하지 못하고
  - nav_safety_manager 가 set_area 서비스 응답을 못 받아 재시도만 반복한다.

동작:
  1. /ros2_safety_plc_status_data (SafetyPlcMonitoring) 10Hz 발행
     - protective_front / protective_rear = True (= 안전 영역에 사람/장애물 없음)
     - range1~range6 은 현재 area 에 대응하는 패턴으로 발행
  2. set_area (safety_plc_interfaces/SetArea) 서비스 제공
     nav_safety_manager 는 set_area(N) 호출 뒤 range1~6 이 아래 패턴으로 바뀌는지
     검증한다 (nav_safety_manager_node.py 의 EXPECTED_RANGES 와 동일해야 한다).
       set_area(1) -> [True,  False, True,  False, True,  False]
       set_area(0) -> [False, True,  False, True,  False, True ]

실제 안전 로직(감속/정지)은 흉내내지 않는다. 안전 기능 검증용이 아니라, 현장과
같은 노드 구성으로 navigation 흐름을 돌려보기 위한 스텁이다.
"""

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from safety_plc_interfaces.srv import SetArea
from safety_plc_monitoring_msgs.msg import SafetyPlcMonitoring

EXPECTED_RANGES = {
    1: [True, False, True, False, True, False],
    0: [False, True, False, True, False, True],
}


class SafetyPlcSim(Node):
    def __init__(self):
        super().__init__('safety_plc_sim')
        cbg = ReentrantCallbackGroup()

        self.declare_parameter('initial_area', 1)
        self.declare_parameter('publish_rate_hz', 10.0)
        # 장애물 감지 상황을 흉내내고 싶을 때 런타임에 False 로 바꾸면
        # BT 의 CheckSafetyPlcCondition 이 걸린다.
        self.declare_parameter('protective_ok', True)

        self.area = int(self.get_parameter('initial_area').value)
        if self.area not in EXPECTED_RANGES:
            self.get_logger().warn(f'initial_area={self.area} 는 0/1 이 아니다. 1 로 둔다.')
            self.area = 1

        self.pub = self.create_publisher(
            SafetyPlcMonitoring, '/ros2_safety_plc_status_data', 10)
        self.srv = self.create_service(
            SetArea, 'set_area', self._set_area_cb, callback_group=cbg)

        period = 1.0 / float(self.get_parameter('publish_rate_hz').value)
        self.create_timer(period, self._publish, callback_group=cbg)

        self.get_logger().info(
            f'safety_plc_sim 시작 (area={self.area}, '
            f'protective_ok={self.get_parameter("protective_ok").value})')

    def _set_area_cb(self, request, response):
        if request.input in EXPECTED_RANGES:
            self.area = int(request.input)
            self.get_logger().info(f'set_area({request.input}) -> area={self.area}')
        else:
            self.get_logger().warn(f'set_area({request.input}): 모르는 값, area 유지')
        response.output = request.input
        return response

    def _publish(self):
        ok = bool(self.get_parameter('protective_ok').value)
        m = SafetyPlcMonitoring()
        # 안전 상태 (실물에서 사람/장애물이 없을 때의 값)
        m.protective_front = ok
        m.protective_rear = ok
        m.warning_front = ok
        m.warning_rear = ok
        m.monitor_status = True
        m.encoder_status = True

        r = EXPECTED_RANGES[self.area]
        m.range1, m.range2, m.range3, m.range4, m.range5, m.range6 = r
        self.pub.publish(m)


def main():
    rclpy.init()
    node = SafetyPlcSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
