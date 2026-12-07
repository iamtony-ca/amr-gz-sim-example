#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 OP 검증 H3] /tracked_pose 공급 — amcl 트랙에서 nav_stuck_manager 가 쓸 자세.

현장은 cartographer 가 /tracked_pose 를 낸다. 복수대 하네스는 amcl 이라 이 토픽이 없어서
nav_stuck_manager 가 아무것도 하지 않는다. TF global_frame→base_frame 을 10 Hz 로 읽어 PoseStamped 로 낸다.
"""
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time


class TrackedPoseSim(Node):
    def __init__(self):
        super().__init__('tracked_pose_sim')
        self.gf = self.declare_parameter('global_frame', 'map').value
        self.bf = self.declare_parameter('base_frame', 'base_link').value
        self.buf = tf2_ros.Buffer()
        self.lis = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, '/tracked_pose', 10)
        self.create_timer(0.1, self.tick)
        self.warned = False

    def tick(self):
        try:
            t = self.buf.lookup_transform(self.gf, self.bf, Time())
        except Exception as e:      # TF 가 아직 없을 때
            if not self.warned:
                self.get_logger().warn(f'TF {self.gf}->{self.bf} 없음: {e}')
                self.warned = True
            return
        m = PoseStamped()
        m.header.stamp = t.header.stamp
        m.header.frame_id = self.gf
        m.pose.position.x = t.transform.translation.x
        m.pose.position.y = t.transform.translation.y
        m.pose.position.z = t.transform.translation.z
        m.pose.orientation = t.transform.rotation
        self.pub.publish(m)


def main():
    rclpy.init()
    n = TrackedPoseSim()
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
