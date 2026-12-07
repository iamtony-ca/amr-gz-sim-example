"""[isaac_fleet_ws] 선택 노드 (기본 꺼짐). 원본 prev_sim odom_relay.py (sha256 25dcabf2…).
바꾼 점: 기본 입력 /odom_raw, child_frame_id base_footprint (Isaac run_fleet 의 /odom 과 같은 frame), publish_tf false.
Isaac 은 지금 /odom(공분산 0) 과 TF odom→base_footprint 를 직접 낸다. 필드 공분산이 필요한 소비자가 생기면
Isaac 이 /odom_raw 로 내게 하고(run_fleet 에 아직 인자 없음) 이 노드를 켠다. Isaac TF 를 끄지 않는 한 publish_tf 는 false.

원문: odom_relay: gz DiffDrive odom(/sim/diff_drive/odom) → 필드 형식 /odom.

- header.frame_id=odom, child_frame_id=base_link, stamp 그대로 (sim time), 약 30 Hz
- covariance: 필드 driver_dev.cpp:590-609 값. pose [7]=0.001 ([0]=0, 필드도 0), twist [0]=[7]=0.001,
  둘 다 [14]=[21]=[28]=1e6, [35]=1000
- publish_tf: cartographer 모드 false (TF 없음, 필드와 동일), amcl 모드 true (odom→base_link)
"""
import rclpy
import rclpy.executors
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

from amr_sim_bridge.common import qos

TWIST_COV = [0.0] * 36
for _i in (0, 7):
    TWIST_COV[_i] = 0.001
for _i in (14, 21, 28):
    TWIST_COV[_i] = 1e6
TWIST_COV[35] = 1000.0
POSE_COV = list(TWIST_COV)
POSE_COV[0] = 0.0          # driver_dev.cpp sets pose [0] = 0 (only [7] = 0.001)
COV = TWIST_COV            # backwards-compatible name


class OdomRelay(Node):
    def __init__(self):
        super().__init__('odom_relay')
        self.declare_parameter('input_topic', '/odom_raw')
        self.declare_parameter('output_topic', '/odom')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'base_footprint')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('override_covariance', True)
        self.declare_parameter('input_reliability', 'reliable')
        self.frame_id = self.get_parameter('frame_id').value
        self.child = self.get_parameter('child_frame_id').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.override_cov = bool(self.get_parameter('override_covariance').value)
        self.pub = self.create_publisher(Odometry, self.get_parameter('output_topic').value, qos('reliable', 10))
        self.tfb = None
        if self.publish_tf:
            from tf2_ros import TransformBroadcaster
            self.tfb = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.get_parameter('input_topic').value, self._cb,
                                 qos(self.get_parameter('input_reliability').value, 10))
        self.count = 0
        self.get_logger().info('odom_relay: %s -> %s (%s->%s) publish_tf=%s' % (
            self.get_parameter('input_topic').value, self.get_parameter('output_topic').value,
            self.frame_id, self.child, self.publish_tf))

    def _cb(self, msg):
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.child_frame_id = self.child
        out.pose.pose = msg.pose.pose
        out.twist.twist = msg.twist.twist
        if self.override_cov:
            out.pose.covariance = POSE_COV
            out.twist.covariance = TWIST_COV
        else:
            out.pose.covariance = msg.pose.covariance
            out.twist.covariance = msg.twist.covariance
        self.pub.publish(out)
        if self.tfb is not None:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.frame_id
            t.child_frame_id = self.child
            p = msg.pose.pose.position
            t.transform.translation.x = p.x
            t.transform.translation.y = p.y
            t.transform.translation.z = p.z
            t.transform.rotation = msg.pose.pose.orientation
            self.tfb.sendTransform(t)
        self.count += 1


def main(args=None):
    rclpy.init(args=args)
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
