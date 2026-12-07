#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[11-03 corner_stuck P3] sim 전용 참값 위치추정 — gz 참값 자세로 map->odom TF 를 낸다.

왜: sim AMCL 은 교차로(코너)에서 5–15 cm 어긋난다 (PENDING_DECISIONS.md:610, safe2_analysis/b0/amcl.md:78).
    코너 4 cm 재현에서는 이 오차가 재려는 효과보다 크다. 현장에는 대응 장치가 없다 (sim 전용 대체).

입력:
  - /model/<robot_name>/pose (tf2_msgs/TFMessage, gz PosePublisher → ros_gz_bridge). 모델 원점 = URDF 루트 base_footprint.
    gz 는 pose 마다 header.data 에 frame_id(부모 = 월드)·child_frame_id(모델 이름) 를 넣고, 브리지가 그것을
    TransformStamped 의 frame_id / child_frame_id 로 옮긴다 ('::' → '/'). 그래서 child_frame_id == robot_name
    (또는 '.../robot_name') 인 것을 고른다. 없고 transform 이 하나뿐이면 그것을 쓴다. 고른 결과는 처음 한 번 로그.
  - TF odom -> base_footprint (gz DiffDrive, /tf 로 브리지).
    참값 (PosePublisher 30 Hz) 과 odom (DiffDrive 30 Hz) 은 같은 sim 시각에 나오지만 브리지 도착 순서는 정해져 있지 않다.
    그래서 최근 참값 몇 개를 들고 있다가 **odom 이 그 시각까지 와 있는 가장 새 참값** 과 짝짓는다 (select_truth).
    짝이 하나도 없으면 직전 map->odom 을 그대로 다시 낸다 (map->odom 은 바퀴 미끄럼·순간이동 때만 변한다).
    [리뷰 11-03] 예전처럼 최신 참값 + 한 주기 묵은 odom 을 섞으면 주행 중 v·33 ms (0.5 m/s 에서 1.7 cm) 가 map->base 에 들어간다.
출력:
  - TF map -> odom = T_map_base(참값) * inverse(T_odom_base), rate Hz.
    stamp = 지금(sim) + transform_tolerance (AMCL 이 transform_tolerance 만큼 앞당겨 찍는 것과 같은 이유:
    최신 시각 조회가 외삽 오류로 떨어지지 않게). map->odom 은 바퀴 미끄럼만큼만 천천히 변하므로 0.1 s 앞당김의 영향은 무시할 만하다.
  - /truth_pose (geometry_msgs/PoseWithCovarianceStamped, map 좌표) — 기록용. amcl_pose 는 흉내 내지 않는다.
map 좌표 = gz 월드 좌표 - (map_offset_x, map_offset_y) (회전 없음; pose_logger.py 와 같은 규약).

AMCL 은 계속 돈다 (tf_broadcast: false). field_stack.launch.py 의 SIM_LOCALIZATION=truth 가 이 노드를 띄운다.
순수 계산 (compose_map_odom 등) 은 rclpy 없이 import 된다 — test_truth_localizer.py.
"""
import math


# ---------------------------------------------------------------- 순수 계산 (단위 시험 대상)

def wrap(a):
    """각도를 (-pi, pi] 로."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_from_yaw(yaw):
    """(x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def compose(a, b):
    """2D 강체 변환 합성 T_a * T_b. a, b = (x, y, yaw)."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return ax + c * bx - s * by, ay + s * bx + c * by, wrap(at + bt)


def inverse(a):
    """2D 강체 변환의 역."""
    ax, ay, at = a
    c, s = math.cos(at), math.sin(at)
    return -(c * ax + s * ay), -(-s * ax + c * ay), wrap(-at)


def compose_map_odom(truth_xyyaw, odom_base_xyyaw):
    """map->odom = T_map_base(참값) * inverse(T_odom_base)."""
    return compose(truth_xyyaw, inverse(odom_base_xyyaw))


def world_to_map(world_xyyaw, map_offset_x=0.0, map_offset_y=0.0):
    """gz 월드 → map (평행이동만)."""
    return world_xyyaw[0] - map_offset_x, world_xyyaw[1] - map_offset_y, world_xyyaw[2]


def pick_transform(transforms, robot_name):
    """TFMessage.transforms 에서 모델 본체 자세를 고른다. (index, 이유) — 못 고르면 (None, 이유).

    1) child_frame_id == robot_name  2) child_frame_id 가 '/robot_name' 으로 끝남 (범위 붙은 이름)
    3) transform 이 하나뿐 (child_frame_id 가 비었거나 다른 형식) → 그것.
    """
    names = [str(getattr(t, 'child_frame_id', '') or '') for t in transforms]
    for i, n in enumerate(names):
        if n == robot_name:
            return i, f"child_frame_id == '{robot_name}'"
    for i, n in enumerate(names):
        if n.endswith('/' + robot_name) or n.endswith('::' + robot_name):
            return i, f"child_frame_id '{n}' 이 '{robot_name}' 으로 끝남"
    if len(transforms) == 1:
        return 0, f"transform 1개 (child_frame_id '{names[0]}') — 그대로 씀"
    return None, f"'{robot_name}' 없음: child_frame_id={names}"


def select_truth(samples, try_odom):
    """[리뷰 11-03] 참값 표본 (오래된 것 → 새 것, 각 (stamp, (x, y, yaw))) 중 odom 이 같은 시각에 있는 가장 새 것.
    try_odom(stamp) → odom->base (x, y, yaw) 또는 None (그 시각 odom 이 아직 없음). (stamp, 참값, odom, 몇 번째로 새 것) 또는 None."""
    for k, (st, mb) in enumerate(reversed(list(samples))):
        ob = try_odom(st)
        if ob is not None:
            return st, mb, ob, k
    return None


# ---------------------------------------------------------------- ROS 노드

def _build_node_class():
    import collections
    import rclpy  # noqa: F401  (main 에서 init)
    import tf2_ros
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage

    class TruthLocalizer(Node):
        def __init__(self):
            super().__init__('truth_localizer')
            self.robot = self.declare_parameter('robot_name', 'mobile_robot').value
            self.ox = float(self.declare_parameter('map_offset_x', 0.0).value)
            self.oy = float(self.declare_parameter('map_offset_y', 0.0).value)
            rate = float(self.declare_parameter('rate', 20.0).value)
            self.tol = float(self.declare_parameter('transform_tolerance', 0.1).value)
            self.stale = float(self.declare_parameter('stale_sec', 0.5).value)
            self.gf = self.declare_parameter('global_frame', 'map').value
            self.of = self.declare_parameter('odom_frame', 'odom').value
            self.bf = self.declare_parameter('base_frame', 'base_footprint').value
            topic = self.declare_parameter('truth_topic', '').value or f'/model/{self.robot}/pose'

            self.buf = tf2_ros.Buffer()
            self.lis = tf2_ros.TransformListener(self.buf, self)
            self.br = tf2_ros.TransformBroadcaster(self)
            self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/truth_pose', 10)
            qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(TFMessage, topic, self.on_truth, qos)
            self.create_timer(1.0 / max(rate, 1.0), self.tick)
            self._Time, self._Duration = Time, Duration
            self._TS, self._PWC = TransformStamped, PoseWithCovarianceStamped
            self.truth = None          # (stamp Time, (x, y, yaw) map 좌표) — 가장 새 것
            self.hist = collections.deque(maxlen=8)    # 최근 참값 (30 Hz 기준 약 0.27 s) — odom 과 시각 짝짓기용
            self.last_mo = None        # 직전에 낸 map->odom (짝이 없을 때 다시 낸다)
            self.picked = None         # 고른 이유 (처음 한 번 로그)
            self.n_pub = self.n_fallback = self.n_reuse = self.n_older = 0
            self.get_logger().info(
                f'[truth_localizer] {topic} (모델 {self.robot!r}) - offset ({self.ox}, {self.oy}) → '
                f'TF {self.gf}->{self.of} @ {rate} Hz (odom TF {self.of}->{self.bf}, stamp +{self.tol} s). '
                f'sim 전용 참값 위치추정 — AMCL TF 는 꺼져 있어야 한다')

        def on_truth(self, msg):
            i, why = pick_transform(msg.transforms, self.robot)
            if i is None:
                self.get_logger().warn(f'[truth_localizer] 참값 자세 못 고름: {why}', throttle_duration_sec=5.0)
                return
            if self.picked is None:
                t = msg.transforms[i]
                self.picked = why
                self.get_logger().info(f'[truth_localizer] 참값 선택: {why} (frame_id {t.header.frame_id!r}, '
                                       f'transforms {len(msg.transforms)}개)')
            tr = msg.transforms[i].transform
            q = tr.rotation
            w = (tr.translation.x, tr.translation.y, yaw_from_quat(q.x, q.y, q.z, q.w))
            stamp = Time.from_msg(msg.transforms[i].header.stamp)
            if stamp.nanoseconds == 0:      # 브리지가 stamp 를 비워 보내면 받은 시각 (sim) 으로
                stamp = self.get_clock().now()
            self.truth = (stamp, world_to_map(w, self.ox, self.oy))
            self.hist.append(self.truth)

        def tick(self):
            if self.truth is None:
                return
            now = self.get_clock().now()
            stamp, mb = self.truth
            age = (now - stamp).nanoseconds * 1e-9
            if age > self.stale:
                self.get_logger().warn(f'[truth_localizer] 참값 자세가 {age:.2f} s 묵음 — map->odom 안 냄',
                                       throttle_duration_sec=5.0)
                return

            def odom_at(st):      # 참값과 같은 시각의 odom (보간). 그 시각까지 odom 이 아직 없으면 None.
                try:
                    tf = self.buf.lookup_transform(self.of, self.bf, st)
                except Exception:
                    return None
                t, q = tf.transform.translation, tf.transform.rotation
                return t.x, t.y, yaw_from_quat(q.x, q.y, q.z, q.w)
            fresh = [h for h in self.hist if (now - h[0]).nanoseconds * 1e-9 <= self.stale]
            got = select_truth(fresh, odom_at)
            if got is not None:
                _st, mb_used, ob, k = got
                self.n_older += k > 0
                mo = compose_map_odom(mb_used, ob)
            elif self.last_mo is not None:       # 짝 없음 → 직전 map->odom 그대로 (최신 참값 + 묵은 odom 을 섞지 않는다)
                mo = self.last_mo
                self.n_reuse += 1
            else:                                # 처음 한 번도 짝이 없을 때만: 최신 odom 으로 (기동 직후)
                try:
                    ob_tf = self.buf.lookup_transform(self.of, self.bf, self._Time())
                except Exception as e:
                    self.get_logger().warn(f'[truth_localizer] TF {self.of}->{self.bf} 없음: {e}',
                                           throttle_duration_sec=5.0)
                    return
                t, q = ob_tf.transform.translation, ob_tf.transform.rotation
                mo = compose_map_odom(mb, (t.x, t.y, yaw_from_quat(q.x, q.y, q.z, q.w)))
                self.n_fallback += 1
            self.last_mo = mo

            m = self._TS()
            m.header.stamp = (now + self._Duration(seconds=self.tol)).to_msg()
            m.header.frame_id = self.gf
            m.child_frame_id = self.of
            m.transform.translation.x, m.transform.translation.y = mo[0], mo[1]
            (m.transform.rotation.x, m.transform.rotation.y,
             m.transform.rotation.z, m.transform.rotation.w) = quat_from_yaw(mo[2])
            self.br.sendTransform(m)

            p = self._PWC()
            p.header.stamp = stamp.to_msg()
            p.header.frame_id = self.gf
            p.pose.pose.position.x, p.pose.pose.position.y = mb[0], mb[1]
            (p.pose.pose.orientation.x, p.pose.pose.orientation.y,
             p.pose.pose.orientation.z, p.pose.pose.orientation.w) = quat_from_yaw(mb[2])
            self.pose_pub.publish(p)

            self.n_pub += 1
            if self.n_pub == 1:
                self.get_logger().info(f'[truth_localizer] 첫 map->odom = ({mo[0]:.3f}, {mo[1]:.3f}, '
                                       f'{math.degrees(mo[2]):.1f}°), 참값 map ({mb[0]:.3f}, {mb[1]:.3f}, '
                                       f'{math.degrees(mb[2]):.1f}°)')
            elif self.n_pub % 1200 == 0:     # 20 Hz 기준 1분마다
                self.get_logger().info(f'[truth_localizer] 발행 {self.n_pub}, 이전 참값과 짝 {self.n_older}, '
                                       f'직전 map->odom 재사용 {self.n_reuse}, 최신 odom 대체 {self.n_fallback}')

    return TruthLocalizer


def main():
    import rclpy
    rclpy.init()
    n = _build_node_class()()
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
