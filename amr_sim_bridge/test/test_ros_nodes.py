"""[isaac_fleet_ws] rclpy 프로세스 안 시험 (선택): imu_filter, odom_relay, sim_monitor 판정.

ROS 가 source 된 셸에서만 돈다 (없으면 skip). 도메인은 시험 전용 181 (CAD_PLAN 6장: [ros] 180-183),
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST. 외부 프로세스·Isaac 없이 한 프로세스 안에서 발행·구독한다.
  source /opt/ros/jazzy/setup.bash; ROS_DOMAIN_ID=181 python3 -B -m pytest -q test/test_ros_nodes.py
"""
import math
import os
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

rclpy = pytest.importorskip("rclpy")
import rclpy.time  # noqa: E402

TEST_DOMAIN = '181'


@pytest.fixture(scope='module')
def ros():
    if os.environ.get('ROS_DOMAIN_ID') not in ('180', '181', '182', '183'):
        os.environ['ROS_DOMAIN_ID'] = TEST_DOMAIN
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init()
    yield
    rclpy.shutdown()


def _spin(ex, cond, t=5.0):
    end = time.monotonic() + t
    while time.monotonic() < end and not cond():
        ex.spin_once(timeout_sec=0.02)
    return cond()


def test_imu_filter_node(ros):
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import Imu
    from amr_sim_bridge.imu_filter import ImuFilter
    node = ImuFilter()
    io = rclpy.create_node('t_imu_io')
    got = []
    io.create_subscription(Imu, '/imu', got.append, 10)
    pub = io.create_publisher(Imu, '/imu_raw', 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(io)
    _spin(ex, lambda: pub.get_subscription_count() > 0 and node.pub.get_subscription_count() > 0)
    for k in range(60):
        m = Imu()
        m.header.frame_id = 'imu_link'
        m.linear_acceleration.z = 9.81
        m.linear_acceleration.x = 5.0 if k == 30 else 0.0       # 한 샘플 스파이크
        m.angular_velocity.z = 0.5
        pub.publish(m)
        _spin(ex, lambda: len(got) > k, 1.0)          # 한 개씩 (queue depth 10 넘치지 않게)
    assert len(got) == 60
    assert all(g.header.frame_id == 'imu_link' and g.angular_velocity.z == 0.5 for g in got)
    assert max(abs(g.linear_acceleration.x) for g in got) < 1.6      # 5 Hz 저역: 5.0 스파이크 -> 약 1.41 (임펄스 응답 최대 0.28)
    assert abs(got[-1].linear_acceleration.z - 9.81) < 1e-6
    node.destroy_node()
    io.destroy_node()


def test_odom_relay_node(ros):
    from rclpy.executors import SingleThreadedExecutor
    from nav_msgs.msg import Odometry
    from amr_sim_bridge.odom_relay import OdomRelay, POSE_COV, TWIST_COV
    node = OdomRelay()
    io = rclpy.create_node('t_odom_io')
    got = []
    io.create_subscription(Odometry, '/odom', got.append, 10)
    pub = io.create_publisher(Odometry, '/odom_raw', 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(io)
    _spin(ex, lambda: pub.get_subscription_count() > 0 and node.pub.get_subscription_count() > 0)
    m = Odometry()
    m.header.frame_id = 'odom'
    m.child_frame_id = 'whatever'
    m.pose.pose.position.x = 1.25
    m.twist.twist.linear.x = 0.5
    pub.publish(m)
    assert _spin(ex, lambda: len(got) >= 1)
    o = got[0]
    assert o.child_frame_id == 'base_footprint' and o.header.frame_id == 'odom'
    assert o.pose.pose.position.x == 1.25 and o.twist.twist.linear.x == 0.5
    assert list(o.pose.covariance) == POSE_COV and list(o.twist.covariance) == TWIST_COV
    assert node.tfb is None
    node.destroy_node()
    io.destroy_node()


def _cfg(**kw):
    c = {'robot': 'r1', 'mode': 'amcl', 'scan': 'a', 'scan_hz': None, 'imu_hz': 50.0, 'imu_sign': 'auto',
         'odom_hz': 30.0, 'base_frame': 'base_footprint', 'groups': {'core'}, 'skip': set(), 'self_hit_max': 0,
         'rtf_min': 0.9, 'sim_rates': False, 'gt_offset': (0.0, 0.0, 0.0), 'summary_period': 0.0}
    c.update(kw)
    return c


def _feed_monitor(mon, scan_n=541, half=2.31, inc=None, self_hit=False, extra_parent=False, sec=1.5, odom_child='base_footprint'):
    from rclpy.executors import SingleThreadedExecutor
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import TransformStamped
    io = rclpy.create_node('t_mon_io')
    pubs = {t: io.create_publisher(c, t, 10) for t, c in (
        ('/clock', Clock), ('/f_scan', LaserScan), ('/b_scan', LaserScan), ('/imu', Imu), ('/odom', Odometry),
        ('/model/r1/pose', TFMessage), ('/tf', TFMessage))}
    ex = SingleThreadedExecutor()
    ex.add_node(mon)
    ex.add_node(io)
    _spin(ex, lambda: all(p.get_subscription_count() > 0 for p in pubs.values()), 5.0)
    t0 = time.monotonic()
    k = 0
    while time.monotonic() - t0 < sec:
        sim = 100.0 + (time.monotonic() - t0)
        st = rclpy.time.Time(seconds=sim).to_msg()
        c = Clock()
        c.clock = st
        pubs['/clock'].publish(c)
        if k % 4 == 0:
            for t, fr in (('/f_scan', 'front_laser_link'), ('/b_scan', 'back_laser_link')):
                s = LaserScan()
                s.header.stamp, s.header.frame_id = st, fr
                s.angle_min, s.angle_max = -half, half
                s.angle_increment = inc if inc is not None else 2 * half / (scan_n - 1)
                s.ranges = [5.0] * scan_n
                if self_hit:
                    s.ranges[10] = 0.05
                pubs[t].publish(s)
        i = Imu()
        i.header.stamp, i.header.frame_id = st, 'imu_link'
        i.linear_acceleration.z = 9.81
        pubs['/imu'].publish(i)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = st, 'odom', odom_child
        pubs['/odom'].publish(o)
        tfm = TFMessage()
        for parent, child in (('map', 'odom'), ('odom', odom_child)) + ((('world', 'odom'),) if extra_parent else ()):
            tr = TransformStamped()
            tr.header.stamp, tr.header.frame_id, tr.child_frame_id = st, parent, child
            tr.transform.rotation.w = 1.0
            tfm.transforms.append(tr)
        pubs['/tf'].publish(tfm)
        g = TransformStamped()
        g.header.stamp, g.header.frame_id, g.child_frame_id = st, 'net_grid34', 'r1'
        g.transform.rotation.w = 1.0
        pubs['/model/r1/pose'].publish(TFMessage(transforms=[g]))
        ex.spin_once(timeout_sec=0.0)
        time.sleep(0.01)
        k += 1
    _spin(ex, lambda: False, 0.2)
    ex.remove_node(mon)
    io.destroy_node()
    return {c['name']: c for c in mon.evaluate()}


def test_sim_monitor_pass(ros):
    from amr_sim_bridge.sim_monitor import build_node
    mon = build_node(_cfg())
    res = _feed_monitor(mon)
    for name in ('scan:/f_scan', 'scan:/b_scan', 'frame:/f_scan', 'frame:/odom', 'child:/odom', 'frame:/imu',
                 'imu_az', 'tf_edges', 'self_hit', 'stamp_lag'):
        assert res[name]['ok'], (name, res[name])
    assert mon.gt == (0.0, 0.0, 0.0)
    mon.destroy_node()


def test_sim_monitor_detects_faults(ros):
    from amr_sim_bridge.sim_monitor import build_node
    mon = build_node(_cfg(scan='b'))                     # B 기대인데 A 스캔이 옴
    res = _feed_monitor(mon, self_hit=True, extra_parent=True, inc=2 * 2.31 / 541)
    assert not res['scan:/f_scan']['ok'] and not res['scan:/f_scan']['detail']['ok_n']
    assert not res['self_hit']['ok'] and res['self_hit']['detail']['/f_scan'] == 1
    assert not res['tf_edges']['ok'] and res['tf_edges']['detail']['conflicts'] == {'odom': ['map', 'world']}
    mon.destroy_node()


def test_sim_monitor_field_mode(ros):
    # [F29 11-23] SIM_CARTO_TF=field: /odom child base_link, /tf odom->base_link (carto). cfg 에 odom_child 가 없으면 예전 기대값
    from amr_sim_bridge.sim_monitor import build_node
    mon = build_node(_cfg(odom_child='base_link', base_frame='base_link'))
    res = _feed_monitor(mon, odom_child='base_link')
    for name in ('frame:/odom', 'child:/odom', 'tf_edges'):
        assert res[name]['ok'], (name, res[name])
    assert res['child:/odom']['detail']['want'] == 'base_link'
    mon.destroy_node()
    mon = build_node(_cfg(odom_child='base_link', base_frame='base_link'))
    res = _feed_monitor(mon)                              # 시뮬레이터 odom TF·child 그대로 (반쪽 판)
    assert not res['child:/odom']['ok']
    assert not res['tf_edges']['ok'] and res['tf_edges']['detail']['missing'] == [['odom', 'base_link']]
    mon.destroy_node()


def test_sim_monitor_collision_stop_duration(ros, monkeypatch):
    # [O29 12-07] collision_monitor 는 상태가 바뀔 때만 낸다: STOP(1) 한 번 → 3 s 뒤 DO_NOTHING(0) 이면 STOP 3 s 로 재야 한다
    #   (예전: STOP 메시지끼리만 재서 0). 진행 중인 STOP 도 지금까지 길이로 센다.
    import types
    from amr_sim_bridge import sim_monitor as SM
    mon = SM.build_node(_cfg())
    clock = {'t': 1000.0}
    monkeypatch.setattr(SM.time, 'monotonic', lambda: clock['t'])
    mon._on_coll(types.SimpleNamespace(action_type=0))
    mon._on_coll(types.SimpleNamespace(action_type=1))
    clock['t'] += 3.0
    assert abs(mon._coll_stop_max_now() - 3.0) < 1e-9           # 진행 중
    mon._on_coll(types.SimpleNamespace(action_type=0))
    clock['t'] += 10.0
    assert abs(mon.coll_stop_max - 3.0) < 1e-9 and mon._coll_stop_max_now() == mon.coll_stop_max
    mon._on_coll(types.SimpleNamespace(action_type=1))
    clock['t'] += 0.5
    mon._on_coll(types.SimpleNamespace(action_type=0))
    assert abs(mon.coll_stop_max - 3.0) < 1e-9                   # 짧은 STOP 은 최대값을 바꾸지 않음
    mon.destroy_node()
