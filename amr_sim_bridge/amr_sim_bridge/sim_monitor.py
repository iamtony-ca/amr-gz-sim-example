"""sim_monitor: 로봇 한 대(한 ROS 도메인)의 시뮬 인터페이스 검사 — [isaac_fleet_ws] Isaac fleet 하네스 판.

원본: prev_sim ws/src/sim/amr_sim_bridge/amr_sim_bridge/sim_monitor.py (sha256 69d9d796…, 1대 gz/Isaac, ZED 포함).
바꾼 점 (이전 sim 메모 (비공개)):
  * 다중 로봇: --run <판 폴더> --robot rN 이면 robots.json 의 도메인(150+i)으로 붙는다 (또는 --domain N, 150-199 만).
  * 참값: /sim/ground_truth/odom 대신 Isaac /model/rN/pose (tf2_msgs/TFMessage, world = map, grid34 offset 0).
  * frame: /odom odom→base_footprint, /imu imu_link (Isaac run_fleet.py). 스캔 기대값은 --scan a|b (CAD_PLAN 4.8),
    빔 수와 헤더 increment 일관성도 본다 (RTX 헤더 문제 검출).
  * /tf: 노드 이름 허용 목록 대신 프레임 간선 검사 (한 child 에 parent 둘 이상 = FAIL, map→odom·odom→base_footprint 필수).
    발행 노드 이름은 참고로만 기록한다.
  * 모드: amcl | truth | cartographer (SIM_LOCALIZATION 과 같은 값).
  * [F29 11-23] --odom-child (기본: env SIM_CARTO_TF=field 면 base_link, 아니면 base_footprint): /odom child·필수 간선 odom→<child>.
    --base-frame 기본도 같은 규칙 (field 판은 base_footprint 가 /tf 트리에서 떨어져 나간다 — 현장과 같음).
    --run <판> 이 있고 <판>/RUN_INFO 에 ^carto_tf=field 줄이 있으면 env 가 없어도 같은 기본 (손으로 띄운 sim_monitor 가 거짓 FAIL 을 내지 않게).
  * ZED 그룹·이미지 raw 파싱 제거 (fleet 하네스에 ZED 없음).

사용 (isaac-sim-620 안, env.sh 를 source 한 셸):
  sim_monitor --check --run <판> --robot r1 [--mode amcl] [--scan a] [--duration 15] [--json out.json]
              [--groups core,field] [--skip check1,check2] [--self-hit-max 0] [--sim-rates]
  sim_monitor --run <판> --robot r1          # 검사 없이 5 s 마다 요약 로그 (Ctrl-C 로 끝)
  위반이 하나라도 있으면 exit 1.

검사 항목:
  rate:<topic>       공칭 주기 × 0.8 이상 (/clock 100, /f_scan /b_scan 스캔 Hz, /imu, /odom, /model/rN/pose 30;
                     field: /scan 5, /ros2_safety_plc_status_data 8)
  frame:<topic>      header.frame_id (/odom 은 child 도)
  scan:<topic>       angle_min/max = ∓half (허용 0.02 rad), 빔 수, increment = (max−min)/(N−1)
  imu_az             정지 중 |a_z| ∈ [9.3, 10.3] (--imu-sign up|down 이면 부호까지)
  stamp_lag          센서 stamp 와 /clock 차이 ≤ 1 s
  tf_edges           parent 가 둘인 child 없음 + 필수 간선
  self_hit           /f_scan,/b_scan 에서 range < 0.30 m 빔 수 ≤ --self-hit-max
  rtf                Δ/clock / Δwall ≥ --rtf-min (기본 0.9)
  localization       |map→base_footprint − 참값| < 모드별 (cartographer 0.10 m·2°, amcl 0.15 m·5°, truth 0.05 m·1°)
  plc_protective     /ros2_safety_plc_status_data protective_front/rear (보호 필드 활성 중이면 예외)
  collision_stop     /collision_monitor_state STOP 연속 ≤ 1 s
"""
import argparse
import json
import math
import os
import sys
import time

from amr_sim_bridge import fleet as F
from amr_sim_bridge import monitor_checks as MC


def _resolve_domain(a):
    """rclpy.init 전에 ROS_DOMAIN_ID 를 정한다. 반환 (domain, robot_name)."""
    robot = a.robot
    dom = None
    if a.run:
        e = F.robot_entry(F.load_robots(a.run), robot or 'r1')
        dom, robot = e['domain'], e['name']
    if a.domain is not None:
        dom = a.domain
    if dom is None:
        dom = int(os.environ.get('ROS_DOMAIN_ID', '-1'))
    F.check_domain(dom)
    os.environ['ROS_DOMAIN_ID'] = str(dom)
    return dom, robot or 'r1'


class TopicStat:
    def __init__(self, name, kind, min_hz, frame, child):
        self.name, self.kind, self.min_hz, self.frame, self.child = name, kind, min_hz, frame, child
        self.wall = []
        self.frames = set()
        self.childs = set()
        self.max_lag = 0.0

    def rate(self, window=None):
        w = self.wall
        if window:
            t0 = time.monotonic() - window
            w = [t for t in w if t >= t0]
        if len(w) < 2 or w[-1] <= w[0]:
            return 0.0
        return (len(w) - 1) / (w[-1] - w[0])


def build_node(cfg):
    """rclpy 가 필요한 부분은 여기서만 import 한다 (monitor_checks 는 ROS 없이 시험)."""
    import rclpy  # noqa: F401
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from rclpy.time import Time
    from rclpy.clock import Clock, ClockType
    from rosgraph_msgs.msg import Clock as ClockMsg
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage

    be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    rel = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    types = {'clock': ClockMsg, 'scan': LaserScan, 'scan_merged': LaserScan, 'imu': Imu, 'odom': Odometry,
             'gt': TFMessage}

    class SimMonitor(Node):
        def __init__(self):
            super().__init__('isf_sim_monitor', parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.cfg = cfg
            self.profile = MC.scan_profile(cfg['scan'], cfg['scan_hz'])
            self.stats = {}
            self.clock_samples = []
            self.last_clock = None
            self.imu_az = []
            self.moving = False
            self.selfhit = {'/f_scan': 0, '/b_scan': 0}
            self.scan_last = {}
            self.gt = None
            self.gt_stamp = None
            self.loc_err = []
            self.plc = []
            self.field_prot = {'front': (False, 0.0), 'rear': (False, 0.0)}
            self.coll_state = None
            self.coll_stop_since = None
            self.coll_stop_max = 0.0
            self.coll_seen = False
            self.tf_edges = MC.TfEdges()
            topics = MC.core_topics(cfg['scan'], cfg['scan_hz'], cfg['imu_hz'], cfg['odom_hz'], robot=cfg['robot'],
                                    odom_child=cfg.get('odom_child', MC.ODOM_CHILD_DEFAULT))   # [F29]
            if 'field' in cfg['groups']:
                topics += [t for t in MC.field_topics() if t[1] != 'plc']
            for name, kind, hz, frame, child in topics:
                st = TopicStat(name, kind, hz, frame, child)
                self.stats[name] = st
                self.create_subscription(types[kind], name, lambda m, s=st: self._on_msg(s, m), be)
            if 'field' in cfg['groups']:
                try:
                    from safety_plc_monitoring_msgs.msg import SafetyPlcMonitoring
                    st = TopicStat('/ros2_safety_plc_status_data', 'plc', 8.0, None, None)
                    self.stats[st.name] = st
                    self.create_subscription(SafetyPlcMonitoring, st.name, lambda m, s=st: self._on_plc(s, m), be)
                except ImportError:
                    self.get_logger().warn('safety_plc_monitoring_msgs 없음 — plc 검사 생략')
                try:
                    from sick_msgs.msg import SafetyFieldData
                    self.create_subscription(SafetyFieldData, '/safety_field_data', self._on_field, rel)
                except ImportError:
                    pass
                try:
                    from nav2_msgs.msg import CollisionMonitorState
                    self.create_subscription(CollisionMonitorState, '/collision_monitor_state', self._on_coll, be)
                except ImportError:
                    pass
            self.create_subscription(TFMessage, '/tf', self._on_tf, rel)
            from tf2_ros import Buffer, TransformListener
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(0.5, self._loc_tick, clock=steady)
            if cfg['summary_period'] > 0:
                self.create_timer(cfg['summary_period'], self._summary, clock=steady)

        # -------------------------------------------------------------- callbacks
        def _on_msg(self, st, m):
            now = time.monotonic()
            st.wall.append(now)
            if len(st.wall) > 5000:
                del st.wall[:1000]
            if st.kind == 'clock':
                sim = m.clock.sec + m.clock.nanosec * 1e-9
                self.last_clock = sim
                if not self.clock_samples or now - self.clock_samples[-1][0] > 0.05:
                    self.clock_samples.append((now, sim))
                return
            if st.kind == 'gt':
                for tr in m.transforms:
                    if tr.child_frame_id == cfg['robot']:
                        q = tr.transform.rotation
                        self.gt = (tr.transform.translation.x, tr.transform.translation.y,
                                   MC.yaw_from_quat_xyzw(q.x, q.y, q.z, q.w))
                        self.gt_stamp = tr.header.stamp
                return
            hdr = m.header
            st.frames.add(hdr.frame_id)
            if self.last_clock is not None:
                s = hdr.stamp.sec + hdr.stamp.nanosec * 1e-9
                if s:
                    st.max_lag = max(st.max_lag, abs(s - self.last_clock))
            if st.kind == 'odom':
                st.childs.add(m.child_frame_id)
                tw = m.twist.twist
                self.moving = abs(tw.linear.x) > 0.01 or abs(tw.angular.z) > 0.01
            elif st.kind == 'imu':
                if not self.moving:
                    self.imu_az.append(m.linear_acceleration.z)
                    if len(self.imu_az) > 2000:
                        del self.imu_az[:500]
            elif st.kind == 'scan':
                self.scan_last[st.name] = (m.angle_min, m.angle_max, len(m.ranges), m.angle_increment)
                self.selfhit[st.name] = max(self.selfhit[st.name], MC.count_self_hits(m.ranges))

        def _on_tf(self, m):
            for tr in m.transforms:
                self.tf_edges.add(tr.header.frame_id, tr.child_frame_id)

        def _on_field(self, m):
            if m.sensor_name in self.field_prot:
                old = self.field_prot[m.sensor_name]
                self.field_prot[m.sensor_name] = (m.protective_active,
                                                  time.monotonic() if m.protective_active else old[1])

        def _field_explains(self, side):
            act, t = self.field_prot.get(side, (False, 0.0))
            return act or time.monotonic() - t < 0.5

        def _on_plc(self, st, m):
            st.wall.append(time.monotonic())
            self.plc.append((m.protective_front or self._field_explains('front'),
                             m.protective_rear or self._field_explains('rear')))
            if len(self.plc) > 1000:
                del self.plc[:200]

        def _on_coll(self, m):
            self.coll_seen = True
            now = time.monotonic()
            self.coll_state = m.action_type
            # [O29 12-07] collision_monitor 는 상태가 바뀔 때만 낸다 → STOP 길이는 STOP 이 끝나는 (다른 값) 메시지에서 재고,
            #   아직 STOP 중이면 _coll_stop_max_now() 가 지금까지 길이를 더한다. 예전: STOP 메시지끼리만 재서 늘 ~0 이었다.
            if m.action_type == 1:  # STOP
                if self.coll_stop_since is None:
                    self.coll_stop_since = now
                self.coll_stop_max = max(self.coll_stop_max, now - self.coll_stop_since)
            else:
                if self.coll_stop_since is not None:
                    self.coll_stop_max = max(self.coll_stop_max, now - self.coll_stop_since)
                self.coll_stop_since = None

        def _coll_stop_max_now(self):
            """[O29] 지금까지 STOP 최장 길이 (s) — 진행 중인 STOP 포함."""
            if self.coll_stop_since is None:
                return self.coll_stop_max
            return max(self.coll_stop_max, time.monotonic() - self.coll_stop_since)

        def _loc_tick(self):
            if self.gt is None:
                return
            try:
                try:
                    tr = self.tf_buffer.lookup_transform('map', cfg['base_frame'], Time.from_msg(self.gt_stamp))
                except Exception:
                    tr = self.tf_buffer.lookup_transform('map', cfg['base_frame'], Time())
            except Exception:
                return
            t, q = tr.transform.translation, tr.transform.rotation
            est = (t.x, t.y, MC.yaw_from_quat_xyzw(q.x, q.y, q.z, q.w))
            dxy, dyaw = MC.loc_error(est, self.gt, cfg['gt_offset'])
            self.loc_err.append((time.monotonic(), dxy, dyaw))

        def tf_publishers(self):
            try:
                return sorted(set(i.node_name for i in self.get_publishers_info_by_topic('/tf')))
            except Exception:
                return []

        # -------------------------------------------------------------- evaluation
        def evaluate(self):
            checks = []
            skip = cfg['skip']
            rtf_all = MC.rtf(self.clock_samples)

            def add(name, ok, detail):
                if name in skip or name.split(':')[0] in skip:
                    checks.append({'name': name, 'ok': True, 'skipped': True, 'detail': detail})
                else:
                    checks.append({'name': name, 'ok': bool(ok), 'detail': detail})

            for name, st in self.stats.items():
                r = st.rate()
                r_sim = r / rtf_all if rtf_all else None
                judged = r_sim if (cfg['sim_rates'] and r_sim is not None) else r
                add('rate:' + name, judged >= st.min_hz,
                    {'hz': round(r, 2), 'hz_sim': None if r_sim is None else round(r_sim, 2),
                     'judged_on': 'sim' if cfg['sim_rates'] else 'wall', 'min_hz': st.min_hz, 'n': len(st.wall)})
                if st.frame is not None and st.wall:
                    add('frame:' + name, st.frames == {st.frame}, {'got': sorted(st.frames), 'want': st.frame})
                if st.child is not None and st.wall:
                    add('child:' + name, st.childs == {st.child}, {'got': sorted(st.childs), 'want': st.child})
            for name in ('/f_scan', '/b_scan'):
                s = self.scan_last.get(name)
                if s is None:
                    add('scan:' + name, False, 'no message')
                else:
                    ok, det = MC.check_scan(name, s[0], s[1], s[2], s[3], self.profile)
                    add('scan:' + name, ok, det)
            if cfg['imu_hz'] > 0:
                if self.imu_az:
                    az = sum(self.imu_az[-200:]) / len(self.imu_az[-200:])
                    add('imu_az', MC.imu_az_ok(az, cfg['imu_sign']),
                        {'mean_az': round(az, 3), 'n': len(self.imu_az), 'sign': cfg['imu_sign']})
                else:
                    add('imu_az', False, 'no stationary imu samples')
            lags = {n: round(s.max_lag, 3) for n, s in self.stats.items()
                    if s.kind not in ('clock', 'gt', 'plc') and s.wall}
            add('stamp_lag', all(v <= 1.0 for v in lags.values()) and self.last_clock is not None, lags)
            ok, det = self.tf_edges.evaluate(required=MC.required_tf_edges(cfg.get('odom_child', MC.ODOM_CHILD_DEFAULT)))   # [F29]
            det['publishers'] = self.tf_publishers()
            add('tf_edges', ok, det)
            add('self_hit', max(self.selfhit.values()) <= cfg['self_hit_max'],
                dict(self.selfhit, max_allowed=cfg['self_hit_max'], range_lt=MC.SELF_HIT_RANGE))
            add('rtf', rtf_all is not None and rtf_all >= cfg['rtf_min'],
                {'rtf': None if rtf_all is None else round(rtf_all, 3), 'min': cfg['rtf_min']})
            if 'field' in cfg['groups']:
                thr = MC.LOC_THRESH.get(cfg['mode'], MC.LOC_THRESH['amcl'])
                if self.loc_err:
                    _, dxy, dyaw = self.loc_err[-1]
                    recent = [e[1] for e in self.loc_err if e[0] > time.monotonic() - 5.0] or [dxy]
                    add('localization', MC.loc_ok(cfg['mode'], dxy, dyaw),
                        {'err_xy': round(dxy, 3), 'err_yaw_deg': round(math.degrees(dyaw), 2),
                         'max_xy_last5s': round(max(recent), 3), 'thr_xy': thr[0], 'thr_yaw_deg': thr[1]})
                else:
                    add('localization', False, 'no map->%s TF or no GT %s' % (cfg['base_frame'],
                                                                              F.gt_topic(cfg['robot'])))
                if '/ros2_safety_plc_status_data' in self.stats:
                    if self.plc:
                        f, b = self.plc[-1]
                        add('plc_protective', all(x and y for x, y in self.plc[-20:]),
                            {'protective_front': f, 'protective_rear': b, 'n': len(self.plc)})
                    else:
                        add('plc_protective', False, 'no /ros2_safety_plc_status_data')
                _cmax = self._coll_stop_max_now()   # [O29]
                add('collision_stop', self.coll_seen and _cmax <= 1.0,
                    {'seen': self.coll_seen, 'max_stop_s': round(_cmax, 2), 'state': self.coll_state,
                     'stopping': self.coll_stop_since is not None})
            return checks

        def _summary(self):
            rates = ' '.join('%s=%.1f' % (n.split('/')[-1], s.rate(5.0)) for n, s in self.stats.items())
            r = MC.rtf([c for c in self.clock_samples if c[0] >= time.monotonic() - 5.0])
            loc = ''
            if self.loc_err:
                loc = ' loc_err=%.3fm/%.1fdeg' % (self.loc_err[-1][1], math.degrees(self.loc_err[-1][2]))
            plc = ' plc_prot=%d/%d' % self.plc[-1] if self.plc else ''
            coll = '' if self.coll_state is None else ' coll=%d' % self.coll_state
            self.get_logger().info('[%s %s d%s] rtf=%s %s%s%s%s self_hit=%s' % (
                cfg['robot'], cfg['mode'], os.environ.get('ROS_DOMAIN_ID'), 'n/a' if r is None else '%.2f' % r,
                rates, loc, plc, coll, max(self.selfhit.values())))

    return SimMonitor()


def make_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--run', default='', help='판 폴더 (robots.json) — --robot 의 도메인을 여기서 읽는다')
    ap.add_argument('--robot', default='', help='rN (기본 r1)')
    ap.add_argument('--domain', type=int, default=None, help='ROS_DOMAIN_ID (150-199). --run 보다 우선')
    ap.add_argument('--mode', default=os.environ.get('SIM_LOCALIZATION', '').split('#', 1)[0].strip().lower() or 'amcl',
                    choices=['amcl', 'truth', 'cartographer'])
    ap.add_argument('--scan', default=(os.environ.get('ISF_SCAN', '') or 'a').lower(), choices=['a', 'b'])
    ap.add_argument('--scan-hz', type=float, default=None, help='스캔 공칭 Hz (기본: 프로파일 A 12.5 / B 30)')
    ap.add_argument('--imu-hz', type=float, default=50.0, help='0 = /imu 검사 안 함 (run_fleet --imu-hz 0)')
    ap.add_argument('--imu-sign', default='auto', choices=['auto', 'up', 'down'])
    ap.add_argument('--odom-hz', type=float, default=30.0)
    _ctf = os.environ.get('SIM_CARTO_TF', '').split('#', 1)[0].strip().lower() == 'field'   # [F29 11-23]
    ap.add_argument('--odom-child', default='base_link' if _ctf else 'base_footprint', choices=['base_footprint', 'base_link'],
                    help='/odom child_frame_id·필수 간선 odom→<child> (기본 env SIM_CARTO_TF=field 면 base_link)')
    ap.add_argument('--base-frame', default='base_link' if _ctf else 'base_footprint')
    ap.add_argument('--duration', type=float, default=15.0)
    ap.add_argument('--json', default='')
    ap.add_argument('--groups', default='core,field')
    ap.add_argument('--skip', default='')
    ap.add_argument('--self-hit-max', type=int, default=0)
    ap.add_argument('--rtf-min', type=float, default=0.9)
    ap.add_argument('--sim-rates', action='store_true', help='주기를 sim 시간으로 판정 (wall 주기 / RTF)')
    ap.add_argument('--gt-offset', default='0,0,0', help='map = R(yaw)·world + (x,y). grid34 는 0,0,0')
    ap.add_argument('--summary-period', type=float, default=5.0)
    return ap


def run_carto_tf_field(run):
    """[F29 11-23] <판>/RUN_INFO 에 ^carto_tf=field 줄이 있으면 True (판 폴더가 없거나 못 읽으면 False)."""
    if not run:
        return False
    try:
        with open(os.path.join(run, 'RUN_INFO'), errors='replace') as f:
            return any(ln.startswith('carto_tf=field') for ln in f)
    except OSError:
        return False


def parse_args(argv):
    """make_parser 로 읽고, --run 판의 RUN_INFO 가 carto_tf=field 면 --odom-child·--base-frame 기본을 base_link 로 (명시한 값은 그대로)."""
    ap = make_parser()
    a, unknown = ap.parse_known_args(argv)
    if run_carto_tf_field(a.run):
        ap.set_defaults(odom_child='base_link', base_frame='base_link')
        a, unknown = ap.parse_known_args(argv)
    return a, unknown


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ros_args = []
    if '--ros-args' in argv:
        i = argv.index('--ros-args')
        ros_args = argv[i:]
        argv = argv[:i]
    a, _unknown = parse_args(argv)
    dom, robot = _resolve_domain(a)
    cfg = {'robot': robot, 'mode': a.mode, 'scan': a.scan, 'scan_hz': a.scan_hz, 'imu_hz': a.imu_hz,
           'imu_sign': a.imu_sign, 'odom_hz': a.odom_hz, 'base_frame': a.base_frame, 'odom_child': a.odom_child,
           'groups': set(g for g in a.groups.split(',') if g), 'skip': set(s for s in a.skip.split(',') if s),
           'self_hit_max': a.self_hit_max, 'rtf_min': a.rtf_min, 'sim_rates': a.sim_rates,
           'gt_offset': tuple(float(x) for x in a.gt_offset.split(',')),
           'summary_period': 0.0 if a.check else a.summary_period}
    import rclpy
    import rclpy.executors
    rclpy.init(args=['sim_monitor'] + ros_args)
    node = build_node(cfg)
    if not a.check:
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return 0
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    t_end = time.monotonic() + a.duration
    try:
        while time.monotonic() < t_end:
            ex.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    checks = node.evaluate()
    ok = all(c['ok'] for c in checks)
    res = {'robot': robot, 'domain': dom, 'mode': a.mode, 'scan': a.scan, 'groups': sorted(cfg['groups']),
           'duration': a.duration, 'ok': ok, 'checks': checks}
    if a.json:
        with open(a.json, 'w') as f:
            f.write(json.dumps(res, indent=1, default=str, ensure_ascii=False))
    for c in checks:
        print('%-4s %-45s %s' % ('SKIP' if c.get('skipped') else ('OK' if c['ok'] else 'FAIL'), c['name'],
                                 json.dumps(c['detail'], default=str, ensure_ascii=False)))
    print('sim_monitor --check (%s, domain %d): %s' % (robot, dom, 'PASS' if ok else 'FAIL'))
    node.destroy_node()
    ex.shutdown()
    if rclpy.ok():
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
