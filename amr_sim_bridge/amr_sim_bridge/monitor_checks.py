"""[isaac_fleet_ws] sim_monitor 의 판정 규칙 (ROS 의존 없음 → pytest 로 바로 시험).

prev_sim sim_monitor.py(원본 sha256 69d9d796…) 의 검사 기준을 Isaac fleet 하네스 값으로 옮겼다:
  - 스캔 A(기본) / B(ISF_SCAN=b) 기대값 (CAD_PLAN 4.8)
  - Isaac 토픽·frame (run_fleet.py): /odom odom→base_footprint, /imu imu_link, /f_scan front_laser_link,
    /b_scan back_laser_link, 참값 /model/r<MID>/pose (TFMessage)
  - /tf 검사: 원본은 "발행 노드 이름 허용 목록" 이었지만 Isaac OmniGraph 의 rcl 노드 이름은 문서화돼 있지 않다.
    대신 **프레임 간선**으로 본다: 한 child 에 parent 가 둘 이상이면 FAIL, 모드별 필수 간선(map→odom, odom→base_footprint).
  - self_hit: range < 0.30 m 빔 수 (원본과 같은 기준, CAD 스캔 밴드 검증 V-c)
"""
import math

SELF_HIT_RANGE = 0.30

# name: {topic: (beams, half_fov_rad)}, hz
SCAN_PROFILES = {
    'a': {'hz': 12.5, 'beams': {'/f_scan': (541, 2.31), '/b_scan': (541, 2.31)}},
    'b': {'hz': 30.0, 'beams': {'/f_scan': (1551, 2.30), '/b_scan': (1571, 2.33)}},
}

SCAN_FRAMES = {'/f_scan': 'front_laser_link', '/b_scan': 'back_laser_link'}

# localization 허용 오차 (xy m, yaw deg): 원본 cartographer 0.10/2, amcl 0.15/5. truth 는 참값이라 작게.
LOC_THRESH = {'cartographer': (0.10, 2.0), 'amcl': (0.15, 5.0), 'truth': (0.05, 1.0)}

REQUIRED_TF_EDGES = (('map', 'odom'), ('odom', 'base_footprint'))
ODOM_CHILD_DEFAULT = 'base_footprint'   # [F29 11-23] SIM_CARTO_TF=field 판은 base_link (carto odom->base_link, /odom child base_link)


def required_tf_edges(odom_child=ODOM_CHILD_DEFAULT):
    """[F29 11-23] 모드별 필수 /tf 간선. 기본 (base_footprint) = REQUIRED_TF_EDGES 그대로."""
    return (('map', 'odom'), ('odom', odom_child))

RATE_MARGIN = 0.8   # 측정 주기 >= 공칭 × 0.8 이면 OK


def scan_profile(name, hz=None):
    key = str(name).lower()
    if key not in SCAN_PROFILES:
        raise ValueError('scan profile 은 a|b: %r' % name)
    p = {'hz': SCAN_PROFILES[key]['hz'], 'beams': dict(SCAN_PROFILES[key]['beams'])}
    if hz:
        p['hz'] = float(hz)
    return p


def core_topics(scan='a', scan_hz=None, imu_hz=50.0, odom_hz=30.0, clock_hz=100.0, robot='r1', odom_child=ODOM_CHILD_DEFAULT):
    """[(topic, kind, min_hz, frame, child)] — kind 는 sim_monitor 가 메시지 타입으로 바꾼다.
    odom_child: /odom child_frame_id 기대값 ([F29] SIM_CARTO_TF=field 판은 base_link)."""
    p = scan_profile(scan, scan_hz)
    out = [('/clock', 'clock', clock_hz * RATE_MARGIN, None, None)]
    for t in ('/f_scan', '/b_scan'):
        out.append((t, 'scan', p['hz'] * RATE_MARGIN, SCAN_FRAMES[t], None))
    if imu_hz and imu_hz > 0:
        out.append(('/imu', 'imu', imu_hz * RATE_MARGIN, 'imu_link', None))
    out.append(('/odom', 'odom', odom_hz * RATE_MARGIN, 'odom', odom_child))
    out.append(('/model/%s/pose' % robot, 'gt', odom_hz * RATE_MARGIN, None, None))
    return out


def field_topics():
    # three_scan_merger /scan (필드 5 Hz 이상), safety PLC 상태 (stub/emu 10 Hz)
    return [('/scan', 'scan_merged', 5.0, 'base_link', None),
            ('/ros2_safety_plc_status_data', 'plc', 8.0, None, None)]


def check_scan(topic, angle_min, angle_max, n, angle_increment, profile, tol=0.02, end_tol=0.002):
    """(ok, detail). 각도 범위·빔 수·헤더 increment 일관성 — 마지막 빔 각도 angle_min + (N-1)·increment 가
    angle_max 와 end_tol(rad) 안에서 같아야 한다. PhysX lidar 실측(verify_n1: 541, ±2.31, inc 0.008556)은 차이 0,
    RTX helper 가 increment = span/N 으로 내면 차이 span/N ≈ 0.0085 rad 로 FAIL (CAD_PLAN 4.9 예측 검출)."""
    want_n, half = profile['beams'][topic]
    ok_range = abs(angle_min + half) <= tol and abs(angle_max - half) <= tol
    ok_n = int(n) == int(want_n)
    inc_expect = (angle_max - angle_min) / (n - 1) if n > 1 else 0.0
    end_err = angle_min + (n - 1) * angle_increment - angle_max if n > 1 else 0.0
    ok_inc = abs(end_err) <= end_tol
    return ok_range and ok_n and ok_inc, {
        'angle_min': round(angle_min, 5), 'angle_max': round(angle_max, 5), 'n': int(n),
        'increment': angle_increment, 'increment_expect': inc_expect, 'end_err': end_err,
        'want': {'n': want_n, 'half': half}, 'ok_range': ok_range, 'ok_n': ok_n, 'ok_increment': ok_inc}


def count_self_hits(ranges, limit=SELF_HIT_RANGE):
    """유한값이고 limit 보다 가까운 빔 수 (inf/NaN = 무반환은 제외)."""
    n = 0
    for r in ranges:
        if r == r and r != float('inf') and r != float('-inf') and r < limit:
            n += 1
    return n


def imu_az_ok(mean_az, sign='auto'):
    """정지 중 linear_acceleration.z. 실물 WT901C(imu_frame z 아래) = -9.8, Isaac imu_link(z 위, readGravity) 는 +9.8
    로 예상 — 부호는 Isaac 에서 아직 확인하지 않았으므로 기본 auto(|az| 만 본다)."""
    if sign == 'down':
        return -10.3 <= mean_az <= -9.3
    if sign == 'up':
        return 9.3 <= mean_az <= 10.3
    return 9.3 <= abs(mean_az) <= 10.3


class TfEdges:
    """/tf 메시지에서 (parent, child) 간선을 모은다."""

    def __init__(self):
        self.parents = {}   # child -> set(parent)
        self.count = {}     # (parent, child) -> n

    def add(self, parent, child):
        parent = parent.lstrip('/')
        child = child.lstrip('/')
        self.parents.setdefault(child, set()).add(parent)
        self.count[(parent, child)] = self.count.get((parent, child), 0) + 1

    def conflicts(self):
        return {c: sorted(p) for c, p in self.parents.items() if len(p) > 1}

    def evaluate(self, required=REQUIRED_TF_EDGES):
        missing = [list(e) for e in required if e not in self.count]
        conf = self.conflicts()
        return (not missing and not conf), {'missing': missing, 'conflicts': conf,
                                            'edges': sorted('%s->%s' % e for e in self.count)}


def yaw_from_quat_xyzw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def angle_diff(a, b):
    d = a - b
    return math.atan2(math.sin(d), math.cos(d))


def apply_offset(gt, offset):
    """gt (x, y, yaw) 를 offset (ox, oy, oyaw) 만큼 옮긴다 (map = R(oyaw)·world + o). grid34 는 0,0,0."""
    ox, oy, oyaw = offset
    x, y, yaw = gt
    c, s = math.cos(oyaw), math.sin(oyaw)
    return ox + c * x - s * y, oy + s * x + c * y, yaw + oyaw


def loc_error(est, gt, offset=(0.0, 0.0, 0.0)):
    gx, gy, gyaw = apply_offset(gt, offset)
    return math.hypot(est[0] - gx, est[1] - gy), abs(angle_diff(est[2], gyaw))


def loc_ok(mode, dxy, dyaw_rad):
    thr_xy, thr_yaw = LOC_THRESH.get(mode, LOC_THRESH['amcl'])
    return dxy < thr_xy and math.degrees(dyaw_rad) < thr_yaw


def rtf(samples):
    """samples = [(wall, sim)] → Δsim/Δwall (0.5 s 미만이면 None)."""
    if len(samples) < 2 or samples[-1][0] - samples[0][0] < 0.5:
        return None
    return (samples[-1][1] - samples[0][1]) / (samples[-1][0] - samples[0][0])
