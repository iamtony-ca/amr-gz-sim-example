"""winros_bridge(Windows AMR.exe <-> ROS) UDP 프로토콜 encode/decode (ROS 의존 없음).

근거: ammr_src/.../winros_bridge/include/winros_bridge/data_types.hpp, src/winros_bridge.cpp

- 요청(Windows→ROS) 헤더 10 B: b"01AMR005" + u16le(message_id). checkHeader()는 [2:5]=="AMR" 만 본다.
- 인자는 길이가 정확히 10 + MESSAGE_LENGTH[id] 일 때만 복사된다. 다르면 인자가 0 으로 처리된다.
- 응답(ROS→Windows) 헤더 10 B: b"99ROS001" + u16le(message_id). 같은 채널 포트로 server_ip 에 보낸다.
- 채널: 5001 ONLINE(7777), 5002 GENERAL(명령, scan/map), 5003 STCON(8000 STATUS, 8888 INITIATION)

크기는 g++ 로 data_types.hpp 를 컴파일해 확인했다(test/winros_struct_sizes.cpp):
  sizeof(DrivingCmdData)=8005 (u32 goal_cnt, u8 seq, 250 x DrivingGoalData(32, pack(1)))
  sizeof(RosStatus)=60, sizeof(DrivingJogCmdData)=16, sizeof(Pose2D)=24, sizeof(DockingCmdData)=77
"""
import struct

REQ_PREFIX = b'01AMR005'
RESP_PREFIX = b'99ROS001'
HEADER_LEN = 10

PORT_ONLINE = 5001
PORT_GENERAL = 5002
PORT_STCON = 5003
PORT_TCP = 5004

SCAN = 7000
MAP = 7001
MAPCONFIG = 7002
ONLINE = 7777
STATUS = 8000
RELOCALIZATION_ONLY = 8002
DRIVING_CMD_INFO = 8015
DOCKING_CMD_INFO = 8016
DRIVING_PAUSE = 8017
DRIVING_RESUME = 8018
DRIVING_STOP = 8019
DRIVING_JOG = 8023
DRIVING_RESET = 8039
REBOOT = 8282
INITIATION = 8888

MAX_GOAL_POS = 250
SIZEOF_DRIVING_GOAL = 32
SIZEOF_DRIVING_CMD = 4 + 1 + MAX_GOAL_POS * SIZEOF_DRIVING_GOAL  # 8005
SIZEOF_POSE2D = 24
SIZEOF_JOG = 16
STATUS_LEN = 60

# 메시지별 요청 송신 포트 (Windows 측 관례)
REQUEST_PORT = {
    ONLINE: PORT_ONLINE,
    STATUS: PORT_STCON,
    INITIATION: PORT_STCON,
    DRIVING_CMD_INFO: PORT_GENERAL,
    DRIVING_PAUSE: PORT_GENERAL,
    DRIVING_RESUME: PORT_GENERAL,
    DRIVING_STOP: PORT_GENERAL,
    DRIVING_RESET: PORT_GENERAL,
    DRIVING_JOG: PORT_GENERAL,
    RELOCALIZATION_ONLY: PORT_GENERAL,
}

ACK_NAMES = {0: 'NONE', 1: 'ACCEPTED', 2: 'REJECTED', 3: 'SERVER_UNAVAILABLE', 4: 'SUCCEEDED',
             5: 'ABORTED', 6: 'CANCELED', 7: 'NO_TARGET'}


def header(msg_id, prefix=REQ_PREFIX):
    return prefix + struct.pack('<H', msg_id)


def encode_simple(msg_id):
    """7777 / 8000 / 8888 등 본문 없는 요청 (10 B)."""
    return header(msg_id)


def encode_seq_cmd(msg_id, seq):
    """8017/8018/8019/8039: u8 seq (11 B)."""
    return header(msg_id) + struct.pack('<B', seq & 0xFF)


def encode_jog(v, w):
    """8023: f64 linear_x, f64 angular_z (26 B)."""
    return header(DRIVING_JOG) + struct.pack('<dd', v, w)


def encode_reloc(x, y, th=0.0):
    """8002: Pose2D(f64 x, y, theta) (34 B)."""
    return header(RELOCALIZATION_ONLY) + struct.pack('<ddd', x, y, th)


def encode_driving_cmd(goals, seq):
    """8015: 정확히 10 + 8005 = 8015 B.

    goals: [(x, y, th, from_node, to_node), ...]  (최대 250)
    winros 파서 순서: u32 goal_cnt, u8 seq, goal 마다 f64 x, f64 y, f64 th, u32 from, u32 to.
    """
    if len(goals) > MAX_GOAL_POS:
        raise ValueError('too many goals')
    body = bytearray(SIZEOF_DRIVING_CMD)
    struct.pack_into('<IB', body, 0, len(goals), seq & 0xFF)
    off = 5
    for g in goals:
        x, y, th = float(g[0]), float(g[1]), float(g[2])
        f = int(g[3]) if len(g) > 3 else 0
        t = int(g[4]) if len(g) > 4 else 0
        struct.pack_into('<dddII', body, off, x, y, th, f & 0xFFFFFFFF, t & 0xFFFFFFFF)
        off += SIZEOF_DRIVING_GOAL
    return header(DRIVING_CMD_INFO) + bytes(body)


def decode_request(pkt):
    """테스트/디버그용: (msg_id, args bytes)."""
    if len(pkt) < HEADER_LEN or pkt[2:5] != b'AMR':
        raise ValueError('bad request header')
    return struct.unpack_from('<H', pkt, 8)[0], pkt[HEADER_LEN:]


def decode_driving_cmd(args):
    cnt, seq = struct.unpack_from('<IB', args, 0)
    goals = []
    off = 5
    for _ in range(cnt):
        goals.append(struct.unpack_from('<dddII', args, off))
        off += SIZEOF_DRIVING_GOAL
    return seq, goals


def parse_response_header(pkt):
    if len(pkt) < HEADER_LEN or pkt[:8] != RESP_PREFIX:
        raise ValueError('bad response header: %r' % bytes(pkt[:10]))
    return struct.unpack_from('<H', pkt, 8)[0]


def decode_online(pkt):
    """7777 응답 59 B: 헤더 + pad 1 + f64 x, y, theta, roll, pitch, yaw."""
    mid = parse_response_header(pkt)
    if mid != ONLINE or len(pkt) != 59:
        raise ValueError('not an ONLINE response (id=%d len=%d)' % (mid, len(pkt)))
    x, y, th, r, p, yw = struct.unpack_from('<6d', pkt, 11)
    return {'x': x, 'y': y, 'theta': th, 'roll': r, 'pitch': p, 'yaw': yw}


def decode_status(pkt):
    """8000 응답 70 B: 헤더 + RosStatus 60 B → 주요 필드 dict."""
    mid = parse_response_header(pkt)
    if mid != STATUS or len(pkt) != HEADER_LEN + STATUS_LEN:
        raise ValueError('not a STATUS response (id=%d len=%d)' % (mid, len(pkt)))
    return decode_ros_status(pkt[HEADER_LEN:])


def decode_ros_status(s):
    b0, b1, b2, b3, b4 = s[0], s[1], s[2], s[3], s[4]
    d = {
        'auto_available': b0 & 1, 'localization_fail': (b0 >> 1) & 1, 'ok_state': (b0 >> 2) & 1,
        'recovery_state': (b0 >> 3) & 1,
        'imu_connection': (b1 >> 4) & 1, 'motor_driver_connection': (b1 >> 5) & 1,
        'front_lidar_connection': (b1 >> 6) & 1, 'rear_lidar_connection': (b1 >> 7) & 1,
        'cartographer_node': b3 & 1,
        'ros_topic_not_found': (b4 >> 1) & 1,
    }
    d['localization_score'], d['all_time_localization_score_avg'] = struct.unpack_from('<ff', s, 13)
    d['num_of_constraints'], d['error_code'] = struct.unpack_from('<iI', s, 21)
    n34, n35 = s[34], s[35]
    d.update({
        'ros_nav_activation': n34 & 1, 'ros_nav_driving': (n34 >> 1) & 1, 'ros_nav_path_search': (n34 >> 2) & 1,
        'ros_nav_pause': (n34 >> 3) & 1, 'ros_dock_docking': (n34 >> 4) & 1,
        'ros_dock_docking_complete': (n34 >> 5) & 1, 'ros_nav_is_destination_reached': (n34 >> 6) & 1,
        'ros_nav_obstacle_detected': (n34 >> 7) & 1,
        'ros_nav_abnormal_stop': n35 & 1, 'ros_nav_wait_driving_cmd': (n35 >> 1) & 1,
        'ros_nav_recovery': (n35 >> 2) & 1, 'ros_nav_normal_stop': (n35 >> 3) & 1,
        'ros_nav_emergency_stop': (n35 >> 4) & 1, 'ros_nav_driving_abort': (n35 >> 5) & 1,
    })
    d['ros_nav_current_node_id'], d['ros_nav_next_node_id'] = struct.unpack_from('<II', s, 36)
    d['ros_nav_distance_remaining'] = struct.unpack_from('<f', s, 44)[0]
    d['ros_nav_number_of_poses_remaining'] = struct.unpack_from('<H', s, 48)[0]
    d['ros_nav_cmd_seq_num'] = s[50]
    d['ros_dock_cmd_seq_num'] = s[51]
    d['ros_cmd_ack_seq'] = s[52]
    d['ros_cmd_ack_code'] = s[53]
    d['ros_cmd_ack_name'] = ACK_NAMES.get(s[53], str(s[53]))
    d['ros_error_code'] = struct.unpack_from('<I', s, 56)[0]
    return d


def encode_status_bytes(**fields):
    """테스트용: decode_ros_status 의 역 (일부 필드만)."""
    s = bytearray(STATUS_LEN)
    bits34 = ['ros_nav_activation', 'ros_nav_driving', 'ros_nav_path_search', 'ros_nav_pause',
              'ros_dock_docking', 'ros_dock_docking_complete', 'ros_nav_is_destination_reached',
              'ros_nav_obstacle_detected']
    bits35 = ['ros_nav_abnormal_stop', 'ros_nav_wait_driving_cmd', 'ros_nav_recovery', 'ros_nav_normal_stop',
              'ros_nav_emergency_stop', 'ros_nav_driving_abort']
    for i, k in enumerate(bits34):
        if fields.get(k):
            s[34] |= 1 << i
    for i, k in enumerate(bits35):
        if fields.get(k):
            s[35] |= 1 << i
    struct.pack_into('<f', s, 44, fields.get('ros_nav_distance_remaining', 0.0))
    s[50] = fields.get('ros_nav_cmd_seq_num', 0)
    s[52] = fields.get('ros_cmd_ack_seq', 0)
    s[53] = fields.get('ros_cmd_ack_code', 0)
    return bytes(s)
