"""amr_sim_bridge 단위시험 (ROS 실행 불필요).

[isaac_fleet_ws] 원본 prev_sim test/test_protocols.py (sha256 67c59eee…). 바꾼 점: ZED 시험 2개 제거(zed_sim_adapter 안 가져옴),
필드 winros_bridge include 경로를 이 워크스페이스(src/amhs/software/winros_bridge)로 (원본은 /home/amhs/... 하드코딩).

  python3 -B -m pytest -q test/test_protocols.py
"""
import glob
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from amr_sim_bridge import plc_proto as P  # noqa: E402
from amr_sim_bridge import winros_proto as W  # noqa: E402


# --------------------------------------------------------------------------- PLC
def test_plc_requests_match_field_node():
    r = P.make_read_request()
    assert len(r) == 10 and r[1] == 0xF1 and r[3] == 0x01 and sum(r) == 0xF2
    w = P.make_write_request(0x01)
    # SEND_PCK: cmd=0xf200 (LE: 00 F2), length[0]=0x0a00 (LE: 00 0A), data@12
    assert len(w) == 22 and w[:4] == b'\x00\xf2\x00\x0a' and w[12] == 0x01


def test_plc_default_status():
    resp = P.make_response(P.build_status_data())
    assert len(resp) == 60 and resp[0] == 0 and resp[1] == 0x1F and resp[2:10] == bytes(8)
    st = P.decode_response(resp)
    for k in ('protective_front', 'protective_rear', 'ems_front', 'ems_rear', 'bumper', 'encoder_status',
              'monitor_status', 'warning_front', 'warning_rear', 'warning_side', 'warning_top',
              'protective_top', 'protective_side', 'sto', 'driving_sto2', 'manipulator_sto1',
              'manipulator_sto2', 'stand_still', 'range8'):
        assert st[k], k
    for k in ('reset_press', 'lidar_err_front', 'lidar_err_rear', 'range1', 'range2', 'range3', 'range4',
              'range5', 'range6', 'range7', 'tp_use', 'speed_level1'):
        assert not st[k], k
    # bit 48 = packet[10 + 6] bit 0
    assert resp[16] & 0x01 and resp[16] & 0x04  # 48, 50


def test_plc_range_bits():
    def rng(out):
        st = P.decode_response(P.make_response(P.build_status_data(out)))
        return (st['range2'], st['range4'], st['range6'], st['range8'])
    assert rng(0x00) == (0, 0, 0, 1)
    assert rng(0x01) == (1, 1, 1, 0)         # Narrow
    assert rng(0x04) == (1, 1, 1, 1)         # TransRight
    assert rng(0x10) == (1, 1, 1, 1)         # TransLeft
    assert rng(0x02) == (0, 0, 0, 1)         # LidarRestart 만


def test_plc_faults_and_stand_still():
    st = P.decode_response(P.make_response(P.build_status_data(0, False, {'protective_front': False})))
    assert not st['protective_front'] and st['protective_rear'] and not st['stand_still']
    st = P.decode_response(P.make_response(P.build_status_data(0, True, None, (54,), (40,))))
    assert st['lidar_err_front'] and not st['ems_front']


def test_plc_stream_parser():
    sp = P.StreamParser()
    data = P.make_read_request() + P.make_write_request(0x01) + P.make_read_request()
    out = []
    for i in range(0, len(data), 7):   # 쪼개서 넣기
        out += sp.feed(data[i:i + 7])
    assert [k for k, _ in out] == ['read', 'write', 'read']
    assert out[1][1][12] == 0x01
    assert sp.feed(b'\x55\x55') and True


def test_plc_set_area_mapping():
    o = 0
    o = P.apply_set_area(o, 0)
    assert o == 0x01
    o = P.apply_set_area(o, 1)
    assert o == 0x00
    o = P.apply_set_area(o, 2)
    assert o == 0x10
    o = P.apply_set_area(o, 3)
    assert o == 0x14
    o = P.apply_set_area(o, 4)
    assert o == 0x00
    assert P.apply_set_area(0, 5) == 0x02 and P.apply_set_area(0x02, 6) == 0


# --------------------------------------------------------------------------- winros
def test_winros_sizes():
    assert W.SIZEOF_DRIVING_CMD == 8005
    assert len(W.encode_simple(W.ONLINE)) == 10
    assert W.encode_simple(W.ONLINE)[:8] == b'01AMR005'
    assert struct.unpack('<H', W.encode_simple(W.INITIATION)[8:])[0] == 8888
    assert len(W.encode_seq_cmd(W.DRIVING_PAUSE, 3)) == 11
    assert len(W.encode_jog(0.1, 0.2)) == 26
    assert len(W.encode_reloc(1, 2, 3)) == 34


def test_winros_driving_cmd_layout():
    goals = [(4.5, -3.0, -math.pi / 2, 11, 12), (0.0, -6.0, math.pi, 12, 13)]
    pkt = W.encode_driving_cmd(goals, 7)
    assert len(pkt) == 8015
    mid, args = W.decode_request(pkt)
    assert mid == 8015 and len(args) == 8005
    # winros_bridge.cpp 파서: u32 cnt @0, u8 seq @4, goal0 x@5 y@13 th@21 from@29 to@33, goal1 @37
    assert struct.unpack_from('<I', args, 0)[0] == 2 and args[4] == 7
    assert struct.unpack_from('<d', args, 5)[0] == 4.5
    assert struct.unpack_from('<d', args, 13)[0] == -3.0
    assert struct.unpack_from('<I', args, 29)[0] == 11 and struct.unpack_from('<I', args, 33)[0] == 12
    assert struct.unpack_from('<d', args, 37)[0] == 0.0 and struct.unpack_from('<d', args, 45)[0] == -6.0
    seq, g = W.decode_driving_cmd(args)
    assert seq == 7 and g[1][:3] == (0.0, -6.0, math.pi) and g[1][3:] == (12, 13)


def test_winros_responses():
    online = W.header(W.ONLINE, W.RESP_PREFIX) + b'\x00' + struct.pack('<6d', 1, 2, 0.5, 0, 0, 0.5)
    assert len(online) == 59
    d = W.decode_online(online)
    assert d['x'] == 1 and d['y'] == 2 and d['theta'] == 0.5
    st = W.encode_status_bytes(ros_nav_activation=1, ros_nav_driving=1, ros_nav_pause=1,
                               ros_nav_is_destination_reached=1, ros_nav_driving_abort=1,
                               ros_nav_distance_remaining=3.25, ros_nav_cmd_seq_num=9,
                               ros_cmd_ack_seq=9, ros_cmd_ack_code=1)
    # g++ 로 확인한 바이트: [34]=0x4b (bit0,1,3,6), [35]=0x20 (bit5)
    assert st[34] == 0x4B and st[35] == 0x20
    d = W.decode_status(W.header(W.STATUS, W.RESP_PREFIX) + st)
    assert d['ros_nav_driving'] and d['ros_nav_pause'] and d['ros_nav_is_destination_reached']
    assert d['ros_nav_driving_abort'] and abs(d['ros_nav_distance_remaining'] - 3.25) < 1e-6
    assert d['ros_cmd_ack_seq'] == 9 and d['ros_cmd_ack_name'] == 'ACCEPTED'


def _field_include():
    # test/ -> amr_sim_bridge -> prev_sim_adopted -> src
    src = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
    cands = glob.glob(os.path.join(src, 'amhs', 'software', 'winros_bridge', 'winros_bridge', 'include'))
    return cands[0] if cands else None


@pytest.mark.skipif(shutil.which('g++') is None or not os.path.isdir('/opt/ros/jazzy/include'),
                    reason='g++ 또는 ROS include 없음')
def test_winros_struct_sizes_with_gxx():
    inc = _field_include()
    if inc is None:
        pytest.skip('field winros_bridge include 없음')
    src = os.path.join(HERE, 'winros_struct_sizes.cpp')
    with tempfile.TemporaryDirectory() as td:
        exe = os.path.join(td, 'sz')
        flags = ['-I' + p for p in glob.glob('/opt/ros/jazzy/include/*')]
        subprocess.check_call(['g++', '-std=c++17', '-I' + inc] + flags + [src, '-o', exe])
        out = subprocess.check_output([exe]).decode()
    assert 'DrivingCmdData 8005 ' in out
    assert 'RosStatus 60 ' in out and 'Jog 16' in out and 'Pose2D 24' in out
    assert 'ack_seq 52 ack_code 53 nav_seq 50 dist 44' in out
    assert 'byte34=0x4b' in out and 'byte35=0x20' in out
