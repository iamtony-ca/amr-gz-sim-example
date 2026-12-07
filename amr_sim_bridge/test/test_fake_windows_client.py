"""[isaac_fleet_ws] fake_windows_client 루프백 시험 (ROS 불필요).

하네스 배치(winros_bridge 10.250.0.15:base+k ↔ 관제 10.250.0.14:base+k)를 루프백 주소 두 개로 흉내낸다:
가짜 winros_bridge = 127.0.0.1:base+k bind, 응답은 127.0.0.2:같은 포트로. 클라이언트 = 127.0.0.2 bind.
포트는 6101 대신 시험 전용 높은 포트를 쓴다 (실제 판과 겹치지 않게).
"""
import json
import math
import os
import select
import socket
import struct
import sys
import threading

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from amr_sim_bridge import fake_windows_client as FW  # noqa: E402
from amr_sim_bridge import winros_proto as W  # noqa: E402

ROBOT, SERVER = '127.0.0.1', '127.0.0.2'


def _free_base():
    for base in range(46101, 47000, 10):
        ok = True
        socks = []
        try:
            for k in range(3):
                for host in (ROBOT, SERVER):
                    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    socks.append(s)
                    s.bind((host, base + k))
        except OSError:
            ok = False
        finally:
            for s in socks:
                s.close()
        if ok:
            return base
    pytest.skip('free port 없음')


class FakeBridge:
    """winros_bridge 흉내: 7777 → 위치, 8000 → 상태, 8888 → 짧은 응답, 나머지는 기록."""

    def __init__(self, base):
        self.base = base
        self.got = []
        self.socks = []
        self.stop = False
        for k in range(3):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind((ROBOT, base + k))
            self.socks.append(s)
        self.th = threading.Thread(target=self.loop, daemon=True)
        self.th.start()

    def loop(self):
        while not self.stop:
            ready, _, _ = select.select(self.socks, [], [], 0.05)
            for s in ready:
                try:
                    data, addr = s.recvfrom(65535)
                except OSError:
                    continue
                mid, args = W.decode_request(data)
                self.got.append((s.getsockname()[1], mid, args, addr))
                port = s.getsockname()[1]
                if mid == W.ONLINE:
                    pkt = W.header(W.ONLINE, W.RESP_PREFIX) + b'\x00' + struct.pack('<6d', -15.5, 0.4, math.pi, 0, 0, math.pi)
                elif mid == W.STATUS:
                    pkt = W.header(W.STATUS, W.RESP_PREFIX) + W.encode_status_bytes(
                        ros_nav_activation=1, ros_cmd_ack_seq=7, ros_cmd_ack_code=4, ros_nav_distance_remaining=1.5)
                elif mid == W.INITIATION:
                    pkt = W.header(W.INITIATION, W.RESP_PREFIX) + b'\x00' * 4
                else:
                    continue
                s.sendto(pkt, (SERVER, port))     # 실제 winros_bridge: server_ip:같은 포트

    def close(self):
        self.stop = True
        self.th.join(timeout=2)
        for s in self.socks:
            s.close()


@pytest.fixture
def bridge():
    b = FakeBridge(_free_base())
    yield b
    b.close()


def _run(tmp_path, base, *args, capsys=None):
    run = tmp_path / 'run'
    run.mkdir(exist_ok=True)
    (run / 'robots.json').write_text(json.dumps({
        'robot_ip': ROBOT, 'server_ip': SERVER,
        'robots': [{'mid': 1, 'name': 'r1', 'domain': 150, 'base_port': base - 10},
                   {'mid': 2, 'name': 'r2', 'domain': 151, 'base_port': base}]}))
    return FW.main(['--run', str(run), '--robot', 'r2', '--json', '--timeout', '1.0'] + list(args))


def test_pose_status_init_via_robots_json(tmp_path, bridge, capsys):
    assert _run(tmp_path, bridge.base, 'pose') == 0
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert out['x'] == -15.5 and out['y'] == 0.4
    assert _run(tmp_path, bridge.base, 'status') == 0
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert out['ros_cmd_ack_seq'] == 7 and out['ros_cmd_ack_name'] == 'SUCCEEDED'
    assert _run(tmp_path, bridge.base, 'init') == 0
    ports = {(p, m) for p, m, _, _ in bridge.got}
    # 로봇 r2 의 채널: ONLINE base+0, STCON base+2 (필드 5001/5003 자리)
    assert (bridge.base, W.ONLINE) in ports and (bridge.base + 2, W.STATUS) in ports
    assert (bridge.base + 2, W.INITIATION) in ports
    # 요청은 SERVER 주소, 같은 채널 포트에서 왔다 (fleet_relay_server 와 같은 모양)
    assert all(addr == (SERVER, p) for p, _, _, addr in bridge.got)


def test_drive_and_seq_cmds(tmp_path, bridge, capsys):
    assert _run(tmp_path, bridge.base, 'drive', '--goal', '4.5,-3.0,-1.5708,11,12', '--seq', '7',
                '--wait-ack', '2') == 0
    assert _run(tmp_path, bridge.base, 'pause', '--seq', '8') == 0
    assert _run(tmp_path, bridge.base, 'jog', '0.1', '0.0') == 0
    assert _run(tmp_path, bridge.base, 'reloc', '1.0', '2.0', '0.5') == 0
    import time
    time.sleep(0.3)
    by_mid = {m: (p, a) for p, m, a, _ in bridge.got}
    p, a = by_mid[W.DRIVING_CMD_INFO]
    assert p == bridge.base + 1 and len(a) == 8005
    seq, goals = W.decode_driving_cmd(a)
    assert seq == 7 and goals[0][3:] == (11, 12)
    assert by_mid[W.DRIVING_PAUSE] == (bridge.base + 1, b'\x08')
    assert struct.unpack('<ddd', by_mid[W.RELOCALIZATION_ONLY][1]) == (1.0, 2.0, 0.5)
    assert W.REBOOT not in by_mid


def test_pose_gt_from_poses_log(tmp_path, bridge, capsys):
    run = tmp_path / 'run'
    run.mkdir()
    (run / 'poses.log').write_text('12:00:00.000 r1 0 0 0\n12:00:00.500 r2 -15.45 0.40 180.0\n')
    assert _run(tmp_path, bridge.base, 'pose', '--gt', '--tol', '0.10') == 0
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert out['gt_ok'] and out['gt']['source'] == 'poses.log' and abs(out['err_xy'] - 0.05) < 1e-6


def test_bind_in_use_message(tmp_path, bridge):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((SERVER, bridge.base + 1))      # 릴레이가 그 포트를 잡고 있는 상황
    try:
        with pytest.raises(SystemExit) as e:
            _run(tmp_path, bridge.base, 'status')
        assert 'fleet_relay_server' in str(e.value)
    finally:
        s.close()


def test_timeout_returns_1(tmp_path):
    base = _free_base()                    # 브리지 없음
    assert _run(tmp_path, base, 'pose') == 1
