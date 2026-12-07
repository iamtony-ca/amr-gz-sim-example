"""fake_windows_client: Windows AMR.exe 관제의 winros UDP 쪽을 흉내내는 CLI — [isaac_fleet_ws] fleet 하네스 판.

원본: prev_sim ws/src/sim/amr_sim_bridge/amr_sim_bridge/fake_windows_client.py (sha256 b2eae018…).
원본 전제(1대): winros_bridge 가 netredirect(LD_PRELOAD) 아래에서 127.0.0.1:5001-5003 에 bind 하고 응답을
127.0.0.1:P+10000 으로 보낸다.
우리 하네스 (netredirect 안 씀, netns 로 격리):
  - 로봇 i 의 winros_bridge 는 호스트 netns(컨테이너 host network)에서 INADDR_ANY:base..base+3 에 bind
    (base = 6101 + 10 i, robots.json base_port) 하고, 응답은 server_ip 10.250.0.14:같은 포트 로 보낸다.
  - 10.250.0.14 는 netns isfleet 안의 주소다. 그래서 이 클라이언트는 **netns isfleet 안에서**,
    bind 10.250.0.14:base+k, 송신 10.250.0.15:base+k 로 돌아야 한다 (--run/--robot 이 이 값을 채운다).
  - 같은 포트를 fleet_relay_server.py 가 bind 하므로 **그 로봇의 릴레이가 돌고 있으면 쓸 수 없다**
    (EADDRINUSE 를 만나면 알려 주고 끝낸다). 릴레이 없는 1대 디버그 판에서만 쓴다.
  - netns 진입(sudo ip netns exec isfleet ...)은 하네스 락을 가진 사람만 한다 (CAD_PLAN 6장).
    예) sudo -E ip netns exec isfleet sudo -E -u isaac-sim env PATH="$PATH" PYTHONPATH="$PYTHONPATH" \
          ros2 run amr_sim_bridge fake_windows_client --run <판> --robot r1 pose
  - 원본 방식(127.0.0.1, 응답 P+offset)은 --host 127.0.0.1 --bind-host 127.0.0.1 --base-port 5001 --offset 10000.

예)
  fake_windows_client --run <판> --robot r1 init
  fake_windows_client --run <판> --robot r1 pose [--gt]     # 7777, --gt 는 Isaac /model/r1/pose 와 비교 (그 로봇 도메인)
  fake_windows_client --run <판> --robot r1 status          # 8000 (RosStatus 해석)
  fake_windows_client --run <판> --robot r1 drive --goal 4.5,-3.0,-1.5708 --seq 1 [--wait-ack 10]
  fake_windows_client ... pause --seq 2 | resume --seq 3 | stop --seq 4
  fake_windows_client ... jog 0.1 0.0
  fake_windows_client ... reloc 1.0 2.0 0.0                 # 8002 (winros_bridge 쪽 sim_bin shim 이 있어야 안전)
  fake_windows_client ... monitor --period 0.5 --duration 30
8282(REBOOT)는 보내지 않는다 (서브커맨드 없음).
"""
import argparse
import json
import math
import select
import socket
import sys
import errno
import os
import time

from amr_sim_bridge import fleet as F
from amr_sim_bridge import winros_proto as W


class WinClient:
    """host = winros_bridge 주소, base_port = 그 로봇의 ONLINE 포트(필드 5001 자리).
    응답 수신은 bind_host:(실제 포트 + offset). 하네스 판: offset 0, bind_host = server_ip."""

    def __init__(self, host='10.250.0.15', offset=0, bind_host='10.250.0.14', timeout=1.0, base_port=6101):
        self.host = host
        self.offset = offset
        self.timeout = timeout
        self.base_port = int(base_port)
        self.socks = {}
        try:
            for port in (W.PORT_ONLINE, W.PORT_GENERAL, W.PORT_STCON):
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.socks[port] = s
                s.bind((bind_host, self.port(port) + offset))
                s.setblocking(False)
        except OSError as e:
            self.close()
            if e.errno == errno.EADDRINUSE:
                raise SystemExit('bind %s:%d 사용 중 — 이 로봇의 fleet_relay_server 가 돌고 있으면 쓸 수 없다'
                                 % (bind_host, self.port(port) + offset))
            if e.errno == errno.EADDRNOTAVAIL:
                raise SystemExit('bind 주소 %s 가 이 netns 에 없다 — 하네스 판은 netns isfleet 안에서 실행'
                                 % bind_host)
            raise

    def port(self, field_port):
        return F.channel_port(self.base_port, field_port)

    def close(self):
        for s in self.socks.values():
            s.close()

    def drain(self, port):
        s = self.socks[port]
        n = 0
        while True:
            try:
                s.recvfrom(65535)
                n += 1
            except BlockingIOError:
                return n

    def send(self, port, pkt):
        self.socks[port].sendto(pkt, (self.host, self.port(port)))

    def recv(self, port, want_id, timeout=None):
        s = self.socks[port]
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            r, _, _ = select.select([s], [], [], left)
            if not r:
                return None
            data, _ = s.recvfrom(65535)
            try:
                mid = W.parse_response_header(data)
            except ValueError:
                continue
            if mid == want_id:
                return data

    def request(self, msg_id, pkt=None, resp_port=None, timeout=None):
        port = W.REQUEST_PORT[msg_id]
        rport = resp_port or port
        self.drain(rport)
        self.send(port, pkt if pkt is not None else W.encode_simple(msg_id))
        return self.recv(rport, msg_id, timeout)

    # high level
    def init(self):
        return self.request(W.INITIATION)

    def pose(self):
        r = self.request(W.ONLINE)
        return W.decode_online(r) if r else None

    def status(self):
        r = self.request(W.STATUS)
        return W.decode_status(r) if r else None

    def command(self, msg_id, pkt):
        self.send(W.REQUEST_PORT[msg_id], pkt)


def ground_truth(robot, timeout=5.0):
    """rclpy 로 Isaac 참값 /model/<robot>/pose (TFMessage, child = robot, world = map(grid34)) 한 개 (선택 기능).
    ROS_DOMAIN_ID 는 main() 이 그 로봇 도메인으로 맞춘다."""
    import rclpy
    from tf2_msgs.msg import TFMessage
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    rclpy.init()
    node = rclpy.create_node('isf_fake_windows_client_gt')
    box = {}

    def cb(m):
        for tr in m.transforms:
            if tr.child_frame_id == robot:
                box.setdefault('t', tr.transform)

    node.create_subscription(TFMessage, F.gt_topic(robot), cb,
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    t_end = time.monotonic() + timeout
    while 't' not in box and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    t = box.get('t')
    if t is None:
        return None
    q = t.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return {'x': t.translation.x, 'y': t.translation.y, 'theta': yaw}


def ground_truth_from_log(run, robot):
    """판 폴더의 poses.log (Isaac 참값, 'HH:MM:SS.mmm rN x y yaw_deg', map 좌표, 2 Hz) 마지막 줄.
    netns isfleet 안에서는 DDS 가 호스트 netns 의 Isaac 에 닿지 않으므로 하네스 판에서는 이것을 쓴다."""
    try:
        with open(os.path.join(run, 'poses.log'), 'rb') as f:
            f.seek(0, 2)
            n = f.tell()
            f.seek(max(0, n - 20000))
            lines = f.read().decode(errors='replace').splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        p = line.split()
        if len(p) >= 5 and p[1] == robot:
            try:
                return {'x': float(p[2]), 'y': float(p[3]), 'theta': math.radians(float(p[4])), 'source': 'poses.log'}
            except ValueError:
                continue
    return None


def parse_goal(s):
    v = [float(x) for x in s.split(',')]
    if len(v) < 3:
        raise argparse.ArgumentTypeError('goal = x,y,th[,from,to]')
    return (v[0], v[1], v[2], int(v[3]) if len(v) > 3 else 0, int(v[4]) if len(v) > 4 else 0)


def out(res, as_json):
    if as_json:
        print(json.dumps(res, ensure_ascii=False, sort_keys=True))
    else:
        for k, v in res.items():
            print('%s: %s' % (k, v))


def wait_ack(cli, seq, timeout, want=(1, 4)):
    t_end = time.monotonic() + timeout
    last = None
    while time.monotonic() < t_end:
        st = cli.status()
        if st:
            last = st
            if st['ros_cmd_ack_seq'] == (seq & 0xFF) and st['ros_cmd_ack_code'] in want:
                return st
        time.sleep(0.2)
    return last


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run', default='', help='판 폴더 (robots.json): --robot 의 포트·주소·도메인을 읽는다')
    ap.add_argument('--robot', default='r1')
    ap.add_argument('--host', default=None, help='winros_bridge 주소 (기본 robots.json robot_ip, 10.250.0.15)')
    ap.add_argument('--bind-host', default=None, help='응답 수신 주소 (기본 robots.json server_ip, 10.250.0.14)')
    ap.add_argument('--base-port', type=int, default=None, help='ONLINE 포트 (기본 robots.json base_port, 6101+10i)')
    ap.add_argument('--offset', type=int, default=0, help='응답 수신 포트 = 실제 포트 + offset (하네스 0)')
    ap.add_argument('--timeout', type=float, default=1.0)
    ap.add_argument('--json', action='store_true')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('init')
    p = sub.add_parser('pose')
    p.add_argument('--gt', action='store_true', help='참값과 비교: --run 이면 <판>/poses.log, 아니면 Isaac /model/<robot>/pose (그 로봇 도메인)')
    p.add_argument('--tol', type=float, default=0.10)
    sub.add_parser('status')
    p = sub.add_parser('drive')
    p.add_argument('--goal', type=parse_goal, action='append', required=True)
    p.add_argument('--seq', type=int, required=True)
    p.add_argument('--wait-ack', type=float, default=0.0, help='8000 으로 ACCEPTED/SUCCEEDED 대기 (s)')
    for name in ('pause', 'resume', 'stop', 'reset'):
        p = sub.add_parser(name)
        p.add_argument('--seq', type=int, required=True)
    p = sub.add_parser('jog')
    p.add_argument('v', type=float)
    p.add_argument('w', type=float)
    p = sub.add_parser('reloc')
    p.add_argument('x', type=float)
    p.add_argument('y', type=float)
    p.add_argument('th', type=float, nargs='?', default=0.0)
    p = sub.add_parser('monitor')
    p.add_argument('--period', type=float, default=0.5)
    p.add_argument('--duration', type=float, default=0.0, help='0 = Ctrl-C 까지')
    a = ap.parse_args(argv)

    entry = F.robot_entry(F.load_robots(a.run), a.robot) if a.run else F.default_entry(
        int(a.robot.lstrip('r') or 1) - 1)
    host = a.host or entry['robot_ip']
    bind_host = a.bind_host or entry['server_ip']
    base_port = a.base_port if a.base_port is not None else entry['base_port']
    if a.cmd == 'pose' and a.gt and not a.run:
        os.environ['ROS_DOMAIN_ID'] = str(F.check_domain(entry['domain']))
    cli = WinClient(host, a.offset, bind_host=bind_host, timeout=a.timeout, base_port=base_port)
    rc = 0
    try:
        if a.cmd == 'init':
            r = cli.init()
            res = {'cmd': 'init', 'ok': r is not None, 'len': len(r) if r else 0}
            rc = 0 if r else 1
        elif a.cmd == 'pose':
            pose = cli.pose()
            res = {'cmd': 'pose', 'ok': pose is not None}
            if pose:
                res.update(pose)
            else:
                rc = 1
            if a.gt and pose:
                gt = ground_truth_from_log(a.run, entry['name']) if a.run else ground_truth(entry['name'])
                if gt is None:
                    res['gt'] = None
                    rc = 1
                else:
                    err = math.hypot(pose['x'] - gt['x'], pose['y'] - gt['y'])
                    res.update({'gt': gt, 'err_xy': err})
                    res['gt_ok'] = err <= a.tol
                    rc = 0 if err <= a.tol else 1
        elif a.cmd == 'status':
            st = cli.status()
            res = {'cmd': 'status', 'ok': st is not None}
            if st:
                res.update(st)
            else:
                rc = 1
        elif a.cmd == 'drive':
            pkt = W.encode_driving_cmd(a.goal, a.seq)
            if len(pkt) != W.HEADER_LEN + W.SIZEOF_DRIVING_CMD:
                raise SystemExit('8015 packet length %d' % len(pkt))
            cli.command(W.DRIVING_CMD_INFO, pkt)
            res = {'cmd': 'drive', 'seq': a.seq, 'goals': a.goal, 'bytes': len(pkt)}
            if a.wait_ack > 0:
                st = wait_ack(cli, a.seq, a.wait_ack)
                res['ack'] = (st or {}).get('ros_cmd_ack_name')
                res['ack_seq'] = (st or {}).get('ros_cmd_ack_seq')
                rc = 0 if st and st['ros_cmd_ack_seq'] == (a.seq & 0xFF) and st['ros_cmd_ack_code'] in (1, 4) else 1
        elif a.cmd in ('pause', 'resume', 'stop', 'reset'):
            mid = {'pause': W.DRIVING_PAUSE, 'resume': W.DRIVING_RESUME, 'stop': W.DRIVING_STOP,
                   'reset': W.DRIVING_RESET}[a.cmd]
            pkt = W.encode_seq_cmd(mid, a.seq)
            cli.command(mid, pkt)
            res = {'cmd': a.cmd, 'id': mid, 'seq': a.seq, 'bytes': len(pkt)}
        elif a.cmd == 'jog':
            pkt = W.encode_jog(a.v, a.w)
            cli.command(W.DRIVING_JOG, pkt)
            res = {'cmd': 'jog', 'v': a.v, 'w': a.w, 'bytes': len(pkt)}
        elif a.cmd == 'reloc':
            pkt = W.encode_reloc(a.x, a.y, a.th)
            cli.command(W.RELOCALIZATION_ONLY, pkt)
            res = {'cmd': 'reloc', 'x': a.x, 'y': a.y, 'th': a.th, 'bytes': len(pkt)}
        elif a.cmd == 'monitor':
            t_end = time.monotonic() + a.duration if a.duration > 0 else float('inf')
            n = 0
            while time.monotonic() < t_end:
                pose = cli.pose()
                st = cli.status()
                line = {'t': round(time.time(), 3), 'pose': pose,
                        'status': None if st is None else {k: st[k] for k in (
                            'ros_nav_driving', 'ros_nav_pause', 'ros_nav_is_destination_reached',
                            'ros_nav_driving_abort', 'ros_nav_distance_remaining', 'ros_nav_cmd_seq_num',
                            'ros_cmd_ack_seq', 'ros_cmd_ack_name', 'auto_available', 'ros_error_code')}}
                print(json.dumps(line, ensure_ascii=False), flush=True)
                n += 1
                time.sleep(a.period)
            res = {'cmd': 'monitor', 'samples': n}
        else:
            raise SystemExit(2)
        out(res, a.json)
    except KeyboardInterrupt:
        rc = 130
    finally:
        cli.close()
    return rc


if __name__ == '__main__':
    sys.exit(main())
