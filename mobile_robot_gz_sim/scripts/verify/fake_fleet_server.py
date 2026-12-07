#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Windows 관제 서버 대역 — winros_bridge 의 UDP 프로토콜을 그대로 말한다.

`/move_command` 를 직접 쏘는 롱런은 현장 진입점(winros_bridge)과 그 위의 바이너리
패킷 인코딩·seq 처리·monitoring 복귀 경로를 통째로 건너뛴다. 이 스크립트는 그
구간까지 포함해서 검증하기 위해, 실제 관제 서버가 하는 일을 흉내낸다.

      [이 스크립트]  --UDP 8015B DRIVING_CMD_INFO-->  winros_bridge
                                                       -> /move_command
                                                       -> navigation_manager -> Nav2
      [이 스크립트]  <--UDP 60B STATUS(8000)--------  winros_bridge
                                                       <- /ros2_nav2_monitoring_data

프로토콜 (winros_bridge 소스에서 확인한 값)
  헤더 10B : type_id(2) + "AMR"(3) + machine_id(3) + message_id(u16 LE)
             ("AMR" 만 검사한다. 로봇->서버는 "99ROS001" 을 쓴다)
  DRIVING_CMD_INFO(8015) 인자 8005B :
             goal_cnt(u32) + cmd_seq_num(u8) + 250 x [x(f64) y(f64) th(f64)
                                                      from_node(u32) to_node(u32)]
             * 구조체 선언 순서(from,to,pose)와 파서가 읽는 순서(x,y,th,from,to)가
               다르다. 파서 기준으로 쓴다.
  DRIVING_PAUSE/RESUME/STOP(8017/8018/8019) 인자 1B (seq)
  DRIVING_RESET(8039) 인자 0B  * MESSAGE_LENGTH 에 항목이 없어 길이 0 -> seq 전달 안 됨
  STATUS(8000) 요청(인자 0B, 헤더 10B만) -> 응답 60B
             * winros_bridge 는 STATUS 를 주기적으로 밀지 않는다. handler_list_[STATUS]
               = statusHandler 로, "서버가 요청해야 응답" 하는 구조다. 그래서 이 스크립트가
               10Hz 로 요청을 보낸다(현장 관제 서버도 같은 일을 해야 한다).
             응답 60B : nav2 플래그는 byte34/35, node id 36..43,
             distance f32 44..47, poses u16 48..49, cmd_seq u8 50, error u32 56..59

실행 (network namespace 안에서):
  sudo ip netns exec fleet python3 fake_fleet_server.py --loops 0
"""
import os
import argparse
import math
import socket
import struct
import sys
import threading
import time

HDR = b'99AMR001'          # type_id(2) + "AMR" + machine_id(3)
ROBOT_IP = '10.249.0.15'   # sim 가상 주소 (현장 값은 PRIV 문서). winros config 의 my_ip 와 맞춘다
PORT_ONLINE, PORT_GENERAL, PORT_STCON = 5001, 5002, 5003

MSG_STATUS = 8000
MSG_NEIGHBORDATA = 8034
MSG_DRIVING_CMD_INFO = 8015
MSG_DRIVING_PAUSE = 8017
MSG_DRIVING_RESUME = 8018
MSG_DRIVING_STOP = 8019
MSG_DRIVING_RESET = 8039

MAX_GOAL_POS = 250
GOAL_STRIDE = 32
ARG_LEN_DRIVING_CMD = 4 + 1 + MAX_GOAL_POS * GOAL_STRIDE   # 8005

WAYPOINTS = {
    # depot_carto 지도. 예전 경로는 넓은 곳만 직선으로 오가서 너무 쉬웠다.
    # 지금은 (a) 좁은 통로와 (b) 직선으로 못 가서 우회해야 하는 구간을 넣었다.
    # 괄호 안은 벽까지 여유(클리어런스). 로봇 footprint 0.63x0.63 이라 통과에 0.47 m 필요.
    'P1': (0.0, 0.0, 0.0),        # 1.45 m
    'P2': (-4.0, 2.0, 180.0),     # 2.30 m
    'P3': (-11.0, 2.0, 180.0),    # 1.70 m
    'P4': (-12.0, -5.0, -90.0),   # 0.75 m  <- 좁다
    'P5': (-6.0, -6.5, 0.0),      # 1.20 m
    'P6': (-1.0, -5.0, 90.0),     # 2.60 m
    'P7': (-1.0, 1.5, 90.0),      # 1.30 m
}

# 구간별 우회비(경로/직선): P3->P4 는 1.50, P4->P5 는 1.90 으로 planner 를 실제로 태운다.
# 한 바퀴 약 48 m (예전 경로는 대부분 직선이라 우회비 1.0 이었다).
ROUTE = [
    ['P2'],
    ['P3', 'P4'],
    ['P5'],
    ['P6', 'P7'],
    ['P1'],
]


# ---------------------------------------------------------------------- #
# 동적 장애물 - 움직이는 이웃 AMR
# ---------------------------------------------------------------------- #
# gz 에 띄운 물체는 이 환경의 lidar 가 보지 못한다(EGL 소프트웨어 렌더링). 그래서
# 현장과 같은 방식으로, 관제가 내려주는 이웃 AMR 정보를 움직이게 만든다.
# 이게 오히려 현장에 가깝다 - 실제로도 다른 로봇은 센서가 아니라 관제를 통해 알려진다.
#
# machine_id 가 우선권을 가른다. 내 id 는 2 (common_ammr.yaml 의 my_machine_id).
#   id 1 : 나보다 우선 -> 내가 양보하고 선다
#   id 3 : 내가 우선   -> 그대로 진행
# 둘을 섞어야 "양보"와 "통과"가 모두 나온다.
NEIGHBOR_TYPE_ID = 0x08          # AMR_MANIPULATOR_2P_TRAY
NEIGHBOR_MODE_AUTO = 0x10        # winros_bridge: 0x10 이면 "auto"
NEIGHBOR_STATUS_MOVING = 3       # robot_interfaces/AgentStatus STATUS_MOVING

NEIGHBORS = [
    # 중앙 통로를 왕복 - P2<->P3, P7->P1 구간과 겹친다
    {'machine_id': 1, 'speed': 0.35,
     'waypoints': [(-8.0, 0.0), (-2.0, 0.0)]},
    # 남쪽 통로를 왕복 - P5->P6 구간과 겹친다
    {'machine_id': 3, 'speed': 0.30,
     'waypoints': [(-6.0, -6.5), (-1.5, -5.0)]},
]

# [검증용] 캐시 병합 효과를 보려면 이웃이 3대 이상이어야 한다.
# 관제는 이웃 1대당 패킷 1개를 보내고 winros_bridge 는 그걸 그대로
# agent 1개짜리 배열로 발행하므로(amhs winros_bridge),
# 이웃이 2대(자기 제외 1대)면 교체 방식이어도 100% 맞아서 차이가 안 보인다.
EXTRA_NEIGHBORS = [
    {'machine_id': 11, 'speed': 0.25, 'waypoints': [(-11.0, 2.0), (-11.0, -2.0)]},
    {'machine_id': 12, 'speed': 0.28, 'waypoints': [(-4.0, 2.0), (-4.0, -2.0)]},
    {'machine_id': 13, 'speed': 0.22, 'waypoints': [(-9.0, -5.0), (-5.0, -5.0)]},
    {'machine_id': 14, 'speed': 0.30, 'waypoints': [(-1.0, 1.5), (-1.0, -3.0)]},
    {'machine_id': 15, 'speed': 0.26, 'waypoints': [(-12.0, -5.0), (-12.0, -1.0)]},
    {'machine_id': 16, 'speed': 0.24, 'waypoints': [(-7.0, 2.0), (-7.0, -2.0)]},
]


class Status:
    """STATUS(8000) 60바이트 해석 결과."""
    __slots__ = ('seq', 'activation', 'driving', 'path_search', 'pause',
                 'reached', 'obstacle', 'abnormal', 'recovery', 'abort',
                 'cur_node', 'next_node', 'dist', 'poses', 'error', 'stamp')

    @staticmethod
    def parse(b):
        s = Status()
        a, c = b[34], b[35]
        s.activation = bool(a & 0x01)
        s.driving = bool(a & 0x02)
        s.path_search = bool(a & 0x04)
        s.pause = bool(a & 0x08)
        s.reached = bool(a & 0x40)
        s.obstacle = bool(a & 0x80)
        s.abnormal = bool(c & 0x01)
        s.recovery = bool(c & 0x04)
        s.abort = bool(c & 0x20)
        s.cur_node, s.next_node = struct.unpack_from('<II', b, 36)
        (s.dist,) = struct.unpack_from('<f', b, 44)
        (s.poses,) = struct.unpack_from('<H', b, 48)
        s.seq = b[50]
        (s.error,) = struct.unpack_from('<I', b, 56)
        s.stamp = time.time()
        return s


class Fleet:
    def __init__(self):
        self.control_file = None
        self.ctl_stop_pending = False
        self.socks = {}
        for p in (PORT_ONLINE, PORT_GENERAL, PORT_STCON):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
            s.bind(('0.0.0.0', p))
            s.settimeout(0.2)
            self.socks[p] = s
        self.lock = threading.Lock()
        self.status = None
        self.rx_counts = {}
        self.stop = False
        self.poll_hz = 10.0
        self.with_neighbors = False
        self.neighbor_period = 0.2      # 현장 관제 주기 200ms
        self.origin = (-13.314467, -8.237445)   # depot_carto.yaml
        self.resolution = 0.05

    def _rx(self, port):
        s = self.socks[port]
        while not self.stop:
            try:
                data, _ = s.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(data) < 10:
                continue
            mid = struct.unpack_from('<H', data, 8)[0]
            with self.lock:
                self.rx_counts[mid] = self.rx_counts.get(mid, 0) + 1
                if mid == MSG_STATUS and len(data) >= 70:
                    self.status = Status.parse(data[10:70])

    def _neighbor_pos(self, nb, t):
        # [검증용] hold 가 지정된 이웃은 그 자리에 가만히 서 있는다.
        # 이적재/고장 로봇이 통로를 막는 상황을 만들 때 쓴다.
        if nb.get('hold'):
            hx, hy = nb['hold']
            return hx, hy, nb.get('yaw', 0.0), 1.0, 0.0

        """왕복 경로 위의 현재 위치와 진행 방향."""
        wps = nb['waypoints']
        seg = math.hypot(wps[1][0] - wps[0][0], wps[1][1] - wps[0][1])
        # [FIX] hold 로 만들어진 이웃은 speed=0 이고 두 waypoint 가 같다.
        # unhold 로 hold 키만 지우면 여기로 떨어져 0 으로 나누고,
        # 그러면 **_neighbors 스레드가 통째로 죽어** 그 뒤로 이웃이 한 대도
        # 안 나간다(2026-09-17 롱런에서 2시간 넘게 이웃 없이 돌았다).
        if nb['speed'] <= 0.0 or seg <= 1e-6:
            return wps[0][0], wps[0][1], nb.get('yaw', 0.0), 1.0, 0.0
        period = 2.0 * seg / nb['speed']
        u = (t % period) / period            # 0..1
        if u < 0.5:
            f = u * 2.0
            a, b = wps[0], wps[1]
        else:
            f = (u - 0.5) * 2.0
            a, b = wps[1], wps[0]
        x = a[0] + (b[0] - a[0]) * f
        y = a[1] + (b[1] - a[1]) * f
        yaw = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        return x, y, yaw, (b[0] - a[0]) / seg, (b[1] - a[1]) / seg

    def _neighbor_packet(self, machine_id, x, y, yaw_deg, ux, uy,
                         status=NEIGHBOR_STATUS_MOVING):
        """AMR_TO_ROS_NEIGHBORDATA(8034) 100B.
        winros_bridge.cpp 의 파싱 순서 그대로 채운다."""
        gx = int(round((x - self.origin[0]) / self.resolution - 0.5))
        gy = int(round((y - self.origin[1]) / self.resolution - 0.5))
        b = bytearray(100)
        struct.pack_into('<HBHHHBBII', b, 0,
                         machine_id, NEIGHBOR_TYPE_ID,
                         gx & 0xFFFF, gy & 0xFFFF, int(yaw_deg) % 360,
                         status, 0, 0, 0)
        # traj: 앞으로 갈 예정 경로 6점 (0.3m 간격). 비워두면 path_validator 의
        # 튜브 검사가 성립하지 않아 "가만히 서 있는 로봇"처럼 취급된다.
        for k in range(6):
            tx = x + ux * 0.3 * (k + 1)
            ty = y + uy * 0.3 * (k + 1)
            tgx = int(round((tx - self.origin[0]) / self.resolution - 0.5))
            tgy = int(round((ty - self.origin[1]) / self.resolution - 0.5))
            struct.pack_into('<HHH', b, 19 + k * 6,
                             tgx & 0xFFFF, tgy & 0xFFFF, int(yaw_deg) % 360)
        struct.pack_into('<IIHB', b, 79, 0, 0, 0, NEIGHBOR_MODE_AUTO)
        struct.pack_into('<IBBB', b, 90, 0, 0, 0, 0)
        return bytes(b)

    def _neighbors(self):
        """이웃 AMR 을 내려보낸다.

        [주의] 현장 관제는 **200ms 주기(5Hz)** 로, **10m 이내 agent 만** 보낸다.
        시험에서 이보다 빠르게/많이 쏘면 winros_bridge 의 UDP 수신 버퍼가
        넘쳐 주행 명령이 유실된다(2026-09-16 실측: 8대 10Hz 에서 초당 약 30건
        RcvbufErrors, start_timeout 51회). 현장 조건을 넘기지 말 것.
        """
        t0 = time.time()
        while not self.stop:
            t = time.time() - t0
            for nb in NEIGHBORS:
                x, y, yaw, ux, uy = self._neighbor_pos(nb, t)
                try:
                    self.send(PORT_GENERAL, MSG_NEIGHBORDATA,
                              self._neighbor_packet(
                                  nb['machine_id'], x, y, yaw, ux, uy,
                                  nb.get('status', NEIGHBOR_STATUS_MOVING)))
                except OSError:
                    pass
            time.sleep(self.neighbor_period)

    def _control(self):
        """롱런 중 자극을 바꾸기 위한 제어 파일 폴링.

        오케스트레이터가 JSON 한 줄을 써 두면 여기서 읽어 적용하고 파일을 비운다.
        롱런 하나로 변경점 전부를 덮으려면 주행 중에 조건이 바뀌어야 한다.

          {"stop": 1}                  -> main stop 발행 (A-1 정지 통지 경로)
          {"drop": [11, 12]}           -> 해당 이웃 발행 중단 (B-5 캐시 TTL)
          {"restore": true}            -> 이웃 전부 복구
          {"hold": {"5": [x, y, 14]}}  -> 부동 로봇 배치 (B-4 격하)
          {"unhold": [5]}              -> 부동 해제
        """
        import json
        while not self.stop:
            try:
                if self.control_file and os.path.exists(self.control_file):
                    with open(self.control_file, "r+") as f:
                        txt = f.read().strip()
                        f.seek(0); f.truncate()
                    if txt:
                        for line in txt.splitlines():
                            if line.strip():
                                self._apply_control(json.loads(line))
            except Exception as e:
                log(f'[control] 무시: {e}')
            time.sleep(1.0)

    def _apply_control(self, c):
        global NEIGHBORS
        if c.get("stop"):
            self.send_u8(MSG_DRIVING_STOP, int(c["stop"]))
            # [FIX] 관제가 stop 을 보내면 로봇은 선다. 현장에서는 이어서 새 move 가
            # 오는데, 시험에서 stop 만 던지면 그 구간은 영영 못 끝나고
            # goal_timeout(기본 600s)을 통째로 태운다. 유도된 중단임을 알려
            # 즉시 재전송하게 한다.
            self.ctl_stop_pending = True
            log(f'[control] main stop 발행 ({c["stop"]}) - 구간 재전송 예정')
        if c.get("drop"):
            ids = set(int(i) for i in c["drop"])
            with self.lock:
                self._parked = getattr(self, "_parked", [])
                keep = []
                for nb in NEIGHBORS:
                    (self._parked if nb["machine_id"] in ids else keep).append(nb)
                NEIGHBORS = keep
            log(f'[control] 이웃 {sorted(ids)} 발행 중단 -> 남은 {len(NEIGHBORS)}대')
        if c.get("restore"):
            with self.lock:
                NEIGHBORS = NEIGHBORS + getattr(self, "_parked", [])
                self._parked = []
            log(f'[control] 이웃 복구 -> {len(NEIGHBORS)}대')
        if c.get("hold"):
            for k, v in c["hold"].items():
                mid = int(k); hx, hy = float(v[0]), float(v[1])
                st = int(v[2]) if len(v) > 2 else NEIGHBOR_STATUS_MOVING
                found = False
                for nb in NEIGHBORS:
                    if nb["machine_id"] == mid:
                        nb["hold"] = (hx, hy); nb["status"] = st; found = True
                if not found:
                    NEIGHBORS.append({"machine_id": mid, "speed": 0.0,
                                      "waypoints": [(hx, hy), (hx, hy)],
                                      "hold": (hx, hy), "status": st})
                log(f'[control] 이웃 {mid} 정지 ({hx},{hy}) status={st}')
        if c.get("unhold"):
            for mid in c["unhold"]:
                for nb in NEIGHBORS:
                    if nb["machine_id"] == int(mid):
                        nb.pop("hold", None)
                        nb["status"] = NEIGHBOR_STATUS_MOVING
                log(f'[control] 이웃 {mid} 정지 해제')

    def _poll(self):
        """STATUS 를 주기적으로 요청한다. 요청은 general(100ms 타이머) 채널로 보내고
        응답은 winros_bridge 가 stcon 채널로 돌려준다."""
        period = 1.0 / self.poll_hz
        while not self.stop:
            try:
                self.send(PORT_GENERAL, MSG_STATUS, b'')
            except OSError:
                pass
            time.sleep(period)

    def start(self):
        self.threads = [threading.Thread(target=self._rx, args=(p,), daemon=True)
                        for p in self.socks]
        self.threads.append(threading.Thread(target=self._poll, daemon=True))
        if self.control_file:
            self.threads.append(threading.Thread(target=self._control, daemon=True))
        if self.with_neighbors:
            self.threads.append(threading.Thread(target=self._neighbors, daemon=True))
        for t in self.threads:
            t.start()

    def snap(self):
        with self.lock:
            return self.status

    def send(self, port, mid, args=b''):
        pkt = HDR + struct.pack('<H', mid) + args
        self.socks[port].sendto(pkt, (ROBOT_IP, port))
        return len(pkt)

    def send_move(self, seq, pts):
        buf = bytearray(ARG_LEN_DRIVING_CMD)
        struct.pack_into('<I', buf, 0, len(pts))
        buf[4] = seq & 0xFF
        off = 5
        for i, (x, y, yaw_deg) in enumerate(pts):
            struct.pack_into('<dddII', buf, off + i * GOAL_STRIDE,
                             float(x), float(y), math.radians(yaw_deg),
                             i + 1, i + 2)
        n = self.send(PORT_GENERAL, MSG_DRIVING_CMD_INFO, bytes(buf))
        assert n == 10 + ARG_LEN_DRIVING_CMD, n
        return n

    def send_u8(self, mid, v):
        return self.send(PORT_GENERAL, mid, bytes([v & 0xFF]))

    def send_reset(self):
        return self.send(PORT_GENERAL, MSG_DRIVING_RESET, b'')


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)


def drive(fl, seq, names, start_timeout, goal_timeout):
    pts = [WAYPOINTS[n] for n in names]
    fl.send_move(seq, pts)
    log(f'  seq={seq} 명령 전송 -> {">".join(names)}')

    t0 = time.time()
    started = False
    while time.time() - t0 < start_timeout:
        if fl.ctl_stop_pending:
            fl.ctl_stop_pending = False
            return 'ctl_stop'
        s = fl.snap()
        if s and s.seq == seq and (s.driving or s.activation):
            started = True
            break
        time.sleep(0.1)
    if not started:
        return 'start_timeout'

    log(f'  seq={seq} 주행 시작 확인')
    t1 = time.time()
    last = 0.0
    while time.time() - t1 < goal_timeout:
        if fl.ctl_stop_pending:
            fl.ctl_stop_pending = False
            return 'ctl_stop'
        s = fl.snap()
        if s and s.seq == seq:
            if s.reached:
                return 'success'
            if s.abort:
                return 'abort'
            if time.time() - last > 5.0:
                last = time.time()
                log(f'    dist={s.dist:.2f}m poses={s.poses} node {s.cur_node}->{s.next_node}')
        time.sleep(0.1)
    return 'goal_timeout'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--loops', type=int, default=0)
    ap.add_argument('--start-timeout', type=float, default=160.0)
    ap.add_argument('--goal-timeout', type=float, default=600.0)
    ap.add_argument('--on-abort', choices=['retry', 'skip', 'stop'], default='retry')
    ap.add_argument('--wait-status', type=float, default=60.0)
    ap.add_argument('--neighbors', action='store_true',
                    help='움직이는 이웃 AMR 을 함께 내려보낸다 (동적 장애물)')
    ap.add_argument('--neighbor-hz', type=float, default=5.0,
                    help='이웃 데이터 발행 주기(Hz). 현장 관제는 200ms=5Hz')
    ap.add_argument('--extra-neighbors', type=int, default=0,
                    help='EXTRA_NEIGHBORS 에서 N 대를 추가로 내려보낸다 '
                         '(캐시 병합 검증에는 총 3대 이상 필요)')
    ap.add_argument('--control-file', default=None,
                    help='롱런 중 자극을 바꾸기 위한 제어 파일 (JSON 한 줄씩). '
                         '오케스트레이터가 쓰고 서버가 읽어 비운다.')
    ap.add_argument('--no-drive', action='store_true',
                    help='주행 명령을 내리지 않고 이웃만 계속 발행한다. '
                         '로봇을 세워둔 채 코스트맵/캐시 거동만 볼 때 쓴다.')
    ap.add_argument('--no-default-neighbors', action='store_true',
                    help='NEIGHBORS 기본 2대(id 1,3)를 비운다. --hold 로 넣은 '
                         '이웃만 남길 때 쓴다. B-6/B-7 처럼 이웃 한 대의 '
                         '영향만 보려면 배회하는 이웃이 섞이면 안 된다.')
    ap.add_argument('--roam', action='append', default=[],
                    metavar='ID:X1:Y1:X2:Y2:SPEED',
                    help='해당 ID 의 이웃을 (X1,Y1)<->(X2,Y2) 왕복시킨다. --hold 와 달리 '
                         '움직이므로 경로를 반복해서 가로지른다 (B-7 재시도 상한 검증용)')
    ap.add_argument('--hold', action='append', default=[],
                    metavar='ID:X:Y[:STATUS]',
                    help='해당 ID 의 이웃을 (X,Y) 에 정지시킨다. STATUS 는 '
                         'AgentStatus.phase (예: 8=LOADING, 14=ERROR). '
                         '여러 번 지정 가능')
    args = ap.parse_args()

    fl = Fleet()
    fl.with_neighbors = args.neighbors
    fl.neighbor_period = 1.0 / max(0.1, args.neighbor_hz)
    log(f'이웃 발행 주기: {args.neighbor_hz} Hz ({fl.neighbor_period*1000:.0f}ms)')

    if args.no_default_neighbors:
        NEIGHBORS.clear()
        log('기본 이웃 2대(id 1,3) 제거 - --hold 로 넣은 이웃만 발행한다')

    if args.extra_neighbors:
        NEIGHBORS.extend(EXTRA_NEIGHBORS[:args.extra_neighbors])
        log(f'이웃 추가: 총 {len(NEIGHBORS)}대 '
            f'{[nb["machine_id"] for nb in NEIGHBORS]}')

    for spec in args.roam:
        mid, x1, y1, x2, y2, spd = spec.split(':')
        NEIGHBORS.append({'machine_id': int(mid), 'speed': float(spd),
                          'waypoints': [(float(x1), float(y1)), (float(x2), float(y2))]})
        log(f'이웃 {mid} 를 ({x1},{y1})<->({x2},{y2}) {spd} m/s 로 왕복')
    for spec in args.hold:
        parts = spec.split(':')
        mid, hx, hy = int(parts[0]), float(parts[1]), float(parts[2])
        st = int(parts[3]) if len(parts) > 3 else NEIGHBOR_STATUS_MOVING
        found = False
        for nb in NEIGHBORS:
            if nb['machine_id'] == mid:
                nb['hold'] = (hx, hy)
                nb['status'] = st
                found = True
        if not found:
            NEIGHBORS.append({'machine_id': mid, 'speed': 0.0,
                              'waypoints': [(hx, hy), (hx, hy)],
                              'hold': (hx, hy), 'status': st})
        log(f'이웃 {mid} 를 ({hx},{hy}) 에 정지, status={st}')
    fl.control_file = args.control_file
    if args.control_file:
        open(args.control_file, "w").close()
        log(f'제어 파일: {args.control_file}')
    fl.start()
    if args.neighbors:
        log(f'동적 이웃 {len(NEIGHBORS)}대 주입: ' +
            ', '.join(f"id{n['machine_id']}@{n['speed']}m/s" for n in NEIGHBORS))
    log(f'관제 서버 대역 기동. 로봇={ROBOT_IP}, 포트={list(fl.socks)}')

    t0 = time.time()
    while time.time() - t0 < args.wait_status:
        if fl.snap() is not None:
            break
        time.sleep(0.2)
    if fl.snap() is None:
        log('FATAL: winros_bridge 로부터 STATUS(8000) 패킷을 못 받음')
        with fl.lock:
            log(f'  수신 메시지 종류: {fl.rx_counts}')
        return 2
    with fl.lock:
        log(f'STATUS 수신 확인. 수신 메시지 종류: {fl.rx_counts}')

    if args.no_drive:
        log('--no-drive: 주행 명령 없이 이웃만 발행한다. Ctrl-C 로 종료.')
        try:
            while True:
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        fl.stop = True
        return 0

    seq = 0
    loop = 0
    total = ok = 0
    induced = 0          # 시험이 일부러 만든 중단 (실패가 아니다)
    try:
        while True:
            loop += 1
            if args.loops > 0 and loop > args.loops:
                break
            log(f'==================== LOOP {loop} ====================')
            for idx, names in enumerate(ROUTE, 1):
                attempt = 0
                while True:
                    attempt += 1
                    total += 1
                    seq = (seq % 200) + 1
                    r = drive(fl, seq, names, args.start_timeout, args.goal_timeout)
                    tag = f'loop {loop} / seg {idx} ({">".join(names)})'
                    if r == 'success':
                        ok += 1
                        log(f'[OK] {tag} 도착')
                        break
                    if r == 'ctl_stop':
                        # [FIX] 시험이 일부러 넣은 stop. 결함이 아니므로 총계에서 뺀다.
                        total -= 1
                        induced += 1
                        log(f'[INDUCED:ctl_stop] {tag} - 정지 확인 후 재전송')
                        time.sleep(4.0)
                        continue
                    log(f'[FAIL:{r}] {tag} (attempt {attempt})')
                    if r == 'abort':
                        fl.send_reset()          # 현장과 동일: abort 뒤 reset
                        log('  DRIVING_RESET 전송')
                    if args.on_abort == 'retry':
                        time.sleep(2.0)
                        continue
                    if args.on_abort == 'skip':
                        break
                    log('on-abort=stop -> 종료')
                    raise KeyboardInterrupt
                time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        fl.stop = True
        with fl.lock:
            counts = dict(fl.rx_counts)
        log(f'======== 종료: loops={loop} segments={total} success={ok} '
            f'fail={total-ok} induced_stop={induced} ========')
        log(f'수신 메시지 통계: {counts}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
