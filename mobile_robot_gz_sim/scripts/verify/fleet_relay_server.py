#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[복수대] 릴레이형 가짜 관제 — 실제 로봇 여러 대를 서로의 이웃으로 이어 준다.

fake_fleet_server.py 는 이웃을 waypoint 로 **지어내서** 내려보낸다. 그 이웃은
fleet_decision 을 돌리지 않으므로 "서로 조정 로직을 돌리는 로봇들이 만났을 때" 는
검증되지 않는다. 이 스크립트는 로봇 A 에게서 받은 자세·경로·상태를 로봇 B, C 에게
NEIGHBORDATA 로 되쏜다. 이웃 데이터가 실제로 fleet_decision 을 돌리며 움직이는
다른 로봇의 값이 된다.

로봇 한 대당 winros_bridge 채널 3개(UDP, 포트 base/base+1/base+2)를 따로 연다.
winros_bridge 가 INADDR_ANY:포트 에 bind 하므로 같은 호스트의 로봇들은 포트가
달라야 하고(harness/multi/gen_robot_cfg.py), IP 는 같아도 된다.

  관제 → 로봇 (요청)                   로봇 → 관제 (응답)
  ONLINE(7777)  on base    10Hz        자세 x,y,theta (f64)      on base
  STATUS(8000)  on base+1  10Hz        nav 상태 60B              on base+2
  PATH(8035)    on base+1   5Hz        plan_truncated_short      on base+1
  NEIGHBORDATA(8034) on base+1  5Hz    (다른 로봇들의 자세·경로·상태)

reroute 처리 (사용자 결정, 2026-09-18): 로봇이 goal 을 abort 하면 STATUS 의 abort
비트로 안다. 그러면 reset 뒤 **다른 waypoint 를 경유하는 새 경로**를 내려준다
(관제 실물의 노드 예약·배정까지는 아님).

사용법 (netns fleet 안에서):
  sudo -E ip netns exec fleet python3 fleet_relay_server.py \
      --robots <dir>/robots.json --route 2:P3 --route 1:P2 --loops 0
"""
import argparse
import collections
import json
import math
import os
import re
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import (  # noqa: E402
    ARG_LEN_DRIVING_CMD, GOAL_STRIDE, HDR, MSG_DRIVING_CMD_INFO, MSG_DRIVING_PAUSE,
    MSG_DRIVING_RESET, MSG_DRIVING_RESUME, MSG_DRIVING_STOP, MSG_NEIGHBORDATA, MSG_STATUS,
    NEIGHBOR_MODE_AUTO, NEIGHBOR_TYPE_ID, WAYPOINTS, Status,
)

MSG_ONLINE = 7777
MSG_PATH_REQ = 8035          # AMR_TO_ROS_PATH_DATA  (관제 → 로봇: 경로 달라)
MSG_PATH_REPLY = 8036        # ROS_TO_AMR_PATH_DATA  (로봇 → 관제)

ORIGIN = (-13.314467, -8.237445)     # depot_carto.yaml (기본). --map-yaml 로 바꿀 수 있다 (전용 월드 지도는 origin 이 다르다)
RESOLUTION = 0.05
MAX_TRAJ = 10                        # VehicleDrivingInfoData::MAX_VHL_TRAJECTORY_NUM

# AgentStatus.phase — 로봇의 nav 상태 비트를 관제가 이웃에게 알려 주는 phase 로 옮긴다.
PH_INIT, PH_PATH_SEARCH, PH_WAIT_OBS, PH_MOVING, PH_ARRIVED, PH_PAUSE = 0, 1, 2, 3, 4, 15
PH_AUTORECOVERY, PH_ERROR, PH_WAIT_FLOW = 10, 14, 17     # [10-06 D26-G] Def_DataType.h enum STATUS
# [10-06 D26-G] 이웃 phase 매핑. field = 현장 AMR(Windows) DrivingControl.m_StatusSet.byStatus 흉내 (기본),
#   legacy = 10-06 이전 relay 매핑 (예전 판과 A/B 비교·재현용). 근거는 Robot._phase_field 주석.
#   [10-06 검토] 기본은 legacy — 기존 계획 (--phase-map 없음) 은 예전과 같게 돈다. 새 계획은 --phase-map field 를 적는다.
PHASE_MAP = 'legacy'
# [10-06 D26-G] driving_abort 를 받은 뒤 다음 move 까지의 phase. 현장 executeGoTarget 941-955 → AutoRecovery(REROUTE):
#   bUseReroute=1 이면 STATUS_AUTORECOVERY(10, DC:294), 0 이면 ERR_GLOBAL_PLAN_FAIL → EStop → STATUS_ERROR(14, DC:131).
#   테스트 현장 ini 는 bUseReroute=0 이지만, 사용자 답 Q4 (09-30) "abort 뒤 곧바로 reroute, 최종 goal 그대로" 는 10 쪽이다.
#   현장 값 미확인 (사용자 질문) → 기본 10, --abort-phase 14 로 바꿀 수 있다.
ABORT_PHASE = PH_AUTORECOVERY
# [10-06 Q30·Q33] 이웃 정보 (phase 말고) 를 현장처럼 보낼지. 사용자 (10-06): "ACS 는 항상 AMR 이 주는 데이터 그대로 전송".
#   field = AMR 이 올리는 값 그대로: DetectAmrId 0 (AMR 코드에 대입 없음, PeriodicRoutine.cpp:551), Reroute 노드 0
#           (IsReroute·RerouteInfo 대입 없음), 경로 Traj 는 MOVING(3)·MARKING(5) 일 때만 (PeriodicRoutine.cpp:518-535, 그 밖은 0 →
#           winros_bridge 가 첫 (0,0) 에서 읽기를 멈춰 truncated_path 가 빈다, amhs winros_bridge).
#   legacy = 10-06 이전 relay (cross_agent_id 를 지어 넣음, 정지 로봇 경로도 실음). 기본은 legacy — 기존 계획 불변.
NEIGHBOR_INFO = 'legacy'
# [10-06 Q22] abort·시한 실패 뒤 같은 노선을 다시 보내기 전 대기 [s]. 사용자: "재명령은 1초이내로 거의 바로 진행돼". 기본 2.0 (기존 계획 불변).
RESEND_DELAY = 2.0
# [10-06 재검토] 현장 이웃 경로 = 로봇 경로 (winros_bridge 가 보낸 plan_truncated_short, 4 m) 의 [0, gap, 2·gap, …] 10점
#   (PeriodicRoutine.cpp:515-534, 현장 관제 PC 코드, 테스트 현장 AMRConfig.ini nDrivingPathIndexGap = 2 → 앞 약 1.4 m 만).
#   경로가 먼저 끝나면 나머지 칸은 0 (memset). legacy relay 는 경로 전체를 10점으로 솎아 4 m 를 다 보냈다. field 일 때만 쓴다.
TRAJ_GAP = 0
# [10-07 사용자 Q35] "이웃 경로를 얼마나 보는지는 BT 의 /plan_truncated_short 길이 그대로" → 실험은 모두 4 m 로 통일.
#   TRAJ_GAP 0 (기본) = field 모드도 legacy 처럼 경로 전체 (약 4 m) 를 10점으로 고르게 솎는다. >0 이면 AMR 코드 표본 (path[i·gap]).
FIELD_ABORT_GRACE_SEC = 1.0   # 새 move 직후 이만큼은 직전 goal 의 abort 비트(navigation_manager 가 move 수신 때 지운다)를 무시한다


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)


def sane(x, y, lim=1e4):
    """로봇이 올려보내는 자세/경로에 inf/nan 뿐 아니라 1e308 같은 거대한 유한값도 섞여
    온다 (유효 경로가 없을 때의 쓰레기 값, 2대 첫 기동에서 세 번 당함). 격자 변환에서
    넘치므로 지도 범위(±1e4 m)를 넘는 값은 전부 버린다."""
    return math.isfinite(x) and math.isfinite(y) and abs(x) < lim and abs(y) < lim


def grid(x, y):
    if not sane(x, y):
        return 0, 0
    return (int(round((x - ORIGIN[0]) / RESOLUTION - 0.5)) & 0xFFFF,
            int(round((y - ORIGIN[1]) / RESOLUTION - 0.5)) & 0xFFFF)


class Robot:
    """로봇 한 대와의 채널 3개 + 그 로봇에게서 받은 최신 상태."""

    def __init__(self, spec, robot_ip):
        self.mid = int(spec['mid'])
        self.name = spec.get('name', f'r{self.mid}')
        self.ip = robot_ip
        b = int(spec['base_port'])
        self.p_online, self.p_general, self.p_stcon = b, b + 1, b + 2
        self.socks = {}
        for p in (self.p_online, self.p_general, self.p_stcon):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
            s.bind(('0.0.0.0', p))
            s.settimeout(0.2)
            self.socks[p] = s
        self.lock = threading.Lock()
        self.status = None                 # Status
        self.ever_driven = False           # [09-20] 한 번이라도 주행했는가
        self.pose = None                   # (x, y, theta_rad, stamp)
        self.path = []                     # [(x, y, theta)] plan_truncated_short
        self.path_stamp = 0.0
        self.rx_counts = {}
        self.stop = False
        self.result = {'ok': 0, 'fail': 0, 'detour': 0, 'segments': 0}
        self._seq = 0                      # [09-28 OPS] 노선·제자리 회전 명령이 함께 쓰는 seq
        self._seq_lock = threading.Lock()
        self._owned = set()                # [10-01] 마지막 move 뒤에 보낸 제어 명령 seq (owns 참고)
        self._op_repause = False           # [10-02] 관제 pause 중 새 move → ROS 수신 확인 뒤 pause 를 다시 보낸다
        self._ack_wait_logged = False
        self._field_abort = False          # [10-06 D26-G] 현장 AutoRecovery 래치 (abort 를 본 뒤 다음 move 까지)
        self._field_accepted = False       # [10-06 검토] 이번 move 를 Nav2 가 수락했는가 (seq 일치 + activation/driving)
        self._field_arrived = False        # [10-06 검토] 현장 ARRIVED 4 는 다음 move 까지 남는다 (DC 1203, ExecuteThread 196-210)
        self._move_t = 0.0                 # [10-06 D26-G] 마지막 move 를 보낸 시각
        self._op_stopped = False           # [10-06 D26-G] 마지막 move 뒤 관제 STOP 을 보냈나 ([10-07 Q32] field: 4 래치)
        self._op_pause_in_flow = False     # [10-07 Q32] 관제 pause 가 흐름제어 대기 (17) 중에 걸렸나 — 흐름제어 허가 때 함께 사라진다
        self._last_route = None            # [10-06 D26-G] 시나리오 route 의 마지막 결과 (loop until 용)
        self._wd_kind = None               # [10-08 Q56] 마지막 drive 를 relay 자체 감시가 끊었으면 그 종류 (stuck_at_goal·idle_abort·start_timeout·goal_timeout)

    def acked(self):
        """[10-02 현장 맞춤] ROS 가 마지막으로 보낸 명령의 seq 를 되돌려 주었나 (현장 현장 관제 PC 코드
        `RosNavCmdSeq != ros_nav_cmd_seq_num` 이면 executeGoTarget 이 그 주기를 건너뛴다 → pause·resume 을 보내지 않는다).
        navigation_manager 는 새 move 의 seq 를 Nav2 가 goal 을 수락할 때(_move_response_callback) 보고한다.
        예전 relay 는 새 move 1 ms 뒤에 흐름제어 pause 를 보내서, 옛 goal 취소 중에 도착한 pause 가 옛 goal 에 붙고
        새 goal 발송 때 지워졌다 → 허가 없이 교차로 진입 (A1_block_cor2 r3 13:02:49, 10-02)."""
        st = self.status
        return st is not None and st.seq == self._seq

    def next_seq(self):
        # [10-01 현장 맞춤] 현장 AMR(Windows) DrivingControl 의 RosNavCmdSeq 와 같게: move·pause·resume·stop 이
        #   **한 카운터를 보낼 때마다 +1** 해서 싣는다 (255 다음 0). 예전 relay 는 1~200 을 move 에만 쓰고
        #   pause·resume·stop 에는 마지막 move 의 seq 를 그대로 실었다 (현장과 다름, Q1).
        with self._seq_lock:
            self._seq = (self._seq + 1) % 256
            return self._seq

    def owns(self, st_seq, move_seq):
        """[10-01] 보고 seq 가 이 이동 명령(move_seq) 또는 그 뒤에 보낸 제어 명령(pause·resume·stop)의 seq 인가.
        현장 AMR 은 ROS 가 되돌려 준 seq 가 마지막으로 보낸 seq 와 같은지로 수락을 확인한다(현장 관제 PC 코드).
        navigation_manager 는 pause·resume·stop 의 seq 로 보고 seq 를 바꾸므로, 주행 상태를 이동 명령에 묶으려면
        그 뒤의 제어 명령 seq 도 같은 주행으로 본다. 더 새 move 를 보냈으면 옛 move 의 것이 아니다."""
        if st_seq is None:
            return False
        m = move_seq & 0xFF
        if st_seq == m:
            return True
        return getattr(self, 'cmd_seq', None) == m and st_seq in self._owned

    def _ctl_seq(self):
        s = self.next_seq()
        self._owned.add(s)
        self.last_ctl_seq = s
        return s

    # ---------------- 수신 ----------------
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
            body = data[10:]
            with self.lock:
                self.rx_counts[mid] = self.rx_counts.get(mid, 0) + 1
                if mid == MSG_STATUS and len(body) >= 60:
                    self.status = Status.parse(body[:60])
                    if self.status.driving:
                        self.ever_driven = True       # [09-20] idle → ARRIVED 판정용
                elif mid == MSG_ONLINE and len(body) >= 1 + 8 * 3:
                    x, y, th = struct.unpack_from('<ddd', body, 1)
                    self.pose = (x, y, th, time.time())
                elif mid == MSG_PATH_REPLY and len(body) >= 8:
                    # [FIX 09-19] winros_bridge::sendThisPath 는 header(8)+id(2) 뒤에 **nDataLen(4)** 을 먼저 보내고
                    # 그 다음 path_count(4) + Pose2D(24)×n 이다. 예전에는 nDataLen 을 count 로 읽고 4 B 어긋난
                    # 자리에서 double 을 풀어 모든 경로점이 (0,0) 근처 쓰레기로 나갔다 → S1~S16 의 이웃 '경로 튜브'
                    # 는 전부 엉뚱한 곳에 그려졌고, v2 의 같은 경로·예측 판정도 못 썼다.
                    (n,) = struct.unpack_from('<I', body, 4)
                    n = min(n, (len(body) - 8) // 24)
                    self.path = [struct.unpack_from('<ddd', body, 8 + i * 24) for i in range(n)]
                    self.path_stamp = time.time()
                    # [진단 09-19] 이웃 경로가 (0,0) 으로 나가던 문제 — 받은 그대로를 10 s 마다 찍는다
                    if time.time() - getattr(self, '_path_dbg_t', 0.0) > 10.0:
                        self._path_dbg_t = time.time()
                        head = [tuple(round(v, 2) for v in pt) for pt in self.path[:2]]
                        log(f'[{self.name}] path reply: count {n} body {len(body)} B head {head} '
                            f'tail {[tuple(round(v, 2) for v in pt) for pt in self.path[-1:]]}')

    def _poll(self):
        k = 0
        while not self.stop:
            try:
                self.send(self.p_general, MSG_STATUS)
                self.send(self.p_online, MSG_ONLINE)
                if k % 2 == 0:
                    self.send(self.p_general, MSG_PATH_REQ)
            except OSError:
                pass
            k += 1
            time.sleep(0.1)

    def start(self):
        self.threads = [threading.Thread(target=self._rx, args=(p,), daemon=True)
                        for p in self.socks]
        self.threads.append(threading.Thread(target=self._poll, daemon=True))
        for t in self.threads:
            t.start()

    # ---------------- 송신 ----------------
    def send(self, port, mid, args=b''):
        pkt = HDR + struct.pack('<H', mid) + args
        self.socks[port].sendto(pkt, (self.ip, port))
        return len(pkt)

    def cur_seq(self):
        """[09-28 L3] 제어 명령(pause·resume·stop)에 실을 seq — 관제가 마지막으로 보낸 이동 명령의 seq.
        navigation_manager 는 pause/resume 의 seq 로 보고 seq 를 덮어쓴다(_pause_callback). 그래서 새 명령 직후
        아직 옛 seq 를 보고하는 STATUS 값을 실으면 보고 seq 가 옛 값으로 돌아가고, 출발 확인(seq 일치)이 영영 안 된다
        (op_l3_D r2: 교차로 접근 구역 안에서 출발 → 1 s 뒤 흐름제어 pause seq 0 → start_timeout)."""
        if getattr(self, 'cmd_seq', None) is not None:
            return self.cmd_seq
        st = self.status
        return st.seq if st is not None else 0

    def send_move(self, seq, pts):
        self.cmd_seq = seq & 0xFF
        self._owned = {self.cmd_seq}
        # [10-06 D26-G] 현장 InsertGeneralCmd(DC:323) 는 새 명령마다 상태를 INIT 으로 되돌린다 → AutoRecovery·STOP 래치 해제
        self._field_abort = False
        self._field_accepted = False
        self._field_arrived = False
        self._op_stopped = False
        self._op_pause_in_flow = False
        self._move_t = time.time()
        buf = bytearray(ARG_LEN_DRIVING_CMD)
        struct.pack_into('<I', buf, 0, len(pts))
        buf[4] = seq & 0xFF
        for i, (x, y, yaw_deg) in enumerate(pts):
            struct.pack_into('<dddII', buf, 5 + i * GOAL_STRIDE,
                             float(x), float(y), math.radians(yaw_deg), i + 1, i + 2)
        rc = self.send(self.p_general, MSG_DRIVING_CMD_INFO, bytes(buf))
        # [09-29 D10 확인] 새 move 는 navigation_manager 가 goal 을 보낼 때 /nav_pause_flag 를 내린다 (의도된 동작:
        #   "새 move 는 관제의 새 지시라 직전 pause 는 무효"). 현장 AMR 계층(현장 관제 PC 코드)은 새 명령마다 상태를
        #   STATUS_INIT 으로 되돌리고, 다음 주기에 FlowControlInfo.waiting 이 참이면 pause 를 **다시** 보낸다
        #   (executeGoTarget: "Wait, By FlowControl" → DrivingPauseCmdToNav2). 관제 pause(DrivingPause)도 같다.
        #   예전 relay 는 흐름제어 대기 중 'paused' 표시를 그대로 둬서 다시 보내지 않았다 → 허가 없이 교차로에 들어갔다
        #   (L5m_dense2 r1 08:11:48, 정원 2/2 인데 3대째). 현장처럼 새 move 뒤 다시 세운다.
        f = FLOW_STATE.get(self.mid)
        if f is not None and f.get('state') in ('REQUEST', 'WAITING') and f.get('paused'):   # REQUEST = 재요청 틱 (paused 는 그대로 참)
            f['paused'] = False            # 다음 흐름제어 틱이 새 seq 로 pause 를 다시 보낸다
            log(f'[flow][r{self.mid}] 대기 중 새 move(seq={seq & 0xFF}) → 허가 전이라 pause 를 다시 건다 (현장 DrivingControl 과 같게)')
        if self.mid in OP_HOLD:
            # [10-02] 현장 DrivingControl 은 ROS 가 새 move 의 seq 를 되돌려 준 뒤 다음 주기에 DrivingPause 를 보낸다.
            #   곧바로 보내면 navigation_manager 가 옛 goal 에 붙여 버린다 → flow_control_manager 가 수신 확인 뒤 보낸다.
            self._op_repause = True
            log(f'[OPS] {self.name} 관제 pause 중 새 move(seq={seq & 0xFF}) → ROS 수신 확인 뒤 pause 다시 보냄')
        return rc

    def send_reset(self):
        return self.send(self.p_general, MSG_DRIVING_RESET)

    def send_pause(self, seq):
        """[09-20 사용자] 현장 관제는 교차로를 한 번에 한 대만 통과시키고, 접근하는 다른 로봇에는 pause 를 건다."""
        return self.send(self.p_general, MSG_DRIVING_PAUSE, bytes([self._ctl_seq()]))   # [10-01] 현장처럼 새 seq (+1)

    def send_resume(self, seq, op=False):
        # [09-28 OPS] 하네스가 건 관제 pause(OP_HOLD) 동안에는 흐름제어·교차로 관제의 resume 을 보내지 않는다.
        # 같은 PAUSE/RESUME 경로라서, 안 막으면 교차로 개방이 6 분짜리 관제 pause 를 풀어 버린다.
        if not op and self.mid in OP_HOLD:
            if PHASE_MAP == 'field' and self._op_pause_in_flow:
                # [10-07 Q32-3] 현장: 흐름제어 대기 (17) 중 TP pause 는 17 을 유지하다 흐름제어 허가 (DrivingPauseReset) 때 함께 사라진다
                OP_HOLD.pop(self.mid, None)
                self._op_pause_in_flow = False
                log(f'[OPS] {self.name} 흐름제어 허가 — 17 중에 걸린 관제 pause 도 함께 풀림 (현장 DrivingPauseReset)')
                return self.send(self.p_general, MSG_DRIVING_RESUME, bytes([self._ctl_seq()]))
            log(f'[OPS] {self.name} resume_suppressed (관제 pause 유지 중, 흐름제어 resume 무시)')
            return 0
        return self.send(self.p_general, MSG_DRIVING_RESUME, bytes([self._ctl_seq()]))  # [10-01] 현장처럼 새 seq (+1)

    def send_stop(self, seq, op=True):
        """[09-28 OPS] 관제 STOP (DRIVING_STOP 8019, 인자 seq 1 B). send_reset(8039) 과 다르다.
        [10-07 Q32-1] op=False 는 abort·reroute 의 AutoRecovery Stop() (move → stop → move) — 현장은 abort 래치 (10) 를 그대로 둔다."""
        if op:
            self._op_stopped = True        # [10-07 Q32-1] field: 관제 STOP = MoveStart OFF → RunningOff → ARRIVED 4, 다음 move 까지
        return self.send(self.p_general, MSG_DRIVING_STOP, bytes([self._ctl_seq()]))    # [10-01] 현장처럼 새 seq (+1)

    # ---------------- 스냅샷 ----------------
    def snap(self):
        with self.lock:
            return self.status, self.pose, list(self.path)

    def phase(self, st):
        if PHASE_MAP == 'legacy':
            return self._phase_legacy(st)
        return self._phase_field(st)

    def _phase_field(self, st):
        """[10-06 D26-G] 현장 phase = 보내는 로봇의 Windows DrivingControl.m_StatusSet.byStatus 그대로
        (현장 관제 PC 코드 → StatusCommon.Status → 현장 관제 PC 코드 이웃 송신 → amhs winros_bridge phase).
        ACS 는 값을 만들지 않는다. 아래 줄 번호는 현장 관제 PC 코드 (DC).
          - 부팅 뒤 명령을 한 번도 안 받음 → INIT 0 (DC init() 96)
          - move 를 ROS 로 보낸 순간 MOVING 3 (DC 2424·2496). ROS 가 그 seq 를 돌려줄 때까지 executeGoTarget 이 957 에서
            일찍 return 해 3 에 머문다 → **READY (Nav2 goal 수락 전, navigation_manager_cmd_node 1186) 는 3**.
            그 동안은 pause·obstacle 비트도 보지 않는다.
          - seq 일치 뒤 (972-1032): 흐름제어 대기 17 > 관제 DrivingPause 15 > obstacle(또는 PLC) 2 > ros_nav_pause 15 > 그 밖 3.
            BT RECOVERY·PLANNING 은 navigation_manager 가 driving 과 구분해 올리지 않는다 (path_search·recovery 비트 미사용,
            ros_nav_recovery 를 읽는 Windows 코드 없음) → 3. PATH_SEARCHING 1 은 현장 어디서도 세우지 않는다.
          - MOVING 에서 is_destination_reached → ARRIVED 4 (DC 1040·1203), 다음 move 까지 유지.
          - MOVING·WAIT_OBS 에서 driving_abort (seq 검사보다 먼저, DC 941-955) → AutoRecovery → ABORT_PHASE (10 또는 14),
            다음 move 까지 유지 (READY timeout abort 도 같다).
          - 관제 STOP 뒤: [10-07 Q32] ARRIVED 4, 다음 move 까지 (1001 MoveStart OFF → RunningOff, Q32_OPERATOR_STOP_PHASE_1007.md)."""
        if st is None or getattr(self, 'cmd_seq', None) is None:
            return PH_INIT
        if self._op_stopped:
            return PH_ARRIVED                   # [10-07 Q32-1] 관제 STOP → 4 (DC 205-215, 다음 job 까지). 예전: legacy 매핑
        if self._field_abort:
            return ABORT_PHASE
        if self._field_arrived:
            return PH_ARRIVED                   # [10-06 검토] 도착 뒤에는 executeGoTarget 이 안 돌아 pause·obstacle 비트를 보지 않는다
        # [10-06 검토] seq 일치만으로는 '수락' 이 아니다. sim 하네스는 READY 중에도 관제 pause 를 보내고 navigation_manager
        #   B2 FIX 가 그 seq 를 돌려준다. 현장 Windows 는 seq 일치 전에는 pause 를 ROS 로 보내지 않으므로 (DC 957 → 972-976,
        #   JobManager 1028-1045 는 DrivingPause 플래그만) READY 는 관제 pause 중에도 3 이다. → Nav2 수락 (activation/driving) 을 따로 기록.
        if st.seq == self._seq and (st.activation or st.driving):
            self._field_accepted = True
        if not self._field_accepted:            # DC 957: RosNavCmdSeq != ros_nav_cmd_seq_num → 일찍 return
            p = PH_MOVING                       # READY · 명령 수신 확인 전
        else:
            f = FLOW_STATE.get(self.mid)
            if f is not None and f.get('state') in ('REQUEST', 'WAITING') and f.get('paused'):
                p = PH_WAIT_FLOW                # DC 1007-1016
            elif self.mid in OP_HOLD:
                p = PH_PAUSE                    # 관제 DrivingPause (DC 972-980)
            elif st.obstacle:
                p = PH_WAIT_OBS                 # DC 982-987
            elif st.pause:
                p = PH_PAUSE                    # DC 989-992
            elif st.reached:
                self._field_arrived = True
                p = PH_ARRIVED                  # DC 1040 → 1203 (다음 move 까지 래치)
            else:
                p = PH_MOVING
        if st.abort and p in (PH_MOVING, PH_WAIT_OBS) and time.time() - self._move_t > FIELD_ABORT_GRACE_SEC:
            self._field_abort = True            # DC 941: abort 는 MOVING·WAIT_OBS 일 때만 본다
            log(f'[phase] {self.name} driving_abort → phase {ABORT_PHASE} (다음 move 까지)')
            return ABORT_PHASE
        return p

    def _phase_legacy(self, st):
        """10-06 이전 매핑 (--phase-map legacy)."""
        if st is None:
            return PH_INIT
        if st.pause:
            return PH_PAUSE
        # [09-20] 명령을 받고 움직인 적이 있는 로봇이 idle 이면 INIT(초기화 중) 이 아니라 ARRIVED(그 자리에 서 있음) 로 보낸다.
        # INIT 으로 보내면 이웃이 immobile 로 격하해 15 s 대기+replan 만 반복한다 (2.0 m 판 07:23~ 3대 잼의 시작).
        if getattr(self, 'ever_driven', False) and not (
                st.driving or st.path_search or st.reached or st.obstacle or st.recovery):
            return PH_ARRIVED
        # [09-19] recovery / 정적 장애물 대기 중인 로봇을 INIT(0) 으로 보내면 이웃이 '영영 못 움직임' 으로 격하해
        # 15 s 마다 replan 만 반복했다 (S18 v1: r2·r3 TYPE_11 각 40회). 곧 움직일 정지(WAITING_FOR_OBS=2) 로 보낸다.
        # 현장 관제의 실제 매핑은 미확인.
        if st.recovery or st.obstacle:
            return PH_WAIT_OBS
        if st.driving:
            return PH_MOVING
        if st.path_search:
            return PH_PATH_SEARCH
        if st.reached:
            return PH_ARRIVED
        return PH_INIT


def _deg(th):
    """rad → 0..359. 로봇이 올려보내는 Pose2D theta 에 inf/nan 이 섞여 온 적이 있다
    (2대 첫 기동, OverflowError 로 릴레이 사망). 유한하지 않으면 0."""
    return int(math.degrees(th)) % 360 if math.isfinite(th) else 0


BLOCKED_GOAL = {}          # [V2.8] mid → (goal_x, goal_y, 명령 시각): 명령을 받고도 아직 출발 못 한 로봇의 목표
GOAL_BLOCK_M = 0.75        # 목표를 '덮었다' 고 볼 중심 거리 (몸체 반지름 0.315 x 2 + 여유)
BLOCKED_REPORT_SEC = 20.0  # 이만큼 못 나가면 그때부터 막은 로봇을 지목한다
BLOCKED_REPORT_ON = True   # [09-21] 끄면 관제가 '막은 로봇' 을 지목하지 않는다 (관제 변경 없이 되는지 보는 대조군)


def detect_amr_id_for(q, st, pose):
    """[09-19] 관제의 detect_amr_id(→ MultiAgentInfo.cross_agent_id) 를 흉내낸다.
    로봇이 올려보내는 것은 obstacle/pause 비트뿐이고 상대 id 는 없다. 관제가 어떻게 정하는지는 미확인이라
    가장 그럴듯한 규칙으로: 로봇이 obstacle 또는 pause 이면 진행 방향 ±90° 안 3 m 이내의 가장 가까운 다른 로봇 id, 아니면 0."""
    if st is None or not (st.obstacle or st.pause) or pose is None:
        return 0
    x, y, th, _ = pose
    if not (math.isfinite(x) and math.isfinite(y)):
        return 0
    best, best_d = 0, 3.0
    for r in ALL_ROBOTS:
        if r is q or r.pose is None:
            continue
        ox, oy = r.pose[0], r.pose[1]
        if not (math.isfinite(ox) and math.isfinite(oy)):
            continue
        d = math.hypot(ox - x, oy - y)
        if d >= best_d:
            continue
        ang = math.atan2(oy - y, ox - x) - (th if math.isfinite(th) else 0.0)
        ang = (ang + math.pi) % (2 * math.pi) - math.pi
        if abs(ang) <= math.pi / 2:
            best, best_d = r.mid, d
    return best


def blocked_by_for(q):
    """[V2.8] q 가 명령을 받고도 못 나가고 있다면, q 의 목표를 몸으로 덮고 있는 로봇 id. 없으면 0."""
    if not BLOCKED_REPORT_ON:
        return 0
    g = BLOCKED_GOAL.get(q.mid)
    if g is None or time.time() - g[2] < BLOCKED_REPORT_SEC:
        return 0
    best, best_d = 0, GOAL_BLOCK_M
    for r in ALL_ROBOTS:
        if r is q or r.pose is None:
            continue
        ox, oy = r.pose[0], r.pose[1]
        if not (math.isfinite(ox) and math.isfinite(oy)):
            continue
        d = math.hypot(ox - g[0], oy - g[1])
        if d < best_d:
            best, best_d = r.mid, d
    return best


def neighbor_packet(q, st, pose, path):
    """로봇 q 의 실제 상태로 AMR_TO_ROS_NEIGHBORDATA(8034) 100B 를 만든다.
    (fake_fleet_server._neighbor_packet 과 같은 배치, traj 만 실제 경로)"""
    x, y, th, _ = pose
    # S7 에서 로봇이 theta=inf 를 올려보낸 표본이 있었다 (x,y 는 정상). 각도만 깨지면 0 으로 두고 보낸다.
    if not math.isfinite(th):
        th = 0.0
    path = [pt for pt in path if sane(pt[0], pt[1]) and math.isfinite(pt[2])]
    yaw_deg = _deg(th)
    gx, gy = grid(x, y)
    b = bytearray(100)
    struct.pack_into('<HBHHHBBII', b, 0, q.mid, NEIGHBOR_TYPE_ID, gx, gy, yaw_deg,
                     q.phase(st), 0, 0, 0)
    # traj: 로봇이 올려보낸 plan_truncated_short 를 최대 10점으로 솎는다.
    pts = path
    if NEIGHBOR_INFO == 'field' and TRAJ_GAP > 0:
        pts = [pts[i * TRAJ_GAP] for i in range(MAX_TRAJ) if i * TRAJ_GAP < len(pts)]   # [10-06 재검토] AMR 코드 표본 (--traj-gap N)
    elif len(pts) > MAX_TRAJ and NEIGHBOR_INFO == 'field':
        # [10-08 Q55 사용자] 현장은 nav2 가 상위로 주는 경로를 그대로 이웃에게 넘긴다 (보통 4 m, 짧으면 짧게) — 10점으로 솎아도
        #   첫 점과 **실제 끝점** 을 넣는다. 예전 비례 솎기는 마지막 표본이 경로 90 % 지점이라 4 m 경로가 약 3.5~3.6 m 로 보여
        #   Q35·Q58 A ('4 m 보다 짧으면 끝난 경로') 판정을 흐렸다.
        n = len(pts)
        pts = [pts[round(i * (n - 1) / (MAX_TRAJ - 1))] for i in range(MAX_TRAJ)]
    elif len(pts) > MAX_TRAJ:
        step = len(pts) / MAX_TRAJ
        pts = [pts[int(i * step)] for i in range(MAX_TRAJ)]
    # 남는 칸은 마지막 점(경로가 없으면 본체 위치)으로 채운다.
    # 0,0 으로 두면 지도 밖 격자라 path_validator 의 튜브 검사가 엉뚱한 곳을 본다.
    tail = (pts[-1][0], pts[-1][1], pts[-1][2]) if pts else (x, y, th)
    # [10-06 Q33] field: AMR 은 MOVING·MARKING 이 아니면 Traj 를 0 으로 올린다 (raw 0 — 격자 (0,0), 지도 좌표 아님)
    _no_traj = NEIGHBOR_INFO == 'field' and q.phase(st) not in (PH_MOVING, 5)
    for k in range(MAX_TRAJ):
        if _no_traj or (NEIGHBOR_INFO == 'field' and k >= len(pts)):   # field: 경로 끝 뒤 칸은 0 (현장 memset)
            struct.pack_into('<HHH', b, 19 + k * 6, 0, 0, 0)
            continue
        px, py, pth = pts[k] if k < len(pts) else tail
        tgx, tgy = grid(px, py)
        struct.pack_into('<HHH', b, 19 + k * 6, tgx, tgy, _deg(pth))
    # 79: reroute_cur_node(4) reroute_next_node(4) detect_amr_id(2) mode(1)
    if NEIGHBOR_INFO == 'field':
        _det, _rc, _rn = 0, 0, 0            # [10-06 Q30] AMR 이 올리는 값 그대로 (대입 코드 없음 → 0), ACS 는 그대로 전달
    else:
        _det = detect_amr_id_for(q, st, pose) or blocked_by_for(q)   # [V2.8] 출발을 막고 있는 로봇도 지목한다
        # [09-23] reroute_cur/next_node 를 실제로 싣는다 — 현장 로봇이 ACS 에 올리는
        # RerouteFromNode/RerouteToNode 와 같은 자리다 (amhs winros_bridge).
        _rc, _rn = REROUTE_SEG.get(q.mid, (0, 0))
    struct.pack_into('<IIHB', b, 79, _rc, _rn, _det, NEIGHBOR_MODE_AUTO)
    # [09-23] area_id / occupancy / transferring / repath_search.
    # MultiAgentInfo 에 이미 있는 필드인데(=로봇 정책이 읽을 수 있다) 여태 0 으로 보내고 있었다.
    # 흐름제어(FlowControlManager 이식본) 의 상태를 그대로 싣는다.
    _f = FLOW_STATE.get(q.mid, {})
    _area = _f.get('area')
    _aid = (AREA_IDS.setdefault(_area, len(AREA_IDS) + 1) if _area else 0)
    _occ = 1 if _f.get('occupancy') else 0
    _rep = 1 if _f.get('state') in ('REQUEST', 'WAITING') else 0
    struct.pack_into('<IBBB', b, 90, _aid, _occ, 0, _rep)
    return bytes(b)


class Relay:
    def __init__(self, robots, hz, pose_ttl=1.0, include_self=True):
        self.robots = robots
        # 현장 관제는 이웃 목록에 **자기 자신**도 넣어 보낸다 — agent_layer.isSelf(), path_validator 의
        # self_machine_id_ 건너뛰기, fleet_decision on_collision 의 "Target ID is myself" 가 그 증거다.
        # fleet_decision._check_vehicle_path 는 self._cached_agents[self.my_id] 가 있어야 같은 방향(TYPE_2/12)
        # 판정을 한다. S1~S11 첫 실행까지는 이걸 빼고 보내서 그 분기가 한 번도 안 돌았다 (15:27 발견).
        self.include_self = include_self
        self.period = 1.0 / hz
        self.pose_ttl = pose_ttl
        self.stop = False
        self.sent = 0
        self.errors = 0

    def run(self):
        while not self.stop:
            snaps = {r.mid: (r,) + r.snap() for r in self.robots}
            for r in self.robots:
                for mid, (q, st, pose, path) in snaps.items():
                    if pose is None or (q is r and not self.include_self):
                        continue
                    if time.time() - pose[3] > self.pose_ttl:
                        continue       # 자세가 오래되면 이웃으로 알리지 않는다 (TTL 로 사라짐)
                    if not sane(pose[0], pose[1]):
                        continue       # 자세 자체가 깨진 표본은 건너뛴다
                    if NEIGHBOR_RANGE_M > 0:
                        # [09-21 사용자] 관제는 **10 m 범위 안**의 AMR 만 내려준다 (2차 필터는 로봇의 agent_layer/ROI).
                        _me = snaps.get(r.mid)
                        if _me is not None and _me[2] is not None:
                            if math.hypot(pose[0] - _me[2][0], pose[1] - _me[2][1]) > NEIGHBOR_RANGE_M:
                                continue
                    try:
                        r.send(r.p_general, MSG_NEIGHBORDATA, neighbor_packet(q, st, pose, path))
                        self.sent += 1
                    except OSError:
                        pass
                    except Exception as e:        # noqa: BLE001 — 릴레이 스레드는 죽으면 안 된다
                        self.errors += 1
                        if self.errors <= 3 or self.errors % 100 == 0:
                            import traceback
                            log(f'[relay] {q.name}->{r.name} 패킷 생략: {type(e).__name__}: {e}\n'
                                + traceback.format_exc().splitlines()[-3])
            time.sleep(self.period)


# ---------------------------------------------------------------------- #
# 주행 — 로봇마다 자기 route 를 돈다
# ---------------------------------------------------------------------- #
def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


ALL_ROBOTS = []          # main() 이 채운다. pick_detour 가 다른 로봇의 위치를 보는 용도.

# [09-20 사용자] "현장 관제에는 교차로(crossection)를 한 번에 한 대만 통과시키는 로직이 있다. 접근하는 다른 로봇에는 pause 를 건다."
# 그대로 흉내 낸다: 교차로 사각형마다 점유자 1대. 점유자가 없으면 가장 먼저 접근한 로봇(동률이면 machine_id 작은 쪽)에게 주고,
# 다른 접근 로봇에는 DRIVING_PAUSE, 통과해 나가면 RESUME. 로봇 쪽 조정 로직과 무관하게 관제 계층에서만 판단한다.
JUNCTIONS = []           # [(name, x0, y0, x1, y1)]
JUNCTION_APPROACH_M = 1.2
NEIGHBOR_RANGE_M = 10.0     # [09-21 사용자] 관제가 내려주는 이웃 반경 (0 = 제한 없음)
JUNCTION_CAPACITY = 1       # [09-21 사용자] 교차로 구간 정원 (현장: 1 또는 2대)
JUNCTION_HOLD_SEC = 45.0    # 한 대가 이 시간 넘게 점유하면 강제로 놓아 준다 (고장 대비)


def _in_rect(x, y, r, margin=0.0):
    return (r[1] - margin) <= x <= (r[3] + margin) and (r[2] - margin) <= y <= (r[4] + margin)


# ===================== 현장 FlowControlManager 이식 =====================
# 출처: 현장 관제 PC 코드 (Windows AMR 계층).
# 이 계층은 ACS 와 winros_bridge 사이에 있다 — sim 에서는 **이 릴레이가 바로 그 자리**다.
# 그래서 로봇(ROS) 쪽이 아니라 여기에 상태기계를 둔다.
#
# 현장 상태기계:
#   INITIATION → CHECK_REQUEST_AREA → REQUEST → WAITING → OCCUPANCY → RELEASE → CHECK_RELEASE → COMPLETE
# 핵심은 세 가지다.
#   (1) 로봇이 **스스로 요청하고 허가를 기다린다** (관제가 일방적으로 세우는 게 아니다).
#   (2) 관제가 답이 없으면 **V2V 로 내려간다** — 이웃의 AreaID/Occupancy 를 보고 스스로 판단한다.
#       (`retry_checker_(300)` → `enable_acs_control_ = false`)
#   (3) 점유는 **연속으로 비어 있을 때만** 잡는다 (`v2v_occupancy_checker_(50)` = 100ms x 50 = 5 s).
# 해제는 구역을 벗어났을 때(`checkLeaveArea`) 요청하고 응답을 확인한다.
FLOW_HZ = 10.0                  # 현장 tick 과 같게 100 ms
FLOW_RESP_SEC = 2.0             # release_response_checker_ 와 같은 2 s (통과허가 **개방** 응답 대기)
# [09-29 16:50 정정] 통과허가 **요청** 응답 대기와 V2V 전환 횟수를 현장 코드대로 나눈다.
#   현장: FlowControlInfo.h  response_checker.Init(waiting_time = data.TimeoutLevel, TIME)  (기본 5000 ms)
#         현장 관제 PC 코드  retry_checker_.Init(300, COUNTER) — Check() 는 요청 응답 대기 초과 때만 불린다
#   → V2V 전환은 300 × TimeoutLevel 뒤 (기본 약 25 분). 현장은 항상 ACS 를 쓴다 (사용자 09-29).
#   예전 값(2 s × 15 = 30 s, 주석 "300 x 100ms")은 잘못 읽은 것이라 밀집 판에서 V2V 전환이 잦았다 (L5c_dense2 교착의 한 축).
FLOW_REQ_RESP_SEC = 5.0         # = TimeoutLevel (현장 값 확인 전 기본값, --acs-timeout-level-sec)
FLOW_RETRY_LIMIT = 300          # = retry_checker_(300)  (--acs-retry-limit)
FLOW_V2V_CLEAR_TICKS = 50       # v2v_occupancy_checker_(50) 그대로
FLOW_RELEASE_RETRY = 2          # release_retry_checker_(2)
FLOW_STATE = {}                 # mid -> dict
ACS_AREA = {}                 # area -> {mid: 허가 시각}
ACS_REQ = {}                  # area -> {mid: 마지막 요청 시각}
FLOW_GRANT_MODE = 'on_request'  # [09-30 사용자 Q3] 요청하는 순간 비어 있으면 허가 ('fifo' = 예전 먼저 온 순서)
ACS_FRESH_SEC = 0.25          # '방금 요청' 으로 보는 창 (FLOW_HZ 2~3틱)
FLOW_TIMEOUT_MODE = 'enter'     # [09-30 사용자 Q2] 시간초과면 허가 없이 진입 ('v2v' = 현장 코드 FlowControlManager 의 V2V 전환)
AREA_IDS = {}                   # 구역 이름 -> uint16 id (이웃 패킷용)
REROUTE_SEG = {}                # mid -> (from_node, to_node) 막힌 구간 보고


def _area_at(x, y, margin=0.0):
    for j in JUNCTIONS:
        if _in_rect(x, y, j, margin):
            return j[0]
    return None


def _flow_log(mid, st, area, msg):
    log(f'[flow][r{mid}][Step{st}][{area}] {msg}')


FLOW_TRIGGER = 'path'       # [10-03 사용자 Q15] path = 경로상 폴리곤까지 남은 거리 ≤ N m 에서 요청·pause, rect = 예전 (사각형을 N m 넓힌 영역에 있으면)
FLOW_WITHDRAW_EXTRA_M = 1.0  # 경로가 그 구역을 더는 안 지나간다고 볼 때 N 에 더 보는 거리 (깜빡임 방지)


def _path_ahead(r):
    """지금 자리 → 아직 안 지난 goal 들 (relay 가 보낸 move 의 점, 모서리 보정 포함). 주행 단계가 아니면 None.
    통과한 goal 수 = STATUS next_node - 2 (send_move 의 FromNode=i+1, ToNode=i+2)."""
    ctx = DRIVE_CTX.get(r.mid)
    pose = r.pose
    if ctx is None or ctx.get('pts') is None or pose is None:
        return None
    st = r.status
    k = 0
    if st is not None and r.owns(st.seq, ctx['seq']) and st.next_node >= 2:
        k = min(st.next_node - 2, len(ctx['pts']) - 1)
    return [(pose[0], pose[1])] + [(p[0], p[1]) for p in ctx['pts'][k:]]


def _first_area_on_path(path, horizon, step=0.05):
    """경로를 따라 horizon m 안에서 처음 들어가는 교차로 폴리곤 (이름, 경로 거리). 없으면 None.
    [10-03 사용자 Q15] 현장 관제는 로봇 path pose 기준으로 교차로 zone 이 N m 남으면 pause 를 건다 (N 은 1.5 m 이하)."""
    if not path:
        return None
    d = 0.0
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(seg / step))
        for i in range(1, n + 1):
            dist = d + seg * i / n
            if dist > horizon:
                return None
            a = _area_at(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n)
            if a:
                return a, dist
        d += seg
    return None


def _path_enters(r, area, horizon):
    """경로가 horizon 안에 그 구역으로 들어가나. 주행 단계가 아니면 None (모른다)."""
    path = _path_ahead(r)
    if path is None:
        return None
    hit = _first_area_on_path(path, horizon)
    return hit is not None and hit[0] == area


def flow_control_manager(stop_evt):
    """현장 FlowControlManager 를 로봇마다 하나씩 돌린다."""
    while not stop_evt.is_set():
        time.sleep(1.0 / FLOW_HZ)
        now_t = time.time()
        for r in ALL_ROBOTS:
            f = FLOW_STATE.setdefault(r.mid, {
                'state': 'INIT', 'area': None, 'deadline': 0.0, 'retry': 0,
                'acs': True, 'v2v': 0, 'occupancy': False, 'paused': False,
                'rel_retry': 0})
            if getattr(r, '_op_repause', False) and r.mid in OP_HOLD and r.acked():
                r._op_repause = False
                r.send_pause(r.cur_seq())
                log(f'[OPS] {r.name} 관제 pause 다시 보냄 (ROS 가 새 move seq 수신 확인)')
            elif getattr(r, '_op_repause', False) and r.mid not in OP_HOLD:
                r._op_repause = False
            pose = r.pose
            if pose is None or not (math.isfinite(pose[0]) and math.isfinite(pose[1])):
                continue
            x, y = pose[0], pose[1]
            st = f['state']

            # 1. 흐름제어 영역 진입 여부 확인
            if st == 'INIT':
                inside = _area_at(x, y)
                if FLOW_TRIGGER == 'path':
                    _hit = _first_area_on_path(_path_ahead(r), JUNCTION_APPROACH_M)
                    near = _hit[0] if _hit else None
                else:
                    near = _area_at(x, y, JUNCTION_APPROACH_M)
                if inside:
                    # 이미 안에 있으면 세우지 않는다 (현장 원칙: 구간 안 로봇은 절대 정지시키지 않는다)
                    f.update(area=inside, state='OCCUPANCY', occupancy=True, v2v=0)
                    ACS_AREA.setdefault(inside, {})[r.mid] = now_t
                    _flow_log(r.mid, 5, inside, '구간 안에서 시작 → 바로 점유')
                elif near:
                    f.update(area=near, state='REQUEST', retry=0, acs=True, v2v=0)
                    _flow_log(r.mid, 2, near, '통과허가 영역진입' if FLOW_TRIGGER != 'path'
                              else f'통과허가 요청 (경로상 구역까지 {_hit[1]:.2f} m)')
                continue

            area = f['area']
            if area is None:
                f['state'] = 'INIT'
                continue

            # [10-03 Q15] 허가 전(요청·대기)인데 새 작업의 경로가 그 구역을 더는 안 지나가면 요청을 거둔다.
            #   주행 단계가 아니면(명령 사이) 모르므로 그대로 둔다 — 재요청 횟수(300회)가 명령 사이 틈에 초기화되지 않게.
            if FLOW_TRIGGER == 'path' and st in ('REQUEST', 'WAITING') and not _area_at(x, y) \
                    and _path_enters(r, area, JUNCTION_APPROACH_M + FLOW_WITHDRAW_EXTRA_M) is False:
                ACS_REQ.get(area, {}).pop(r.mid, None)
                ACS_AREA.get(area, {}).pop(r.mid, None)      # 막 허가가 났어도 안 지나가면 돌려준다
                if f['paused'] and r.acked():
                    r.send_resume(r.cur_seq())
                    f['paused'] = False
                if not f['paused']:
                    f.update(state='INIT', area=None, occupancy=False, retry=0, v2v=0)
                    _flow_log(r.mid, 2, area, '경로가 구역을 안 지나감 → 요청 거둠')
                continue

            # 3. 허가를 요청
            if st == 'REQUEST':
                ACS_REQ.setdefault(area, {})[r.mid] = now_t   # [09-30 사용자 Q3] 5 s 마다 새로 요청 — 요청 순간에만 허가를 받을 수 있다
                f['deadline'] = now_t + FLOW_REQ_RESP_SEC     # [09-29] 요청 응답 대기 = TimeoutLevel
                f['state'] = 'WAITING'
                continue

            # 4. 허가가 올 때까지 대기
            if st == 'WAITING':
                if not f['paused']:
                    if r.acked():          # [10-02] 현장처럼 ROS 가 마지막 명령 seq 를 되돌려 준 뒤에만 보낸다
                        r.send_pause(r.cur_seq())
                        f['paused'] = True
                        r._ack_wait_logged = False
                        _flow_log(r.mid, 4, area, '구간 앞 정지, 허가 대기')
                    elif not r._ack_wait_logged:
                        r._ack_wait_logged = True
                        _flow_log(r.mid, 4, area, f'pause 보류 — ROS 가 seq {r._seq} 수신 확인 전 (현장 DrivingControl:957)')
                held = ACS_AREA.setdefault(area, {})
                if f['acs']:
                    if r.mid in held:
                        f.update(state='OCCUPANCY', occupancy=True)
                        _flow_log(r.mid, 4, area, '통과 허가[By ACS]')
                    elif now_t > f['deadline']:
                        f['retry'] += 1
                        if f['retry'] >= FLOW_RETRY_LIMIT:
                            if FLOW_TIMEOUT_MODE == 'enter':
                                # [09-30 사용자 Q2] 현장은 시간초과면 V2V 로 가지 않고 **허가 없이 바로 진입**한다
                                f.update(state='OCCUPANCY', occupancy=True)
                                held[r.mid] = now_t
                                _flow_log(r.mid, 4, area, f'통과 허가 시간초과 {f["retry"]}회 → 허가 없이 진입 (현장 동작)')
                                continue
                            f['acs'] = False
                            _flow_log(r.mid, 4, area,
                                      f'통과 허가 시간초과 {f["retry"]}회 → V2V 로 전환')
                        f['state'] = 'REQUEST'
                else:
                    # V2V: 이웃 중 같은 구역을 점유 중인 로봇이 있는지 본다
                    busy = any(o.mid != r.mid
                               and FLOW_STATE.get(o.mid, {}).get('area') == area
                               and FLOW_STATE.get(o.mid, {}).get('occupancy')
                               for o in ALL_ROBOTS)
                    if busy:
                        f['v2v'] = 0
                    else:
                        f['v2v'] += 1
                        if f['v2v'] >= FLOW_V2V_CLEAR_TICKS:
                            f.update(state='OCCUPANCY', occupancy=True)
                            held[r.mid] = now_t
                            _flow_log(r.mid, 4, area, '통과 허가[By V2V]')
                continue

            # 5. 점유 상태 — 구역을 벗어났는지 본다
            if st == 'OCCUPANCY':
                if f['paused'] and r.acked():      # [10-02] resume 도 수신 확인 뒤 (현장 executeGoTarget 같은 주기)
                    r.send_resume(r.cur_seq())
                    f['paused'] = False
                    _flow_log(r.mid, 5, area, 'resume')
                if f['paused']:
                    # [10-08 pre-field op_pf_04] resume 을 아직 못 보냈으면 (pause 수신 확인 전) 반납 판정을 하지 않는다.
                    #   예전: 같은 초에 pause → 허가 → (pause 로 경로가 비어) '경로가 구역을 안 지나감' → RELEASE → INIT 으로 가
                    #   resume 이 영영 안 나가 r1 이 7.5 분 pause 에 갇혔다 (sim_runs/op_pf_04_l3_D2 01:37:53). 현장 Windows 도
                    #   수신 확인 뒤 resume 을 보내고 (DC 957 → 1018-1027), 반납은 통과 뒤 자리로 한다.
                    continue
                if FLOW_TRIGGER == 'path':
                    # [10-03 Q15] 폴리곤 밖이고 경로가 그 구역으로 (다시) 들어가지 않으면 반납 — 지나갔거나 작업이 구역 앞에서 끝남
                    if _area_at(x, y) != area and \
                            not _path_enters(r, area, JUNCTION_APPROACH_M + FLOW_WITHDRAW_EXTRA_M):
                        f.update(state='RELEASE', rel_retry=0)
                elif _area_at(x, y, JUNCTION_APPROACH_M) != area:
                    f.update(state='RELEASE', rel_retry=0)
                continue

            # 6/7. 통과허가 개방 요청과 응답 확인
            if st == 'RELEASE':
                if f['paused']:                    # [10-08] 반납 전에 걸려 있는 흐름제어 pause 를 먼저 푼다 (위와 같은 사고 방지)
                    if not r.acked():
                        continue
                    r.send_resume(r.cur_seq())
                    f['paused'] = False
                    _flow_log(r.mid, 7, area, '반납 전 resume (pause 가 남아 있었다)')
                ACS_AREA.get(area, {}).pop(r.mid, None)
                ACS_REQ.get(area, {}).pop(r.mid, None)
                f.update(state='CHECK_RELEASE', deadline=now_t + FLOW_RESP_SEC)
                continue
            if st == 'CHECK_RELEASE':
                if r.mid not in ACS_AREA.get(area, {}):
                    _flow_log(r.mid, 7, area, '개방 완료')
                    f.update(state='INIT', area=None, occupancy=False, retry=0, v2v=0)
                elif now_t > f['deadline']:
                    f['rel_retry'] += 1
                    f['state'] = 'RELEASE' if f['rel_retry'] < FLOW_RELEASE_RETRY else 'INIT'
                continue


def acs_area_grant(stop_evt):
    """ACS 쪽 허가 루프 (본문은 _acs_grant_once)."""
    while not stop_evt.is_set():
        time.sleep(1.0 / FLOW_HZ)
        _acs_grant_once(time.time())


def _acs_grant_once(now_t):
    """[09-30 사용자 Q3] 현장 ACS: 정원이 차면 대기. 허가는 **먼저 온 순서가 아니다** —
    대기 중인 호기들이 5 s(TimeoutLevel) 마다 요청하고, **요청하는 순간** 자리가 비어 있으면 그 호기가 들어간다.
    그래서 방금(ACS_FRESH_SEC 안) 요청한 호기에게만 준다. 같은 순간 둘 이상이면 먼저 요청한 쪽.
    FLOW_GRANT_MODE='fifo' 면 예전처럼 먼저 요청한 순서로 준다."""
    for area in list(ACS_REQ):
        held = ACS_AREA.setdefault(area, {})
        # 점유자가 구역을 떠났으면 정리. 시간 기준 강제 해제(JUNCTION_HOLD_SEC, relay 가 고장 대비로 넣은 것)는
        # 'fifo'(예전) 방식에서만 쓴다. [09-30] 현장처럼 점유 호기는 구역을 떠나 개방할 때까지 허가를 쥔다
        # (현장 ACS 가 오래 점유한 호기를 강제로 놓는지는 확인 목록 Q8). 요청 순간 허가 방식에서 강제 해제를 두면
        # 안에 서 있는 로봇이 자리를 잃고 다른 로봇이 들어가 정원을 넘는다.
        for mid in list(held):
            f = FLOW_STATE.get(mid, {})
            if f.get('area') != area or (FLOW_GRANT_MODE == 'fifo' and now_t - held[mid] > JUNCTION_HOLD_SEC):
                held.pop(mid, None)
        free = JUNCTION_CAPACITY - len(held)
        if free <= 0:
            continue
        waiting = sorted(((t, mid) for mid, t in ACS_REQ[area].items() if mid not in held))
        if FLOW_GRANT_MODE == 'on_request':
            waiting = [(t, mid) for t, mid in waiting if now_t - t <= ACS_FRESH_SEC]
        for _, mid in waiting[:free]:
            if FLOW_STATE.get(mid, {}).get('area') != area:
                ACS_REQ[area].pop(mid, None)
                continue
            held[mid] = now_t
            log(f'[acs] {area}: r{mid} 통과 허가 ({len(held)}/{JUNCTION_CAPACITY}, 대기 {len(waiting) - 1})')


def junction_controller(stop_evt, hz=4.0):
    """교차로 구간 예약 — **사용자가 알려준 현장 관제 규칙**(2026-09-21):
      · 교차로 구간은 **정원 N 대**(1 또는 2) 까지만 동시에 들어간다.
      · 정원이 찼는데 또 한 대가 접근하면 **구간 앞에서 pause**. 빠져나가면 즉시 풀린다.
      · 이미 구간 **안**에 있는 로봇은 절대 세우지 않는다 (안에서 서면 세 방향이 함께 막힌다).
    예약은 **먼저 접근한 순서**(대기 시작 시각) 로 준다. 앞선 실험에서 "가까운 로봇 우선" 은 특정 로봇 독식(53/30/0/0/0),
    "5 s 버킷 대기 우선" 은 가까운 로봇을 제치느라 통로가 더 자주 멈췄다(완주 31). 먼저 온 순서가 둘의 문제를 다 피한다.
    """
    holders = collections.defaultdict(dict)   # 교차로 → {machine_id: 점유 시작 시각}
    paused = JC_PAUSED                        # machine_id → 교차로 이름 (관제가 세운 로봇) [09-28 OPS 가 본다]
    wait_since = {}                           # (교차로, machine_id) → 접근 대기 시작 시각 (먼저 온 순서)
    while not stop_evt.is_set():
        time.sleep(1.0 / hz)
        now_t = time.time()
        for j in JUNCTIONS:
            name = j[0]
            inside, approaching = [], []
            for r in ALL_ROBOTS:
                if r.pose is None:
                    continue
                x, y = r.pose[0], r.pose[1]
                if not (math.isfinite(x) and math.isfinite(y)):
                    continue
                if _in_rect(x, y, j):
                    inside.append(r)
                elif _in_rect(x, y, j, JUNCTION_APPROACH_M):
                    approaching.append(r)
            held = holders[name]
            # 1) 구간 안에 있는 로봇은 무조건 점유자로 친다 (정원을 넘겨도 쫓아내지 않는다)
            for r in inside:
                held.setdefault(r.mid, now_t)
                wait_since.pop((name, r.mid), None)
            # 2) 구간·접근 범위를 벗어났거나 너무 오래 잡고 있으면 놓아 준다
            near_ids = {r.mid for r in inside} | {r.mid for r in approaching}
            for mid in list(held):
                if mid not in near_ids:
                    held.pop(mid, None)
                elif now_t - held[mid] > JUNCTION_HOLD_SEC:
                    log(f'[junction] {name}: r{mid} 점유 {now_t - held[mid]:.0f}s 초과 → 강제 해제')
                    held.pop(mid, None)
            # 3) 접근 로봇은 대기 시작 시각을 기록하고, 자리가 남으면 **먼저 온 순서**로 예약을 준다
            for r in approaching:
                if r.mid not in held:
                    wait_since.setdefault((name, r.mid), now_t)
            free = JUNCTION_CAPACITY - len(held)
            if free > 0:
                cands = sorted((r for r in approaching if r.mid not in held),
                               key=lambda r: wait_since.get((name, r.mid), now_t))
                for r in cands[:free]:
                    held[r.mid] = now_t
                    wait_since.pop((name, r.mid), None)
                    log(f'[junction] {name}: r{r.mid} 통과 허가 '
                        f'(점유 {len(held)}/{JUNCTION_CAPACITY}, 대기 {len(cands) - 1}대)')
            # 4) 예약을 못 받은 접근 로봇만 구간 앞에서 세운다
            for r in approaching:
                if r.mid in held or paused.get(r.mid) is not None:
                    continue
                r.send_pause(r.cur_seq())
                paused[r.mid] = name
                log(f'[junction] {name}: r{r.mid} 구간 앞 pause '
                    f'(점유 {sorted(held)} {len(held)}/{JUNCTION_CAPACITY})')
        # 5) 해제: 예약을 받았거나, 그 교차로에서 멀어졌으면 resume
        for mid, name in list(paused.items()):
            r = next((x for x in ALL_ROBOTS if x.mid == mid), None)
            if r is None:
                paused.pop(mid, None); continue
            j = next((k for k in JUNCTIONS if k[0] == name), None)
            near = False
            if j is not None and r.pose is not None:
                near = _in_rect(r.pose[0], r.pose[1], j, JUNCTION_APPROACH_M)
            if (mid in holders[name]) or (not near):
                r.send_resume(r.cur_seq())
                paused.pop(mid, None)
                log(f'[junction] {name}: r{mid} resume')


def pick_detour(robot, goal_name, exclude, min_away=1.0, occupied=1.2, blocked_seg=None):
    """abort 뒤 경유할 waypoint: 목표·직전 목표를 뺀 나머지 중 현재 위치에서 가장 가까운 것.
    단, 지금 서 있는 자리(min_away 안)는 제외 — 그건 우회가 아니다 (UDP 시험에서 실제로 골랐다).
    다른 로봇이 서 있는 자리(occupied 안)도 제외 — S5(3대) 에서 셋이 P1/P7 에 몰린 채 서로
    상대가 선 waypoint 를 우회지로 골라 start_timeout 을 반복했다. 관제라면 당연히 아는 정보."""
    _, pose, _ = robot.snap()
    if pose is None:
        return None
    others = []
    for o in ALL_ROBOTS:
        if o is robot:
            continue
        _, op, _ = o.snap()
        if op is not None:
            others.append(op)

    def free(n):
        return all(dist(op, WAYPOINTS[n]) >= occupied for op in others)

    # [09-23 사용자 확인] 실제 관제는 **그때그때 traffic 을 보고** 중간 노드를 정한다(최종 goal 은
    # 같기도 하고 바뀌기도 한다). 기존 구현은 직선거리로 가장 가까운 빈 waypoint 만 골랐다 —
    # traffic 을 전혀 안 본다. 그래서 "고른 경유지가 막힌 통로 안" 인 경우가 생겼고, 로봇은
    # 같은 통로로 다시 보내져 403(경로 이탈 초과) → abort → reroute 를 155회 반복했다.
    # 여기서는 최소한의 traffic 인식을 넣는다: **그 경유지로 가는 직선이 다른 로봇을 스치면 뺀다.**
    def seg_clear(a, b, clear_m):
        ax, ay = a[0], a[1]; bx, by = b[0], b[1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        for op in others:
            px, py = op[0], op[1]
            t = 0.0 if L2 <= 1e-9 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
            if math.hypot(px - (ax + t * dx), py - (ay + t * dy)) < clear_m:
                return False
        return True

    # [09-23 사용자 지시] **구간 회피.** 현장 로봇은 ACS 에 `RerouteFromNode`/`RerouteToNode` 로
    # "이 구간이 막혔다" 고 **구간 자체를 지목**한다(AMR_TO_ACS_ROUTE_INFORMATION). ACS 는 그 구간을
    # 빼고 노선을 다시 짠다. 여기서도 같은 것을 한다: 막힌 구간(내 위치 → 가려던 목표) 의 **가운데 부분**을
    # 금지 구역으로 두고, 그 안을 지나는 후보는 뺀다. 끝점 부근은 빼지 않는다 — 목표에는 어차피 닿아야 한다.
    seg = None
    if blocked_seg:
        (ax, ay), (bx, by) = blocked_seg
        L = math.hypot(bx - ax, by - ay)
        if L > 2 * SEG_AVOID_TRIM_M:
            t0 = SEG_AVOID_TRIM_M / L
            t1 = 1.0 - t0
            seg = ((ax + (bx - ax) * t0, ay + (by - ay) * t0),
                   (ax + (bx - ax) * t1, ay + (by - ay) * t1))

    def seg_seg_dist(p1, p2, q1, q2):
        def pt_seg(px, py, ax, ay, bx, by):
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 <= 1e-9 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
            return math.hypot(px - (ax + t * dx), py - (ay + t * dy))
        return min(pt_seg(p1[0], p1[1], q1[0], q1[1], q2[0], q2[1]),
                   pt_seg(p2[0], p2[1], q1[0], q1[1], q2[0], q2[1]),
                   pt_seg(q1[0], q1[1], p1[0], p1[1], p2[0], p2[1]),
                   pt_seg(q2[0], q2[1], p1[0], p1[1], p2[0], p2[1]))

    def seg_ok(a, b):
        return seg is None or seg_seg_dist((a[0], a[1]), (b[0], b[1]), seg[0], seg[1]) >= SEG_AVOID_M

    base = [(dist(pose, WAYPOINTS[n]), n) for n in WAYPOINTS
            if n != goal_name and n not in exclude
            and dist(pose, WAYPOINTS[n]) >= min_away and free(n)]
    if not base:
        return None
    gp = WAYPOINTS.get(goal_name)
    # 1순위: 가는 길도, 거기서 목표까지도 비어 있다  2순위: 가는 길만 비어 있다  3순위: 예전 규칙
    for stage, pick in enumerate((
            # 1순위: 막힌 구간을 안 지나고, 가는 길도 목표까지도 비어 있다
            lambda n: seg_ok(pose, WAYPOINTS[n])
                      and seg_clear(pose, WAYPOINTS[n], DETOUR_CLEAR_M)
                      and (gp is None or seg_clear(WAYPOINTS[n], gp, DETOUR_CLEAR_M)),
            # 2순위: 막힌 구간만 피한다
            lambda n: seg_ok(pose, WAYPOINTS[n]),
            # 3순위: traffic 만 피한다
            lambda n: seg_clear(pose, WAYPOINTS[n], DETOUR_CLEAR_M),
            # 4순위: 예전 규칙 (폴백)
            lambda n: True)):
        cands = [(d, n) for d, n in base if pick(n)]
        if cands:
            n = min(cands)[1]
            if stage:
                log(f'[{robot.name}] 우회지 {n} (traffic 회피 {stage + 1}순위)')
            return n
    return None


SEG_AVOID_M = 1.2         # [09-23] 막힌 구간에서 이만큼 떨어져야 우회로 인정한다
SEG_AVOID_TRIM_M = 1.5    # 막힌 구간의 양 끝 이만큼은 금지에서 뺀다 (목표에는 닿아야 하므로)
DETOUR_CLEAR_M = 0.9      # [09-23] 우회지로 가는 직선이 다른 로봇을 이만큼 안에서 스치면 그 후보는 뺀다
IDLE_ABORT_SEC = 25.0     # [09-20] 주행 비트가 모두 꺼진 채 이 시간이 지나면 abort 로 보고 재명령 (0=끄기)
# ---------------- [09-28 OPS] 관제 운영 흉내 (OP 수정 검증, verify/OP_SIM_VERIFY_PLAN.md H1) ----------------
# 옵션을 하나도 안 주면 아래는 모두 비어 있고 예전과 똑같이 돈다.
OPS_DWELL = {}      # mid | 'all' -> (dwell_sec, dock_sec)   노선 완주 뒤 이적재 흉내
OPS_YAW = {}        # mid | 'all' -> deg                     dwell 뒤 제자리 회전 명령
OP_HOLD = {}        # mid -> 관제 pause 시작 시각 (하네스가 건 긴 pause·기동 중 pause 동안)
OP_STOPPED = set()  # 하네스가 관제 STOP 을 보낸 로봇 — drive_route 가 곧바로 'op_stop' 으로 끝낸다
D14_MATCH = re.compile(r'yield\] RETREAT to|BackUp action|unwedge\] escape')   # [10-01 D14 재현] 실제 실행 표시만
OP_STOPMOVE = set() # [10-01] 하네스가 "Stop 직후 Move"(같은 쓰레드, ms 간격)를 넣을 로봇
OP_MOVE = set()     # [10-01 D14 재현] 하네스가 "Move 중 Move" 를 넣을 로봇 — drive_route 가 'op_move' 로 끝내고 곧바로 다시 보낸다
DRIVE_CTX = {}      # mid -> {'seq', 'goal'}                  drive_route 의 주행 단계에 있는 동안
JC_PAUSED = {}      # junction_controller 가 세운 로봇 (simple 흐름 모드)
FLAG_DIR = None     # 도킹·기동 신호 파일 폴더 (= robots.json 이 있는 판 폴더)
STUCK_AT_GOAL_SEC = 0.0   # >0 이면 목표 0.5 m 안에 이 시간 이상 머물며 도착 보고가 없을 때 'stuck_at_goal' 로 끊는다 (관제 감시 흉내)

# [12-03 O11·N19] 현장 관제 PC 프로그램의 출발 장치 둘 (--field-start, 기본 off = 예전 relay 그대로).
#   skip   : 현장 관제 PC 코드 makeDrivingCycle — 로봇이 시작 노드 Inposition (< NODE_INPOSITION_BOUNDARY 5 칸
#            = 0.25 m, NodeMap.h:115) 이고 노드까지 nAddWayPointDistance 2 칸 (0.10 m, PathPlanner*.ini:64) 이하면
#            시작 노드를 GlobalPlanInformation 에 넣지 않는다. relay 는 남은 노선 첫 노드 (names[0]) 에 같은 규칙을 쓴다.
#            Inposition 밖 (≥ 0.25 m) 의 '주행 방향 앞 가까운 waypoint 부터' 는 relay 에 간선 내부 waypoint 가 없어 흉내 안 냄.
#   rotate : 현장 관제 PC 코드 executeCheckBeforeRotation — 현재 자세에서 첫 목표점 (GlobalPlanInformation[0]) 을
#            보는 방향 (CalRadPointToPose, 전진) 과 지금 yaw 의 차가 45° 이상이면 goalCnt 1 (x·y 그대로, phi = 그 방향)
#            명령으로 제자리 회전 → 도착 보고 뒤 노선 전체 (executeRotation → DrivingCmdToNav2, 새 seq). abort = 실패.
#   both   : 둘 다 (현장과 같음). 기록 줄: '[FSTART]'.
FIELD_START = 'off'
FIELD_START_INPOS_M = 0.25      # NODE_INPOSITION_BOUNDARY 5 × GRID_TO_METER 0.05
FIELD_START_SKIP_M = 0.10       # nAddWayPointDistance 2 × 0.05 — 이 거리 이하면 시작 노드를 뺀다 (현장: dist > 0.10 일 때만 넣음)
FIELD_START_ROT_DEG = 45.0      # fabs(diff) < 45 이면 회전 건너뜀
FIELD_START_ROT_SEC = 60.0      # 회전 명령 도착 보고를 기다리는 시한 (start_timeout 에 더함, 현장 시한 없음 — 하네스 감시)


# ======================= [10-08 Q60] 현장식 reroute (--reroute-policy field) =======================
# 사용자 결정 (10-08 Q60): "하네스 reroute를 현장방식으로 변경하면 좋겠어."
# 현장 ACS 사실 (사용자 답 10-08): abort 보고 → 1 s 안에 **같은 최종 goal** 로 재명령, 횟수 상한 없음 (Q22).
#   경로는 **사전 정의된 방향 node-edge graph 의 cost** 로만 계산 — 다른 로봇 위치·고장 로봇·점유 통로는 안 본다 (Q10·Q17).
#   연속 실패하면 이미 실패한 중간 경로를 또 보낼 수 있다 (Q17). 최종 goal 은 작업 변경 때만 바뀐다 (Q19).
#   통로는 보통 단방향 차선이고 ACS 는 차선 방향을 지킨다 (Q_a). 빙 돌아가는 대체 경로도 준다 (Q19).
# relay (기본, 기존 계획 불변) = pick_detour: 모든 로봇 위치를 보고 가장 가까운 waypoint 하나를 앞에 붙인다 (차선·graph 무시).
# field = 아래 lane graph + Dijkstra. ALL_ROBOTS 를 읽지 않는다. 실패 지점 간선 cost 는 **이번 계산에만** 올린다 (기억 안 함).
REROUTE_POLICY = 'relay'        # --reroute-policy {relay,field}
LANE_GRAPH = {}                 # node -> {succ: cost [m]}  (field 일 때 main 이 채운다)
LANE_GRAPH_MODE = 'lanes'       # --lane-graph {lanes,routes}: lanes = 노선 간선 + 같은 차선·같은 방향 노드 잇기, routes = 노선 간선만
FIELD_FAIL_PENALTY = 100.0      # --reroute-fail-penalty [m]: 실패 간선에 이번 계산에만 더하는 cost (대체가 이보다 길면 같은 간선을 다시 쓴다)
FIELD_TURN_PENALTY = 0.5        # [m] 45° 넘게 꺾일 때마다 더하는 cost (지그재그 방지, 현장 cost 미확인 — 작게)
FIELD_AT_NODE_M = 0.5           # 로봇이 이 거리 안에 있으면 그 노드 위에 있다고 본다 (현장 CurNode == NextNode)
LANE_TOL_M = 0.05               # 같은 차선 (같은 x 또는 y) 으로 볼 좌표 허용차
FIELD_RESEND_RESULTS = ('abort', 'stuck_at_goal')   # 시나리오 field: 이 결과면 같은 최종 goal 로 재전송


def _ang(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def build_lane_graph(seqs, wps, wrap_seqs=(), extra_edges=(), mode='lanes', tol=LANE_TOL_M):
    """[10-08 Q60] 방향 graph. 노드 = waypoint 이름, 간선 cost = 직선 거리 [m].
    1) 노선 간선: seqs (열린 순서열) 와 wrap_seqs (고리 노선: 마지막 → 처음 도 잇는다) 의 연속 쌍 (순서 = 차선 방향), extra_edges (A, B).
    2) mode 'lanes': 노선 간선 중 축 정렬 (가로·세로) 인 것이 '차선' (축, 좌표, 방향) 을 정의한다. 그 차선 직선 위에 있는
       **모든** waypoint (다른 로봇의 노드 포함) 를 진행 방향 순으로 이웃끼리 잇는다. 단 그 구간이 같은 차선·같은 방향의 노선
       간선 구간들로 덮여 있을 때만 (벽 너머 같은 좌표의 다른 통로를 잇지 않으려고). 같은 자리 (tol 안) 의 노드끼리는 양방향 0 m.
       하네스 지도 (world:grid34 등) 의 통로 정보는 relay 에 안 들어온다 (--wp/--route/--junction 뿐) → graph 의 근거는 노선뿐이다.
    돌려주는 값: (graph, info)."""
    g = collections.defaultdict(dict)
    explicit = []

    def add(a, b, c=None):
        if a == b or a not in wps or b not in wps:
            return
        cost = dist(wps[a], wps[b]) if c is None else float(c)
        if b not in g[a] or cost < g[a][b]:
            g[a][b] = cost

    for s in list(seqs) + list(wrap_seqs):
        for a, b in zip(s, s[1:]):
            explicit.append((a, b))
    for s in wrap_seqs:
        if len(s) > 1:
            explicit.append((s[-1], s[0]))
    for e in extra_edges:
        explicit.append(tuple(e[:2]))
    for a, b in explicit:
        add(a, b)
    for e in extra_edges:                # --lane-edge A>B:COST 는 그 cost 그대로 (직선 거리보다 커도)
        if len(e) > 2 and e[0] != e[1] and e[0] in wps and e[1] in wps:
            g[e[0]][e[1]] = float(e[2])
    lanes = []                       # [(axis, coord, sign, [(lo, hi)])]
    n_lane_edges = 0
    if mode == 'lanes':
        for a, b in explicit:
            if a not in wps or b not in wps:
                continue
            (ax, ay), (bx, by) = wps[a][:2], wps[b][:2]
            if abs(ay - by) <= tol and abs(bx - ax) > tol:
                axis, coord, sign, lo, hi = 'H', (ay + by) / 2, (1 if bx > ax else -1), min(ax, bx), max(ax, bx)
            elif abs(ax - bx) <= tol and abs(by - ay) > tol:
                axis, coord, sign, lo, hi = 'V', (ax + bx) / 2, (1 if by > ay else -1), min(ay, by), max(ay, by)
            else:
                continue
            for ln in lanes:
                if ln[0] == axis and ln[2] == sign and abs(ln[1] - coord) <= tol:
                    ln[3].append((lo, hi))
                    break
            else:
                lanes.append((axis, coord, sign, [(lo, hi)]))
        for axis, coord, sign, ivs in lanes:
            ivs.sort()
            merged = []
            for lo, hi in ivs:
                if merged and lo <= merged[-1][1] + tol:
                    merged[-1][1] = max(merged[-1][1], hi)
                else:
                    merged.append([lo, hi])

            def covered(s0, s1):
                return any(lo - tol <= s0 and s1 <= hi + tol for lo, hi in merged)
            mem = []
            for n, p in wps.items():
                c, s = (p[1], p[0]) if axis == 'H' else (p[0], p[1])
                if abs(c - coord) <= tol and any(lo - tol <= s <= hi + tol for lo, hi in merged):
                    mem.append((s * sign, n))
            mem.sort()
            groups = []
            for s, n in mem:
                if groups and s - groups[-1][0] <= tol:
                    groups[-1][1].append(n)
                else:
                    groups.append((s, [n]))
            for s, ns in groups:                       # 같은 자리 = 같은 노드의 별명
                for a in ns:
                    for b in ns:
                        if a != b:
                            g[a][b] = 0.0 if b not in g[a] else min(g[a][b], 0.0)
            for (s0, ns0), (s1, ns1) in zip(groups, groups[1:]):
                lo_, hi_ = sorted((s0 * sign, s1 * sign))
                if not covered(lo_, hi_):
                    continue
                for a in ns0:
                    for b in ns1:
                        if a != b and b not in g[a]:      # 노선 간선·--lane-edge 의 cost 는 덮어쓰지 않는다
                            n_lane_edges += 1
                            add(a, b)
    info = {'nodes': len(set(g) | {b for a in g for b in g[a]}), 'edges': sum(len(v) for v in g.values()),
            'explicit': len(set(explicit)), 'lanes': len(lanes), 'lane_edges': n_lane_edges, 'mode': mode}
    return dict(g), info


FIELD_HOP_EPS = 1e-3            # 간선 하나당 아주 작은 cost — 같은 길이면 노드가 적은 (= 원래 노선 쪽) 경로


def _seg_overlap(p0, p1, q0, q1, tol=LANE_TOL_M):
    """선분 q0→q1 이 p0→p1 과 같은 직선·같은 방향으로 tol 넘게 겹치는가 (실패 구간을 잘게 나눈 다른 간선도 같은 구간으로 본다)."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    L = math.hypot(dx, dy)
    if L <= tol:
        return False
    ux, uy = dx / L, dy / L
    for q in (q0, q1):
        if abs((q[0] - p0[0]) * uy - (q[1] - p0[1]) * ux) > tol:
            return False
    s0 = (q0[0] - p0[0]) * ux + (q0[1] - p0[1]) * uy
    s1 = (q1[0] - p0[0]) * ux + (q1[1] - p0[1]) * uy
    if s1 <= s0:
        return False
    return min(s1, L) - max(s0, 0.0) > tol


def _edge_cost(graph, wps, a, b, penalty, fail_seg, hop=True):
    c = graph[a][b] + (FIELD_HOP_EPS if hop else 0.0) + (penalty or {}).get((a, b), 0.0)
    if fail_seg is not None and _seg_overlap(fail_seg[0], fail_seg[1], wps[a], wps[b]):
        c += FIELD_FAIL_PENALTY
    return c


def lane_path_cost(graph, wps, path, penalty=None, fail_seg=None, turn_penalty=None, hop=True):
    """경로 (노드 목록) 의 cost — lane_shortest_path 와 같은 셈 (hop=False 면 간선당 FIELD_HOP_EPS 를 뺀 길이·꺾임·벌점만).
    graph 에 없는 간선이 있으면 None."""
    tp = FIELD_TURN_PENALTY if turn_penalty is None else turn_penalty
    cost, hd = 0.0, None
    for a, b in zip(path, path[1:]):
        if b not in graph.get(a, {}):
            return None
        cost += _edge_cost(graph, wps, a, b, penalty, fail_seg, hop)
        p0, p1 = wps[a], wps[b]
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > LANE_TOL_M:
            nh = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            if hd is not None and abs(_ang(nh - hd)) > math.radians(45.0):
                cost += tp
            hd = nh
    return cost


def lane_shortest_path(graph, wps, start, goal, penalty=None, turn_penalty=None, fail_seg=None):
    """[10-08 Q60] 방향 graph 위 Dijkstra (상태 = (노드, 직전 노드), 꺾임 cost 포함). 이번 계산에만 쓰는 cost:
    penalty = {(a, b): 더할 cost}, fail_seg = ((x, y), (x, y)) — 이 구간과 같은 직선·같은 방향으로 겹치는 간선마다 FIELD_FAIL_PENALTY.
    역방향 간선은 graph 에 없으므로 쓰지 않는다. 같은 cost 면 노드 이름 순 (결정적). 못 가면 None."""
    import heapq
    tp = FIELD_TURN_PENALTY if turn_penalty is None else turn_penalty
    if start == goal:
        return [start]
    if start not in graph:
        return None
    # [10-08 리뷰 D5] 상태 = (노드, 진행 방향). 남은 cost 는 이 둘로만 정해진다 (꺾임 cost 가 직전 방향에 달림 —
    #   0 m 별명 간선은 방향을 이어받으므로 '직전 노드' 가 아니라 '방향' 이 상태). 간선 cost > 0 (FIELD_HOP_EPS) 이라
    #   경로 전체를 보는 재방문 금지 없이도 정확한 Dijkstra 다. 같은 cost 면 노드 이름 순 (결정적).
    def _hk(h):
        return None if h is None else round(h, 6)
    heap = [(0.0, (start,), None)]
    done = set()
    while heap:
        cost, path, hd = heapq.heappop(heap)
        node = path[-1]
        if node == goal:
            return list(path)
        key = (node, _hk(hd))
        if key in done:
            continue
        done.add(key)
        for nxt in graph.get(node, {}):
            c = _edge_cost(graph, wps, node, nxt, penalty, fail_seg)
            p0, p1 = wps[node], wps[nxt]
            nh = hd
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > LANE_TOL_M:
                nh = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
                if hd is not None and abs(_ang(nh - hd)) > math.radians(45.0):
                    c += tp
            if (nxt, _hk(nh)) in done:
                continue
            heapq.heappush(heap, (cost + c, path + (nxt,), nh))
    return None


def _expand_hops(graph, wps, path):
    """[10-08 리뷰 D2] _drop_wrong_yaw_passthrough 가 중간 노드를 뺀 자리 (graph 간선이 아닌 hop) 를 graph 경로로 되살린다.
    보낼 노선은 그대로 두고 **cost 비교·실패 간선 판정에만** 쓴다. 못 되살리면 None."""
    if not path:
        return None
    out = [path[0]]
    for a, b in zip(path, path[1:]):
        if b in graph.get(a, {}):
            out.append(b)
            continue
        sub = lane_shortest_path(graph, wps, a, b)
        if not sub:
            return None
        out += sub[1:]
    return out


def _drop_wrong_yaw_passthrough(path, wps, keep=()):
    """[10-08 Q60] 곧게 지나가기만 하는 중간 노드의 yaw 가 진행 방향과 60° 넘게 다르면 뺀다 (다른 차선의 교차로 노드를
    가로질러 지날 때: 그 yaw 를 goal 자세로 주면 Nav2 가 그 자리에서 돌려고 한다). 꺾는 노드·처음·끝·keep 은 그대로."""
    out = list(path)
    i = 1
    while i < len(out) - 1:
        n = out[i]
        a, b, c = wps[out[i - 1]], wps[n], wps[out[i + 1]]
        if n in keep or math.hypot(b[0] - a[0], b[1] - a[1]) <= LANE_TOL_M or math.hypot(c[0] - b[0], c[1] - b[1]) <= LANE_TOL_M:
            i += 1
            continue
        hin = math.atan2(b[1] - a[1], b[0] - a[0])
        hout = math.atan2(c[1] - b[1], c[0] - b[0])
        if abs(_ang(hout - hin)) <= math.radians(45.0) and abs(_ang(math.radians(b[2]) - hout)) > math.radians(60.0):
            del out[i]
            continue
        i += 1
    return out


def field_reroute_names(robot, remaining, prev_node, goal, graph=None, wps=None):
    """[10-08 Q60] 현장식 reroute 의 새 노선 (보낼 노드 이름 목록). 다른 로봇은 보지 않는다 (robot 자신의 자세만).
    출발 노드: 로봇이 어떤 노드 위 (FIELD_AT_NODE_M 안, 직전 통과 노드 우선) 면 그 노드 (= 현장 CurNode) 에서 계산하고 그 노드는 뺀다.
      그때 실패 간선 = (그 노드 → 가려던 다음 노드 remaining[0]) 의 cost 를 이번 계산에만 FIELD_FAIL_PENALTY 올린다.
      노드 사이 (차선 한가운데) 면 단방향 차선이라 되돌아갈 수 없다 → 가려던 다음 노드 remaining[0] (= 현장 NextNode) 에서 계산.
      (현장 현장 관제 PC 코드 은 ACS 노선이 NextNode 쪽이 아니면 NextNode 를 앞에 붙여 되돌아오게 한다 — 역주행이라 흉내 안 냄.)
    최종 goal 은 바꾸지 않는다. graph 에 없거나 길이 없으면 남은 노선 그대로. 돌려주는 값: (names, info)."""
    graph = LANE_GRAPH if graph is None else graph
    wps = WAYPOINTS if wps is None else wps
    remaining = list(remaining) if remaining else [goal]
    if remaining[-1] != goal:
        remaining = remaining + [goal]
    nxt = remaining[0]
    _, pose, _ = robot.snap()
    at = None
    if pose is not None and sane(pose[0], pose[1]):
        if prev_node is not None:
            # 현장 CurNode = 마지막으로 지난 노드. 그 위 (FIELD_AT_NODE_M 안) 에 있을 때만 거기서 갈라질 수 있다.
            #   다른 노드를 '가장 가까운 노드' 로 고르지 않는다 — 차선 한가운데서 앞쪽 다른 로봇의 노드를 잡아 엉뚱한 실패 간선을 만든다.
            if prev_node in wps and prev_node in graph and dist(pose, wps[prev_node]) <= FIELD_AT_NODE_M:
                at = prev_node
        else:
            # 작업 첫 노드 전 (직전 작업의 goal 위에서 출발) — 지금 서 있는 노드
            c = [(dist(pose, wps[n]), n) for n in graph if n in wps and dist(pose, wps[n]) <= FIELD_AT_NODE_M]
            if c:
                at = min(c)[1]
    info = {'start': None, 'fail_edge': None, 'same': True, 'fallback': False}
    path = None

    def best(start, fseg, head):
        p = lane_shortest_path(graph, wps, start, goal, fail_seg=fseg)
        if not p:
            return None
        # 남은 노선이 이미 최단 (같은 cost) 이면 그대로 — ACS 가 처음 준 노선도 그 graph 의 최단이었다고 본다
        #   (같은 자리 별명 노드 _S 를 거쳐도 길이는 같으므로 hop 수는 비교에서 뺀다)
        # [10-08 리뷰 D2] 남은 노선이 앞선 field 대체 경로면 yaw 때문에 뺀 노드 자리 (graph 간선 아님) 가 있다 —
        #   그대로 재면 None 이 되어 늘 '대체 경로' 로 잘못 분류됐다. 뺀 노드를 graph 경로로 되살려 잰다 (보낼 노선은 그대로).
        own_path = _expand_hops(graph, wps, head + remaining)
        own = lane_path_cost(graph, wps, own_path, fail_seg=fseg, hop=False) \
            if own_path and own_path[0] == start else None
        if own is not None and own <= lane_path_cost(graph, wps, p, fail_seg=fseg, hop=False) + 1e-6:
            return head + remaining
        return _drop_wrong_yaw_passthrough(p, wps)

    if at is not None and at != nxt and at != goal and at in graph and nxt in wps:
        # [10-08 리뷰 D2] 실패 간선 = at 에서 남은 노선을 graph 경로로 펼친 첫 **길이 있는** 간선 (현장 CurNode → NextNode).
        #   at → remaining[0] 이 yaw 때문에 뺀 노드를 건너뛴 hop 이거나 0 m 별명 간선이면 그 다음 실제 간선을 쓴다.
        fa, fb = at, nxt
        exp0 = _expand_hops(graph, wps, [at] + remaining)
        if exp0:
            for x, y in zip(exp0, exp0[1:]):
                if dist(wps[x], wps[y]) > LANE_TOL_M:
                    fa, fb = x, y
                    break
        info['start'], info['fail_edge'] = at, (fa, fb)
        p = best(at, (wps[fa], wps[fb]), [at])
        if p and len(p) > 1:
            path = p[1:]
    if path is None and nxt in wps and nxt in graph:
        info['start'] = nxt
        path = best(nxt, None, [])
    if not path or path[-1] != goal:
        info['fallback'] = True
        path = remaining
    info['same'] = (path == remaining)
    return path, info


def _watchdog_kind(robot, r):
    """[10-08 Q56] 이 실패가 relay 자체 감시 (현장 ACS 에 있는지 미확인) 에서 나왔으면 그 종류, 로봇 abort 비트면 None."""
    if r in ('stuck_at_goal', 'start_timeout', 'goal_timeout'):
        return r
    if r == 'abort' and getattr(robot, '_wd_kind', None) == 'idle_abort':
        return 'idle_abort'
    return None


def _wd_log(robot, kind, msg):
    """[10-08 리뷰 D3] 표시 줄은 기존 보고 스크립트의 셈에 끼지 않게 쓴다: 종류 이름은 '-' 로 (start-timeout 등 —
    stall_report.py 는 'start_timeout' 이 든 줄을 센다), 문구에 '명령' 을 쓰지 않는다 (stall_report cmds·multi_report '명령 ->').
    결과 종류 자체 ([FAIL:start_timeout] 등) 는 기존 줄에 그대로 남는다."""
    log(f'[{robot.name}] [WATCHDOG:{kind.replace("_", "-")}] {msg}')


def drive_one(robot, seq, names, start_timeout, goal_timeout):
    pts = [WAYPOINTS[n] for n in names]
    robot._wd_kind = None                  # [10-08 Q56] relay 자체 감시가 끊었는지 (idle_abort 는 'abort' 로 돌려주므로 따로 둔다)
    robot.send_move(seq, pts)
    log(f'[{robot.name}] seq={seq} 명령 -> {">".join(names)}')
    t0 = time.time()
    near_since = None
    idle_since = None
    BLOCKED_GOAL[robot.mid] = (pts[0][0], pts[0][1], t0)   # [V2.8] 첫 목표를 덮은 로봇을 지목하기 위해
    try:
        while time.time() - t0 < start_timeout:
            st, _, _ = robot.snap()
            if st and robot.owns(st.seq, seq) and (st.driving or st.activation):
                break
            # [09-21 사용자] 현장 관제는 `navigation_manager` 의 **driving_abort** 를 받으면 바로 reroute 한다.
            # 출발 대기 중에는 이 비트를 안 보고 있어서, goal 점유 150 s 뒤의 abort 를 놓치고 같은 목표를 재전송했다.
            if st and robot.owns(st.seq, seq) and st.abort and time.time() - t0 > 3.0:
                log(f'[{robot.name}] 출발 대기 중 abort 보고 → 우회 대상')
                return 'abort'
            time.sleep(0.1)
        else:
            robot._wd_kind = 'start_timeout'
            _wd_log(robot, 'start_timeout', f'{start_timeout:.0f} s 안에 출발 확인 없음')
            return 'start_timeout'
    finally:
        BLOCKED_GOAL.pop(robot.mid, None)
    t1 = time.time()
    last = 0.0
    while time.time() - t1 < goal_timeout:
        if STUCK_AT_GOAL_SEC > 0:
            _, _pose, _ = robot.snap()
            if _pose is not None and dist(_pose, pts[-1]) < 0.5:
                near_since = near_since or time.time()
                if time.time() - near_since > STUCK_AT_GOAL_SEC:
                    log(f'[{robot.name}] 목표 0.5 m 안에서 {STUCK_AT_GOAL_SEC:.0f} s 이상 도착 보고 없음 → stuck_at_goal')
                    robot._wd_kind = 'stuck_at_goal'
                    _wd_log(robot, 'stuck_at_goal', '감지')
                    return 'stuck_at_goal'
            else:
                near_since = None
        st, pose, _ = robot.snap()
        if st and robot.owns(st.seq, seq):
            if st.reached:
                return 'success'
            if st.abort:
                return 'abort'
            # [09-20] STOP 보고 뒤 idle 로 서 있는 로봇을 현장 관제처럼 다시 다룬다 (goal_timeout 600 s 를 기다리지 않는다)
            if IDLE_ABORT_SEC > 0:
                if st.driving or st.path_search or st.pause or st.obstacle or st.recovery:
                    idle_since = None
                else:
                    idle_since = idle_since or time.time()
                    if time.time() - idle_since > IDLE_ABORT_SEC:
                        log(f'[{robot.name}] 주행 비트가 {IDLE_ABORT_SEC:.0f} s 이상 모두 꺼져 있다 (STOP 보고 뒤 정지?) → abort 로 본다')
                        robot._wd_kind = 'idle_abort'
                        _wd_log(robot, 'idle_abort', '감지 (로봇 abort 비트 아님)')
                        return 'abort'
            if time.time() - last > 5.0:
                last = time.time()
                p = f'({pose[0]:.2f},{pose[1]:.2f})' if pose else '(?)'
                log(f'[{robot.name}]   pos {p} dist={st.dist:.2f}m pause={int(st.pause)}')
        time.sleep(0.1)
    robot._wd_kind = 'goal_timeout'
    _wd_log(robot, 'goal_timeout', f'{goal_timeout:.0f} s 진전 없음')
    return 'goal_timeout'


# [09-23 사용자 지시] 현장과 같게 **노선 전체를 한 번에** 내려준다.
# 근거: 현장 관제 PC 코드 —
#   for (GlobalPlanInfo i : route) { goal_cnt++; if (i.IsStationWaitPoint) break; }
#   data.goalCnt = goal_cnt;  data.data[i] = {GoalPose, FromNode, ToNode};   // MAX_GOAL_POS 250
# 즉 Nav2 의 NavigateThroughPoses 가 **노드 시퀀스 전체**를 받는다. 경로가 배정된 차선에 묶이므로
# 정적 경로에서 크게 벗어날 일이 없다. 예전 하네스는 목표를 하나씩만 보내서 Nav2 가 먼 목표까지
# 자유롭게 계획했고, 그래서 `max_deviation 1.6` 이 sim 에서만 빡빡해 보였다.
# [09-23 사용자 정정] 중간 노드 통과는 **자세로 추측하지 않는다.** Nav2 가 feedback 을 올리면
# navigation_manager 가 계산해 `c_id`/`n_id` 로 내고, winros_bridge 가 그대로 상위(Window 코드) 로 올린다.
# 하네스도 STATUS(8000) 에 이미 들어 있는 `cur_node`/`next_node` 를 그대로 쓴다.
# send_move 는 목표 i 에 FromNode=i+1, ToNode=i+2 를 싣는다 → **통과한 목표 수 = next_node - 2**.
ARRIVE_R = 0.6             # next_node 를 못 받을 때만 쓰는 폴백 거리


def refine_waypoints(names):
    """[09-23 이식] 현장 관제 PC 코드 그대로.

    이웃한 두 구간의 **진행 방향**이 45°를 넘게 꺾이면, 그 모서리에 **같은 자리·다음 방향**의 점을
    하나 끼워 넣는다. 로봇이 모서리에서 제자리 회전을 하고 나서 가게 하려는 것이다.
    이게 없으면 모서리를 크게 휘어 돌아 배정된 차선을 벗어난다 — `max_deviation` 판정에 바로 걸린다.
    돌려주는 값: [(x, y, yaw_deg, 원래이름 또는 None)] — None 은 끼워 넣은 점이다.
    """
    pts = [WAYPOINTS[n] for n in names]
    out = [(pts[0][0], pts[0][1], pts[0][2], names[0])]
    if len(pts) < 2:
        return out
    # 구간 진행 방향(PathPhi): i → i+1
    phis = [math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
            for i in range(len(pts) - 1)]
    for i in range(1, len(pts)):
        prev_phi = phis[i - 1]
        next_phi = phis[i] if i < len(phis) else None
        out.append((pts[i][0], pts[i][1], pts[i][2], names[i]))
        if next_phi is None:
            continue
        d = math.degrees(abs((next_phi - prev_phi + math.pi) % (2 * math.pi) - math.pi))
        if d > 45.0:
            out.append((pts[i][0], pts[i][1], math.degrees(next_phi), None))
    return out


def _fstart_skip(robot, names):
    """[12-03 O11] --field-start skip: 로봇이 names[0] 의 Inposition 안이고 0.10 m 이하면 names[0] 을 뺀다.
    돌려주는 값: (보낼 names, 뺀 노드 이름 또는 None). 노드가 하나뿐이면 빼지 않는다 (현장 노선은 시작+끝 노드 둘 이상)."""
    if FIELD_START not in ('skip', 'both') or len(names) < 2:
        return names, None
    _, pose, _ = robot.snap()
    if pose is None:
        return names, None
    d = dist(pose, WAYPOINTS[names[0]])
    if d < FIELD_START_INPOS_M and d <= FIELD_START_SKIP_M:
        log(f'[FSTART] [{robot.name}] skip start node {names[0]} d={d:.3f}m (≤ {FIELD_START_SKIP_M:.2f}, 현장 makeDrivingCycle)')
        return names[1:], names[0]
    return names, None


def _fstart_rotate(robot, first_pt, start_timeout):
    """[12-03 O11] --field-start rotate: 첫 목표점 방향과 45° 이상이면 제자리 회전 명령 (goalCnt 1) 을 보내고 도착을 기다린다.
    돌려주는 값: None = 회전 안 함·회전 끝 (노선을 보내도 됨), 아니면 drive_route 결과 문자열 (그대로 돌려준다)."""
    if FIELD_START not in ('rotate', 'both'):
        return None
    _, pose, _ = robot.snap()
    if pose is None:
        return None
    x, y, th = pose[0], pose[1], pose[2]
    dx, dy = first_pt[0] - x, first_pt[1] - y
    # CalRadPointToPose (Utility.cpp:195): |dX|,|dY| ≤ 1e-9 이면 축 방향 값 — 1 mm 안이면 방향이 뜻이 없어 건너뛴다 (현장과 다를 수 있는 자리, 기록)
    if math.hypot(dx, dy) < 1e-3:
        log(f'[FSTART] [{robot.name}] rotate skip: first target within 1 mm')
        return None
    phi = math.atan2(dy, dx)
    diff = math.degrees((th - phi + math.pi) % (2 * math.pi) - math.pi)     # DifferenceRad(cur, cmd) → degree
    if abs(diff) < FIELD_START_ROT_DEG:
        return None
    rseq = robot.next_seq()
    robot.send_move(rseq, [(x, y, math.degrees(phi))])
    robot._fstart_rotated = True
    log(f'[FSTART] [{robot.name}] rotate seq={rseq} at=({x:.2f},{y:.2f}) yaw={math.degrees(th):.1f}->{math.degrees(phi):.1f} '
        f'diff={diff:+.1f} target=({first_pt[0]:.2f},{first_pt[1]:.2f})')
    t0 = time.time()
    t_start = t0
    prev_t = t0
    held_s = 0.0
    while time.time() - t0 < start_timeout + FIELD_START_ROT_SEC:
        # [12-03 리뷰] 현장 executeRotation 은 pause·장애물·흐름제어 대기 동안 시한 없이 기다린다 → 세운 시간은 시한에서 뺀다
        _now = time.time()
        _f = FLOW_STATE.get(robot.mid)
        _st0 = robot.status
        if robot.mid in OP_HOLD or robot.mid in JC_PAUSED or (_f is not None and _f.get('paused')) \
                or (_st0 is not None and robot.owns(_st0.seq, rseq) and (_st0.pause or _st0.obstacle)):
            t0 += _now - prev_t
            held_s += _now - prev_t
        prev_t = _now
        if robot.mid in OP_STOPPED:
            OP_STOPPED.discard(robot.mid)
            return 'op_stop'
        if robot.mid in OP_MOVE:
            OP_MOVE.discard(robot.mid)
            return 'op_move'
        if robot.mid in OP_STOPMOVE:
            OP_STOPMOVE.discard(robot.mid)
            robot.send_stop(rseq)
            return 'op_stopmove'
        st, p, _ = robot.snap()
        if st and robot.owns(st.seq, rseq):
            if st.reached:
                p = p or pose
                yerr = (math.degrees(p[2] - phi) + 180.0) % 360.0 - 180.0
                log(f'[FSTART] [{robot.name}] rotate done seq={rseq} sec={time.time() - t_start:.1f} held={held_s:.1f} '
                    f'xy_shift={math.hypot(p[0] - x, p[1] - y):.3f} yaw_err={yerr:+.1f}')
                return None
            if st.abort and time.time() - t_start > 1.0:
                # [12-03 리뷰] 현장 executeRotation 의 abort = ERR_GLOBAL_PLAN_FAIL 바로 (GoTarget 과 달리 AutoRecovery reroute 없음).
                #   relay 는 'rot_abort' 로 따로 돌려준다 — _drive_job 은 abort·reroute 갈래가 아닌 일반 실패 (Stop·우회 없이 남은 노선 재전송,
                #   현장 '오류 해제 뒤 작업 재지시' 근사), 시나리오 field 재전송 대상 아님 (FIELD_RESEND_RESULTS 밖).
                log(f'[FSTART] [{robot.name}] rotate abort seq={rseq} sec={time.time() - t_start:.1f} (현장 ERR_GLOBAL_PLAN_FAIL, AutoRecovery 없음)')
                return 'rot_abort'
        time.sleep(0.1)
    robot._wd_kind = 'start_timeout'
    _wd_log(robot, 'start_timeout', f'[FSTART] 회전 명령 {start_timeout + FIELD_START_ROT_SEC:.0f} s 안에 도착 보고 없음')
    return 'start_timeout'


def _refined_after_skip(names, skipped):
    """[12-03 리뷰] 현장 RefineWayPoint 는 뺀 시작 노드의 들어오는 방향 (PathPhi[0] = 시작→첫 노드) 으로 첫 노드의 모서리도 본다
    (현장 관제 PC 코드, 현장 관제 PC 코드). 그래서 뺀 노드를 앞에 붙여 다듬은 뒤 첫 점 (= 뺀 노드, 그 뒤엔 끼워 넣기 없음) 만 버린다."""
    if skipped is None:
        return refine_waypoints(names)
    full = refine_waypoints([skipped] + list(names))
    assert full[0][3] == skipped
    return full[1:]


def drive_route(robot, seq, names, start_timeout, goal_timeout, on_pass):
    """노선 전체를 한 번에 보내고, 중간 노드 통과는 자세로 추적한다.
    돌려주는 값: (결과, 통과한 **원래 노드** 수). 끼워 넣은 모서리 점은 진도로 세지 않는다.
    [12-03 O11] --field-start: 뺀 시작 노드는 출발이 확인되면 통과로 친다 (on_pass·통과 수 +1 — 예전 relay 에서
    Nav2 가 서 있는 goals[0] 을 곧바로 지나 보고하던 것과 같은 몫). 회전을 했으면 노선은 새 seq 로 보낸다
    (DRIVE_CTX 'seq0' = 호출자 seq, 시나리오 부가 동작이 이 값으로 찾는다)."""
    seq0 = seq
    robot._wd_kind = None                  # [12-03 리뷰] 지난 drive 의 감시 종류가 회전 abort 에 붙지 않게
    names, skipped = _fstart_skip(robot, names)
    robot._route_departed = False
    if FIELD_START in ('rotate', 'both'):
        robot._fstart_rotated = False
        _rr = _fstart_rotate(robot, _refined_after_skip(names, skipped)[0], start_timeout)
        if _rr is not None:
            return _rr, 0
        if robot._fstart_rotated:                      # 회전 명령을 보냈다 → 노선은 그 뒤 새 seq (현장 RosNavCmdSeq++)
            seq = robot.next_seq()
    r, passed = _drive_route_send(robot, seq, seq0, names, start_timeout, goal_timeout, on_pass, skipped=skipped)
    if skipped is not None and robot._route_departed:
        passed += 1                                    # on_pass(skipped) 는 출발 확인 때 이미 불렀다 (순서 = 먼저)
    return r, passed


def _drive_route_send(robot, seq, seq0, names, start_timeout, goal_timeout, on_pass, skipped=None):
    REROUTE_SEG.pop(robot.mid, None)       # 새 노선을 받았으면 막힌 구간 보고는 내린다
    robot._wd_kind = None                  # [10-08 Q56]
    refined = _refined_after_skip(names, skipped)   # [12-03 리뷰] skip 이면 첫 노드 모서리 점도 현장처럼
    pts = [(x, y, yaw) for x, y, yaw, _ in refined]
    tags = [n for _, _, _, n in refined]
    robot.send_move(seq, pts)
    _ins = sum(1 for t in tags if t is None)
    log(f'[{robot.name}] seq={seq} 노선 {len(pts)}개'
        + (f' (모서리 보정 {_ins}개 추가)' if _ins else '')
        + f' -> {">".join(names)}')
    t0 = time.time()
    BLOCKED_GOAL[robot.mid] = (pts[0][0], pts[0][1], t0)
    try:
        while time.time() - t0 < start_timeout:
            if robot.mid in OP_STOPPED:                # [09-28 OPS] 대기 단계에서 관제 STOP
                OP_STOPPED.discard(robot.mid)
                return 'op_stop', 0
            if robot.mid in OP_MOVE:                   # [10-01 D14 재현] 대기 단계에서 Move 중 Move
                OP_MOVE.discard(robot.mid)
                return 'op_move', 0
            if robot.mid in OP_STOPMOVE:               # [10-01] 대기 단계에서 Stop 직후 Move
                OP_STOPMOVE.discard(robot.mid)
                robot.send_stop(seq)
                return 'op_stopmove', 0
            st, _, _ = robot.snap()
            if st and robot.owns(st.seq, seq) and (st.driving or st.activation):
                robot._route_departed = True           # [12-03 O11] 뺀 시작 노드를 통과로 칠 조건
                if skipped is not None:
                    on_pass(skipped)
                break
            if st and robot.owns(st.seq, seq) and st.abort and time.time() - t0 > 3.0:
                log(f'[{robot.name}] 출발 대기 중 abort 보고 → 우회 대상')
                return 'abort', 0
            time.sleep(0.1)
        else:
            robot._wd_kind = 'start_timeout'
            _wd_log(robot, 'start_timeout', f'{start_timeout:.0f} s 안에 출발 확인 없음')
            return 'start_timeout', 0
    finally:
        BLOCKED_GOAL.pop(robot.mid, None)

    def _real(k):
        return sum(1 for t in tags[:k] if t is not None)

    DRIVE_CTX[robot.mid] = {'seq': seq, 'seq0': seq0, 'skip_n': 1 if skipped is not None else 0, 'goal': pts[-1], 'pts': pts}     # [10-03 Q15] pts = 경로상 구역 거리 계산용
    try:
        return _drive_route_body(robot, seq, pts, tags, goal_timeout, on_pass, _real)
    finally:
        DRIVE_CTX.pop(robot.mid, None)


def _drive_route_body(robot, seq, pts, tags, goal_timeout, on_pass, _real):
    passed = 0
    t1 = time.time()
    near_since = None
    idle_since = None
    last = 0.0
    prev_t = time.time()
    while time.time() - t1 < goal_timeout:
        # [09-28 OPS] 관제 pause 동안은 하네스의 시한(goal·목표 근처)을 멈춘다 — 관제가 세운 시간을 무진전으로 세지 않는다
        _now = time.time()
        if robot.mid in OP_HOLD:
            t1 += _now - prev_t
            near_since = None
            idle_since = None
        prev_t = _now
        if robot.mid in OP_STOPPED:                    # [09-28 OPS] 하네스가 관제 STOP 을 보냈다
            OP_STOPPED.discard(robot.mid)
            return 'op_stop', _real(passed)
        if robot.mid in OP_MOVE:                       # [10-01 D14 재현] 하네스가 Move 중 Move 를 넣었다
            OP_MOVE.discard(robot.mid)
            return 'op_move', _real(passed)
        if robot.mid in OP_STOPMOVE:                   # [10-01] Stop 을 보내고 곧바로(같은 쓰레드) 새 Move
            OP_STOPMOVE.discard(robot.mid)
            robot.send_stop(seq)
            return 'op_stopmove', _real(passed)
        st, pose, _ = robot.snap()
        # 중간 노드 통과 — 로봇이 올려준 next_node 를 그대로 믿는다 (현장 경로와 동일)
        adv = None
        if st and robot.owns(st.seq, seq) and st.next_node >= 2:
            adv = min(len(pts) - 1, st.next_node - 2)
        elif pose is not None and passed < len(pts) - 1 and dist(pose, pts[passed]) < ARRIVE_R:
            adv = passed + 1          # 폴백: next_node 를 못 받는 경우에만
        if adv is not None and adv > passed:
            for k in range(passed, adv):
                if tags[k] is not None:          # 끼워 넣은 모서리 점은 노드가 아니다
                    on_pass(tags[k])
            passed = adv
            t1 = time.time(); idle_since = None; near_since = None   # 진행이 있으면 시한을 다시 준다
            continue
        if STUCK_AT_GOAL_SEC > 0 and pose is not None and dist(pose, pts[-1]) < 0.5:
            near_since = near_since or time.time()
            if time.time() - near_since > STUCK_AT_GOAL_SEC:
                log(f'[{robot.name}] 목표 0.5 m 안에서 {STUCK_AT_GOAL_SEC:.0f} s 이상 도착 보고 없음 → stuck_at_goal')
                robot._wd_kind = 'stuck_at_goal'
                _wd_log(robot, 'stuck_at_goal', '감지')
                return 'stuck_at_goal', _real(passed)
        elif STUCK_AT_GOAL_SEC > 0:
            near_since = None
        if st and robot.owns(st.seq, seq):
            if st.reached:
                return 'success', _real(passed)
            if st.abort:
                return 'abort', _real(passed)
            if IDLE_ABORT_SEC > 0:
                if st.driving or st.path_search or st.pause or st.obstacle or st.recovery:
                    idle_since = None
                else:
                    idle_since = idle_since or time.time()
                    if time.time() - idle_since > IDLE_ABORT_SEC:
                        log(f'[{robot.name}] 주행 비트가 {IDLE_ABORT_SEC:.0f} s 이상 모두 꺼져 있다 → abort 로 본다')
                        robot._wd_kind = 'idle_abort'
                        _wd_log(robot, 'idle_abort', '감지 (로봇 abort 비트 아님)')
                        return 'abort', _real(passed)
            if time.time() - last > 5.0:
                last = time.time()
                p = f'({pose[0]:.2f},{pose[1]:.2f})' if pose else '(?)'
                log(f'[{robot.name}]   pos {p} dist={st.dist:.2f}m pause={int(st.pause)} 통과 {passed}/{len(pts) - 1}')
        time.sleep(0.1)
    robot._wd_kind = 'goal_timeout'
    _wd_log(robot, 'goal_timeout', f'{goal_timeout:.0f} s 진전 없음')
    return 'goal_timeout', _real(passed)


# ======================= [09-28 OPS] 관제 운영 흉내 =======================
def _ops_get(table, mid):
    return table.get(mid, table.get('all'))


def _sleep_until(t_end, stop_evt):
    while not stop_evt.is_set() and time.time() < t_end:
        time.sleep(min(0.2, max(0.0, t_end - time.time())))


def _dock_flag(robot, on):
    if FLAG_DIR is None:
        return
    f = os.path.join(FLAG_DIR, f'dock_{robot.mid}')
    try:
        if on:
            with open(f, 'w') as fh:
                fh.write(f'{time.time():.3f}\n')
            os.chmod(f, 0o666)
        elif os.path.exists(f):
            os.remove(f)
    except OSError as e:
        log(f'[OPS] {robot.name} dock_flag_error {e}')


def _field_phase_now(robot):
    """[10-07 Q32] 지금 이웃에게 보내는 field phase (snap 의 status 로)."""
    st, _, _ = robot.snap()
    return robot.phase(st) if st is not None else PH_INIT


def _op_resume_field(robot, why, stop_evt, max_wait=None):
    """[10-07 Q32-2] 현장 TP RESUME: DrivingPause 는 곧바로 꺼지지만 8018 (ROS resume) 은 obstacle·ros_nav_pause 비트가 둘 다
    꺼진 뒤에야 보낸다 (DC 993-1000). 그 전에는 phase 2 또는 15. 비트가 안 꺼지면 영영 안 보낸다 (Q45-2 교착 후보) — 30 s 마다 기록."""
    t0 = last = time.time()
    while not stop_evt.is_set():
        st, _, _ = robot.snap()
        if st is not None and not st.obstacle and not st.pause:
            seq = robot.cur_seq()
            robot.send_resume(seq, op=True)
            log(f'[OPS] {robot.name} op_pause_end why={why} resume=sent seq={seq} (비트 꺼짐 대기 {time.time() - t0:.1f}s)')
            return True
        if robot._op_stopped or (max_wait is not None and time.time() - t0 > max_wait):
            log(f'[OPS] {robot.name} op_pause_end why={why} resume=not_sent (STOP·새 명령 또는 시한)')
            return False
        if time.time() - last >= 30.0:
            last = time.time()
            log(f'[OPS] {robot.name} op resume 보류 {time.time() - t0:.0f}s — obstacle {getattr(st, "obstacle", None)}·'
                f'pause {getattr(st, "pause", None)} 비트가 켜져 있어 8018 을 안 보낸다 (현장 DC 993-1000, Q45-2)')
        time.sleep(0.1)
    return False


def op_pause(robot, dur, why, stop_evt):
    """관제 pause 를 걸고 dur 초 뒤 푼다. 그동안 흐름제어 resume 은 막힌다(OP_HOLD).
    [10-07 Q32] --phase-map field 이면 현장 Windows 처리 (TP pause/resume, Q32_OPERATOR_STOP_PHASE_1007.md):
      Q32-3 이미 15 (fleet pause) 면 무시, 17 (흐름제어 대기) 이면 17 유지하다 흐름제어 허가 때 함께 사라짐, 3·2 면 15.
      Q32-4 READY (Nav2 수락 전) 이면 OP_HOLD 만 걸고 8017 은 수락 뒤에 보낸다.
      Q32-2 resume 은 obstacle·pause 비트가 꺼질 때까지 미룬다."""
    if PHASE_MAP == 'field':
        ph = _field_phase_now(robot)
        if ph == PH_PAUSE and robot.mid not in OP_HOLD:
            log(f'[OPS] {robot.name} op_pause 무시 why={why} — 이미 15 (fleet pause), 현장 TP pause 는 15 상태를 바꾸지 않는다 (Q32-3)')
            return
        robot._op_pause_in_flow = (ph == PH_WAIT_FLOW)
    seq = robot.cur_seq()
    OP_HOLD[robot.mid] = time.time()
    if PHASE_MAP == 'field' and not robot._field_accepted:
        # [10-07 Q32-4] READY: 현장은 seq 일치 (Nav2 수락) 전에는 pause 를 ROS 로 보내지 않는다 (DC 957 → 972-976)
        log(f'[OPS] {robot.name} op_pause_start why={why} dur={dur:.0f} — READY (Nav2 수락 전): 8017 은 수락 뒤에 (Q32-4)')
        t_end = time.time() + dur
        while not stop_evt.is_set() and time.time() < t_end and not robot._field_accepted and robot.mid in OP_HOLD:
            _field_phase_now(robot)             # phase() 가 _field_accepted 를 갱신한다
            time.sleep(0.1)
        if robot._field_accepted and robot.mid in OP_HOLD and time.time() < t_end:
            seq = robot.cur_seq()
            robot.send_pause(seq)
            log(f'[OPS] {robot.name} op_pause 8017 송신 (Nav2 수락 뒤) seq={seq}')
    else:
        # [L1 확인] STATUS 의 pause 비트(ros_nav_pause)는 fleet 조정 pause·agent 충돌만 나타낸다 — 관제 pause 는 안 켜진다
        # (navigation_manager _timer_callback). 그래서 비트로 확인·재전송하지 않고 한 번만 보낸다 (현장 관제도 한 번 보낸다).
        robot.send_pause(seq)
        log(f'[OPS] {robot.name} op_pause_start why={why} dur={dur:.0f} seq={seq}'
            + (' (17 중 — 흐름제어 허가 때 함께 풀림, Q32-3)' if robot._op_pause_in_flow else ''))
    _sleep_until(time.time() + dur, stop_evt)
    if robot.mid not in OP_HOLD:
        log(f'[OPS] {robot.name} op_pause_end why={why} — 이미 풀림 (흐름제어 허가·resume 명령)')
        return
    OP_HOLD.pop(robot.mid, None)
    robot._op_pause_in_flow = False
    f = FLOW_STATE.get(robot.mid, {})
    if f.get('paused') or robot.mid in JC_PAUSED:
        # 흐름제어가 이 로봇을 교차로 앞에 세워 둔 상태 — 풀지 않고 흐름제어에 맡긴다
        log(f'[OPS] {robot.name} op_pause_end why={why} resume=flow_holds')
        return
    if PHASE_MAP == 'field':
        _op_resume_field(robot, why, stop_evt)
        return
    seq = robot.cur_seq()
    robot.send_resume(seq, op=True)
    log(f'[OPS] {robot.name} op_pause_end why={why} resume=sent seq={seq}')


def _op_pause_eligible(robot):
    """긴 관제 pause 를 넣어도 되는 순간: 노선 주행 중, pause 아님, 노선 끝 2 m 밖, 흐름제어 대기·점유 아님."""
    ctx = DRIVE_CTX.get(robot.mid)
    st, pose, _ = robot.snap()
    if ctx is None or st is None or pose is None:
        return False
    if not robot.owns(st.seq, ctx['seq']) or not st.driving or st.pause:
        return False
    if dist(pose, ctx['goal']) < 2.0:
        return False
    if FLOW_STATE.get(robot.mid, {}).get('state', 'INIT') != 'INIT' or robot.mid in JC_PAUSED:
        return False
    return True


def op_pause_scheduler(robot, after, dur, every, stop_evt):
    """--op-pause: 관제 시작 후 after 초부터, 조건이 맞는 첫 순간에 dur 초 관제 pause. every>0 이면 반복."""
    next_t = time.time() + after
    while not stop_evt.is_set():
        time.sleep(0.2)
        if time.time() < next_t or not _op_pause_eligible(robot):
            continue
        op_pause(robot, dur, 'scheduled', stop_evt)
        if every <= 0:
            return
        next_t = time.time() + every


def opcmd_watcher(robot, stop_evt):
    """<판>/opcmd_<mid> 파일로 받은 관제 명령을 relay 경로(winros_bridge)로 보낸다 — 호스트 쪽 시험 구동기(s12_driver.py 등)용.
    내용: 'pause <초>' | 'stop' | 'resume'"""
    if FLAG_DIR is None:
        return
    f = os.path.join(FLAG_DIR, f'opcmd_{robot.mid}')
    seen = os.path.getmtime(f) if os.path.exists(f) else None
    while not stop_evt.is_set():
        time.sleep(0.05)
        try:
            m = os.path.getmtime(f)
        except OSError:
            continue
        if seen is not None and m <= seen:
            continue
        seen = m
        try:
            cmd = open(f).read().split()
        except OSError:
            continue
        if not cmd:
            continue
        seq = robot.cur_seq()
        log(f'[OPS] {robot.name} opcmd {" ".join(cmd)} lag={time.time() - m:.2f}')
        if cmd[0] == 'pause':
            threading.Thread(target=op_pause, args=(robot, float(cmd[1]) if len(cmd) > 1 else 15.0, 'opcmd', stop_evt),
                             daemon=True).start()
        elif cmd[0] == 'stop':
            robot.send_stop(seq)
            OP_STOPPED.add(robot.mid)
            log(f'[OPS] {robot.name} op_stop seq={seq} via=opcmd')
        elif cmd[0] == 'resume':
            OP_HOLD.pop(robot.mid, None)
            robot._op_pause_in_flow = False
            if PHASE_MAP == 'field':           # [10-07 Q32-2] 비트가 꺼질 때까지 8018 을 미룬다
                threading.Thread(target=_op_resume_field, args=(robot, 'opcmd', stop_evt), daemon=True).start()
            else:
                robot.send_resume(seq, op=True)


def maneuver_watcher(robot, mode, dur, stop_evt):
    """--pause-on-maneuver / --stop-on-maneuver: 기록기(H4)가 <판>/man_<mid> 에 fleet 기동 시작 시각을 적으면
    곧바로 관제 pause(dur 초) 또는 관제 STOP 을 보낸다. F3·F5 (기동 중 관제 명령) 확인용."""
    if FLAG_DIR is None:
        return
    f = os.path.join(FLAG_DIR, f'man_{robot.mid}')
    seen = None
    try:
        seen = os.path.getmtime(f)
    except OSError:
        pass
    while not stop_evt.is_set():
        time.sleep(0.05)
        try:
            m = os.path.getmtime(f)
        except OSError:
            continue
        if seen is not None and m <= seen:
            continue
        seen = m
        try:
            txt = open(f).read().strip()
        except OSError:
            txt = ''
        lag = time.time() - m
        if robot.mid in OP_HOLD:
            log(f'[OPS] {robot.name} maneuver_seen skip=already_paused lag={lag:.2f} what={txt[:80]!r}')
            continue
        seq = robot.cur_seq()
        if mode == 'stop':
            robot.send_stop(seq)
            log(f'[OPS] {robot.name} maneuver_stop seq={seq} lag={lag:.2f} what={txt[:80]!r}')
            _sleep_until(time.time() + 5.0, stop_evt)       # 같은 기동으로 두 번 보내지 않게
        else:
            log(f'[OPS] {robot.name} maneuver_seen -> op_pause lag={lag:.2f} what={txt[:80]!r}')
            op_pause(robot, dur, 'maneuver', stop_evt)


def d14_watcher(robot, mode, delay, cooldown, stop_evt):
    """[10-01 D14 재현] --d14-on-maneuver MID:MODE:DELAY:COOLDOWN
    기록기가 <판>/man_<mid> 에 fleet 기동 시작을 적으면, DELAY 초 뒤(기동이 실제로 움직이는 중) 관제 새 명령을 넣는다.
      move : Stop·reset 없이 남은 노선의 새 Move — 현장 상위의 드문 버그 "Move 중 Move" (D14 가 겨냥한 모양)
      stop : 관제 STOP → relay 가 곧 남은 노선을 다시 보낸다 — 현장 정상 순서 "Stop → Move"
      stopmove : Stop 을 보내고 같은 쓰레드에서 곧바로(ms 간격) 새 Move — 상위의 짧은 타이밍 모양
    같은 로봇에는 COOLDOWN 초에 한 번만 넣는다 (교착 해소 기동을 매번 끊지 않게).
    기동 공지(예: `[V2 junction-escape] RETREAT`)만 있고 gate·rear blocked 로 실행되지 않는 경우가 많다
    (L5d14_move 첫 시도 11:31~11:34 의 3건 모두). 그래서 실제 실행 표시(D14_MATCH)를 볼 때만 넣는다.
    로그 `[OPS] rN d14_move|d14_stop t=<epoch>` 를 d14_report.py 가 읽는다."""
    if FLAG_DIR is None:
        return
    f = os.path.join(FLAG_DIR, f'man_{robot.mid}')
    try:
        seen = os.path.getmtime(f)
    except OSError:
        seen = None
    last = 0.0
    while not stop_evt.is_set():
        time.sleep(0.05)
        try:
            m = os.path.getmtime(f)
        except OSError:
            continue
        if seen is not None and m <= seen:
            continue
        seen = m
        try:
            txt = open(f).read().strip()
        except OSError:
            txt = ''
        now = time.time()
        if not D14_MATCH.search(txt):
            continue                                  # 공지만 있는 기동 — 실행 표시가 뒤따르면 그때 넣는다
        if now - last < cooldown:
            log(f'[OPS] {robot.name} d14_skip cooldown {now - last:.0f}/{cooldown:.0f}s what={txt[:60]!r}')
            continue
        if robot.mid in OP_HOLD:
            log(f'[OPS] {robot.name} d14_skip op_hold what={txt[:60]!r}')
            continue
        _sleep_until(now + delay, stop_evt)
        if DRIVE_CTX.get(robot.mid) is None:
            log(f'[OPS] {robot.name} d14_skip not_driving what={txt[:60]!r}')
            continue
        last = time.time()
        seq = robot.cur_seq()
        if mode == 'move':
            OP_MOVE.add(robot.mid)
        elif mode == 'stopmove':
            OP_STOPMOVE.add(robot.mid)
        else:
            robot.send_stop(seq)
            OP_STOPPED.add(robot.mid)
        log(f'[OPS] {robot.name} d14_{mode} seq={seq} delay={delay} t={last:.3f} what={txt[:80]!r}')


def cmd_burst(robot, mode, every, first, stop_evt):
    """[10-01] --cmd-burst MID:MODE:EVERY[:FIRST] — fleet 기동과 무관하게, 노선 주행 중이면 EVERY 초마다 관제 새 명령을 넣는다.
    상위의 짧은 타이밍·버그로 "Move 중 Move"·"Stop 직후 Move" 가 올 때 이전 action 이 취소되고 다음 action 으로
    자연스럽게 넘어가는지 본다. MODE: move | stopmove | stop. 로그 `[OPS] rN burst_<mode> t=<epoch>`."""
    _sleep_until(time.time() + first, stop_evt)
    while not stop_evt.is_set():
        if DRIVE_CTX.get(robot.mid) is None or robot.mid in OP_HOLD:
            time.sleep(0.5)
            continue
        seq = robot.cur_seq()
        t = time.time()
        if mode == 'move':
            OP_MOVE.add(robot.mid)
        elif mode == 'stopmove':
            OP_STOPMOVE.add(robot.mid)
        else:
            robot.send_stop(seq)
            OP_STOPPED.add(robot.mid)
        log(f'[OPS] {robot.name} burst_{mode} seq={seq} t={t:.3f}')
        _sleep_until(time.time() + every, stop_evt)


def yaw_goal(robot, deg, stop_evt, start_timeout=30.0, goal_timeout=90.0):
    """현재 자세 x·y 그대로 yaw 만 +deg 인 목표 하나 (현장 관제의 제자리 회전 명령)."""
    st, pose, _ = robot.snap()
    if pose is None:
        log(f'[OPS] {robot.name} yaw_goal skip=no_pose')
        return 'no_pose'
    x, y, th = pose[0], pose[1], pose[2]
    yaw = math.degrees(th) + deg
    yaw = (yaw + 180.0) % 360.0 - 180.0
    seq = robot.next_seq()
    robot.send_move(seq, [(x, y, yaw)])
    log(f'[OPS] {robot.name} yaw_goal_send seq={seq} deg={deg:+.0f} at=({x:.2f},{y:.2f}) yaw={math.degrees(th):.1f}->{yaw:.1f}')
    t0 = time.time()
    res = 'timeout'
    while not stop_evt.is_set() and time.time() - t0 < start_timeout + goal_timeout:
        st, pose, _ = robot.snap()
        if st is not None and robot.owns(st.seq, seq):
            if st.reached:
                res = 'success'
                break
            if st.abort:
                res = 'abort'
                break
        time.sleep(0.1)
    p = pose or (x, y, th)
    yerr = (math.degrees(p[2]) - yaw + 180.0) % 360.0 - 180.0
    log(f'[OPS] {robot.name} yaw_goal_result seq={seq} result={res} sec={time.time() - t0:.1f} '
        f'xy_shift={math.hypot(p[0] - x, p[1] - y):.3f} yaw_err={yerr:+.1f}')
    if res != 'success':
        robot.send_reset()
    return res


def ops_after_route(robot, loop, stop_evt):
    """노선 완주 뒤: dwell(이적재 흉내, 앞부분 도킹 플래그) → 제자리 회전 명령."""
    d = _ops_get(OPS_DWELL, robot.mid)
    if d:
        sec, dock = d
        t0 = time.time()
        log(f'[OPS] {robot.name} dwell_start loop={loop} sec={sec:.0f} dock={dock:.0f}')
        if dock > 0:
            _dock_flag(robot, True)
            log(f'[OPS] {robot.name} dock_on')
            _sleep_until(t0 + min(dock, sec), stop_evt)
            _dock_flag(robot, False)
            log(f'[OPS] {robot.name} dock_off')
        _sleep_until(t0 + sec, stop_evt)
        log(f'[OPS] {robot.name} dwell_end loop={loop}')
    deg = _ops_get(OPS_YAW, robot.mid)
    if deg is not None and not stop_evt.is_set():
        # [09-28 L4] 바퀴마다 +DEG / -DEG 를 번갈아 (한쪽으로 계속 돌려 놓지 않는다)
        yaw_goal(robot, deg if int(loop) % 2 == 1 else -deg, stop_evt)   # loop 는 1 부터 — 첫 바퀴가 +DEG


def _box_request(robot, op, name, x=None, y=None, size=0.7, timeout=15.0):
    """상자 놓기·치우기를 box_helper.py(root netns, gz 접근 가능)에 파일로 요청하고 처리 완료를 기다린다."""
    if FLAG_DIR is None:
        return False
    rid = f'{int(time.time() * 1000)}_{robot.mid}'
    req = os.path.join(FLAG_DIR, f'box_req_{rid}.json')
    tmp = req + '.tmp'
    with open(tmp, 'w') as fh:
        json.dump({'op': op, 'name': name, 'x': x, 'y': y, 'size': size}, fh)
    os.chmod(tmp, 0o666)
    os.rename(tmp, req)
    done = req + '.done'
    t_end = time.time() + timeout
    while time.time() < t_end:
        if os.path.exists(done):
            ok = open(done).read().strip()
            log(f'[OPS] {robot.name} box_{op} name={name} at=({x},{y}) size={size} result={ok}')
            return ok == 'ok'
        time.sleep(0.2)
    log(f'[OPS] {robot.name} box_{op} name={name} result=timeout (box_helper.py 가 돌고 있나?)')
    return False


def _route_side_actions(robot, seq, step, stop_evt, sent_t, done_evt=None):
    """route 단계의 부가 동작: 주행 중 관제 pause/STOP, 보낸 뒤 N 초 관제 pause(대기 단계용), 상자 놓기·치우기.
    box_after_send: [{"op": "add"|"remove", "name", "x", "y", "size", "sec"}] — 명령을 보낸 뒤 sec 초에 실행.
    [10-08 리뷰 D4] done_evt (field 재전송 때만 세움) 가 서면 남은 부가 동작을 버리고 끝낸다."""
    pa, pd = step.get('pause_after'), float(step.get('pause_dur', 0))
    ps = step.get('pause_after_send')
    sa = step.get('stop_after')
    bra = step.get('box_remove_after_send')
    boxes = list(step.get('box_after_send', []))
    pofp = step.get('pause_on_fleet_pause')      # {"after": s, "dur": s} — STATUS pause 비트(fleet 조정 pause·agent 충돌)가 after 초 이어지면 관제 pause
    poob = step.get('pause_on_obstacle')         # [10-08] {"after": s, "dur": s} — STATUS obstacle 비트 (정적 충돌 → 현장 phase 2) 가 after 초 이어지면 관제 pause
    ob_since = None
    pan = step.get('pause_at_node')              # {"node": k, "dur": s, "mark": 이름} — 통과한 노드 수가 k 가 되는 순간 관제 pause
    fp_since = None
    min_goal = float(step.get('pause_min_goal_dist', 2.0))
    drive_t0 = None
    fired = set()
    eff_seq = seq                                  # [12-03 O11] 실제 노선 seq (회전이 없으면 seq 그대로)
    while not stop_evt.is_set():
        time.sleep(0.1)
        if done_evt is not None and done_evt.is_set():
            # [10-08 리뷰 D4] field 재전송이 시작되면 이 단계의 부가 동작은 끝낸다 (첫 전송에만 붙는다 — 시간 기준 동작이
            #   재전송 중에 늦게 터지지 않게). relay policy 는 done_evt 를 세우지 않으므로 예전과 같다.
            _w = {k for k, v in (('ps', ps), ('bra', bra), ('pa', pa), ('sa', sa), ('pofp', pofp), ('pan', pan),
                                 ('poob', poob)) if v is not None}
            _w |= {f'box{i}' for i in range(len(boxes))}
            if _w - fired:
                log(f'[OPS] {robot.name} side_actions_not_fired {sorted(_w - fired)} seq={seq} (field 재전송 시작 — 첫 전송에만)')
            return
        now = time.time()
        ctx = DRIVE_CTX.get(robot.mid)
        st, pose, _ = robot.snap()
        if ctx is not None and ctx.get('seq0', ctx['seq']) == seq:
            eff_seq = ctx['seq']                       # [12-03 O11] --field-start 회전 뒤 노선은 새 seq — 호출자 seq(seq0)로 찾는다
        if ctx is not None and ctx.get('seq0', ctx['seq']) == seq and drive_t0 is None and st is not None and robot.owns(st.seq, eff_seq) and st.driving:
            drive_t0 = now
        if ps is not None and 'ps' not in fired and now - sent_t >= float(ps):
            fired.add('ps')
            threading.Thread(target=op_pause, args=(robot, pd, 'after_send', stop_evt), daemon=True).start()
        if bra is not None and 'bra' not in fired and now - sent_t >= float(bra[1]):
            fired.add('bra')
            _box_request(robot, 'remove', bra[0])
        if pofp is not None and 'pofp' not in fired and st is not None and robot.owns(st.seq, eff_seq):
            if st.pause:
                fp_since = fp_since or now
                if now - fp_since >= float(pofp['after']):
                    fired.add('pofp')
                    log(f'[OPS] {robot.name} fleet_pause_seen {now - fp_since:.1f}s -> op_pause')
                    threading.Thread(target=op_pause, args=(robot, float(pofp['dur']), 'on_fleet_pause', stop_evt),
                                     daemon=True).start()
            else:
                fp_since = None
        if poob is not None and 'poob' not in fired and st is not None and robot.owns(st.seq, eff_seq):
            # [10-08 pre-field] 현장 TP pause 는 상태 2·3·17 에서만 듣는다 (Q32-3) — obstacle 비트가 켜진 순간 (phase 2) 에 건다.
            #   pause_on_fleet_pause 는 pause 비트만 봐서 obstacle 비트가 깜박이는 동안 15 에 걸려 무시될 수 있었다 (op_pf_02 01:03:45).
            if st.obstacle and (PHASE_MAP != 'field' or robot.phase(st) == PH_WAIT_OBS):
                ob_since = ob_since or now
                if now - ob_since >= float(poob['after']):
                    fired.add('poob')
                    log(f'[OPS] {robot.name} obstacle_seen {now - ob_since:.1f}s -> op_pause')
                    threading.Thread(target=op_pause, args=(robot, float(poob['dur']), 'on_obstacle', stop_evt),
                                     daemon=True).start()
            else:
                ob_since = None
        _skn = (ctx or {}).get('skip_n', 0) if ctx is not None and ctx.get('seq0', ctx['seq']) == seq else 0   # [12-03 O11] 뺀 시작 노드
        if pan is not None and 'pan' not in fired and st is not None and robot.owns(st.seq, eff_seq) and st.next_node >= 2 \
                and st.next_node - 2 + _skn >= int(pan['node']):
            fired.add('pan')
            log(f'[OPS] {robot.name} node_reached passed={st.next_node - 2 + _skn} -> op_pause')
            threading.Thread(target=op_pause, args=(robot, float(pan['dur']), 'at_node', stop_evt), daemon=True).start()
            if pan.get('mark'):
                SCENARIO_MARKS.add(pan['mark'])
        for i, b in enumerate(boxes):
            if f'box{i}' in fired:
                continue
            if b.get('near_wp'):
                # [09-28 L3] {"near_wp": 이름, "delay": s} — 그 waypoint 0.6 m 안에 처음 든 뒤 delay 초에 실행 (지나간 자리 뒤를 막기)
                k = f'box{i}_near'
                wp = WAYPOINTS.get(b['near_wp'])
                if k not in fired and wp is not None and pose is not None and dist(pose, wp) < 0.6:
                    fired.add(k)
                    b['_t'] = now
                if k not in fired or now - b['_t'] < float(b.get('delay', 0.0)):
                    continue
            elif now - sent_t < float(b['sec']):
                continue
            fired.add(f'box{i}')
            _box_request(robot, b['op'], b['name'], b.get('x'), b.get('y'), b.get('size', 0.7))
        if drive_t0 is not None and pa is not None and 'pa' not in fired and now - drive_t0 >= float(pa):
            if pose is not None and dist(pose, ctx['goal'] if ctx else pose) >= min_goal and not st.pause:
                fired.add('pa')
                threading.Thread(target=op_pause, args=(robot, pd, 'scenario', stop_evt), daemon=True).start()
        if drive_t0 is not None and sa is not None and 'sa' not in fired and now - drive_t0 >= float(sa):
            fired.add('sa')
            s_seq = robot.cur_seq()
            robot.send_stop(s_seq)
            OP_STOPPED.add(robot.mid)
            log(f'[OPS] {robot.name} op_stop seq={s_seq} after_drive={now - drive_t0:.1f}')
        wanted = {k for k, v in (('ps', ps), ('bra', bra), ('pa', pa), ('sa', sa)) if v is not None}
        wanted |= {f'box{i}' for i in range(len(boxes))}
        wanted |= {k for k, v in (('pofp', pofp), ('pan', pan), ('poob', poob)) if v is not None}
        if wanted <= fired or (DRIVE_CTX.get(robot.mid) is None and drive_t0 is not None) or now - sent_t > 3600:
            if wanted - fired:
                log(f'[OPS] {robot.name} side_actions_not_fired {sorted(wanted - fired)} seq={seq}')
            return


class ScenarioInvalid(Exception):
    """[10-06 D26-G] 시나리오가 의도한 상황을 만들지 못했다 (on_timeout: "invalid") — 그 로봇의 시나리오를 멈추고 판을 무효로 표시."""


def _mark_invalid(robot, why):
    log(f'[OPS] {robot.name} scenario_invalid reason={why}')
    if FLAG_DIR:
        try:
            with open(os.path.join(FLAG_DIR, f'scenario_invalid_{robot.mid}'), 'a') as f:
                f.write(f'{time.strftime("%H:%M:%S")} {why}\n')
        except OSError:
            pass


def scenario_runner(robot, steps, stop_evt, start_timeout, goal_timeout):
    """[09-28 OPS] --scenario: 로봇별 단계 목록을 차례로 실행한다 (L2·L3 결정적 재현용).
    [10-06 D26-G] 새 키 (없으면 예전과 똑같이 돈다):
      loop: "sec" (시간 예산), "until": "success" (마지막 route 가 success 면 끝), "count" 생략 가능 (생략 = 무한),
            "on_timeout": "invalid" (until 을 못 채우고 끝나면 scenario_invalid). sec·until 이 없으면 예전 count 반복 그대로.
      wait_pose: "still_sec"·"still_m"(0.05)·"still_after_m"(0) — 대상이 still_after_m 이상 움직인 뒤 still_sec 동안
            still_m 안에 머물면 통과 (ok_still). "on_timeout": "invalid" 면 시간 초과 때 scenario_invalid 로 멈춘다.
      wait_ready: "on_timeout": "invalid" (같은 뜻).
      pin_wp: {"name", "robot", "yaw"(생략 = 그 로봇의 지금 yaw)} — 그 로봇의 **지금 자리**를 waypoint 로 등록 (goal 맞바꿈:
            상대가 서 있는 자리를 goal 로). 두 로봇 간격을 결과에 남긴다.
    [10-08 Q60] --reroute-policy field 일 때만: route 단계가 abort·stuck_at_goal 로 끝나고 그 단계가 '도착을 기대하는' 단계면,
      현장처럼 Stop(op=False) → RESEND_DELAY → 같은 최종 goal 로 lane graph 경로를 다시 보낸다 (상한 없음, 다른 로봇 안 봄).
      대상 단계 [10-08 리뷰 D1]: expect 가 success (생략 포함) 인 단계만. expect any·op_stop 단계는 그 결과 (abort 등) 를
      보려고 만든 단계라 재전송하지 않는다 (abort 를 가리고 뒤 mark 가 안 돌아 상대 wait_ready 가 invalid 가 된다).
      단계 키 "field_resend": true 면 expect any·op_stop 이어도 재전송, false 면 success 단계도 재전송 안 함.
      expect abort·stuck_at_goal 단계는 어떤 경우에도 재전송하지 않는다.
      success·op_stop·op_move 등 다른 결과가 나오거나 예산이 끝나면 멈춘다. 예산: 단계 키 "resend_sec" (첫 실패부터 초),
      생략 = 남은 시간 전부 (감싼 loop 의 sec 예산이 있으면 그 끝까지, 없으면 relay 가 끝날 때까지). 예산은 전송 사이에만
      본다 — 이미 보낸 전송은 그 goal_timeout 까지 갈 수 있다 (예전 loop sec 과 같은 규칙, 리뷰 D8).
      부가 동작 (pause_after·stop_after·box…) 은 첫 전송에만 붙는다 [10-08 리뷰 D4]: 재전송을 시작하면 남은 부가 동작은
      버린다 (side_actions_not_fired 로 남김). seq 에 묶인 동작 (pause_on_*·pause_at_node·pause_after·stop_after) 도
      재전송 seq 에는 붙지 않는다. 재전송하지 않는 단계는 relay 와 같다 (send_reset → 다음 단계). relay policy 는 예전과 같다."""
    def run_steps(steps, path, deadline=None):
        for i, step in enumerate(steps):
            if stop_evt.is_set():
                return
            k = step['step']
            tag = f'{path}{i}'
            log(f'[OPS] {robot.name} step {tag} {k} start {json.dumps(step, ensure_ascii=False)}')
            res = 'ok'
            if k == 'loop' and 'sec' not in step and 'until' not in step and 'count' in step:
                for n in range(int(step['count'])):
                    log(f'[OPS] {robot.name} loop {tag} iter={n + 1}/{step["count"]}')
                    run_steps(step['steps'], f'{tag}.{n + 1}.', deadline)
            elif k == 'loop':
                # [10-06 D26-G] ACS 같은 goal 재전송 흉내: 시간 예산 동안 (또는 success 까지) 횟수 제한 없이 되풀이
                cnt = int(step['count']) if 'count' in step else None
                t_end = time.time() + float(step['sec']) if 'sec' in step else None
                until = step.get('until')
                robot._last_route = None
                n = 0
                res = 'stopped'
                while not stop_evt.is_set():
                    if cnt is not None and n >= cnt:
                        res = f'count iter={n}'
                        break
                    if t_end is not None and time.time() >= t_end:
                        res = f'sec_elapsed iter={n}'
                        break
                    n += 1
                    log(f'[OPS] {robot.name} loop {tag} iter={n}/{cnt if cnt is not None else "-"}'
                        + (f' remain={t_end - time.time():.0f}s' if t_end is not None else ''))
                    run_steps(step['steps'], f'{tag}.{n}.',
                              deadline if t_end is None else (t_end if deadline is None else min(deadline, t_end)))
                    if until == 'success' and robot._last_route == 'success':
                        res = f'until_success iter={n}'
                        break
                if until == 'success' and robot._last_route != 'success' and step.get('on_timeout') == 'invalid' \
                        and not stop_evt.is_set():
                    raise ScenarioInvalid(f'loop {tag} {res} without success (last={robot._last_route})')
            elif k == 'route':
                seq = robot.next_seq()
                side_done = threading.Event()      # [10-08 리뷰 D4] field 재전송 때만 세운다
                side = threading.Thread(target=_route_side_actions,
                                        args=(robot, seq, step, stop_evt, time.time()), kwargs={'done_evt': side_done},
                                        daemon=True)
                side.start()
                r, passed = drive_route(robot, seq, step['names'], float(step.get('start_timeout', start_timeout)),
                                        float(step.get('goal_timeout', goal_timeout)),
                                        lambda n: log(f'[{robot.name}] [OK] {n} (중간 노드 통과)'))
                exp = step.get('expect', 'success')
                n_rs = 0
                if REROUTE_POLICY == 'field' and r in FIELD_RESEND_RESULTS and _field_resend_wanted(step, exp):
                    side_done.set()
                    r, passed, n_rs = _scenario_field_resend(robot, step, r, passed, stop_evt, deadline,
                                                             float(step.get('start_timeout', start_timeout)),
                                                             float(step.get('goal_timeout', goal_timeout)))
                res = f'{r} passed={passed}' + (f' field_resend={n_rs}' if n_rs else '')
                robot._last_route = r              # [10-06 D26-G] loop until 용
                if exp != 'any' and r != exp:
                    res += f' UNEXPECTED(expect={exp})'
                if r not in ('success', 'op_stop'):
                    robot.send_reset()
                    time.sleep(RESEND_DELAY)        # [10-06 Q22]
            elif k == 'dwell':
                sec, dock = float(step['sec']), float(step.get('dock', 0))
                t0 = time.time()
                if dock > 0:
                    _dock_flag(robot, True)
                    log(f'[OPS] {robot.name} dock_on')
                    _sleep_until(t0 + min(dock, sec), stop_evt)
                    _dock_flag(robot, False)
                    log(f'[OPS] {robot.name} dock_off')
                _sleep_until(t0 + sec, stop_evt)
            elif k == 'yaw':
                res = yaw_goal(robot, float(step['deg']), stop_evt)
            elif k == 'sleep':
                _sleep_until(time.time() + float(step['sec']), stop_evt)
            elif k == 'box_add':
                res = str(_box_request(robot, 'add', step['name'], step['x'], step['y'], step.get('size', 0.7)))
            elif k == 'box_remove':
                res = str(_box_request(robot, 'remove', step['name']))
            elif k == 'mark':
                res = step.get('name', '')
            elif k == 'wait_pose':
                # [10-06 goal 맞바꿈 시험] 다른 로봇이 (x, y) 반경 r 안에 들어올 때까지 기다린다 (한 대 주행 중 명령 시점 맞추기)
                t_end = time.time() + float(step.get('timeout', 300))
                who = next((x for x in ALL_ROBOTS if str(x.mid) == str(step['robot'])), None)
                res = 'timeout'
                # [10-06 D26-G] still_sec: 대상이 GB 에 못 오고 그 앞에 서 버리면 (② 2.4·3.0 m 판: 4.2 m 앞 정지) 그 자리에서 진행
                still_sec = float(step['still_sec']) if 'still_sec' in step else None
                still_m = float(step.get('still_m', 0.05))
                after_m = float(step.get('still_after_m', 0.0))
                origin = anchor = None
                anchor_t = 0.0
                moved = after_m <= 0.0
                while who is not None and not stop_evt.is_set() and time.time() < t_end:
                    _st, _pose, _ = who.snap()
                    if _pose and math.hypot(_pose[0] - float(step['x']), _pose[1] - float(step['y'])) <= float(step.get('r', 0.3)):
                        res = f'ok ({_pose[0]:.2f},{_pose[1]:.2f})'
                        break
                    if still_sec is not None and _pose:
                        _now = time.time()
                        if origin is None:
                            origin = (_pose[0], _pose[1])
                        if not moved and math.hypot(_pose[0] - origin[0], _pose[1] - origin[1]) >= after_m:
                            moved = True
                            anchor = None
                        if anchor is None or math.hypot(_pose[0] - anchor[0], _pose[1] - anchor[1]) > still_m:
                            anchor, anchor_t = (_pose[0], _pose[1]), _now
                        elif moved and _now - anchor_t >= still_sec:
                            res = (f'ok_still ({_pose[0]:.2f},{_pose[1]:.2f}) still={_now - anchor_t:.1f}s '
                                   f'to_target={math.hypot(_pose[0] - float(step["x"]), _pose[1] - float(step["y"])):.2f}m')
                            break
                    time.sleep(0.1)
                if res == 'timeout' and step.get('on_timeout') == 'invalid':
                    raise ScenarioInvalid(f'wait_pose {tag} timeout (robot {step["robot"]})')
            elif k == 'wait_ready':
                # 다른 로봇의 단계 표시(mark)를 기다린다 — 두 대 시나리오의 순서 맞추기
                t_end = time.time() + float(step.get('timeout', 900))
                while not stop_evt.is_set() and time.time() < t_end and step['name'] not in SCENARIO_MARKS:
                    time.sleep(0.2)
                res = 'ok' if step['name'] in SCENARIO_MARKS else 'timeout'
                if res == 'timeout' and step.get('on_timeout') == 'invalid' and not stop_evt.is_set():
                    raise ScenarioInvalid(f'wait_ready {tag} {step["name"]} timeout')
            elif k == 'pin_wp':
                # [10-06 D26-G] 다른 로봇의 지금 자리를 waypoint 로 (goal 맞바꿈 ②: r2 의 goal = r1 이 서 있는 자리)
                who = next((x for x in ALL_ROBOTS if str(x.mid) == str(step['robot'])), None)
                _pose = who.snap()[1] if who is not None else None
                if _pose is None or not sane(_pose[0], _pose[1]):
                    raise ScenarioInvalid(f'pin_wp {tag} robot {step["robot"]} 자세 없음')
                yaw = float(step['yaw']) if 'yaw' in step else (
                    math.degrees(_pose[2]) if math.isfinite(_pose[2]) else 0.0)
                WAYPOINTS[step['name']] = (float(_pose[0]), float(_pose[1]), yaw)
                _me = robot.snap()[1]
                gap = math.hypot(_me[0] - _pose[0], _me[1] - _pose[1]) if _me else float('nan')
                res = f'ok {step["name"]}=({_pose[0]:.2f},{_pose[1]:.2f},{yaw:.0f}) gap={gap:.2f}m'
            else:
                res = 'unknown_step'
            if k == 'mark':
                SCENARIO_MARKS.add(step.get('name', ''))
            log(f'[OPS] {robot.name} step {tag} {k} end result={res}')

    try:
        run_steps(steps, '')
    except ScenarioInvalid as e:          # [10-06 D26-G] 의도한 상황이 안 만들어졌다 → 이 로봇은 여기서 멈춘다
        _mark_invalid(robot, str(e))
    log(f'[OPS] {robot.name} scenario_done')


SCENARIO_MARKS = set()


def _field_resend_wanted(step, exp):
    """[10-08 리뷰 D1] 시나리오 route 단계를 field 재전송할지. 기본 = 도착을 기대하는 단계 (expect success, 생략 포함) 만.
    "field_resend": true/false 로 단계마다 켜고 끈다. expect abort·stuck_at_goal 단계는 늘 안 한다 (그 결과를 보려는 단계)."""
    if exp in FIELD_RESEND_RESULTS:
        return False
    fr = step.get('field_resend')
    if fr is not None:
        return bool(fr)
    return exp == 'success'


def _scenario_field_resend(robot, step, r, passed, stop_evt, deadline, st_to, g_to):
    """[10-08 Q60·Q22] 시나리오 route 단계의 현장식 재전송: 같은 최종 goal, 상한 없음 (예산 안), 다른 로봇 안 봄.
    돌려주는 값: (마지막 결과, 통과한 노드 수 합, 재전송 횟수)."""
    names = list(step['names'])
    goal = names[-1]
    total = passed
    prev = names[passed - 1] if passed > 0 else None
    remaining = names[passed:] or [goal]
    t_end = deadline
    if 'resend_sec' in step:
        t2 = time.time() + float(step['resend_sec'])
        t_end = t2 if t_end is None else min(t_end, t2)
    n = 0
    while r in FIELD_RESEND_RESULTS and not stop_evt.is_set():
        if t_end is not None and time.time() >= t_end:
            log(f'[{robot.name}] [REROUTE:field] 재전송 예산 끝 (재전송 {n}회, 마지막 {r})')
            break
        wd = _watchdog_kind(robot, r)
        robot.send_stop(robot.cur_seq(), op=False)   # 현장 AutoRecovery Stop (관제 STOP 아님, phase 10 유지)
        time.sleep(RESEND_DELAY)
        if stop_evt.is_set():
            break
        new, info = field_reroute_names(robot, remaining, prev, goal)
        n += 1
        if wd:
            _wd_log(robot, wd, f'재전송 (field 시나리오 {n}) — 관제 자체 감시, 현장 ACS 유무 미확인 (Q56)')
        log(f'[{robot.name}] [REROUTE:field] 시나리오 재전송 {n} ({r} 뒤) 출발 {info["start"]} 실패 간선 {info["fail_edge"]} '
            f'{"남은 노선 그대로" if info["same"] else "대체 경로"} -> {">".join(new)} (최종 goal {goal})')
        seq = robot.next_seq()
        r, p = drive_route(robot, seq, new, st_to, g_to,
                           lambda x: log(f'[{robot.name}] [OK] {x} (중간 노드 통과)'))
        total += p
        if p > 0:
            prev = new[p - 1]
        remaining = new[p:] or [goal]
    return r, total, n


SPLIT_LOOP = True    # [10-03 사용자 D16 (가)] 고리 노선을 두 작업으로 나눠 보낸다 (--split-loop off 면 예전처럼 한 작업)


def split_loop_jobs(route):
    """[10-03 사용자 D16 (가)] 하네스 노선은 고리라 한 작업의 마지막 goal 이 출발 자리(= 지금 자리)다.
    현장 작업은 출발지와 목적지가 같은 경우가 없다 (사용자 10-03). 뒤쪽 goal 이 막혀 경로 계산이 실패하면
    BT recovery 가 goal 을 지워 마지막 goal(= 지금 자리)만 남고 곧바로 SUCCEEDED → 같은 노선 재전송이 되풀이되며
    교차로 허가를 쥔 채 섰다 (A2_v2off_dense2 r4 29번). 그래서 노선을 둘로 나눠 마지막 goal 이 늘 먼 곳이게 한다.
    나누는 자리: 가운데에 가까운 중간 노드, 교차로 노드(_J)는 빼고, 교차로 허가 구역 밖을 먼저 고른다."""
    n = len(route)
    if not SPLIT_LOOP or n < 2:
        return [list(route)]
    mid = (n - 1) / 2.0
    cands = []
    for i in range(0, n - 1):                       # route[:i+1] / route[i+1:] — 둘 다 비지 않게
        name = route[i]
        if name.endswith('_J'):
            continue
        wp = WAYPOINTS.get(name)
        in_zone = bool(wp and JUNCTIONS and _area_at(wp[0], wp[1], JUNCTION_APPROACH_M))
        cands.append((in_zone, abs(i - mid), i))
    if not cands:                                   # 마지막 앞이 모두 교차로 노드면 나누지 않는다 (교차로 한가운데서 끝나는 작업은 만들지 않음)
        return [list(route)]
    k = min(cands)[2]
    return [list(route[:k + 1]), list(route[k + 1:])]


def drive_loop_full(robot, route, loops, start_timeout, goal_timeout, stop_evt):
    """현장식: 한 바퀴의 남은 노선을 통째로 내려주고, 막히면 구간을 피한 우회 노드를 앞에 붙여 다시 보낸다.
    [10-03 D16] 한 바퀴를 두 작업(job)으로 나눠 차례로 보낸다 — 각 작업의 마지막 goal 은 지금 자리가 아니다."""
    seq = 0
    loop = 0
    full_route = list(route)
    jobs = split_loop_jobs(full_route)
    if len(jobs) > 1:
        log(f'[{robot.name}] [D16] 고리 노선을 두 작업으로 나눔: {">".join(jobs[0])} | {">".join(jobs[1])}')
    while not stop_evt.is_set():
        loop += 1
        if loops > 0 and loop > loops:
            break
        for job_i, route in enumerate(jobs):
            if stop_evt.is_set():
                break
            _drive_job(robot, route, loop, job_i == len(jobs) - 1, start_timeout, goal_timeout, stop_evt)
        time.sleep(1.0)


def _drive_job(robot, route, loop, last_job, start_timeout, goal_timeout, stop_evt):
    """작업 하나(노선 일부)를 끝낼 때까지 보낸다 (예전 drive_loop_full 의 한 바퀴 본문)."""
    idx = 0
    attempt = 0
    st_streak = 0
    via = None
    while idx < len(route) and not stop_evt.is_set():
        remaining = route[idx:]
        names = ([via] + remaining) if via else list(remaining)
        attempt += 1
        seq = robot.next_seq()
        robot.result['segments'] += 1

        def on_pass(n, _r=robot):
            _r.result['ok'] += 1
            log(f'[{_r.name}] [OK] loop {loop} {n} (중간 노드 통과)')

        r, passed = drive_route(robot, seq, names, start_timeout, goal_timeout, on_pass)
        # 통과한 만큼 진도를 옮긴다 (우회 노드는 진도에 안 넣는다)
        adv = max(0, passed - (1 if via else 0))
        idx += adv
        via = None
        if r == 'success':
            robot.result['ok'] += 1
            log(f'[{robot.name}] [OK] loop {loop} {route[-1]} (노선 완주, 중간 {passed})')
            idx = len(route)
            attempt = 0
            if last_job:                                # [10-03 D16] 이적재 흉내는 예전처럼 한 바퀴 끝에서만
                ops_after_route(robot, loop, stop_evt)  # [09-28 OPS] 이적재 흉내·제자리 회전 (옵션 없으면 아무것도 안 함)
            break
        if r in ('op_move', 'op_stopmove'):
            # [10-01 D14 재현] 상위의 드문 타이밍·버그 모양 — "Move 중 Move"(Stop 없이) 또는 "Stop 직후 Move"(ms 간격).
            #   남은 노선의 새 Move 를 곧바로 보낸다 (같은 쓰레드).
            log(f'[{robot.name}] [D14] {"Move 중 Move" if r == "op_move" else "Stop 직후 Move"}: '
                f'남은 노선을 곧바로 다시 보낸다 (통과 {passed}) t={time.time():.3f}')
            continue
        robot.result['fail'] += 1
        log(f'[{robot.name}] [FAIL:{r}] loop {loop} {">".join(names)} (attempt {attempt}, 통과 {passed})')
        if r == 'start_timeout':
            st_streak += 1
        else:
            st_streak = 0
        _wd = _watchdog_kind(robot, r)             # [10-08 Q56] relay 자체 감시에서 나온 재명령은 따로 표시 (두 policy 모두)
        if r in ('abort', 'stuck_at_goal') or st_streak >= 2:
            if st_streak >= 2:
                log(f'[{robot.name}] 출발 실패가 {st_streak}회 연속 → 같은 노선을 고집하지 않고 우회로 돌린다')
                st_streak = 0
            # [10-01 현장 맞춤] 현장 AMR 은 abort·reroute 때 DrivingControl::AutoRecovery → Stop() 으로 ROS 에 Stop(8019)을
            #   보낸 뒤 새 Move 를 받는다 (move → stop → move). 예전 relay 는 reset(8039) 을 보냈다.
            robot.send_stop(robot.cur_seq(), op=False)   # [10-07 Q32-1] AutoRecovery Stop — 관제 STOP 아님 (phase 10 유지)
            # [09-23] 막힌 구간을 이웃 패킷에 실어 보고한다 (현장 RerouteFromNode/RerouteToNode).
            _st, _pose, _ = robot.snap()
            if _st is not None:
                REROUTE_SEG[robot.mid] = (_st.cur_node, _st.next_node)
            if REROUTE_POLICY == 'field':
                # [10-08 Q60] 현장식: Stop 뒤 RESEND_DELAY, 같은 최종 goal 로 lane graph 최단 경로 (다른 로봇 안 봄, 상한 없음)
                time.sleep(RESEND_DELAY)
                # idx < len(route): 실패면 통과 수 ≤ 보낸 노드 수 − 1 이고 field 는 via 를 안 붙인다 (리뷰: 옛 clamp 는 죽은 코드라 뺐다)
                remaining = route[idx:]
                new, info = field_reroute_names(robot, remaining, route[idx - 1] if idx > 0 else None, route[-1])
                route = route[:idx] + new
                if _wd:
                    _wd_log(robot, _wd, f'재전송 (field graph, attempt {attempt + 1}) — 관제 자체 감시, 현장 ACS 유무 미확인 (Q56)')
                log(f'[{robot.name}] [REROUTE:field] attempt {attempt + 1} 출발 {info["start"]} 실패 간선 {info["fail_edge"]} '
                    f'{"남은 노선 그대로" if info["same"] else "대체 경로"}{" (graph 경로 없음)" if info["fallback"] else ""} '
                    f'-> {">".join(new)} (최종 goal {route[-1]})')
                if not info['same']:
                    robot.result['detour'] += 1
                    log(f'[{robot.name}] [DETOUR] field graph 대체 경로 {">".join(new)} (최종 goal 그대로)')
                continue
            _gp = WAYPOINTS.get(route[idx]) if idx < len(route) else None
            _bseg = ((_pose[0], _pose[1]), (_gp[0], _gp[1])) if (_pose and _gp) else None
            via = pick_detour(robot, route[idx] if idx < len(route) else route[-1],
                              exclude=set(), blocked_seg=_bseg)
            if via:
                robot.result['detour'] += 1
                log(f'[{robot.name}] [DETOUR] {via} 경유로 노선 재시도 (막힌 구간 회피)')
            if _wd:
                _wd_log(robot, _wd, f'재전송 (relay 우회 {via or "없음"}) — 관제 자체 감시, 현장 ACS 유무 미확인 (Q56)')
        elif _wd:
            _wd_log(robot, _wd, '재전송 (남은 노선 그대로) — 관제 자체 감시, 현장 ACS 유무 미확인 (Q56)')
        time.sleep(RESEND_DELAY)                    # [10-06 Q22]


def drive_loop(robot, route, loops, start_timeout, goal_timeout, stop_evt):
    seq = 0
    loop = 0
    prev = None
    while not stop_evt.is_set():
        loop += 1
        if loops > 0 and loop > loops:
            break
        for goal_name in route:
            attempt = 0
            st_streak = 0
            names = [goal_name]
            while not stop_evt.is_set():
                attempt += 1
                seq = robot.next_seq()           # [10-01] 현장처럼 제어 명령과 한 카운터
                robot.result['segments'] += 1
                r = drive_one(robot, seq, names, start_timeout, goal_timeout)
                tag = f'loop {loop} {">".join(names)} (attempt {attempt})'
                if r == 'success':
                    robot.result['ok'] += 1
                    log(f'[{robot.name}] [OK] {tag}')
                    break
                robot.result['fail'] += 1
                log(f'[{robot.name}] [FAIL:{r}] {tag}')
                if r == 'start_timeout':
                    st_streak += 1
                else:
                    st_streak = 0
                if r in ('abort', 'stuck_at_goal') or st_streak >= 2:   # [V2.9] start_timeout 연속 2회 = 그 목표로는 못 간다
                    if st_streak >= 2:
                        log(f'[{robot.name}] 출발 실패가 {st_streak}회 연속 → 같은 목표를 고집하지 않고 우회로 돌린다')
                        st_streak = 0
                    robot.send_stop(robot.cur_seq(), op=False)   # [10-01 현장 맞춤] reset 대신 Stop (move → stop → move), [10-07 Q32-1] 관제 STOP 아님
                    _wd = _watchdog_kind(robot, r)
                    if REROUTE_POLICY == 'field':
                        # [10-08 Q60] 목표 하나씩 모드: 같은 goal 그대로 다시 (pick_detour 안 씀, 다른 로봇 안 봄)
                        names = [goal_name]
                        if _wd:
                            _wd_log(robot, _wd, '재전송 (field, 같은 goal) — 관제 자체 감시, 현장 ACS 유무 미확인 (Q56)')
                        log(f'[{robot.name}] [REROUTE:field] 같은 goal {goal_name} 재전송 (single 모드는 graph 경로 없음)')
                        time.sleep(RESEND_DELAY)
                        continue
                    if _wd:
                        _wd_log(robot, _wd, '재전송 — 관제 자체 감시, 현장 ACS 유무 미확인 (Q56)')
                    _, _pose, _ = robot.snap()
                    _gp = WAYPOINTS.get(goal_name)
                    _bseg = ((_pose[0], _pose[1]), (_gp[0], _gp[1])) if (_pose and _gp) else None
                    via = pick_detour(robot, goal_name, exclude={prev} if prev else set(),
                                      blocked_seg=_bseg)
                    if via:
                        robot.result['detour'] += 1
                        names = [via, goal_name]
                        log(f'[{robot.name}] [DETOUR] {via} 경유로 {goal_name} 재시도')
                    time.sleep(RESEND_DELAY)        # [10-06 Q22]
                    continue
                if _watchdog_kind(robot, r):
                    _wd_log(robot, _watchdog_kind(robot, r), '재전송 (같은 목표) — 관제 자체 감시, 현장 ACS 유무 미확인 (Q56)')
                time.sleep(RESEND_DELAY)
            prev = goal_name
            time.sleep(1.0)


def _scenario_route_seqs(steps):
    out = []
    for st in steps or []:
        if st.get('step') == 'route' and st.get('names'):
            out.append(list(st['names']))
        if st.get('step') == 'loop':
            out += _scenario_route_seqs(st.get('steps', []))
    return out


def _parse_lane_edges(specs):
    """[10-08 리뷰 D6] --lane-edge 'A>B[:COST]' 를 (A, B[, cost]) 로. 형식이 틀리면 ValueError (main 이 스레드 시작 전에 거부)."""
    out = []
    for spec in specs:
        ab, sep, c = spec.partition(':')
        parts = ab.split('>')
        if len(parts) != 2 or not parts[0].strip() or not parts[1].strip() or parts[0].strip() == parts[1].strip():
            raise ValueError(f'--lane-edge {spec!r}: A>B[:COST] 형식이 아니다 (A·B 는 서로 다른 waypoint 이름)')
        x, y = parts[0].strip(), parts[1].strip()
        if sep:
            try:
                cost = float(c)
            except ValueError:
                raise ValueError(f'--lane-edge {spec!r}: COST {c!r} 가 숫자가 아니다') from None
            if not math.isfinite(cost) or cost < 0:
                raise ValueError(f'--lane-edge {spec!r}: COST 는 0 이상 유한한 수')
            out.append((x, y, cost))
        else:
            out.append((x, y))
    return out


def _build_field_graph(routes, scen, lane_edges):
    """[10-08 Q60] field lane graph 를 만든다: --route (고리, 마지막 → 처음 포함) + 시나리오 route 단계 + --lane-edge.
    [10-08 리뷰 D6] --lane-edge 형식 오류·모르는 waypoint 이름은 ValueError (예전: 이름은 build_lane_graph 가 조용히 버렸다)."""
    seqs = []
    for steps in (scen or {}).values():
        seqs += _scenario_route_seqs(steps)
    extra = _parse_lane_edges(lane_edges)
    unknown = sorted({n for e in extra for n in e[:2] if n not in WAYPOINTS})
    if unknown:
        raise ValueError(f'--lane-edge 의 waypoint 이름을 모른다: {unknown}')
    g, info = build_lane_graph(seqs, WAYPOINTS, wrap_seqs=list(routes.values()), extra_edges=extra, mode=LANE_GRAPH_MODE)
    LANE_GRAPH.clear()
    LANE_GRAPH.update(g)
    log(f'[10-08 Q60] field lane graph: 노드 {info["nodes"]} 간선 {info["edges"]} (노선 간선 {info["explicit"]}, 차선 {info["lanes"]}개, '
        f'차선 잇기 간선 {info["lane_edges"]}, mode {info["mode"]})')
    for mid, rt in routes.items():         # 자기 노선 간선만으로 자기 goal 에 닿는지 (graph 에 반드시 들어 있다)
        miss = [(x, y) for x, y in zip(rt, rt[1:]) if x != y and y not in LANE_GRAPH.get(x, {})]
        if miss:
            log(f'[10-08 Q60] 경고: r{mid} 노선 간선이 graph 에 없음 {miss}')
    return info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--robots', required=True, help='gen_robot_cfg.py 가 만든 robots.json')
    ap.add_argument('--route', action='append', default=[], metavar='MID:P1,P2,...',
                    help='로봇별 순환 경로 (waypoint 이름은 fake_fleet_server.WAYPOINTS)')
    ap.add_argument('--wp', action='append', default=[], metavar='NAME:X:Y:YAW_DEG',
                    help='WAYPOINTS 에 없는 지점을 추가한다 (교차 시나리오 등)')
    ap.add_argument('--loops', type=int, default=0, help='0 = 무한')
    ap.add_argument('--split-loop', choices=('on', 'off'), default='on',
                    help='[10-03 D16] 고리 노선을 두 작업으로 나눠 마지막 goal 이 지금 자리가 아니게 한다 (off = 예전 한 작업)')
    # [09-23 사용자 지시] 기본은 **현장식(full)** — 노선 전체를 한 번에 내려준다.
    # 'single' 은 예전 하네스(목표 하나씩)다. 비교용으로만 남긴다.
    # [09-23] 흐름제어: field = 현장 FlowControlManager 이식본, simple = 예전 관제식 정원 게이트
    ap.add_argument('--flow-mode', choices=('field', 'simple'), default='field',
                    help='field=현장 이식(요청/대기/점유/개방 + V2V 폴백), simple=예전 정원 게이트')
    ap.add_argument('--route-mode', choices=('full', 'single'), default='full',
                    help="full=노선 전체를 한 번에(현장과 같음), single=목표 하나씩(예전 하네스)")
    ap.add_argument('--stuck-at-goal-sec', type=float, default=0.0,
                    help='목표 0.5 m 안에서 이 시간 이상 도착 보고가 없으면 abort 처럼 reset+우회 (0=끄기)')
    ap.add_argument('--neighbor-hz', type=float, default=5.0, help='현장 관제 5Hz')
    ap.add_argument('--map-yaml', default=None,
                    help='격자 변환에 쓸 지도 yaml (origin/resolution). 로봇(winros_bridge) 이 쓰는 지도와 같아야 이웃 자세·경로가 맞는다')
    ap.add_argument('--no-self', action='store_true', help='이웃 목록에 자기 자신을 빼고 보낸다 (현장은 포함)')
    ap.add_argument('--start-timeout', type=float, default=160.0)
    ap.add_argument('--goal-timeout', type=float, default=600.0)
    ap.add_argument('--junction', action='append', default=[],
                    help='교차로 사각형 name:x0:y0:x1:y1 (여러 번). 주면 관제가 한 번에 한 대만 통과시킨다 (현장 로직)')
    ap.add_argument('--junction-approach-m', type=float, default=1.2,
                    help='[10-03 Q15] path: 경로상 교차로 폴리곤까지 남은 거리 N (현장 1.5 m 이하) / rect: 사각형을 넓히는 폭')
    ap.add_argument('--flow-trigger', choices=('path', 'rect'), default='path',
                    help='[10-03 사용자 Q15] path = 현장처럼 경로상 폴리곤까지 N m 남으면 요청·pause, 폴리곤 밖·경로가 안 지나가면 반납. rect = 예전')
    ap.add_argument('--acs-timeout-level-sec', type=float, default=None,
                    help='[09-29] ACS 통과허가 요청 응답 대기 = 현장 TimeoutLevel (기본 5.0 s)')
    ap.add_argument('--flow-grant-mode', choices=('on_request', 'fifo'), default=None,
                    help='[09-30] ACS 허가 방식: 요청 순간 비면 허가(현장, 기본) / 먼저 온 순서')
    ap.add_argument('--flow-timeout-mode', choices=('enter', 'v2v'), default=None,
                    help='[09-30] 요청 시간초과 뒤: 허가 없이 진입(현장, 기본) / V2V')
    ap.add_argument('--acs-retry-limit', type=int, default=None,
                    help='[09-29] 응답 대기 초과가 이 횟수면 V2V 로 전환 (현장 300)')
    ap.add_argument('--no-blocked-report', action='store_true',
                    help="관제가 '출발을 막은 로봇' 을 지목하지 않는다 (관제 변경 없이 되는지 보는 대조군)")
    ap.add_argument('--neighbor-range-m', type=float, default=10.0,
                    help='관제가 로봇에 내려주는 이웃 반경 [m] (현장 10 m, 0=제한 없음)')
    ap.add_argument('--junction-capacity', type=int, default=1,
                    help='교차로 구간 동시 통과 정원 (현장 관제: 1 또는 2)')
    ap.add_argument('--idle-abort-sec', type=float, default=25.0,
                    help='주행 비트가 모두 꺼진 채 이 시간이 지나면 abort 로 보고 재명령 (0=끄기)')
    ap.add_argument('--wait-status', type=float, default=90.0)
    ap.add_argument('--no-drive', action='store_true', help='릴레이만 하고 주행 명령은 안 보냄')
    # [09-28 OPS] 관제 운영 흉내 (OP 수정 검증). MID 자리에 all 을 쓰면 모든 로봇.
    ap.add_argument('--dwell', action='append', default=[], metavar='MID:SEC[:DOCK_SEC]',
                    help='노선 완주 뒤 SEC 초 정지(이적재 흉내). DOCK_SEC 동안 도킹 플래그 파일을 켠다')
    ap.add_argument('--op-pause', action='append', default=[], metavar='MID:AFTER:DUR[:EVERY]',
                    help='관제 시작 AFTER 초 뒤 주행 중일 때 DUR 초 관제 pause. EVERY>0 이면 반복')
    ap.add_argument('--yaw-goal', action='append', default=[], metavar='MID:DEG',
                    help='노선 완주(와 dwell) 뒤 현재 자리에서 yaw 만 +DEG 인 목표를 보낸다')
    ap.add_argument('--pause-on-maneuver', action='append', default=[], metavar='MID:DUR',
                    help='fleet 기동 신호(<판>/man_<mid>)가 보이면 즉시 DUR 초 관제 pause')
    ap.add_argument('--stop-on-maneuver', action='append', default=[], metavar='MID',
                    help='fleet 기동 신호가 보이면 즉시 관제 STOP')
    ap.add_argument('--d14-on-maneuver', action='append', default=[], metavar='MID:MODE:DELAY:COOLDOWN',
                    help='[10-01 D14 재현] fleet 기동 신호 DELAY 초 뒤 관제 새 명령. MODE move = Stop 없는 Move 중 Move, '
                         'stopmove = Stop 직후 Move(ms), stop = Stop → Move. 같은 로봇은 COOLDOWN 초에 한 번 (--route-mode full 에서만)')
    ap.add_argument('--cmd-burst', action='append', default=[], metavar='MID:MODE:EVERY[:FIRST]',
                    help='[10-01] 노선 주행 중이면 EVERY 초마다 관제 새 명령 (MODE move|stopmove|stop), FIRST 초 뒤 시작')
    ap.add_argument('--scenario', default=None, metavar='JSON',
                    help='[09-28 OPS] 로봇별 단계 목록 {"robots": {"1": [{"step": "route", "names": [...]}, ...]}}. '
                         '주면 --route 대신 이것을 실행한다')
    ap.add_argument('--reset-first', action='store_true',
                    help='주행 전에 로봇마다 reset 을 보낸다 (스택은 두고 릴레이만 재기동할 때)')
    ap.add_argument('--phase-map', choices=('field', 'legacy'), default='legacy',
                    help='[10-06 D26-G] 이웃 phase 매핑: field = 현장 DrivingControl 흉내 (READY=3 등), legacy = 10-06 이전 relay')
    ap.add_argument('--abort-phase', type=int, choices=(PH_AUTORECOVERY, PH_ERROR), default=PH_AUTORECOVERY,
                    help='[10-06 D26-G] field 매핑에서 driving_abort 뒤 phase: 10 = AutoRecovery(bUseReroute=1), 14 = ERROR(bUseReroute=0)')
    ap.add_argument('--neighbor-info', choices=('field', 'legacy'), default='legacy',
                    help='[10-06 Q30·Q33] field = AMR 이 올리는 값 그대로 (cross_agent_id·reroute 노드 0, 정지 로봇 경로 없음), legacy = 예전 relay')
    ap.add_argument('--traj-gap', type=int, default=0,
                    help='[10-07 Q35] field 이웃 경로: 0 = 경로 전체 (약 4 m) 를 10점으로 (기본, 실험 통일), N>0 = AMR 코드 표본 path[i·N]')
    ap.add_argument('--resend-delay', type=float, default=2.0,
                    help='[10-06 Q22] abort·시한 실패 뒤 재명령 전 대기 [s] (현장: 1 s 이내)')
    # [10-08 Q60] 사용자: "하네스 reroute를 현장방식으로 변경하면 좋겠어." 기본 relay = 기존 계획 그대로. 새 계획은 field 를 적는다.
    ap.add_argument('--reroute-policy', choices=('relay', 'field'), default='relay',
                    help='[10-08 Q60] abort 뒤 재명령: relay = 예전 (다른 로봇 위치를 본 가장 가까운 우회 waypoint), '
                         'field = 현장 ACS 식 (방향 lane graph Dijkstra, 다른 로봇 안 봄, 같은 최종 goal 무제한, 시나리오 route 도 재전송)')
    ap.add_argument('--lane-graph', choices=('lanes', 'routes'), default='lanes',
                    help='[10-08 Q60] field graph: lanes = 노선 간선 + 같은 차선·같은 방향 노드 잇기 (기본), routes = 노선 간선만')
    ap.add_argument('--lane-edge', action='append', default=[], metavar='A>B[:COST]',
                    help='[10-08 Q60] field graph 에 방향 간선 추가 (여러 번). COST 생략 = 직선 거리')
    ap.add_argument('--reroute-fail-penalty', type=float, default=100.0,
                    help='[10-08 Q60] field: 실패 간선에 그 한 번의 계산에만 더하는 cost [m] (기억 안 함)')
    # [12-03 O11·N19] 현장 관제 PC 프로그램 출발 장치 (시작 노드 빼기·출발 전 제자리 회전). 기본 off = 예전 판과 같은 relay.
    ap.add_argument('--field-start', choices=('off', 'skip', 'rotate', 'both'), default='off',
                    help='[12-03 O11] skip = 시작 노드 0.10 m 안이면 뺌 (현장 관제 PC 코드), rotate = 첫 목표 방향과 45° 이상이면 '
                         '제자리 회전 뒤 노선 (현장 관제 PC 코드), both = 둘 다 (현장과 같음)')
    a = ap.parse_args()
    global FIELD_START
    FIELD_START = a.field_start
    log(f'[FSTART] field start {FIELD_START}'
        + (f' (skip ≤ {FIELD_START_SKIP_M:.2f} m in {FIELD_START_INPOS_M:.2f} m, rotate ≥ {FIELD_START_ROT_DEG:.0f}°)'
           if FIELD_START != 'off' else ' (예전 relay: 시작 노드 그대로, 출발 전 회전 없음)'))
    global REROUTE_POLICY, LANE_GRAPH_MODE, FIELD_FAIL_PENALTY
    REROUTE_POLICY, LANE_GRAPH_MODE, FIELD_FAIL_PENALTY = a.reroute_policy, a.lane_graph, a.reroute_fail_penalty
    try:                                    # [10-08 리뷰 D6] 형식은 로봇·스레드를 만들기 전에 거부한다
        _parse_lane_edges(a.lane_edge)
    except ValueError as e:
        ap.error(str(e))
    log(f'[10-08 Q60] reroute policy {REROUTE_POLICY}'
        + (f' (lane graph {LANE_GRAPH_MODE}, 실패 간선 +{FIELD_FAIL_PENALTY:.0f} m 이번 계산만, 꺾임 +{FIELD_TURN_PENALTY} m, '
           f'다른 로봇 안 봄, 같은 최종 goal 무제한)' if REROUTE_POLICY == 'field' else ' (pick_detour: 다른 로봇 위치를 본 우회 waypoint)'))
    global STUCK_AT_GOAL_SEC, IDLE_ABORT_SEC, FLAG_DIR, PHASE_MAP, ABORT_PHASE, NEIGHBOR_INFO, RESEND_DELAY, TRAJ_GAP
    STUCK_AT_GOAL_SEC = a.stuck_at_goal_sec
    IDLE_ABORT_SEC = a.idle_abort_sec
    PHASE_MAP = a.phase_map
    ABORT_PHASE = a.abort_phase
    log(f'[10-06 D26-G] 이웃 phase 매핑 {PHASE_MAP}' + (f' (abort 뒤 {ABORT_PHASE})' if PHASE_MAP == 'field' else ''))
    NEIGHBOR_INFO, RESEND_DELAY, TRAJ_GAP = a.neighbor_info, a.resend_delay, max(0, a.traj_gap)
    log(f'[10-06 Q30·Q22] 이웃 정보 {NEIGHBOR_INFO}, 재명령 대기 {RESEND_DELAY:.1f} s')

    with open(a.robots) as f:
        cfg = json.load(f)
    robots = [Robot(r, cfg['robot_ip']) for r in cfg['robots']]
    ALL_ROBOTS.extend(robots)
    # [09-23 버그] WAYPOINTS 는 fake_fleet_server 의 **depot_carto 전용 P1~P7** 이 들어 있는 채로 import 된다.
    # --wp 는 여기에 **추가만** 했기 때문에, 다른 지도(net_grid34 등)로 돌려도 P1~P7 이 그대로 남아
    # `pick_detour` 가 그것들을 우회지로 골랐다. grid34 에서 P1~P7 은 **7개 전부 갈 수 없는 자리**다
    # (2개는 지도 밖, 5개는 건물 안). 실측: 한 판에 14~36 회 그리로 보냈고, 받은 로봇은 플래너가
    # 영원히 실패해(static A* "no valid path found" 374회) 40분간 한 발도 못 움직였다.
    # --wp 를 하나라도 주면 그 목록이 **그 판의 전부**다.
    if a.wp:
        WAYPOINTS.clear()
    for spec in a.wp:
        n, x, y, yaw = spec.split(':')
        WAYPOINTS[n] = (float(x), float(y), float(yaw))
        log(f'waypoint 추가 {n} = ({x}, {y}, {yaw}°)')
    if a.wp:
        log(f'waypoint 목록을 --wp 로 교체했다 ({len(WAYPOINTS)}개) — 기본 P1~P7 은 쓰지 않는다')
    routes = {}
    for spec in a.route:
        mid, names = spec.split(':')
        routes[int(mid)] = [n.strip() for n in names.split(',') if n.strip()]
        for n in routes[int(mid)]:
            assert n in WAYPOINTS, n
    scen = None
    if REROUTE_POLICY == 'field':
        # [10-08 리뷰 D6] graph 는 로봇·감시 스레드를 시작하기 전에 만든다 (모르는 --lane-edge 이름은 여기서 FATAL)
        scen = json.load(open(a.scenario))['robots'] if a.scenario else None
        try:
            _build_field_graph(routes, scen, a.lane_edge)
        except ValueError as e:
            log(f'FATAL: {e}')
            return 2
    elif a.lane_edge:
        log('[10-08 Q60] --lane-edge 는 --reroute-policy field 에서만 쓴다 (relay: 무시)')
    # [09-28 OPS] 운영 흉내 옵션
    def _mid(v):
        return 'all' if v == 'all' else int(v)
    FLAG_DIR = os.path.dirname(os.path.abspath(a.robots))
    for spec in a.dwell:
        f = spec.split(':')
        OPS_DWELL[_mid(f[0])] = (float(f[1]), float(f[2]) if len(f) > 2 else 0.0)
    for spec in a.yaw_goal:
        f = spec.split(':')
        OPS_YAW[_mid(f[0])] = float(f[1])
    op_pause_specs = []
    for spec in a.op_pause:
        f = spec.split(':')
        op_pause_specs.append((_mid(f[0]), float(f[1]), float(f[2]), float(f[3]) if len(f) > 3 else 0.0))
    pom = {_mid(s.split(':')[0]): float(s.split(':')[1]) for s in a.pause_on_maneuver}
    som = {_mid(s) for s in a.stop_on_maneuver}
    d14 = {}
    for spec in a.d14_on_maneuver:
        f = spec.split(':')
        assert f[1] in ('move', 'stop', 'stopmove'), spec
        d14[_mid(f[0])] = (f[1], float(f[2]) if len(f) > 2 else 1.0, float(f[3]) if len(f) > 3 else 120.0)
    burst = {}
    for spec in a.cmd_burst:
        f = spec.split(':')
        assert f[1] in ('move', 'stop', 'stopmove'), spec
        burst[_mid(f[0])] = (f[1], float(f[2]), float(f[3]) if len(f) > 3 else 120.0)
    if OPS_DWELL or OPS_YAW or op_pause_specs or pom or som or d14 or burst:
        log(f'[OPS] 설정 dwell={OPS_DWELL} yaw={OPS_YAW} op_pause={op_pause_specs} '
            f'pause_on_maneuver={pom} stop_on_maneuver={sorted(map(str, som))} d14_on_maneuver={d14} cmd_burst={burst} flag_dir={FLAG_DIR}')
        if a.route_mode != 'full':
            log('[OPS] 경고: dwell·yaw 목표는 --route-mode full 에서만 동작한다')
    for r in robots:
        _dock_flag(r, False)          # 지난 판의 도킹 플래그가 남아 있지 않게
    for r in robots:
        r.start()
    log('릴레이 관제 기동: ' + ', '.join(
        f'{r.name}(id {r.mid}, 포트 {r.p_online}~{r.p_stcon})' for r in robots))

    # 모든 로봇의 STATUS + 자세가 잡힐 때까지 기다린다
    t0 = time.time()
    while time.time() - t0 < a.wait_status:
        if all(r.snap()[0] is not None and r.snap()[1] is not None for r in robots):
            break
        time.sleep(0.5)
    for r in robots:
        st, pose, _ = r.snap()
        log(f'  {r.name}: STATUS {"O" if st else "X"}  자세 '
            f'{"(%.2f, %.2f)" % pose[:2] if pose else "X"}  수신 {dict(r.rx_counts)}')
    if not all(r.snap()[0] is not None and r.snap()[1] is not None for r in robots):
        log('FATAL: 어떤 로봇의 STATUS/ONLINE 응답이 없다')
        return 2

    if a.reset_first:
        for r in robots:
            r.send_reset()
        log('reset 전송 (--reset-first)')
        time.sleep(3.0)

    if a.map_yaml:
        import yaml as _yaml
        _y = _yaml.safe_load(open(a.map_yaml))
        global ORIGIN, RESOLUTION
        ORIGIN = (float(_y['origin'][0]), float(_y['origin'][1])); RESOLUTION = float(_y['resolution'])
        log(f'격자 변환 기준: {a.map_yaml} origin {ORIGIN} res {RESOLUTION}')
    relay = Relay(robots, a.neighbor_hz, include_self=not a.no_self)
    log('이웃 목록에 자기 자신 ' + ('포함' if not a.no_self else '제외'))
    threading.Thread(target=relay.run, daemon=True).start()
    log(f'이웃 릴레이 시작 ({a.neighbor_hz} Hz)')

    global NEIGHBOR_RANGE_M, BLOCKED_REPORT_ON, SPLIT_LOOP
    NEIGHBOR_RANGE_M = a.neighbor_range_m
    SPLIT_LOOP = (a.split_loop == 'on')
    BLOCKED_REPORT_ON = not a.no_blocked_report
    stop_evt = threading.Event()
    if a.junction:
        global JUNCTION_APPROACH_M, JUNCTION_CAPACITY
        global FLOW_REQ_RESP_SEC, FLOW_RETRY_LIMIT, FLOW_GRANT_MODE, FLOW_TIMEOUT_MODE
        if a.flow_grant_mode is not None:
            FLOW_GRANT_MODE = a.flow_grant_mode
        if a.flow_timeout_mode is not None:
            FLOW_TIMEOUT_MODE = a.flow_timeout_mode
        if a.acs_timeout_level_sec is not None:
            FLOW_REQ_RESP_SEC = a.acs_timeout_level_sec
        if a.acs_retry_limit is not None:
            FLOW_RETRY_LIMIT = a.acs_retry_limit
        JUNCTION_APPROACH_M = a.junction_approach_m
        global FLOW_TRIGGER
        FLOW_TRIGGER = a.flow_trigger
        JUNCTION_CAPACITY = a.junction_capacity
        for spec in a.junction:
            f = spec.split(':')
            JUNCTIONS.append((f[0], float(f[1]), float(f[2]), float(f[3]), float(f[4])))
        if a.flow_mode == 'field':
            # [09-23 사용자 지시] 현장 FlowControlManager 이식본을 쓴다 (요청→대기→점유→개방, V2V 폴백 포함)
            threading.Thread(target=flow_control_manager, args=(stop_evt,), daemon=True).start()
            threading.Thread(target=acs_area_grant, args=(stop_evt,), daemon=True).start()
            log(f'흐름제어(현장 이식) 시작: 구역 {len(JUNCTIONS)}곳, 접근 {JUNCTION_APPROACH_M} m '
                f'({"경로상 폴리곤까지 거리" if FLOW_TRIGGER == "path" else "사각형 넓힌 영역"}), '
                f'정원 {JUNCTION_CAPACITY}, ACS 요청 응답 대기 {FLOW_REQ_RESP_SEC:.1f}s × {FLOW_RETRY_LIMIT}회 '
                f'= {FLOW_RETRY_LIMIT * FLOW_REQ_RESP_SEC:.0f}s 뒤 {"허가 없이 진입" if FLOW_TIMEOUT_MODE == "enter" else "V2V"}, '
                f'허가 방식 {FLOW_GRANT_MODE}')
        else:
            threading.Thread(target=junction_controller, args=(stop_evt,), daemon=True).start()
            log(f'교차로 관제(예전) 시작: {len(JUNCTIONS)}곳, 접근 {JUNCTION_APPROACH_M} m')
    for r in robots:
        threading.Thread(target=opcmd_watcher, args=(r, stop_evt), daemon=True).start()   # 파일이 없으면 아무것도 안 한다
        for mid, after, dur, every in op_pause_specs:
            if mid in ('all', r.mid):
                threading.Thread(target=op_pause_scheduler, args=(r, after, dur, every, stop_evt), daemon=True).start()
        pm = pom.get(r.mid, pom.get('all'))
        if pm is not None:
            threading.Thread(target=maneuver_watcher, args=(r, 'pause', pm, stop_evt), daemon=True).start()
        if r.mid in som or 'all' in som:
            threading.Thread(target=maneuver_watcher, args=(r, 'stop', 0.0, stop_evt), daemon=True).start()
        dspec = d14.get(r.mid, d14.get('all'))
        if dspec is not None:
            threading.Thread(target=d14_watcher, args=(r, *dspec, stop_evt), daemon=True).start()
        bspec = burst.get(r.mid, burst.get('all'))
        if bspec is not None:
            threading.Thread(target=cmd_burst, args=(r, *bspec, stop_evt), daemon=True).start()
    drivers = []
    if scen is None:
        scen = json.load(open(a.scenario))['robots'] if a.scenario else None
    if scen is not None and not a.no_drive:
        for r in robots:
            if str(r.mid) in scen:
                t = threading.Thread(target=scenario_runner, daemon=True,
                                     args=(r, scen[str(r.mid)], stop_evt, a.start_timeout, a.goal_timeout))
                t.start()
                drivers.append(t)
                log(f'  {r.name} 시나리오: 단계 {len(scen[str(r.mid)])}개 ({a.scenario})')
    elif not a.no_drive:
        for r in robots:
            if r.mid in routes:
                _fn = drive_loop_full if a.route_mode == 'full' else drive_loop
                t = threading.Thread(target=_fn, daemon=True,
                                     args=(r, routes[r.mid], a.loops, a.start_timeout,
                                           a.goal_timeout, stop_evt))
                t.start()
                drivers.append(t)
                log(f'  {r.name} 경로: {routes[r.mid]}')
    try:
        while any(t.is_alive() for t in drivers) or a.no_drive:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        relay.stop = True
        for r in robots:
            r.stop = True
        for r in robots:
            _dock_flag(r, False)
        log('======== 종료 ========')
        for r in robots:
            log(f'  {r.name}: {r.result}  수신 {dict(r.rx_counts)}')
        log(f'  릴레이 전송 {relay.sent} 패킷, 생략 {relay.errors}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
