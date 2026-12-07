#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-28 L3 S12] fleet 기동 중 관제 pause / STOP / 도킹 → 즉시 회수 시험 구동기.

relay 시나리오(op_l3_C.json)가 마지막 목표에 상자를 두어 로봇을 fleet 자체 pause(PAUSED, 양보 계열만 허용)로 만든다.
이 구동기는 그 창마다 시험 후진(/fleet_decision/test_retreat, test_hooks_enable 설정 필요)을 걸고,
기동이 실제로 돌기 시작하면 2 s 뒤 관제 명령을 **relay 경로로** 보낸다 (<판>/opcmd_<mid> 파일 → relay → winros_bridge):
    pause  : 관제 pause 15 s → fleet 이 BackUp/곡선 후진을 즉시 거둬야 한다
    dock   : 도킹 플래그 5 s (<판>/dock_<mid>) → 거둬야 한다
    stop   : 관제 STOP → CANCELED → 거둬야 한다 (창이 끝난다)
판정은 op_check.py(기동 회수 항목)와 이 구동기의 기록(<판>/s12_driver.jsonl)으로 한다.

    ROS_DOMAIN_ID=43 python3 s12_driver.py --dir <판 폴더> --mid 1
"""
import argparse
import json
import os
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from std_msgs.msg import Bool, String

# 창 하나에서 차례로 할 시험. stop 은 창을 끝내므로 마지막.
PLAN = [
    [('backup', 'pause'), ('backup', 'dock'), ('yield', 'pause'), ('backup', 'stop')],
    [('backup', 'pause'), ('yield', 'dock'), ('backup', 'dock'), ('yield', 'stop')],
    [('yield', 'pause'), ('backup', 'pause'), ('backup', 'dock'), ('backup', 'stop')],
]


class Driver:
    def __init__(self, node, d, mid):
        self.n, self.d, self.mid = node, d, mid
        self.status = None
        self.status_since = time.time()
        self.fleet_pause = False
        self.nav_pause = False
        self.decision = []
        self.beh = {}             # goal -> status
        self.beh_exec_t = None
        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/robot_status', self._st, 10)
        node.create_subscription(Bool, '/controller_pause_flag', lambda m: setattr(self, 'fleet_pause', m.data), latched)
        node.create_subscription(Bool, '/nav_pause_flag', lambda m: setattr(self, 'nav_pause', m.data), latched)
        node.create_subscription(String, '/decision_state', lambda m: self.decision.append((time.time(), m.data)), 10)
        for act in ('backup', 'drive_on_heading'):
            node.create_subscription(GoalStatusArray, f'/{act}/_action/status', self._act, latched)
        self.pub = node.create_publisher(String, '/fleet_decision/test_retreat', 10)
        self.log = open(os.path.join(d, 's12_driver.jsonl'), 'a')

    def _st(self, m):
        if m.data != self.status:
            self.status, self.status_since = m.data, time.time()

    def _act(self, m):
        for s in m.status_list:
            g = bytes(s.goal_info.goal_id.uuid).hex()[:8]
            if self.beh.get(g) != s.status:
                self.beh[g] = s.status
                if s.status == 2:
                    self.beh_exec_t = time.time()

    def w(self, **kw):
        kw['t'] = time.time()
        self.log.write(json.dumps(kw, ensure_ascii=False) + '\n')
        self.log.flush()
        print(json.dumps(kw, ensure_ascii=False), flush=True)

    def spin(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self.n, timeout_sec=0.05)

    # [09-28 op_l3_C 재시도] 마지막 목표 상자에서는 fleet 이 잡는 동안 status 가 PAUSED 가 아니라 RECOVERY_RUNNING/SUCCESS
    # ("Recovery held by fleet", 약 3 s 마다 번갈아)로 머문다. OP 규칙상 RECOVERY_* 도 양보 계열 허용 상태라 창으로 본다.
    WINDOW_STATUS = ('PAUSED', 'RECOVERY_RUNNING', 'RECOVERY_SUCCESS')

    def window_open(self):
        return self.status in self.WINDOW_STATUS and self.fleet_pause and not self.nav_pause

    def window_age(self):
        """창 조건이 끊김 없이 이어진 시간 (status 가 창 안에서 바뀌어도 이어서 센다)."""
        now = time.time()
        if not self.window_open():
            self._win_since = None
            return 0.0
        if getattr(self, '_win_since', None) is None:
            self._win_since = now
        return now - self._win_since

    def opcmd(self, text):
        f = os.path.join(self.d, f'opcmd_{self.mid}')
        tmp = f + '.tmp'
        with open(tmp, 'w') as fh:
            fh.write(text + '\n')
        os.rename(tmp, f)

    def trial(self, kind, cmd):
        """시험 후진 하나 + 관제 명령. 기동이 시작되지 않으면 skip 으로 남긴다."""
        self.beh_exec_t = None
        n_dec = len(self.decision)
        req = {'kind': 'backup', 'dist': 1.0, 'speed': 0.1} if kind == 'backup' else {'kind': 'yield', 'dist': 0.8}
        self.pub.publish(String(data=json.dumps(req)))
        t_req = time.time()
        # 기동 시작 확인: backup 은 behavior goal EXECUTING, yield 는 decision_state RETREAT 공지
        started = None
        while time.time() - t_req < 6.0:
            self.spin(0.1)
            if kind == 'backup' and self.beh_exec_t is not None:
                started = self.beh_exec_t
                break
            if kind == 'yield' and any('[V2 yield] RETREAT' in v for _, v in self.decision[n_dec:]):
                started = next(t for t, v in self.decision[n_dec:] if '[V2 yield] RETREAT' in v)
                break
        if started is None:
            self.w(ev='trial_skip', kind=kind, cmd=cmd, why='기동 시작 안 보임', status=self.status,
                   decision=[v for _, v in self.decision[n_dec:]][-3:])
            return False
        self.spin(max(0.0, started + 2.0 - time.time()))
        t_cmd = time.time()
        if cmd == 'pause':
            self.opcmd('pause 15')
        elif cmd == 'stop':
            self.opcmd('stop')
        elif cmd == 'dock':
            open(os.path.join(self.d, f'dock_{self.mid}'), 'w').write('s12\n')
        self.w(ev='trial', kind=kind, cmd=cmd, t_req=t_req, t_started=started, t_cmd=t_cmd)
        self.spin(5.0)
        if cmd == 'dock':
            try:
                os.remove(os.path.join(self.d, f'dock_{self.mid}'))
            except OSError:
                pass
        revoked = [v for t, v in self.decision if t >= t_cmd and '[OP] maneuver revoked' in v]
        self.w(ev='trial_after', kind=kind, cmd=cmd, revoked=revoked[:1], status=self.status)
        if cmd == 'pause':
            self.spin(12.0)            # pause 15 s 가 끝날 때까지
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--mid', type=int, default=1)
    ap.add_argument('--timeout', type=float, default=2400)
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('s12_driver')
    dr = Driver(node, a.dir, a.mid)
    t_end = time.time() + a.timeout
    dr.w(ev='start', plan=PLAN)
    for wi, window in enumerate(PLAN):
        # 창을 기다린다: fleet 자체 pause 가 3 s 이상
        while time.time() < t_end:
            dr.spin(0.2)
            if dr.window_age() > 3.0:
                break
        dr.w(ev='window', idx=wi, status=dr.status)
        for kind, cmd in window:
            if not dr.window_open():
                dr.w(ev='window_closed', idx=wi, before=(kind, cmd), status=dr.status)
                break
            dr.trial(kind, cmd)
            dr.spin(3.0)
    dr.w(ev='done')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
