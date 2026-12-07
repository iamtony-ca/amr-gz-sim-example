#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""다중로봇 조정 경로를 관제 서버 경로로 검증한다.

프로젝트 메모 (비공개) 가 "이 스택의 구별되는 subsystem" 이라고 부르는 부분이다. 롱런은 이 경로를
타지 않는데, moduler30(이번에 현장 트리로 바꾼 것)이 가장 크게 작용하는 곳이기도 하다.

  관제가 이웃 로봇 정보를 AMR_TO_ROS_NEIGHBORDATA(8034) 로 내려보낸다
    -> winros_bridge -> /multi_agent_infos
    -> replan_monitor(path_validator)  : 내 경로 위에 남이 있는지 판정
    -> multi_agent_behavior(fleet_decision) : 대기/재계획 결정 -> /controller_pause_flag
    -> navigation_manager : ros_nav_pause 비트 -> STATUS 로 관제에 회신
    -> amr_bt_nodes / moduler30 : 실제 정지·재계획

확인 항목
  N1. 내 경로 한가운데에 이웃을 세워두면 로봇이 멈춘다
  N2. 그 사이 STATUS 의 pause 또는 obstacle_detected 비트가 선다
      (= 관제가 "왜 멈췄는지"를 상태로 알 수 있다. 서버가 건 pause 와 대비되는 지점)
  N3. 이웃이 사라지면 주행이 재개되고 목표에 도착한다

패킷 (winros_bridge.cpp 의 파싱 순서 그대로, 총 100B):
  machine_id u16 | type_id u8 | grid_x u16 | grid_y u16 | grid_orientation u16
  status u8 | reroute u8 | cur_node u32 | next_node u32
  traj[10] x,y,orientation (u16 x3) = 60B
  reroute_cur_node u32 | reroute_next_node u32 | detect_amr_id u16 | mode u8
  area_id u32 | occupancy u8 | transferring u8 | repath_search u8 | reserved 3B

  grid 는 map_server 지도의 셀 좌표다. winros_bridge 가
    pose.x = origin.x + (grid_x + 0.5) * resolution
  으로 되돌린다. orientation 은 정수 "도" 단위.
"""
import argparse
import math
import os
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import Fleet, MSG_DRIVING_STOP, PORT_GENERAL, log  # noqa: E402

MSG_NEIGHBORDATA = 8034
TYPE_AMR_MANIPULATOR_2P_TRAY = 0x08

res_list = []


def check(name, ok, detail=''):
    res_list.append((name, bool(ok), detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f'   {detail}' if detail else ''))


MODE_AUTO = 0x10                 # winros_bridge: mode == 0x10 ? "auto" : "manual"
STATUS_MOVING = 3                # robot_interfaces/AgentStatus


def neighbor_packet(machine_id, x, y, yaw_deg, origin, resolution,
                    status=STATUS_MOVING, cur_node=0, next_node=0, traj=None):
    gx = int(round((x - origin[0]) / resolution - 0.5))
    gy = int(round((y - origin[1]) / resolution - 0.5))
    b = bytearray(100)
    struct.pack_into('<HBHHHBBII', b, 0,
                     machine_id, TYPE_AMR_MANIPULATOR_2P_TRAY,
                     gx & 0xFFFF, gy & 0xFFFF, int(yaw_deg) % 360,
                     status, 0, cur_node, next_node)
    # traj[10]: (0,0) 이 나오면 브리지가 거기서 끊는다. 실제 관제는 이웃의 예정 경로를
    # 여기에 실어 보낸다. 비워두면 path_validator 의 튜브 검사가 아예 성립하지 않는다.
    if traj:
        for i, (tx, ty, tth) in enumerate(traj[:10]):
            tgx = int(round((tx - origin[0]) / resolution - 0.5))
            tgy = int(round((ty - origin[1]) / resolution - 0.5))
            struct.pack_into('<HHH', b, 19 + i * 6,
                             tgx & 0xFFFF, tgy & 0xFFFF, int(tth) % 360)
    struct.pack_into('<IIHB', b, 79, 0, 0, 0, MODE_AUTO)
    struct.pack_into('<IBBB', b, 90, 0, 0, 0, 0)      # area_id, occupancy, transferring, repath
    return bytes(b), gx, gy


class Injector(threading.Thread):
    def __init__(self, fl, pkt, hz=10.0):
        super().__init__(daemon=True)
        self.fl = fl
        self.pkt = pkt
        self.hz = hz
        self.stop = False
        self.sent = 0

    def run(self):
        period = 1.0 / self.hz
        while not self.stop:
            try:
                self.fl.send(PORT_GENERAL, MSG_NEIGHBORDATA, self.pkt)
                self.sent += 1
            except OSError:
                pass
            time.sleep(period)


def wait_for(fl, pred, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        s = fl.snap()
        if s is not None and pred(s):
            return True
        time.sleep(0.05)
    return False


def observe(fl, seconds):
    d0 = d1 = None
    f = {'pause': 0, 'obstacle': 0, 'driving': 0, 'abnormal': 0, 'recovery': 0, 'n': 0}
    last = None
    t0 = time.time()
    while time.time() - t0 < seconds:
        s = fl.snap()
        if s is not None and s.stamp != last:
            last = s.stamp
            if d0 is None:
                d0 = s.dist
            d1 = s.dist
            f['n'] += 1
            f['pause'] += int(s.pause)
            f['obstacle'] += int(s.obstacle)
            f['driving'] += int(s.driving)
            f['abnormal'] += int(s.abnormal)
            f['recovery'] += int(s.recovery)
        time.sleep(0.02)
    moved = (d0 - d1) if (d0 is not None and d1 is not None) else 0.0
    return moved, f


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', nargs=2, type=float, default=[-8.0, 0.0])
    ap.add_argument('--home', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--neighbor', nargs=2, type=float, default=[-4.0, 0.0])
    ap.add_argument('--neighbor-id', type=int, default=1)
    ap.add_argument('--switch-to-id', type=int, default=0,
                    help='S5: 막힌 뒤 같은 자리에서 이웃 ID 를 이 값으로 바꾼다 '
                         '(충돌 끊김 없이 잠금 대상만 교체). 0 이면 안 바꿈')
    ap.add_argument('--switch-after', type=float, default=10.0,
                    help='S5: 주입 후 몇 초에 ID 를 바꿀지')
    ap.add_argument('--neighbor-status', type=int, default=STATUS_MOVING,
                    help='이웃의 AgentStatus.phase (3=MOVING, 8=LOADING, 14=ERROR). '
                         'B-4 격하 판정 검증용')
    ap.add_argument('--origin', nargs=2, type=float,
                    default=[-13.314467, -8.237445])
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--hold', type=float, default=40.0)
    args = ap.parse_args()

    fl = Fleet()
    fl.start()
    if not wait_for(fl, lambda s: True, 30.0):
        print('FATAL: STATUS 수신 실패')
        return 2

    for _ in range(3):
        fl.send_u8(MSG_DRIVING_STOP, 250)
        time.sleep(0.6)
    time.sleep(4.0)
    log('기존 goal 정리 완료')

    # 홈 복귀 (경로를 예측 가능하게)
    fl.send_move(120, [(*args.home, 0.0)])
    wait_for(fl, lambda s: s.seq == 120 and s.reached, 180.0)
    time.sleep(2.0)

    print('\n=== N1/N2. 경로 위 이웃 로봇 ===')
    fl.send_move(121, [(*args.goal, 180.0)])
    if not wait_for(fl, lambda s: s.seq == 121 and s.driving and s.dist > 4.0, 60.0):
        check('주행 시작', False)
        return 1
    check('주행 시작', True)
    time.sleep(3.0)
    base_moved, _ = observe(fl, 4.0)
    log(f'  기준: 4초간 {base_moved:.2f} m 진행')

    # 이웃은 우리 진행 방향 정면에 마주 서 있고, 우리 쪽으로 오는 짧은 경로를 갖고 있다.
    nx, ny = args.neighbor
    traj = [(nx + 0.3 * k, ny, 0) for k in range(6)]
    pkt, gx, gy = neighbor_packet(args.neighbor_id, nx, ny,
                                  0, args.origin, args.resolution, traj=traj,
                                  status=args.neighbor_status)
    inj = Injector(fl, pkt, hz=10.0)
    inj.start()
    log(f'  이웃 로봇 주입 시작: id={args.neighbor_id} '
        f'world=({args.neighbor[0]}, {args.neighbor[1]}) grid=({gx}, {gy}) '
        f'status={args.neighbor_status}')

    time.sleep(6.0)

    if args.switch_to_id:
        # [S5] 막힌 것을 확인한 뒤, 같은 자리에서 ID 만 교체한다.
        # 충돌이 끊기지 않으므로 fleet_decision 의 Early Exit 는 성립하지 않고,
        # 오직 '잠금 대상 변경' 재평가만이 대기 시간을 줄일 수 있다.
        blocked = wait_for(fl, lambda s: s.pause or s.obstacle, 30.0)
        log(f'  차단 확인: {"예" if blocked else "아니오"}')
        if not blocked:
            inj.stop = True
            print('\n  [SKIP] 이웃이 경로를 막지 못했다. 판정 불가')
            fl.stop = True
            return 2
        time.sleep(args.switch_after)
        pkt2, _, _ = neighbor_packet(args.switch_to_id, nx, ny, 0,
                                     args.origin, args.resolution, traj=traj,
                                     status=args.neighbor_status)
        inj.pkt = pkt2
        t_sw = time.time()
        log(f'  [S5] 대상 전환 {args.neighbor_id} -> {args.switch_to_id} (끊김 없음)')
        released = wait_for(fl, lambda s: not s.pause, 120.0)
        dt = time.time() - t_sw
        inj.stop = True
        print()
        print('=' * 62)
        if released:
            print(f'  전환 후 {dt:.1f}s 에 pause 해제')
            print(f'    재평가했다면  : ~3.5s (2초 대기 + 1.5초 안정화)')
            print(f'    묵은 결정이라면: 잠금 시점부터 150s')
            ok = dt < 30.0
        else:
            print(f'  120초 안에 해제되지 않음')
            ok = False
        print(f'  [{"OK" if ok else "NG"}] 대상 변경이 재평가되었다')
        print('=' * 62)
        fl.send_u8(MSG_DRIVING_STOP, 121)
        time.sleep(3.0)
        fl.send_move(122, [(*args.home, 0.0)])
        wait_for(fl, lambda s: s.seq == 122 and s.reached, 240.0)
        fl.stop = True
        return 0 if ok else 1

    moved, f = observe(fl, args.hold)
    inj.stop = True
    log(f'  이웃 패킷 {inj.sent}개 전송, 주입 중단')

    check('N1: 경로 위 이웃 때문에 전진이 멈춤', abs(moved) < 0.30,
          f'{moved:.3f} m (기준 4초 {base_moved:.2f} m)')
    check('N2: 멈춘 이유가 상태에 표시됨 (pause 또는 obstacle)',
          f['pause'] > f['n'] * 0.3 or f['obstacle'] > f['n'] * 0.3,
          f'pause {f["pause"]}/{f["n"]}, obstacle {f["obstacle"]}/{f["n"]}, '
          f'driving {f["driving"]}/{f["n"]}, recovery {f["recovery"]}/{f["n"]}')

    print('\n=== N3. 이웃 제거 후 재개 ===')
    time.sleep(8.0)
    moved2, f2 = observe(fl, 10.0)
    check('N3: 이웃이 사라지면 전진 재개', moved2 > 0.3,
          f'{moved2:.3f} m (driving {f2["driving"]}/{f2["n"]})')
    check('N3: 목표 도착',
          wait_for(fl, lambda s: s.seq == 121 and s.reached, 240.0))

    fl.send_u8(MSG_DRIVING_STOP, 121)
    time.sleep(3.0)
    fl.send_move(122, [(*args.home, 0.0)])
    wait_for(fl, lambda s: s.seq == 122 and s.reached, 240.0)

    fl.stop = True
    nf = sum(1 for _, ok, _ in res_list if not ok)
    print('\n' + '=' * 60)
    print(f'다중로봇 조정 (관제 경로): {len(res_list)-nf}/{len(res_list)} 통과')
    return 1 if nf else 0


if __name__ == '__main__':
    sys.exit(main())
