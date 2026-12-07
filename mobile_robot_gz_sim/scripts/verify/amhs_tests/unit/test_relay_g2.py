#!/usr/bin/env python3
# [10-06 Q30·Q33·Q22] staged relay 의 --neighbor-info field|legacy, --resend-delay 단위 시험 (test_relay_g.py 의 가짜 소켓·status 재사용).
#   field: detect_amr_id·reroute 노드 0, MOVING(3)·MARKING(5) 가 아니면 Traj raw 0 / legacy: 예전과 같음.
import os, struct, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_relay_g as T          # noqa: E402  (import 만으로는 시험이 돌지 않는다 — main 보호 확인)

NEW = T.NEW
RES = []


def check(c, what):
    RES.append(bool(c)); print(('PASS ' if c else 'FAIL ') + what)


def fields(pkt):
    traj = [struct.unpack_from('<HHH', pkt, 19 + k * 6) for k in range(NEW.MAX_TRAJ)]
    rc, rn, det, _mode = struct.unpack_from('<IIHB', pkt, 79)
    return traj, rc, rn, det


NEW.PHASE_MAP = 'field'
r = T.mk_robot(NEW, 1)
o = T.mk_robot(NEW, 2)
NEW.ALL_ROBOTS[:] = [r, o]
seq = r.next_seq(); r.send_move(seq, [(-9.6, 0.4, 0)]); r._move_t -= 5.0
path = [(-10.0 + 0.2 * i, 0.4, 0.0) for i in range(15)]
pose = (-10.0, 0.4, 0.0, 0.0)
NEW.REROUTE_SEG[r.mid] = (7, 8)
orig_det = NEW.detect_amr_id_for
NEW.detect_amr_id_for = lambda q, st, pose: 2          # legacy 가 지어 넣는 값 흉내
try:
    st_mov = T.status(seq=seq, activation=1, driving=1)
    st_obs = T.status(seq=seq, activation=1, driving=1, obstacle=1)
    NEW.NEIGHBOR_INFO = 'legacy'
    tr, rc, rn, det = fields(NEW.neighbor_packet(r, st_obs, pose, path))
    check(det == 2 and (rc, rn) == (7, 8) and tr[0] != (0, 0, 0), 'legacy: detect id·reroute 노드·정지 로봇 경로 그대로 (예전)')
    NEW.NEIGHBOR_INFO = 'field'
    tr, rc, rn, det = fields(NEW.neighbor_packet(r, st_mov, pose, path))
    check(det == 0 and (rc, rn) == (0, 0), 'field: detect_amr_id 0, reroute 노드 0 (AMR 대입 없음)')
    NEW.TRAJ_GAP = 2
    tr, *_ = fields(NEW.neighbor_packet(r, st_mov, pose, path))
    check(sum(1 for t in tr if t != (0, 0, 0)) == 8, 'field gap 2: MOVING(3) 이면 경로 실음 (15점 → gap 2 로 8점, 나머지 0)')
    NEW.TRAJ_GAP = 0
    tr, *_ = fields(NEW.neighbor_packet(r, st_mov, pose, path))
    check(sum(1 for t in tr if t != (0, 0, 0)) == 10, 'field gap 0: 15점 경로 → 10점 고르게 (빈 칸 없음)')
    tr, rc, rn, det = fields(NEW.neighbor_packet(r, st_obs, pose, path))
    check(all(t == (0, 0, 0) for t in tr) and det == 0, 'field: WAIT_OBS(2) 이면 경로 raw 0 (PeriodicRoutine 518-535)')
    r2 = T.mk_robot(NEW, 3); s2 = r2.next_seq(); r2.send_move(s2, [(-9.6, 0.4, 0)]); r2._move_t -= 5.0
    r2.phase(T.status(seq=s2, activation=1, driving=1))
    tr, *_ = fields(NEW.neighbor_packet(r2, T.status(seq=s2, reached=1), pose, path))
    check(all(t == (0, 0, 0) for t in tr), 'field: ARRIVED(4) 이면 경로 raw 0')
finally:
    NEW.detect_amr_id_for = orig_det
    NEW.NEIGHBOR_INFO = 'legacy'
NEW.NEIGHBOR_INFO = 'field'
try:
    longp = [(-10.0 + 0.077 * i, 0.4, 0.0) for i in range(52)]          # 4 m, 0.077 m 간격 (sim relay.log 실측)
    NEW.TRAJ_GAP = 2
    tr, *_ = fields(NEW.neighbor_packet(r, st_mov, pose, longp))
    want = [NEW.grid(longp[2 * i][0], longp[2 * i][1]) for i in range(10)]
    check([t[:2] for t in tr] == want, 'field gap 2: 이웃 경로 = path[0,2,…,18] (앞 약 1.4 m)')
    shortp = longp[:7]
    tr, *_ = fields(NEW.neighbor_packet(r, st_mov, pose, shortp))
    check(sum(1 for t in tr if t != (0, 0, 0)) == 4 and tr[4] == (0, 0, 0), 'field gap 2: 경로가 먼저 끝나면 나머지 칸 0')
    NEW.TRAJ_GAP = 0                                                     # [10-07 Q35] 기본: 경로 전체 4 m
    tr, *_ = fields(NEW.neighbor_packet(r, st_mov, pose, longp))
    want = [NEW.grid(longp[round(i * 51 / 9)][0], longp[round(i * 51 / 9)][1]) for i in range(10)]
    check([t[:2] for t in tr] == want, '[10-08 Q55] field gap 0: 이웃 경로 = 52점을 첫 점·실제 끝점 포함 10점으로 (마지막 점 = 경로 끝)')
    check(tr[9][:2] == NEW.grid(longp[-1][0], longp[-1][1]) and abs(longp[-1][0] - (-10.0)) > 3.9, 'field gap 0: 10번째 점 = 실제 끝 (3.9 m 넘게 앞)')
    tr, *_ = fields(NEW.neighbor_packet(r, st_mov, pose, shortp))
    check(sum(1 for t in tr if t != (0, 0, 0)) == 7 and tr[7] == (0, 0, 0), 'field gap 0: 7점 경로 → 7점 그대로, 나머지 칸 0')
finally:
    NEW.NEIGHBOR_INFO = 'legacy'
check(NEW.RESEND_DELAY == 2.0 and NEW.NEIGHBOR_INFO == 'legacy', '기본값: resend 2.0 s, neighbor-info legacy (기존 계획 불변)')
src0 = open(NEW.__file__, encoding='utf-8').read()
check("'--traj-gap', type=int, default=0" in src0 and 'max(0, a.traj_gap)' in src0, '[Q35] --traj-gap 기본 0 (경로 전체 4 m), 0 허용')
src = open(NEW.__file__, encoding='utf-8').read()
check(src.count('time.sleep(RESEND_DELAY)') == 7 and 'time.sleep(2.0)' not in src.split('def drive_loop_full')[1].split('def ')[0],
      '재명령 대기 7곳 (10-08 field reroute 3곳 추가) 이 RESEND_DELAY 를 쓴다')
print(f'PASS {sum(RES)}  FAIL {len(RES) - sum(RES)}')
sys.exit(0 if all(RES) else 1)
