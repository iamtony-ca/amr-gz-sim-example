#!/usr/bin/env python3
# [10-07 Q32] relay --phase-map field 의 관제 STOP·pause·resume 현장 맞춤 단위 시험 (Q32_OPERATOR_STOP_PHASE_1007.md "sim relay 에 맞출 것").
#   Q32-1 관제 STOP → phase 4 (다음 move 까지), abort·reroute Stop (op=False) 은 10 유지
#   Q32-2 관제 resume 은 obstacle·pause 비트가 꺼질 때까지 8018 을 미룬다
#   Q32-3 관제 pause: 이미 15 (fleet pause) 면 무시, 17 중이면 흐름제어 허가 때 함께 풀림
#   Q32-4 READY (Nav2 수락 전) 관제 pause 는 수락 뒤 8017
#   legacy 모드는 예전과 같다. NEW = live relay, OLD = 백업 bk261007b (Q32 전).
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import os, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_relay_g as T          # noqa: E402

NEW = T.NEW
OLDQ = T.load(_SP.SIM_RUNS + '/fleet_relay_server.py.bk261007b', 'relay_preq32')
RES = []


def check(c, what):
    RES.append(bool(c)); print(('PASS ' if c else 'FAIL ') + what)


def rec(r):
    """보낸 메시지 id 기록."""
    r.sent_ids = []
    orig = r.send

    def send(port, mid, args=b''):
        r.sent_ids.append(mid)
        return orig(port, mid, args)
    r.send = send
    return r


def setup(mod, mode='field', mid=1):
    mod.PHASE_MAP, mod.ABORT_PHASE = mode, mod.PH_AUTORECOVERY
    mod.OP_HOLD.clear(); mod.FLOW_STATE.clear(); mod.JC_PAUSED.clear() if hasattr(mod.JC_PAUSED, 'clear') else None
    mod.LOG_QUIET = True if hasattr(mod, 'LOG_QUIET') else None
    r = rec(T.mk_robot(mod, mid))
    seq = r.next_seq(); r.send_move(seq, [(-9.6, 0.4, 0)]); r._move_t -= 5.0
    return r, seq


def accept(r, seq, **kw):
    st = T.status(seq=seq, activation=1, driving=1, **kw)
    r.status = st
    return r.phase(st)


M = NEW
PAUSE, RESUME, STOP = M.MSG_DRIVING_PAUSE, M.MSG_DRIVING_RESUME, M.MSG_DRIVING_STOP

# Q32-1
r, seq = setup(M)
check(accept(r, seq) == M.PH_MOVING, 'Q32-1 준비: 주행 중 3')
r.send_stop(r.cur_seq())
st = T.status(seq=seq)
check(r.phase(st) == M.PH_ARRIVED and r.phase(T.status(seq=seq, pause=1)) == M.PH_ARRIVED,
      'Q32-1 관제 STOP 뒤 4 (pause 비트가 켜져도 4, 예전 legacy 매핑은 15)')
r2 = rec(T.mk_robot(OLDQ, 1)); OLDQ.PHASE_MAP = 'field'; OLDQ.OP_HOLD.clear(); OLDQ.FLOW_STATE.clear()
s2 = r2.next_seq(); r2.send_move(s2, [(-9.6, 0.4, 0)]); r2._move_t -= 5.0; accept(r2, s2); r2.send_stop(r2.cur_seq())
check(r2.phase(T.status(seq=s2, pause=1)) == M.PH_PAUSE, 'Q32-1 (수정 전 확인) 예전은 STOP 뒤 legacy 매핑 → pause 비트면 15')
seq2 = r.next_seq(); r.send_move(seq2, [(-9.0, 0.4, 0)])
check(r.phase(T.status(seq=seq)) == M.PH_MOVING, 'Q32-1 다음 move → 4 래치 풀림 (READY 3)')
r, seq = setup(M)
accept(r, seq)
check(r.phase(T.status(seq=seq, activation=1, driving=1, abort=1)) == M.PH_AUTORECOVERY, 'Q32-1 준비: abort → 10')
r.send_stop(r.cur_seq(), op=False)
check(r.phase(T.status(seq=seq)) == M.PH_AUTORECOVERY and not r._op_stopped, 'Q32-1 reroute Stop (op=False) → 10 유지, 4 아님')
src = open(M.__file__, encoding='utf-8').read()
check(src.count('send_stop(robot.cur_seq(), op=False)') == 3, 'Q32-1 abort·reroute 세 곳만 op=False (10-08 scenario field 재전송 추가, 관제 STOP 다섯 곳은 기본 op=True)')

# Q32-3 이미 15 면 무시
r, seq = setup(M)
accept(r, seq, pause=1)
stop_evt = threading.Event()
M.op_pause(r, 0.3, 'test', stop_evt)
check(PAUSE not in r.sent_ids and RESUME not in r.sent_ids and r.mid not in M.OP_HOLD, 'Q32-3 fleet pause (15) 중 관제 pause → 무시 (8017·8018 없음)')

# Q32-3 17 중: 흐름제어 허가 resume 이 관제 pause 도 함께 푼다
r, seq = setup(M)
accept(r, seq)
M.FLOW_STATE[r.mid] = {'state': 'WAITING', 'paused': True}
check(r.phase(r.status) == M.PH_WAIT_FLOW, 'Q32-3 준비: 흐름제어 대기 17')
th = threading.Thread(target=M.op_pause, args=(r, 1.5, 'test', stop_evt)); th.start(); time.sleep(0.3)
check(r.mid in M.OP_HOLD and r._op_pause_in_flow and r.phase(r.status) == M.PH_WAIT_FLOW, 'Q32-3 17 중 관제 pause → OP_HOLD, phase 17 유지')
n0 = r.sent_ids.count(RESUME)
M.FLOW_STATE[r.mid] = {'state': 'INIT', 'paused': False}
r.send_resume(r.cur_seq())                  # 흐름제어 허가 (op=False)
check(r.sent_ids.count(RESUME) == n0 + 1 and r.mid not in M.OP_HOLD, 'Q32-3 흐름제어 허가 → 관제 pause 도 풀리고 resume 송신 (현장 DrivingPauseReset)')
th.join()
check(r.sent_ids.count(RESUME) == n0 + 1, 'Q32-3 관제 pause 시간이 끝나도 resume 을 또 보내지 않음 (이미 풀림)')
# 3 에서 걸린 관제 pause 는 흐름제어 resume 에 안 풀린다 (예전 그대로)
r, seq = setup(M)
accept(r, seq)
th = threading.Thread(target=M.op_pause, args=(r, 0.8, 'test', stop_evt)); th.start(); time.sleep(0.2)
n0 = r.sent_ids.count(RESUME)
r.send_resume(r.cur_seq())
check(r.sent_ids.count(RESUME) == n0 and r.mid in M.OP_HOLD and r.phase(r.status) == M.PH_PAUSE,
      'Q32-3 3 에서 건 관제 pause: 흐름제어 resume 무시, phase 15')
time.sleep(0.9); th.join()

# Q32-2 resume 미룸
r, seq = setup(M)
accept(r, seq)
th = threading.Thread(target=M.op_pause, args=(r, 0.3, 'test', stop_evt)); th.start(); time.sleep(0.1)
r.status = T.status(seq=seq, activation=1, driving=1, pause=1)          # fleet pause 비트 켜짐
time.sleep(0.6)
check(RESUME not in r.sent_ids and r.mid not in M.OP_HOLD and r.phase(r.status) == M.PH_PAUSE,
      'Q32-2 관제 pause 시간 끝 + pause 비트 켜짐 → 8018 보류 (DrivingPause 는 꺼짐 → 비트 따라 15)')
r.status = T.status(seq=seq, activation=1, driving=1, obstacle=1, pause=0)
time.sleep(0.3)
check(RESUME not in r.sent_ids and r.phase(r.status) == M.PH_WAIT_OBS, 'Q32-2 obstacle 비트만 남음 → 계속 보류, phase 2')
r.status = T.status(seq=seq, activation=1, driving=1)
time.sleep(0.3); th.join(timeout=2)
check(r.sent_ids.count(RESUME) == 1 and not th.is_alive(), 'Q32-2 두 비트 꺼짐 → 8018 1회')
# STOP 이 오면 미룬 resume 을 버린다
r, seq = setup(M)
accept(r, seq)
th = threading.Thread(target=M.op_pause, args=(r, 0.2, 'test', stop_evt)); th.start(); time.sleep(0.1)
r.status = T.status(seq=seq, activation=1, driving=1, pause=1)
time.sleep(0.3); r.send_stop(r.cur_seq()); time.sleep(0.3); th.join(timeout=2)
check(RESUME not in r.sent_ids and not th.is_alive(), 'Q32-2 보류 중 관제 STOP → resume 안 보내고 끝')

# Q32-4 READY: 수락 뒤 8017
r, seq = setup(M)
r.status = T.status(seq=0)                    # READY: Nav2 수락 전 (seq 아직 옛 값)
check(r.phase(r.status) == M.PH_MOVING, 'Q32-4 준비: READY → 3')
th = threading.Thread(target=M.op_pause, args=(r, 1.5, 'test', stop_evt)); th.start(); time.sleep(0.4)
check(PAUSE not in r.sent_ids and r.mid in M.OP_HOLD and r.phase(r.status) == M.PH_MOVING,
      'Q32-4 READY 중 관제 pause → 8017 아직 안 보냄, phase 3 (DC 957)')
r.status = T.status(seq=seq, activation=1, driving=1)
time.sleep(0.4)
check(r.sent_ids.count(PAUSE) == 1 and r.phase(r.status) == M.PH_PAUSE, 'Q32-4 Nav2 수락 → 8017 1회, phase 15')
th.join(timeout=3)
check(r.sent_ids.count(RESUME) == 1, 'Q32-4 시간 끝 → 비트 꺼짐이라 8018 1회')
r, seq = setup(M)
r.status = T.status(seq=0)
M.op_pause(r, 0.4, 'test', stop_evt)
check(PAUSE not in r.sent_ids and RESUME in r.sent_ids, 'Q32-4 끝까지 수락 안 됨 → 8017 없음, 끝에 resume (DrivingPause 해제와 같음)')

# legacy 는 예전과 같다
for mod in (M, OLDQ):
    r, seq = setup(mod, 'legacy')
    accept(r, seq, pause=1)
    mod.op_pause(r, 0.2, 'test', stop_evt)
    r.send_stop(r.cur_seq())
    mod._legacy_sig = (list(r.sent_ids), r.phase(T.status(seq=seq, pause=1)))
check(M._legacy_sig == OLDQ._legacy_sig, f'legacy: 15 중 관제 pause → 8017·8018 그대로 보냄, STOP 뒤 매핑 — 예전과 같다 {M._legacy_sig}')
M.PHASE_MAP = 'legacy'; M.OP_HOLD.clear(); M.FLOW_STATE.clear()
print(f'PASS {sum(RES)}  FAIL {len(RES) - sum(RES)}')
sys.exit(0 if all(RES) else 1)
