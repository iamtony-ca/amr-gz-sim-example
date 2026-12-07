"""navigation_manager 변경점(재라우팅 수용 / 내부 stop 의 seq 보존) 검증.

모든 판정은 관제 서버가 실제로 읽는 STATUS 비트로 한다.
내부 /stop_command 주입은 ROS 쪽 보조 프로세스(nm_probe_ros.py)가 트리거 파일로 받아 수행한다.
"""
import sys, time, os
# [경로] 워크스페이스 이름이 바뀌어도 따라가도록 자기 파일 위치에서 구한다.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import (Fleet, WAYPOINTS, MSG_DRIVING_STOP,
                               MSG_DRIVING_PAUSE, MSG_DRIVING_RESUME)

B = os.environ.get('NM_SCRATCH', '/tmp/') 
TRIG = B + 'nm_trigger'
FAR, NEAR = 'P3', 'P2'

fl = Fleet(); fl.start()
t0 = time.time()
while time.time() - t0 < 30 and fl.snap() is None:
    time.sleep(0.2)
if fl.snap() is None:
    print('FATAL: STATUS 없음'); sys.exit(2)

results = []
def check(name, ok, detail):
    results.append((name, ok, detail))
    print(f'  [{"PASS" if ok else "FAIL"}] {name}')
    print(f'         {detail}')

_home_seq = [200]

def idle(sec=6.0):
    if os.path.exists(TRIG): os.remove(TRIG)
    fl.send_u8(MSG_DRIVING_STOP, 0)
    time.sleep(sec)

def home(limit=90):
    """P1 로 복귀시켜 매 시험이 같은 지점에서 시작하게 한다.

    [주의] 이게 없으면 로봇 위치가 시험 간에 이어져, 목표까지 거리가 2 m 미만이 되어
    'driving and dist > need' 조건이 영영 성립하지 않는다(3번 시험이 그렇게 실패했다).
    """
    idle()
    _home_seq[0] = 200 if _home_seq[0] >= 249 else _home_seq[0] + 1
    fl.send_move(_home_seq[0], [WAYPOINTS['P1']])
    t = time.time()
    while time.time() - t < limit:
        s = fl.snap()
        if s and s.seq == _home_seq[0] and s.reached:
            idle()
            return True
        time.sleep(0.2)
    idle()
    return False

def start_drive(seq, wp=FAR, need=2.0, limit=45):
    """주행이 '이번 seq 로' 시작된 것을 확인하고 돌아온다.

    [주의] driving/dist 만 보면 직전 시험의 오래된 STATUS 스냅샷에 걸린다.
    STATUS 는 관제가 요청해야 갱신되므로 seq 일치까지 확인해야 한다.
    (이걸 빼먹어 3번 시험이 간헐적으로 엉뚱한 시점에 stop 을 쏘고 실패했다)
    """
    fl.send_move(seq, [WAYPOINTS[wp]])
    t = time.time()
    while time.time() - t < limit:
        s = fl.snap()
        if s and s.seq == seq and s.driving and s.dist > need:
            return s
        time.sleep(0.2)
    return None

def watch(sec, stop_when=None):
    """sec 동안 STATUS 를 모아 반환."""
    rows = []; t = time.time()
    while time.time() - t < sec:
        s = fl.snap()
        if s:
            rows.append(s)
            if stop_when and stop_when(s):
                break
        time.sleep(0.2)
    return rows

print('\n===== 1. 기본 주행 (겹침 없음) =====')
home()
s = start_drive(11)
if s is None:
    check('기본 주행', False, '주행 시작 실패')
else:
    rows = watch(60, stop_when=lambda x: x.reached)
    last = rows[-1]
    check('기본 주행 후 도착', last.reached and last.seq == 11 and not last.abort,
          f'seq={last.seq} reached={last.reached} abort={last.abort}')

print('\n===== 2. 관제 STOP (/main_stop_command) =====')
home()
s = start_drive(22)
fl.send_u8(MSG_DRIVING_STOP, 22)
time.sleep(5)
s = fl.snap()
check('관제 STOP: seq 유지 + abort 없음', s.seq == 22 and not s.abort and not s.driving,
      f'seq={s.seq} (보낸 값 22) abort={s.abort} driving={s.driving}')

print('\n===== 3. 내부 stop_command (BT/fleet_decision) =====')
home()
s = start_drive(33)
if s is None:
    check('내부 stop 준비', False, '주행 시작 확인 실패')
open(TRIG, 'w').write('2')          # BT 의 405 에스컬레이션과 동일한 값
time.sleep(6)
s = fl.snap()
check('내부 stop: 관제 seq 보존', s.seq == 33,
      f'seq={s.seq} (보낸 값 33, 내부 정지 값은 2)')
check('내부 stop: 실패로 보고', s.abort and not s.driving,
      f'abort={s.abort} driving={s.driving}')

print('\n===== 4. 주행 중 재라우팅 1회 =====')
home()
s = start_drive(44)
fl.send_move(55, [WAYPOINTS[NEAR]])
rows = watch(30, stop_when=lambda x: x.seq == 55 and x.driving)
last = rows[-1]
saw_abort = any(r.abort for r in rows)
check('재라우팅: 새 명령이 실행됨', last.seq == 55 and last.driving,
      f'seq={last.seq} driving={last.driving}')
check('재라우팅: abort 안 올라감', not saw_abort,
      f'구간 내 abort 발생 {sum(1 for r in rows if r.abort)}회')

print('\n===== 5. 연속 재라우팅 3회 =====')
home()
s = start_drive(61)
seqs = [62, 63, 64]
for q in seqs:
    fl.send_move(q, [WAYPOINTS[FAR if q % 2 == 0 else NEAR]])
    time.sleep(2.5)
rows = watch(25, stop_when=lambda x: x.seq == 64 and x.driving)
last = rows[-1]
check('연속 재라우팅: 마지막 명령이 살아남음', last.seq == 64,
      f'seq={last.seq} driving={last.driving} (기대 64)')

print('\n===== 6. 정지 진행 중 재라우팅 (nav_stop_complete 회귀) =====')
home()
s = start_drive(71)
open(TRIG, 'w').write('1')          # fleet_decision 이 쏘는 값
time.sleep(0.15)                    # 취소가 끝나기 전에
fl.send_move(72, [WAYPOINTS[NEAR]])
rows = watch(25)
last = rows[-1]
check('정지+재라우팅 후에도 노드가 살아 응답', last is not None,
      f'seq={last.seq} driving={last.driving} abort={last.abort}')

print('\n===== 7. pause / resume 회귀 =====')
home()
s = start_drive(81)
d0 = fl.snap().dist
fl.send_u8(MSG_DRIVING_PAUSE, 81)
time.sleep(6)
d1 = fl.snap().dist
fl.send_u8(MSG_DRIVING_RESUME, 81)
time.sleep(6)
d2 = fl.snap().dist
check('pause 로 전진 정지', abs(d1 - d0) < 0.30, f'pause 6초간 전진 {abs(d1-d0):.3f} m')
check('resume 으로 재개', (d1 - d2) > 0.30, f'resume 6초간 전진 {d1-d2:.3f} m')

print('\n===== 8. reset 회귀 (이전 수정 유지) =====')
home()
s = start_drive(91)
fl.send_reset()
rows = watch(6)
driving_ticks = sum(1 for r in rows if r.driving)
check('주행 중 reset: driving 유지', driving_ticks == len(rows) and len(rows) > 5,
      f'{driving_ticks}/{len(rows)} tick 에서 driving=True')
idle()

print('\n' + '=' * 60)
ok = sum(1 for _, o, _ in results if o)
print(f'  결과: {ok}/{len(results)} 통과')
for n, o, d in results:
    if not o:
        print(f'    FAIL {n}: {d}')
sys.exit(0 if ok == len(results) else 1)
