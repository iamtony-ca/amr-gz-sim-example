"""무작위 혼합 부하. 상태가 고착되거나 관제 시야가 어긋나는지 불변식으로 감시한다."""
import sys, time, os, random, subprocess
# [경로] 워크스페이스 이름이 바뀌어도 따라가도록 자기 파일 위치에서 구한다.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import (Fleet, WAYPOINTS, MSG_DRIVING_STOP,
                               MSG_DRIVING_PAUSE, MSG_DRIVING_RESUME)

MINUTES = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0
TRIG = os.environ.get('NM_TRIGGER', '/tmp/nm_trigger')
WPS = ['P1','P2','P3','P5','P6','P7']
random.seed(7)

def rss(name):
    try:
        out = subprocess.run(['ps','-eo','rss,args'], capture_output=True, text=True, timeout=10).stdout
        for l in out.splitlines():
            if name in l and 'awk' not in l and 'ps -eo' not in l:
                return int(l.split()[0])
    except Exception:
        pass
    return -1

fl = Fleet(); fl.start()
t = time.time()
while time.time()-t < 30 and fl.snap() is None: time.sleep(0.2)
if fl.snap() is None:
    print('FATAL: STATUS 없음'); sys.exit(2)
fl.send_u8(MSG_DRIVING_STOP, 0); time.sleep(6)

viol = []
def bad(msg):
    viol.append(msg); print(f'  !! {msg}')

seq = 1
sent = {}          # seq -> 보낸 시각
ops = {'move':0,'reroute':0,'pause':0,'resume':0,'fleet_stop':0,'inner_stop':0,'reset':0}
rss0 = rss('navigation_manager_node')
t_end = time.time() + MINUTES*60
last_report = time.time()
no_status = 0

while time.time() < t_end:
    op = random.choices(
        ['move','reroute','pause_resume','fleet_stop','inner_stop','reset'],
        weights=[30, 28, 14, 10, 10, 8])[0]

    if op in ('move','reroute'):
        seq = 1 if seq >= 249 else seq + 1
        fl.send_move(seq, [WAYPOINTS[random.choice(WPS)]])
        sent[seq] = time.time()
        ops[op] += 1
        # 이번 seq 가 관제 시야에 반영되는지
        t0 = time.time(); seen = False
        while time.time()-t0 < 25:
            s = fl.snap()
            if s and s.seq == seq: seen = True; break
            time.sleep(0.2)
        if not seen:
            bad(f'seq={seq} 가 25초 내 STATUS 에 반영되지 않음 (현재 {fl.snap().seq})')
        if op == 'reroute':
            time.sleep(random.uniform(1.0, 5.0))   # 주행 중에 다음 명령이 겹치도록
        else:
            time.sleep(random.uniform(3.0, 9.0))

    elif op == 'pause_resume':
        ops['pause'] += 1; ops['resume'] += 1
        fl.send_u8(MSG_DRIVING_PAUSE, seq); time.sleep(random.uniform(2.0, 5.0))
        fl.send_u8(MSG_DRIVING_RESUME, seq); time.sleep(2.0)

    elif op == 'fleet_stop':
        ops['fleet_stop'] += 1
        fl.send_u8(MSG_DRIVING_STOP, seq); time.sleep(5.0)
        s = fl.snap()
        if s.abort:
            bad(f'관제 STOP 인데 driving_abort=True (seq={s.seq})')
        if s.seq != seq:
            bad(f'관제 STOP 후 seq 불일치: 보낸 {seq} / 받은 {s.seq}')

    elif op == 'inner_stop':
        ops['inner_stop'] += 1
        open(TRIG,'w').write(str(random.choice([1,2])))
        time.sleep(5.0)
        s = fl.snap()
        if s.seq not in (seq, 0):
            bad(f'내부 STOP 이 관제 seq 를 덮어씀: 보낸 {seq} / 받은 {s.seq}')

    else:
        ops['reset'] += 1
        fl.send_reset(); time.sleep(2.0)

    s = fl.snap()
    if s is None:
        no_status += 1
        bad('STATUS 응답 없음')
        continue
    # 불변식: 주행 중에 실패 플래그가 같이 서 있으면 안 된다
    if s.driving and s.abort:
        bad(f'driving=True 인데 driving_abort=True (seq={s.seq})')

    if time.time()-last_report > 300:
        last_report = time.time()
        r = rss('navigation_manager_node')
        print(f'  [{time.strftime("%H:%M:%S")}] 남은 {(t_end-time.time())/60:.0f}분, '
              f'위반 {len(viol)}, RSS {r/1024:.1f} MB, ops={ops}', flush=True)

fl.send_u8(MSG_DRIVING_STOP, 0); time.sleep(5)
rss1 = rss('navigation_manager_node')
print(f'\n=== 종료 ===')
print(f'ops = {ops}')
print(f'RSS {rss0/1024:.1f} -> {rss1/1024:.1f} MB ({(rss1-rss0)/1024:+.1f})')
print(f'불변식 위반 {len(viol)} 건')
for v in viol[:20]: print(f'  - {v}')
s = fl.snap()
print(f'최종 응답: seq={s.seq} driving={s.driving} abort={s.abort}')
sys.exit(0 if not viol else 1)
