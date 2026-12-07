"""재라우팅 스트레스. 블로킹 대기(_goal_finished_event)가 데드락/누수를 만드는지 본다."""
import sys, time, os, subprocess
# [경로] 워크스페이스 이름이 바뀌어도 따라가도록 자기 파일 위치에서 구한다.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_fleet_server import Fleet, WAYPOINTS, MSG_DRIVING_STOP

N = int(sys.argv[1]) if len(sys.argv) > 1 else 40
WPS = ['P3','P2','P5','P6','P7']

def rss(name):
    try:
        out = subprocess.run(['ps','-eo','rss,args'], capture_output=True, text=True, timeout=10).stdout
        for l in out.splitlines():
            if name in l and 'awk' not in l and 'ps -eo' not in l:
                return int(l.split()[0])
    except Exception:
        pass
    return -1

fl=Fleet(); fl.start()
t=time.time()
while time.time()-t<30 and fl.snap() is None: time.sleep(0.2)
fl.send_u8(MSG_DRIVING_STOP,0); time.sleep(6)

rss0 = rss('navigation_manager_node')
print(f'시작 RSS {rss0/1024:.1f} MB, {N} 회 재라우팅')
seq = 100
stuck = 0; accepted = 0
t_all = time.time()
fl.send_move(seq, [WAYPOINTS['P3']])
time.sleep(3)
for i in range(N):
    seq = (seq + 1) % 250 or 1
    wp = WPS[i % len(WPS)]
    fl.send_move(seq, [WAYPOINTS[wp]])
    # 이번 seq 가 관제 시야에 반영되는지 (= 명령이 살아남았는지)
    t0=time.time(); ok=False
    while time.time()-t0 < 20:
        s=fl.snap()
        if s and s.seq == seq:
            ok=True; break
        time.sleep(0.2)
    if ok: accepted += 1
    else:
        stuck += 1
        print(f'  [{i+1}] seq={seq} -> 20초 내 반영 안 됨 (마지막 seq={fl.snap().seq})')
    time.sleep(1.5 + (i % 3))     # 다양한 시점에 겹치도록
    if (i+1) % 10 == 0:
        r = rss('navigation_manager_node')
        print(f'  {i+1}/{N} 진행, 반영 {accepted}, 누락 {stuck}, RSS {r/1024:.1f} MB')

fl.send_u8(MSG_DRIVING_STOP,0); time.sleep(4)
rss1 = rss('navigation_manager_node')
print(f'\n총 {N} 회 / 반영 {accepted} / 누락 {stuck} / {time.time()-t_all:.0f}초')
print(f'RSS {rss0/1024:.1f} -> {rss1/1024:.1f} MB ({(rss1-rss0)/1024:+.1f})')
s=fl.snap()
print(f'노드 응답: seq={s.seq} driving={s.driving} (STATUS 수신 정상)')
sys.exit(0 if stuck == 0 else 1)
