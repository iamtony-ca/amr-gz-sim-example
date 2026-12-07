#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""릴레이 교차로 구간 예약 단위시험 (사용자 규칙 2026-09-21: 정원 1~2, 정원 차면 구간 앞 pause).
  python3 test_junction.py
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import importlib.util, threading, time, sys

P = _SP.VERIFY + "/fleet_relay_server.py"
spec = importlib.util.spec_from_file_location("frs", P)
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
m.log = lambda *a, **k: None

FAIL = 0
def check(name, cond, detail=""):
    global FAIL
    print(f"  {'OK ' if cond else 'NG '} {name} {detail}")
    if not cond: FAIL += 1

class St:  seq = 1
class R:
    def __init__(self, mid, x, y):
        self.mid = mid; self.pose = (x, y, 0.0, 0.0); self.status = St(); self.events = []
    def send_pause(self, seq): self.events.append('pause')
    def send_resume(self, seq): self.events.append('resume')

def run(robots, capacity, ticks=3):
    m.ALL_ROBOTS[:] = robots
    m.JUNCTIONS[:] = [('J', -1.0, -1.0, 1.0, 1.0)]        # 2x2 사각형, 중심 (0,0)
    m.JUNCTION_CAPACITY = capacity
    m.JUNCTION_APPROACH_M = 1.2
    ev = threading.Event()
    t = threading.Thread(target=m.junction_controller, args=(ev, 50.0), daemon=True)
    t.start(); time.sleep(ticks / 50.0 + 0.15); ev.set(); t.join(timeout=1.0)

print("[1] 정원 1 — 안에 1대, 접근 2대")
a = R(1, 0.0, 0.0)          # 구간 안
b = R(2, -1.8, 0.0)         # 접근
c = R(3, 1.8, 0.0)          # 접근
run([a, b, c], 1)
check("안에 있는 로봇은 안 세운다", 'pause' not in a.events, str(a.events))
check("접근 2대는 구간 앞에서 pause", b.events[:1] == ['pause'] and c.events[:1] == ['pause'])

print("[2] 정원 2 — 안에 1대, 접근 2대 → 1대만 더 허용")
a = R(1, 0.0, 0.0); b = R(2, -1.8, 0.0); c = R(3, 1.8, 0.0)
run([a, b, c], 2)
paused = [r.mid for r in (b, c) if 'pause' in r.events]
check("정원 2 면 접근 2대 중 1대만 세운다", len(paused) == 1, f"pause={paused}")

print("[3] 정원 2 — 안에 2대면 접근은 모두 pause")
a = R(1, -0.5, 0.0); b = R(2, 0.5, 0.0); c = R(3, 1.8, 0.0)
run([a, b, c], 2)
check("안의 2대는 그대로", 'pause' not in a.events and 'pause' not in b.events)
check("접근 1대는 pause", 'pause' in c.events)

print("[4] 비면 풀린다")
a = R(1, 0.0, 0.0); b = R(2, -1.8, 0.0)
m.ALL_ROBOTS[:] = [a, b]
m.JUNCTIONS[:] = [('J', -1.0, -1.0, 1.0, 1.0)]
m.JUNCTION_CAPACITY = 1; m.JUNCTION_APPROACH_M = 1.2
ev = threading.Event()
t = threading.Thread(target=m.junction_controller, args=(ev, 50.0), daemon=True); t.start()
time.sleep(0.2)
check("접근 로봇이 먼저 pause 된다", 'pause' in b.events, str(b.events))
a.pose = (9.0, 9.0, 0.0, 0.0)          # 점유 로봇이 멀리 빠져나간다
time.sleep(0.3); ev.set(); t.join(timeout=1.0)
check("점유가 비면 resume", b.events[-1] == 'resume', str(b.events))

print("[5] 멀리 있는 로봇은 건드리지 않는다")
a = R(1, 0.0, 0.0); far = R(2, 6.0, 6.0)
run([a, far], 1)
check("접근 범위 밖은 무시", far.events == [], str(far.events))

print(f"\n결과: 실패 {FAIL}")
sys.exit(1 if FAIL else 0)
