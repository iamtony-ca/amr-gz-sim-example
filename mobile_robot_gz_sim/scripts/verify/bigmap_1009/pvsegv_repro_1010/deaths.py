import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import re,sys,os
ansi=re.compile(r'\x1b\[[0-9;]*m')
ts=re.compile(r'\[(?:INFO|WARN|ERROR|DEBUG) \d{4}-\d\d-\d\d (\d\d:\d\d:\d\d\.\d+)')
for f in sys.argv[1:]:
    lines=[ansi.sub('',l) for l in open(f,errors='replace')]
    starts={}
    lastpv=None; lastts=None; laststate=None
    for i,l in enumerate(lines):
        m=re.search(r'\[(path_validator_node-\d+)\]: process started with pid \[(\d+)\]',l)
        if m:
            starts[m.group(2)]=(i,lastts)
        t=ts.search(l)
        if t: lastts=t.group(1)
        if 'robot_status_manager' in l and ('주기적 상태 발행' in l):
            laststate=l.split('발행:')[-1].strip()
        if l.startswith('[path_validator_node-') and t:
            lastpv=(i,t.group(1),l.split(']: ',1)[-1][:110].strip())
        m=re.search(r'\[(path_validator_node-\d+)\]: process has died \[pid (\d+), exit code (-?\d+)',l)
        if m:
            pid=m.group(2); st=starts.get(pid,(None,None))
            print(f"{os.path.relpath(f,_SP.SIM_RUNS + '')}: pid {pid} code {m.group(3)} start~{st[1]} death_line_ts~{lastts} state={laststate}\n    last PV line ({lastpv[1] if lastpv else None}): {lastpv[2] if lastpv else None}")
