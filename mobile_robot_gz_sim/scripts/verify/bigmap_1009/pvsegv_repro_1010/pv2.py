import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import sys,re
exec(open('oob.py').read().split('run=sys.argv[1]')[0])
cases=[l.split() for l in sys.stdin if l.strip()]
for run,rob,t in cases:
    best=None
    for l in open(_SP.SIM_RUNS + f'/{run}/poses.log'):
        p=l.split()
        if len(p)>=5 and p[1]==rob and p[0]<=t: best=p
    if best:
        b,n,cd=oob(float(best[2]),float(best[3]),float(best[4]))
        print(run,rob,'death',t,'pose',best[0],best[2],best[3],best[4],'-> maxOOB',b,'nOOB',n)
    else: print(run,rob,'no pose')
