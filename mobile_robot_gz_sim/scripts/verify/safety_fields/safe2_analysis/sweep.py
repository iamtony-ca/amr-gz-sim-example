import sys; sys.argv=['x']
exec(open('why305.py').read().split("if __name__")[0])
import math
INSC=[0.335]
def _cost(s,i,j):
    if s.xc[0]<=i<=s.xc[1]: return cost_of(abs(j-s.wr),s.res,insc=INSC[0])
    return 0
World.cost=_cost
def thr(res,side,pad_m,phases):
    INSC[0]=0.315+pad_m
    always_ok=None; always_305=-1
    for gmm in range(0,141):
        g=gmm/1000
        b=[run(res,g,side,p,pad_m=pad_m)['all_blocked'] for p in phases]
        if all(b): always_305=gmm
        if not any(b) and always_ok is None: always_ok=gmm
    return always_305, always_ok
for res in (0.05,0.03):
    for pad_m in (0.02,0.01,0.0):
        for side in ('L','R'):
            if res==0.05:
                for ph in (0.99,0.01):
                    a,o=thr(res,side,pad_m,[ph])
                    print('res',res,'pad',pad_m,side,'phase',ph,'305 up to',a,'mm, ok from',o,'mm')
            else:
                a,o=thr(res,side,pad_m,[i/50 for i in range(50)])
                print('res',res,'pad',pad_m,side,'all phases: 305 certain up to',a,'mm, never from',o,'mm')
