import sys; sys.argv=['x']
src=open('why305.py').read().split("if __name__")[0]
src=src.replace("c=W.cost(int(mx+0.5),int(my+0.5))","c=W.cost(int(mx),int(my)) if EXACT[0] else W.cost(int(mx+0.5),int(my+0.5))")
src=src.replace("wx=(int(mx)+0.5)*W.res; wy=(int(my)+0.5)*W.res","wx=(mx if EXACT[0] else int(mx)+0.5)*W.res; wy=(my if EXACT[0] else int(my)+0.5)*W.res")
EXACT=[True]
exec(src)
INSC=[0.335]
def _cost(s,i,j):
    if s.xc[0]<=i<=s.xc[1]: return cost_of(abs(j-s.wr),s.res,insc=INSC[0])
    return 0
World.cost=_cost
for res in (0.05,0.03):
  for pad_m in (0.02,0.0):
    INSC[0]=0.315+pad_m
    for side in ('L','R'):
        phases=[i/50 for i in range(50)]
        a=-1;o=None
        for gmm in range(0,141):
            b=[run(res,gmm/1000,side,p,pad_m=pad_m)['all_blocked'] for p in phases]
            if all(b): a=gmm
            if not any(b) and o is None: o=gmm
        print('EXACT res',res,'pad',pad_m,side,'305 certain up to',a,'mm, never from',o,'mm')
