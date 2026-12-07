import json,sys,glob,os,math,numpy as np,time
run=sys.argv[1]
BX0,BX1,BY0,BY1=-12.9,-12.3,3.3,3.9
FP=0.315
def fp_poly(x,y,yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-s*b,y+s*a+c*b) for a,b in ((FP,FP),(FP,-FP),(-FP,-FP),(-FP,FP))]
def seg_pt(p,a,b):
    ax,ay=a;bx,by=b;px,py=p
    dx,dy=bx-ax,by-ay;L=dx*dx+dy*dy
    t=0 if L==0 else max(0,min(1,((px-ax)*dx+(py-ay)*dy)/L))
    return math.hypot(px-ax-t*dx,py-ay-t*dy)
def inside(p,poly):
    # convex, ccw/cw agnostic
    sgn=None
    for i in range(4):
        a=poly[i];b=poly[(i+1)%4]
        cr=(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])
        if abs(cr)<1e-12: continue
        s=cr>0
        if sgn is None: sgn=s
        elif s!=sgn: return False
    return True
def poly_dist(P,Q):
    for p in P:
        if inside(p,Q): return -1.0
    for q in Q:
        if inside(q,P): return -1.0
    d=1e9
    for i in range(len(P)):
        for q in Q: d=min(d,seg_pt(q,P[i],P[(i+1)%len(P)]))
    for i in range(len(Q)):
        for p in P: d=min(d,seg_pt(p,Q[i],Q[(i+1)%len(Q)]))
    return d
BOX=[(BX0,BY0),(BX1,BY0),(BX1,BY1),(BX0,BY1)]
def cell_poly(x,y,h=0.025): return [(x-h,y-h),(x+h,y-h),(x+h,y+h),(x-h,y+h)]
# truth poses
day=None
T=[]
for ln in open(run+'/poses.log'):
    p=ln.split()
    if len(p)<5 or p[1]!='r1': continue
    T.append((p[0],float(p[2]),float(p[3]),float(p[4])))
# dumps meta
metas=[]
for fn in sorted(glob.glob(run+'/gcm_probe/r1/d*.json')):
    d=json.load(open(fn)); d['_fn']=fn; metas.append(d)
def hms(s):
    h,m,x=s.split(':'); return int(h)*3600+int(m)*60+float(x)
for d in metas: d['_s']=hms(d['time'])

passes=[];cur=None
for ts,x,y,yw in T:
    if abs(x+12.6)<1.3 and abs(y-3.6)<1.3:
        g=poly_dist(fp_poly(x,y,math.radians(yw)),BOX)
        if cur is None: cur={'t0':ts,'min':(9,None)}
        if g<cur['min'][0] and hms(ts)-hms(cur['t0'])<12: cur['min']=(g,(ts,x,y,yw))
        cur['t1']=ts
    else:
        if cur: passes.append(cur);cur=None
if cur: passes.append(cur)
def box_cells(d,c):
    x0,y0=d['crop']['origin'];r=d['costmap']['res'];h,w=c.shape
    J,I=np.nonzero(c==254)
    X=x0+(I+.5)*r;Y=y0+(J+.5)*r
    m=(X>BX0-0.25)&(X<BX1+0.15)&(Y>BY0-0.15)&(Y<BY1+0.2)
    return list(zip(X[m],Y[m]))
def ext(cells):
    if not cells: return None
    top=[b for a,b in cells if a>-12.9]
    global TOP; TOP=(max(top) if top else None, sum(1 for b in top if b>=3.9))
    xs=[a for a,b in cells];ys=[b for a,b in cells]
    return (min(xs),max(xs),min(ys),max(ys),len(cells))
def path_clear(poses,cells,box=False):
    best=(9,None)
    for x,y,yw in poses:
        if not (-13.7<x<-11.5): continue
        P=fp_poly(x,y,math.radians(yw))
        if box: g=poly_dist(P,BOX)
        else:
            g=min([poly_dist(P,cell_poly(a,b)) for a,b in cells] or [9])
        if g<best[0]: best=(g,(x,y,yw))
    return best
for k,ps in enumerate(passes):
    g,(ts,x,y,yw)=ps['min']
    s=hms(ts)
    # dump nearest min-gap time
    near=min(metas,key=lambda d:abs(d['_s']-s))
    if abs(near['_s']-s)>1.0 or not near['boxes']:
        print('pass',k,ts,'gap %.3f'%g,'no dump');continue
    pst=near['path']['stamp']
    # loc err
    lerr=(near['pose']['x']-x, near['pose']['y']-y) if abs(near['_s']-s)<0.3 else None
    # all dumps with this path stamp: union poses; first such dump
    same=[d for d in metas if d['path']['stamp']==pst and d['boxes']]
    poses={}
    for d in same:
        for q in d['path']['poses_in_crop_xy_yawdeg']: poses[(q[0],q[1])]=q
    poses=sorted(poses.values())
    # replan costmap: last dump with cm stamp <= pst
    before=[d for d in metas if d['costmap']['stamp']<=pst and d['boxes']]
    rp=before[-1] if before else None
    if rp is None or pst-rp['costmap']['stamp']>2.0:
        print('pass',k,ts,'gap %.3f'%g,'path stamp',pst,'no box dump before replan (cm %s)'%(rp and rp['costmap']['stamp']));continue
    cr=box_cells(rp,np.load(rp['_fn'][:-5]+'.npy'))
    # full view: dump at min-gap time (and max extent within pass)
    cf=box_cells(near,np.load(near['_fn'][:-5]+'.npy'))
    er=ext(cr);tr=TOP;ef=ext(cf);tf=TOP
    pcr=path_clear(poses,cr);pcf=path_clear(poses,cf);pcb=path_clear(poses,[],True)
    dirn='out' if math.cos(math.radians(yw))>0 else 'ret'
    f=lambda e:'None' if e is None else 'x[%.3f,%.3f] y[%.3f,%.3f] n%d'%e
    print('pass %d %s min %s %s gap_truth=%.3f at (%.2f,%.2f,%.1f) | path_stamp %.2f replan_cm %.2f (%s) | at_replan %s top%s | at_mingap %s top%s | path_clear: vs_replan_cm %.3f vs_mingap_cm %.3f vs_truebox %.3f @%s | locerr %s'%(
        k,dirn,ts,ps['t0'],g,x,y,yw,pst,rp['costmap']['stamp'],rp['time'],f(er),tr,f(ef),tf,pcr[0],pcf[0],pcb[0],pcb[1],lerr and '(%.3f,%.3f)'%lerr))
