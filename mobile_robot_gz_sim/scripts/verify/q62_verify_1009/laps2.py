import json,sys,glob,os,math,numpy as np,bisect,collections
sys.path.insert(0,os.path.dirname(__file__))
run=sys.argv[1]; WIN=float(sys.argv[2]); tag=sys.argv[3]
BX0,BX1,BY0,BY1=-12.9,-12.3,3.3,3.9
def fp_poly(x,y,yaw,f=0.315,s=0.315,r=0.315):
    c,sn=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-sn*b,y+sn*a+c*b) for a,b in ((f,s),(f,-s),(-r,-s),(-r,s))]
def seg_pt(p,a,b):
    ax,ay=a;bx,by=b;px,py=p;dx,dy=bx-ax,by-ay;L=dx*dx+dy*dy
    t=0 if L==0 else max(0,min(1,((px-ax)*dx+(py-ay)*dy)/L))
    return math.hypot(px-ax-t*dx,py-ay-t*dy)
def inside(p,poly):
    sgn=None
    for i in range(len(poly)):
        a=poly[i];b=poly[(i+1)%len(poly)]
        cr=(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])
        if abs(cr)<1e-12: continue
        s=cr>0
        if sgn is None: sgn=s
        elif s!=sgn: return False
    return True
def poly_dist(P,Q):
    if any(inside(p,Q) for p in P) or any(inside(q,P) for q in Q): return -0.0
    d=1e9
    for i in range(len(P)):
        for q in Q: d=min(d,seg_pt(q,P[i],P[(i+1)%len(P)]))
    for i in range(len(Q)):
        for p in P: d=min(d,seg_pt(p,Q[i],Q[(i+1)%len(Q)]))
    return d
def boxpoly(dx=0,dy=0): return [(BX0+dx,BY0+dy),(BX1+dx,BY0+dy),(BX1+dx,BY1+dy),(BX0+dx,BY1+dy)]
def cell_poly(x,y,h=0.025): return [(x-h,y-h),(x+h,y-h),(x+h,y+h),(x-h,y+h)]
def hms(s):
    h,m,x=s.split(':'); return int(h)*3600+int(m)*60+float(x)
T=[]
for ln in open(run+'/poses.log'):
    p=ln.split()
    if len(p)>=5 and p[1]=='r1': T.append((hms(p[0]),float(p[2]),float(p[3]),float(p[4])))
Ts=[t[0] for t in T]
def truth_at(s):
    i=bisect.bisect_left(Ts,s)
    if i<=0 or i>=len(T): return None
    a,b=T[i-1],T[i]; f=(s-a[0])/(b[0]-a[0]) if b[0]>a[0] else 0
    return (a[1]+f*(b[1]-a[1]),a[2]+f*(b[2]-a[2]))
metas=[]
for fn in sorted(glob.glob(run+'/gcm_probe/r1/d*.json')):
    d=json.load(open(fn)); d['_fn']=fn; d['_s']=hms(d['time']); metas.append(d)
def box_cells(d):
    c=np.load(d['_fn'][:-5]+'.npy')
    x0,y0=d['crop']['origin'];r=d['costmap']['res']
    J,I=np.nonzero(c==254); X=x0+(I+.5)*r;Y=y0+(J+.5)*r
    m=(X>BX0-0.25)&(X<BX1+0.15)&(Y>BY0-0.15)&(Y<BY1+0.2)
    return list(zip(X[m].round(3),Y[m].round(3)))
def desc(cells):
    col=[(a,b) for a,b in cells if a<=-12.9]; top=[(a,b) for a,b in cells if a>-12.9 and b>=3.9]
    return dict(n=len(cells),
        colx=(min(a for a,b in col),max(a for a,b in col)) if col else None,
        coly=max(b for a,b in col) if col else None,
        top_n=len(top), top_y=max(b for a,b in top) if top else None,
        top_xmax=max(a for a,b in top) if top else None)
def path_clear(poses,cells=None,box=None,pad=0.0):
    best=(9,None)
    for x,y,yw in poses:
        if not (-13.7<x<-11.5): continue
        P=fp_poly(x,y,math.radians(yw),0.315+pad,0.315+pad,0.315+pad)
        g=poly_dist(P,box) if box else min([poly_dist(P,cell_poly(a,b)) for a,b in cells] or [9])
        if g<best[0]: best=(g,(x,y,yw))
    return best
# passes
passes=[];cur=None
for s,x,y,yw in T:
    if abs(x+12.6)<1.3 and abs(y-3.6)<1.3:
        g=poly_dist(fp_poly(x,y,math.radians(yw)),boxpoly())
        if cur is None: cur={'s0':s,'min':(9,None)}
        if g<cur['min'][0] and s-cur['s0']<WIN: cur['min']=(g,(s,x,y,yw))
    else:
        if cur: passes.append(cur);cur=None
if cur: passes.append(cur)
rows=[]
for k,ps in enumerate(passes):
    g,(s,x,y,yw)=ps['min']
    near=min(metas,key=lambda d:abs(d['_s']-s))
    pst=near['path']['stamp']
    same=[d for d in metas if d['path']['stamp']==pst and d['boxes']]
    poses={}
    for d in same:
        for q in d['path']['poses_in_crop_xy_yawdeg']: poses[(q[0],q[1])]=q
    poses=sorted(poses.values())
    before=[d for d in metas if d['costmap']['stamp']<=pst and d['boxes']]
    rp=before[-1]
    # dedupe distinct costmaps in the 16 s before replan
    seen={};ser=[]
    for d in metas:
        if d['boxes'] and rp['_s']-16<=d['_s']<=rp['_s'] and d['costmap']['stamp'] not in seen:
            seen[d['costmap']['stamp']]=1; ser.append(desc(box_cells(d)))
    dr=desc(box_cells(rp))
    full=[desc(box_cells(d)) for d in metas if d['boxes'] and s-1.0<=d['_s']<=s+0.6]
    te=truth_at(rp['_s']); le=(rp['pose']['x']-te[0],rp['pose']['y']-te[1]) if te else (0,0)
    tg=truth_at(near['_s']); lg=(near['pose']['x']-tg[0],near['pose']['y']-tg[1]) if tg else (0,0)
    pc_r=path_clear(poses,box_cells(rp)); pc_rp=path_clear(poses,box_cells(rp),pad=0.02)
    pc_f=path_clear(poses,box_cells(near))
    pc_b=path_clear(poses,box=boxpoly(*lg))
    def py(xq):
        b=min(poses,key=lambda q:abs(q[0]-xq)); return b[1] if abs(b[0]-xq)<0.06 else float('nan')
    rows.append(dict(lap=k,replan=rp['time'],pst=pst,cm=rp['costmap']['stamp'],rob=(round(rp['pose']['x'],2),round(rp['pose']['y'],2)),
        n=dr['n'],coly=dr['coly'],colx=dr['colx'],top_n=dr['top_n'],top_y=dr['top_y'],
        flick_n=(min(e['n'] for e in ser),max(e['n'] for e in ser)),flick_coly=sorted(collections.Counter(e['coly'] for e in ser).items(),key=lambda t:(t[0] is None,t[0] or 0)),
        flick_colx=sorted(collections.Counter(e['colx'] for e in ser).items(),key=lambda t:str(t[0])),flick_top=sorted(collections.Counter(e['top_n']>0 for e in ser).items()),
        nser=len(ser),
        py129=py(-12.9),py126=py(-12.6),pc_r=pc_r[0],pc_rp=pc_rp[0],pc_f=pc_f[0],pc_b=pc_b[0],pc_b_at=pc_b[1],
        full_top=[(e['top_n'],e['top_y']) for e in full],
        le=le,lg=lg,gap=g,at=(round(x,2),round(y,2),round(yw,1)),gt=near['time']))
for r in rows:
    print(json.dumps(r,default=str))
json.dump(rows,open(os.path.dirname(__file__)+'/rows_%s.json'%tag,'w'),default=str)
