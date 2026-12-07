# Emulates ammr_smac_hybrid_planner / amr_smac_planner first expansion against a straight side wall.
import math, sys
FP=[(0.32,0.315),(0.32,-0.315),(-0.315,-0.315),(-0.315,0.315)]
def pad(fp,p): return [(x+math.copysign(p,x) if x else x, y+math.copysign(p,y) if y else y) for x,y in fp]
def bres(x0,y0,x1,y1):
    # nav2_util::LineIterator (Bresenham)
    pts=[];dx=abs(x1-x0);dy=abs(y1-y0);x,y=x0,y0
    xinc1=xinc2=1 if x1>=x0 else -1; yinc1=yinc2=1 if y1>=y0 else -1
    if dx>=dy: xinc1=0;yinc2=0;den=dx;num=dx//2;numadd=dy;n=dx
    else: xinc2=0;yinc1=0;den=dy;num=dy//2;numadd=dx;n=dy
    for i in range(n+1):
        pts.append((x,y)); num+=numadd
        if num>=den: num-=den;x+=xinc1;y+=xinc2
        x+=xinc2*0 ; 
        x+= (xinc2 if True else 0) - xinc2  # no-op keep structure
        x+=xinc2; y+=yinc2 if False else 0
        y+=yinc1*0
        y+= yinc2*0
        y+= (yinc1 if dx<dy else 0) if False else 0
        y+=0
        # standard: x+=xinc2; y+=yinc2 done below
        x-=xinc2
        x+=xinc2; y+=yinc2
    return pts
def bresenham(x0,y0,x1,y1):
    # clean Bresenham equivalent to nav2_util::LineIterator
    pts=[];dx=abs(x1-x0);dy=abs(y1-y0)
    sx=1 if x1>=x0 else -1; sy=1 if y1>=y0 else -1
    x,y=x0,y0
    if dx>=dy:
        num=dx//2
        for i in range(dx+1):
            pts.append((x,y)); num+=dy
            if num>=dx: num-=dx; y+=sy
            x+=sx
    else:
        num=dy//2
        for i in range(dy+1):
            pts.append((x,y)); num+=dx
            if num>=dy: num-=dy; x+=sx
            y+=sy
    return pts
def cost_of(dcells,res,insc=0.335,csf=10.0,infl=0.61):
    if dcells==0: return 254
    if dcells*res<=insc: return 253
    if dcells>math.ceil(infl/res): return 0
    return int(252*math.exp(-csf*(dcells*res-insc)))
class World:
    def __init__(s,res,wall_row,side,xcols):
        s.res=res;s.wr=wall_row;s.side=side;s.xc=xcols
    def cost(s,i,j):
        if s.xc[0]<=i<=s.xc[1]:
            return cost_of(abs(j-s.wr),s.res)
        return 0
def in_collision(W,mx,my,theta,fp,circ):
    c=W.cost(int(mx+0.5),int(my+0.5))
    if c<circ: return False,c,'center<circ'
    if c in (253,254): return True,c,'center %d'%c
    wx=(int(mx)+0.5)*W.res; wy=(int(my)+0.5)*W.res
    pts=[(wx+x*math.cos(theta)-y*math.sin(theta), wy+x*math.sin(theta)+y*math.cos(theta)) for x,y in fp]
    cells=[(int(math.floor(px/W.res)),int(math.floor(py/W.res))) for px,py in pts]
    m=0
    for k in range(len(cells)):
        a=cells[k];b=cells[(k+1)%len(cells)]
        for (i,j) in bresenham(a[0],a[1],b[0],b[1]):
            m=max(m,W.cost(i,j))
    return m>=254,c,'perimeter max %d'%m
def prims(res,R=0.3,bins=144,rs=False):
    Rc=R/res; bs=2*math.pi/bins; ang=2*math.asin(math.sqrt(2)/(2*Rc))
    inc=1 if ang<bs else math.ceil(ang/bs); ang=inc*bs
    dx=Rc*math.sin(ang); dy=Rc-Rc*math.cos(ang); dd=math.hypot(dx,dy)
    p=[(dd,0,0,'F'),(dx,dy,inc,'FL'),(dx,-dy,-inc,'FR')]
    if rs: p+=[(-dd,0,0,'B'),(-dx,dy,-inc,'BL'),(-dx,-dy,inc,'BR')]
    return p,bs,inc,dx,dy,dd
def run(res,g,side,phase_y,phase_x=0.0,pad_m=0.02,rs=False,bins=144,R=0.3,verbose=False):
    fp=pad(FP,pad_m)
    insc=min(abs(v) for pt in fp for v in pt)  # rectangle: inscribed = min half extent
    circ_r=max(math.hypot(*pt) for pt in fp)
    circ=int(252*math.exp(-10*(circ_r-insc)))
    # robot at yaw pi; continuous map coords
    my=1000+phase_y; mx=1000+phase_x
    y_s = my*res + (-(0.315+g) if side=='L' else (0.315+g))   # L = robot-left = world -y at yaw pi
    wr=int(math.floor(y_s/res))
    W=World(res,wr,side,(int(mx-4.0/res),int(mx+0.5/res)))
    # monkeypatch inflation radius in cells uses insc of padded fp
    global cost_of
    P,bs,inc,dx,dy,dd=prims(res,R,bins,rs)
    th0=math.pi; b0=round(th0/bs)
    out=[]
    for (px,py,dth,name) in P:
        th=b0*bs
        nx=mx+px*math.cos(th)-py*math.sin(th); ny=my+px*math.sin(th)+py*math.cos(th)
        col,cc,why=in_collision(W,nx,ny,(b0+dth)*bs,fp,circ)
        out.append((name,col,cc,why,round(ny-my,3)))
    # straight pose at start position itself (what goal / along-wall poses see)
    col0,cc0,why0=in_collision(W,mx,my,b0*bs,fp,circ)
    return dict(wall_row_rel=wr-math.floor(my), succ=out, all_blocked=all(o[1] for o in out), start=(col0,cc0,why0), circ=circ, prim=(inc,round(dx,3),round(dy,3),round(dd,3)))
if __name__=='__main__':
    for res in (0.05,0.03):
        print('=== res',res, 'prims DUBIN',prims(res)[2:], 'RS72',prims(res,bins=72,rs=True)[2:])
        for side in ('L','R'):
            for g in (0.005,0.01,0.02,0.03,0.04,0.05,0.06,0.07,0.08,0.10):
                for ph in ([-1e-4+1.0, 1e-4] if res==0.05 else [i/20 for i in range(20)]):
                    r=run(res,g,side,ph)
                    rr=run(res,g,side,ph,rs=True,bins=72)
                    if res==0.05:
                        print(side,'%4.1fcm'%(g*100),'phase %.4f'%ph,'wallrow-floor(my)=%d'%r['wall_row_rel'],'305' if r['all_blocked'] else 'ok ', 'RG1:'+('305' if rr['all_blocked'] else 'ok '),'startpose',r['start'][0],r['start'][2],'|',[(o[0],'X' if o[1] else '-',o[3]) for o in r['succ']])
                if res==0.03:
                    phs=[i/100 for i in range(100)]
                    n=sum(run(res,g,side,p)['all_blocked'] for p in phs)
                    n1=sum(run(res,g,side,p,rs=True,bins=72)['all_blocked'] for p in phs)
                    ns=sum(run(res,g,side,p)['start'][0] for p in phs)
                    print(side,'%4.1fcm'%(g*100),'GridBased 305 in %d/100 phases, RG1 305 %d/100, straight pose blocked %d/100'%(n,n1,ns))
