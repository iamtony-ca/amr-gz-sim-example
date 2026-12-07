import sys,math
FP=[(0.32,0.315),(0.32,-0.315),(-0.315,-0.315),(-0.315,0.315)]
BOX=[(-12.9,3.3),(-12.3,3.3),(-12.3,3.9),(-12.9,3.9)]
def segd(p,a,b):
    ax,ay=a;bx,by=b;px,py=p;dx,dy=bx-ax,by-ay;L=dx*dx+dy*dy
    t=max(0,min(1,((px-ax)*dx+(py-ay)*dy)/L));return math.hypot(ax+t*dx-px,ay+t*dy-py)
def inside(p,poly):
    s=None
    for i in range(len(poly)):
        a=poly[i];b=poly[(i+1)%len(poly)]
        c=(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])
        if s is None: s=c>0
        elif (c>0)!=s: return False
    return True
def gap(x,y,yaw):
    c,s=math.cos(math.radians(yaw)),math.sin(math.radians(yaw))
    F=[(x+c*u-s*v,y+s*u+c*v) for u,v in FP]
    if any(inside(p,BOX) for p in F) or any(inside(p,F) for p in BOX): return 0.0
    d=min(segd(p,BOX[i],BOX[(i+1)%4]) for p in F for i in range(4))
    return min(d,min(segd(p,F[i],F[(i+1)%4]) for p in BOX for i in range(4)))
laps=[];cur=None
for l in open(sys.argv[1]):
    p=l.split()
    if len(p)<5 or p[1]!='r1': continue
    x,y,yw=float(p[2]),float(p[3]),float(p[4])
    near = -14.0<x<-11.5 and 2.8<y<4.6
    if near:
        g=gap(x,y,yw)
        if cur is None: cur=[g,p[0],x,y,yw]
        elif g<cur[0]: cur=[g,p[0],x,y,yw]
    elif cur is not None: laps.append(cur);cur=None
if cur: laps.append(cur)
for i,c in enumerate(laps): print(i+1,'min gap %.3f at %s gt(%.3f,%.3f,%.1f)'%tuple(c))
