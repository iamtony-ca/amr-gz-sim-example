import math,sys
ox,oy,res,sx,sy=-20.05,-6.05,0.05,382,243
L=7.5; cos_half=math.cos(math.radians(170)*0.5)
mapmaxx=ox+sx*res; mapmaxy=oy+sy*res
def enf(w,o,s):
    if w<o: return 0
    if w>res*s+o: return s-1
    return int((w-o)/res)
def oob(x,y,yawdeg):
    ux,uy=math.cos(math.radians(yawdeg)),math.sin(math.radians(yawdeg))
    minx=max(x-L,ox); miny=max(y-L,oy); maxx=min(x+L,mapmaxx); maxy=min(y+L,mapmaxy)
    a,b=enf(minx,ox,sx),enf(miny,oy,sy); c,d=enf(maxx,ox,sx),enf(maxy,oy,sy)
    best=-1; n=0
    for my in range(b,d+1):
        for mx in range(a,c+1):
            idx=my*sx+mx
            if idx < sx*sy: continue
            wx=ox+(mx+0.5)*res; wy=oy+(my+0.5)*res
            dx,dy=wx-x,wy-y; dist=math.hypot(dx,dy)
            if dist>L: continue
            if (dx*ux+dy*uy)/max(1e-6,dist) < cos_half: continue
            off=idx-sx*sy; n+=1
            best=max(best,off)
    return best,n,(c,d)
run=sys.argv[1]; t0=sys.argv[2]; t1=sys.argv[3]
cur=-1
for l in open(run+'/poses.log'):
    p=l.split()
    if len(p)<5 or p[1]!='r1': continue
    if not (t0<=p[0]<=t1): continue
    b,n,cd=oob(float(p[2]),float(p[3]),float(p[4]))
    if b>cur:
        print(p[0],p[2],p[3],p[4],'max OOB offset',b,'nOOB',n,'max_idx',cd); cur=b
print('final running max',cur)
