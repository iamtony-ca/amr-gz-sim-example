import math
HW=0.315
def fp(x,y,th,hw=HW):
    c,s=math.cos(th),math.sin(th)
    return [(x+c*a-s*b,y+s*a+c*b) for a,b in [(hw,hw),(hw,-hw),(-hw,-hw),(-hw,hw)]]
def segd(p,a,b):
    ax,ay=a;bx,by=b;px,py=p;dx,dy=bx-ax,by-ay;L=dx*dx+dy*dy
    t=0 if L==0 else max(0,min(1,((px-ax)*dx+(py-ay)*dy)/L))
    return math.hypot(px-ax-t*dx,py-ay-t*dy)
def sat(P,Q):
    for poly in (P,Q):
        n=len(poly)
        for i in range(n):
            a=poly[i];b=poly[(i+1)%n];nx,ny=b[1]-a[1],a[0]-b[0]
            pp=[nx*x+ny*y for x,y in P];qq=[nx*x+ny*y for x,y in Q]
            if max(pp)<min(qq) or max(qq)<min(pp): return False
    return True
def pdist(P,Q):
    if sat(P,Q): return 0.0
    d=1e9
    for A,B in ((P,Q),(Q,P)):
        for p in A:
            for i in range(len(B)): d=min(d,segd(p,B[i],B[(i+1)%len(B)]))
    return d
