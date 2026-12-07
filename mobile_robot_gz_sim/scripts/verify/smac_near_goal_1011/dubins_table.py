import math
def mod2pi(a): return a % (2*math.pi)
def dubins(q0,q1,R):
    dx,dy=q1[0]-q0[0],q1[1]-q0[1]; D=math.hypot(dx,dy); d=D/R
    th=mod2pi(math.atan2(dy,dx)); a=mod2pi(q0[2]-th); b=mod2pi(q1[2]-th)
    sa,sb,ca,cb=math.sin(a),math.sin(b),math.cos(a),math.cos(b); cab=math.cos(a-b)
    res=[]
    p2=2+d*d-2*cab+2*d*(sa-sb)
    if p2>=0:
        tmp=math.atan2(cb-ca,d+sa-sb); res.append(('LSL',mod2pi(-a+tmp),math.sqrt(p2),mod2pi(b-tmp)))
    p2=2+d*d-2*cab+2*d*(sb-sa)
    if p2>=0:
        tmp=math.atan2(ca-cb,d-sa+sb); res.append(('RSR',mod2pi(a-tmp),math.sqrt(p2),mod2pi(-b+tmp)))
    p2=-2+d*d+2*cab+2*d*(sa+sb)
    if p2>=0:
        p=math.sqrt(p2); tmp=math.atan2(-ca-cb,d+sa+sb)-math.atan2(-2,p); res.append(('LSR',mod2pi(-a+tmp),p,mod2pi(-b+tmp)))
    p2=d*d-2+2*cab-2*d*(sa+sb)
    if p2>=0:
        p=math.sqrt(p2); tmp=math.atan2(ca+cb,d-sa-sb)-math.atan2(2,p); res.append(('RSL',mod2pi(a-tmp),p,mod2pi(b-tmp)))
    t=(6-d*d+2*cab+2*d*(sa-sb))/8
    if abs(t)<=1:
        p=mod2pi(2*math.pi-math.acos(t)); th2=math.atan2(ca-cb,d-sa+sb); tt=mod2pi(a-th2+p/2); res.append(('RLR',tt,p,mod2pi(a-b-tt+p)))
    t=(6-d*d+2*cab+2*d*(-sa+sb))/8
    if abs(t)<=1:
        p=mod2pi(2*math.pi-math.acos(t)); th2=math.atan2(-ca+cb,d+sa-sb); tt=mod2pi(-a+th2+p/2); res.append(('LRL',tt,p,mod2pi(mod2pi(b)-a-tt+p)))
    best=min(res,key=lambda r:r[1]+r[2]+r[3])
    return best[0],(best[1]+best[2]+best[3])*R,(best[1]+best[3]) if best[0][1]=='S' else (best[1]+best[2]+best[3]),best
R=0.3
print('dx dy dpsi_deg -> word len_m total_turn_deg')
for (dx,dy,ps) in [(1,0,0),(2,0,0),(3,0,0),(0.3,0.1,0),(0.5,0.3,0),(1,0.3,0),(-0.1,0,0),(-0.5,0,0),(-2,0,0),(0,0.3,0),(0,1,0),(0,2,0),(0,0.6,180),(0,1,180),(0,0.3,180),(0,-0.3,180),(1,0,180),(2,0,180),(-1,0,180),(1,1,90),(0.3,0.3,90),(0.1,0.3,90),(0,0.5,90),(0,-0.5,90),(2,0,90),(0.5,0,90),(0.05,0,90),(0.05,0,10),(0,0.05,0)]:
    w,L,ma,_=dubins((0,0,0),(dx,dy,math.radians(ps)),R)
    print(f'{dx:5.2f} {dy:5.2f} {ps:4d} -> {w} {L:5.2f} {math.degrees(ma):6.1f} {"LOOP" if math.degrees(ma)>abs(ps)+90 else ""} {">1.5m" if L>1.5 else ""}')
