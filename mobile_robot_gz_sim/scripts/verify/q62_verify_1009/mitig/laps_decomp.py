# per-lap decomposition: plan-time clearance (costmap / true box) vs clearance after localization shift vs true min gap
import json,sys,glob,os,math,bisect,datetime
import numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from geo import fp,pdist
R=sys.argv[1]; G=R+'/gcm_probe/r1'
BX,BY=-12.6,3.6
boxW=[(BX-0.3,BY-0.3),(BX+0.3,BY-0.3),(BX+0.3,BY+0.3),(BX-0.3,BY+0.3)]
def tomap(pts,est,gt):
    ex,ey,eth=est;gx,gy,gth=gt;dth=eth-gth;c,s=math.cos(dth),math.sin(dth)
    return [(ex+c*(x-gx)-s*(y-gy),ey+s*(x-gx)+c*(y-gy)) for x,y in pts]
P=[]
for l in open(R+'/poses.log'):
    p=l.split()
    if len(p)>=5 and p[1]=='r1':
        h,m,s=p[0].split(':'); P.append((int(h)*3600+int(m)*60+float(s),float(p[2]),float(p[3]),math.radians(float(p[4]))))
PT=[p[0] for p in P]
def gt_at(sec):
    k=min(max(bisect.bisect_left(PT,sec),1),len(P)-1); a,b=P[k-1],P[k]
    f=0 if b[0]==a[0] else max(0,min(1,(sec-a[0])/(b[0]-a[0])))
    return tuple(a[i]+f*(b[i]-a[i]) for i in (1,2,3))
def sec_of(t):
    dt=datetime.datetime.fromtimestamp(t); return dt.hour*3600+dt.minute*60+dt.second+dt.microsecond/1e6
hms=lambda s:'%02d:%02d:%06.3f'%(s//3600,(s%3600)//60,s%60)
laps=[];cur=None
for p in P:
    g=pdist(fp(p[1],p[2],p[3]),boxW)
    if g<0.5:
        if cur is None or p[0]-cur[-1][0]>10: cur=[];laps.append(cur)
        cur.append((p[0],g,p))
dumps=sorted(glob.glob(G+'/*_box*.json')); D=[json.load(open(f)) for f in dumps]; DT=[sec_of(d['t_wall']) for d in D]
for li,L in enumerate(laps):
    L=[z for z in L if z[0]<L[0][0]+40]
    smin,gmin,pm=min(L,key=lambda z:z[1])
    k=min(bisect.bisect_left(DT,smin),len(D)-1); dk=D[k]; j=k
    while j>0 and D[j-1]['path']['stamp']==dk['path']['stamp']: j-=1
    dp=D[j]
    estp=(dp['pose']['x'],dp['pose']['y'],math.radians(dp['pose']['yaw_deg'])); gtp=gt_at(DT[j])
    estc=(dk['pose']['x'],dk['pose']['y'],math.radians(dk['pose']['yaw_deg'])); gtc=gt_at(DT[k])
    poses=[q for q in dp['path']['poses_in_crop_xy_yawdeg'] if abs(q[0]-BX)<1.5]
    clr=lambda box:min([pdist(fp(x,y,math.radians(yd)),box) for x,y,yd in poses] or [9])
    a=np.load(dumps[j][:-5]+'.npy'); ox,oy=dp['crop']['origin']; res=dp['costmap']['res']
    cells=[(ox+(i+.5)*res,oy+(r+.5)*res) for r,i in zip(*np.where(a==254))]
    cells=[c for c in cells if abs(c[0]-BX)<0.45 and abs(c[1]-BY)<0.45]
    cm=min([pdist(fp(x,y,math.radians(yd)),[(cx-res/2,cy-res/2),(cx+res/2,cy-res/2),(cx+res/2,cy+res/2),(cx-res/2,cy+res/2)])
            for x,y,yd in poses for cx,cy in cells if abs(cx-x)<0.7 and abs(cy-y)<0.7] or [9])
    print(f"lap{li+1} plan@{hms(DT[j])} d_surf {dp['box_counts'][0]['d_surface']:.2f} | clr_costmap {cm:.3f} clr_true@plan {clr(tomap(boxW,estp,gtp)):.3f} clr_true@closest {clr(tomap(boxW,estc,gtc)):.3f} | true_min_gap {gmin:.3f} @{hms(smin)}")
