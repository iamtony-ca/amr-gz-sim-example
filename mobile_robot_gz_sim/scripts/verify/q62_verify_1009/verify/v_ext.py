import json,glob,sys,os,numpy as np
D=sys.argv[1]; t0,t1=sys.argv[2],sys.argv[3]
seen={}
for jf in sorted(glob.glob(D+'/d*_box.json')):
    tm=os.path.basename(jf).split('_')[1]
    if not (t0<=tm<=t1): continue
    j=json.load(open(jf)); a=np.load(jf[:-5]+'.npy')
    st=j['costmap']['stamp']
    if st in seen: continue
    ox,oy=j['crop']['origin']; r=j['costmap']['res']
    ys,xs=np.nonzero(a>=254)
    cx=ox+(xs+0.5)*r; cy=oy+(ys+0.5)*r
    m=(cx>-13.15)&(cx<-12.15)&(cy>3.15)&(cy<4.15)
    p=j['pose']
    seen[st]=1
    if m.sum()==0: print(j['time'],st,'none');continue
    print(j['time'],'cm',st,'n254',int(m.sum()),'x[%.3f,%.3f]'%(cx[m].min(),cx[m].max()),'ytop %.3f'%cy[m].max(),'topface(x>-12.9)',int((m&(cx>-12.9)).sum()),'pose(%.2f,%.2f,%.1f)'%(p['x'],p['y'],p['yaw_deg']))
