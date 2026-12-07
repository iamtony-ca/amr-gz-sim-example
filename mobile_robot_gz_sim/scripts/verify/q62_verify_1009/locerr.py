import json,sys,datetime,bisect
R=sys.argv[1]; t0s=sys.argv[2]; t1s=sys.argv[3]
P=[]
for l in open(R+'/poses.log'):
    p=l.split()
    if len(p)>=5 and p[1]=='r1':
        h,m,s=p[0].split(':'); P.append((int(h)*3600+int(m)*60+float(s),float(p[2]),float(p[3]),float(p[4])))
PT=[p[0] for p in P]
for l in open(R+'/gcm_probe/r1.jsonl'):
    d=json.loads(l)
    if d.get('type')!='tick': continue
    dt=datetime.datetime.fromtimestamp(d['t']); ts=dt.strftime('%H:%M:%S.%f')[:-3]
    if not (t0s<=ts<=t1s): continue
    sec=dt.hour*3600+dt.minute*60+dt.second+dt.microsecond/1e6
    k=bisect.bisect_left(PT,sec); k=min(max(k,1),len(P)-1)
    p=P[k] if abs(PT[k]-sec)<abs(PT[k-1]-sec) else P[k-1]
    print(ts,'est(%.3f,%.3f,%.1f) gt(%.3f,%.3f,%.1f) err(%.3f,%.3f,%.1f)'%(d['x'],d['y'],d['yaw_deg'],p[1],p[2],p[3],d['x']-p[1],d['y']-p[2],d['yaw_deg']-p[3]))
