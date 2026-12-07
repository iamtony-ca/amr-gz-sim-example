import json,sys,glob,os,numpy as np
run=sys.argv[1]; t0=sys.argv[2] if len(sys.argv)>2 else '000000'; t1=sys.argv[3] if len(sys.argv)>3 else '999999'
BX,BY,H=-12.6,3.6,0.3
last=None
for fn in sorted(glob.glob(run+'/gcm_probe/r1/d*.json')):
    ts=os.path.basename(fn).split('_')[1]
    if not (t0<=ts<=t1): continue
    d=json.load(open(fn))
    if not d['boxes']: continue
    cm=d['costmap']['stamp']
    c=np.load(fn[:-5]+'.npy'); x0,y0=d['crop']['origin']; r=d['costmap']['res']
    h,w=c.shape
    I,J=np.meshgrid(np.arange(w),np.arange(h))
    X=x0+(I+.5)*r; Y=y0+(J+.5)*r
    win=(np.abs(X-BX)<=H+0.2)&(Y>=BY-H-0.2)&(Y<=BY+H+0.25)
    L=win&(c==254)
    n=int(L.sum())
    if n:
        ext=(X[L].min(),X[L].max(),Y[L].min(),Y[L].max())
    else: ext=(np.nan,)*4
    # inscribed region top over box columns
    cols={}
    for xq in (-12.95,-12.9,-12.6,-12.35):
        i=int((xq-x0)/r)
        if 0<=i<w:
            col=c[:,i]; ys=y0+(np.arange(h)+.5)*r
            m=(col>=253)&(ys<4.5)&(ys>3.0)
            cols[xq]=round(ys[m].max(),3) if m.any() else None
    # path y at x
    p=d['path']['poses_in_crop_xy_yawdeg']
    py={}
    for xq in (-13.1,-12.9,-12.6,-12.3):
        best=min(p,key=lambda q:abs(q[0]-xq)) if p else None
        py[xq]=round(best[1],3) if best and abs(best[0]-xq)<0.06 else None
    pose=d['pose']
    print(d['time'],'cm%.2f'%cm,'pst',d['path']['stamp'],'R(%.2f,%.2f)'%(pose['x'],pose['y']),'n254=%d'%n,
          'x[%.3f,%.3f] y[%.3f,%.3f]'%ext,'ins_top',[cols.get(k) for k in (-12.95,-12.9,-12.6,-12.35)],'path_y',[py[k] for k in (-13.1,-12.9,-12.6,-12.3)],
          'dup' if cm==last else '')
    last=cm
