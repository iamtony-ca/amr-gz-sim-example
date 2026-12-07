import json,numpy as np,math,sys
sys.path.insert(0,'.')
from geo import *
R=sys.argv[1]
for stem in sys.argv[2:]:
    d=json.load(open(R+'/'+stem+'.json')); a=np.load(R+'/'+stem+'.npy')
    ox,oy=d['crop']['origin']; res=d['costmap']['res']
    x,y,th=d['pose']['x'],d['pose']['y'],math.radians(d['pose']['yaw_deg'])
    jj,ii=np.where(a==254)
    best=9;cnt={0:0,0.02:0,0.05:0}
    for r,i in zip(jj,ii):
        cx,cy=ox+(i+0.5)*res,oy+(r+0.5)*res
        if abs(cx-x)>0.8 or abs(cy-y)>0.8: continue
        sq=[(cx-res/2,cy-res/2),(cx+res/2,cy-res/2),(cx+res/2,cy+res/2),(cx-res/2,cy+res/2)]
        best=min(best,pdist(fp(x,y,th),sq))
        for m in cnt:
            P=fp(x,y,th,HW+m)
            s=[((P[(k+1)%4][0]-P[k][0])*(cy-P[k][1])-(P[(k+1)%4][1]-P[k][1])*(cx-P[k][0])) for k in range(4)]
            cnt[m]+= all(v<=0 for v in s) or all(v>=0 for v in s)
    print(stem,'probe self_fix',d['self']['fix'],'| min dist raw fp to lethal cell square %.3f'%best,'| lethal centres inside fp+margin',cnt)
