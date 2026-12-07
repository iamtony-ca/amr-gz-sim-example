import json,sys,numpy as np
fn=sys.argv[1]; d=json.load(open(fn)); c=np.load(fn[:-5]+'.npy')
x0,y0=d['crop']['origin']; r=d['costmap']['res']
X0,X1,Y0,Y1=[float(v) for v in sys.argv[2:6]] if len(sys.argv)>5 else (-13.6,-11.8,3.0,5.1)
path=d['path']['poses_in_crop_xy_yawdeg']
pc=set()
for x,y,_ in path:
    pc.add((int((x-x0)/r),int((y-y0)/r)))
px,py=d['pose']['x'],d['pose']['y']
print(d['time'],'cm',d['costmap']['stamp'],'path',d['path']['stamp'],'pose',round(px,3),round(py,3),round(d['pose']['yaw_deg'],1))
i_lo=int(round((X0-x0)/r)); i_hi=int(round((X1-x0)/r)); j_lo=int(round((Y0-y0)/r)); j_hi=int(round((Y1-y0)/r))
print('       '+''.join(str(abs(int(round((x0+(i+.5)*r)*100)))%10) if False else ('|' if abs(x0+i*r+12.9)<1e-3 or abs(x0+i*r+12.3)<1e-3 else ' ') for i in range(i_lo,i_hi)))
for j in range(j_hi-1,j_lo-1,-1):
    yc=y0+(j+.5)*r; row=''
    for i in range(i_lo,i_hi):
        v=c[j,i]
        if (i,j)==(int((px-x0)/r),int((py-y0)/r)): ch='R'
        elif (i,j) in pc: ch='*' if v<253 else ('X' if v==254 else '@')
        elif v==254: ch='#'
        elif v==253: ch='+'
        elif v==255: ch='?'
        elif v>=128: ch=':'
        elif v>0: ch='.'
        else: ch=' '
        row+=ch
    print('%6.3f %s'%(yc,row))
