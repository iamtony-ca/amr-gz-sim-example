import json,sys,numpy as np,math
R=sys.argv[1]
for stem in sys.argv[2:]:
    d=json.load(open(f'{R}/{stem}.json')); a=np.load(f'{R}/{stem}.npy')
    ox,oy=d['crop']['origin']; res=d['costmap']['res']
    print('==',stem,'pose',round(d['pose']['x'],3),round(d['pose']['y'],3),round(d['pose']['yaw_deg'],1),'cm',d['costmap']['stamp'],'path stamp',d['path']['stamp'],a.dtype,a.shape)
    # region x -13.6..-11.9, y 3.0..4.95
    xs=np.arange(-13.6,-11.9,res); ys=np.arange(4.95,3.0,-res)
    for y in ys:
        j=int(math.floor((y-oy)/res)); row=''
        for x in xs:
            i=int(math.floor((x-ox)/res)); v=a[j,i]
            row+= '#' if v==254 else ('i' if v==253 else ('+' if v>=128 else ('.' if v>0 else ' ')))  if v!=255 else '?'
        print('%5.2f %s'%(y+res/2,row))
    # path points near box
    pts=[p for p in d['path']['poses_in_crop_xy_yawdeg'] if -13.8<p[0]<-11.6]
    print('path near box:',[(p[0],p[1]) for p in pts][:40])
