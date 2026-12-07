import json,sys,glob,os,math,importlib.util
S=os.path.dirname(os.path.abspath(__file__))
spec=importlib.util.spec_from_file_location('l2',S+'/laps2.py')
src=open(S+'/laps2.py').read().split('# passes')[0]
run=sys.argv[1]; tag=sys.argv[2]
g={'__file__':S+'/x.py'}; sys.argv=[None,run,'0','x']; exec(src,g)
rows=json.load(open(S+'/rows_%s.json'%tag))
metas=g['metas']
for r in rows:
    pst=r['pst']
    same=[d for d in metas if d['path']['stamp']==pst and d['boxes']]
    poses={}
    for d in same:
        for q in d['path']['poses_in_crop_xy_yawdeg']: poses[(q[0],q[1])]=q
    poses=sorted(poses.values())
    rp=[d for d in metas if d['costmap']['stamp']<=pst and d['boxes']][-1]
    cells=g['box_cells'](rp)
    col=[c for c in cells if c[0]<=-12.9]
    if not col: continue
    xr=max(a for a,b in col); yt=max(b for a,b in col)
    synth=cells+[(round(xr+0.05*i,3),yt) for i in range(1,12)]
    pc=g['path_clear'](poses,synth)
    # closest-approach geometry: where on footprint
    print(tag,r['lap'],'pc_r %.3f -> with synthetic top face %.3f (delta %.3f) | pc_b %.3f gap %.3f | closest pose %s'%(r['pc_r'],pc[0],pc[0]-r['pc_r'],r['pc_b'],r['gap'],pc[1]))
