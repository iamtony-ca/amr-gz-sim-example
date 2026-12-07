import json,sys,datetime
f=sys.argv[1]; t0=float(sys.argv[2]); t1=float(sys.argv[3])
for l in open(f):
    d=json.loads(l)
    if d.get('type')!='tick': continue
    t=d['t']
    if not(t0<=t<=t1): continue
    ts=datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]
    b=d['boxes'][0] if d['boxes'] else {}
    pc=d['path_centre']
    print(ts, 'cm%.2f'%d['cm_stamp'] if d['cm_stamp'] else '', 'xy(%.2f,%.2f,%.0f)'%(d['x'],d['y'],d['yaw_deg']), 'pathn',d['path_n'],'page',d['path_age'],
      'box253/254', b.get('n253'),b.get('n254'),'dsurf',b.get('d_surface'),'self254',b.get('in_fix_self_254'),
      'pc',pc['cells'],pc['n253'],pc['n254'],pc['first254_m'], 'fix',d['fix'],d['fix_skip'],d['fix_hit_dist'], 'dump', (d['dump'] or '')[-30:] if isinstance(d['dump'],str) else d['dump'])
