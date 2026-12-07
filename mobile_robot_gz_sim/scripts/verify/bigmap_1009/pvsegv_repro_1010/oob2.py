import sys
sys.argv=[sys.argv[0]]+sys.argv[1:]
exec(open('oob.py').read().split('run=sys.argv[1]')[0])
run,t0,t1=sys.argv[1:4]
for l in open(run+'/poses.log'):
    p=l.split()
    if len(p)<5 or p[1]!='r1' or not (t0<=p[0]<=t1): continue
    b,n,cd=oob(float(p[2]),float(p[3]),float(p[4]))
    print(p[0],p[2],p[3],p[4],'maxOOB',b,'n',n)
