#!/usr/bin/env python3
"""[09-24] 판 폴더의 poses.log 로 로봇 간 최소 중심거리와 0.73 m(몸체 간격 0.1 m) 미만 진입 횟수를 센다.

    python3 mindist.py <판 폴더> [<판 폴더> ...]

0.5 s 표본 기준이라 짧은 교행은 놓칠 수 있다. 진입 횟수는 "미만이 아니었다가 미만이 된" 순간을 센다.
"""
import sys, math, collections, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ab_compare as C   # [11-05] 자정 넘김 공통 (unwrap)
for d in sys.argv[1:]:
    t0=C.run_t0(d)
    snap=collections.defaultdict(dict)
    for l in open(d+'/poses.log'):
        p=l.split()
        if len(p)<4: continue
        snap[p[0][:10]][p[1]]=(float(p[2]),float(p[3]))
    mn=9; ev=0; prev=False; near=round(C.body_w(d)+0.10, 4)   # [O45 12-07] 몸체 폭 (RUN_INFO body_half, 없으면 0.63) + 0.10
    # [11-05] 예전: 'HH:MM:SS.m' 문자열 정렬 — 자정을 넘긴 판은 자정 뒤 표본이 앞으로 와 진입 횟수가 틀렸다. 편 초로 정렬한다.
    for t in sorted(snap, key=lambda k: C.unwrap(C.sod(k), t0)):
        r=snap[t]; ks=sorted(r); close=False
        for i in range(len(ks)):
            for j in range(i+1,len(ks)):
                dd=math.dist(r[ks[i]],r[ks[j]]); mn=min(mn,dd)
                if dd<near: close=True
        if close and not prev: ev+=1
        prev=close
    print(f"{d:16s} 최소중심거리 {mn:.2f} m  {near:.2f}m 미만 진입 {ev}회")
