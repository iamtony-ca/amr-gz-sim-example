#!/usr/bin/env python3
"""[09-27] 판마다 로봇별 최장 무이동 시간 (gz 참값 poses.log). tangle_rate.py 는 여러 대 엉킴만 세서 한 대가 혼자 끼어 멈춘 경우를 놓친다 (DK3 r1 38.6 분을 "최장정지 0분" 으로 보고).
    python3 longest_still.py <판 폴더>...   — 첫 2분(출발 대기) 제외, 5 cm 안에 머문 시간, 5분 넘으면 위치 표시
"""
import sys
def sec(t): h,m,s=t.split(':'); return int(h)*3600+int(m)*60+float(s)
for path in sys.argv[1:]:
    # [09-28] 자정을 넘긴 판: 첫 시각보다 1시간 넘게 이른 시각은 다음 날로 본다 (판 길이 < 1 h)
    with open(path+'/poses.log') as _f:
        _first=_f.readline().split()
    _T0=sec(_first[0]) if _first else 0.0
    def sec(t, _s=sec, _T0=_T0):
        v=_s(t); return v+86400 if v < _T0-3600 else v
    rows={}
    for l in open(path+'/poses.log'):
        p=l.split()
        if len(p)<5: continue
        rows.setdefault(p[1],[]).append((p[0],float(p[2]),float(p[3])))
    out=[]
    for r,v in sorted(rows.items()):
        v=v[240:]  # 첫 2분(출발 대기) 제외
        best=(0,None);st=0
        for i in range(1,len(v)):
            if abs(v[i][1]-v[st][1])>0.05 or abs(v[i][2]-v[st][2])>0.05: st=i
            d=sec(v[i][0])-sec(v[st][0])
            if d>best[0]: best=(d,v[st])
        out.append(f"{r} {best[0]/60:.1f}분" + (f"@({best[1][1]:.1f},{best[1][2]:.1f})" if best[0]>300 else ""))
    print(path.split('/')[-1], ' '.join(out))
