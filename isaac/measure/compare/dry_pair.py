#!/usr/bin/env python3
"""[dev30b 11-18] 같은 commit 의 dry 두 판 (계획 이름만 다름) 비교. 이름·시각·pid 를 정규화한다.
  python3 -I dry_pair.py <A 폴더> <B 폴더> <A 이름> <B 이름>"""
import os, re, sys
a, b, an, bn = sys.argv[1:5]
def norm(t, n):
    t = t.replace(n, '<N>')
    t = re.sub(r'"written": "[^"]*"', '<WR>', t)
    t = re.sub(r'gz_partition=sim_\S+', '<P>', t)
    t = re.sub(r'\d{4}-\d\d-\d\d[ T]\d\d:\d\d:\d\d(\.\d+)?', '<T>', t)
    t = re.sub(r'\b\d\d:\d\d:\d\d\b', '<t>', t)
    return t
def files(r):
    return sorted(os.path.relpath(os.path.join(d, f), r) for d, _, fs in os.walk(r) for f in fs)
fa, fb = files(a), files(b); nd = 0
for f in fa:
    g = f.replace(an, bn)
    if g not in fb: print('ONLY A', f); nd += 1; continue
    x = norm(open(os.path.join(a, f), errors='replace').read(), an).splitlines()
    y = norm(open(os.path.join(b, g), errors='replace').read(), bn).splitlines()
    if x != y:
        nd += 1; print('DIFF', f)
        for i, (p, q) in enumerate(zip(x, y)):
            if p != q: print('  -', p[:300]); print('  +', q[:300])
        if len(x) != len(y): print('  줄 수', len(x), len(y))
for g in fb:
    if g.replace(bn, an) not in fa: print('ONLY B', g); nd += 1
print('RESULT', 'SAME' if nd == 0 else f'{nd} 파일 다름')
