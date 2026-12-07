#!/usr/bin/env python3
"""[S5 11-18, 정리 11-18: isaac/measure/compare, 뿌리 SIM_DRY_ROOT] dry 판 두 묶음 비교: dry_diff.py <A 이름표|폴더> <B 이름표|폴더> [--map 'RE=>REPL']... [--skip GLOB]...
  sim_ws/results/dry/<이름표>/<계획>/... 의 텍스트 파일을 정규화해 줄 단위 diff. START·DRY_MARK·*.out·rc.txt 는 뺀다.
  정규화: dry/<이름표> → <DRY>, HH:MM:SS(.ms) → <T>, 날짜 → <D>, 컨테이너·호스트 볼륨 표기 → <W>. --map 으로 더 (두 쪽 다).
  출력: 파일마다 'ONLY_A/ONLY_B/DIFF' 와 diff 줄. rc 0 = 같음, 1 = 다름."""
import argparse, difflib, fnmatch, os, re, sys
ap = argparse.ArgumentParser(); ap.add_argument('a'); ap.add_argument('b')
ap.add_argument('--map', action='append', default=[]); ap.add_argument('--skip', action='append', default=[])
a = ap.parse_args()
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import measure_paths as MP  # noqa: E402
ROOT = MP.dry_root()   # [정리 11-18] SIM_DRY_ROOT, 기본 SW/results/dry (옛: 고정 경로 두 표기)
def root(x): return x if x.startswith('/') else os.path.join(ROOT, x)
A, B = root(a.a), root(a.b)
SKIP = ['*/START', '*/DRY_MARK', '*.out', 'rc.txt'] + a.skip
maps = [(re.compile(m.split('=>', 1)[0]), m.split('=>', 1)[1]) for m in a.map]
def files(r):
    out = {}
    for d, _, fs in os.walk(r):
        for f in fs:
            p = os.path.relpath(os.path.join(d, f), r)
            if any(fnmatch.fnmatch(p, g) or fnmatch.fnmatch('/' + p, g) for g in SKIP): continue
            out[p] = os.path.join(d, f)
    return out
def norm(path, lab):
    try: s = open(path, encoding='utf-8', errors='replace').read()
    except OSError as e: return [f'<unreadable {e}>']
    s = re.sub(r'/home/[^/\s]+/docker/[^/\s]+/volume', '<W>', s).replace('/isaac-sim/volume', '<W>')
    s = s.replace(f'<W>/work/sim_ws/results/dry/{lab}', '<DRY>')
    s = re.sub(r'\b\d\d:\d\d:\d\d(\.\d+)?\b', '<T>', s); s = re.sub(r'\b20\d\d-\d\d-\d\d\b', '<D>', s)
    for rx, rp in maps: s = rx.sub(rp, s)
    return s.splitlines()
fa, fb = files(A), files(B); la, lb = os.path.basename(A), os.path.basename(B); bad = 0
for p in sorted(set(fa) | set(fb)):
    if p not in fb: print(f'ONLY_A {p}'); bad = 1; continue
    if p not in fa: print(f'ONLY_B {p}'); bad = 1; continue
    x, y = norm(fa[p], la), norm(fb[p], lb)
    if x != y:
        bad = 1; print(f'DIFF {p}')
        for l in difflib.unified_diff(x, y, lineterm='', n=0):
            if l.startswith(('---', '+++', '@@')): continue
            print('   ' + l[:400])
print('RESULT', 'SAME' if not bad else 'DIFF'); sys.exit(bad)
