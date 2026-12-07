#!/usr/bin/env python3
"""[S9 T2] dry 판 한 계획의 판정 (컨테이너 isaac-sim, dry_run.sh 가 부른다). 읽기만 한다.
  python3 -B -I dry_check.py <dry 이름표 폴더> <계획> [run_plan rc]
  계획 폴더의 plan.txt 실행 줄마다 (첫 칸 = 판 폴더):
    <판>/DRY_CMDS 있음, 'world ' 줄 1, 'robot ' 줄 수 = robots.json 로봇 수,
    <판>/launch.log 에 'dry 끝' 있고 '중단' 없음, queue.log 의 'dry 끝 (launch_multi rc N)' 이 0.
  출력 한 줄: 'lm_rc=<판마다 rc, 쉼표> dry=OK' 또는 'dry=FAIL(<이유>; ...)'. rc 0 = OK, 1 = FAIL.
  옛 rc.txt 의 rc= 는 run_plan.sh rc 라 launch_multi 가 멈춰도 0 이었다 (HIST/exec_s7_s8/INTEGRATE.md:144)."""
import json
import os
import re
import sys

out, plan = sys.argv[1], sys.argv[2]
rp_rc = sys.argv[3] if len(sys.argv) > 3 else None
P = os.path.join(out, plan)
why, lm = [], []


def read(p):
    try:
        with open(p, encoding='utf-8', errors='replace') as f:
            return f.read()
    except OSError:
        return None


if rp_rc not in (None, '0'):
    why.append(f'run_plan rc {rp_rc}')
pt = read(os.path.join(P, 'plan.txt'))
runs = [ln.split()[0] for ln in (pt or '').splitlines() if ln.strip() and not ln.startswith('#')]
if pt is None:
    why.append('plan.txt 없음')
elif not runs:
    why.append('실행 줄 0')
q = read(os.path.join(P, 'queue.log')) or ''
for d in runs:
    b = os.path.basename(d.rstrip('/'))
    m = re.search(r'dry 끝 \(launch_multi rc (\d+)\) → ' + re.escape(d.rstrip('/')) + r'/DRY_CMDS', q)
    lm.append(m.group(1) if m else '-')
    if m and m.group(1) != '0':
        why.append(f'{b}: launch_multi rc {m.group(1)}')
    elif not m:
        why.append(f'{b}: queue.log 에 launch_multi rc 없음')
    c = read(os.path.join(d, 'DRY_CMDS'))
    if c is None:
        why.append(f'{b}: DRY_CMDS 없음')
        continue
    lines = c.splitlines()
    nw = sum(1 for x in lines if x.startswith('world '))
    nr = sum(1 for x in lines if x.startswith('robot '))
    if nw != 1:
        why.append(f'{b}: world {nw}≠1')
    try:
        with open(os.path.join(d, 'robots.json')) as f:
            nj = len(json.load(f)['robots'])
    except (OSError, ValueError, KeyError, TypeError) as e:
        nj = None
        why.append(f'{b}: robots.json ({type(e).__name__})')
    if nj is not None and nr != nj:
        why.append(f'{b}: robot {nr}≠{nj}')
    lg = read(os.path.join(d, 'launch.log'))
    if lg is None:
        why.append(f'{b}: launch.log 없음')
    else:
        if 'dry 끝' not in lg:
            why.append(f'{b}: launch.log dry 끝 없음')
        if '중단' in lg:
            why.append(f'{b}: launch.log 중단')
print(f"lm_rc={','.join(lm) or '-'} dry=" + ('OK' if not why else 'FAIL(' + '; '.join(why) + ')'))
sys.exit(1 if why else 0)
