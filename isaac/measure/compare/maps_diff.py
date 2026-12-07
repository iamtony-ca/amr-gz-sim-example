#!/usr/bin/env python3
"""[S9 항목 4] maps_probe.sh 출력 대조·판정 (읽기만). 컨테이너·호스트 어디서든 (표준 라이브러리만).

  python3 -B maps_diff.py <A> <B> [--expect-only-a 이름,…] [--expect-only-b 이름,…] [--expect-env]
      두 기록의 PID 를 (comm, node, 순번) 으로 짝짓고 .so 를 비교한다 (realpath 기준, sha 앞 16).
      줄: ONLY_A / ONLY_B <realpath>, SHA <realpath> a≠b, MOVED <이름> A=<경로> B=<경로> (같은 이름이 다른 곳에서 옴),
          ENV LD_PRELOAD A=… B=…, PID_ONLY_A / PID_ONLY_B <짝 키>.
      --expect-only-a / -b 에 준 이름 (basename) 의 ONLY 는 EXPECT, --expect-env 면 LD_PRELOAD 차이도 EXPECT.
      RESULT SAME (차이 0) | EXPECT (기대한 차이만) | DIFF. rc 0 = SAME·EXPECT, 1 = DIFF, 2 = 읽기 실패.
  python3 -B maps_diff.py --verdict <기록>
      한 기록 (현장 F38 수집 파일이 주 용도) 의 controller 묶음 .so 가 어디서 왔나:
        fork = <ws>/install|build/nav2_controller (amhs 포크 빌드 — SW 의 preload 없는 길과 같은 패키지)
        deb  = /opt/ros/<distro>/lib (deb — 차이는 preload 가 아니라 포크 대 deb, 따로 TODO)
        amr  = amr_controller 판 (같은 soname 이 잘못 풀림 — sim 이 preload 를 넣은 이유)
      VERDICT <fork|deb|amr|mixed|absent> 와 이름마다 한 줄. rc 0 (판정 줄을 냈으면).
"""
import argparse
import os
import sys

sys.dont_write_bytecode = True

# controller_server 가 쓰는 nav2_controller 묶음 (amr_controller 가 같은 soname 을 만든다 — AM amr_controller/CMakeLists.txt:25-34,62-69)
FAMILY = ('libcontroller_server_core.so', 'libposition_goal_checker.so', 'libsimple_goal_checker.so',
          'libstopped_goal_checker.so', 'libsimple_progress_checker.so', 'libpose_progress_checker.so')


def parse(path):
    hdr, pids, cur = {}, [], None
    with open(path, encoding='utf-8', errors='replace') as f:
        for ln in f:
            ln = ln.rstrip('\n')
            if ln.startswith('# maps_probe '):
                hdr['head'] = ln
            elif ln.startswith('pkg '):
                p = ln.split()
                hdr.setdefault('pkg', {})[p[1]] = p[2] if len(p) > 2 else ''
            elif ln.startswith('deb '):
                hdr.setdefault('deb', []).append(ln[4:])
            elif ln.startswith('== pid '):
                p = ln.split()
                cur = {'pid': p[2], 'comm': p[4], 'exe': p[6] if len(p) > 6 else '?', 'node': '-', 'env': {}, 'so': {}}
                pids.append(cur)
            elif cur is None:
                continue
            elif ln.startswith('ppkg '):
                p = ln.split()
                cur.setdefault('ppkg', {})[p[1]] = p[2] if len(p) > 2 else ''
            elif ln.startswith('penv '):
                cur.setdefault('penv', []).append(ln[5:])
            elif ln.startswith('node '):
                cur['node'] = ln[5:].strip() or '-'
            elif ln.startswith('cmdline '):
                cur['cmdline'] = ln[8:]
            elif ln.startswith('env '):
                k, _, v = ln[4:].partition('=') if ln.startswith('env LD_PRELOAD=') else (ln[4:].split(' ', 1)[0], '', ln[4:])
                cur['env'][k] = v
            elif ln.startswith('so '):
                p = ln.split()
                if len(p) >= 3:
                    cur['so'][p[2]] = p[3] if len(p) > 3 else ''
    return hdr, pids


def keyed(pids):
    out, seen = {}, {}
    for p in pids:
        b = (p['comm'], p['node'])
        i = seen.get(b, 0)
        seen[b] = i + 1
        out[f'{b[0]}/{b[1]}#{i}'] = p
    return out


def diff(a, b, exp_a, exp_b, exp_env):
    lines, bad = [], 0
    ka, kb = keyed(a), keyed(b)
    for k in sorted(set(ka) | set(kb)):
        if k not in kb or k not in ka:
            lines.append(f"PID_ONLY_{'A' if k in ka else 'B'} {k}")
            bad += 1
            continue
        pa, pb = ka[k], kb[k]
        lines.append(f"PAIR {k} pid A={pa['pid']} B={pb['pid']} so A={len(pa['so'])} B={len(pb['so'])}")
        ea, eb = pa['env'].get('LD_PRELOAD', '?'), pb['env'].get('LD_PRELOAD', '?')
        if ea != eb:
            lines.append(f"{'EXPECT' if exp_env else 'DIFF  '} ENV LD_PRELOAD A={ea} B={eb}")
            bad += not exp_env
        sa, sb = pa['so'], pb['so']
        na = {os.path.basename(x): x for x in sa}
        nb = {os.path.basename(x): x for x in sb}
        for r in sorted(set(sa) - set(sb)):
            n = os.path.basename(r)
            if n in nb:
                lines.append(f"DIFF   MOVED {n} A={r} B={nb[n]}")
                bad += 1
            elif n in exp_a:
                lines.append(f"EXPECT ONLY_A {r} {sa[r]}")
            else:
                lines.append(f"DIFF   ONLY_A {r} {sa[r]}")
                bad += 1
        for r in sorted(set(sb) - set(sa)):
            n = os.path.basename(r)
            if n in na:
                continue   # MOVED 는 위에서 한 번
            if n in exp_b:
                lines.append(f"EXPECT ONLY_B {r} {sb[r]}")
            else:
                lines.append(f"DIFF   ONLY_B {r} {sb[r]}")
                bad += 1
        for r in sorted(set(sa) & set(sb)):
            if sa[r] != sb[r]:
                lines.append(f"DIFF   SHA {r} A={sa[r]} B={sb[r]}")
                bad += 1
        same = len(set(sa) & set(sb)) - sum(1 for r in set(sa) & set(sb) if sa[r] != sb[r])
        lines.append(f"SAME   {k} 같은 .so {same}")
    n_exp = sum(1 for x in lines if x.startswith('EXPECT'))
    res = 'DIFF' if bad else ('EXPECT' if n_exp else 'SAME')
    lines.append(f"RESULT {res} (diff {bad}, expect {n_exp}, pairs {len(set(ka) & set(kb))})")
    return lines, bad


def where(r):
    if '/amr_controller/' in r:
        return 'amr'
    if '/nav2_controller/' in r and ('/install/' in r or '/build/' in r):
        return 'fork'
    if r.startswith('/opt/ros/'):
        return 'deb'
    return 'other'


def verdict(hdr, pids):
    lines, kinds = [], set()
    lines.append(f"HEAD {hdr.get('head', '?')}")
    for k, v in sorted((hdr.get('pkg') or {}).items()):
        lines.append(f"PKG {k} {v}")
    for d in hdr.get('deb') or []:
        lines.append(f"DEB {d}")
    for p in pids:
        lp = p['env'].get('LD_PRELOAD', '?')
        lines.append(f"PID {p['pid']} comm {p['comm']} node {p['node']} LD_PRELOAD={lp} so {len(p['so'])}")
        for k, v in sorted((p.get('ppkg') or {}).items()):
            lines.append(f"  ppkg {k} {v}")
        for v in p.get('penv') or []:
            lines.append(f"  penv {v}")
        for r, sha in sorted(p['so'].items()):
            if os.path.basename(r) in FAMILY:
                w = where(r)
                kinds.add(w)
                lines.append(f"  {w:5s} {os.path.basename(r)} {r} {sha}")
    if not kinds:
        v = 'absent'
    elif len(kinds) == 1:
        v = kinds.pop()
    else:
        v = 'mixed'
    lines.append(f"VERDICT {v} (fork = sim preload 없는 길과 같은 패키지 → preload·사본 없앰 / deb = 포크 대 deb 따로 TODO / "
                 f"amr = 같은 soname 이 amr_controller 로 풀림 / absent = 대상 PID 나 묶음 .so 없음 — comm·스택 확인)")
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('a')
    ap.add_argument('b', nargs='?')
    ap.add_argument('--verdict', action='store_true')
    ap.add_argument('--expect-only-a', default='')
    ap.add_argument('--expect-only-b', default='')
    ap.add_argument('--expect-env', action='store_true')
    a = ap.parse_args()
    try:
        ha, pa = parse(a.a)
        if not a.verdict:
            if not a.b:
                ap.error('B 가 없다 (--verdict 가 아니면 둘)')
            hb, pb = parse(a.b)
    except OSError as e:
        print(f'읽기 실패: {e}')
        sys.exit(2)
    if a.verdict:
        print('\n'.join(verdict(ha, pa)))
        sys.exit(0)
    print(f"A {ha.get('head', '?')}\nB {hb.get('head', '?')}")
    lines, bad = diff(pa, pb, {x for x in a.expect_only_a.split(',') if x}, {x for x in a.expect_only_b.split(',') if x}, a.expect_env)
    print('\n'.join(lines))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
