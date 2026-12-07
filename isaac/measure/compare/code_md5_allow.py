#!/usr/bin/env python3
"""[S4·S5 11-18, 정리 11-18: isaac/measure/compare 로 옮김] code_md5 허용 목록을 git diff 에서 만든다 (S4REST_S5_DESIGN.md 2.4절).

  python3 -I code_md5_allow.py <A 판> <B 판> --out allow_code.txt [--expect run_fleet.py,...] [--repo SR]

- 판 = sim_ws/results/runs/<이름>/n<N> (RUN_INFO 의 'code_md5 ...' 줄).
- 판의 SR commit = sim_ws/results/scale/<이름>/precheck.txt 의 'SYNC_INFO: source amr-gz-sim-example head=<sha>'
  (없으면 --commit-a/--commit-b). dirty_files 가 0 이 아니면 FAIL (commit 파일로 md5 를 다시 잴 수 없다).
- 다섯 키 (run_fleet.py, launch_multi.sh, paths.sh, fleet_relay_server.py, isaac_field_stack.launch.py) 마다
  1. 판 RUN_INFO 의 md5 가 그 판 commit 의 파일 md5 (앞 12 자) 와 같은지 → 다르면 FAIL (판이 다른 판본으로 돌았다)
  2. git diff --name-only <A> <B> 에 그 파일이 있으면 허용 줄 '^RUN_INFO\\| code_md5\\.<키>=' 를 쓴다
  3. --expect (손으로 쓴 목록) 와 2 의 결과가 다르면 FAIL
- git 은 읽기만 (GIT_OPTIONAL_LOCKS=0, --no-optional-locks). rc 0 = OK, 1 = FAIL, 2 = 인자·입력 오류.
"""
import argparse
import hashlib
import os
import re
import subprocess
import sys

KEYS = {   # code_md5 키 → SR 안 경로 (isaac/harness/multi/launch_multi.sh:45 의 _isf_md5 대상)
    'run_fleet.py': 'isaac/run_fleet.py',
    'launch_multi.sh': 'isaac/harness/multi/launch_multi.sh',
    'paths.sh': 'isaac/harness/multi/paths.sh',
    'fleet_relay_server.py': 'isaac/harness/fleet_relay_server.py',
    'isaac_field_stack.launch.py': 'isaac/harness/launch/isaac_field_stack.launch.py',
}
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import measure_paths as MP  # noqa: E402
W = MP.work()   # [정리 11-18] SIM_WORK 또는 이 파일 위치 (옛: 자기 위치 4 단계 위 = IFW 안이어야 맞았다)


def git(repo, *a, binary=False):
    env = dict(os.environ, GIT_OPTIONAL_LOCKS='0', LC_ALL='C')
    r = subprocess.run(['git', '-C', repo, '--no-optional-locks', *a], capture_output=True, env=env)
    if r.returncode:
        sys.exit(f'[code_md5_allow] git {" ".join(a)}: {r.stderr.decode(errors="replace").strip()}')
    return r.stdout if binary else r.stdout.decode()


def run_md5(run):
    p = os.path.join(run, 'RUN_INFO')
    for line in open(p, encoding='utf-8', errors='replace'):
        if line.startswith('code_md5 '):
            return dict(kv.split('=', 1) for kv in line.split()[1:])
    sys.exit(f'[code_md5_allow] code_md5 줄 없음: {p}')


def run_commit(run):
    # runs/<이름>/n<N> → scale/<이름>/precheck.txt
    name = os.path.basename(os.path.dirname(os.path.abspath(run)))
    res = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(run))))
    p = os.path.join(res, 'scale', name, 'precheck.txt')
    if not os.path.isfile(p):
        return None, f'precheck 없음: {p}'
    m = re.search(r'source amr-gz-sim-example head=([0-9a-f]{40}) branch=\S+ dirty_files=(\d+)', open(p).read())
    if not m:
        return None, f'SYNC_INFO head 줄 없음: {p}'
    return (m.group(1), int(m.group(2))), p


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('a'); ap.add_argument('b')
    ap.add_argument('--out', required=True)
    ap.add_argument('--expect', default=None, help='손으로 쓴 허용 키 (쉼표). 빈 문자열 = 허용 없음')
    ap.add_argument('--repo', default=MP.sr())
    ap.add_argument('--commit-a'); ap.add_argument('--commit-b')
    o = ap.parse_args()
    fail = []
    rep = []
    commits = {}
    for tag, run, given in (('A', o.a, o.commit_a), ('B', o.b, o.commit_b)):
        if given:
            commits[tag] = git(o.repo, 'rev-parse', given).strip()
            rep.append(f'{tag} commit {commits[tag][:12]} (인자)')
            continue
        c, src = run_commit(run)
        if c is None:
            sys.stderr.write(f'[code_md5_allow] {tag}: {src} (--commit-{tag.lower()} 로 줄 것)\n'); sys.exit(2)
        if c[1] != 0:
            fail.append(f'{tag} 판 sync 때 SR dirty_files={c[1]} — commit 파일로 md5 를 잴 수 없다 ({src})')
        commits[tag] = c[0]
        rep.append(f'{tag} commit {c[0][:12]} dirty={c[1]} ({src})')
    md5 = {'A': run_md5(o.a), 'B': run_md5(o.b)}
    changed_files = set(git(o.repo, 'diff', '--name-only', commits['A'], commits['B']).split())
    allow = []
    for key, path in KEYS.items():
        for tag in ('A', 'B'):
            want = hashlib.md5(git(o.repo, 'show', f'{commits[tag]}:{path}', binary=True)).hexdigest()[:12]
            got = md5[tag].get(key, '-')
            ok = got == want
            rep.append(f'{tag} {key:28s} RUN_INFO {got} commit {want} {"OK" if ok else "FAIL"}')
            if not ok:
                fail.append(f'{tag} {key}: RUN_INFO {got} != commit {commits[tag][:12]}:{path} {want}')
        ch = path in changed_files
        if ch != (md5['A'].get(key) != md5['B'].get(key)):
            fail.append(f'{key}: git diff 는 {"바뀜" if ch else "같음"} 인데 RUN_INFO md5 는 {"같음" if ch else "다름"}')
        if ch:
            allow.append(key)
    extra = sorted(set(md5['A']) ^ set(md5['B']) | (set(md5['B']) - set(KEYS)))
    if extra:
        fail.append(f'모르는·한쪽만 있는 키: {extra} (S5 의 이름 바뀜은 [A만]/[B만] 줄을 손으로)')
    if o.expect is not None:
        exp = sorted(k for k in o.expect.split(',') if k)
        if exp != sorted(allow):
            fail.append(f'--expect {exp} != git diff {sorted(allow)}')
    with open(o.out, 'w') as f:
        f.write(f'# code_md5_allow.py {commits["A"][:12]}..{commits["B"][:12]}  A={o.a}  B={o.b}\n')
        f.write('# git diff 에서 만든 code_md5 허용 (S4REST_S5_DESIGN.md 2.4절). 바뀐 키만 한 줄씩\n')
        for k in allow:
            f.write('^RUN_INFO\\| code_md5\\.' + re.escape(k).replace('\\_', '_') + '=\n')
    print('\n'.join(rep))
    print(f'changed: {allow or "없음"} → {o.out}')
    if fail:
        print('FAIL\n  ' + '\n  '.join(fail)); return 1
    print('OK'); return 0


if __name__ == '__main__':
    sys.exit(main())
