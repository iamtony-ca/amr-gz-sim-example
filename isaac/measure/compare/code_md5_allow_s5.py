#!/usr/bin/env python3
"""[S5 11-18] code_md5_allow.py 의 S5 판: 키마다 SR 안 경로 후보가 여럿 (공통 하네스 / 옛 Isaac 사본), 이름 바뀐 키는 [A만]/[B만].

  python3 -I code_md5_allow_s5.py <A 판> <B 판> --out allow.txt [--expect k1,k2] [--commit-a X] [--commit-b Y]

- 판·commit 찾기·git 읽기는 code_md5_allow.py 그대로 (import). 판 RUN_INFO 의 code_md5 줄의 **모든 키** 를 본다.
- 키마다 그 판 commit 에서 후보 경로를 차례로 열어 md5 앞 12 자가 RUN_INFO 값과 같은 경로를 고른다. 아무 후보도 안 맞으면 FAIL
  (판이 다른 판본으로 돌았다). 고른 경로를 보고에 남긴다.
- 허용: 두 판에 다 있고 md5 가 다른 키 → '^RUN_INFO\\| code_md5\\.<키>=' 한 줄, 한쪽에만 있는 키 → 같은 줄 (compare_runs 의 [A만]/[B만]).
  두 판 commit 사이 git diff 에 그 경로가 없는데 md5 가 다르면 FAIL. --expect 와 결과가 다르면 FAIL.
"""
import argparse, hashlib, os, re, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import code_md5_allow as C  # noqa: E402

H = 'mobile_robot_gz_sim/scripts/verify/harness/multi'
CAND = {
    'run_fleet.py': ['isaac/run_fleet.py'],
    'launch_multi.sh': [f'{H}/launch_multi.sh', 'isaac/harness/multi/launch_multi.sh'],
    'paths.sh': [f'{H}/paths.sh', 'isaac/harness/multi/paths.sh'],
    'fleet_relay_server.py': ['mobile_robot_gz_sim/scripts/verify/fleet_relay_server.py', 'isaac/harness/fleet_relay_server.py'],
    'isaac_field_stack.launch.py': ['isaac/harness/launch/isaac_field_stack.launch.py'],
    'field_stack.launch.py': ['mobile_robot_gz_sim/launch/field_stack.launch.py'],
    'simulation.launch.py': ['mobile_robot_gz_sim/launch/simulation.launch.py'],
    'sim_backend_isaac.sh': [f'{H}/sim_backend_isaac.sh'],
    'sim_backend_gz.sh': [f'{H}/sim_backend_gz.sh'],
}


def show(repo, commit, path):
    env = dict(os.environ, GIT_OPTIONAL_LOCKS='0', LC_ALL='C')
    r = subprocess.run(['git', '-C', repo, '--no-optional-locks', 'show', f'{commit}:{path}'], capture_output=True, env=env)
    return r.stdout if r.returncode == 0 else None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('a'); ap.add_argument('b'); ap.add_argument('--out', required=True)
    ap.add_argument('--expect', default=None); ap.add_argument('--repo', default=C.MP.sr())
    ap.add_argument('--commit-a'); ap.add_argument('--commit-b')
    o = ap.parse_args()
    fail, rep, commits = [], [], {}
    for tag, run, given in (('A', o.a, o.commit_a), ('B', o.b, o.commit_b)):
        if given:
            commits[tag] = C.git(o.repo, 'rev-parse', given).strip(); rep.append(f'{tag} commit {commits[tag][:12]} (인자)'); continue
        c, src = C.run_commit(run)
        if c is None:
            sys.exit(f'[code_md5_allow_s5] {tag}: {src}')
        if c[1] != 0:
            fail.append(f'{tag} sync 때 SR dirty={c[1]}')
        commits[tag] = c[0]; rep.append(f'{tag} commit {c[0][:12]} dirty={c[1]} ({src})')
    md5 = {}
    for tag, run in (('A', o.a), ('B', o.b)):
        try:
            md5[tag] = C.run_md5(run)
        except SystemExit as e:   # code_md5 줄이 없는 옛 판 (gz R4) → 키 없음 = B 키는 모두 [B만]
            md5[tag] = {}; rep.append(f'{tag} {e}')
    changed = set(C.git(o.repo, 'diff', '--name-only', commits['A'], commits['B']).split())
    chosen = {}
    for tag in ('A', 'B'):
        for key, got in md5[tag].items():
            if key not in CAND:
                fail.append(f'{tag} 모르는 키 {key}'); continue
            hit = None
            for p in CAND[key]:
                b = show(o.repo, commits[tag], p)
                if b is not None and hashlib.md5(b).hexdigest()[:12] == got:
                    hit = p; break
            chosen[(tag, key)] = hit
            rep.append(f'{tag} {key:28s} {got} ← {hit or "맞는 후보 없음"}')
            if not hit:
                fail.append(f'{tag} {key}: RUN_INFO {got} 와 같은 파일이 commit {commits[tag][:12]} 후보 {CAND[key]} 에 없다')
    allow = []
    for key in sorted(set(md5['A']) | set(md5['B'])):
        a, b = md5['A'].get(key), md5['B'].get(key)
        if a is None or b is None:
            allow.append(key); rep.append(f'  {key}: {"B만" if a is None else "A만"}'); continue
        if a != b:
            pa, pb = chosen.get(('A', key)), chosen.get(('B', key))
            if pa == pb and pa and pa not in changed:
                fail.append(f'{key}: md5 다른데 git diff 에 {pa} 가 없다')
            allow.append(key); rep.append(f'  {key}: 바뀜 ({pa} → {pb})')
    if o.expect is not None:
        exp = sorted(k for k in o.expect.split(',') if k)
        if exp != sorted(allow):
            fail.append(f'--expect {exp} != 결과 {sorted(allow)}')
    with open(o.out, 'w') as f:
        f.write(f'# code_md5_allow_s5.py {commits["A"][:12]}..{commits["B"][:12]}  A={o.a}  B={o.b}\n')
        for k in allow:
            f.write('^RUN_INFO\\| code_md5\\.' + re.escape(k).replace('\\_', '_') + '=\n')
    print('\n'.join(rep)); print(f'allow: {allow} → {o.out}')
    if fail:
        print('FAIL\n  ' + '\n  '.join(fail)); return 1
    print('OK'); return 0


if __name__ == '__main__':
    sys.exit(main())
