#!/usr/bin/env python3
"""[isaac_fleet_ws carto] 한 판(ISF_RUN 표식) 의 ROS 노드 프로세스별 CPU 를 /proc 에서 읽기만 해서 기록한다 (아무것도 죽이지 않음).
  python3 node_cpu.py --run <판 폴더> --out <판>/node_cpu.jsonl [--period 10] [--sec 0]
  python3 node_cpu.py --summary <판>/node_cpu.jsonl [--skip-sec 120]
CPU % 는 1코어 = 100 (utime+stime 증가 / 경과 시간). 이름은 /proc/<pid>/cmdline 의 실행 파일 이름 (+ --ros-args 의 __node).
"""
import argparse, json, os, sys, time

ap = argparse.ArgumentParser()
ap.add_argument('--run', default=None); ap.add_argument('--out', default=None)
ap.add_argument('--period', type=float, default=10.0); ap.add_argument('--sec', type=float, default=0.0)
ap.add_argument('--summary', default=None); ap.add_argument('--skip-sec', type=float, default=120.0)
a = ap.parse_args()
HZ = os.sysconf('SC_CLK_TCK')


def summarize(path, skip):
    rows = [json.loads(l) for l in open(path) if l.strip()]
    if not rows:
        return {}
    t0 = rows[0]['wall']; rows = [r for r in rows if r['wall'] - t0 >= skip]
    acc = {}
    for r in rows:
        for k, v in r['cpu'].items():
            acc.setdefault(k, []).append(v)
    return {k: {'mean': round(sum(v) / len(v), 2), 'max': round(max(v), 2), 'n': len(v)}
            for k, v in sorted(acc.items(), key=lambda kv: -sum(kv[1]) / len(kv[1]))}


if a.summary:
    print(json.dumps(summarize(a.summary, a.skip_sec), indent=1))
    sys.exit(0)

want = f'ISF_RUN={os.path.abspath(a.run)}'.encode()


def procs():
    out = {}
    for p in os.listdir('/proc'):
        if not p.isdigit() or int(p) == os.getpid():
            continue
        try:
            env = open(f'/proc/{p}/environ', 'rb').read().split(b'\0')
            if want not in env:
                continue
            cmd = open(f'/proc/{p}/cmdline', 'rb').read().split(b'\0')
            st = open(f'/proc/{p}/stat').read()
            f = st[st.rindex(')') + 2:].split()
            ticks = int(f[11]) + int(f[12])
        except OSError:
            continue
        args = [c.decode(errors='replace') for c in cmd if c]
        if not args:
            continue
        exe = os.path.basename(args[0])
        if exe.startswith('python') and len(args) > 1:
            exe = os.path.basename(args[1])
        node = next((x.split(':=', 1)[1] for x in args if x.startswith('__node:=')), None)
        out[int(p)] = (f'{exe}' + (f'[{node}]' if node else ''), ticks)
    return out


o = open(a.out, 'a', buffering=1)
prev = procs(); tp = time.time(); t0 = tp
while a.sec <= 0 or time.time() - t0 < a.sec:
    time.sleep(a.period)
    cur = procs(); tc = time.time(); dt = tc - tp
    cpu = {}
    for pid, (name, ticks) in cur.items():
        if pid in prev:
            key = f'{name}'
            cpu[key] = round(cpu.get(key, 0.0) + 100.0 * (ticks - prev[pid][1]) / HZ / dt, 2)
    o.write(json.dumps({'wall': round(tc, 1), 'cpu': cpu, 'nproc': len(cur)}) + '\n')
    prev, tp = cur, tc
