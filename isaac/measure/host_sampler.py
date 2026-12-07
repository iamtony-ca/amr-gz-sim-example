#!/usr/bin/env python3
"""[isaac_fleet_ws Measure] 호스트 쪽 표본기 (호스트에서 tony 로 실행, 표준 라이브러리만).

  python3 -I host_sampler.py --out <폴더> [--period 10] [--slow 60] [--duration 0]

10 s 마다
  host.csv : t, host_cpu(%), load1, freq_avg, freq_min (MHz), mem_avail_mb,
             cg_<컨테이너> (cgroup cpu.stat usage_usec 증분 → 호스트 %, 100 % = 20 코어), cg_nonctr (= host - 컨테이너 합)
  proc.csv : t, cat, label, pid, cpu (코어 1개 = 100), rss_mb — isaac-sim-620 cgroup 의 프로세스만, 범주별
60 s 마다
  slow.log : docker stats --no-stream, top -b -n1 상위, nvidia-smi
  gpu.csv  : t, util, mem_used_mb, power_w
  flags.log: 오염 판정 — 다른 컨테이너 (ros2-jazzy, isaacism-blog …) 1분 CPU > 3 % (호스트), 또는 ros2-jazzy 에
             'gz sim' / 'ros2 launch' / 'ign gazebo' 프로세스가 새로 생기면 CONTAMINATED 줄.
범주 (gz 기준선 pw_analyze.py 와 같은 규칙 + Isaac):
  isaac_kit  (run_fleet.py 를 돌리는 Isaac Sim python),  amhs/field nodes, nav2+loc, harness_probes, fleet_relay, ros2_launch, other
"""
import argparse, glob, json, os, subprocess, sys, time

HZ = os.sysconf('SC_CLK_TCK')
PAGE = os.sysconf('SC_PAGE_SIZE')
NCPU = os.cpu_count() or 20

AMHS = ('fleet_decision_node', 'navigation_manager_node', 'robot_status_manager', 'nav_safety_manager_node',
        'roi_range_manager_node', 'nav_stuck_manager_node', 'path_validator_node', 'winros_bridge',
        'velocity_modifier', 'three_scan_merger_node', 'collision_detector', 'safety_plc_sim', 'tracked_pose_sim',
        # 실제 실행 파일 이름 (Isaac 판에서 확인)
        'robot_status_manager_node', 'winros_bridge_node', 'velocity_modifier_node', 'safety_plc_sim.py', 'tracked_pose_sim.py',
        'collision_detector_node')
HARN = ('sim_metrics_recorder.py', 'deviation_probe.py', 'cmdvel_probe.py', 'longrun_watch.py', 'pose_logger.py',
        'res_monitor.py', 'box_helper.py')


def containers():
    out = {}
    try:
        r = subprocess.run(['docker', 'ps', '--no-trunc', '--format', '{{.Names}} {{.ID}}'],
                           capture_output=True, text=True, timeout=20)
        for l in r.stdout.split('\n'):
            p = l.split()
            if len(p) == 2:
                out[p[0]] = p[1]
    except Exception:
        pass
    return out


def cg_usage(cid):
    try:
        for l in open(f'/sys/fs/cgroup/system.slice/docker-{cid}.scope/cpu.stat'):
            if l.startswith('usage_usec'):
                return int(l.split()[1])
    except OSError:
        return None


def host_cpu():
    v = [int(x) for x in open('/proc/stat').readline().split()[1:]]
    return sum(v), v[3] + v[4]


def freq():
    f = []
    for p in glob.glob('/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq'):
        try:
            f.append(int(open(p).read()) / 1000)
        except (OSError, ValueError):
            pass
    return (sum(f) / len(f), min(f)) if f else (0, 0)


def mem_avail():
    for l in open('/proc/meminfo'):
        if l.startswith('MemAvailable:'):
            return int(l.split()[1]) / 1024
    return -1


def cmd_of(pid):
    try:
        a = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
    except OSError:
        return None
    return [x.decode(errors='replace') for x in a if x]


def cgroup_of(pid):
    try:
        return open(f'/proc/{pid}/cgroup').read()
    except OSError:
        return ''


def classify(a):
    if not a:
        return None, None
    s = ' '.join(a)
    if 'run_fleet.py' in s:
        return 'isaac_kit', 'isaac_run_fleet'
    if 'host_sampler.py' in s:
        return 'other', 'host_sampler'
    if 'ros2 launch' in s or ('/ros2' in a[0] and 'launch' in a[1:2]) or (len(a) > 2 and a[1].endswith('/ros2') and a[2] == 'launch'):
        return 'ros2_launch', 'ros2_launch'
    if '.vscode-server' in s or 'vscode-remote' in s or '# Watch ' in s:
        return 'user_vscode', 'vscode'           # 사용자의 VS Code Remote (우리 것 아님)
    # 실행 파일 이름 (gz 기준선 proc_watch 와 같은 라벨: python 노드는 스크립트 이름, C++ 노드는 실행 파일 이름)
    b0 = os.path.basename(a[0])
    if b0.startswith('python') and len(a) > 1:
        k = 1
        while k < len(a) and a[k].startswith('-'):
            k += 1
        node = os.path.basename(a[k]) if k < len(a) else b0
    else:
        node = b0
    if node == 'fleet_relay_server.py' or node == 'fake_fleet_server.py':
        return 'fleet_relay', node
    if node in HARN or node in ('bash', 'sh', 'sleep', 'sudo', 'ip', 'timeout', 'setsid'):
        return 'harness_probes', node
    if node in AMHS:
        return 'amhs/field nodes', node
    if '/opt/ros/' in s or '/install/' in s or '__node:=' in s or '--ros-args' in s:
        return 'nav2+loc', node
    return 'other', node


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--period', type=float, default=10.0)
    ap.add_argument('--slow', type=float, default=60.0)
    ap.add_argument('--duration', type=float, default=0.0, help='s, 0 = 무한 (파일 <out>/STOP 이 생기면 끝)')
    ap.add_argument('--target', default='isaac-sim-620')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    open(os.path.join(a.out, 'sampler.pid'), 'w').write(f'{os.getpid()}\n')
    ctr = containers()
    names = sorted(ctr)
    tid = ctr.get(a.target, '')
    json.dump({'containers': ctr, 'start': time.time(), 'ncpu': NCPU}, open(os.path.join(a.out, 'meta.json'), 'w'))
    fh = open(os.path.join(a.out, 'host.csv'), 'a', buffering=1)
    if fh.tell() == 0:
        fh.write('t,host_cpu,load1,freq_avg,freq_min,mem_avail_mb,' + ','.join('cg_' + n for n in names) + ',cg_nonctr\n')
    fp = open(os.path.join(a.out, 'proc.csv'), 'a', buffering=1)
    if fp.tell() == 0:
        fp.write('t,cat,label,pid,cpu,rss_mb\n')
    fs = open(os.path.join(a.out, 'slow.log'), 'a', buffering=1)
    fg = open(os.path.join(a.out, 'gpu.csv'), 'a', buffering=1)
    if fg.tell() == 0:
        fg.write('t,util,mem_used_mb,power_w\n')
    ff = open(os.path.join(a.out, 'flags.log'), 'a', buffering=1)

    def jazzy_sim_procs():
        jid = ctr.get('ros2-jazzy')
        found = set()
        if not jid:
            return found
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            if jid not in cgroup_of(d):
                continue
            c = cmd_of(d)
            if not c:
                continue
            s = ' '.join(c)
            if 'gz sim' in s or 'ros2 launch' in s or 'ign gazebo' in s or 'gz-sim' in s or s.startswith('ruby') and 'gz' in s:
                found.add((int(d), s[:160]))
        return found

    jz0 = jazzy_sim_procs()
    ff.write(f'{time.time():.0f} START jazzy_sim_procs_at_start={len(jz0)} {sorted(jz0)[:5]}\n')
    ph = host_cpu(); pcg = {n: cg_usage(ctr[n]) for n in names}; pt = time.time()
    prev = {}; meta = {}
    slow_win = []   # (t, {name: host%})
    t_start = time.time(); next_slow = t_start
    while True:
        time.sleep(max(0.5, a.period - (time.time() - pt)))
        t = time.time()
        h = host_cpu(); dt_h = h[0] - ph[0]
        hc = 100.0 * (1 - (h[1] - ph[1]) / dt_h) if dt_h > 0 else 0.0
        ph = h
        cg = {}
        for n in names:
            u = cg_usage(ctr[n])
            cg[n] = (100.0 * (u - pcg[n]) / ((t - pt) * 1e6 * NCPU)) if (u is not None and pcg[n] is not None) else -1
            pcg[n] = u
        nonctr = hc - sum(v for v in cg.values() if v > 0)
        try:
            load1 = float(open('/proc/loadavg').read().split()[0])
        except Exception:
            load1 = -1
        fa, fm = freq()
        fh.write(f'{t:.1f},{hc:.2f},{load1:.2f},{fa:.0f},{fm:.0f},{mem_avail():.0f},' +
                 ','.join(f'{cg[n]:.2f}' for n in names) + f',{nonctr:.2f}\n')
        slow_win.append((t, dict(cg)))
        # 620 프로세스별
        cur = {}
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            pid = int(d)
            if pid not in meta:
                if tid and tid not in cgroup_of(pid):
                    meta[pid] = None
                else:
                    meta[pid] = classify(cmd_of(pid))
            m = meta[pid]
            if m is None or m[0] is None:
                continue
            try:
                st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
                ticks = int(st[11]) + int(st[12]); rss = int(st[21]) * PAGE / 1e6
            except (OSError, IndexError):
                continue
            cur[pid] = (ticks, rss)
        for pid, (ticks, rss) in cur.items():
            if pid in prev:
                c = 100.0 * (ticks - prev[pid]) / HZ / (t - pt)
                fp.write(f'{t:.1f},{meta[pid][0]},{meta[pid][1]},{pid},{c:.1f},{rss:.0f}\n')
        prev = {p: v[0] for p, v in cur.items()}
        for p in [p for p in meta if not os.path.exists(f'/proc/{p}')]:
            meta.pop(p, None)
        pt = t
        if t >= next_slow:
            next_slow += a.slow
            fs.write(f'===== {time.strftime("%F %T")} ({t:.0f})\n')
            for cmd in (['docker', 'stats', '--no-stream', '--format', '{{.Name}} {{.CPUPerc}} {{.MemUsage}}'],
                        ['top', '-b', '-n1', '-w', '200'],
                        ['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,power.draw', '--format=csv,noheader,nounits']):
                try:
                    r = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
                    o = r.stdout
                    if cmd[0] == 'top':
                        o = '\n'.join(o.split('\n')[:22])
                    fs.write(o.rstrip() + '\n')
                    if cmd[0] == 'nvidia-smi':
                        g = [x.strip() for x in o.strip().split('\n')[0].split(',')]
                        fg.write(f'{t:.0f},{g[0]},{g[1]},{g[2]}\n')
                except Exception as e:
                    fs.write(f'{cmd[0]} 실패 {e}\n')
            # 오염 판정 (최근 60 s)
            win = [w for w in slow_win if w[0] > t - 60.5]
            slow_win = win
            for n in names:
                if n == a.target:
                    continue
                v = [w[1][n] for w in win if w[1].get(n, -1) >= 0]
                if v and sum(v) / len(v) > 3.0:
                    ff.write(f'{t:.0f} CONTAMINATED other_container {n} {sum(v)/len(v):.2f}% host (1 min)\n')
            jz = jazzy_sim_procs()
            new = {x for x in jz if x[0] not in {y[0] for y in jz0}}
            if new:
                ff.write(f'{t:.0f} CONTAMINATED ros2-jazzy sim/launch process {sorted(new)[:3]}\n')
                jz0 |= new
        if os.path.exists(os.path.join(a.out, 'STOP')) or (a.duration and t - t_start > a.duration):
            ff.write(f'{t:.0f} END\n')
            return


if __name__ == '__main__':
    sys.exit(main())
