#!/usr/bin/env python3
"""[10-09 W1 큰 지도 시험] ROS 노드 프로세스별 CPU (코어 1개 = 100 %) · RSS (MB) 를 주기적으로 적는다. 호스트 메모리 안전장치 포함.

  proc_watch.py --out <csv> [--period 5] [--min-avail-gb 6] [--stop-cmd "bash stop_multi.sh <D>"]
CSV: t,label,pid,cpu,rss_mb  (+ 'HOST' 줄: cpu = 호스트 전체 %, rss_mb = MemAvailable MB)
label = cmdline 의 __node:=<이름> (없으면 실행 파일·스크립트 이름). 워크스페이스·/opt/ros 프로세스와 gz 만 본다.
MemAvailable 이 --min-avail-gb 아래로 내려가면 ALERT 줄을 적고 --stop-cmd 를 한 번 실행한 뒤 끝난다.
"""
import argparse, os, subprocess, sys, time

HZ = os.sysconf('SC_CLK_TCK')
PAGE = os.sysconf('SC_PAGE_SIZE')


_SPd = os.path.dirname(os.path.abspath(__file__))   # [10-30 이식] 이 워크스페이스 install·overlay 경로 (verify/simpaths.py)
while not os.path.isfile(os.path.join(_SPd, 'simpaths.py')) and _SPd != '/':
    _SPd = os.path.dirname(_SPd)
sys.path.insert(0, _SPd)
import simpaths as _SP  # noqa: E402
_WS_INSTALL = _SP.WS + '/install/'
_OVL_PV = _SP.SIM_OVERLAY_ROOT + '/pv_'


def label_of(pid):
    try:
        a = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
    except OSError:
        return None
    a = [x.decode(errors='replace') for x in a if x]
    if not a:
        return None
    s = ' '.join(a)
    if not ('/v2_ws/' in s or '/opt/ros/' in s or 'gz sim' in s or '/work/pv_' in s or _WS_INSTALL in s or _OVL_PV in s):   # [10-30 이식]
        return None
    if 'proc_watch.py' in s or 'ros2 launch' in s or 'ros2cli' in s:
        return None
    for x in a:
        if x.startswith('__node:='):
            return x.split(':=', 1)[1]
    for x in a:
        if x.endswith('.py') or x.endswith('_node') or '/lib/' in x:
            return os.path.basename(x)
    return os.path.basename(a[0])


def host_cpu():
    v = [float(x) for x in open('/proc/stat').readline().split()[1:]]
    return sum(v), v[3] + v[4]


def mem_avail_mb():
    for l in open('/proc/meminfo'):
        if l.startswith('MemAvailable:'):
            return int(l.split()[1]) / 1024
    return -1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--period', type=float, default=5.0)
    ap.add_argument('--min-avail-gb', type=float, default=6.0)
    ap.add_argument('--stop-cmd', default='')
    a = ap.parse_args()
    prev, ph = {}, host_cpu()
    labels = {}
    f = open(a.out, 'a', buffering=1)
    if f.tell() == 0:
        f.write('t,label,pid,cpu,rss_mb\n')
    while True:
        t0 = time.time()
        cur = {}
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            pid = int(d)
            if pid not in labels:
                labels[pid] = label_of(pid)
            if labels[pid] is None:
                continue
            try:
                st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
                ticks = int(st[11]) + int(st[12]); rss = int(st[21]) * PAGE / 1e6
            except (OSError, IndexError):
                continue
            cur[pid] = (ticks, rss, t0)
        h = host_cpu()
        dt_h = h[0] - ph[0]
        hc = 100.0 * (1 - (h[1] - ph[1]) / dt_h) if dt_h > 0 else 0.0
        ph = h
        avail = mem_avail_mb()
        f.write(f'{t0:.1f},HOST,0,{hc:.1f},{avail:.0f}\n')
        for pid, (ticks, rss, tt) in cur.items():
            if pid in prev:
                dt = tt - prev[pid][2]
                cpu = 100.0 * (ticks - prev[pid][0]) / HZ / dt if dt > 0 else 0.0
                f.write(f'{tt:.1f},{labels[pid]},{pid},{cpu:.1f},{rss:.0f}\n')
        prev = cur
        for pid in [p for p in labels if not os.path.exists(f'/proc/{p}')]:
            labels.pop(pid, None)
        if 0 <= avail < a.min_avail_gb * 1024:
            f.write(f'{t0:.1f},ALERT,0,0,{avail:.0f}\n')
            print(f'[proc_watch] MemAvailable {avail:.0f} MB < {a.min_avail_gb} GB — 정지 명령 실행', flush=True)
            if a.stop_cmd:
                subprocess.run(a.stop_cmd, shell=True)
            return
        time.sleep(max(0.5, a.period - (time.time() - t0)))


if __name__ == '__main__':
    main()
