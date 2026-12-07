#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-20 사용자] 실험 중 CPU 감시·자동 정지.
  "2분 평균 60 % 이상이면 원인 분석하고 모두 종료. 80 % 이상이어도 원인 분석하고 바로 모두 종료."
--kill 을 주면 임계를 넘는 순간 ① 원인 스냅샷을 파일로 남기고 ② 실험 프로세스를 **전부 종료**한 뒤 ③ 한 줄 알리고 끝난다.

  python3 cpu_watch.py [--warn 60] [--alarm 80] [--window 120] [--period 10]
경보 줄만 출력한다(조용할 때는 아무것도 안 찍는다):
  · 창(기본 2분) 평균이 alarm 이상 → '!! CPU' + 상위 프로세스 3개
  · 창 평균이 warn 이상 → '! CPU' (5분에 한 번만)
  · 경보 뒤 warn 아래로 내려오면 '· CPU 정상' 한 줄
"""
import argparse, collections, subprocess, time


def cpu_times():
    with open('/proc/stat') as f:
        v = [float(x) for x in f.readline().split()[1:]]
    idle = v[3] + v[4]
    return sum(v), idle


def top3():
    try:
        out = subprocess.run(['ps', '-eo', 'pcpu,args', '--sort=-pcpu'],
                             capture_output=True, text=True, timeout=5).stdout.splitlines()[1:4]
        return ' | '.join(' '.join(l.split()[:1] + [l.split()[1].split('/')[-1]]) for l in out if l.strip())
    except Exception:
        return '?'


def snapshot(path, why, avg):
    """원인 분석용 스냅샷: 상위 프로세스, 노드 수, 부하."""
    try:
        procs = subprocess.run(['ps', '-eo', 'pcpu,etimes,args', '--sort=-pcpu'],
                               capture_output=True, text=True, timeout=10).stdout.splitlines()[:16]
        counts = subprocess.run('for n in fleet_decision path_validator bt_navigator controller_server planner_server '
                                'cartographer amcl winros_bridge; do echo -n "$n=$(ps -eo args | grep -c "[${n:0:1}]${n:1}") "; done',
                                shell=True, capture_output=True, text=True, timeout=10).stdout
        load = open('/proc/loadavg').read().strip()
        with open(path, 'a') as f:
            f.write(f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} {why} (2분 평균 {avg:.0f}%)\n")
            f.write(f"load: {load}\n노드 수: {counts}\n")
            f.write('\n'.join(l[:140] for l in procs) + '\n')
    except Exception as e:                                    # noqa: BLE001
        print(f'스냅샷 실패: {e}', flush=True)


def kill_all():
    """실험 프로세스 전부 종료 (큐 러너 → 런처 → 워크스페이스 노드 → gz → ROS 기본 노드)."""
    import os, signal, re as _re
    pats = [r'ab_queue\.sh', r'launch_multi\.sh', r'ros2 launch mobile_robot',
            r'/v2_ws/install/', _re.escape(os.path.join(os.environ.get('MY_WS_DIR') or os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../../../../..')), 'install') + '/'),  # [10-30 이식] 이 워크스페이스
            r'^gz sim', r'^ruby', r'gz topic -e', r'gz model -m',
            r'/opt/ros/jazzy/lib/', r'gz-transport',
            r'python3 .*(fleet_relay_server|pose_logger|longrun_watch|sim_metrics_recorder)']
    me = os.getpid()
    for _ in range(3):
        out = subprocess.run(['ps', '-eo', 'pid,args'], capture_output=True, text=True).stdout.splitlines()[1:]
        for line in out:
            pid_s, _, args = line.strip().partition(' ')
            try:
                pid = int(pid_s)
            except ValueError:
                continue
            if pid == me or args.startswith('/bin/bash -c') or 'claude' in args or 'cpu_watch' in args:
                continue
            if any(_re.search(pt, args) for pt in pats):
                try:
                    os.kill(pid, signal.SIGKILL)
                except Exception:
                    pass
        time.sleep(2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--warn', type=float, default=60.0); ap.add_argument('--alarm', type=float, default=80.0)
    ap.add_argument('--window', type=float, default=120.0); ap.add_argument('--period', type=float, default=10.0)
    ap.add_argument('--kill', action='store_true', help='임계 초과 시 원인 스냅샷을 남기고 실험을 전부 종료한다')
    ap.add_argument('--snapshot', default='/tmp/cpu_overload.log')
    a = ap.parse_args()
    n = max(2, int(a.window / a.period))
    hist = collections.deque(maxlen=n)
    prev = cpu_times()
    last_warn = 0.0
    state = 'ok'
    while True:
        time.sleep(a.period)
        cur = cpu_times()
        dt, didle = cur[0] - prev[0], cur[1] - prev[1]
        prev = cur
        if dt <= 0:
            continue
        busy = 100.0 * (1.0 - didle / dt)
        hist.append(busy)
        if len(hist) < n:
            continue
        avg = sum(hist) / len(hist)
        now = time.strftime('%H:%M:%S')
        if avg >= a.warn:
            why = 'CPU 경보(80% 이상)' if avg >= a.alarm else 'CPU 초과(60% 이상)'
            print(f'[{now}] !! {why}: {a.window/60:.0f}분 평균 {avg:.0f}% — {top3()}', flush=True)
            if a.kill:
                snapshot(a.snapshot, why, avg)
                print(f'[{now}] !! 원인 스냅샷 {a.snapshot} 기록, 실험 전부 종료한다', flush=True)
                kill_all()
                print(f'[{time.strftime("%H:%M:%S")}] !! 종료 완료 — 감시 종료', flush=True)
                return
            state = 'alarm' if avg >= a.alarm else 'warn'
            hist.clear()
        elif state != 'ok':
            print(f'[{now}] · CPU 정상 ({avg:.0f}%)', flush=True)
            state = 'ok'


if __name__ == '__main__':
    main()
