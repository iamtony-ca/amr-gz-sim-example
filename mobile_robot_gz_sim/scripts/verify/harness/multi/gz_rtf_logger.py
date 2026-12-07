#!/usr/bin/env python3
"""[S5 m 11-18] gz 판 RTF 기록기 — Isaac 판의 '[fleet] RTF' 줄·isaac_stats.json 과 같은 모양으로 남긴다.

    python3 gz_rtf_logger.py --dir <판 폴더> [--period 10] [--steady-skip 60] [--topic auto]

- gz 하네스 (sim_backend_gz.sh sim_world_start) 가 월드 기동 뒤 띄운다. 판 표식 ISF_RUN·GZ_PARTITION 을 물려받는다.
- period 초마다 'gz topic -e -t <stats> -n 1' 한 번 (timeout 8 s) → sim_time·real_time·real_time_factor.
  토픽은 처음에 'gz topic -l' 에서 '/world/<이름>/stats' (없으면 '/stats') 를 고른다 (최대 120 s 기다림).
- <판>/rtf.log: '[gz] RTF {"wall": 판 시작 뒤 초, "sim": sim_time 초, "rtf": 구간 Δsim/Δwall, "rtf_gz": gz 가 낸 순간값}'
- SIGTERM·SIGINT·끝에 <판>/sim_stats.json: rtf (전체 Δsim/Δwall), rtf_steady (steady-skip 초 뒤), samples, topic, 실패 수.
  키 이름은 Isaac isaac_stats.json 과 같다 (rtf, rtf_steady, wall_s, sim_s).
- 비용: 표본마다 gz CLI (ruby) 한 번. 기본 10 s 주기면 평균 1 코어의 수 % 이하.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time

GZ = os.environ.get('GZ_CMD') or 'gz'


def gz(args, timeout):
    try:
        r = subprocess.run([GZ] + args, capture_output=True, text=True, timeout=timeout)
        return r.stdout
    except (subprocess.TimeoutExpired, OSError):
        return ''


def pick_topic(want, deadline):
    while time.time() < deadline:
        tl = gz(['topic', '-l'], 10).split()
        if want != 'auto':
            if want in tl:
                return want
        else:
            w = sorted(t for t in tl if re.fullmatch(r'/world/[^/]+/stats', t))
            if w:
                return w[0]
            if '/stats' in tl:
                return '/stats'
        time.sleep(5)
    return None


def secs(txt, key):
    m = re.search(key + r'\s*\{([^}]*)\}', txt)
    if not m:
        return None
    s = re.search(r'sec:\s*(-?\d+)', m.group(1))
    n = re.search(r'nsec:\s*(-?\d+)', m.group(1))
    return (int(s.group(1)) if s else 0) + (int(n.group(1)) if n else 0) / 1e9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--period', type=float, default=10.0)
    ap.add_argument('--steady-skip', type=float, default=60.0)
    ap.add_argument('--topic', default='auto')
    a = ap.parse_args()
    t0 = time.time()
    log = open(os.path.join(a.dir, 'rtf.log'), 'a', buffering=1)
    samples, fails = [], [0]
    st = {'topic': None}

    def finish(*_):
        out = {'source': 'gz_rtf_logger', 'topic': st['topic'], 'period_s': a.period, 'samples': len(samples), 'fails': fails[0]}
        if len(samples) >= 2:
            w0, s0 = samples[0]['wall'], samples[0]['sim']
            w1, s1 = samples[-1]['wall'], samples[-1]['sim']
            out.update(wall_s=round(w1 - w0, 2), sim_s=round(s1 - s0, 2), rtf=round((s1 - s0) / (w1 - w0), 4) if w1 > w0 else None)
            st_ = [x for x in samples if x['wall'] >= samples[0]['wall'] + a.steady_skip]
            if len(st_) >= 2 and st_[-1]['wall'] > st_[0]['wall']:
                out['rtf_steady'] = round((st_[-1]['sim'] - st_[0]['sim']) / (st_[-1]['wall'] - st_[0]['wall']), 4)
            g = [x['rtf_gz'] for x in samples if x.get('rtf_gz') is not None]
            if g:
                out['rtf_gz_mean'] = round(sum(g) / len(g), 4)
        with open(os.path.join(a.dir, 'sim_stats.json.tmp'), 'w') as f:
            json.dump(out, f, indent=1)
        os.replace(os.path.join(a.dir, 'sim_stats.json.tmp'), os.path.join(a.dir, 'sim_stats.json'))
        log.write(f"[gz] 끝 {json.dumps(out)}\n")
        sys.exit(0)

    signal.signal(signal.SIGTERM, finish)
    signal.signal(signal.SIGINT, finish)
    st['topic'] = pick_topic(a.topic, t0 + 120)
    if not st['topic']:
        log.write('[gz] stats 토픽을 120 s 안에 못 찾았다 (gz topic -l)\n')
        finish()
    log.write(f"[gz] 토픽 {st['topic']} GZ_PARTITION={os.environ.get('GZ_PARTITION', '')}\n")
    prev = None
    while True:
        tw = time.time()
        txt = gz(['topic', '-e', '-t', st['topic'], '-n', '1'], 8)
        sim = secs(txt, 'sim_time')
        m = re.search(r'real_time_factor:\s*([-\d.eE+]+)', txt)
        if sim is None:
            fails[0] += 1
        else:
            x = {'wall': round(tw - t0, 2), 'sim': round(sim, 3), 'rtf_gz': round(float(m.group(1)), 4) if m else None}
            if prev:
                dw = x['wall'] - prev['wall']
                x['rtf'] = round((x['sim'] - prev['sim']) / dw, 4) if dw > 0 else None
            samples.append(x)
            prev = x
            log.write(f"[gz] RTF {json.dumps(x)}\n")
        time.sleep(max(0.5, a.period - (time.time() - tw)))


if __name__ == '__main__':
    main()
