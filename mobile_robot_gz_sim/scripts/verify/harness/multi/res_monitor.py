#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[10-05 사용자] "항상 별도 프로세스를 돌려서 cpu, 온도 등 pc 리소스 관리를 신경써줘" — 상주 리소스 감시.

10 s 마다 표본, 1 분마다 한 줄 + 문제가 생기면 즉시 경고 줄. 마지막 상태는 <out>.json 에도 쓴다.
  cpu1m    호스트 전체 CPU 1분 평균 (/proc/stat, 컨테이너 밖 포함)       ≥ 55 % WARN, ≥ 60 % OVER (사용자 기준)
  load1    /proc/loadavg
  mem      사용 % (MemAvailable 기준)                                     ≥ 85 % WARN
  temp     coretemp Package·최고 core, nvme 최고 (°C)                      ≥ 80 °C WARN, ≥ 90 °C HOT
           [11-05] AMD: k10temp·zenpower 의 Tdie (없으면 Tctl) → pkg 칸, Tccd* 최고 → core 칸.
           둘 다 없으면 /sys/class/thermal 의 x86_pkg_temp·cpu-thermal·acpitz 를 pkg 칸에 쓴다. 고른 출처는 시작 줄 'temp=' 와 .json.
  freq     코어 평균·최저 MHz (scaling_cur_freq)                           cpu1m ≥ 30 % 인데 평균 < 1000 MHz 면 FREQ_LOW
           [11-05] cpufreq 가 없으면 (VM 등) /proc/cpuinfo 'cpu MHz', 그것도 없으면 '-' (예전: TypeError 로 감시가 죽었다)
  rapl     intel-rapl·intel-rapl-mmio 의 long/short term 전력 제한 (W)       0 W 제한이 있거나 값이 바뀌면 RAPL 경고
           (10-05: 전 코어 400 MHz 고정 사고. intel-rapl-mmio:0 short_term 0 W 는 재부팅 뒤 클럭이 정상(4.7 GHz)일 때도 그대로라
            원인이 아니었다 — 이 값은 참고만, 판단은 FREQ_LOW 로)

    setsid nohup python3 res_monitor.py --out "$SIM_RUNS/res_monitor.log" &   (기본값: simpaths.SIM_RUNS/res_monitor.log)
"""
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import argparse
import collections
import glob
import json
import os
import time


def cpu_sample():
    v = list(map(int, open('/proc/stat').readline().split()[1:]))
    return sum(v), v[3] + v[4]


def mem_pct():
    m = {}
    for line in open('/proc/meminfo'):
        k, v = line.split(':', 1)
        m[k] = int(v.split()[0])
    return 100.0 * (1 - m['MemAvailable'] / m['MemTotal'])


CPU_HWMON = ('coretemp', 'k10temp', 'zenpower')
THERMAL_FALLBACK = ('x86_pkg_temp', 'cpu-thermal', 'cpu_thermal', 'acpitz')   # 앞일수록 우선


def temps():
    """(pkg, core, nvme, 출처). [11-05] Intel coretemp 외에 AMD k10temp·zenpower, 마지막으로 thermal_zone."""
    pkg, core, nvme = None, None, None
    amd_tdie = amd_tctl = None
    src = set()
    for h in glob.glob('/sys/class/hwmon/hwmon*'):
        try:
            name = open(os.path.join(h, 'name')).read().strip()
        except OSError:
            continue
        for t in glob.glob(os.path.join(h, 'temp*_input')):
            try:
                c = int(open(t).read()) / 1000.0
            except (OSError, ValueError):
                continue
            lab = t.replace('_input', '_label')
            label = open(lab).read().strip() if os.path.exists(lab) else ''
            if name == 'coretemp':
                src.add(name)
                if label.startswith('Package'):
                    pkg = c
                else:
                    core = c if core is None else max(core, c)
            elif name in ('k10temp', 'zenpower'):
                src.add(name)
                if label == 'Tdie':
                    amd_tdie = c
                elif label == 'Tctl' or not label:
                    amd_tctl = c if amd_tctl is None else max(amd_tctl, c)
                elif label.startswith('Tccd'):
                    core = c if core is None else max(core, c)
            elif name == 'nvme':
                nvme = c if nvme is None else max(nvme, c)
    if pkg is None:
        pkg = amd_tdie if amd_tdie is not None else amd_tctl
    if pkg is None and core is None:
        best = None
        for z in glob.glob('/sys/class/thermal/thermal_zone*'):
            try:
                typ = open(os.path.join(z, 'type')).read().strip()
                c = int(open(os.path.join(z, 'temp')).read()) / 1000.0
            except (OSError, ValueError):
                continue
            if typ in THERMAL_FALLBACK and (best is None or THERMAL_FALLBACK.index(typ) < THERMAL_FALLBACK.index(best[0])):
                best = (typ, c)
        if best:
            pkg = best[1]
            src.add('thermal:' + best[0])
    return pkg, core, nvme, '+'.join(sorted(src)) or '-'


def freqs():
    v = []
    for f in glob.glob('/sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq'):
        try:
            v.append(int(open(f).read()) / 1000.0)
        except (OSError, ValueError):
            pass
    if not v:   # [11-05] cpufreq 없음 (VM·일부 AMD 설정) → /proc/cpuinfo 'cpu MHz'
        try:
            for ln in open('/proc/cpuinfo'):
                if ln.startswith('cpu MHz'):
                    v.append(float(ln.split(':', 1)[1]))
        except (OSError, ValueError):
            pass
    return (sum(v) / len(v), min(v)) if v else (None, None)


def rapl():
    out = {}
    for d in sorted(glob.glob('/sys/class/powercap/intel-rapl*')):
        base = os.path.basename(d)
        if base.count(':') > 1:          # 하위 영역(core 등)은 건너뜀
            continue
        for c in (0, 1):
            try:
                n = open(os.path.join(d, f'constraint_{c}_name')).read().strip()
                w = int(open(os.path.join(d, f'constraint_{c}_power_limit_uw')).read()) / 1e6
            except (OSError, ValueError):
                continue
            out[f'{base}.{n}'] = round(w, 1)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=_SP.SIM_RUNS + '/res_monitor.log')
    ap.add_argument('--period', type=float, default=10.0)
    a = ap.parse_args()
    hist = collections.deque(maxlen=7)
    hist.append(cpu_sample())
    prev_rapl = None
    k = 0
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)   # [11-05 이식] 새 PC 에서 $SIM_RUNS 가 아직 없으면 조용히 죽었다
    f = open(a.out, 'a', buffering=1)
    f.write(f"{time.strftime('%F %T')} res_monitor 시작 pid {os.getpid()} temp={temps()[3]}\n")   # [11-05] 온도 출처
    while True:
        time.sleep(a.period)
        hist.append(cpu_sample())
        k += 1
        (t0, i0), (t1, i1) = hist[0], hist[-1]
        cpu = 100.0 * (1 - (i1 - i0) / max(1, t1 - t0))
        load1 = float(open('/proc/loadavg').read().split()[0])
        mem = mem_pct()
        pkg, core, nvme, tsrc = temps()
        favg, fmin = freqs()
        rp = rapl()
        tags = []
        if len(hist) >= 7:
            tags += ['OVER'] if cpu >= 60 else (['WARN'] if cpu >= 55 else [])
        hot = max([x for x in (pkg, core) if x is not None], default=0)
        if hot >= 90:
            tags.append('HOT')
        elif hot >= 80:
            tags.append('TEMP_WARN')
        if mem >= 85:
            tags.append('MEM_WARN')
        if favg is not None and cpu >= 30 and favg < 1000:
            tags.append('FREQ_LOW')
        if prev_rapl is not None and rp != prev_rapl:
            tags.append('RAPL_CHANGED')
        prev_rapl = rp
        line = (f"{time.strftime('%T')} cpu1m {cpu:5.1f}% load1 {load1:5.2f} mem {mem:4.1f}% "
                f"temp pkg {pkg if pkg is not None else '-'} core {core if core is not None else '-'} "
                f"nvme {nvme if nvme is not None else '-'} "
                f"freq avg {f'{favg:.0f}' if favg is not None else '-'} min {f'{fmin:.0f}' if fmin is not None else '-'} MHz "   # [11-05] None 이면 '-'
                f"{' '.join(tags)}")
        urgent = [t for t in tags if t in ('OVER', 'HOT', 'TEMP_WARN', 'MEM_WARN', 'RAPL_CHANGED')]
        if urgent or k % 6 == 0:                       # 급한 것만 즉시, 나머지(WARN·FREQ_LOW·RAPL_0W)는 1 분 줄에
            f.write(line + ('' if not any(t.startswith('RAPL') for t in tags) else f'  rapl {rp}') + '\n')
        json.dump({'t': time.time(), 'cpu1m': round(cpu, 1), 'load1': load1, 'mem': round(mem, 1), 'temp_pkg': pkg,
                   'temp_core_max': core, 'temp_nvme_max': nvme, 'temp_src': tsrc, 'freq_avg': favg, 'freq_min': fmin, 'rapl': rp,
                   'tags': tags}, open(a.out + '.json', 'w'))


if __name__ == '__main__':
    main()
