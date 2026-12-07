# [10-10 W1-7] _on_map mask 만들기 시간·메모리 측정 (ROS 노드 안 띄움).
#   python3 bench_w7_map_mask.py new  20000 10000   → 수정본 2 억 셀: 시간, tracemalloc peak, RSS 증가
#   python3 bench_w7_map_mask.py old  10000 1000    → 원본 generator 1e7 셀 (2e8 로 비례 환산)
#   python3 bench_w7_map_mask.py lc   500 500       → local costmap list(msg.data) vs msg.data, footprint 색인 비용
# 입력은 rclpy 수신 msg 와 같은 array.array('b'). 각 모드는 따로 프로세스로 돌려 RSS 가 섞이지 않게 한다.
import os as _os, sys as _sys  # [10-30 이식] 경로는 verify/simpaths.py (예전: 이 PC 절대경로 고정)
_d = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isfile(_os.path.join(_d, 'simpaths.py')) and _d != '/':
    _d = _os.path.dirname(_d)
_sys.path.insert(0, _d)
import simpaths as _SP  # noqa: E402
import array
import importlib.util
import os
import random
import sys
import time
import tracemalloc

NEW = _SP.SIM_OVERLAY_ROOT + '/pv_w7_ws/src/multi_agent_behavior/multi_agent_behavior/fleet_decision_node.py'


def rss_mb():
    with open('/proc/self/status') as f:
        for l in f:
            if l.startswith('VmRSS:'):
                return int(l.split()[1]) / 1024.0
    return -1.0


def hwm_mb():
    with open('/proc/self/status') as f:
        for l in f:
            if l.startswith('VmHWM:'):
                return int(l.split()[1]) / 1024.0
    return -1.0


def make_data(n):
    # 현장 지도 비슷하게: 0 (free) / 100 (occ) / -1 (unknown) 섞음. os.urandom 으로 빨리 만들고 값 대응
    raw = bytearray(os.urandom(n))
    table = bytes(((0 if v < 150 else (100 if v < 200 else 255)) for v in range(256)))   # 255 = -1 (int8)
    raw = raw.translate(table)
    a = array.array('b')
    a.frombytes(raw)
    del raw
    return a


def main():
    mode, w, h = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    n = w * h
    data = make_data(n)
    base_rss, base_hwm = rss_mb(), hwm_mb()
    if mode == 'old':
        tracemalloc.start()
        t0 = time.monotonic()
        mask = bytearray(1 if (0 <= v < 50) else 0 for v in data)
        dt = time.monotonic() - t0
        cur, peak = tracemalloc.get_traced_memory()
        tracemalloc.stop()
        print(f'old n={n} time={dt*1000:.0f} ms  per_cell={dt/n*1e9:.1f} ns  extrapolated_2e8={dt/n*2e8:.1f} s  '
              f'tracemalloc_peak={peak/1e6:.1f} MB  rss_now-base={rss_mb()-base_rss:.0f} MB  hwm-base={hwm_mb()-base_hwm:.0f} MB  ones={sum(mask)}')
    elif mode == 'new':
        spec = importlib.util.spec_from_file_location('fdn_new', NEW)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        base_rss, base_hwm = rss_mb(), hwm_mb()
        tracemalloc.start()
        t0 = time.monotonic()
        mask, how = mod._build_map_free_mask(data)
        dt = time.monotonic() - t0
        cur, peak = tracemalloc.get_traced_memory()
        tracemalloc.stop()
        # 일부 구간을 원본 식으로 대조
        k = min(n, 2_000_000)
        assert mask[:k] == bytearray(1 if (0 <= v < 50) else 0 for v in data[:k])
        assert mask[-k:] == bytearray(1 if (0 <= v < 50) else 0 for v in data[-k:])
        print(f'new({how}) n={n} time={dt*1000:.0f} ms  per_cell={dt/n*1e9:.2f} ns  tracemalloc_peak={peak/1e6:.1f} MB  '
              f'(mask itself {len(mask)/1e6:.1f} MB)  rss_now-base={rss_mb()-base_rss:.0f} MB  hwm-base={hwm_mb()-base_hwm:.0f} MB')
    elif mode == 'lc':
        rng = random.Random(1)
        reps = 200
        t0 = time.monotonic()
        for _ in range(reps):
            lst = list(data)
        t_list = (time.monotonic() - t0) / reps
        t0 = time.monotonic()
        for _ in range(reps):
            ref = data
        t_ref = (time.monotonic() - t0) / reps
        idx = [rng.randrange(n) for _ in range(200_000)]
        t0 = time.monotonic()
        s1 = 0
        for i in idx:
            s1 += lst[i]
        t_il = time.monotonic() - t0
        t0 = time.monotonic()
        s2 = 0
        for i in idx:
            s2 += ref[i]
        t_ia = time.monotonic() - t0
        assert s1 == s2
        print(f'lc n={n}: list(msg.data) {t_list*1000:.2f} ms/msg (2 Hz → {t_list*2*100:.2f} % 1코어), alias {t_ref*1e6:.3f} us; '
              f'index 200k: list {t_il*1000:.1f} ms vs array {t_ia*1000:.1f} ms ({(t_ia-t_il)/len(idx)*1e9:+.1f} ns/색인); '
              f'list size {sys.getsizeof(lst)/1e6:.2f} MB vs array {sys.getsizeof(data)/1e6:.2f} MB')


if __name__ == '__main__':
    main()
