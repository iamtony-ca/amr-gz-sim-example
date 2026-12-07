#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_status_pause_udp.py 의 @@MARK 구간과 robot_status_probe.py 기록을 맞춘다.

두 파일은 서로 다른 network namespace 에서 나오지만 같은 벽시계(epoch)를 쓴다.
구간별로 그 사이에 유효했던 /robot_status 값을 뽑아 준다.
"""
import sys

def load_marks(path):
    out = []
    for ln in open(path, encoding='utf-8', errors='replace'):
        if ln.startswith('@@MARK '):
            _, ts, tag = ln.split(None, 2)
            out.append((float(ts), tag.strip()))
    return out

def load_status(path):
    out = []
    for ln in open(path, encoding='utf-8', errors='replace'):
        p = ln.split(None, 2)
        if len(p) < 3:
            continue
        try:
            ts = float(p[0])
        except ValueError:
            continue
        out.append((ts, p[2].strip()))
    return out

def status_at(events, t):
    """t 시점에 유효했던 값 (t 이전 마지막 발행)."""
    cur = None
    for ts, v in events:
        if ts <= t:
            cur = v
        else:
            break
    return cur

def main():
    marks = load_marks(sys.argv[1])
    events = load_status(sys.argv[2])
    windows = {}
    for ts, tag in marks:
        if tag.endswith('_BEGIN'):
            windows.setdefault(tag[:-6], [None, None])[0] = ts
        elif tag.endswith('_END'):
            windows.setdefault(tag[:-4], [None, None])[1] = ts

    print(f'{"구간":<22} {"길이":>6}  그 구간의 /robot_status')
    print('-' * 72)
    seen = {}
    for name in sorted(windows, key=lambda k: windows[k][0] or 0):
        b, e = windows[name]
        if b is None or e is None:
            continue
        vals = []
        first = status_at(events, b)
        if first:
            vals.append(first.replace(' (유지)', ''))
        for ts, v in events:
            if b < ts <= e:
                v = v.replace(' (유지)', '')
                if not vals or vals[-1] != v:
                    vals.append(v)
        print(f'{name:<22} {e-b:5.1f}s  {" -> ".join(vals) if vals else "(기록 없음)"}')
        seen[name] = vals

    # ---- 자동 판정 -------------------------------------------------
    # 시험 스크립트는 netns 안이라 /robot_status 를 볼 수 없으므로 판정을 여기서 한다.
    print()
    checks = [
        ('DRIVING_WINDOW  이 DRIVING 이다',
         lambda v: v == ['DRIVING']),
        ('PAUSED_WINDOW   이 PAUSED 다  <-- 이번 수정의 핵심',
         lambda v: v and all(x == 'PAUSED' for x in v)),
        ('RESUMED_WINDOW  이 DRIVING 으로 복귀한다',
         lambda v: v and v[-1] == 'DRIVING' and 'PAUSED' not in v[-1:]),
        ('READY_GATE      에서 DRIVING 까지 간다 (READY 를 덮지 않았다)',
         lambda v: 'DRIVING' in v),
        ('READY_GATE      에 PAUSED 가 끼지 않는다',
         lambda v: 'PAUSED' not in v),
        ('AFTER_ARRIVAL   이 PAUSED 로 굳지 않는다',
         lambda v: 'PAUSED' not in v),
    ]
    nfail = 0
    for label, pred in checks:
        name = label.split()[0]
        v = seen.get(name)
        ok = bool(v) and pred(v)
        if not ok:
            nfail += 1
        print(f'  [{"PASS" if ok else "FAIL"}] {label}'
              f'   ({" -> ".join(v) if v else "기록 없음"})')
    print()
    print(f'구간별 /robot_status 판정: {len(checks)-nfail}/{len(checks)} 통과')
    return 1 if nfail else 0

if __name__ == '__main__':
    sys.exit(main())
