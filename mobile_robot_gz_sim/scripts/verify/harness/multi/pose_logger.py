#!/usr/bin/env python3
"""gz 월드에서 로봇 위치를 기록한다 (교행 간격·차선 유지 측정용).

  python3 pose_logger.py --out poses.log --robot r1 --robot r2 [--hz 2] [--map-offset 5.8628 0.1704]
줄 형식:  HH:MM:SS.mmm  r1  x  y  yaw_deg   (map 좌표 = gz 좌표 - offset)

[09-20 CPU 개선] 예전에는 로봇마다 `gz model -m rN -p` **CLI 를 매 샘플 새로 띄웠다** — 5대 × 2 Hz = 초당 10개 프로세스,
실측 CPU 58 %(단일 프로세스 기준). 이제 로봇마다 `gz topic -e -t /model/rN/pose` **긴 수명 구독 프로세스 1개**만 띄우고
그 출력을 읽어 쓴다. 파싱은 gz 메시지 텍스트(position/orientation) 기준."""
import argparse, datetime, math, subprocess, threading, time

LAST = {}
LOCK = threading.Lock()


def reader(robot: str):
    """`gz topic -e -t /model/<robot>/pose` 스트림에서 **모델 본체(name == robot)** 자세만 골라 갱신한다.
    [09-20] 메시지는 Pose_V 라 모델·링크 자세가 줄줄이 온다. 예전 파서는 첫 블록만 잡고 갱신이 멈춰
    5134 표본이 전부 같은 좌표였다(교행 거리·잼 분석이 통째로 무효). name 으로 걸러 블록 단위로 읽는다."""
    while True:
        try:
            p = subprocess.Popen(['gz', 'topic', '-e', '-t', f'/model/{robot}/pose'],
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        except Exception:
            time.sleep(2.0)
            continue
        name, pos, quat, sect = None, {}, {}, None
        for line in p.stdout:
            t = line.strip()
            if t.startswith('name:'):
                name = t.split('"')[1] if '"' in t else t.split(':', 1)[1].strip()
            elif t.startswith('position'):
                sect, pos = 'p', {}
            elif t.startswith('orientation'):
                sect, quat = 'q', {}
            elif t.startswith('header') or t.startswith('stamp') or t.startswith('data'):
                sect = None
            elif sect and ':' in t:
                k, _, v = t.partition(':')
                try:
                    (pos if sect == 'p' else quat)[k.strip()] = float(v)
                except ValueError:
                    pass
            elif t == '}':
                if sect == 'q' and name == robot and len(pos) >= 2 and len(quat) >= 4:
                    yaw = math.atan2(2.0 * (quat['w'] * quat['z'] + quat['x'] * quat['y']),
                                     1.0 - 2.0 * (quat['y'] ** 2 + quat['z'] ** 2))
                    with LOCK:
                        LAST[robot] = (pos.get('x', 0.0), pos.get('y', 0.0), math.degrees(yaw))
                    name, pos, quat = None, {}, {}
                sect = None
        p.wait()
        time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True); ap.add_argument('--robot', action='append', required=True)
    ap.add_argument('--hz', type=float, default=2.0)
    ap.add_argument('--map-offset', nargs=2, type=float, default=(5.8628, 0.1704))
    a = ap.parse_args()
    for r in a.robot:
        threading.Thread(target=reader, args=(r,), daemon=True).start()
    with open(a.out, 'a', buffering=1) as f:
        while True:
            t0 = time.time()
            with LOCK:
                snap = dict(LAST)
            for r in a.robot:
                if r not in snap:
                    continue
                x, y, yaw = snap[r]
                f.write(f'{datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]} {r} '
                        f'{x - a.map_offset[0]:.3f} {y - a.map_offset[1]:.3f} {yaw:.1f}\n')
            time.sleep(max(0.0, 1.0 / a.hz - (time.time() - t0)))


if __name__ == '__main__':
    main()
