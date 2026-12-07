#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""계획 경로 위의 통로 여유(클리어런스)를 재서 **막을 자리**를 고른다.

B-7 은 "agent 쪽 replan 이 실패해도 세는 곳이 없다" 는 주장이다. 그런데
`agent_layer` 가 `enabled: true` 라 이웃은 코스트맵에 칠해진다 - 넓은 곳이면
replan 이 그냥 돌아가 버려서 실패가 재현되지 않는다. 그래서 **우회가 실제로
불가능한 좁은 자리**를 지도에서 찾아 거기에 세워야 한다.

  python3 path_clearance.py --plans <plans.jsonl> [--map <pgm>]
"""
import argparse
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MAPS = os.path.normpath(os.path.join(HERE, "..", "..", "maps"))


class Grid:
    def __init__(self, yaml_path):
        y = open(yaml_path).read()
        self.res = float(re.search(r"resolution:\s*([\d.]+)", y).group(1))
        self.org = [float(v) for v in
                    re.search(r"origin:\s*\[([^\]]+)\]", y).group(1).split(",")]
        # [주의] unknown(205) 을 벽으로 세면 안 된다. free_thresh 로 판정하면
        # 미탐색 영역이 전부 벽이 되어 통로 폭이 0 으로 나온다(실제로 그렇게
        # 나왔다). Nav2 static_layer 도 occupied_thresh 이상만 장애물로 본다.
        self.occ_th = float(re.search(r"occupied_thresh:\s*([\d.]+)", y).group(1))
        self.neg = int(re.search(r"negate:\s*(\d+)", y).group(1))
        pgm = os.path.join(os.path.dirname(yaml_path),
                           re.search(r"image:\s*(\S+)", y).group(1))
        f = open(pgm, "rb")
        assert f.readline().strip() == b"P5"
        l = f.readline()
        while l.startswith(b"#"):
            l = f.readline()
        self.W, self.H = map(int, l.split())
        self.maxv = int(f.readline())
        self.data = f.read()

    def free(self, x, y):
        i = int((x - self.org[0]) / self.res)
        j = self.H - 1 - int((y - self.org[1]) / self.res)
        if not (0 <= i < self.W and 0 <= j < self.H):
            return False
        v = self.data[j * self.W + i]
        p = v / self.maxv if self.neg else (self.maxv - v) / self.maxv
        return p < self.occ_th

    def cross_width(self, x, y, hx, hy, limit=8.0):
        """진행방향 (hx,hy) 에 **수직**으로 잰 통로 폭 [왼쪽, 오른쪽].

        클리어런스(가장 가까운 벽까지 거리)와는 다르다. 벽을 옆에 끼고
        달리는 개활지는 클리어런스가 작아도 통로는 넓다 - 이걸 혼동해서
        '좁은 통로' 를 잘못 골랐었다. 막을 자리를 고를 때는 이쪽을 봐야 한다.
        """
        nx, ny = -hy, hx
        out = []
        for s in (1, -1):
            d = 0.0
            while d < limit:
                d += self.res
                if not self.free(x + nx * s * d, y + ny * s * d):
                    break
            out.append(round(d, 2))
        return out

    def clearance(self, x, y, limit=3.0, ndir=48):
        """가장 가까운 벽까지 거리. limit 에서 자른다."""
        if not self.free(x, y):
            return 0.0
        best = limit
        for k in range(ndir):
            a = 2 * math.pi * k / ndir
            ca, sa = math.cos(a), math.sin(a)
            d = 0.0
            while d < best:
                d += self.res
                if not self.free(x + ca * d, y + sa * d):
                    break
            best = min(best, d)
        return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plans", required=True)
    ap.add_argument("--map", default=os.path.join(MAPS, "depot_carto.yaml"))
    ap.add_argument("--footprint", type=float, default=0.63,
                    help="로봇 한 변(m). 통과에 필요한 반폭은 이것의 절반")
    ap.add_argument("--top", type=int, default=8)
    a = ap.parse_args()

    g = Grid(a.map)
    half = a.footprint / 2.0
    print(f"지도 {g.W}x{g.H} res={g.res}  로봇 반폭 {half:.2f} m")
    print("=" * 78)

    plans = [json.loads(l) for l in open(a.plans) if l.strip()]
    print(f"계획 경로 {len(plans)}건\n")

    allpts = []
    for idx, pl in enumerate(plans, 1):
        pts = pl["pts"]
        if len(pts) < 2:
            continue
        # 1 m 간격으로만 잰다 (조밀하게 재봐야 같은 값)
        sampled, acc = [pts[0]], 0.0
        for i in range(1, len(pts)):
            acc += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            if acc >= 1.0:
                sampled.append(pts[i]); acc = 0.0
        cl = [(g.clearance(x, y), x, y) for x, y in sampled]
        cl.sort()
        ln = sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
                 for i in range(1, len(pts)))
        print(f"  [{idx}] 점 {len(pts):4d}  길이 {ln:6.2f}m  "
              f"끝점 ({pts[-1][0]:.1f},{pts[-1][1]:.1f})  "
              f"최소 여유 {cl[0][0]:.2f}m @ ({cl[0][1]:.2f},{cl[0][2]:.2f})")
        allpts += cl

    allpts.sort()
    print(f"\n  전체 경로에서 가장 좁은 {a.top} 지점:")
    print(f"    {'여유(m)':>8s} {'좌표':>20s}   판정")
    shown, seen = 0, []
    for c, x, y in allpts:
        if any(math.hypot(x - sx, y - sy) < 1.5 for sx, sy in seen):
            continue
        seen.append((x, y)); shown += 1
        # 이웃 1대(0.63m 정사각)를 중앙에 세우면 양옆에 c-half 씩 남는다.
        rest = c - half
        verdict = ("우회 불가 - 막으면 지나갈 수 없다" if rest < half
                   else f"우회 가능 - 옆으로 {rest:.2f}m 남는다")
        print(f"    {c:8.2f} {f'({x:.2f}, {y:.2f})':>20s}   {verdict}")
        if shown >= a.top:
            break
    return 0


if __name__ == "__main__":
    sys.exit(main())
