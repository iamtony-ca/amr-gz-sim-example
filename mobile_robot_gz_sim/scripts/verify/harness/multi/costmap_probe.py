#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[09-23] BackUp 이 왜 'Collision Ahead' 로 거부되는지 **셀 단위로** 밝힌다.

계측으로 밝혀진 것: 후퇴가 384회 거부됐는데 뒤쪽 ±60° 안 최근접 로봇은 **1.26 m 이상**이었고
정적 지도에도 뒤 1.2 m 는 비어 있었다. 즉 막은 것은 로봇도 벽도 아니다 — **local costmap 의 셀**이다.

nav2_behaviors 의 판정은 `footprintCost(pose) >= LETHAL_OBSTACLE(254)` 이고,
**NO_INFORMATION(255) 도 여기에 걸린다**. OccupancyGrid 로는 100=lethal, -1=unknown 이다.
그래서 현재 자세와 뒤로 0.05~0.30 m 옮긴 자세의 **footprint 안 최대 비용과 unknown 셀 수**를 같이 남긴다.

  ROS_DOMAIN_ID=43 python3 costmap_probe.py --out r1.costmap
"""
import argparse, math, time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from geometry_msgs.msg import PolygonStamped

OFFSETS = (0.0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30)


class Probe(Node):
    def __init__(self, out, period):
        super().__init__('costmap_probe')
        self.f = open(out, 'a', buffering=1)
        self.grid = None
        self.data = None
        self.fp = None                     # [(x,y)...] costmap 좌표계
        self.last = 0.0
        self.period = period
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.on_grid, latched)
        # [필수] nav2 는 전체 지도를 한 번만 보내고 이후에는 **부분 갱신**만 보낸다.
        # 이걸 안 받으면 값이 처음 것에 머물러 '항상 99' 같은 가짜 결과가 나온다.
        self.create_subscription(OccupancyGridUpdate, '/local_costmap/costmap_updates',
                                 self.on_update, QoSProfile(depth=5))
        self.create_subscription(PolygonStamped, '/local_costmap/published_footprint',
                                 self.on_fp, QoSProfile(depth=1))
        self.create_timer(0.2, self.tick)

    def on_grid(self, m):
        self.grid = m
        self.data = list(m.data)

    def on_update(self, u):
        g = self.grid
        if g is None:
            return
        W = g.info.width
        for r in range(u.height):
            j = u.y + r
            if j < 0 or j >= g.info.height:
                continue
            base = j * W
            src = r * u.width
            for c in range(u.width):
                i = u.x + c
                if 0 <= i < W:
                    self.data[base + i] = u.data[src + c]

    def on_fp(self, m):
        self.fp = [(p.x, p.y) for p in m.polygon.points]

    # footprint 중심과 방향을 폴리곤에서 되뽑는다 (tf 없이)
    def _center_yaw(self):
        cx = sum(p[0] for p in self.fp) / len(self.fp)
        cy = sum(p[1] for p in self.fp) / len(self.fp)
        # 가장 먼 꼭짓점 방향을 전방 근사로 쓰지 않고, 최장변의 방향을 쓴다
        best, bl = 0.0, -1.0
        n = len(self.fp)
        for i in range(n):
            x1, y1 = self.fp[i]; x2, y2 = self.fp[(i + 1) % n]
            L = math.hypot(x2 - x1, y2 - y1)
            if L > bl:
                bl, best = L, math.atan2(y2 - y1, x2 - x1)
        return cx, cy, best

    def _cost_at(self, poly):
        g = self.grid
        res = g.info.resolution
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        W, H = g.info.width, g.info.height
        xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
        i0 = int((min(xs) - ox) / res); i1 = int((max(xs) - ox) / res) + 1
        j0 = int((min(ys) - oy) / res); j1 = int((max(ys) - oy) / res) + 1
        mx = -1; unk = 0; off = 0
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                px = ox + (i + 0.5) * res; py = oy + (j + 0.5) * res
                if not self._inside(poly, px, py):
                    continue
                if not (0 <= i < W and 0 <= j < H):
                    off += 1
                    continue
                v = self.data[j * W + i]
                if v < 0:
                    unk += 1; v = 100      # unknown 은 nav2 에서 255 → 충돌로 친다
                mx = max(mx, v)
        return mx, unk, off

    @staticmethod
    def _inside(poly, x, y):
        c = False; n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % n]
            if (y1 > y) != (y2 > y):
                xin = (x2 - x1) * (y - y1) / (y2 - y1) + x1
                if x < xin:
                    c = not c
        return c

    def tick(self):
        now = time.time()
        if self.grid is None or self.data is None or not self.fp or now - self.last < self.period:
            return
        self.last = now
        cx, cy, yaw = self._center_yaw()
        # 최장변 방향은 ±180 모호하다 → 두 방향 모두 재고 더 나쁜 쪽(=막힌 쪽)을 '뒤' 로 본다
        out = []
        for sgn in (1.0, -1.0):
            row = []
            for d in OFFSETS:
                dx, dy = -sgn * d * math.cos(yaw), -sgn * d * math.sin(yaw)
                poly = [(px + dx, py + dy) for px, py in self.fp]
                mx, unk, off = self._cost_at(poly)
                row.append((mx, unk, off))
            out.append(row)
        a = ' '.join(f'{m}/{u}/{o}' for m, u, o in out[0])
        b = ' '.join(f'{m}/{u}/{o}' for m, u, o in out[1])
        self.f.write(f'{time.strftime("%H:%M:%S")} A {a} | B {b}\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--period', type=float, default=1.0)
    a = ap.parse_args()
    rclpy.init()
    n = Probe(a.out, a.period)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
