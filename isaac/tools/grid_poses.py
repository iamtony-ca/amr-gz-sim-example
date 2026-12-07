#!/usr/bin/env python3
"""print --robot args for N parked robots in the grid34 corridors (rows y=-4.4,-0.4,0.4,4.4; x=-16.5..-6.0 step 1.5)."""
import sys
n = int(sys.argv[1])
rows = [-4.4, -0.4, 0.4, 4.4]
out = []
for i in range(n):
    x, y = -16.5 + 1.5 * (i % 8), rows[i // 8]
    out += ["--robot", f"{i + 1}:{x:.2f}:{y:.2f}:0"]
print(" ".join(out))
