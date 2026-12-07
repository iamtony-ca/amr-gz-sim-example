#!/usr/bin/env python3
"""raw_fail.txt (grep -H -n 결과) -> fail_all.tsv : 실패 1건당 1줄."""
import re, sys, math
src = sys.argv[1]; out = sys.argv[2]
pat = re.compile(r'^(?P<file>[^:]+):(?P<ln>\d+):\[(?P<proc>[^\]]+)\].*?\[WARN (?P<ts>\S+ \S+) .*?\] \[(?P<node>[^\]]+)\]: (?P<pid>\S*) ?plugin failed to plan from \((?P<sx>[-\d.]+), (?P<sy>[-\d.]+)\) to \((?P<gx>[-\d.]+), (?P<gy>[-\d.]+)\): "(?P<why>[^"]*)"')
n = 0
with open(src, errors='replace') as f, open(out, 'w') as o:
    o.write('file\tline\tproc\tnode\tts\tplanner\tsx\tsy\tgx\tgy\tdist\twhy\n')
    for l in f:
        l = re.sub(r'\x1b\[[0-9;]*m', '', l)
        m = pat.search(l)
        if not m:
            continue
        d = math.hypot(float(m['gx'])-float(m['sx']), float(m['gy'])-float(m['sy']))
        o.write('\t'.join([m['file'], m['ln'], m['proc'], m['node'], m['ts'], m['pid'] or '(empty)',
                           m['sx'], m['sy'], m['gx'], m['gy'], f'{d:.3f}', m['why']]) + '\n')
        n += 1
print(n)
