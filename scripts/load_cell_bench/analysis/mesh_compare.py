#!/usr/bin/env python3
"""Mesh repeatability: the same points across repeated meshes.

    python3 mesh_compare.py suite.log klippy_part.log <phase prefix> [...]

For every phase whose name starts with a prefix (for example cold_fast_ or
prod_mesh_), it averages the samples logged at each X,Y ('probe at x,y bed
will contact at z=', z under 20 mm), then prints for each point the value
in each phase (the mean of the last two samples there, the pair the
probe kept) and the spread across phases, and the mean offset of each
mesh from the first.  A mesh that aborted shows only the points it reached.

Bradawl, 2026-12-01 (sock fitted, 135 C, wiped): points repeat to ~10-30 um
between runs of the whole PRINT_START sequence.
"""
import re
import sys
from collections import OrderedDict, defaultdict
import numpy as np

RX = re.compile(r'probe: at ([\d.]+),([\d.]+) bed will contact at '
                r'z=(-?[\d.]+)')


def main():
    marks = []
    for l in open(sys.argv[1]):
        if l.startswith('=== '):
            p = l.split()
            marks.append((p[1], int(p[4])))
    log = open(sys.argv[2], encoding='utf-8', errors='replace').read() \
        .split('\n')
    base = marks[0][1]
    prefixes = sys.argv[3:]
    meshes = OrderedDict()
    for i, (name, line) in enumerate(marks):
        if not any(name.startswith(p) for p in prefixes):
            continue
        end = marks[i + 1][1] if i + 1 < len(marks) else base + len(log)
        pts = defaultdict(list)
        for x in log[line - base:end - base]:
            m = RX.search(x)
            if m and float(m.group(3)) < 20.:
                pts[(round(float(m.group(1))), round(float(m.group(2))))] \
                    .append(float(m.group(3)))
        # the last two samples are the pair the probe kept (a retried pair is
        # logged first and dropped)
        meshes[name] = dict((k, np.mean(v[-2:])) for k, v in pts.items())
    names = list(meshes)
    keys = sorted(set(k for m in meshes.values() for k in m),
                  key=lambda k: (k[1], k[0]))
    print('%-10s ' % 'x,y' + ' '.join('%12s' % n[-12:] for n in names)
          + '   spread')
    spreads = []
    for k in keys:
        v = [meshes[n].get(k) for n in names]
        got = [a for a in v if a is not None]
        sp = (max(got) - min(got)) * 1000. if len(got) > 1 else float('nan')
        spreads.append(sp)
        print('%-10s ' % ('%d,%d' % k) + ' '.join(
            '%12s' % ('%.4f' % a if a is not None else '-') for a in v)
            + '   %5.0f um' % sp)
    ref = meshes[names[0]]
    for n in names[1:]:
        d = [meshes[n][k] - ref[k] for k in meshes[n] if k in ref]
        if d:
            print('%s - %s: mean %+.1f um over %d points' % (
                n, names[0], np.mean(d) * 1000., len(d)))
    s = [a for a in spreads if a == a]
    if s:
        print('per-point spread: median %.0f um, max %.0f um' % (
            np.median(s), max(s)))


if __name__ == '__main__':
    main()
