#!/usr/bin/env python3
r"""The hot end's growth with temperature (suite thermal_comp.sh, S10).

    python3 thermal_fit.py thermal_comp.log klippy_part.log

Reads the probe results of the up_<T> and down_<T> phases, drops the first
tap of each (it reads off after a temperature step), and prints each
temperature's mean Z relative to up_135, then the least-squares slope of
the rising branch in um per C: the value for PRINT_START's
variable_hotend_growth_um_per_c.  Positive: the nozzle grows (touches
higher) as it heats, so the head must rise by that much at print
temperature.

Bradawl to 135 C (2026-12-01, a different suite): 0.16-0.17 um per C.
"""
import re
import sys
import numpy as np

RX = re.compile(r'probe: at ([\d.]+),([\d.]+) bed will contact at '
                r'z=(-?[\d.]+)')


def phases(marks_path, log_path):
    marks = []
    for l in open(marks_path):
        if l.startswith('=== '):
            p = l.split()
            marks.append((p[1], int(p[4])))
    log = open(log_path, encoding='utf-8', errors='replace').read() \
        .split('\n')
    base = marks[0][1]
    out = {}
    for i, (name, line) in enumerate(marks):
        end = marks[i + 1][1] if i + 1 < len(marks) else base + len(log)
        seg = log[line - base:end - base]
        z = [float(m.group(3)) for m in map(RX.search, seg) if m]
        out[name] = [v for v in z if v < 20.]
    return out


def main():
    ph = phases(sys.argv[1], sys.argv[2])
    rows = []
    for name, z in ph.items():
        m = re.match(r'(up|down)_(\d+)$', name)
        if m and len(z) >= 2:
            rows.append((m.group(1), int(m.group(2)), z[1:]))
    ref = [np.mean(z) for b, t, z in rows if b == 'up' and t == 135]
    if not ref:
        sys.exit('no up_135 phase with probe results')
    ref = ref[0]
    print('%-6s %5s %4s %10s %8s' % ('branch', 'T', 'n', 'z-z135 um',
                                     'sd um'))
    for b, t, z in rows:
        print('%-6s %5d %4d %10.1f %8.1f' % (
            b, t, len(z), (np.mean(z) - ref) * 1000., np.std(z) * 1000.))
    up = [(t, np.mean(z)) for b, t, z in rows if b == 'up']
    if len(up) >= 2:
        t = np.array([u[0] for u in up], dtype=float)
        z = np.array([u[1] for u in up]) * 1000.
        k, c = np.polyfit(t, z, 1)
        res = z - (k * t + c)
        print('\nrising slope: %.3f um per C (residuals up to %.1f um)'
              % (k, np.abs(res).max()))
        print('PRINT_START variable_hotend_growth_um_per_c: %.2f' % (k,))
        for tp in (210, 240, 260):
            print('  print at %d C: +%.0f um' % (tp, k * (tp - 135)))


if __name__ == '__main__':
    main()
