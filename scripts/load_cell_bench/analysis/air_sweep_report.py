#!/usr/bin/env python3
"""Z motion noise in the air, per speed (suite air_sweep.sh).

    python3 air_sweep_report.py capture.jsonl 3,4,4.5,5,8,10

For each upward Z move (the last len(speeds) moves longer than 0.1 s, in
order) it prints the raw peak-to-peak load and the dominant frequency over
the middle 70 % of the move, then the same peak-to-peak after the candidate
MCU filters.  The trigger is 120000 counts, so a peak-to-peak above ~240k
(+-120k) means the probe can fire in mid-air at that speed.
"""
import sys
import numpy as np
import lc_lib
import filters

FILTERS = [('raw', None), ('buzz100', filters.design(buzz=100.)),
           ('buzz60', filters.design(buzz=60.))]


def main():
    c = lc_lib.load(sys.argv[1])
    speeds = [float(v) for v in sys.argv[2].split(',')]
    mv = [m for m in lc_lib.moves(c.ST) if m[1] - m[0] > 0.1][-len(speeds):]
    print('speed  full-step  ' + '  '.join('%9s' % n for n, _ in FILTERS)
          + '  peak Hz')
    for v, (s, e, z0, z1) in zip(speeds, mv):
        d = e - s
        k = (c.F[:, 0] > s + 0.15 * d) & (c.F[:, 0] < e - 0.15 * d)
        x = c.F[k, 1]
        x = x - x.mean()
        sp = np.abs(np.fft.rfft(x * np.hanning(len(x))))
        f = np.fft.rfftfreq(len(x), 1. / lc_lib.FS)
        pps = []
        for name, sos in FILTERS:
            kk = (c.F[:, 0] >= s - 0.3) & (c.F[:, 0] <= e)
            y = filters.run(sos, c.F[kk, 1])
            m = c.F[kk, 0] >= s + 0.15 * d
            pps.append((y[m].max() - y[m].min()) / 1000.)
        # full-step rate of the B1 Z axis: 1.2 motor turns per 4 mm
        print('%5.1f  %6.0f Hz  ' % (v, v * 60.) + '  '.join(
            '%8.0fk' % p for p in pps) + '  %6.0f' % f[np.argmax(sp)])


if __name__ == '__main__':
    main()
