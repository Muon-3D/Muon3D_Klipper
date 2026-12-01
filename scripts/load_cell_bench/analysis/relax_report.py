#!/usr/bin/env python3
"""How the zero settles after X/Y moves (suite relax.sh).

    python3 relax_report.py capture.jsonl

For every X/Y move (from the X and Y step streams) it prints the jump in
the resting zero (before the move vs 3.5-3.9 s after it) and how far the
zero still is from its final value 50 ms .. 2 s after the motion stopped.
Then it replays each move through 'tare after N ms, then a 0.6 s descent'
and prints the worst drift the trigger would see, raw and filtered.

On bradawl (2026-12-01): jumps of 170-900k after a 120 mm move (the sign
follows the direction), 20-130k left at 100 ms, 10-40k at 500 ms; a tare
taken 200 ms after the move sees at most ~39k over the descent.
"""
import sys
import numpy as np
import lc_lib
import filters

AT = [50, 100, 200, 300, 500, 1000, 2000]


def main():
    c = lc_lib.load(sys.argv[1])
    st = np.vstack([c.SX, c.SY])
    st = st[np.argsort(st[:, 0])]
    mv = [(s, e) for s, e, a, b in lc_lib.moves(st, gap=0.05, min_len=0.03)]
    F = c.F
    print('move  dur ms   jump    ' + ' '.join('%6dms' % p for p in AT))
    worst = {}
    for n, (s, e) in enumerate(mv):
        pre = (F[:, 0] > s - 0.5) & (F[:, 0] < s - 0.05)
        fin = (F[:, 0] > e + 3.5) & (F[:, 0] < e + 3.9)
        if not pre.any() or not fin.any():
            continue
        f = np.median(F[fin, 1])
        vals = []
        for p in AT:
            w = (F[:, 0] > e + p / 1000. - 0.01) & (F[:, 0] < e + p / 1000. + 0.01)
            vals.append((np.median(F[w, 1]) - f) / 1000.)
        print('%3d  %6.0f  %6.0fk  ' % (n, (e - s) * 1000.,
                                        (f - np.median(F[pre, 1])) / 1000.)
              + ' '.join('%7.0f' % v for v in vals))
        for settle in (0.05, 0.1, 0.2, 0.3):
            k = (F[:, 0] >= e + settle) & (F[:, 0] <= e + settle + 0.6)
            for name, sos in (('raw', None),
                              ('buzz100', filters.design(buzz=100.)),
                              ('drift1.5+buzz100',
                               filters.design(drift=1.5, buzz=100.))):
                y = filters.run(sos, F[k, 1])
                key = (settle, name)
                worst[key] = max(worst.get(key, 0.), np.abs(y).max() / 1000.)
    print('\nworst drift the trigger sees over a 0.6 s descent, tare taken'
          ' N ms after the move:')
    for settle in (0.05, 0.1, 0.2, 0.3):
        print('  %3d ms: ' % (settle * 1000) + '  '.join(
            '%s %4.0fk' % (n, worst[(settle, n)])
            for n in ('raw', 'buzz100', 'drift1.5+buzz100')))


if __name__ == '__main__':
    main()
