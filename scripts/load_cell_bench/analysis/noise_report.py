#!/usr/bin/env python3
"""Resting noise per capture (suite rest_noise.sh).

    python3 noise_report.py rest_off.jsonl rest_part25.jsonl ...

For each capture: samples, sd, 2-98 % spread and full peak-to-peak of the
raw counts, and the strongest frequency.  Bradawl, fans off: sd ~1k, p-p
5-15k.  A spread near the trigger (120000) makes mid-air triggers likely.
"""
import sys
import numpy as np
import lc_lib


def main():
    print('%-28s %7s %7s %9s %9s %8s' % ('capture', 'n', 'sd', 'p2-p98',
                                        'p-p', 'peak Hz'))
    for path in sys.argv[1:]:
        c = lc_lib.load(path)
        x = c.F[:, 1]
        if len(x) < 100:
            print('%-28s too short' % path)
            continue
        x = x - x.mean()
        sp = np.abs(np.fft.rfft(x * np.hanning(len(x))))
        f = np.fft.rfftfreq(len(x), 1. / lc_lib.FS)
        sp[:5] = 0.     # ignore the slow drift
        print('%-28s %7d %6.1fk %8.0fk %8.0fk %8.0f' % (
            path[-28:], len(x), x.std() / 1000.,
            (np.percentile(x, 98) - np.percentile(x, 2)) / 1000.,
            np.ptp(x) / 1000., f[np.argmax(sp)]))


if __name__ == '__main__':
    main()
