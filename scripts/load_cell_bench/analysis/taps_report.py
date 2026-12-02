#!/usr/bin/env python3
"""Every probe descent in a capture, one line each (suites probe_sweep.sh,
production_flow.sh, validate.sh).

    python3 taps_report.py capture.jsonl [--filters]

Per descent: the speed, start z, the z where the load first rose (contact
onset), the trigger z, the time from onset to trigger, the peak press noise
before contact, and the press load at the trigger.

How to read it:
  * onset->trigger is the detection delay: ~6-8 ms on a B1, so the trigger
    is speed x delay below the contact (~30 um at 4-5 mm/s).  It must be the
    same for the home and the mesh, so they must use the same speed.
  * a trigger with NO onset (load at trigger near or under the trigger
    level, trigger z well above the others) is a mid-air trigger.
  * if the contact ONSET z walks from tap to tap, the nozzle or the bed is
    moving (plastic on the nozzle, the hot end slipping), not the detection.
  * pre-contact noise must stay well under the trigger (120000): if it
    reaches ~80 % the probe will fire in mid-air some of the time.
--filters replays each descent through the candidate MCU filters.
"""
import sys
import numpy as np
import lc_lib
import filters

FL = [('raw', None), ('buzz100', filters.design(buzz=100.)),
      ('drift1.5+buzz100', filters.design(drift=1.5, buzz=100.))]


def main():
    c = lc_lib.load(sys.argv[1])
    rep = '--filters' in sys.argv
    rows = []
    for s, t, z0, zt in lc_lib.descents(c):
        k = (c.F[:, 0] >= s - 0.03) & (c.F[:, 0] <= t + 0.06)
        T = c.F[k, 0]
        L = -(c.F[k, 1] - c.F[k, 1][0])     # press load from the start
        v = (z0 - zt) / (t - s) if t > s else 0.
        onset = lc_lib.contact_onset(T, L, t)
        zon = float(np.interp(onset, c.ST[:, 0], c.ST[:, 1])) if onset \
            else float('nan')
        pre = (T > s + 0.005) & (T < (onset or t) - 0.004)
        noise = np.abs(L[pre]).max() / 1000. if pre.any() else float('nan')
        at = L[np.searchsorted(T, t) - 1] / 1000.
        rows.append((v, z0, zon, zt, (t - onset) * 1000. if onset else
                     float('nan'), noise, at))
        line = ('v %4.1f  z0 %7.3f  onset %8.4f  trigger %8.4f  '
                'onset->trig %5.1f ms  pre-contact %4.0fk  at trigger %5.0fk'
                % rows[-1])
        if rep and onset:
            parts = []
            for name, sos in FL:
                y = filters.run(sos, -c.F[k, 1])
                n = np.abs(y[pre]).max() / 1000. if pre.any() else 0.
                j = np.where((T > onset) & (y > 120000))[0]
                d = (T[j[0]] - onset) * 1000. if len(j) else float('nan')
                parts.append('%s %3.0fk/%4.1fms' % (name, n, d))
            line += '  | ' + '  '.join(parts)
        print(line)
    if rows:
        r = np.array(rows)
        print('%d descents; trigger z sd %.4f mm; pre-contact noise max %.0fk'
              % (len(r), np.nanstd(r[:, 3]), np.nanmax(r[:, 5])))


if __name__ == '__main__':
    main()
