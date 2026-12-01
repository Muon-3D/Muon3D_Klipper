#!/usr/bin/env python3
r"""Summarise a suite run phase by phase, from its marks log and klippy.log.

Every suite script writes lines '=== <phase> <unix time> line <klippy.log
line>' to its log.  Copy the suite log and the klippy.log section it spans:

    ssh root@<printer> "sed -n '<first line>,\$p' /home/printer_data/logs/klippy.log" > klippy_part.log
    python3 phase_report.py suite.log klippy_part.log [--values]

For each phase: its duration, how many probe results it logged with their
mean / sd / range (z under 20 mm only, so the first touch of a home from
the top is left out), and counts of every probing event that matters:

  ceiling   Z move aborted: load past the safety ceiling (2.5 x trigger)
  wrongway  Z move aborted: the load cell moved the wrong way
  ww_retry  LOAD_CELL_HOME_Z re-tared and retried a wrong-way stop
  early     probe triggered before moving (retried)
  tol_rtry  Probe samples exceed tolerance. Retrying
  tol_fail  Probe samples exceed samples_tolerance (the command failed)
  baseline  rejected implausible baseline (the MCUTARE zero went stale)
  rawrange  the raw-range guard fired
  notrig    No trigger on probe after full movement
On a healthy run every column is 0 except, rarely, tol_rtry.
--values prints each phase's z values in order (to see a drift or a walk).
"""
import re
import sys
import numpy as np

PAT = [('ceiling', 'exceeded the safety ceiling'),
       ('wrongway', 'moved the wrong way during'),
       ('ww_retry', 'drifted the wrong way'),
       ('early', 'probe triggered before moving'),
       ('tol_rtry', 'Probe samples exceed tolerance. Retrying'),
       ('tol_fail', 'Probe samples exceed samples_tolerance'),
       ('baseline', 'rejected implausible baseline'),
       ('rawrange', 'RAW_RANGE'),
       ('notrig', 'No trigger on probe')]
RX = re.compile(r'probe: at ([\d.]+),([\d.]+) bed will contact at '
                r'z=(-?[\d.]+)')


def main():
    marks = []
    cmdfail = []
    for l in open(sys.argv[1]):
        if l.startswith('=== '):
            p = l.split()
            marks.append((p[1], int(p[2]), int(p[4])))
        elif '->' in l and not l.rstrip().endswith('-> ok'):
            cmdfail.append(l.strip())
    log = open(sys.argv[2], encoding='utf-8', errors='replace').read() \
        .split('\n')
    base = marks[0][2]
    vals = '--values' in sys.argv
    print('%-18s %5s %4s %9s %8s %8s  %s' % (
        'phase', 'secs', 'n', 'mean z', 'sd', 'range',
        ' '.join('%-8s' % k for k, _ in PAT)))
    tot = dict((k, 0) for k, _ in PAT)
    for i, (name, t, line) in enumerate(marks):
        end = marks[i + 1][2] if i + 1 < len(marks) else base + len(log)
        seg = [x for x in log[line - base:end - base]
               if not x.startswith('\t')]
        z = [float(m.group(3)) for m in map(RX.search, seg) if m]
        z = [v for v in z if v < 20.]
        c = dict((k, sum(1 for x in seg if p in x)) for k, p in PAT)
        for k in c:
            tot[k] += c[k]
        dur = (marks[i + 1][1] - t) if i + 1 < len(marks) else 0
        zs = ('%9.4f %8.4f %8.4f' % (np.mean(z), np.std(z), np.ptp(z))
              if z else '%9s %8s %8s' % ('-', '-', '-'))
        print('%-18s %5d %4d %s  %s' % (name, dur, len(z), zs, ' '.join(
            '%-8d' % c[k] for k, _ in PAT)))
        if vals and z:
            print('    ' + ' '.join('%+.3f' % v for v in z))
    print('%-18s %5s %4s %27s  %s' % ('TOTAL', '', '', '', ' '.join(
        '%-8d' % tot[k] for k, _ in PAT)))
    if cmdfail:
        print('\ncommands that returned an error:')
        for x in cmdfail:
            print('  ' + x[34:220])


if __name__ == '__main__':
    main()
