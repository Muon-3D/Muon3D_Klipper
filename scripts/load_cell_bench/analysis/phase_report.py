#!/usr/bin/env python3
r"""Summarise a suite run phase by phase, from its marks log and klippy.log.

Every suite script writes lines '=== <phase> <unix time> line <klippy.log
line>' to its log.  Copy the suite log and the klippy.log section it spans:

    ssh root@<printer> "sed -n '<first line>,\$p' \
        /home/printer_data/logs/klippy.log" > klippy_part.log
    python3 phase_report.py suite.log klippy_part.log [--values] [--verdict]

On the printer the suites do this themselves (signoff.sh, service.sh).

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
  rawrange  the raw range stopped a probe (an overload stop, retried once)
  notrig    No trigger on probe after full movement
  nzchk     the nozzle check after a wipe failed (PRINT_START wiped again)
  remesh    the Z home point moved past the limit during a mesh (re-meshed)
  overload  a second overload stop in a row (load_cell_overload, an error)
  fault     the load cell fault latched (load_cell_fault: damaged cell)
On a healthy run every column is 0 except, rarely, tol_rtry.
--values prints each phase's z values in order (to see a drift or a walk),
and every mesh drift PRINT_START logged.

--verdict ends with PASS or FAIL (exit status 0 or 1) against:
  * none of: ceiling, wrongway, tol_fail, notrig, overload, fault, baseline,
    or a command that returned an error;
  * at most 2 retried events in all (ww_retry, early, tol_rtry, rawrange,
    nzchk, remesh);
  * PROBE_ACCURACY (phases named *_pa*): sd under 5 um, first sample left out;
  * every logged mesh drift within 0.04 mm.
These are the bradawl reference run's numbers with a margin (README).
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
       ('rawrange', "went past the load cell's safe range (an overload"),
       ('notrig', 'No trigger on probe'),
       ('nzchk', 'nozzle check FAILED'),
       ('remesh', 'meshing once more'),
       ('overload', 'load_cell_overload'),
       ('fault', 'load_cell_fault:')]
HARD = ('ceiling', 'wrongway', 'tol_fail', 'notrig', 'overload', 'fault',
        'baseline')
SOFT = ('ww_retry', 'early', 'tol_rtry', 'rawrange', 'nzchk', 'remesh')
SOFT_MAX = 2
PA_SD_MAX = 0.005
DRIFT_MAX = 0.04
RX = re.compile(r'probe: at ([\d.]+),([\d.]+) bed will contact at '
                r'z=(-?[\d.]+)')
DRIFT = re.compile(r'PRINT_START: (\w+) drift (-?[\d.]+) mm')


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
    pa_sd = []
    drifts = []
    for i, (name, t, line) in enumerate(marks):
        end = marks[i + 1][2] if i + 1 < len(marks) else base + len(log)
        seg = [x for x in log[line - base:end - base]
               if not x.startswith('\t')]
        z = [float(m.group(3)) for m in map(RX.search, seg) if m]
        z = [v for v in z if v < 20.]
        c = dict((k, sum(1 for x in seg if p in x)) for k, p in PAT)
        for k in c:
            tot[k] += c[k]
        for m in map(DRIFT.search, seg):
            if m:
                drifts.append((name, m.group(1), float(m.group(2))))
        dur = (marks[i + 1][1] - t) if i + 1 < len(marks) else 0
        zs = ('%9.4f %8.4f %8.4f' % (np.mean(z), np.std(z), np.ptp(z))
              if z else '%9s %8s %8s' % ('-', '-', '-'))
        # PROBE_ACCURACY's first sample is the first touch after a move,
        # which reads 10-25 um off (the confirm's median drops it in use):
        # judged without it
        if re.search(r'(^|_)pa\d*($|_)', name) and len(z) >= 4:
            pa_sd.append((name, float(np.std(z[1:]))))
        print('%-18s %5d %4d %s  %s' % (name, dur, len(z), zs, ' '.join(
            '%-8d' % c[k] for k, _ in PAT)))
        if vals and z:
            print('    ' + ' '.join('%+.3f' % v for v in z))
    print('%-18s %5s %4s %27s  %s' % ('TOTAL', '', '', '', ' '.join(
        '%-8d' % tot[k] for k, _ in PAT)))
    if drifts:
        print('\nmesh drift at the Z home point (after - before):')
        for name, what, d in drifts:
            print('  %-18s %-12s %+.4f mm' % (name, what, d))
    if cmdfail:
        print('\ncommands that returned an error:')
        for x in cmdfail:
            print('  ' + x[34:220])
    if '--verdict' not in sys.argv:
        return
    fails = []
    for k in HARD:
        if tot[k]:
            fails.append('%d %s' % (tot[k], k))
    if cmdfail:
        fails.append('%d failed command(s)' % (len(cmdfail),))
    soft = sum(tot[k] for k in SOFT)
    if soft > SOFT_MAX:
        fails.append('%d retried events (limit %d)' % (soft, SOFT_MAX))
    for name, sd in pa_sd:
        if sd >= PA_SD_MAX:
            fails.append('%s sd %.1f um (limit %.0f)'
                         % (name, sd * 1000., PA_SD_MAX * 1000.))
    for name, what, d in drifts:
        if abs(d) > DRIFT_MAX:
            fails.append('%s %s drift %.3f mm (limit %.2f)'
                         % (name, what, d, DRIFT_MAX))
    print('\nVERDICT: %s' % ('PASS' if not fails else
                             'FAIL: ' + '; '.join(fails)))
    print('  (retried events %d of %d allowed; PROBE_ACCURACY sd %s; %d mesh'
          ' drift(s) logged)' % (
              soft, SOFT_MAX,
              ', '.join('%.1f um' % (sd * 1000.) for _, sd in pa_sd) or '-',
              len(drifts)))
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
