# Pressure advance from the load cell, measured on lines the slicer drew
#
# Copyright (C) 2026  Muon 3D
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The M1 start G-code purges, then draws two short test lanes whose flow
# steps as a square wave (+-1 mm3/s, 0.39 s levels, 1.28 Hz) at a constant
# head speed.  PA_TEST_BEGIN and PA_TEST_END bracket the lanes.  This module
# does not draw anything: it reads what Klipper actually commanded (the
# extruder trapq, through motion_report) and the load cell samples for the
# same window, finds the square-wave segments, and measures each one.
#
# Why it gates so hard (bradawl, 2-3 Dec 2026, load-cell-report/pa-feasibility
# and Muon_Internal_Documentation 30-reference §16):
#
#   - The extruder's push turns the cantilever the same way a tap does.  Where
#     that push dominates, the lag of the force behind the flow at 1.28 Hz
#     (in seconds) has matched the printed PA: PETG 240 C in free air 61 ms
#     (printed 0.060-0.065), PETG 270 C at 10<->18 mm3/s 40-48 ms
#     (0.040-0.045), ASA 255 C on the bed at mean 10 35-47 ms (0.040-0.045).
#   - For other materials and flows a second force, of unknown cause, moves
#     the load the other way, with almost the same time profile.  PLA 215 C
#     did it at every flow we tried; ASA up to ~8.5 mm3/s mean; PETG 240 C
#     for ~280 mm after a change from PLA and after 180 s parked hot.  Its
#     readings are useless, so a segment must show the push direction both
#     in its settled levels and in its 1.28 Hz response.
#   - The heatsink can lift off the cell chip (the "floor", about -35 % of
#     full scale, -2.86M counts on bradawl; it differs between printers).
#     Samples near it are clipped, so with floor_counts set a segment must
#     stay off it.
#   - Even a segment that passes did not convert with one factor on the bed:
#     PETG's bed lag read ~40 % high while ASA's matched.  So the default
#     mode is `shadow`: measure and log, then use the default PA.  `apply`
#     uses the measurement only for materials listed in apply_materials.
#
# Every attempt is logged under log_dir: one JSON line in index.jsonl and a
# gzipped JSON file with the raw samples and the commanded moves, so the
# data can be studied later (and collected by the fleet).
#
# The analysis and the log write take about a second of pure Python, so they
# run in a short-lived child process (this file, run as a script).  Klipper
# never blocks on it: PA_TEST_END polls it with reactor.pause() when the
# measurement will be applied, and does not wait at all otherwise.
import cmath
import gzip
import json
import logging
import marshal
import math
import os
import subprocess
import sys
import tempfile
import time

# Part of a name is enough: TPU-95A, 'TPU 85A' and TPU-AMS are all TPU
SKIP_DEFAULT = 'TPU,TPE,FLEX,PEBA'
# Longest PA_TEST_END waits for the child, and longest a child that nobody
# waits for (it shares the CPU with a running print) may live.
WAIT_LIMIT = 5.
BACKGROUND_LIMIT = 30.
CHILD_BOOT = ('import runpy, sys; '
              'runpy.run_path(sys.argv[1], run_name="__main__")')


class PATestError(Exception):
    pass


# ---------------------------------------------------------------------------
# Analysis core: pure functions, no Klipper objects, so the tests can drive
# them with recorded bench data.
# ---------------------------------------------------------------------------
def flow_at(moves, times, area):
    """Commanded volumetric flow (mm3/s) at each time.  moves: sorted
    (print_time, move_t, start_v, accel) of the extruder trapq, where the
    velocities are filament mm/s."""
    out = [0.0] * len(times)
    j = 0
    n = len(moves)
    for i, t in enumerate(times):
        while j < n and moves[j][0] + moves[j][1] <= t:
            j += 1
        if j < n and moves[j][0] <= t:
            pt, mt, v0, ac = moves[j]
            v = v0 + ac * (t - pt)
            out[i] = max(v, 0.0) * area
    return out


def plateaus(moves, area, min_len=0.03, tol=0.08):
    """Merge the moves into runs of constant flow: [t0, t1, flow]."""
    runs = []
    for pt, mt, v0, ac in moves:
        if mt <= 0.:
            continue
        if abs(ac) * mt * area > tol:      # an acceleration or deceleration
            continue
        q = max(v0, 0.) * area
        if runs and abs(runs[-1][2] - q) < tol and pt - runs[-1][1] < 0.01:
            runs[-1][1] = pt + mt
        else:
            runs.append([pt, pt + mt, q])
    return [r for r in runs if r[1] - r[0] >= min_len]


def find_segments(runs, min_levels=8, min_step=0.5):
    """Square waves: consecutive plateaus of similar length alternating
    between two flows.  Returns dicts with start, level, lo, hi, levels."""
    segs = []
    i = 0
    while i < len(runs) - 1:
        a, b = runs[i], runs[i + 1]
        lv = a[1] - a[0]
        lo, hi = sorted((a[2], b[2]))
        if hi - lo < min_step or abs((b[1] - b[0]) - lv) > 0.25 * lv:
            i += 1
            continue
        # The slicer rounds X, so short levels jitter by ~1 % in length and
        # so in flow (bradawl, 5 Hz levels 0.56 mm long: 3.96-4.04 mm3/s).
        ftol = max(0.08, 0.15 * (hi - lo))
        j = i + 1
        while j + 1 < len(runs):
            c = runs[j + 1]
            want = runs[j - 1][2]
            if (abs(c[2] - want) > ftol or abs((c[1] - c[0]) - lv) > 0.25 * lv
                    or c[0] - runs[j][1] > 0.01):
                break
            j += 1
        count = j - i + 1
        if count >= min_levels:
            levels = runs[i:j + 1]
            seg_lv = (levels[-1][1] - levels[0][0]) / count
            segs.append({'start': levels[0][0], 'level': seg_lv, 'lo': lo,
                         'hi': hi, 'levels': [list(x) for x in levels]})
            i = j + 1
        else:
            i += 1
    return segs


def _detrend(t, y):
    n = len(t)
    mt = sum(t) / n
    my = sum(y) / n
    sxx = sum((x - mt) ** 2 for x in t) or 1.
    b = sum((x - mt) * (v - my) for x, v in zip(t, y)) / sxx
    return [v - my - b * (x - mt) for x, v in zip(t, y)]


def _coef(t, y, f):
    w = -2j * math.pi * f
    s = 0j
    for x, v in zip(t, y):
        s += v * cmath.exp(w * x)
    return 2. * s / len(t)


def _lag(h, f, td):
    """Lag (s) of the push response h (already in press units) at f."""
    lag = -cmath.phase(h)
    return math.tan(lag - 2. * math.pi * f * td) / (2. * math.pi * f)


def analyse_segment(seg, st, sc, area_moves, area, press_dir, floor_counts,
                    cfg):
    """Measure one square-wave segment.  st, sc: sample times and raw
    counts (sorted).  Returns a result dict with 'passed' and 'reasons'."""
    lv = seg['level']
    period = 2. * lv
    levels = seg['levels']
    # start on a step up, so a whole number of cycles is used
    k0 = 0 if levels[0][2] < levels[1][2] else 1
    n_cyc = (len(levels) - k0) // 2
    t0 = levels[k0][0]
    t1 = t0 + n_cyc * period
    idx = [i for i, x in enumerate(st) if t0 <= x < t1]
    res = {'mean': round((seg['lo'] + seg['hi']) / 2., 3),
           'lo': round(seg['lo'], 3), 'hi': round(seg['hi'], 3),
           'level_s': round(lv, 4), 'cycles': n_cyc, 't0': t0, 't1': t1,
           'passed': False, 'reasons': []}
    if n_cyc < cfg['min_cycles'] or len(idx) < 200:
        res['reasons'].append('too_short')
        return res
    tt = [st[i] - t0 for i in idx]
    yy = [float(sc[i]) for i in idx]
    q = flow_at(area_moves, [st[i] for i in idx], area)
    # press units: positive = the cantilever turned the way a tap turns it
    srt = sorted(yy, key=lambda v: -v * press_dir)
    res['press_extreme'] = int(srt[int(0.002 * len(srt))])
    if floor_counts is not None:
        near = sum(1 for v in yy if (v - floor_counts) * press_dir
                   > -cfg['floor_margin'])
        res['floor_fraction'] = round(near / float(len(yy)), 4)
    else:
        res['floor_fraction'] = None
    # settled levels: median of the last 60 % of each level
    lo_m, hi_m = [], []
    for k in range(k0, k0 + 2 * n_cyc):
        a, b, fq = levels[k]
        w = [sc[i] for i in idx if a + 0.4 * (b - a) <= st[i] < b]
        if not w:
            continue
        w.sort()
        (hi_m if fq > (seg['lo'] + seg['hi']) / 2. else lo_m).append(
            w[len(w) // 2])
    if lo_m and hi_m:
        slope = ((sum(hi_m) / len(hi_m) - sum(lo_m) / len(lo_m))
                 / (seg['hi'] - seg['lo']) * press_dir)
        res['slope'] = round(slope)
    else:
        res['slope'] = None
    f1 = 1. / period
    y = _detrend(tt, yy)
    x = _detrend(tt, q)
    h1 = _coef(tt, y, f1) / _coef(tt, x, f1) * press_dir
    h3 = _coef(tt, y, 3 * f1) / _coef(tt, x, 3 * f1) * press_dir
    res['gain'] = round(abs(h1) * (1 if math.cos(cmath.phase(h1)) > 0
                                   else -1))
    res['phase_deg'] = round(math.degrees(cmath.phase(h1)), 1)
    td = cfg['sensor_delay']
    res['lag'] = round(_lag(h1, f1, td), 4)
    res['lag_h3'] = round(_lag(h3, 3 * f1, td), 4)
    # the two halves
    half = n_cyc // 2
    lags = []
    for c0, c1 in ((0, half), (half, 2 * half)):
        a, b = c0 * period, c1 * period
        sel = [i for i, v in enumerate(tt) if a <= v < b]
        if len(sel) < 100:
            continue
        ts = [tt[i] - a for i in sel]
        hh = (_coef(ts, [y[i] for i in sel], f1)
              / _coef(ts, [x[i] for i in sel], f1) * press_dir)
        lags.append(_lag(hh, f1, td))
    res['lag_halves'] = [round(v, 4) for v in lags]
    # gates
    r = res['reasons']
    if res['slope'] is None or res['slope'] < cfg['min_slope']:
        r.append('wrong_way_settled')
    if math.cos(cmath.phase(h1)) <= 0.:
        r.append('wrong_way_1hz')
    if res['floor_fraction'] is not None and \
            res['floor_fraction'] > cfg['max_floor_fraction']:
        r.append('floor')
    if not cfg['min_lag'] <= res['lag'] <= cfg['max_lag']:
        r.append('lag_out_of_range')
    if len(lags) == 2 and abs(lags[0] - lags[1]) > cfg['max_split']:
        r.append('halves_disagree')
    ratio = res['lag_h3'] / res['lag'] if res['lag'] else 0.
    res['h3_ratio'] = round(ratio, 3)
    if lv >= cfg['slow_level'] and not (
            cfg['h3_ratio_min'] <= ratio <= cfg['h3_ratio_max']):
        r.append('harmonic_ratio')
    res['passed'] = not r
    return res


def analyse(samples, moves, area, press_dir, floor_counts, cfg):
    """samples: (time, counts) sorted; moves: extruder trapq rows
    (print_time, move_t, start_v, accel).  Returns (segments, chosen)."""
    st = [s[0] for s in samples]
    sc = [s[1] for s in samples]
    runs = plateaus(moves, area)
    segs = find_segments(runs, min_levels=2 * cfg['min_cycles'])
    results = [analyse_segment(s, st, sc, moves, area, press_dir,
                               floor_counts, cfg) for s in segs]
    # The PA candidates are the slow waves (1.28 Hz).  A fast wave (5 Hz) at
    # the same mean is a check only: on a good reading its lag is 0.55-0.85
    # of the slow lag.  PLA in free air passed every other check at 1.28 Hz
    # and read 45 % high, while its 5 Hz phase sat near 90 degrees.
    slow = [r for r in results if r['level_s'] >= cfg['slow_level']]
    fast = [r for r in results if r['level_s'] < cfg['slow_level']]
    for r in fast:
        r['role'] = 'check'
        if 'too_short' not in r['reasons']:
            r['reasons'] = [x for x in r['reasons'] if x in (
                'wrong_way_settled', 'wrong_way_1hz', 'floor')]
            r['passed'] = not r['reasons']
    for r in slow:
        r['role'] = 'candidate'
        partner = [f for f in fast if abs(f['mean'] - r['mean']) < 0.3]
        if not partner:
            r['f5_ratio'] = None
            continue
        f = partner[0]
        ratio = f.get('lag', 0.) / r['lag'] if r.get('lag') else 0.
        r['f5_ratio'] = round(ratio, 3)
        if not cfg['f5_ratio_min'] <= ratio <= cfg['f5_ratio_max']:
            r['reasons'].append('fast_ratio')
        if not f['passed']:
            r['reasons'].append('fast_check_failed')
        r['passed'] = not r['reasons']
    passing = [r for r in slow if r['passed']]
    chosen = min(passing, key=lambda r: r['mean']) if passing else None
    return results, chosen


DEFAULT_CFG = {
    'sensor_delay': 0.004,
    'min_cycles': 4,
    'floor_margin': 50000.,
    'max_floor_fraction': 0.15,
    'min_slope': 40000.,
    'min_lag': 0.015,
    'max_lag': 0.12,
    'max_split': 0.008,
    'h3_ratio_min': 0.45,
    'h3_ratio_max': 1.1,
    'slow_level': 0.25,
    'f5_ratio_min': 0.5,
    'f5_ratio_max': 0.85,
    # the flow curve: how far a lane may be from it, the scale (PA at
    # 8 mm3/s), and its PA at 10 mm3/s against the slicer's default
    'curve_max_spread': 0.40,
    'curve_scale_min': 0.010,
    'curve_scale_max': 0.090,
    'curve_ratio_min': 0.5,
    'curve_ratio_max': 1.5,
}


# ---------------------------------------------------------------------------
# The decision and the log: plain data, used by both processes
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# Flow curve (KAN-15193)
# ---------------------------------------------------------------------------
# The lag of a lane is the local pressure advance at its mean flow, and it
# falls as the flow rises.  PLA at 215 C and PETG at 240 C on quince
# (30 Dec 2026, 61 lines from 2 to 18 mm3/s) share one shape:
#     pa(q) = scale * (SHAPE_BASE + SHAPE_SLOPE / q),  scale = pa(8 mm3/s)
# so the lanes only have to find the scale, and the material is not needed.
SHAPE_BASE, SHAPE_SLOPE = 0.540, 3.68
CURVE_FLOW_MIN = 3.     # flat below: the lowest flow the shape is trusted at
CURVE_FLOW_MAX = 20.    # flat above, when the print file gives no flow
CHECK_FLOW = 10.
# A lane that fails one of these says nothing.  The other gates only lower
# its weight: they reject many good lanes above 8 mm3/s.
HARD_REASONS = ('too_short', 'wrong_way_settled', 'wrong_way_1hz', 'floor',
                'lag_out_of_range', 'fast_check_failed')


def shape(q):
    return SHAPE_BASE + SHAPE_SLOPE / q


def single_pa(scale, flow, flow_min=CURVE_FLOW_MIN):
    """The constant PA that holds the same filament at a steady flow."""
    if flow <= flow_min:
        return scale * shape(flow_min)
    return scale * (shape(flow_min) * flow_min + SHAPE_BASE * (flow - flow_min)
                    + SHAPE_SLOPE * math.log(flow / flow_min)) / flow


def fit_curve(segs, default_pa, cfg):
    """One scale from all usable slow lanes.  Returns a dict; 'ok' says
    whether to use it and 'reason' why not."""
    lanes = []
    for r in segs:
        if r.get('role') != 'candidate':
            continue
        if any(x.startswith('wrong_way') for x in r['reasons']):
            # The load cell does not follow the melt here.  Another lane can
            # still look right (PETG at 270 C, runs t27 and t28).
            return {'ok': False, 'lanes': [], 'scale': None,
                    'reason': 'the lane at %.0f mm3/s reads the wrong way'
                    % (r['mean'],)}
        if not r.get('lag'):
            continue
        if any(x in HARD_REASONS for x in r['reasons']):
            continue
        g = shape(r['mean'])
        lanes.append((r['mean'], r['lag'], g, r['lag'] / g,
                      1. if r['passed'] else .5, r['passed']))
    out = {'ok': False, 'lanes': [l[0] for l in lanes], 'scale': None}
    if default_pa == 0.:
        out['reason'] = 'pressure advance is off in the slicer'
        return out
    if not lanes:
        out['reason'] = 'no usable lane'
        return out
    scale = (sum(w * g * y for _, y, g, _, w, _ in lanes)
             / sum(w * g * g for _, _, g, _, w, _ in lanes))
    spread = max(abs(l[3] / scale - 1.) for l in lanes)
    out.update(scale=round(scale, 5), spread=round(spread, 3))
    if not any(l[5] for l in lanes):
        out['reason'] = 'no lane passed all its checks'
    elif spread > cfg['curve_max_spread']:
        out['reason'] = 'the lanes disagree by %.0f %%' % (100. * spread,)
    elif not cfg['curve_scale_min'] <= scale <= cfg['curve_scale_max']:
        out['reason'] = 'scale %.4f out of range' % (scale,)
    else:
        one = single_pa(scale, CHECK_FLOW)
        if default_pa:
            out['ratio'] = round(one / default_pa, 3)
            if not (cfg['curve_ratio_min'] <= one / default_pa
                    <= cfg['curve_ratio_max']):
                out['reason'] = ('%.4f is too far from the default %.4f'
                                 % (one, default_pa))
                return out
        out['ok'] = True
    return out


def scan_flows(path, area, max_bytes=3000000, max_time=1.5):
    """The flows of a print file, weighted by volume: {'p5', 'p50', 'p99',
    'moves', 'sampled'} or None.  A large file is read in even pieces."""
    start = time.monotonic()
    size = os.path.getsize(path)
    pieces = 1 if size <= max_bytes else 24
    chunk = size if pieces == 1 else max_bytes // pieces
    hist, moves = {}, 0
    with open(path, 'rb') as f:
        head = '\n' + f.read(200000).decode('utf-8', 'replace')
        # Absolute unless the file says otherwise, as in Klipper
        absolute = head.rfind('\nM83') <= head.rfind('\nM82')
        for n in range(pieces):
            if time.monotonic() - start > max_time:
                break
            f.seek(n * (size - chunk) // max(pieces - 1, 1))
            if n:
                f.readline()
            lines = f.read(chunk).decode('utf-8', 'replace').split('\n')
            if n < pieces - 1:
                lines.pop()
            x = y = z = e = feed = None
            for i, line in enumerate(lines):
                if not i % 5000 and time.monotonic() - start > max_time:
                    break
                if line[:3] == 'G92':
                    e = None
                    continue
                if line[:3] not in ('G1 ', 'G0 '):
                    if line[:3] in ('G2 ', 'G3 '):
                        x = y = None
                    continue
                nx, ny, nz, ne = x, y, z, None
                try:
                    for w in line.split(';', 1)[0].split()[1:]:
                        k = w[0]
                        if k == 'X':
                            nx = float(w[1:])
                        elif k == 'Y':
                            ny = float(w[1:])
                        elif k == 'Z':
                            nz = float(w[1:])
                        elif k == 'E':
                            ne = float(w[1:])
                        elif k == 'F':
                            feed = float(w[1:])
                except ValueError:
                    continue
                de = ne
                if absolute and ne is not None:
                    de = None if e is None else ne - e
                    e = ne
                if de and de > 0. and feed and None not in (x, y, nx, ny):
                    dz = 0. if None in (z, nz) else nz - z
                    d = math.sqrt((nx - x)**2 + (ny - y)**2 + dz**2)
                    if d > .05:
                        q = round(de * area * feed / (60. * d), 1)
                        hist[q] = hist.get(q, 0.) + de
                        moves += 1
                x, y, z = nx, ny, nz
    total = sum(hist.values())
    if moves < 50 or not total:
        return None
    res, acc, want = {}, 0., [(.05, 'p5'), (.5, 'p50'), (.99, 'p99')]
    for q in sorted(hist):
        acc += hist[q]
        while want and acc >= want[0][0] * total:
            res[want.pop(0)[1]] = q
    res.update(moves=moves, sampled=pieces > 1)
    return res


def make_curve(job, segs):
    """The curve for this print, or why there is none."""
    fit = fit_curve(segs, job['default_pa'], job['cfg'])
    if not fit['ok']:
        return fit
    flows, hi = None, CURVE_FLOW_MAX
    try:
        if job.get('gcode_path'):
            flows = scan_flows(job['gcode_path'], job['area'])
    except Exception as e:
        fit['flow_error'] = str(e)
    if flows:
        hi = min(max(flows['p99'], 8.), CURVE_FLOW_MAX)
    fit.update(flows=flows, base=fit['scale'] * SHAPE_BASE,
               slope=fit['scale'] * SHAPE_SLOPE, flow_min=CURVE_FLOW_MIN,
               flow_max=hi)
    return fit


def choose_pa(job, measured):
    """(PA to set or None, why).  job: apply, no_apply, default_pa,
    pa_before."""
    if measured is not None and job['apply']:
        return measured, 'measured'
    if job['no_apply']:
        return job['pa_before'], 'restored'
    if job['default_pa'] is not None:
        return job['default_pa'], 'default'
    return job['pa_before'], 'unchanged'


def log_name(record):
    stamp = time.strftime('%Y%m%d-%H%M%S', time.localtime(record['time']))
    return '%s_%s_%s.json.gz' % (stamp, record['material'], record['kind'])


def write_data(log_dir, log_keep, record, samples, moves):
    """The raw samples and moves of one attempt; returns the file's name."""
    os.makedirs(log_dir, exist_ok=True)
    name = log_name(record)
    body = dict(record)
    t0 = record.get('t0') or 0.
    body['samples'] = [[round(t - t0, 5), c] for t, c in samples]
    body['moves'] = [[round(m[0] - t0, 5), round(m[1], 5),
                      round(m[2], 5), round(m[3], 3)] for m in moves]
    path = os.path.join(log_dir, name)
    with gzip.open(path + '.tmp', 'wt') as f:
        json.dump(body, f)
    os.replace(path + '.tmp', path)
    files = sorted(x for x in os.listdir(log_dir) if x.endswith('.json.gz'))
    for old in files[:-log_keep]:
        try:
            os.remove(os.path.join(log_dir, old))
        except OSError:
            pass
    return name


def write_index(log_dir, record):
    """One line per attempt.  Only Klipper's process writes it, after the PA
    is decided, so it says what was used."""
    os.makedirs(log_dir, exist_ok=True)
    with open(os.path.join(log_dir, 'index.jsonl'), 'a') as f:
        f.write(json.dumps(record) + '\n')


def run_job(job):
    """The child's work: analyse, decide, write the data file; returns the
    record.  A record that already has a result is not analysed."""
    record, samples, moves = job['record'], job['samples'], job['moves']
    measured = None
    if 'result' not in record:
        try:
            segs, chosen = analyse(samples, moves, job['area'],
                                   job['press_dir'], job['floor'], job['cfg'])
        except Exception as e:
            record.update(result='error', reason='analysis: %s' % (e,))
        else:
            record['segments'] = segs
            fit = make_curve(job, segs) if job.get('curve') else None
            if fit is not None:
                record['curve'] = fit
            if fit is not None and fit['ok']:
                # One number for the log and for a printer without the curve
                measured = min(max(single_pa(fit['scale'], CHECK_FLOW)
                                   * job['factor'], job['pa_min']),
                               job['pa_max'])
                record.update(result='passed', measured_pa=round(measured, 4),
                              factor=job['factor'], chosen_mean=CHECK_FLOW)
            elif fit is not None:
                record.update(result='failed', reason=fit['reason'] if segs
                              else 'no square wave found')
            elif chosen is None:
                record.update(result='failed', reason='no segment passed'
                              if segs else 'no square wave found')
            else:
                measured = min(max(chosen['lag'] * job['factor'],
                                   job['pa_min']), job['pa_max'])
                record.update(result='passed',
                              measured_pa=round(measured, 4),
                              factor=job['factor'],
                              chosen_mean=chosen['mean'])
    use, why = choose_pa(job, measured)
    record.update(pa_used=use, pa_source=why)
    record['file'] = None
    try:
        if samples is not None:
            record['file'] = write_data(job['log_dir'], job['log_keep'],
                                        record, samples, moves)
    except Exception as e:
        record.update(file=None, log_error=str(e))
    return record


def child_main():
    # Give up whatever priority and CPU pinning Klipper was started with.
    for drop in (
            lambda: os.sched_setscheduler(0, os.SCHED_OTHER,
                                          os.sched_param(0)),
            lambda: os.sched_setaffinity(0, range(os.cpu_count())),
            lambda: os.setpriority(os.PRIO_PROCESS, 0, 10)):
        try:
            drop()
        except (AttributeError, OSError):
            pass
    job = marshal.load(sys.stdin.buffer)
    sys.stdout.write(json.dumps(run_job(job)))


class Child:
    """One analysis process.  Data goes through unnamed temporary files, so
    neither side can block on a pipe."""
    def __init__(self, cmd, job):
        self.stopped = False
        self.proc = self.out = self.err = None
        try:
            with tempfile.TemporaryFile() as data:
                marshal.dump(job, data)
                data.seek(0)
                self.out = tempfile.TemporaryFile()
                self.err = tempfile.TemporaryFile()
                # close_fds: none of Klipper's descriptors (MCU serial
                # ports, sockets, log) reach the child.
                self.proc = subprocess.Popen(
                    cmd, stdin=data, stdout=self.out, stderr=self.err,
                    close_fds=True)
        except BaseException:
            self.close()
            raise

    def done(self):
        return self.proc.poll() is not None

    def result(self):
        """The child's record; raises ValueError if it failed."""
        if self.proc.returncode:
            self.err.seek(0)
            lines = self.err.read()[-2000:].decode('utf-8', 'replace')
            lines = lines.strip().splitlines()
            raise ValueError('exit %s %s' % (self.proc.returncode,
                                             lines[-1] if lines else ''))
        self.out.seek(0)
        record = json.loads(self.out.read().decode('utf-8'))
        if (not isinstance(record, dict)
                or record.get('result') not in ('passed', 'failed', 'error')):
            raise ValueError('bad result')
        if record['result'] == 'passed':
            pa = record.get('measured_pa')
            if not isinstance(pa, float) or not 0. <= pa <= 2.:
                raise ValueError('bad measured_pa')
        return record

    def kill(self):
        # Never waits: it runs inside the shutdown handlers.
        self.stopped = True
        if self.proc is not None and self.proc.poll() is None:
            try:
                self.proc.kill()
            except OSError:
                pass

    def close(self):
        for f in (self.out, self.err):
            if f is not None:
                f.close()


# ---------------------------------------------------------------------------
# Klipper side
# ---------------------------------------------------------------------------
class PALineTest:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.mode = config.getchoice('mode', {'off': 'off', 'shadow': 'shadow',
                                              'apply': 'apply'}, 'shadow')
        self.log_dir = os.path.expanduser(
            config.get('log_dir', '~/printer_data/logs/pa_line_test'))
        self.log_keep = config.getint('log_keep', 200, minval=1)
        self.floor_override = config.getint('floor_counts', None)
        self.skip = [m.strip().upper() for m in
                     config.get('skip_materials', SKIP_DEFAULT).split(',')
                     if m.strip()]
        self.apply_materials = [
            m.strip().upper() for m in
            config.get('apply_materials', '').split(',') if m.strip()]
        self.factors = {}
        for item in config.get('factors', '').split(','):
            if '=' in item:
                k, v = item.split('=', 1)
                self.factors[k.strip().upper()] = float(v)
        self.default_pa_table = {}
        for item in config.get('default_pa', '').split(','):
            if '=' in item:
                k, v = item.split('=', 1)
                self.default_pa_table[k.strip().upper()] = float(v)
        # Use the lanes to find a PA that depends on the flow (KAN-15193)
        self.flow_curve = config.getboolean('flow_curve', False)
        self.pa_min = config.getfloat('pa_min', 0.005, minval=0.)
        self.pa_max = config.getfloat('pa_max', 0.15, above=self.pa_min)
        self.cfg = dict(DEFAULT_CFG)
        for k in list(self.cfg):
            if k == 'min_cycles':
                self.cfg[k] = config.getint(k, self.cfg[k], minval=2)
            else:
                self.cfg[k] = config.getfloat(k, self.cfg[k])
        self.session = None
        self.last = {'result': 'none'}
        self.children = []
        self.child_cmd = None
        self.wait_limit = WAIT_LIMIT
        self.background_limit = BACKGROUND_LIMIT
        self.stop_requested = False
        self.seq = 0
        for event in ('klippy:shutdown', 'klippy:disconnect'):
            self.printer.register_event_handler(event, self._kill_children)
        self.printer.register_event_handler('pause_resume:stop_requested',
                                            self._note_stop_request)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('PA_TEST_BEGIN', self.cmd_PA_TEST_BEGIN,
                               desc=self.cmd_PA_TEST_BEGIN_help)
        gcode.register_command('PA_TEST_END', self.cmd_PA_TEST_END,
                               desc=self.cmd_PA_TEST_END_help)
        self.printer.load_object(config, 'motion_report')

    # --- helpers ---------------------------------------------------------
    def _probe(self):
        probe = self.printer.lookup_object('load_cell_probe', None)
        if probe is None or not hasattr(probe, 'get_load_cell'):
            raise PATestError('no load_cell_probe')
        return probe

    def _floor(self, probe):
        # Per printer: the reading with the heatsink lifted off the chip.
        # Not reference_max_load_counts: on bradawl that is -6.58M while the
        # floor seen in every clipped run is ~-2.86M.  The noise does not
        # vanish at the floor (the chip still reads), so it cannot be told
        # from the data alone either.  Unset: the gate is off, and each
        # segment still logs its press-side extreme.
        return self.floor_override

    def _press_dir(self, probe):
        try:
            d = probe.get_press_direction(0)
        except TypeError:
            d = probe.get_press_direction()
        return -1. if d < 0 else 1.

    def _temps(self):
        out = {}
        eventtime = self.printer.get_reactor().monotonic()
        for name in ('extruder', 'heater_bed',
                     'temperature_fan toolhead_heatsink', 'fan'):
            obj = self.printer.lookup_object(name, None)
            if obj is None or not hasattr(obj, 'get_status'):
                continue
            try:
                st = obj.get_status(eventtime)
            except Exception:
                continue
            out[name] = {k: st[k] for k in ('temperature', 'target', 'speed',
                                            'pressure_advance')
                         if k in st}
        return out

    def _kill_children(self):
        for child in self.children:
            child.kill()

    def _note_stop_request(self):
        self.stop_requested = True

    def _stop_wanted(self):
        v_sd = self.printer.lookup_object('virtual_sdcard', None)
        return self.stop_requested or (v_sd is not None
                                       and v_sd.is_cancel_pending())

    def _drop_partial_logs(self):
        # A child killed while writing leaves its .tmp file behind.
        if self.children:
            return
        try:
            for name in os.listdir(self.log_dir):
                if name.endswith('.json.gz.tmp'):
                    os.remove(os.path.join(self.log_dir, name))
        except OSError:
            pass

    def _set_pa(self, gcmd, pa):
        # A curve in use ignores the default when it comes from the file
        clear = getattr(self._extruder_stepper(), 'clear_pa_curve', None)
        if clear is not None:
            clear()
        self.printer.lookup_object('gcode').run_script_from_command(
            'SET_PRESSURE_ADVANCE ADVANCE=%.4f' % (pa,))

    def _extruder_stepper(self):
        ext = self.printer.lookup_object('toolhead').get_extruder()
        return getattr(ext, 'extruder_stepper', None)

    def _current_pa(self):
        es = self._extruder_stepper()
        curve = getattr(es, 'pa_curve', None)
        if curve is not None and curve.default_pa is not None:
            return curve.default_pa
        return getattr(es, 'pressure_advance', None)

    def _set_curve(self, job, fit):
        """Put the measured curve in use; False if that is not possible."""
        try:
            default_pa = job['default_pa']
            if default_pa is None:
                default_pa = job['pa_before']
            base = fit['base'] * job['factor']
            slope = fit['slope'] * job['factor']
            top = base + slope / fit['flow_min']
            if not top <= self.pa_max:
                raise ValueError("PA %.4f at low flow is over pa_max" % (top,))
            self._extruder_stepper().set_pa_curve(
                base, slope, fit['flow_min'], fit['flow_max'], default_pa)
            return True
        except Exception as e:
            logging.exception("pa_line_test: could not set the curve")
            fit.update(ok=False, reason='could not set the curve: %s' % (e,))
            return False

    def _gcode_path(self):
        v_sd = self.printer.lookup_object('virtual_sdcard', None)
        path = getattr(v_sd, 'file_path', None)
        return path() if path is not None else None

    # --- commands --------------------------------------------------------
    # Both commands run inside the print file.  Klipper shuts the printer
    # down on any unexpected exception in a command, and a CommandError ends
    # the print, so neither may escape: this is a measurement, never a
    # reason to stop a print (bradawl, 2026-12-03: an AttributeError here
    # shut the printer down after the lanes).
    cmd_PA_TEST_BEGIN_help = ("Start recording the load cell for the PA test"
                              " lanes that follow")

    def cmd_PA_TEST_BEGIN(self, gcmd):
        try:
            self._begin(gcmd)
        except Exception as e:
            logging.exception("pa_line_test: PA_TEST_BEGIN failed")
            s = self.session
            if s is not None and s.get('collector') is not None:
                try:
                    s['collector'].stop_collecting()
                except Exception:
                    pass
            if s is not None:
                s['collector'] = None
                s['skip'] = 'begin_error: %s' % (e,)
            gcmd.respond_info("PA test: not measured (%s)" % (e,))

    def _begin(self, gcmd):
        self.stop_requested = False
        self.seq += 1
        self._drop_partial_logs()
        material = gcmd.get('MATERIAL', 'UNKNOWN').strip().upper() or 'UNKNOWN'
        default_pa = gcmd.get_float('DEFAULT_PA', None, minval=0.)
        mode = gcmd.get('MODE', self.mode).lower()
        if mode not in ('off', 'shadow', 'apply'):
            gcmd.respond_info("PA test: unknown MODE %s, using shadow"
                              % (mode,))
            mode = 'shadow'
        s = {'material': material, 'default_pa': default_pa, 'mode': mode,
             'kind': gcmd.get('KIND', 'bed').lower(),
             'pattern': gcmd.get('PATTERN', '1'),
             'no_apply': bool(gcmd.get_int('NO_APPLY', 0)),
             'pa_before': self._current_pa(), 'wall': time.time(),
             't0': None, 'collector': None, 'skip': None}
        if s['default_pa'] is None and material in self.default_pa_table:
            s['default_pa'] = self.default_pa_table[material]
        if mode == 'off':
            s['skip'] = 'mode_off'
        elif any(m in material for m in self.skip):
            s['skip'] = 'material_skipped'
        if self.session is not None and self.session.get('collector'):
            self.session['collector'].stop_collecting()
        self.session = s
        if s['skip']:
            gcmd.respond_info("PA test: skipped (%s)" % (s['skip'],))
            return
        try:
            probe = self._probe()
            s['probe'] = probe
            s['collector'] = probe.get_load_cell().get_collector()
        except PATestError as e:
            s['skip'] = str(e)
            gcmd.respond_info("PA test: skipped (%s)" % (s['skip'],))
            return
        s['temps_begin'] = self._temps()
        # PA 0 for the measurement.  0.001, not 0: a change of smooth time
        # (PA to or from 0) flushes the motion queue and stalls the lanes.
        self._set_pa(gcmd, 0.001)
        toolhead = self.printer.lookup_object('toolhead')

        def at_start(print_time, s=s):
            s['t0'] = print_time
        toolhead.register_lookahead_callback(at_start)
        s['collector'].start_collecting()

    cmd_PA_TEST_END_help = "Analyse the PA test lanes and set the PA"

    def cmd_PA_TEST_END(self, gcmd):
        s = self.session
        try:
            self._end(gcmd)
        except Exception as e:
            logging.exception("pa_line_test: PA_TEST_END failed")
            self.session = None
            if s is not None and s.get('collector') is not None:
                try:
                    s['collector'].stop_collecting()
                except Exception:
                    pass
            pa = None
            if s is not None:
                pa = (s.get('pa_before') if s.get('no_apply')
                      else s.get('default_pa', s.get('pa_before')))
                if pa is None:
                    pa = s.get('pa_before')
            if pa is not None:
                try:
                    self._set_pa(gcmd, pa)
                except Exception:
                    logging.exception("pa_line_test: could not set PA")
            self.last = {'result': 'error', 'reason': str(e), 'pa_used': pa}
            gcmd.respond_info("PA test: error (%s); using PA %s" % (
                e, '%.4f' % pa if pa is not None else '-'))

    def _end(self, gcmd):
        s = self.session
        self.session = None
        if s is None:
            gcmd.respond_info("PA test: no PA_TEST_BEGIN; nothing measured")
            return
        record = {'time': s['wall'], 'material': s['material'],
                  'kind': s['kind'], 'pattern': s['pattern'],
                  'mode': s['mode'], 'default_pa': s['default_pa'],
                  'pa_before': s['pa_before']}
        if s['skip']:
            record.update(result='skipped', reason=s['skip'])
            self._finish(gcmd, s, record)
            return
        toolhead = self.printer.lookup_object('toolhead')
        end = {}

        def at_end(print_time):
            end['t1'] = print_time
        toolhead.register_lookahead_callback(at_end)
        toolhead.wait_moves()
        t0, t1 = s['t0'], end.get('t1')
        if t0 is None or t1 is None or t1 <= t0:
            s['collector'].stop_collecting()
            record.update(result='error', reason='no test moves between'
                          ' PA_TEST_BEGIN and PA_TEST_END')
            self._finish(gcmd, s, record)
            return
        try:
            samples, errors = s['collector'].collect_until(t1)
        except self.printer.command_error as e:
            record.update(result='error', reason='collector: %s' % (e,))
            self._finish(gcmd, s, record)
            return
        samples = [(float(x[0]), int(x[2])) for x in samples
                   if t0 <= x[0] <= t1]
        mr = self.printer.lookup_object('motion_report')
        tqs = getattr(mr, 'dtrapqs', None) or getattr(mr, 'trapqs', None) or {}
        dump = tqs.get('extruder')
        if dump is None:
            record.update(result='error', reason='no extruder trapq in'
                          ' motion_report')
            self._analyse(gcmd, s, record, samples, [])
            return
        raw_moves, _ = dump.extract_trapq(t0, t1)
        moves = sorted((m.print_time, m.move_t, m.start_v, m.accel)
                       for m in raw_moves)
        ext = toolhead.get_extruder()
        area = getattr(ext, 'filament_area', math.pi * 1.75 ** 2 / 4.)
        probe = s['probe']
        floor = self._floor(probe)
        press_dir = self._press_dir(probe)
        record.update(t0=t0, t1=t1, samples=len(samples),
                      sensor_errors=errors, floor_counts=floor,
                      press_dir=press_dir,
                      temps_begin=s.get('temps_begin'),
                      temps_end=self._temps())
        self._analyse(gcmd, s, record, samples, moves, area=area,
                      press_dir=press_dir, floor=floor)

    def _analyse(self, gcmd, s, record, samples, moves, area=None,
                 press_dir=None, floor=None):
        apply = (s['mode'] == 'apply' and not s['no_apply']
                 and (s['material'] in self.apply_materials
                      or '*' in self.apply_materials))
        job = {'record': record, 'samples': samples, 'moves': moves,
               'area': area, 'press_dir': press_dir, 'floor': floor,
               'cfg': self.cfg,
               'factor': self.factors.get(s['material'], 1.0),
               'pa_min': self.pa_min, 'pa_max': self.pa_max,
               'curve': self.flow_curve, 'gcode_path': self._gcode_path(),
               'apply': apply, 'no_apply': s['no_apply'],
               'default_pa': s['default_pa'], 'pa_before': s['pa_before'],
               'log_dir': self.log_dir, 'log_keep': self.log_keep}
        cmd = self.child_cmd or [sys.executable, '-I', '-S', '-c', CHILD_BOOT,
                                 os.path.abspath(__file__)]
        seq = self.seq
        fallback, why = choose_pa(job, None)
        if not apply and fallback is not None:
            # The measurement is only logged: nothing to wait for.
            self._set_pa(gcmd, fallback)
        try:
            child = Child(cmd, job)
        except Exception as e:
            self._give_up(gcmd, job, 'could not start: %s' % (e,), apply)
            return
        self.children.append(child)
        if apply:
            self._wait(gcmd, job, child)
        else:
            self._background(gcmd, job, child, seq)

    def _wait(self, gcmd, job, child):
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        deadline = eventtime + self.wait_limit
        problem = None
        try:
            while not child.done() and not self.printer.is_shutdown():
                if self._stop_wanted():
                    problem = 'cancel or pause requested'
                elif eventtime >= deadline:
                    problem = 'took longer than %g s' % (self.wait_limit,)
                if problem is not None:
                    child.kill()
                    break
                eventtime = reactor.pause(eventtime + .05)
            if self.printer.is_shutdown() or (child.stopped
                                              and problem is None):
                # Shutting down: set nothing, log nothing.
                return
            record = None
            if problem is None:
                try:
                    record = child.result()
                except Exception as e:
                    problem = str(e)
            if problem is not None:
                self._give_up(gcmd, job, problem, True)
                return
        finally:
            child.kill()
            child.close()
            self.children.remove(child)
            self._reap(child)
        measured = record.get('measured_pa')
        use, why = choose_pa(job, measured)
        fit = record.get('curve')
        if why == 'measured' and fit is not None:
            if self._set_curve(job, fit):
                why = 'curve'
            else:
                use, why = choose_pa(job, None)
        if use is not None and why != 'curve':
            self._set_pa(gcmd, use)
        record.update(pa_used=use, pa_source=why)
        self._log_line(record)
        self._report(gcmd, record)

    def _background(self, gcmd, job, child, seq):
        reactor = self.printer.get_reactor()
        deadline = reactor.monotonic() + self.background_limit
        use, why = choose_pa(job, None)
        self.last = {'result': 'pending', 'pa_used': use, 'pa_source': why,
                     'material': job['record']['material'],
                     'kind': job['record']['kind']}

        def poll(eventtime):
            if not child.stopped and not child.done() and eventtime < deadline:
                return eventtime + .1
            try:
                if child.stopped or self.printer.is_shutdown():
                    return reactor.NEVER
                if not child.done():
                    child.kill()
                    self._give_up(gcmd, job, 'took longer than %g s'
                                  % (self.background_limit,), False, seq)
                    return reactor.NEVER
                try:
                    record = child.result()
                    self._log_line(record)
                    self._report(gcmd, record, seq)
                except Exception as e:
                    self._give_up(gcmd, job, str(e), False, seq)
            except Exception:
                # A reactor timer must not raise: that stops Klipper.
                logging.exception("pa_line_test: background result")
            finally:
                if child.stopped or child.done() or eventtime >= deadline:
                    child.close()
                    if child in self.children:
                        self.children.remove(child)
                    self._reap(child)
                    reactor.unregister_timer(timer)
            return reactor.NEVER

        timer = reactor.register_timer(poll, reactor.monotonic() + .05)

    def _reap(self, child):
        # A killed child takes a moment to exit.  poll() collects it without
        # ever blocking; until it has, ask again from a timer.
        if child.proc.poll() is not None:
            return
        reactor = self.printer.get_reactor()

        def poll(eventtime):
            if child.proc.poll() is None:
                return eventtime + .1
            reactor.unregister_timer(timer)
            return reactor.NEVER

        timer = reactor.register_timer(poll, reactor.monotonic() + .01)

    def _give_up(self, gcmd, job, problem, set_pa, seq=None):
        """The child gave no result: the default PA, one log line."""
        logging.warning("pa_line_test: analysis not done (%s)", problem)
        record = job['record']
        if 'result' not in record:
            record.update(result='error', reason='analysis: %s' % (problem,))
        use, why = choose_pa(job, None)
        if set_pa and use is not None:
            self._set_pa(gcmd, use)
        record.update(pa_used=use, pa_source=why)
        # The child may have written the data file before it was stopped.
        name = log_name(record)
        have = os.path.exists(os.path.join(job['log_dir'], name))
        record['file'] = name if have else None
        self._log_line(record)
        self._report(gcmd, record, seq)

    def _log_line(self, record):
        record.setdefault('file', None)
        try:
            write_index(self.log_dir, record)
        except Exception:
            logging.exception("pa_line_test: could not write the log")

    def _finish(self, gcmd, s, record):
        # An attempt with nothing to analyse.
        job = {'apply': False, 'no_apply': s['no_apply'],
               'default_pa': s['default_pa'], 'pa_before': s['pa_before']}
        use, why = choose_pa(job, None)
        if use is not None:
            self._set_pa(gcmd, use)
        record.update(pa_used=use, pa_source=why)
        self._log_line(record)
        self._report(gcmd, record)

    def _report(self, gcmd, record, seq=None):
        if record.get('log_error'):
            logging.warning("pa_line_test: could not write the log (%s)",
                            record['log_error'])
        use, why = record.get('pa_used'), record.get('pa_source')
        msg = "PA test %s: %s" % (record['material'], record['result'])
        if record.get('measured_pa') is not None:
            msg += ", measured %.4f (mean %.0f mm3/s)" % (
                record['measured_pa'], record['chosen_mean'])
        elif record.get('reason'):
            msg += " (%s)" % (record['reason'],)
        for seg in record.get('segments', []) or []:
            msg += "\n  mean %.0f: lag %.3f s, slope %s, floor %s, %s" % (
                seg['mean'], seg.get('lag', 0.), seg.get('slope'),
                seg.get('floor_fraction'),
                'ok' if seg['passed'] else ','.join(seg['reasons']))
        fit = record.get('curve') or {}
        if fit.get('ok'):
            f = record.get('factor') or 1.
            msg += "\n  curve: PA %s" % (', '.join(
                '%.4f at %g' % (f * (fit['base'] + fit['slope'] / q), q)
                for q in sorted({fit['flow_min'], min(8., fit['flow_max']),
                                 fit['flow_max']})),) + " mm3/s"
        msg += "\n  using PA %s (%s, mode %s)" % (
            '%.4f' % use if use is not None else '-', why, record['mode'])
        # A result that arrives after a newer test must not replace it.
        if seq is None or seq == self.seq:
            self.last = {k: record.get(k) for k in (
                'result', 'reason', 'material', 'kind', 'measured_pa',
                'pa_used', 'pa_source', 'chosen_mean', 'file', 'curve')}
        gcmd.respond_info(msg)

    def get_status(self, eventtime):
        out = dict(self.last)
        out['mode'] = self.mode
        out['active'] = self.session is not None
        return out


def load_config(config):
    return PALineTest(config)


if __name__ == '__main__':
    child_main()
