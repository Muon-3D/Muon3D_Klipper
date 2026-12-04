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
import cmath
import gzip
import json
import logging
import math
import os
import time

SKIP_DEFAULT = 'TPU,TPU-90A,TPU-95A,TPE,FLEX'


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
}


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

    def _set_pa(self, gcmd, pa):
        self.printer.lookup_object('gcode').run_script_from_command(
            'SET_PRESSURE_ADVANCE ADVANCE=%.4f' % (pa,))

    def _current_pa(self):
        ext = self.printer.lookup_object('toolhead').get_extruder()
        es = getattr(ext, 'extruder_stepper', None)
        return getattr(es, 'pressure_advance', None)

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
        elif material in self.skip:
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
            self._finish(gcmd, s, record, None, None, None)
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
            self._finish(gcmd, s, record, None, None, None)
            return
        try:
            samples, errors = s['collector'].collect_until(t1)
        except self.printer.command_error as e:
            record.update(result='error', reason='collector: %s' % (e,))
            self._finish(gcmd, s, record, None, None, None)
            return
        samples = [(x[0], int(x[2])) for x in samples if t0 <= x[0] <= t1]
        mr = self.printer.lookup_object('motion_report')
        tqs = getattr(mr, 'dtrapqs', None) or getattr(mr, 'trapqs', None) or {}
        dump = tqs.get('extruder')
        if dump is None:
            record.update(result='error', reason='no extruder trapq in'
                          ' motion_report')
            self._finish(gcmd, s, record, samples, [], None)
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
        try:
            segs, chosen = analyse(samples, moves, area, press_dir, floor,
                                   self.cfg)
        except Exception as e:
            logging.exception("pa_line_test: analysis failed")
            record.update(result='error', reason='analysis: %s' % (e,))
            self._finish(gcmd, s, record, samples, moves, None)
            return
        record['segments'] = segs
        factor = self.factors.get(s['material'], 1.0)
        if chosen is None:
            record.update(result='failed', reason='no segment passed' if segs
                          else 'no square wave found')
            measured = None
        else:
            measured = min(max(chosen['lag'] * factor, self.pa_min),
                           self.pa_max)
            record.update(result='passed', measured_pa=round(measured, 4),
                          factor=factor, chosen_mean=chosen['mean'])
        self._finish(gcmd, s, record, samples, moves, measured)

    def _finish(self, gcmd, s, record, samples, moves, measured):
        use = None
        if (measured is not None and s['mode'] == 'apply'
                and not s['no_apply']
                and s['material'] in self.apply_materials):
            use, why = measured, 'measured'
        elif s['no_apply']:
            use, why = s['pa_before'], 'restored'
        elif s['default_pa'] is not None:
            use, why = s['default_pa'], 'default'
        else:
            use, why = s['pa_before'], 'unchanged'
        if use is not None:
            self._set_pa(gcmd, use)
        record.update(pa_used=use, pa_source=why)
        try:
            record['file'] = self._write_log(record, samples, moves)
        except Exception:
            logging.exception("pa_line_test: could not write the log")
        self.last = {k: record.get(k) for k in (
            'result', 'reason', 'material', 'kind', 'measured_pa', 'pa_used',
            'pa_source', 'chosen_mean', 'file')}
        msg = "PA test %s: %s" % (s['material'], record['result'])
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
        msg += "\n  using PA %s (%s, mode %s)" % (
            '%.4f' % use if use is not None else '-', why, s['mode'])
        gcmd.respond_info(msg)

    def _write_log(self, record, samples, moves):
        os.makedirs(self.log_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d-%H%M%S', time.localtime(record['time']))
        name = None
        if samples is not None:
            name = '%s_%s_%s.json.gz' % (stamp, record['material'],
                                         record['kind'])
            body = dict(record)
            t0 = record.get('t0') or 0.
            body['samples'] = [[round(t - t0, 5), c] for t, c in samples]
            body['moves'] = [[round(m[0] - t0, 5), round(m[1], 5),
                              round(m[2], 5), round(m[3], 3)] for m in moves]
            with gzip.open(os.path.join(self.log_dir, name), 'wt') as f:
                json.dump(body, f)
        line = dict(record)
        line['file'] = name
        with open(os.path.join(self.log_dir, 'index.jsonl'), 'a') as f:
            f.write(json.dumps(line) + '\n')
        files = sorted(x for x in os.listdir(self.log_dir)
                       if x.endswith('.json.gz'))
        for old in files[:-self.log_keep]:
            try:
                os.remove(os.path.join(self.log_dir, old))
            except OSError:
                pass
        return name

    def get_status(self, eventtime):
        out = dict(self.last)
        out['mode'] = self.mode
        out['active'] = self.session is not None
        return out


def load_config(config):
    return PALineTest(config)
