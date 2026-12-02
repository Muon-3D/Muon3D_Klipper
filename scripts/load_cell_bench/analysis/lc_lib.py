"""Shared loading for lc_record.py captures (runs on a PC, needs numpy).

load(path) -> Capture with:
  F      (N, 3) array: time, raw counts, tare counts (sorted by time)
  ST/SX/SY  (M, 2) arrays: step time, commanded position (mm) of Z/X/Y
  trig   sorted trigger times (load_cell_probe.last_trigger_time)
  taps   the dump_taps payloads

Times are MCU print_time, the same clock for every stream.
press(F) -> the press load in counts (positive = pressing), -(raw - tare).
"""
import json
import numpy as np

FS = 1938.      # measured B1 sample rate (ADS1220 2 kSPS turbo, timed reads)


class Capture(object):
    pass


def _steps(msgs):
    out = []
    for p in msgs:
        fc, lc = p['first_clock'], p['last_clock']
        ft, lt = p['first_step_time'], p['last_step_time']
        freq = (lc - fc) / (lt - ft) if lt > ft else 12e6
        pos = p['start_position']
        sd = p['step_distance']
        c = fc - p['data'][0][0]
        for iv, cnt, add in p['data']:
            s = 1 if cnt > 0 else -1
            for _ in range(abs(cnt)):
                c += iv
                iv += add
                pos += s * sd
                out.append((ft + (c - fc) / freq, pos))
    return np.array(sorted(out)) if out else np.zeros((0, 2))


def load(path):
    F, z, x, y, taps, trig = [], [], [], [], [], set()
    for line in open(path):
        m = json.loads(line)
        k = m.get('k')
        if k == 'force':
            F += m['params']['data']
        elif k == 'step':
            z.append(m['params'])
        elif k == 'sx':
            x.append(m['params'])
        elif k == 'sy':
            y.append(m['params'])
        elif k == 'tap':
            taps.append(m['params']['tap'])
        elif k == 'status':
            t = m['params']['status'].get('load_cell_probe', {}).get(
                'last_trigger_time')
            if t:
                trig.add(t)
    c = Capture()
    F.sort()
    c.F = np.array([[r[0], r[2], r[3] if r[3] is not None else 0]
                    for r in F], dtype=float)
    c.ST, c.SX, c.SY = _steps(z), _steps(x), _steps(y)
    c.trig = sorted(trig)
    c.taps = taps
    return c


def press(F):
    return -(F[:, 1] - F[:, 2])


def moves(ST, gap=0.015, min_len=0.):
    """Split a step stream into moves: (start, end, pos0, pos1)."""
    out = []
    a = 0
    for i in range(1, len(ST) + 1):
        if i == len(ST) or ST[i, 0] - ST[i - 1, 0] > gap:
            if ST[i - 1, 0] - ST[a, 0] >= min_len:
                out.append((ST[a, 0], ST[i - 1, 0], ST[a, 1], ST[i - 1, 1]))
            a = i
    return out


def descents(c):
    """Z descents that ended in a trigger: (start, trigger time, z0, z at
    trigger).  The step record also lists steps queued past the trigger,
    which the MCU never ran, so the end is the trigger, not the last step."""
    out = []
    for s, e, z0, z1 in moves(c.ST):
        if z1 >= z0:
            continue
        tt = [t for t in c.trig if s <= t <= e + 0.001]
        if tt:
            out.append((s, tt[0], z0, float(np.interp(tt[0], c.ST[:, 0],
                                                      c.ST[:, 1]))))
    return out


def contact_onset(T, L, t_trig, level=30000., win=16):
    """Last time before the trigger at which the smoothed press load was
    under `level`: the start of real contact."""
    Ls = np.convolve(L, np.ones(win) / win, 'same')
    k = np.searchsorted(T, t_trig)
    i = np.where(Ls[:k] < level)[0]
    return T[i[-1]] if len(i) else None
