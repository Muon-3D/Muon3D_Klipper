"""ProbePointsHelper with APPROACH_FIT: (1) off, identical to APPROACH_SLOPE
alone; (2) on a tilted, domed plate the fit starts once the taps leave one
row, shortens the descents, ends every leg where the margin formula says
(tighter inside the tapped area, wider outside it), and every leg keeps
>= 0.4 mm over the plate; (3) a tap far from its prediction drops the fit
for the rest of the pass; (4) APPROACH_FIT without APPROACH_SLOPE is
refused."""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _paths
import collections
import sys
import types

ProbeResult = collections.namedtuple('ProbeResult', ['bed_x', 'bed_y', 'bed_z'])


def load(path, name):
    pkg = types.ModuleType('extras')
    pkg.__path__ = []
    sys.modules['extras'] = pkg
    mp = types.ModuleType('extras.manual_probe')
    mp.ProbeResult = ProbeResult
    mp.verify_no_manual_probe = lambda p: None
    sys.modules['extras.manual_probe'] = mp
    sys.modules['pins'] = types.ModuleType('pins')
    mod = types.ModuleType(name)
    mod.__dict__['__package__'] = 'extras'
    src = open(path, 'r', newline='').read()
    exec(compile(src, path, 'exec'), mod.__dict__)
    return mod


class Err(Exception):
    pass


class Gcmd:
    def __init__(self, **p):
        self.p = p

    def get(self, k, d=None):
        return self.p.get(k, d)

    def get_float(self, k, d=None, minval=None, **kw):
        v = self.p.get(k, d)
        return d if v is None else float(v)

    def get_int(self, k, d=None, **kw):
        return int(self.p.get(k, d))

    def error(self, m):
        return Err(m)


class Toolhead:
    def __init__(self):
        self.pos = [100., 60., 10.]
        self.trace = []

    def get_position(self):
        return list(self.pos)

    def get_last_move_time(self):
        return 0.

    def manual_move(self, coord, speed):
        coord = list(coord) + [None] * (3 - len(coord))
        new = [c if c is not None else p for c, p in zip(coord, self.pos)]
        self.trace.append(('move', tuple(round(v, 4) for v in new), speed))
        self.pos = new


class Session:
    def __init__(self, th, liftlast, plate):
        self.th, self.liftlast, self.plate, self.res = th, liftlast, plate, []

    def run_probe(self, gcmd):
        x, y = self.th.pos[0], self.th.pos[1]
        z = self.plate(x, y)
        self.th.trace.append(('tap', (x, y, z)))
        self.th.pos[2] = z + (0.4 if self.liftlast else 0.)
        self.res.append(ProbeResult(x, y, z))

    def pull_probed_results(self):
        return self.res

    def end_probe_session(self):
        pass


class Probe:
    def __init__(self, th, liftlast, plate):
        self.th, self.liftlast, self.plate = th, liftlast, plate

    def get_probe_params(self, gcmd):
        return {'lift_speed': 10., 'sample_retract_dist': 0.4}

    def get_offsets(self, gcmd):
        return (0., 0., 0.)

    def start_probe_session(self, gcmd):
        return Session(self.th, self.liftlast, self.plate)


class Gcode:
    def check_abort(self):
        pass


class Printer:
    config_error = Exception

    def __init__(self, th, probe):
        self.th, self.probe = th, probe

    def lookup_object(self, n, default=None):
        return {'toolhead': self.th, 'probe': self.probe,
                'gcode': Gcode()}[n]


class Config:
    def __init__(self, printer):
        self.printer = printer

    def get_printer(self):
        return self.printer

    def get_name(self):
        return 'bed_mesh'

    def get(self, k, d=None):
        return d

    def getfloat(self, k, d=None, **kw):
        return d

    def getlists(self, *a, **kw):
        return None


def notch_callback(th):
    # emulate bed_mesh._move_to_next_probe for a no-go box x75-125, y0-34
    def cb(curpos, nextpos, speed, hmz, lift_speed):
        x0, y0 = curpos[0], curpos[1]
        x1, y1 = nextpos[0], nextpos[1]
        crosses = min(y0, y1) < 34 and max(x0, x1) > 75 and min(x0, x1) < 125
        if not crosses:
            return False
        if curpos[2] < 6 - 1e-6:
            th.manual_move([None, None, 6.], lift_speed)
        th.manual_move(nextpos, speed)
        th.manual_move([None, None, hmz], lift_speed)
        return True
    return cb


POINTS = []
for _j in range(7):
    _y = 13. + 163. * _j / 6.
    _xs = [10. + 30. * _i for _i in range(7)]
    POINTS += [(_x, _y) for _x in (_xs if _j % 2 == 0 else _xs[::-1])]


SLOPE = 0.03
PLATE = {'f': None}


def plate(x, y):
    return PLATE['f'](x, y)


def tilted(x, y):
    # 0.013 mm/mm along X, -0.012 along Y (bradawl's worst) plus a dome;
    # it stays below horizontal_move_z - 0.4, as stock also assumes
    return (-1.2 + 0.013 * (x - 10) - 0.012 * y
            + 0.1 * (1 - ((x - 100) / 90.) ** 2) * (1 - ((y - 60) / 60.) ** 2))
PLATE['f'] = tilted


def run(mod, liftlast, **params):
    th = Toolhead()
    probe = Probe(th, liftlast, plate)
    pr = Printer(th, probe)
    h = mod.ProbePointsHelper(Config(pr), lambda results: None,
                              default_points=POINTS)
    h.horizontal_move_z = 3.
    g = Gcmd(HORIZONTAL_MOVE_Z=3., LIFTLAST=1 if liftlast else 0, **params)
    h.start_probe(g)
    return th.trace




import logging
new = load(_paths.patched('klippy/extras/probe.py'), 'n')
bad = 0
LOG = []
logging.info = lambda *a: LOG.append(a[0] % a[1:] if len(a) > 1 else a[0])


def check(name, ok):
    global bad
    print('  %-70s %s' % (name, 'PASS' if ok else 'FAIL'))
    bad += (not ok)


def legs(t):
    out = []
    for a, b in zip(t, t[1:]):
        if a[0] == 'tap' and b[0] == 'move':
            out.append(((a[1][0], a[1][1], a[1][2] + 0.4), b[1]))
    return out


def clearance(t):
    worst = 1e9
    for (x0, y0, z0), (x1, y1, z1) in legs(t):
        for i in range(41):
            s = i / 40.
            x = x0 + (x1 - x0) * s
            y = y0 + (y1 - y0) * s
            worst = min(worst, z0 + (z1 - z0) * s - plate(x, y))
    return worst


def descent(t):
    tot, prev = 0., None
    for e in t:
        if e[0] == 'tap' and prev is not None:
            tot += prev[2] - e[1][2]
        if e[0] == 'move':
            prev = e[1]
    return tot


slope = run(new, True, APPROACH_SLOPE=SLOPE)
check('APPROACH_FIT=0: identical to APPROACH_SLOPE alone',
      run(new, True, APPROACH_SLOPE=SLOPE, APPROACH_FIT=0) == slope)
del LOG[:]
fit = run(new, True, APPROACH_SLOPE=SLOPE, APPROACH_FIT=1)
check('on: same tap points', [e[1][:2] for e in fit if e[0] == 'tap']
      == [e[1][:2] for e in slope if e[0] == 'tap'])
c = clearance(fit)
check('on: every leg keeps >= 0.4 mm over the plate (worst %.3f)' % c,
      c >= 0.4 - 1e-6)
check('on: descent shorter than slope alone (%.1f -> %.1f mm)'
      % (descent(slope), descent(fit)), descent(fit) < 0.85 * descent(slope))
used = [m for m in LOG if 'approach fit used' in m]
check('on: summary logged (%s)' % (used[0] if used else None),
      bool(used) and 'dropped' not in used[0])
# the fit is not used while every tapped point lies on one line: the first
# row is 7 points, so the first leg it can shorten is leg 7
first_fit = None
for k, ((x0, y0, z0), (x1, y1, z1)) in enumerate(legs(fit)):
    d = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** .5
    if z1 < z0 + SLOPE * d - 1e-4:
        first_fit = k
        break
check('on: no fit while the taps lie on one row (first fitted leg %s)'
      % first_fit, first_fit is not None and first_fit >= 7)
# progressive margin, recomputed independently: every leg ends at
# min(slope bound, max(last lift, plane + 0.4 + margin)) with margin =
# max(0.25, 3 x worst miss) + 0.01 x distance outside the tapped box
import numpy as np
taps_ = [e[1] for e in fit if e[0] == 'tap']
ok = True
outside = inside = 0
for k, ((x0, y0, z0), (x1, y1, z1)) in enumerate(legs(fit)):
    if (x0, y0) == (x1, y1):
        continue
    d = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** .5
    want = z0 + SLOPE * d
    Q = np.array(taps_[:k + 1])
    A = np.c_[Q[:, 0], Q[:, 1], np.ones(len(Q))]
    if len(Q) >= 4 and np.linalg.matrix_rank(A) == 3:
        c = np.linalg.lstsq(A, Q[:, 2], rcond=None)[0]
        res = np.abs(Q[:, 2] - A @ c).max()
        ex = max(Q[:, 0].min() - x1, 0, x1 - Q[:, 0].max())
        ey = max(Q[:, 1].min() - y1, 0, y1 - Q[:, 1].max())
        m = max(0.25, 3 * res) + 0.01 * (ex * ex + ey * ey) ** .5
        f = c @ [x1, y1, 1] + 0.4 + m
        if f < want:
            want = max(f, z0)
            if ex or ey:
                outside += 1
            else:
                inside += 1
    if abs(z1 - want) > 1e-3:
        ok = False
check('on: every leg ends at the bound the margin formula gives'
      ' (%d fitted legs inside the box, %d outside)' % (inside, outside),
      ok and inside > 0 and outside > 0)
# a bump the plane cannot know: 0.5 mm up at one late point
BX, BY = POINTS[40]
PLATE['f'] = lambda x, y: tilted(x, y) + (
    0.5 if abs(x - BX) < 1 and abs(y - BY) < 1 else 0.)
del LOG[:]
tb = run(new, True, APPROACH_SLOPE=SLOPE, APPROACH_FIT=1)
drop = [m for m in LOG if 'dropped at point' in m]
check('a 0.5 mm surprise drops the fit (%s)' % (drop[0] if drop else None),
      bool(drop))
after = [lg for lg in legs(tb)[40:] if lg[0][:2] != lg[1][:2]]
ok = all(abs(z1 - (z0 + SLOPE * (((x1 - x0) ** 2 + (y1 - y0) ** 2) ** .5)))
         < 1e-4 for (x0, y0, z0), (x1, y1, z1) in after)
check('after the drop every leg is back on the slope bound', ok)
# the leg INTO the bump is the exposed one: the plane did not know of it.
# Its end clearance is 0.4 + margin - bump; a bump over 0.65 mm would be hit.
(x0, y0, z0), (x1, y1, z1) = legs(tb)[39]
cb = z1 - plate(x1, y1)
check('the leg into the 0.5 mm bump ends %.2f mm over it (0.4+0.25-0.5+tilt)'
      % cb, 0. < cb < 0.4)
PLATE['f'] = tilted
try:
    run(new, True, APPROACH_FIT=1)
    check('APPROACH_FIT without APPROACH_SLOPE refused', False)
except Err as ex:
    check('APPROACH_FIT without APPROACH_SLOPE refused (%s)' % ex, True)
print('all PASS' if not bad else '%d FAIL' % bad)
sys.exit(bad)
