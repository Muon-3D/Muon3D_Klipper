"""ProbePointsHelper with APPROACH_SLOPE: (1) off, the trace is identical to
stock; (2) on, the taps are the same points, every leg between taps is one
straight move that keeps >= sample_retract_dist above any plate whose slope is
within the bound, and each descent starts no higher than the bound allows;
(3) never above horizontal_move_z; (4) no-go legs are left to the callback;
(5) APPROACH_SLOPE without LIFTLAST is refused; (6) a plate steeper than the
bound is the one case the guarantee does not cover, and the test shows it."""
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
        return {'lift_speed': 10.}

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


POINTS = [(10., 88.5), (70., 88.5), (130., 88.5), (190., 88.5),
          (190., 20.), (60., 20.), (60., 25.)]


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
    h.horizontal_move_z = 2.
    h.set_travel_callback(notch_callback(th))
    g = Gcmd(HORIZONTAL_MOVE_Z=2., LIFTLAST=1 if liftlast else 0, **params)
    h.start_probe(g)
    return th.trace



stock = load(_paths.stock('klippy/extras/probe.py'), 's')
new = load(_paths.patched('klippy/extras/probe.py'), 'n')
bad = 0


def check(name, ok):
    global bad
    print('  %-70s %s' % (name, 'PASS' if ok else 'FAIL'))
    bad += (not ok)


def taps(t):
    return [e for e in t if e[0] == 'tap']


def legs(t):
    """(start, end) of each XY move that follows a tap directly."""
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
            z = z0 + (z1 - z0) * s
            worst = min(worst, z - plate(x, y))
    return worst


check('APPROACH_SLOPE off: trace identical to stock',
      run(stock, False) == run(new, False))
check('APPROACH_SLOPE=0 with LIFTLAST: same taps as stock',
      taps(run(new, True, APPROACH_SLOPE=0.)) == taps(run(stock, False)))
t = run(new, True, APPROACH_SLOPE=SLOPE)
check('on: same tap points as stock', [e[1][:2] for e in taps(t)]
      == [e[1][:2] for e in taps(run(stock, False))])
c = clearance(t)
check('on: every post-tap leg keeps >= 0.4 mm clearance (worst %.3f)' % c,
      c >= 0.4 - 1e-9)
ok_top = True
for (x0, y0, z0), (x1, y1, z1) in legs(t):
    d = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** .5
    if (x1, y1) == (x0, y0) or z1 >= 5.9:
        continue
    # the trace is rounded to 4 decimals
    if z1 > min(z0 + SLOPE * d, max(2., z0)) + 1e-4 or z1 < z0 - 1e-4:
        ok_top = False
check('on: each leg ends at last+0.4+slope*d, capped at hz, never lower',
      ok_top)
check('on: never above horizontal_move_z except the notch traverse',
      all(e[1][2] <= 2. + 1e-9 or e[1][2] >= 5.9 for e in t
          if e[0] == 'move'))
check('on: notch legs still lifted to 6 by the callback',
      any(e[0] == 'move' and e[1][2] >= 5.9 for e in t))
stock_desc = new_desc = 0.
for tr, acc in ((run(stock, False), 's'), (t, 'n')):
    prev = None
    tot = 0.
    for e in tr:
        if e[0] == 'tap' and prev is not None:
            tot += prev[2] - e[1][2]
        if e[0] == 'move':
            prev = e[1]
    if acc == 's':
        stock_desc = tot
    else:
        new_desc = tot
check('on: total first-tap descent shorter (%.1f -> %.1f mm)'
      % (stock_desc, new_desc), new_desc < 0.7 * stock_desc)
try:
    run(new, False, APPROACH_SLOPE=SLOPE)
    check('APPROACH_SLOPE without LIFTLAST refused', False)
except Err as ex:
    check('APPROACH_SLOPE without LIFTLAST refused (%s)' % ex, True)
# a plate steeper than the bound: the guarantee is gone, by design
PLATE['f'] = lambda x, y: 0.06 * x - 2.
c = clearance(run(new, True, APPROACH_SLOPE=SLOPE))
check('plate at 2x the bound: clearance falls below 0.4 (%.3f), as documented'
      % c, c < 0.4)
PLATE['f'] = tilted
print('all PASS' if not bad else '%d FAIL' % bad)
sys.exit(bad)
