"""PA_TEST_BEGIN / PA_TEST_END (klippy/extras/pa_line_test.py), without a printer.

The module measures the PA test lanes of the M1 start G-code from the load
cell samples and the commanded extruder moves.  These tests drive its
analysis core with recorded bench runs from bradawl (fixtures/, every 2nd
sample) whose printed PA is known, and with a synthetic first-order hot end:

- PETG 240 C in free air (t24): passes, lag 0.061 s.  Printed 0.060-0.065.
- ASA 255 C on the bed at mean 4 (b7 P5): the unexplained force moves the
  load the wrong way; both direction gates reject it.
- PETG 240 C on the bed at mean 5 (b5 P3): right way, but its lag read 94 ms
  (printed 0.060-0.065); the 3rd-harmonic ratio (1.28) rejects it.
- ASA 255 C on the bed at mean 10 (b8 L10a): right way but on the floor.
- A synthetic tau = 50 ms response is measured to within 2.5 ms.
- The mode and material rules decide which PA is set and the log is written.
- PA_TEST_BEGIN / PA_TEST_END end to end on fake Klipper objects, and no
  failure inside them (a missing trapq, a broken collector) escapes: an
  exception there would shut the printer down or end the print.

    python3 test/pa_line_test/test_pa_line_test.py
"""
import gzip
import json
import math
import os
import random
import shutil
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'klippy', 'extras', 'pa_line_test.py')
AREA = math.pi * 1.75 ** 2 / 4


def load_module():
    mod = types.ModuleType('pa_line_test')
    exec(compile(open(SRC).read(), SRC, 'exec'), mod.__dict__)
    return mod


pa = load_module()


def fixture(name):
    with gzip.open(os.path.join(HERE, 'fixtures', name + '.json.gz'),
                   'rt') as f:
        b = json.load(f)
    return ([tuple(s) for s in b['samples']], [tuple(m) for m in b['moves']],
            b['press_dir'], b['floor_counts'])


def run(name):
    samples, moves, pdir, floor = fixture(name)
    return pa.analyse(samples, moves, AREA, pdir, floor, pa.DEFAULT_CFG)


def test_petg_free_air_passes():
    segs, chosen = run('petg_free_t24_purge2')
    assert chosen is not None, segs
    assert abs(chosen['lag'] - 0.061) < 0.004, chosen['lag']
    assert chosen['f5_ratio'] is not None and 0.6 < chosen['f5_ratio'] < 0.8
    roles = sorted(s['role'] for s in segs)
    assert roles == ['candidate', 'check'], roles


def test_wrong_way_rejected():
    segs, chosen = run('asa_bed_b7_P5')
    assert chosen is None
    assert 'wrong_way_settled' in segs[0]['reasons'], segs[0]
    assert 'wrong_way_1hz' in segs[0]['reasons'], segs[0]


def test_bed_petg_rejected_by_harmonic_ratio():
    segs, chosen = run('petg_bed_b5_P3')
    assert chosen is None
    assert segs[0]['reasons'] == ['harmonic_ratio'], segs[0]
    assert abs(segs[0]['lag'] - 0.094) < 0.004


def test_floor_rejected():
    segs, chosen = run('asa_bed_b8_L10a')
    assert chosen is None
    assert 'floor' in segs[0]['reasons'], segs[0]


def synthetic(tau, mean=5., step=1., level=0.39, cycles=8, gain=-150000.,
              rate=1000., noise=8000., seed=1):
    """A constant-speed lane: anchor, square wave, tail.  The load follows a
    first-order lag of the flow, delayed by the 4 ms sensor delay."""
    rnd = random.Random(seed)
    moves, t = [], 0.
    seq = [(mean, 1.0)] + [(mean - step, level), (mean + step, level)] * cycles
    seq += [(mean, 1.0)]
    for q, d in seq:
        moves.append((t, d, q / AREA, 0.))
        t += d
    samples, y = [], mean
    k = 1. - math.exp(-1. / (rate * tau))
    n = int(t * rate)
    flows = pa.flow_at(moves, [i / rate for i in range(n)], AREA)
    delay = int(0.004 * rate)
    for i in range(n):
        y += k * (flows[max(0, i - delay)] - y)
        samples.append((i / rate, int(gain * y + rnd.gauss(0., noise))))
    return samples, moves


def test_synthetic_lag():
    samples, moves = synthetic(0.050)
    segs, chosen = pa.analyse(samples, moves, AREA, -1., None,
                              pa.DEFAULT_CFG)
    assert chosen is not None, segs
    assert abs(chosen['lag'] - 0.050) < 0.0025, chosen['lag']
    assert chosen['slope'] > 100000


def test_synthetic_wrong_way():
    samples, moves = synthetic(0.050, gain=+150000.)
    segs, chosen = pa.analyse(samples, moves, AREA, -1., None,
                              pa.DEFAULT_CFG)
    assert chosen is None
    assert 'wrong_way_settled' in segs[0]['reasons']


# --- the decision and the log, with a fake printer ----------------------
class Gcmd(object):
    def __init__(self, params):
        self.params = params
        self.said = []

    def get(self, k, default=None):
        return self.params.get(k, default)

    def get_float(self, k, default=None, minval=None):
        v = self.params.get(k)
        return default if v is None else float(v)

    def get_int(self, k, default=None):
        v = self.params.get(k)
        return default if v is None else int(v)

    def respond_info(self, msg):
        self.said.append(msg)

    def error(self, msg):
        return Exception(msg)


class Config(object):
    def __init__(self, printer, opts):
        self.printer, self.opts = printer, opts

    def get_printer(self):
        return self.printer

    def get(self, k, default=None):
        return self.opts.get(k, default)

    def getint(self, k, default=None, minval=None):
        return int(self.opts.get(k, default)) if self.opts.get(
            k, default) is not None else None

    def getfloat(self, k, default=None, minval=None, above=None):
        return float(self.opts.get(k, default))

    def getchoice(self, k, choices, default):
        return choices[self.opts.get(k, default)]


class Printer(object):
    def __init__(self):
        self.scripts = []
        self.gcode = types.SimpleNamespace(
            register_command=lambda *a, **kw: None,
            run_script_from_command=self.scripts.append)

    def lookup_object(self, name, default=None):
        if name == 'gcode':
            return self.gcode
        return default

    def load_object(self, config, name):
        return None

    def get_reactor(self):
        return types.SimpleNamespace(monotonic=lambda: 0.)


def make(opts):
    printer = Printer()
    return pa.PALineTest(Config(printer, opts)), printer


def decide(opts, material, measured, default_pa=0.06, mode=None):
    tmp = tempfile.mkdtemp()
    try:
        opts = dict(opts, log_dir=tmp)
        t, printer = make(opts)
        s = {'material': material, 'mode': mode or t.mode, 'no_apply': False,
             'default_pa': default_pa, 'pa_before': 0.076}
        rec = {'time': 0., 'material': material, 'kind': 'bed',
               'result': 'passed' if measured else 'failed',
               'measured_pa': measured, 'chosen_mean': 5.}
        g = Gcmd({})
        t._finish(g, s, rec, [(0., 1)], [(0., 1., 1., 0.)], measured)
        idx = open(os.path.join(tmp, 'index.jsonl')).read().splitlines()
        assert len(idx) == 1 and json.loads(idx[0])['pa_source']
        files = [f for f in os.listdir(tmp) if f.endswith('.json.gz')]
        assert len(files) == 1, files
        return printer.scripts[-1], json.loads(idx[0])
    finally:
        shutil.rmtree(tmp)


def test_shadow_uses_default():
    cmd, rec = decide({'mode': 'shadow'}, 'PETG', 0.064)
    assert cmd == 'SET_PRESSURE_ADVANCE ADVANCE=0.0600', cmd
    assert rec['pa_source'] == 'default'


def test_apply_needs_listed_material():
    cmd, rec = decide({'mode': 'apply', 'apply_materials': 'ASA'}, 'PETG',
                      0.064)
    assert rec['pa_source'] == 'default', rec
    cmd, rec = decide({'mode': 'apply', 'apply_materials': 'PETG, ASA'},
                      'PETG', 0.064)
    assert cmd == 'SET_PRESSURE_ADVANCE ADVANCE=0.0640', cmd
    assert rec['pa_source'] == 'measured'


def test_apply_failed_falls_back():
    cmd, rec = decide({'mode': 'apply', 'apply_materials': 'PETG'}, 'PETG',
                      None)
    assert rec['pa_source'] == 'default'


def test_no_default_keeps_current():
    cmd, rec = decide({'mode': 'shadow'}, 'PETG', 0.064, default_pa=None)
    assert cmd == 'SET_PRESSURE_ADVANCE ADVANCE=0.0760', cmd
    assert rec['pa_source'] == 'unchanged'



# --- the commands end to end, with fake Klipper objects -------------------
class FakeCollector(object):
    def __init__(self, samples, fail=False):
        self.samples, self.fail, self.started = samples, fail, False

    def start_collecting(self, min_time=None):
        self.started = True

    def collect_until(self, print_time=None):
        if self.fail:
            raise RuntimeError('collector broke')
        return [(t, 0., c, 0) for t, c in self.samples], 0

    def stop_collecting(self):
        self.started = False
        return [], 0


class FakeMove(object):
    def __init__(self, pt, mt, v0, ac):
        self.print_time, self.move_t, self.start_v, self.accel = pt, mt, v0, ac


class FakeDump(object):
    def __init__(self, moves):
        self.moves = moves

    def extract_trapq(self, start, end):
        return [FakeMove(*m) for m in self.moves], None


class E2EPrinter(Printer):
    command_error = RuntimeError

    def __init__(self, samples, moves, attr='dtrapqs', fail=False):
        Printer.__init__(self)
        self.handlers = {}
        self.gcode.register_command = (
            lambda name, fn, desc=None: self.handlers.__setitem__(name, fn))
        self.collector = FakeCollector(samples, fail)
        self.t_end = samples[-1][0]
        lc = types.SimpleNamespace(get_collector=lambda: self.collector)
        self.probe = types.SimpleNamespace(
            get_load_cell=lambda: lc,
            get_press_direction=lambda zero=None: -1.)
        es = types.SimpleNamespace(pressure_advance=0.076)
        ext = types.SimpleNamespace(filament_area=AREA, extruder_stepper=es)
        self.calls = 0

        def lookahead(cb):
            self.calls += 1
            cb(0. if self.calls == 1 else self.t_end)
        self.toolhead = types.SimpleNamespace(
            register_lookahead_callback=lookahead, wait_moves=lambda: None,
            get_extruder=lambda: ext)
        self.mr = types.SimpleNamespace(**{attr: {'extruder': FakeDump(moves)}})

    def lookup_object(self, name, default=None):
        return {'gcode': self.gcode, 'toolhead': self.toolhead,
                'load_cell_probe': self.probe,
                'motion_report': self.mr}.get(name, default)


def e2e(attr='dtrapqs', fail=False):
    samples, moves, pdir, floor = fixture('petg_free_t24_purge2')
    printer = E2EPrinter(samples, moves, attr, fail)
    tmp = tempfile.mkdtemp()
    t = pa.PALineTest(Config(printer, {'mode': 'shadow', 'log_dir': tmp,
                                       'floor_counts': str(floor)}))
    try:
        begin = Gcmd({'MATERIAL': 'petg', 'DEFAULT_PA': '0.062'})
        printer.handlers['PA_TEST_BEGIN'](begin)
        end = Gcmd({})
        printer.handlers['PA_TEST_END'](end)
        files = os.listdir(tmp)
        idx = []
        if 'index.jsonl' in files:
            idx = [json.loads(x) for x in
                   open(os.path.join(tmp, 'index.jsonl')).read().splitlines()]
        return printer, t, end, idx, files
    finally:
        shutil.rmtree(tmp)


def test_e2e_shadow_measures_and_sets_default():
    printer, t, end, idx, files = e2e()
    assert printer.scripts[0] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0010'
    assert printer.scripts[-1] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0620'
    assert idx and idx[0]['result'] == 'passed', idx
    assert abs(idx[0]['measured_pa'] - 0.061) < 0.004, idx[0]
    assert any(f.endswith('.json.gz') for f in files), files
    assert t.get_status(0.)['result'] == 'passed'


def test_e2e_old_motion_report_name():
    # Upstream Klipper later named it trapqs; either must work.
    printer, t, end, idx, files = e2e(attr='trapqs')
    assert idx and idx[0]['result'] == 'passed', idx


def test_e2e_no_trapq_does_not_raise():
    printer, t, end, idx, files = e2e(attr='nothing')
    assert idx and idx[0]['result'] == 'error', idx
    assert printer.scripts[-1] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0620'


def test_e2e_collector_failure_does_not_raise():
    printer, t, end, idx, files = e2e(fail=True)
    assert t.get_status(0.)['result'] == 'error'
    assert printer.scripts[-1] == 'SET_PRESSURE_ADVANCE ADVANCE=0.0620'
    assert 'error' in end.said[-1]

if __name__ == '__main__':
    n = 0
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            n += 1
            print('ok', name)
    print('%d tests passed' % n)
